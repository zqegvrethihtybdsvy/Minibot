#!/usr/bin/env python3
"""ArUco pose estimation on a Raspberry Pi camera - anti-freeze & multi-instance version."""
import argparse
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

# Prevent OpenCV internal thread pool from fighting libcamera and MJPEG threads on RPi 4
cv2.setNumThreads(1)

# --- CONFIGURATION ---
ARUCO_DICT_NAME = "DICT_4X4_100"   # Use "DICT_4X4_50" if you only need IDs 0..49
MARKER_SIDE_LENGTH = 0.07          # Exact black-square width in meters
MAX_VALID_DISTANCE = 1.0           # Ignore detections farther than 1.0 m
STREAM_PORT = 8000
STREAM_FPS = 25                    # Max encoding FPS for browser preview
PRINT_INTERVAL = 0.2               # Terminal print interval (5 Hz)
EXPOSURE_TIME_US = 7500            # Cap exposure (us) so the frame rate doesn't stall in dim light
CAMERA_FPS = 120                   # Requested; libcamera clamps it to what the sensor mode allows
CALIBRATION_FILE = "calibration_chessboard.yaml"   # or pass --calib your_file.yml
FRAME_W, FRAME_H = 1640, 1232      # Capture size. The calibration MUST be made at this size
RES_SCALE = FRAME_W / 640.0        # All pixel-size tunings below were set for 640 px wide frames

# --- SPEED TUNING ---
DETECT_SCALE = 0.5                 # 0.5 uses zero-copy 2x decimation + full-res cornerSubPix
SUBPIX_HALF_WIN = 5                # corner refinement half-window (px) at full resolution
ADAPTIVE_WIN_AT_640 = 15
STREAM_SCALE = 0.4
STREAM_COLOR = False               # False: grayscale preview (skips the YUV->BGR conversion)
AUTO_MIN_PERIMETER = True
MIN_PERIMETER_SAFETY = 0.6         # < 1.0 leaves room for tilted markers

# --- OBJECTS / MULTI-TAG TRACKING ---
# Tag IDs glued on the boxes to follow (e.g. (13,) if all boxes have ID 13, or None for all tags).
OBJECT_IDS = (13,)
PRINT_REFERENCE_TAGS = True        # also print the other (non-object) tags in the terminal
USE_ROI_TRACKING = True            # (kept for compatibility; per-instance ROIs are always used)
FULL_SCAN_EVERY = 15               # full-frame scan period (frames) to discover new tags
LOST_SCAN_EVERY = 6                # ... when one of OBJECT_IDS is not found
MAX_LOST_FRAMES = 60               # forget a tag instance after this many frames without detection
ROI_MARGIN = 0.75                  # window margin, as a fraction of the marker's pixel size
ROI_MIN_MARGIN_PX = int(round(16 * RES_SCALE))
ROI_SPEED_GAIN = 1.5               # extra margin = gain * speed (px/frame) * frames since seen
ROI_LOST_GROWTH = 0.5              # extra margin per missed frame, in marker sizes

ARUCO_DICT = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
    "DICT_4X4_250": cv2.aruco.DICT_4X4_250,
    "DICT_5X5_50": cv2.aruco.DICT_5X5_50,
    "DICT_5X5_100": cv2.aruco.DICT_5X5_100,
    "DICT_6X6_50": cv2.aruco.DICT_6X6_50,
    "DICT_6X6_100": cv2.aruco.DICT_6X6_100,
    "DICT_ARUCO_ORIGINAL": cv2.aruco.DICT_ARUCO_ORIGINAL,
}

# Shared state between vision loop and MJPEG encoder thread
latest_jpeg = None
jpeg_seq = 0
latest_raw_packet = None
jpeg_lock = threading.Lock()
raw_lock = threading.Lock()
stream_clients = 0
running = True


class StreamHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        global stream_clients
        if self.path == "/":
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(
                b'<html><body style="margin:0;background:#111;color:#eee;font-family:sans-serif;'
                b'display:flex;flex-direction:column;align-items:center;justify-content:center;height:100vh;">'
                b'<div style="padding:8px;font-size:14px;">'
                b'<b>Marker Axes:</b> <span style="color:#ff5555;">Red = +X (Right)</span> | '
                b'<span style="color:#55ff55;">Green = +Y (Up)</span> | '
                b'<span style="color:#5599ff;">Blue = +Z (Out)</span> &nbsp;&nbsp;'
                b'<a href="/snapshot.jpg" target="_blank" style="color:#ffd700;">[Open Snapshot]</a>'
                b'</div>'
                b'<img src="/stream" style="max-height:90vh;border:1px solid #333;"/>'
                b'</body></html>'
            )
        elif self.path == "/snapshot.jpg":
            with jpeg_lock:
                jpg = latest_jpeg
            if jpg is None:
                self.send_error(503, "No frame available yet")
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpg)))
            self.end_headers()
            self.wfile.write(jpg)
        elif self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            stream_clients += 1
            last_sent_seq = -1
            try:
                while running:
                    with jpeg_lock:
                        jpg = latest_jpeg
                        seq = jpeg_seq
                    if jpg is None or seq == last_sent_seq:
                        time.sleep(0.005)
                        continue
                    last_sent_seq = seq
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                    time.sleep(1.0 / STREAM_FPS)
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                stream_clients = max(0, stream_clients - 1)

    def log_message(self, format, *args):
        pass


_K_NAMES = ("K", "camera_matrix", "cameraMatrix", "mtx", "intrinsics")
_D_NAMES = ("D", "distortion_coefficients", "dist_coeffs", "distCoeffs", "dist", "dst")


def load_calibration(yaml_path):
    """Load K and D from an OpenCV FileStorage file (.yml/.yaml), trying common node names."""
    fs = cv2.FileStorage(yaml_path, cv2.FILE_STORAGE_READ)
    if not fs.isOpened():
        raise FileNotFoundError(f"Calibration file not found: {yaml_path}")
    mtx = dst = None
    for name in _K_NAMES:
        node = fs.getNode(name)
        if not node.empty():
            mtx = node.mat()
            break
    for name in _D_NAMES:
        node = fs.getNode(name)
        if not node.empty():
            dst = node.mat()
            break
    size = []
    for name in ("image_width", "width", "image_height", "height"):
        node = fs.getNode(name)
        if not node.empty():
            size.append((name, int(node.real())))
    fs.release()
    if mtx is None or dst is None:
        raise KeyError(f"{yaml_path}: could not find the camera matrix / distortion nodes "
                       f"(tried {_K_NAMES} and {_D_NAMES})")
    mtx = np.asarray(mtx, dtype=np.float64).reshape(3, 3)
    dst = np.asarray(dst, dtype=np.float64).reshape(-1, 1)
    print(f"[CALIB] {yaml_path}\n        fx={mtx[0, 0]:.1f} fy={mtx[1, 1]:.1f} cx={mtx[0, 2]:.1f} "
          f"cy={mtx[1, 2]:.1f} | {len(dst)} distortion coeffs {dst.ravel().round(5).tolist()}"
          + (f" | stored size {size}" if size else ""))
    for name, val in size:
        expected = FRAME_W if "width" in name else FRAME_H
        if val != expected:
            print(f"[WARN] {name}={val} in the calibration file but the capture is {FRAME_W}x{FRAME_H}")
    if len(dst) == 4:
        print("[WARN] 4 distortion coeffs: if this is a FISHEYE calibration, solvePnP/projectPoints "
              "need cv2.fisheye (or undistortion first); the pinhole model gives wrong poses.")
    return mtx, dst


def rotmat_to_euler_xyz_deg(R_mat):
    """Fast intrinsic 'xyz' Euler angles (degrees), matching scipy.spatial.transform.Rotation."""
    sy = max(-1.0, min(1.0, float(R_mat[0, 2])))
    pitch = math.asin(sy)
    if abs(sy) < 0.999999:
        roll = math.atan2(-float(R_mat[1, 2]), float(R_mat[2, 2]))
        yaw = math.atan2(-float(R_mat[0, 1]), float(R_mat[0, 0]))
    else:
        roll = math.atan2(float(R_mat[2, 1]), float(R_mat[1, 1]))
        yaw = 0.0
    rad2deg = 180.0 / math.pi
    return roll * rad2deg, pitch * rad2deg, yaw * rad2deg


def pose_angles_deg(rvec):
    """Euler angles are only computed when they are displayed (not in the hot loop)."""
    R_mat, _ = cv2.Rodrigues(rvec)
    return rotmat_to_euler_xyz_deg(R_mat)


def draw_labeled_axes(img, mtx, dst, rvec, tvec, length):
    """Draw 3D coordinate axes with X, Y, Z labels at the arrow tips."""
    axis_pts = np.float32([
        [0.0, 0.0, 0.0],
        [length, 0.0, 0.0],
        [0.0, length, 0.0],
        [0.0, 0.0, length],
    ])
    img_pts, _ = cv2.projectPoints(axis_pts, rvec, tvec, mtx, dst)
    pts = np.round(img_pts.reshape(-1, 2)).astype(int)

    h, w = img.shape[:2]
    if np.any(np.abs(pts) > max(w, h) * 4):
        return

    origin = tuple(pts[0])
    axes = (
        (tuple(pts[1]), (0, 0, 255), "X"),
        (tuple(pts[2]), (0, 255, 0), "Y"),
        (tuple(pts[3]), (255, 80, 0), "Z"),
    )

    for tip, color, label in axes:
        cv2.arrowedLine(img, origin, tip, color, 2, cv2.LINE_8, tipLength=0.18)
        cv2.putText(img, label, (tip[0] + 5, tip[1] - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

    cv2.circle(img, origin, 3, (255, 255, 255), -1)


def _odd(x):
    return max(3, int(round(x)) | 1)


def make_detector_params(mtx, image_scale=1.0, refine_subpix=True):
    """ArUco detector parameters tuned for speed (OpenCV 4.6 and 4.7+ compatible)."""
    if hasattr(cv2.aruco, "DetectorParameters_create"):
        params = cv2.aruco.DetectorParameters_create()
    else:
        params = cv2.aruco.DetectorParameters()

    win = _odd(ADAPTIVE_WIN_AT_640 * RES_SCALE * image_scale)
    params.adaptiveThreshWinSizeMin = win
    params.adaptiveThreshWinSizeMax = win
    params.adaptiveThreshWinSizeStep = 10
    params.polygonalApproxAccuracyRate = 0.05

    if refine_subpix:
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementMaxIterations = 8
        params.cornerRefinementMinAccuracy = 0.1
    else:
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE

    if AUTO_MIN_PERIMETER:
        fx = float(mtx[0, 0])
        perim_px = 4.0 * fx * MARKER_SIDE_LENGTH / MAX_VALID_DISTANCE
        rate = MIN_PERIMETER_SAFETY * perim_px / max(FRAME_W, FRAME_H)
        params.minMarkerPerimeterRate = float(min(max(rate, 0.03), 0.5))
    else:
        params.minMarkerPerimeterRate = 0.08
    return params


def make_detect_fn(dict_name, params):
    """Return detect(gray) -> (corners, ids), using ArucoDetector when available."""
    aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT[dict_name])
    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(aruco_dict, params)

        def detect(img):
            corners, ids, _ = detector.detectMarkers(img)
            return corners, ids
    else:
        def detect(img):
            corners, ids, _ = cv2.aruco.detectMarkers(img, aruco_dict, parameters=params)
            return corners, ids
    return detect


def merge_overlapping_rois(rois):
    """Merge intersecting ROIs so stacked boxes are scanned in a single detector pass."""
    boxes = [list(r) for r in rois]
    merged = True
    while merged:
        merged = False
        out = []
        while boxes:
            ax0, ay0, ax1, ay1 = boxes.pop(0)
            i = 0
            while i < len(boxes):
                bx0, by0, bx1, by1 = boxes[i]
                if ax0 <= bx1 and ax1 >= bx0 and ay0 <= by1 and ay1 >= by0:
                    ax0 = min(ax0, bx0)
                    ay0 = min(ay0, by0)
                    ax1 = max(ax1, bx1)
                    ay1 = max(ay1, by1)
                    boxes.pop(i)
                    merged = True
                else:
                    i += 1
            out.append((ax0, ay0, ax1, ay1))
        boxes = [list(r) for r in out]
    return [tuple(b) for b in boxes]


class Track:
    """State of one physical tag instance: marker ID, corners, velocity (px/frame), lost count."""
    __slots__ = ("marker_id", "corners", "vel", "lost")

    def __init__(self, marker_id, corners):
        self.marker_id = int(marker_id)
        self.corners = corners          # (4, 2) float32, full-frame pixel coordinates
        self.vel = np.zeros(2, np.float32)
        self.lost = 0

    def center(self):
        return self.corners.mean(axis=0)

    def predicted_center(self):
        return self.center() + self.vel * (self.lost + 1)

    def size_px(self):
        return float(np.ptp(self.corners, axis=0).max())

    def update(self, corners):
        v = (corners.mean(axis=0) - self.corners.mean(axis=0)) / (self.lost + 1)
        self.vel = 0.5 * self.vel + 0.5 * v
        self.corners = corners
        self.lost = 0

    def search_roi(self):
        """Box where this tag instance should be now."""
        n = self.lost + 1
        shift = self.vel * n
        pts = np.vstack([self.corners, self.corners + shift])
        x0, y0 = pts.min(axis=0)
        x1, y1 = pts.max(axis=0)
        side = self.size_px()
        speed = float(np.hypot(self.vel[0], self.vel[1]))
        m = (max(ROI_MIN_MARGIN_PX, ROI_MARGIN * side)
             + ROI_SPEED_GAIN * speed * n
             + ROI_LOST_GROWTH * side * self.lost)
        return (max(0, int(x0 - m)), max(0, int(y0 - m)),
                min(FRAME_W, int(math.ceil(x1 + m))), min(FRAME_H, int(math.ceil(y1 + m))))


def is_object(marker_id):
    return OBJECT_IDS is None or marker_id in OBJECT_IDS


class MarkerTracker:
    """Tracks every visible physical tag instance individually (even when multiple share the same ID)."""

    def __init__(self, mtx, dst):
        self.mtx, self.dst = mtx, dst
        self.params = make_detector_params(mtx, 1.0, refine_subpix=True)
        self.detect = make_detect_fn(ARUCO_DICT_NAME, self.params)
        # Skip subpixel refinement on the downscaled pass; cornerSubPix refines at full res right after
        self.params_scan = make_detector_params(mtx, DETECT_SCALE, refine_subpix=(DETECT_SCALE >= 1.0))
        self.detect_scan = make_detect_fn(ARUCO_DICT_NAME, self.params_scan)
        half = MARKER_SIDE_LENGTH / 2.0
        self.obj_points = np.array(
            [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
            dtype=np.float32,
        )
        self.tracks = {}         # unique track_uid -> Track
        self._next_uid = 0
        self.rois = []           # ROIs searched during the last frame (for display)
        self.since_full = 0
        self.n_scans = 0         # statistics

    def detect_region(self, gray, roi=None):
        """Detect all tags in the whole frame or in roi=(x0, y0, x1, y1).

        Returns [(marker_id, corners (4, 2) float32), ...] in full-frame pixel coordinates,
        preserving multiple occurrences of the same marker_id.
        """
        x0, y0 = (0, 0) if roi is None else roi[:2]
        sub = gray if roi is None else gray[roi[1]:roi[3], roi[0]:roi[2]]
        s = DETECT_SCALE
        if s >= 1.0:
            corners, ids = self.detect(sub)
            if ids is None:
                return []
            off = np.array([x0, y0], dtype=np.float32)
            return [(int(i), c.reshape(4, 2) + off) for c, i in zip(corners, ids.ravel().tolist())]

        if abs(s - 0.5) < 1e-6:
            # Fast 2x strided slice avoids slow INTER_AREA resampling on 2 MP frames
            small = np.ascontiguousarray(sub[::2, ::2])
            inv_s = 2.0
        else:
            small = cv2.resize(sub, None, fx=s, fy=s, interpolation=cv2.INTER_LINEAR)
            inv_s = 1.0 / s

        corners, ids = self.detect_scan(small)
        if ids is None or len(ids) == 0:
            return []

        pts = np.concatenate([c.reshape(-1, 2) for c in corners]) * inv_s + np.array([x0, y0], np.float32)
        pts = np.ascontiguousarray(pts.reshape(-1, 1, 2), dtype=np.float32)
        cv2.cornerSubPix(
            gray, pts, (SUBPIX_HALF_WIN, SUBPIX_HALF_WIN), (-1, -1),
            (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 8, 0.05),
        )
        return [(int(i), pts[4 * k:4 * k + 4].reshape(4, 2)) for k, i in enumerate(ids.ravel().tolist())]

    def _assign_detections(self, detections_2d, matched_tracks, claimed_centers, allow_new):
        for mid, c in detections_2d:
            center = c.mean(axis=0)
            side = float(np.ptp(c, axis=0).max())

            already_claimed = False
            for cmid, cpos, cside in claimed_centers:
                if cmid == mid and float(np.linalg.norm(center - cpos)) < 0.45 * max(side, cside):
                    already_claimed = True
                    break
            if already_claimed:
                continue

            best_uid = None
            best_dist = max(1.5 * side, 60.0 * RES_SCALE)
            for uid, trk in self.tracks.items():
                if uid in matched_tracks or trk.marker_id != mid:
                    continue
                d = float(np.linalg.norm(center - trk.predicted_center()))
                if d < best_dist:
                    best_dist = d
                    best_uid = uid

            if best_uid is not None:
                matched_tracks[best_uid] = c
                claimed_centers.append((mid, center, side))
            elif allow_new:
                new_uid = self._next_uid
                self._next_uid += 1
                self.tracks[new_uid] = Track(mid, c)
                matched_tracks[new_uid] = c
                claimed_centers.append((mid, center, side))

    def detect_markers(self, gray):
        """Return [(marker_id, corners (4, 2) float32), ...] for all visible tag instances."""
        matched_tracks = {}
        claimed_centers = []

        # 1. Merge overlapping ROIs so stacked boxes are scanned once per frame
        raw_rois = []
        for trk in self.tracks.values():
            roi = trk.search_roi()
            if roi[2] - roi[0] >= 16 and roi[3] - roi[1] >= 16:
                raw_rois.append(roi)
        self.rois = merge_overlapping_rois(raw_rois)

        for roi in self.rois:
            self._assign_detections(self.detect_region(gray, roi), matched_tracks, claimed_centers, allow_new=False)

        # 2. Periodic full-frame scan to discover new tag instances / recover lost ones
        visible_ids = {self.tracks[uid].marker_id for uid in matched_tracks}
        expected = set(OBJECT_IDS) if OBJECT_IDS is not None else {t.marker_id for t in self.tracks.values()}
        missing_object = bool(expected - visible_ids)
        every = LOST_SCAN_EVERY if missing_object else FULL_SCAN_EVERY

        if not self.tracks or self.since_full + 1 >= every:
            self.since_full = 0
            self.n_scans += 1
            self._assign_detections(self.detect_region(gray), matched_tracks, claimed_centers, allow_new=True)
        else:
            self.since_full += 1

        # 3. Update matched tracks and age out lost ones
        for uid in list(self.tracks):
            if uid in matched_tracks:
                self.tracks[uid].update(matched_tracks[uid])
            else:
                self.tracks[uid].lost += 1
                if self.tracks[uid].lost > MAX_LOST_FRAMES:
                    del self.tracks[uid]

        visible = [(self.tracks[uid].marker_id, self.tracks[uid].corners) for uid in matched_tracks]
        visible.sort(key=lambda item: (not is_object(item[0]), item[0], float(item[1][:, 1].mean())))
        return visible

    def process(self, gray):
        found = self.detect_markers(gray)
        detections = []
        for marker_id, corners_2d in found:
            c = corners_2d.reshape(1, 4, 2)
            ok, rvec, tvec = cv2.solvePnP(
                self.obj_points,
                c[0],
                self.mtx,
                self.dst,
                flags=cv2.SOLVEPNP_IPPE_SQUARE,
            )
            if not ok:
                continue
            tx, ty, tz = float(tvec[0, 0]), float(tvec[1, 0]), float(tvec[2, 0])
            if not (0.02 < tz < MAX_VALID_DISTANCE):
                continue
            detections.append((int(marker_id), tx, ty, tz, rvec, tvec, c))
        return detections


def object_pair_distance(detections):
    """Return (id_a, id_b, distance_m) between two object tags, even if they share the same ID."""
    if OBJECT_IDS is not None and len(OBJECT_IDS) >= 2 and OBJECT_IDS[0] != OBJECT_IDS[1]:
        pos = {d[0]: np.array(d[1:4]) for d in detections if d[0] in OBJECT_IDS[:2]}
        if len(pos) < 2:
            return None
        id_a, id_b = OBJECT_IDS[0], OBJECT_IDS[1]
        return id_a, id_b, float(np.linalg.norm(pos[id_a] - pos[id_b]))

    obj_dets = [d for d in detections if is_object(d[0])]
    if len(obj_dets) < 2:
        return None
    a, b = obj_dets[0], obj_dets[1]
    return a[0], b[0], float(np.linalg.norm(np.array(a[1:4]) - np.array(b[1:4])))


def stream_encoder_worker(mtx, dst, cx, cy, show_dt=False):
    """Background thread that converts YUV->BGR, annotates, and encodes JPEGs off the hot loop."""
    global latest_jpeg, jpeg_seq, latest_raw_packet
    interval = 1.0 / STREAM_FPS
    mtx_s = np.array(mtx, dtype=np.float64).copy()
    mtx_s[:2] *= STREAM_SCALE
    cx, cy = int(round(cx * STREAM_SCALE)), int(round(cy * STREAM_SCALE))

    while running:
        if stream_clients == 0 and latest_jpeg is not None:
            time.sleep(0.05)
            continue

        with raw_lock:
            packet = latest_raw_packet
            latest_raw_packet = None

        if packet is None:
            time.sleep(0.005)
            continue

        yuv_frame, detections, fps, dt_ms, max_dt_ms, rois = packet
        if STREAM_COLOR:
            full = cv2.cvtColor(yuv_frame, cv2.COLOR_YUV2BGR_I420)[:FRAME_H, :FRAME_W]
        else:
            full = cv2.cvtColor(yuv_frame[:FRAME_H, :FRAME_W], cv2.COLOR_GRAY2BGR)
        vis = cv2.resize(full, None, fx=STREAM_SCALE, fy=STREAM_SCALE, interpolation=cv2.INTER_LINEAR)
        sx = STREAM_SCALE

        cv2.line(vis, (cx - 12, cy), (cx + 12, cy), (180, 180, 180), 1)
        cv2.line(vis, (cx, cy - 12), (cx, cy + 12), (180, 180, 180), 1)
        status = f"{fps:.1f} FPS" + (f" | dt={dt_ms:.1f}ms (max {max_dt_ms:.1f}ms)" if show_dt else "")
        cv2.putText(vis, status, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        for roi in rois:
            cv2.rectangle(vis, (int(roi[0] * sx), int(roi[1] * sx)),
                          (int(roi[2] * sx), int(roi[3] * sx)), (255, 255, 0), 1)

        for idx, (mid, tx, ty, tz, rvec, tvec, c) in enumerate(detections):
            obj = is_object(mid)
            roll, pitch, yaw = pose_angles_deg(rvec)
            cv2.aruco.drawDetectedMarkers(vis, [(c * sx).astype(np.float32)], np.array([[mid]]),
                                          (0, 255, 0) if obj else (160, 160, 160))
            draw_labeled_axes(vis, mtx_s, dst, rvec, tvec, MARKER_SIDE_LENGTH * 0.75)
            hud = (f"{'OBJ' if obj else 'ref'} {mid:02d}: X={tx:+.2f} Y={ty:+.2f} Z={tz:.2f}m"
                   f" | R={roll:+.0f} P={pitch:+.0f} Y={yaw:+.0f}")
            cv2.putText(vis, hud, (10, 50 + idx * 24), cv2.FONT_HERSHEY_SIMPLEX, 0.52,
                        (0, 255, 255) if obj else (200, 200, 200), 2)

        pair = object_pair_distance(detections)
        if pair is not None:
            id_a, id_b, dist = pair
            cv2.putText(vis, f"dist ID{id_a}-ID{id_b} = {dist:.3f} m",
                        (10, vis.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        ok, buf = cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            with jpeg_lock:
                latest_jpeg = buf.tobytes()
                jpeg_seq += 1

        time.sleep(interval)


def main():
    global latest_raw_packet, running
    from picamera2 import Picamera2

    parser = argparse.ArgumentParser()
    parser.add_argument("--calib", default=CALIBRATION_FILE,
                        help="calibration .yml/.yaml (relative paths are looked up next to this script)")
    parser.add_argument("--show-dt", "--dt", action="store_true",
                        help="print elapsed time (ms) between consecutive frame updates")
    parser.add_argument("--camera-display", action="store_true", help="serve the annotated MJPEG preview")
    parser.add_argument("--camera-port", type=int, default=STREAM_PORT)
    args = parser.parse_args()
    script_dir = os.path.dirname(os.path.abspath(__file__))
    calib_path = args.calib if os.path.isabs(args.calib) else os.path.join(script_dir, args.calib)
    mtx, dst = load_calibration(calib_path)
    cx, cy = int(round(mtx[0, 2])), int(round(mtx[1, 2]))

    if abs(mtx[0, 2] - FRAME_W / 2) > 0.2 * FRAME_W or abs(mtx[1, 2] - FRAME_H / 2) > 0.2 * FRAME_H:
        print(f"[WARN] Calibration principal point ({mtx[0, 2]:.0f}, {mtx[1, 2]:.0f}) is far from the "
              f"centre of a {FRAME_W}x{FRAME_H} frame: was calibration_chessboard.yaml made at this "
              f"resolution? Poses will be wrong otherwise.")

    tracker = MarkerTracker(mtx, dst)
    print(f"[INFO] {FRAME_W}x{FRAME_H}, minMarkerPerimeterRate={tracker.params.minMarkerPerimeterRate:.3f}, "
          f"adaptive window {tracker.params.adaptiveThreshWinSizeMin} (scan: "
          f"{tracker.params_scan.adaptiveThreshWinSizeMin}), detect scale {DETECT_SCALE}, "
          f"objects={OBJECT_IDS}")

    server = None
    if args.camera_display:
        server = ThreadingHTTPServer(("0.0.0.0", args.camera_port), StreamHandler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        threading.Thread(target=stream_encoder_worker, args=(mtx, dst, cx, cy, args.show_dt), daemon=True).start()
        print(f"[STREAM] Live preview: http://10.3.141.1:{args.camera_port}")

    picam2 = Picamera2()
    config = picam2.create_preview_configuration(
        main={"size": (FRAME_W, FRAME_H), "format": "YUV420"},
        buffer_count=4,
        controls={"FrameRate": CAMERA_FPS, "ExposureTime": EXPOSURE_TIME_US},
    )
    picam2.configure(config)
    picam2.start()
    time.sleep(0.2)

    try:
        sensor = picam2.camera_configuration().get("sensor", {})
        frame_us = picam2.capture_metadata().get("FrameDuration")
        print(f"[CAM] sensor mode: {sensor} | frame duration: {frame_us} us "
              f"(~{1e6 / frame_us:.0f} FPS max)" if frame_us else f"[CAM] sensor mode: {sensor}")
    except Exception as exc:
        print(f"[CAM] could not read sensor info: {exc}")

    print(f"[INFO] Tracking '{ARUCO_DICT_NAME}' (size={MARKER_SIDE_LENGTH*100:.1f} cm). Press Ctrl+C to stop.\n")

    last_print = 0.0
    prev_update = time.perf_counter()
    fps = 0.0
    avg_dt_ms = 0.0
    max_dt_ms = 0.0
    max_reset_t = prev_update

    try:
        while True:
            t_cap0 = time.perf_counter()
            yuv = picam2.capture_array()
            t_cap1 = time.perf_counter()

            gray = yuv[:FRAME_H, :FRAME_W]
            detections = tracker.process(gray)
            t_done = time.perf_counter()

            dt_s = max(t_done - prev_update, 1e-6)
            prev_update = t_done
            dt_ms = dt_s * 1000.0
            cap_ms = (t_cap1 - t_cap0) * 1000.0
            proc_ms = (t_done - t_cap1) * 1000.0

            inst_fps = 1.0 / dt_s
            fps = inst_fps if fps == 0.0 else fps + 0.05 * (inst_fps - fps)
            avg_dt_ms = dt_ms if avg_dt_ms == 0.0 else avg_dt_ms + 0.05 * (dt_ms - avg_dt_ms)

            if (t_done - max_reset_t) >= 2.0:
                max_dt_ms = dt_ms
                max_reset_t = t_done
            elif dt_ms > max_dt_ms:
                max_dt_ms = dt_ms

            if args.show_dt:
                print(
                    f"[DT] dt={dt_ms:5.1f} ms (cap={cap_ms:4.1f} ms, aruco={proc_ms:4.1f} ms) | "
                    f"avg={avg_dt_ms:5.1f} ms | max_2s={max_dt_ms:5.1f} ms | tags={len(detections)}"
                )

            if detections and (t_done - last_print) >= PRINT_INTERVAL:
                last_print = t_done
                for mid, tx, ty, tz, rvec, _, _ in detections:
                    if not is_object(mid) and not PRINT_REFERENCE_TAGS:
                        continue
                    roll, pitch, yaw = pose_angles_deg(rvec)
                    print(
                        f"[{fps:5.1f} FPS] {'OBJ' if is_object(mid) else 'ref'} {mid:02d} | "
                        f"Pos: X={tx:+6.3f}m  Y={ty:+6.3f}m  Z={tz:6.3f}m | "
                        f"Rot: R={roll:+6.1f}°  P={pitch:+6.1f}°  Y={yaw:+6.1f}°"
                    )
                pair = object_pair_distance(detections)
                if pair is not None:
                    id_a, id_b, dist = pair
                    print(f"[{fps:5.1f} FPS] distance ID{id_a}-ID{id_b} = {dist:.3f} m")

            if args.camera_display and (stream_clients > 0 or latest_jpeg is None):
                with raw_lock:
                    if latest_raw_packet is None:
                        latest_raw_packet = (yuv, detections, fps, dt_ms, max_dt_ms, list(tracker.rois))

    except KeyboardInterrupt:
        print("\n[INFO] Stopping pose estimator...")
    finally:
        running = False
        if server is not None:
            server.shutdown()
        picam2.stop()


if __name__ == "__main__":
    main()