"""Camera acquisition, ArUco geometry and bottom-box tracking."""

from contextlib import ExitStack
from dataclasses import dataclass
import math
import queue

from time import monotonic as clock

from . import ipc
from .geometry import rad, rotate, transform, wrap
from .ipc import pin
from .project import ROOT, load_project_module


@dataclass(frozen=True)
class Tag:
    mid: int
    forward: float     # axle origin
    left: float
    up: float          # relative to lens height
    inward: float      # yaw of approach normal in chassis frame
    gap: float         # nearest front bumper clearance along chassis +X


def camera_to_body(x, y, z, cfg):
    f, l, u = z, -x, -y
    l, u = rotate(l, u, rad(cfg.camera_roll_deg))
    f, u = rotate(f, u, rad(cfg.camera_pitch_up_deg))
    f, l = rotate(f, l, rad(cfg.camera_yaw_deg))
    return f, l, u


def tag_geometry(mid, translation, normal, cfg):
    if not all(math.isfinite(v) for v in (*translation, *normal)):
        return None
    if translation[2] <= 0.05:
        return None  # reject planar solvePnP ghost solution behind the camera
    f, l, u = camera_to_body(*translation, cfg)
    nf, nl, nu = camera_to_body(*normal, cfg)
    if nf > -0.45 or abs(nu) > math.sin(rad(30)) or sum(v*w for v, w in zip(translation, normal)) >= 0:
        return None  # backside, nonvertical face or nearly edge-on solution
    f += cfg.camera_forward_mm/1000
    l += cfg.camera_left_mm/1000
    gap = f + l*nl/nf - (cfg.camera_forward_mm + cfg.bumper_setback_mm)/1000
    gap -= abs(nl/nf)*cfg.bumper_half_width_mm/1000
    return Tag(int(mid), float(f), float(l), float(u), float(math.atan2(-nl, -nf)), float(gap))


def box_tags(detections, tracker, cfg, cam):
    tags = []
    for mid, tx, ty, tz, rv, tv, corners in detections:
        if mid not in cfg.box_ids:
            continue
        pixels, _ = cam.cv2.projectPoints(tracker.obj_points, rv, tv, tracker.mtx, tracker.dst)
        residual = pixels.reshape(4, 2) - corners.reshape(4, 2)
        if cam.np.max(cam.np.linalg.norm(residual, axis=1)) > 2.5:
            continue
        normal = cam.cv2.Rodrigues(rv)[0][:, 2]
        tag = tag_geometry(mid, (tx, ty, tz), normal, cfg)
        if tag is not None:
            tags.append(tag)
    return tags


def start_preview(stack, cam, port, mtx, dst):
    import logging
    from threading import Thread
    from http.server import ThreadingHTTPServer
    server = ThreadingHTTPServer(("0.0.0.0", port), cam.StreamHandler)
    web = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True)
    encoder = Thread(target=cam.stream_encoder_worker,
                     args=(mtx, dst, round(mtx[0, 2]), round(mtx[1, 2])), daemon=True)
    cam.running = True
    web.start()
    encoder.start()

    def close():
        cam.running = False
        server.shutdown()
        server.server_close()
        web.join()
        encoder.join()

    stack.callback(close)
    logging.info("Camera preview http://10.3.141.1:%d/", port)


def camera_session(cfg, seq):
    from picamera2 import Picamera2
    cam = load_project_module("minibot_aruco", "camera/multi_marker_camera.py")
    cam.cv2.setNumThreads(1)
    cam.MARKER_SIDE_LENGTH = cfg.tag_side_mm / 1000
    calib = cam.load_calibration(str(ROOT / "camera" / cam.CALIBRATION_FILE))
    tracker = cam.MarkerTracker(*calib)
    with ExitStack() as stack:
        camera = Picamera2()
        stack.callback(camera.close)
        camera.configure(camera.create_preview_configuration(
            main={"size": (cam.FRAME_W, cam.FRAME_H), "format": "YUV420"},
            buffer_count=4, queue=False,
            controls={"FrameRate": cam.CAMERA_FPS, "ExposureTime": cam.EXPOSURE_TIME_US}))
        camera.start()
        stack.callback(camera.stop)
        if cfg.camera_display:
            start_preview(stack, cam, cfg.camera_port, *calib)
        ipc.IPC.results.put((seq, "on"))
        previous = clock()
        while not ipc.IPC.stop.value:
            request = None
            try:
                request, action = ipc.IPC.vision.get(timeout=0.001 if cfg.camera_display else 0.1)
                if action == "off":
                    return request
                if action != "frame":
                    raise RuntimeError(f"Unexpected camera command: {action}")
            except queue.Empty:
                if not cfg.camera_display:
                    continue
            stamp = clock()
            yuv = camera.capture_array()
            detections = tracker.process(yuv[:cam.FRAME_H, :cam.FRAME_W])
            if request is not None:
                ipc.IPC.results.put((request, (stamp, box_tags(detections, tracker, cfg, cam))))
            if cfg.camera_display:
                dt = max(0.000001, stamp - previous)
                with cam.raw_lock:
                    cam.latest_raw_packet = (yuv, detections, 1/dt, dt*1000, dt*1000, list(tracker.rois))
            previous = stamp


def camera_worker(cpu, cfg):
    pin(cpu)
    while not ipc.IPC.stop.value:
        try:
            seq, action = ipc.IPC.vision.get(timeout=0.1)
        except queue.Empty:
            continue
        if action != "on":
            raise RuntimeError(f"Camera is off; unexpected command: {action}")
        closed = camera_session(cfg, seq)
        if closed is not None:
            ipc.IPC.results.put((closed, "off"))


def find_stack(tags):
    """One upright column in 3-D; reject adjacent columns and duplicate heights."""
    bottoms = []
    for base in sorted(tags, key=lambda t: t.up):
        column = [t for t in tags if math.hypot(t.forward-base.forward, t.left-base.left) < 0.065
                  and abs(wrap(t.inward-base.inward)) < rad(14)]
        column.sort(key=lambda t: t.up)
        levels = [t.up for t in column]
        if column[0] == base and all(b-a >= 0.045 for a, b in zip(levels, levels[1:])):
            bottoms.append(base)
    return bottoms[0] if len(bottoms) == 1 else None


@dataclass(frozen=True)
class BottomLock:
    mid: int
    up: float
    table_xy: tuple


def bottom_match(tags, learned, pose):
    # Height is invariant under planar chassis motion, even as the top tags
    # leave the image. Never substitute the next-highest identical ID.
    matches = [t for t in tags if t.mid == learned.mid and abs(t.up-learned.up) <= 0.030
               and math.dist(transform(pose, (t.forward, t.left)), learned.table_xy) <= 0.120]
    if len(matches) == 1:
        return matches[0]
    return None
