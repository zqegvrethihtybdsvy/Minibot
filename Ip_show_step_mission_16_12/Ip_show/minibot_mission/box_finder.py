"""LiDAR detection of box stacks inside the 10 grey-zone rectangles."""

from collections import deque
import math
from statistics import median

from .config import BOX_SLOTS_MM, STAGING_STANDOFF_MM


WALL_EXCLUSION_MM = 35.0
BOX_HALF_DEPTH_MM = 50.0
MIN_CLUSTER_POINTS = 4
MAX_CLUSTER_SPAN_MM = 380.0


def _local_to_table_mm(pose_m, lx_m, ly_m):
    rx, ry, rtheta = pose_m
    c, s = math.cos(rtheta), math.sin(rtheta)
    wx_m = rx + (lx_m * c - ly_m * s)
    wy_m = ry + (lx_m * s + ly_m * c)
    return wx_m * 1000.0, wy_m * 1000.0


def detect_stack_in_slots(local_points, pose_m, slots=BOX_SLOTS_MM, standoff_mm=STAGING_STANDOFF_MM):
    """Return (slot_name, box_x_mm, box_y_mm, staging_x_mm, staging_y_mm, view_deg) or None."""
    if not local_points or not all(math.isfinite(v) for v in pose_m):
        return None

    rx_mm, ry_mm = pose_m[0] * 1000.0, pose_m[1] * 1000.0
    buckets = {name: [] for name, *_ in slots}

    for p in local_points:
        wx, wy = _local_to_table_mm(pose_m, p["lx"], p["ly"])
        # Ignore the 4 wooden border walls so empty lateral rectangles never trigger
        if not (WALL_EXCLUSION_MM <= wx <= 3000.0 - WALL_EXCLUSION_MM
                and -1000.0 + WALL_EXCLUSION_MM <= wy <= 1000.0 - WALL_EXCLUSION_MM):
            continue
        for name, (cx, cy), (hx, hy), _ in slots:
            if abs(wx - cx) <= hx and abs(wy - cy) <= hy:
                buckets[name].append((wx, wy))
                break

    candidates = []
    for name, (cx, cy), _, normal in slots:
        pts = buckets[name]
        if len(pts) < MIN_CLUSTER_POINTS:
            continue
        xs = [pt[0] for pt in pts]
        ys = [pt[1] for pt in pts]
        if math.hypot(max(xs) - min(xs), max(ys) - min(ys)) > MAX_CLUSTER_SPAN_MM:
            continue

        med_x = median(xs)
        med_y = median(ys)

        if normal is not None:
            nx, ny = normal
        else:
            dx_r = rx_mm - cx
            dy_r = ry_mm - cy
            if abs(dx_r) >= abs(dy_r):
                nx, ny = (math.copysign(1.0, dx_r), 0.0)
            else:
                nx, ny = (0.0, math.copysign(1.0, dy_r))

        box_x = med_x - nx * BOX_HALF_DEPTH_MM
        box_y = med_y - ny * BOX_HALF_DEPTH_MM

        # Place staging waypoint 420 mm in front of the actual LiDAR-measured box face
        face_standoff_mm = 420.0
        staging_x = max(120.0, min(2880.0, med_x + nx * face_standoff_mm))
        staging_y = max(-880.0, min(880.0, med_y + ny * face_standoff_mm))
        view_deg = math.degrees(math.atan2(-ny, -nx))
        robot_dist = math.hypot(box_x - rx_mm, box_y - ry_mm)
        candidates.append((robot_dist, -len(pts), name, box_x, box_y, staging_x, staging_y, view_deg))

    if not candidates:
        return None

    # Pick the closest valid stack to the robot
    candidates.sort()
    _, _, name, bx, by, sx, sy, view_deg = candidates[0]
    return name, bx, by, sx, sy, view_deg


class BoxSlotTracker:
    """Smooths detections across recent LiDAR scans and locks the dominant slot."""
    def __init__(self, history_len=9):
        self.history = deque(maxlen=history_len)
        self.best_slot = None

    def update(self, local_points, pose_m):
        det = detect_stack_in_slots(local_points, pose_m)
        if det is None:
            return None
        self.history.append(det)
        if len(self.history) < 3:
            return None

        counts = {}
        for item in self.history:
            counts[item[0]] = counts.get(item[0], 0) + 1
        winner, hits = max(counts.items(), key=lambda kv: kv[1])
        if hits < 3:
            return None

        matching = [item for item in self.history if item[0] == winner]
        self.best_slot = winner
        return (
            winner,
            median(m[1] for m in matching),
            median(m[2] for m in matching),
            median(m[3] for m in matching),
            median(m[4] for m in matching),
            median(m[5] for m in matching),
        )