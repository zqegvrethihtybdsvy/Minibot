"""Operator-stepped minibot mission. Place at the root of Ip_show.

Defaults use a 100 mm camera setback and a 70 mm box tag.
Distances internally are metres, angles radians, time monotonic seconds.
Robot frame: +X forward, +Y left. Camera assumed level and centred unless
mount options are supplied. Tags must be flush on upright box faces, with
the lowest box tag visible when learning the stack. Leave the staging
waypoints, retreat path and central docking corridor clear.

GPIO/SPI, RPLIDAR and Picamera2 each belong to a separate persistent worker.
The main process opens the two LED modules only after the workers fork."""

import argparse
import math

STAGING_STANDOFF_MM = 480

# 10 grey-zone rectangles: (name, (cx_mm, cy_mm), (half_w_mm, half_h_mm), inward_normal_or_None)
# Lateral slots (8) have a fixed inward normal away from the Y = +/-1000 mm border walls.
# Central slots (2) use None so the approach normal points toward the robot's side of the table.
x_start = 50 #mm
BOX_SLOTS_MM = (
    # 4 Top lateral slots (Y = +950 mm)
    ("top_left_outer",     (750,   950), (160, 95), (0.0, -1.0)),
    ("top_left_inner",     (1250,  950), (160, 95), (0.0, -1.0)),
    ("top_right_inner",    (1750,  950), (160, 95), (0.0, -1.0)),
    ("top_right_outer",    (2250,  950), (160, 95), (0.0, -1.0)),
    # 4 Bottom lateral slots (Y = -950 mm)
    ("bottom_left_outer",  (750,  -950), (160, 95), (0.0,  1.0)),
    ("bottom_left_inner",  (1250, -950), (160, 95), (0.0,  1.0)),
    ("bottom_right_inner", (1750, -950), (160, 95), (0.0,  1.0)),
    ("bottom_right_outer", (2250, -950), (160, 95), (0.0,  1.0)),
    # 2 Middle playground slots
    ("center_top",         (1500,  250), (180, 140), None),
    ("center_bottom",      (1500, -250), (180, 140), None),
)

FIRST_STACK_MM = (770, 950)
FIRST_STAGING_MM = (FIRST_STACK_MM[0], FIRST_STACK_MM[1] - STAGING_STANDOFF_MM)


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--bumper-setback-mm", type=float, default=900, help="measured forward distance from lens to front bumper plane")
    p.add_argument("--tag-side-mm", type=float, default=70, help="measured black square side on the boxes")
    p.add_argument("--box-ids", nargs="+", type=int, default=[13], help="box face IDs (default 13), same size")
    p.add_argument("--first-waypoint-mm", nargs=2, type=float, default=FIRST_STAGING_MM, metavar=("X", "Y"))
    p.add_argument("--first-view-deg", type=float, default=90, help="initial search heading at first station")
    p.add_argument("--camera-forward-mm", type=float, default=0, help="lens forward of axle midpoint")
    p.add_argument("--camera-left-mm", type=float, default=0, help="lens left of chassis centreline")
    p.add_argument("--camera-yaw-deg", type=float, default=0, help="optical axis yaw, left positive")
    p.add_argument("--camera-pitch-up-deg", type=float, default=-8, help="optical axis elevation, up positive")
    p.add_argument("--camera-roll-deg", type=float, default=0, help="right-hand rotation about chassis forward")
    p.add_argument("--bumper-half-width-mm", type=float, default=0,
                   help="distance from centreline to bumper corner (default 0 measures at front centre)")
    for side in ("left", "right"):
        p.add_argument(f"--reverse-{side}-pi", type=float, nargs=2, metavar=("KP", "KI"),
                       help=f"measured reverse gains for {side} wheel (default: its PID.py gains)")
    p.add_argument("--camera-display", action="store_true", help="serve annotated camera preview during steps 8–11")
    p.add_argument("--camera-port", type=int, default=8050)
    p.add_argument("--map-port", type=int, default=8050)
    p.add_argument("--show-coordinates", action="store_true", help="label detected beacon X/Y in mm on the map and GIF")
    p.add_argument("--record", action="store_true", help="save raw scans, table map JSON and a replay GIF")
    p.add_argument("--output-dir", default="runs", help="parent directory for timestamped recordings")
    cfg = p.parse_args(argv)
    if not all(1 <= port <= 65535 for port in (cfg.camera_port, cfg.map_port)):
        p.error("HTTP ports must be between 1 and 65535")
    for value in vars(cfg).values():
        vals = value if isinstance(value, (tuple, list)) else (value,)
        if any(isinstance(v, float) and not math.isfinite(v) for v in vals):
            p.error("all measurements must be finite")
    if min(cfg.tag_side_mm, cfg.bumper_setback_mm) <= 0 or cfg.bumper_half_width_mm < 0:
        p.error("tag side and setback must be positive; half-width must be nonnegative")
    if any(v < 0 or v >= 100 for v in cfg.box_ids):
        p.error("box IDs must belong to DICT_4X4_100 (0..99)")
    if any(v < 0 for gains in (cfg.reverse_left_pi, cfg.reverse_right_pi) if gains for v in gains):
        p.error("PI gains must be nonnegative")
    x, y = cfg.first_waypoint_mm
    if not (0 <= x <= 3000 and -1000 <= y <= 1000):
        p.error("first waypoint is outside the 3000 x 2000 mm table")
    return cfg
