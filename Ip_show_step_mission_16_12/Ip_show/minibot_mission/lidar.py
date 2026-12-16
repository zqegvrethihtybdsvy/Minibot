"""RPLIDAR acquisition and global beacon localization."""

from contextlib import ExitStack
import itertools
import logging
import math
import statistics
import time

from time import monotonic as clock

from . import ipc
from .box_finder import BoxSlotTracker
from .geometry import on_table, rad, rotate, transform, wrap
from .ipc import MissionFault, fresh_put, pin, pose_of


SCAN_AGE = 0.65


def local_centres(scan, e):
    """Ungated local candidates. Use the same angle/range/mount calibration as the EKF."""
    points = []
    for quality, angle, dist in scan:
        r = 0.001 * dist * e.DIST_SCALE + e.DIST_OFFSET_M
        if quality <= 0 or not math.isfinite(angle) or not e.MIN_DIST_M <= r <= e.MAX_DIST_M:
            continue
        a = wrap(e.LIDAR_ANGLE_SIGN * (rad(angle) + e.LIDAR_YAW_OFFSET_RAD))
        points.append((a, r, r*math.cos(a), r*math.sin(a)))
    if not points:
        return []
    points.sort()
    clusters = [[points[0]]]
    for p in points[1:]:
        if math.dist(p[2:], clusters[-1][-1][2:]) > e.MAX_GAP_M:
            clusters.append([])
        clusters[-1].append(p)
    if len(clusters) > 1 and math.dist(clusters[-1][-1][2:], clusters[0][0][2:]) <= e.MAX_GAP_M:
        clusters[0] = clusters.pop() + clusters[0]

    centres = []
    for cluster in clusters:
        ranges = [p[1] for p in cluster]
        if len(cluster) < (1 if min(ranges) > 1.8 else 2):
            continue
        if max(ranges)-min(ranges) > e.MAX_RADIAL_SPREAD_M:
            continue
        if math.dist(cluster[0][2:], cluster[-1][2:]) > e.MAX_BEACON_WIDTH_M:
            continue
        a = math.atan2(sum(math.sin(p[0]) for p in cluster), sum(math.cos(p[0]) for p in cluster))
        r = statistics.median(ranges) + e.BEACON_RADIUS_M
        centres.append((r*math.cos(a) + e.LIDAR_OFFSET_X_M, r*math.sin(a) + e.LIDAR_OFFSET_Y_M))
    return centres


def fit_pose(local, world):
    """Least-squares proper planar rigid transform for labelled point pairs."""
    n = len(local)
    lx, ly = (sum(row[i] for row in local)/n for i in (0, 1))
    wx, wy = (sum(row[i] for row in world)/n for i in (0, 1))
    dot = cross = 0.0
    for (x, y), (u, v) in zip(local, world):
        dot += (x-lx)*(u-wx) + (y-ly)*(v-wy)
        cross += (x-lx)*(v-wy) - (y-ly)*(u-wx)
    yaw = math.atan2(cross, dot)
    dx, dy = rotate(lx, ly, yaw)
    return wx-dx, wy-dy, yaw


def same_pose(a, b):
    return math.dist(a[:2], b[:2]) <= 0.065 and abs(wrap(a[2]-b[2])) <= rad(4)


def global_fix(centres, e):
    """Try distance-compatible pairs, then seek an independent third match.
    Equally supported, distinct in-table poses are genuinely ambiguous.
    """
    if not 2 <= len(centres) <= 64:
        return None
    beacons = tuple(e.KNOWN_BEACONS_M.values())
    solutions = {2: [], 3: []}
    for i, j in itertools.combinations(range(len(centres)), 2):
        pair = (centres[i], centres[j])
        for a, b, c in itertools.permutations(beacons):
            if abs(math.dist(*pair)-math.dist(a, b)) > 0.065:
                continue
            pose = fit_pose(pair, (a, b))
            if on_table(e, *pose[:2]):
                solutions[2].append(pose)
            for k, extra in enumerate(centres):
                if k in (i, j) or math.dist(transform(pose, extra), c) > 0.11:
                    continue
                local, world = (*pair, extra), (a, b, c)
                fit = fit_pose(local, world)
                worst = max(math.dist(transform(fit, p), q) for p, q in zip(local, world))
                if on_table(e, *fit[:2]) and worst <= 0.045:
                    solutions[3].append(fit)
    candidates = solutions[3] or solutions[2]
    if candidates and all(same_pose(candidates[0], p) for p in candidates[1:]):
        return candidates[0]
    return None


def select_express_mode(lidar):
    """Read firmware scan periods (Q8 microseconds) and Express packet types."""
    import struct
    rates = []
    matches = []
    for mode in range(lidar.get_scan_mode_count()):
        def config(key):
            response = lidar.get_lidar_conf(struct.pack("<IH", key, mode))
            if len(response) < 5 or struct.unpack_from("<I", response)[0] != key:
                raise IOError("Invalid RPLIDAR mode descriptor")
            return response[4:]
        period = struct.unpack_from("<I", config(0x71))[0] / 256
        if period <= 0:
            continue
        rate = 1e6 / period
        rates.append(round(rate))
        if config(0x75)[0] in (0x82, 0x84, 0x85) and abs(rate-8000) <= 400:
            matches.append((abs(rate-8000), mode, rate))
    if not matches:
        raise MissionFault(f"No advertised 8 kHz Express mode. Advertised rates: {rates} samples/s")
    _, mode, rate = min(matches)
    logging.info("LiDAR Express mode %d, nominal %.0f samples/s", mode, rate)
    return mode


def revolutions(measurements, stop):
    """Yield every received sample, labelling the first/last partial turns."""
    scan = []
    previous = None
    complete = False
    started = clock()
    for m in measurements:
        if len(scan) > 80 and (m.start_flag or m.angle < previous-180):
            boundary = clock()
            yield started, scan, complete
            scan, started, complete = [], boundary, True
        scan.append((int(m.quality), float(m.angle), float(m.distance)))
        previous = m.angle
        if len(scan) > 16000:
            raise IOError("Two seconds of LiDAR samples without a revolution boundary")
        if stop.value:
            break
    if scan:
        yield started, scan, False


def matched_observations(scan, pose, e):
    observations, local_points = e.extract_scan_features(scan, pose)
    best = {}
    for obs in observations:
        a, r = obs["bearing_rad"], obs["range_m"]
        local = (r*math.cos(a)+e.LIDAR_OFFSET_X_M, r*math.sin(a)+e.LIDAR_OFFSET_Y_M)
        point = transform(pose, local)
        name = min(e.KNOWN_BEACONS_M, key=lambda n: math.dist(point,e.KNOWN_BEACONS_M[n]))
        error = math.dist(point,e.KNOWN_BEACONS_M[name])
        if error <= e.BEACON_POCKET_RADIUS_M and (name not in best or error < best[name][0]):
            best[name] = (error, obs, point)
    return best, local_points


def make_frame(t, scan, pose, best, e, rate, complete):
    points, beacons = [], []
    mapped = all(math.isfinite(v) for v in pose)
    if mapped:
        sx, sy = transform(pose, (e.LIDAR_OFFSET_X_M, e.LIDAR_OFFSET_Y_M))
        for quality, angle, distance in scan:
            r = distance * 0.001 * e.DIST_SCALE + e.DIST_OFFSET_M
            if distance <= 0 or quality <= 0:
                continue
            a = pose[2] + e.LIDAR_ANGLE_SIGN * (rad(angle)+e.LIDAR_YAW_OFFSET_RAD)
            points.append([round(1000*(sx+r*math.cos(a))), round(1000*(sy+r*math.sin(a)))])
        for name, (_, obs, (x,y)) in best.items():
            beacons.append(dict(name=name, wx=round(1000*x), wy=round(1000*y),
                                distance_mm=round(1000*obs["range_m"]),
                                angle_deg=round(math.degrees(obs["bearing_rad"]),2)))
    return dict(t=round(t,4), pose=[round(1000*pose[0],1),round(1000*pose[1],1),pose[2]] if mapped else None,
                points=points, beacons=beacons, raw=scan, complete=complete, measured_hz=round(rate),
                status=f"Express | {len(beacons)} beacon candidates")


def lidar_session(cfg, e, output, start):
    from pyrplidar import PyRPlidar
    from .mapping import LiveMap
    e.hard_reset_serial_port(e.PORT_NAME, e.BAUDRATE)
    with ExitStack() as stack:
        lidar = PyRPlidar()
        lidar.connect(port=e.PORT_NAME, baudrate=e.BAUDRATE, timeout=3)
        stack.callback(lidar.disconnect)
        stack.callback(lidar.set_motor_pwm, 0)
        stack.callback(lidar.stop)
        mode = select_express_mode(lidar)
        lidar.set_motor_pwm(800)
        warm = clock()+1.2
        while clock()<warm:
            if ipc.IPC.stop.value:
                return
            time.sleep(0.03)
        source = lidar.start_scan_express(mode)()
        hits, previous, display = 0, None, None
        slot_tracker = BoxSlotTracker()
        count, mark, rate = 0, clock(), 0.0
        try:
            for stamp, scan, complete in revolutions(source, ipc.IPC.stop):
                now = clock()
                count += len(scan)
                if now-mark >= 5:
                    rate = count/(now-mark)
                    logging.info("LiDAR received %.0f samples/s", rate)
                    count, mark = 0, now
                pose = pose_of(ipc.IPC.pose)
                best = {}
                if complete and now-stamp <= SCAN_AGE:
                    if not math.isfinite(pose[0]):
                        fix = global_fix(local_centres(scan, e), e)
                        hits = hits+1 if fix and previous and same_pose(fix, previous) else int(fix is not None)
                        previous = fix
                        if hits >= 3:
                            fresh_put(ipc.IPC.scans, ("fix", stamp, fix))
                    else:
                        best, local_points = matched_observations(scan, pose, e)
                        fresh_put(ipc.IPC.scans, ("scan", stamp, [v[1] for v in best.values()]))
                        found_box = slot_tracker.update(local_points, pose)
                        if found_box is not None:
                            _, bx, by, sx, sy, view_deg = found_box
                            with ipc.IPC.stack_target.get_lock():
                                ipc.IPC.stack_target[:] = (bx, by, sx, sy, view_deg)
                else:
                    hits = 0
                if ipc.IPC.map_requested.is_set() and display is None:
                    display = LiveMap(cfg.map_port, cfg.show_coordinates)
                    ipc.IPC.map_open.set()
                elif display is not None and not ipc.IPC.map_requested.is_set():
                    display.close()
                    display = None
                    ipc.IPC.map_open.clear()
                if output or display:
                    frame = make_frame(now-start, scan, pose, best, e, rate, complete)
                    if output:
                        output.append(frame)
                    if display:
                        display.publish(frame)
        finally:
            if display:
                display.close()
            ipc.IPC.map_open.clear()
        if not ipc.IPC.stop.value:
            raise IOError("LiDAR stream ended")


def lidar_worker(cpu, cfg):
    from .mapping import Recording
    pin(cpu)
    import ekf_localizer as e
    start = clock()
    if not cfg.record:
        while not ipc.IPC.map_requested.wait(0.1):
            if ipc.IPC.stop.value:
                return
    with ExitStack() as stack:
        output = None
        if cfg.record:
            known = {n:[round(1000*x), round(1000*y)] for n,(x,y) in e.KNOWN_BEACONS_M.items()}
            output = Recording(cfg.run_dir/"run.json", known)
            stack.callback(output.close)
        for attempt in range(1,4):
            if ipc.IPC.stop.value:
                return
            try:
                return lidar_session(cfg, e, output, start)
            except (MissionFault, ImportError):
                raise
            except Exception:
                if ipc.IPC.stop.value:
                    return
                if attempt == 3 or math.isfinite(pose_of(ipc.IPC.pose)[0]):
                    raise
                logging.exception("LiDAR startup attempt %d failed; reopening scanner", attempt)
