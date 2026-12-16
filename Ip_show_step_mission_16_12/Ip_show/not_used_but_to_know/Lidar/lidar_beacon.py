import io
import sys
import time
import math
import random
import logging
import threading
from itertools import permutations
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from statistics import median

import serial
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches

try:
    from pyrplidar import PyRPlidar
    HAS_PYRPLIDAR = True
except ImportError:
    HAS_PYRPLIDAR = False

from rplidar import RPLidar, RPLidarException

logging.basicConfig(level=logging.WARNING)

PORT_NAME = '/dev/ttyUSB0'
BAUDRATE = 115200
WEB_PORT = 8050

# Passer à True (ou lancer avec --sim) pour tester le déplacement aléatoire sans LiDAR physique
SIMULATE_RANDOM_MOTION = ("--sim" in sys.argv)

# --- FRÉQUENCE D'ÉCHANTILLONNAGE & VITESSE MOTEUR LIDAR ---
USE_EXPRESS_8KHZ = True     # True = mode Express ~8000 pts/s (vs ~2000 pts/s en mode standard)
MOTOR_PWM = 800             # 0..1023 : 660 (~5.5 Hz, ~1450 pts/tour), 800 (~7.5 Hz, ~1050 pts/tour), 1023 (~10 Hz, ~800 pts/tour)

# --- ORIENTATION & CALIBRATION LIDAR ---
YAW_OFFSET_DEG = 180.0      # LiDAR monté à l'envers : +180° remet l'avant du robot vers +X
ANGLE_SIGN = -1.0           # Sens trigonométrique (+X avant, +Y gauche)
BEACON_RADIUS_MM = 40.0     # Rayon balise Eurobot (diamètre 80 mm)
DIST_SCALE = 1.0

# --- GÉOMÉTRIE DE LA TABLE (3000 x 2000 mm) & BALISES FIXES ---
TABLE_X_MIN, TABLE_X_MAX = 0.0, 3000.0
TABLE_Y_MIN, TABLE_Y_MAX = -1000.0, 1000.0
OUTER_BEACON_MARGIN_MM = 250.0

# Coordonnées fixes des 3 balises dans le repère table (Y centré en [-1000, +1000])
KNOWN_BEACONS = [
    (-100.0, -950.0),   # Balise arrière droite
    (-100.0,  950.0),   # Balise arrière gauche (1950 mm depuis Y=-1000)
    (3100.0,    0.0),   # Balise opposée centrale
]

# Pose initiale estimée du robot (mm, rad)
INIT_ROBOT_X_MM = 0.0
INIT_ROBOT_Y_MM = 0.0
INIT_ROBOT_THETA_RAD = 0.0

# --- PARAMÈTRES DE DÉTECTION & D'APPARIEMENT ---
MIN_DIST_MM = 100
MAX_DIST_MM = 3600
MAX_GAP_MM = 75
MAX_BEACON_WIDTH_MM = 145
MAX_RADIAL_SPREAD_MM = 85
MAX_MATCH_DIST_MM = 550.0   # Rayon max d'association autour d'une balise connue

_state_lock = threading.Lock()
_estimated_pose = [INIT_ROBOT_X_MM, INIT_ROBOT_Y_MM, INIT_ROBOT_THETA_RAD]
_true_sim_pose = None       # Renseigné uniquement en mode --sim
_trajectory_mm = [(INIT_ROBOT_X_MM, INIT_ROBOT_Y_MM)]
_latest_matched_beacons = []
_latest_points = []
_loc_status = "Initialisation..."
_sample_rate_hz = 0.0
_scan_rate_hz = 0.0
_active_mode_label = "8 kHz Express" if (USE_EXPRESS_8KHZ and HAS_PYRPLIDAR) else "2 kHz Standard"

_png_lock = threading.Lock()
_latest_png = None
_stop_event = threading.Event()


def wrap_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def local_to_table(rx: float, ry: float, rtheta: float, lx: float, ly: float):
    c, s = math.cos(rtheta), math.sin(rtheta)
    wx = rx + (lx * c - ly * s)
    wy = ry + (lx * s + ly * c)
    return wx, wy


def table_to_local(rx: float, ry: float, rtheta: float, wx: float, wy: float):
    dx, dy = wx - rx, wy - ry
    c, s = math.cos(rtheta), math.sin(rtheta)
    lx = dx * c + dy * s
    ly = -dx * s + dy * c
    return lx, ly


# ==============================================================================
# 1. DÉTECTION DES BALISES EN REPÈRE LOCAL & LOCALISATION DU ROBOT
# ==============================================================================
def extract_local_clusters_and_points(scan, est_rx: float, est_ry: float, est_rtheta: float, high_density: bool = True):
    """
    Regroupe les points LiDAR dans le repère local du robot (indépendant de sa pose)
    et extrait les candidats balises cylindriques.
    """
    local_points = []

    for quality, raw_angle, raw_dist in scan:
        if quality <= 0 or not (MIN_DIST_MM <= raw_dist <= MAX_DIST_MM):
            continue

        cal_dist = raw_dist * DIST_SCALE
        if cal_dist < MIN_DIST_MM:
            continue

        angle_deg = (raw_angle + YAW_OFFSET_DEG) % 360.0
        rad = math.radians(ANGLE_SIGN * angle_deg)
        lx = cal_dist * math.cos(rad)
        ly = cal_dist * math.sin(rad)

        local_points.append({
            "angle_deg": angle_deg,
            "rad": rad,
            "cal_dist": cal_dist,
            "lx": lx,
            "ly": ly,
        })

    if not local_points:
        return [], []

    local_points.sort(key=lambda p: p["angle_deg"])

    # Clustering par proximité 2D dans le repère du robot
    clusters = []
    current_cluster = [local_points[0]]
    for p in local_points[1:]:
        prev = current_cluster[-1]
        if math.hypot(p["lx"] - prev["lx"], p["ly"] - prev["ly"]) <= MAX_GAP_MM:
            current_cluster.append(p)
        else:
            clusters.append(current_cluster)
            current_cluster = [p]
    clusters.append(current_cluster)

    if len(clusters) > 1:
        first_p, last_p = clusters[0][0], clusters[-1][-1]
        if math.hypot(first_p["lx"] - last_p["lx"], first_p["ly"] - last_p["ly"]) <= MAX_GAP_MM:
            clusters[0].extend(clusters.pop())

    candidates = []
    for cluster in clusters:
        front_ref = min(p["cal_dist"] for p in cluster)
        inliers = [p for p in cluster if (p["cal_dist"] - front_ref) <= MAX_RADIAL_SPREAD_MM]

        # À 8 kHz, même à 3,1 m une balise reçoit 4 à 7 rayons -> rejet strict du bruit isolé (min_pts=2)
        min_pts = 2 if high_density else (1 if front_ref > 1800.0 else 2)
        if len(inliers) < min_pts:
            continue

        width = math.hypot(inliers[0]["lx"] - inliers[-1]["lx"], inliers[0]["ly"] - inliers[-1]["ly"])
        radial_spread = max(p["cal_dist"] for p in inliers) - front_ref

        if width <= MAX_BEACON_WIDTH_MM and radial_spread <= MAX_RADIAL_SPREAD_MM:
            center_dist = median(p["cal_dist"] for p in inliers) + BEACON_RADIUS_MM
            ux = sum(math.cos(p["rad"]) for p in inliers)
            uy = sum(math.sin(p["rad"]) for p in inliers)
            center_rad = math.atan2(uy, ux)
            center_angle_deg = (ANGLE_SIGN * math.degrees(center_rad)) % 360.0

            lx = center_dist * math.cos(center_rad)
            ly = center_dist * math.sin(center_rad)
            pred_wx, pred_wy = local_to_table(est_rx, est_ry, est_rtheta, lx, ly)

            candidates.append({
                "distance_mm": center_dist,
                "angle_deg": center_angle_deg,
                "rad": center_rad,
                "lx": lx,
                "ly": ly,
                "pred_wx": pred_wx,
                "pred_wy": pred_wy,
            })

    return candidates, local_points


def match_candidates_to_known_beacons(candidates):
    """
    Associe au plus 3 candidats détectés aux 3 balises fixes KNOWN_BEACONS (1-à-1)
    en vérifiant la proximité et la cohérence des distances inter-balises.
    """
    if not candidates:
        return []

    filtered = []
    for c in candidates:
        min_d = min(math.hypot(c["pred_wx"] - bx, c["pred_wy"] - by) for bx, by in KNOWN_BEACONS)
        if min_d <= MAX_MATCH_DIST_MM:
            filtered.append((min_d, c))

    filtered.sort(key=lambda item: item[0])
    filtered_cands = [item[1] for item in filtered[:3]]
    m = len(filtered_cands)
    if m == 0:
        return []

    best_score = float("inf")
    best_pairs = []

    for beacon_indices in permutations(range(len(KNOWN_BEACONS)), m):
        geom_err = 0.0
        valid_geom = True
        for i in range(m):
            for j in range(i + 1, m):
                d_meas = math.hypot(
                    filtered_cands[i]["lx"] - filtered_cands[j]["lx"],
                    filtered_cands[i]["ly"] - filtered_cands[j]["ly"],
                )
                bx1, by1 = KNOWN_BEACONS[beacon_indices[i]]
                bx2, by2 = KNOWN_BEACONS[beacon_indices[j]]
                d_true = math.hypot(bx1 - bx2, by1 - by2)
                err = abs(d_meas - d_true)
                if err > 250.0:
                    valid_geom = False
                    break
                geom_err += err
            if not valid_geom:
                break

        if not valid_geom:
            continue

        pos_err = sum(
            math.hypot(
                filtered_cands[i]["pred_wx"] - KNOWN_BEACONS[beacon_indices[i]][0],
                filtered_cands[i]["pred_wy"] - KNOWN_BEACONS[beacon_indices[i]][1],
            )
            for i in range(m)
        )
        score = pos_err + 1.5 * geom_err
        if score < best_score:
            best_score = score
            best_pairs = [(filtered_cands[i], beacon_indices[i]) for i in range(m)]

    return best_pairs


def solve_procrustes_2d(pairs):
    """Alignement rigide 2D exact (Kabsch/Procrustes) pour N >= 2 balises appariées."""
    n = len(pairs)
    mean_lx = sum(c["lx"] for c, _ in pairs) / n
    mean_ly = sum(c["ly"] for c, _ in pairs) / n
    mean_wx = sum(KNOWN_BEACONS[idx][0] for _, idx in pairs) / n
    mean_wy = sum(KNOWN_BEACONS[idx][1] for _, idx in pairs) / n

    c_sum = 0.0
    s_sum = 0.0
    for cand, idx in pairs:
        dlx = cand["lx"] - mean_lx
        dly = cand["ly"] - mean_ly
        wx, wy = KNOWN_BEACONS[idx]
        dwx = wx - mean_wx
        dwy = wy - mean_wy
        c_sum += dlx * dwx + dly * dwy
        s_sum += dlx * dwy - dly * dwx

    theta = math.atan2(s_sum, c_sum)
    rx = mean_wx - (mean_lx * math.cos(theta) - mean_ly * math.sin(theta))
    ry = mean_wy - (mean_lx * math.sin(theta) + mean_ly * math.cos(theta))
    return rx, ry, wrap_angle(theta)


def estimate_robot_pose(pairs, prev_rx: float, prev_ry: float, prev_rtheta: float):
    """
    Calcule la pose (rx, ry, rtheta) du robot selon le nombre de balises visibles (0, 1, 2 ou 3).
    """
    n = len(pairs)

    if n == 0:
        return prev_rx, prev_ry, prev_rtheta, "0/3 balise (maintien pose)"

    if n == 1:
        cand, b_idx = pairs[0]
        bx, by = KNOWN_BEACONS[b_idx]
        d = cand["distance_mm"]

        vx = prev_rx - bx
        vy = prev_ry - by
        norm = math.hypot(vx, vy)
        if norm < 1e-3:
            vx, vy, norm = 1.0, 0.0, 1.0

        rx = bx + d * (vx / norm)
        ry = by + d * (vy / norm)
        rx = max(min(rx, TABLE_X_MAX - 80.0), TABLE_X_MIN + 80.0)
        ry = max(min(ry, TABLE_Y_MAX - 80.0), TABLE_Y_MIN + 80.0)

        world_bearing = math.atan2(by - ry, bx - rx)
        theta = wrap_angle(world_bearing - cand["rad"])
        return rx, ry, theta, f"1/3 balise (B{b_idx + 1})"

    if n == 2:
        (c1, idx1), (c2, idx2) = pairs
        x1, y1 = KNOWN_BEACONS[idx1]
        x2, y2 = KNOWN_BEACONS[idx2]
        d1, d2 = c1["distance_mm"], c2["distance_mm"]

        dx, dy = x2 - x1, y2 - y1
        dist_b = math.hypot(dx, dy)
        if dist_b > 1e-3:
            a = (d1**2 - d2**2 + dist_b**2) / (2.0 * dist_b)
            h = math.sqrt(max(0.0, d1**2 - a**2))
            xm = x1 + a * (dx / dist_b)
            ym = y1 + a * (dy / dist_b)
            nx, ny = -dy / dist_b, dx / dist_b

            candidates_xy = [
                (xm + h * nx, ym + h * ny),
                (xm - h * nx, ym - h * ny),
            ]

            best_cand = None
            best_cost = float("inf")
            for cx, cy in candidates_xy:
                th1 = wrap_angle(math.atan2(y1 - cy, x1 - cx) - c1["rad"])
                th2 = wrap_angle(math.atan2(y2 - cy, x2 - cx) - c2["rad"])
                ang_mismatch = abs(wrap_angle(th1 - th2))
                out_penalty = 0.0
                if not (TABLE_X_MIN - 50 <= cx <= TABLE_X_MAX + 50 and TABLE_Y_MIN - 50 <= cy <= TABLE_Y_MAX + 50):
                    out_penalty = 10.0
                dist_prev = math.hypot(cx - prev_rx, cy - prev_ry) / 1000.0
                cost = 3.0 * ang_mismatch + out_penalty + 0.3 * dist_prev
                if cost < best_cost:
                    best_cost = cost
                    best_cand = (cx, cy, th1, th2)

            if best_cand is not None:
                rx, ry, th1, th2 = best_cand
                theta = wrap_angle(th1 + 0.5 * wrap_angle(th2 - th1))
                return rx, ry, theta, f"2/3 balises (B{idx1 + 1}, B{idx2 + 1})"

    rx, ry, theta = solve_procrustes_2d(pairs)
    return rx, ry, theta, "3/3 balises (triangulation exacte)"


# ==============================================================================
# 2. CONNEXION LIDAR RÉEL (8 kHz EXPRESS OU 2 kHz) OU SIMULATEUR (2x3 m)
# ==============================================================================
def hard_reset_serial_port(port: str, baudrate: int):
    try:
        ser = serial.Serial(port, baudrate, timeout=1)
        ser.write(b'\xA5\x25')
        time.sleep(0.1)
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        ser.close()
        time.sleep(0.3)
    except Exception:
        pass


def connect_lidar_legacy(retries=3):
    hard_reset_serial_port(PORT_NAME, BAUDRATE)
    lidar = RPLidar(PORT_NAME, baudrate=BAUDRATE, timeout=3)
    lidar.stop()
    lidar.clear_input()
    for _ in range(retries):
        try:
            lidar.get_info()
            return lidar
        except RPLidarException:
            lidar.reset()
            time.sleep(1.5)
            lidar.clear_input()
    raise RuntimeError("Le lidar ne répond pas")


def random_motion_simulator_worker():
    """
    Génère un déplacement aléatoire fluide du LiDAR dans la table 3000 x 2000 mm
    et produit des scans synthétiques haute densité (~8 kHz / 8 Hz).
    """
    global _true_sim_pose, _sample_rate_hz, _scan_rate_hz, _active_mode_label
    _active_mode_label = "Sim 8 kHz"
    sim_x, sim_y, sim_theta = INIT_ROBOT_X_MM, INIT_ROBOT_Y_MM, INIT_ROBOT_THETA_RAD
    target_x = random.uniform(350.0, 2650.0)
    target_y = random.uniform(-750.0, 750.0)
    prev_t = time.perf_counter()

    while not _stop_event.is_set():
        dx, dy = target_x - sim_x, target_y - sim_y
        if math.hypot(dx, dy) < 120.0:
            target_x = random.uniform(350.0, 2650.0)
            target_y = random.uniform(-750.0, 750.0)
            dx, dy = target_x - sim_x, target_y - sim_y

        desired_theta = math.atan2(dy, dx)
        diff_theta = wrap_angle(desired_theta - sim_theta)
        sim_theta = wrap_angle(sim_theta + max(min(diff_theta, 0.14), -0.14))

        step = 35.0
        sim_x = max(min(sim_x + step * math.cos(sim_theta), 2800.0), 200.0)
        sim_y = max(min(sim_y + step * math.sin(sim_theta), 800.0), -800.0)

        scan = []
        # Résolution angulaire 0.36° (~1000 pts/tour à 8 Hz = 8000 pts/s)
        for step_i in range(1000):
            deg_i = step_i * 0.36
            rad = math.radians(ANGLE_SIGN * deg_i)
            wx_dir = math.cos(sim_theta + rad)
            wy_dir = math.sin(sim_theta + rad)

            t_candidates = []
            if abs(wx_dir) > 1e-6:
                for wall_x in (TABLE_X_MIN, TABLE_X_MAX):
                    t = (wall_x - sim_x) / wx_dir
                    if t > 0:
                        yw = sim_y + t * wy_dir
                        if TABLE_Y_MIN <= yw <= TABLE_Y_MAX:
                            t_candidates.append(t)
            if abs(wy_dir) > 1e-6:
                for wall_y in (TABLE_Y_MIN, TABLE_Y_MAX):
                    t = (wall_y - sim_y) / wy_dir
                    if t > 0:
                        xw = sim_x + t * wx_dir
                        if TABLE_X_MIN <= xw <= TABLE_X_MAX:
                            t_candidates.append(t)

            if t_candidates:
                d_wall = min(t_candidates) + random.gauss(0.0, 6.0)
                if MIN_DIST_MM <= d_wall <= MAX_DIST_MM:
                    raw_angle = (deg_i - YAW_OFFSET_DEG) % 360.0
                    scan.append((15, raw_angle, d_wall))

        visible_indices = random.sample([0, 1, 2], k=random.choices([1, 2, 3], weights=[0.35, 0.45, 0.20])[0])
        for idx in visible_indices:
            bx, by = KNOWN_BEACONS[idx]
            lx, ly = table_to_local(sim_x, sim_y, sim_theta, bx, by)
            center_dist = math.hypot(lx, ly)
            surface_dist = center_dist - BEACON_RADIUS_MM
            if MIN_DIST_MM <= surface_dist <= MAX_DIST_MM:
                local_rad = math.atan2(ly, lx)
                angle_deg = (ANGLE_SIGN * math.degrees(local_rad)) % 360.0
                for offset_deg in (-0.72, -0.36, 0.0, 0.36, 0.72):
                    raw_angle = (angle_deg + offset_deg - YAW_OFFSET_DEG) % 360.0
                    scan.append((15, raw_angle, surface_dist + random.gauss(0.0, 5.0)))

        now = time.perf_counter()
        dt = max(now - prev_t, 1e-6)
        prev_t = now

        with _state_lock:
            _true_sim_pose = (sim_x, sim_y, sim_theta)
            prev_rx, prev_ry, prev_rtheta = _estimated_pose
            _scan_rate_hz = 1.0 / dt
            _sample_rate_hz = len(scan) / dt

        process_scan(scan, prev_rx, prev_ry, prev_rtheta, high_density=True)
        time.sleep(0.125)


def process_scan(scan, prev_rx: float, prev_ry: float, prev_rtheta: float, high_density: bool = True):
    global _latest_matched_beacons, _latest_points, _loc_status

    candidates, local_points = extract_local_clusters_and_points(
        scan, prev_rx, prev_ry, prev_rtheta, high_density=high_density
    )
    matched_pairs = match_candidates_to_known_beacons(candidates)
    rx, ry, rtheta, status = estimate_robot_pose(matched_pairs, prev_rx, prev_ry, prev_rtheta)

    world_points = []
    for p in local_points:
        wx, wy = local_to_table(rx, ry, rtheta, p["lx"], p["ly"])
        if (TABLE_X_MIN - OUTER_BEACON_MARGIN_MM) <= wx <= (TABLE_X_MAX + OUTER_BEACON_MARGIN_MM) and \
           (TABLE_Y_MIN - 150.0) <= wy <= (TABLE_Y_MAX + 150.0):
            world_points.append((wx, wy))

    matched_info = []
    for cand, idx in matched_pairs:
        bx, by = KNOWN_BEACONS[idx]
        matched_info.append({
            "beacon_id": idx + 1,
            "distance_mm": cand["distance_mm"],
            "angle_deg": cand["angle_deg"],
            "wx": bx,
            "wy": by,
        })

    with _state_lock:
        _estimated_pose[0] = rx
        _estimated_pose[1] = ry
        _estimated_pose[2] = rtheta
        _latest_matched_beacons = matched_info
        _latest_points = world_points
        _loc_status = status

        last_x, last_y = _trajectory_mm[-1]
        if math.hypot(rx - last_x, ry - last_y) >= 10.0:
            _trajectory_mm.append((rx, ry))
            if len(_trajectory_mm) > 400:
                _trajectory_mm.pop(0)


def _run_express_8khz_session():
    """Exécute l'acquisition haute fréquence (~8000 pts/s) via PyRPlidar Express Scan."""
    global _sample_rate_hz, _scan_rate_hz, _active_mode_label
    hard_reset_serial_port(PORT_NAME, BAUDRATE)

    lidar = PyRPlidar()
    lidar.connect(port=PORT_NAME, baudrate=BAUDRATE, timeout=3)
    try:
        lidar.set_motor_pwm(MOTOR_PWM)
        time.sleep(1.2)

        try:
            express_mode = lidar.get_scan_mode_typical()
        except Exception:
            express_mode = 0

        _active_mode_label = f"8 kHz Express (mode {express_mode}, PWM={MOTOR_PWM})"
        print(f"[LIDAR] {_active_mode_label} démarré.")
        scan_generator = lidar.start_scan_express(express_mode)

        current_scan = []
        prev_angle = None
        last_scan_time = time.perf_counter()

        for meas in scan_generator():
            if _stop_event.is_set():
                break

            # Détection du début d'un nouveau tour 360° (via start_flag ou passage 360° -> 0°)
            is_new_rev = (
                (meas.start_flag and len(current_scan) > 80)
                or (prev_angle is not None and meas.angle < prev_angle - 180.0 and len(current_scan) > 80)
            )
            prev_angle = meas.angle

            if is_new_rev:
                now = time.perf_counter()
                dt = max(now - last_scan_time, 1e-6)
                last_scan_time = now

                with _state_lock:
                    prev_rx, prev_ry, prev_rtheta = _estimated_pose
                    _scan_rate_hz = 1.0 / dt
                    _sample_rate_hz = len(current_scan) / dt

                process_scan(current_scan, prev_rx, prev_ry, prev_rtheta, high_density=True)
                current_scan = []

            current_scan.append((meas.quality, meas.angle, meas.distance))
    finally:
        for fn in (lidar.stop, lambda: lidar.set_motor_pwm(0), lidar.disconnect):
            try:
                fn()
            except Exception:
                pass


def _run_legacy_2khz_session():
    """Fallback automatique (~2000 pts/s) si pyrplidar n'est pas installé."""
    global _sample_rate_hz, _scan_rate_hz, _active_mode_label
    lidar = connect_lidar_legacy()
    try:
        lidar.motor_speed = MOTOR_PWM
        lidar.start_motor()
        time.sleep(1.0)
        _active_mode_label = f"2 kHz Standard (PWM={MOTOR_PWM})"
        last_scan_time = time.perf_counter()

        for scan in lidar.iter_scans(max_buf_meas=3000):
            if _stop_event.is_set():
                break
            now = time.perf_counter()
            dt = max(now - last_scan_time, 1e-6)
            last_scan_time = now

            with _state_lock:
                prev_rx, prev_ry, prev_rtheta = _estimated_pose
                _scan_rate_hz = 1.0 / dt
                _sample_rate_hz = len(scan) / dt

            process_scan(scan, prev_rx, prev_ry, prev_rtheta, high_density=False)
    finally:
        for fn in (lidar.stop, lidar.stop_motor, lidar.disconnect):
            try:
                fn()
            except Exception:
                pass


def real_lidar_worker():
    if USE_EXPRESS_8KHZ and not HAS_PYRPLIDAR:
        print("[WARN] 'pyrplidar' non installé -> repli sur 2 kHz. Installe-le avec : pip install pyrplidar")

    while not _stop_event.is_set():
        try:
            if USE_EXPRESS_8KHZ and HAS_PYRPLIDAR:
                _run_express_8khz_session()
            else:
                _run_legacy_2khz_session()
        except Exception as exc:
            print(f"[WARN] Reconnexion LiDAR suite à erreur : {exc}")
            time.sleep(0.5)


# ==============================================================================
# 3. SERVEUR WEB & RENDU CARTE 2D (BALISES FIXES + ROBOT MOBILE)
# ==============================================================================
class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class _PlotHTTPHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.startswith("/plot.png"):
            with _png_lock:
                data = _latest_png
            if data is None:
                self.send_response(503)
                self.end_headers()
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/png")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        else:
            html = (
                "<!DOCTYPE html><html><head><meta charset='utf-8'>"
                "<title>Localisation Robot par Balises Fixes</title></head>"
                "<body style='margin:0;background:#111;display:flex;justify-content:center;align-items:center;height:100vh;'>"
                "<img id='p' src='/plot.png' style='max-width:96vw;max-height:94vh;'/>"
                "<script>"
                "const img=document.getElementById('p');"
                "setInterval(()=>{const n=new Image();n.onload=()=>{img.src=n.src;};n.src='/plot.png?t='+Date.now();},120);"
                "</script></body></html>"
            ).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(html)))
            self.end_headers()
            self.wfile.write(html)

    def log_message(self, format, *args):
        pass


def render_loop():
    global _latest_png

    fig, ax = plt.subplots(figsize=(10, 7.1))
    fig.subplots_adjust(left=0.09, right=0.97, bottom=0.09, top=0.80)

    ax.add_patch(patches.Rectangle(
        (TABLE_X_MIN, TABLE_Y_MIN),
        TABLE_X_MAX - TABLE_X_MIN,
        TABLE_Y_MAX - TABLE_Y_MIN,
        fill=False, edgecolor="black", linewidth=2.2, label="Table (3000 x 2000 mm)"
    ))
    ax.axhline(0, color="lightgray", linestyle=":", linewidth=1)

    bx_list = [b[0] for b in KNOWN_BEACONS]
    by_list = [b[1] for b in KNOWN_BEACONS]
    ax.scatter(bx_list, by_list, c="gold", edgecolor="black", marker="s", s=130, zorder=5, label="Balises fixes")
    for idx, (bx, by) in enumerate(KNOWN_BEACONS, start=1):
        ax.annotate(f"B{idx} ({bx:.0f}, {by:.0f})", (bx, by), textcoords="offset points", xytext=(6, -13), fontsize=8, color="#555")

    empty_xy = np.empty((0, 2))
    traj_line, = ax.plot([], [], color="tab:green", linewidth=1.6, alpha=0.65, label="Trajectoire estimée")
    scat_points = ax.scatter([], [], c="tab:blue", s=10, alpha=0.60, label="Points LiDAR")
    scat_active_beacons = ax.scatter([], [], c="tab:red", s=140, zorder=6, label="Balises vues")

    robot_body = patches.Circle((INIT_ROBOT_X_MM, INIT_ROBOT_Y_MM), radius=110.0, facecolor="limegreen", edgecolor="darkgreen", linewidth=2, alpha=0.85, zorder=7, label="Robot localisé")
    ax.add_patch(robot_body)
    heading_line, = ax.plot([], [], color="darkgreen", linewidth=2.5, zorder=8)

    sim_body = patches.Circle((INIT_ROBOT_X_MM, INIT_ROBOT_Y_MM), radius=110.0, facecolor="none", edgecolor="purple", linestyle="--", linewidth=1.8, zorder=7, label="Position réelle (sim)")
    sim_body.set_visible(False)
    ax.add_patch(sim_body)

    ray_lines = []

    ax.set_xlim(-350, 3350)
    ax.set_ylim(-1150, 1150)
    ax.set_aspect("equal")
    ax.grid(True, linestyle=":", alpha=0.5)
    ax.set_xlabel("X table (mm) — Axe 3 m")
    ax.set_ylabel("Y table (mm) — Axe 2 m")

    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.02), ncol=4, frameon=True, fontsize=8.0)

    while not _stop_event.is_set():
        with _state_lock:
            rx, ry, rtheta = _estimated_pose
            sim_pose = _true_sim_pose
            traj = list(_trajectory_mm)
            matched = list(_latest_matched_beacons)
            points = list(_latest_points)
            status = _loc_status
            sample_hz = _sample_rate_hz
            scan_hz = _scan_rate_hz

        if traj:
            traj_line.set_data([p[0] for p in traj], [p[1] for p in traj])

        robot_body.center = (rx, ry)
        heading_line.set_data([rx, rx + 190.0 * math.cos(rtheta)], [ry, ry + 190.0 * math.sin(rtheta)])

        if sim_pose is not None:
            sim_body.set_visible(True)
            sim_body.center = (sim_pose[0], sim_pose[1])

        scat_points.set_offsets(np.array(points) if points else empty_xy)

        for ln in ray_lines:
            ln.remove()
        ray_lines.clear()

        if matched:
            scat_active_beacons.set_offsets(np.array([[b["wx"], b["wy"]] for b in matched]))
            for b in matched:
                ln, = ax.plot([rx, b["wx"]], [ry, b["wy"]], color="tab:red", linestyle="--", linewidth=1.2, alpha=0.75)
                ray_lines.append(ln)
        else:
            scat_active_beacons.set_offsets(empty_xy)

        fig.suptitle(
            f"Robot : X={rx:.0f}mm, Y={ry:.0f}mm, Cap={math.degrees(rtheta):+.1f}° | {status}\n"
            f"Échantillonnage : {sample_hz:.0f} pts/s ({scan_hz:.1f} tours/s)",
            y=0.97, fontsize=11.0, fontweight="bold"
        )

        buf = io.BytesIO()
        fig.savefig(buf, format="png", dpi=110)
        with _png_lock:
            _latest_png = buf.getvalue()

        time.sleep(0.12)

    plt.close(fig)


def run():
    server = ReusableThreadingHTTPServer(("0.0.0.0", WEB_PORT), _PlotHTTPHandler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    threading.Thread(target=render_loop, daemon=True).start()

    if SIMULATE_RANDOM_MOTION:
        print(f"[SIM] Mode déplacement aléatoire 2x3m actif -> http://10.3.141.1:{WEB_PORT}")
        threading.Thread(target=random_motion_simulator_worker, daemon=True).start()
    else:
        print(f"[LIDAR] Mode capteur réel ({_active_mode_label}) -> http://10.3.141.1:{WEB_PORT}")
        threading.Thread(target=real_lidar_worker, daemon=True).start()

    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        _stop_event.set()
        server.server_close()


if __name__ == "__main__":
    run()