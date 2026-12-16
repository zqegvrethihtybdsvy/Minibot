import os
import time
import math
import json
import signal
import threading
from statistics import median

import serial
import numpy as np
from rplidar import RPLidar, RPLidarException

from PID import MinibotDriveOdo, ODO_WHEEL_BASE_M

# ==============================================================================
# 1. PARAMÈTRES MATÉRIELS, TABLE & BALISES FIXES (repère table en mètres)
# ==============================================================================
PORT_NAME = '/dev/ttyUSB0'
BAUDRATE = 115200
LOG_FILENAME = "minibot_log.json"

# Calibration LiDAR
LIDAR_YAW_OFFSET_RAD = math.radians(180.0)  # LiDAR monté à l'envers (+180° -> +X avant)
LIDAR_ANGLE_SIGN = -1.0                     # Sens trigonométrique (+X avant, +Y gauche)
BEACON_RADIUS_M = 0.045                     # 45 mm de rayon (balises de 9 cm de diamètre)
DIST_SCALE = 1.0
DIST_OFFSET_M = 0.0
LIDAR_OFFSET_X_M = 0.0
LIDAR_OFFSET_Y_M = 0.0

# Dimensions de la table (3000 x 2000 mm -> [0, 3.0] m x [-1.0, +1.0] m)
TABLE_X_MIN_M, TABLE_X_MAX_M = 0.0, 3.000
TABLE_Y_MIN_M, TABLE_Y_MAX_M = -1.000, 1.000
WALL_MARGIN_M = 0.045
BEACON_POCKET_RADIUS_M = 0.250
OUTER_BEACON_MARGIN_MM = 250.0

# Coordonnées fixes des 3 balises (10 cm en arrière des bordures de la table)
KNOWN_BEACONS_M = {
    "B1_Back_Right": (-0.100, -0.950),
    "B2_Back_Left":  (-0.100,  0.950),
    "B3_Opp_Middle": ( 3.100,  0.000),
}

# Pose initiale du LiDAR : 5 cm du bord gauche, centré en Y, orienté vers +X
INIT_POSE_M = (0.050, 0.000, 0.0)

# Paramètres de détection cylindrique (mètres)
MIN_DIST_M = 0.100
MAX_DIST_M = 3.600
MAX_GAP_M = 0.085
MAX_BEACON_WIDTH_M = 0.150
MAX_RADIAL_SPREAD_M = 0.090


def wrap_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def local_to_table(rx: float, ry: float, rtheta: float, lx: float, ly: float):
    c, s = math.cos(rtheta), math.sin(rtheta)
    return rx + (lx * c - ly * s), ry + (lx * s + ly * c)


# ==============================================================================
# 2. FILTRE DE KALMAN ÉTENDU (EKF : ODOMÉTRIE + BALISES FIXES)
# ==============================================================================
class EKFLocalizer:
    def __init__(
        self,
        wheel_base_m: float = ODO_WHEEL_BASE_M,
        init_pose=INIT_POSE_M,
        init_std=(0.025, 0.025, math.radians(3.0)),
        kr: float = 0.003,
        kl: float = 0.003,
        sigma_range_m: float = 0.035,
        sigma_bearing_rad: float = math.radians(2.5),
        mahalanobis_gate_sq: float = 13.82,  # Chi2 2 ddl (99.9 %)
        ):

        self.b = wheel_base_m
        self.kr = kr
        self.kl = kl
        self.R = np.diag([sigma_range_m ** 2, sigma_bearing_rad ** 2])
        self.gate_sq = mahalanobis_gate_sq

        self.x = np.array(init_pose, dtype=float)
        self.P = np.diag([init_std[0] ** 2, init_std[1] ** 2, init_std[2] ** 2])
        self._lock = threading.Lock()
        self.last_matched_beacons = {}

    def get_pose(self):
        with self._lock:
            return float(self.x[0]), float(self.x[1]), float(self.x[2]), self.P.copy()

    def predict_odometry(self, ds_left: float, ds_right: float):
        if abs(ds_left) < 1e-9 and abs(ds_right) < 1e-9:
            return

        with self._lock:
            x, y, theta = self.x

            ds = 0.5 * (ds_right + ds_left)
            dtheta = (ds_right - ds_left) / self.b
            theta_mid = theta + 0.5 * dtheta

            c = math.cos(theta_mid)
            s = math.sin(theta_mid)

            x_hat = x + ds * c
            y_hat = y + ds * s
            theta_hat = wrap_angle(theta + dtheta)

            Fx = np.array([
                [1.0, 0.0, -ds * s],
                [0.0, 1.0,  ds * c],
                [0.0, 0.0,  1.0],
            ], dtype=float)

            Fu = np.array([
                [0.5 * c - (ds / (2.0 * self.b)) * s,  0.5 * c + (ds / (2.0 * self.b)) * s],
                [0.5 * s + (ds / (2.0 * self.b)) * c,  0.5 * s - (ds / (2.0 * self.b)) * c],
                [1.0 / self.b,                        -1.0 / self.b],
            ], dtype=float)

            Q = np.array([
                [self.kr * abs(ds_right), 0.0],
                [0.0, self.kl * abs(ds_left)],
            ], dtype=float)

            self.x = np.array([x_hat, y_hat, theta_hat], dtype=float)
            self.P = Fx @ self.P @ Fx.T + Fu @ Q @ Fu.T

    def update_beacons(self, observations: list, allow_reacquire: bool = False):
        with self._lock:
            if not observations:
                self.last_matched_beacons = {}
                return

            active_gate_sq = self.gate_sq * 2.5 if allow_reacquire else self.gate_sq
            matched_summary = {}
            used_beacons = set()

            for obs in observations:
                z = np.array([obs['range_m'], obs['bearing_rad']], dtype=float)

                best_name = None
                best_d2 = active_gate_sq
                best_innovation = None
                best_H = None
                best_S_inv = None

                rx, ry, rtheta = self.x
                c_r, s_r = math.cos(rtheta), math.sin(rtheta)
                sx = rx + (LIDAR_OFFSET_X_M * c_r - LIDAR_OFFSET_Y_M * s_r)
                sy = ry + (LIDAR_OFFSET_X_M * s_r + LIDAR_OFFSET_Y_M * c_r)

                for name, (bx, by) in KNOWN_BEACONS_M.items():
                    if name in used_beacons:
                        continue

                    dx = bx - sx
                    dy = by - sy
                    q = dx * dx + dy * dy
                    r_hat = math.sqrt(q)
                    if r_hat < 1e-6:
                        continue

                    phi_hat = wrap_angle(math.atan2(dy, dx) - rtheta)
                    v = np.array([z[0] - r_hat, wrap_angle(z[1] - phi_hat)], dtype=float)

                    H = np.array([
                        [-dx / r_hat, -dy / r_hat, 0.0],
                        [ dy / q,     -dx / q,    -1.0],
                    ], dtype=float)

                    S = H @ self.P @ H.T + self.R
                    try:
                        S_inv = np.linalg.inv(S)
                    except np.linalg.LinAlgError:
                        continue

                    d2 = float(v.T @ S_inv @ v)
                    if d2 < best_d2:
                        best_d2 = d2
                        best_name = name
                        best_innovation = v
                        best_H = H
                        best_S_inv = S_inv

                if best_name is not None:
                    used_beacons.add(best_name)
                    K = self.P @ best_H.T @ best_S_inv
                    self.x = self.x + K @ best_innovation
                    self.x[2] = wrap_angle(self.x[2])

                    I_KH = np.eye(3) - K @ best_H
                    self.P = I_KH @ self.P @ I_KH.T + K @ self.R @ K.T

                    matched_summary[best_name] = {
                        'range_m': obs['range_m'],
                        'bearing_deg': math.degrees(obs['bearing_rad']) % 360.0,
                        'mahalanobis_d2': best_d2,
                    }

            self.last_matched_beacons = matched_summary


# ==============================================================================
# 3. EXTRACTION DES POINTS & BALISES DANS LE REPÈRE LOCAL
# ==============================================================================
def is_inside_valid_zone(wx: float, wy: float) -> bool:
    if (TABLE_X_MIN_M + WALL_MARGIN_M) <= wx <= (TABLE_X_MAX_M - WALL_MARGIN_M) and \
       (TABLE_Y_MIN_M + WALL_MARGIN_M) <= wy <= (TABLE_Y_MAX_M - WALL_MARGIN_M):
        return True
    for bx, by in KNOWN_BEACONS_M.values():
        if math.hypot(wx - bx, wy - by) <= BEACON_POCKET_RADIUS_M:
            return True
    return False


def extract_scan_features(scan, predicted_pose):
    rx, ry, rtheta = predicted_pose
    local_points = []
    valid_cluster_points = []

    for quality, raw_angle, raw_dist_mm in scan:
        if quality <= 0:
            continue

        cal_dist_m = (raw_dist_mm * 0.001 * DIST_SCALE) + DIST_OFFSET_M
        if not (MIN_DIST_M <= cal_dist_m <= MAX_DIST_M):
            continue

        angle_deg = (raw_angle + math.degrees(LIDAR_YAW_OFFSET_RAD)) % 360.0
        rad = wrap_angle(math.radians(LIDAR_ANGLE_SIGN * angle_deg))
        lx = cal_dist_m * math.cos(rad) + LIDAR_OFFSET_X_M
        ly = cal_dist_m * math.sin(rad) + LIDAR_OFFSET_Y_M

        pt = {'angle_deg': angle_deg, 'rad': rad, 'dist': cal_dist_m, 'lx': lx, 'ly': ly}
        local_points.append(pt)

        wx, wy = local_to_table(rx, ry, rtheta, lx, ly)
        if is_inside_valid_zone(wx, wy):
            valid_cluster_points.append(pt)

    if not valid_cluster_points:
        return [], local_points

    valid_cluster_points.sort(key=lambda p: p['angle_deg'])

    clusters = []
    curr = [valid_cluster_points[0]]
    for p in valid_cluster_points[1:]:
        if math.hypot(p['lx'] - curr[-1]['lx'], p['ly'] - curr[-1]['ly']) <= MAX_GAP_M:
            curr.append(p)
        else:
            clusters.append(curr)
            curr = [p]
    clusters.append(curr)

    if len(clusters) > 1:
        if math.hypot(clusters[0][0]['lx'] - clusters[-1][-1]['lx'],
                      clusters[0][0]['ly'] - clusters[-1][-1]['ly']) <= MAX_GAP_M:
            clusters[0].extend(clusters.pop())

    observations = []
    for cluster in clusters:
        front_ref = min(p['dist'] for p in cluster)
        inliers = [p for p in cluster if (p['dist'] - front_ref) <= MAX_RADIAL_SPREAD_M]

        # Accepte 1 seul rayon au-delà de 1,8 m (balise opposée B3 à ~3,05 m)
        min_pts = 1 if front_ref > 1.8 else 2
        if len(inliers) < min_pts:
            continue

        width = math.hypot(inliers[0]['lx'] - inliers[-1]['lx'], inliers[0]['ly'] - inliers[-1]['ly'])
        radial_spread = max(p['dist'] for p in inliers) - front_ref

        if width <= MAX_BEACON_WIDTH_M and radial_spread <= MAX_RADIAL_SPREAD_M:
            center_range_m = median(p['dist'] for p in inliers) + BEACON_RADIUS_M
            ux = sum(math.cos(p['rad']) for p in inliers)
            uy = sum(math.sin(p['rad']) for p in inliers)
            bearing_rad = math.atan2(uy, ux)

            observations.append({
                'range_m': center_range_m,
                'bearing_rad': bearing_rad,
            })

    return observations, local_points


# ==============================================================================
# 4. ACQUISITION LIDAR EN ARRIÈRE-PLAN & ENREGISTREMENT SILENCIEUX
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


class SilentLidarEKFWorker(threading.Thread):
    def __init__(self, ekf: EKFLocalizer, t_start: float):
        super().__init__(daemon=True)
        self.ekf = ekf
        self.t_start = t_start
        self.running = False
        self.lidar = None
        self.frames = []
        self._log_lock = threading.Lock()

    def _connect(self, retries: int = 3):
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
        raise RuntimeError("RPLIDAR ne répond pas")

    def _record_frame(self, local_points, rx: float, ry: float, rtheta: float):
        world_points_mm = []
        for p in local_points:
            wx_m, wy_m = local_to_table(rx, ry, rtheta, p['lx'], p['ly'])
            wx_mm, wy_mm = wx_m * 1000.0, wy_m * 1000.0
            if (TABLE_X_MIN_M * 1000.0 - OUTER_BEACON_MARGIN_MM) <= wx_mm <= (TABLE_X_MAX_M * 1000.0 + OUTER_BEACON_MARGIN_MM) and \
               (TABLE_Y_MIN_M * 1000.0 - 150.0) <= wy_mm <= (TABLE_Y_MAX_M * 1000.0 + 150.0):
                world_points_mm.append([round(wx_mm, 1), round(wy_mm, 1)])

        with self.ekf._lock:
            matched_copy = dict(self.ekf.last_matched_beacons)

        beacons_list = []
        for name, info in matched_copy.items():
            bx_m, by_m = KNOWN_BEACONS_M[name]
            beacons_list.append({
                "name": name,
                "wx": round(bx_m * 1000.0, 1),
                "wy": round(by_m * 1000.0, 1),
                "distance_mm": round(info["range_m"] * 1000.0, 1),
                "angle_deg": round(info["bearing_deg"], 1),
            })

        frame = {
            "t": round(time.perf_counter() - self.t_start, 3),
            "pose": [round(rx * 1000.0, 1), round(ry * 1000.0, 1), round(rtheta, 5)],
            "points": world_points_mm,
            "beacons": beacons_list,
            "status": f"EKF ({len(beacons_list)}/3 balises)",
        }
        with self._log_lock:
            self.frames.append(frame)

    def run(self):
        self.running = True
        try:
            self.lidar = self._connect()
            self.lidar.start_motor()
            time.sleep(1.5)

            for scan in self.lidar.iter_scans(max_buf_meas=3000):
                if not self.running:
                    break
                rx, ry, rtheta, _ = self.ekf.get_pose()
                obs, local_points = extract_scan_features(scan, (rx, ry, rtheta))
                self.ekf.update_beacons(obs)

                rx_new, ry_new, rtheta_new, _ = self.ekf.get_pose()
                self._record_frame(local_points, rx_new, ry_new, rtheta_new)

        except RPLidarException:
            pass
        finally:
            self.stop()

    def stop(self):
        self.running = False
        if self.lidar is not None:
            for fn in (self.lidar.stop, self.lidar.stop_motor, self.lidar.disconnect):
                try:
                    fn()
                except Exception:
                    pass
            self.lidar = None

    def save_log(self, filename: str = LOG_FILENAME):
        with self._log_lock:
            frames_snapshot = list(self.frames)
        if not frames_snapshot:
            print("[LOG] Aucune frame enregistrée.")
            return

        payload = {
            "meta": {
                "table_x": [TABLE_X_MIN_M * 1000.0, TABLE_X_MAX_M * 1000.0],
                "table_y": [TABLE_Y_MIN_M * 1000.0, TABLE_Y_MAX_M * 1000.0],
                "outer_beacon_margin_mm": OUTER_BEACON_MARGIN_MM,
                "init_pose": [INIT_POSE_M[0] * 1000.0, INIT_POSE_M[1] * 1000.0, INIT_POSE_M[2]],
            },
            "frames": frames_snapshot,
        }
        with open(filename, "w", encoding="utf-8") as f:
            json.dump(payload, f)
        print(f"[LOG] {len(frames_snapshot)} frames sauvegardées dans '{filename}'.")


# ==============================================================================
# 5. BOUCLE PRINCIPALE : ODOMÉTRIE PASSIVE + FUSION EKF SILENCIEUSE
# ==============================================================================
class SilentEKFTracker:
    def __init__(self):
        self.t_start = time.perf_counter()
        self.drive = MinibotDriveOdo()
        self.ekf = EKFLocalizer(wheel_base_m=ODO_WHEEL_BASE_M, init_pose=INIT_POSE_M)
        _, _, self.prev_l_m, self.prev_r_m = self.drive.get_telemetry()

        self.lidar_worker = SilentLidarEKFWorker(self.ekf, self.t_start)
        self.lidar_worker.start()

    def step_odometry(self):
        _, _, l_m, r_m = self.drive.get_telemetry()
        ds_l = l_m - self.prev_l_m
        ds_r = r_m - self.prev_r_m
        self.prev_l_m = l_m
        self.prev_r_m = r_m
        self.ekf.predict_odometry(ds_l, ds_r)

    def run(self, loop_hz: float = 50.0):
        dt_nom = 1.0 / loop_hz
        next_tick = time.perf_counter()
        print("[EKF] Localisation silencieuse active (Ctrl+C pour arrêter et sauvegarder)...")

        while True:
            self.step_odometry()
            next_tick += dt_nom
            sleep_s = next_tick - time.perf_counter()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                next_tick = time.perf_counter()

    def shutdown(self):
        self.lidar_worker.running = False
        self.lidar_worker.join(timeout=1.0)
        self.lidar_worker.stop()
        x, y, theta, _ = self.ekf.get_pose()
        print(f"[FIN] Pose finale EKF : X={x*1000:.0f}mm, Y={y*1000:+.0f}mm, Cap={math.degrees(theta):+.1f}°")
        self.lidar_worker.save_log(LOG_FILENAME)


if __name__ == "__main__":
    tracker = SilentEKFTracker()
    try:
        tracker.run()
    except KeyboardInterrupt:
        print("\n[STOP] Arrêt demandé.")
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        tracker.shutdown()
        os._exit(0)