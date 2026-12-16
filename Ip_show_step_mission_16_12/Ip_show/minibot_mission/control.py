"""50 Hz motor control, odometry and EKF fusion."""

from contextlib import ExitStack
from dataclasses import dataclass
import logging
import math
import queue
import time

from time import monotonic as clock

from . import ipc
from .geometry import limit, on_table, rad, wrap
from .ipc import MissionFault, pin
from .lidar import SCAN_AGE


PERIOD = 0.020


@dataclass
class Motion:
    seq: int
    kind: str
    args: tuple
    deadline: float

def format_switches(sw):
    left, right = bool(sw[0]), bool(sw[1])
    return f"L={'PRESSED' if left else 'OPEN'} ({int(left)}), R={'PRESSED' if right else 'OPEN'} ({int(right)})"

class Maneuver:
    """One nonblocking control command, evaluated once per odometry tick."""
    def __init__(self, cmd, odo, pose, switches, table):
        self.cmd = cmd
        self.origin = odo
        self.heading = pose[2]
        self.start_x = pose[0]
        self.first_contact = None
        self.left_seen = False
        self.right_seen = False
        self.table = table
        self.face = 0.0
        if cmd.kind == "goto" and not on_table(table, *cmd.args):
            raise MissionFault("Waypoint outside table")
        if cmd.kind == "dock" and (any(switches) or abs(wrap(pose[2] - self.face)) > rad(8)):
            raise MissionFault("Dock start needs released switches and rear facing -X (home wall)")

    def targets(self, pose, odo, switches, now):
        """Return (forward m/s, counterclockwise rad/s), or None to stop."""
        x, y, yaw = pose
        kind, args = self.cmd.kind, self.cmd.args
        travel = sum(v-o for v, o in zip(odo, self.origin))/2
        if kind == "turn":
            err = wrap(args[0] - yaw)
            if abs(err) <= rad(2.5):
                return None
            omega = limit(2.5 * err, 1.15)
            min_omega = 0.45 if abs(err) < rad(8.0) else 0.55
            if abs(omega) < min_omega:
                omega = math.copysign(min_omega, omega)
            return (0.0, omega)
        if kind == "goto":
            dx, dy = args[0] - x, args[1] - y
            distance = math.hypot(dx, dy)
            if distance <= 0.015:
                return None
            err = wrap(math.atan2(dy, dx) - yaw)
            if abs(err) > rad(28):
                omega = limit(2.5 * err, 1.2)
                return (0.0, math.copysign(max(0.55, abs(omega)), omega))
            v = max(0.055, min(0.22, 1.6 * distance)) * max(0.0, math.cos(err))
            return (v, limit(2.5 * err, 1.2))
        if kind == "step":
            distance, speed = args
            if distance < 0 and any(switches):
                raise MissionFault(f"Rear contact during retreat ({format_switches(switches)})")
            sign = math.copysign(1, distance)
            remaining = sign * (distance - travel)
            if remaining <= 0.0004:
                return None
            effective_speed = max(speed, 0.050)
            return sign * min(effective_speed, max(0.050, 2.0 * remaining)), limit(2.0 * wrap(self.heading - yaw), 0.25)
        if kind != "dock":
            raise MissionFault(f"Unknown control command {kind}")

        home_x = self.table.TABLE_X_MIN_M
        if x <= home_x or -travel > (self.start_x - home_x) + 0.040:
            raise MissionFault(
                f"Home docking X or odometer limit (x={x:.3f}m, travel={travel:.3f}m)"
            )
        if abs(y) > 0.150 or abs(wrap(yaw - self.face)) > rad(15) or x > self.start_x + 0.060 or travel > 0.030:
            raise MissionFault(
                f"Left central docking corridor or wrong direction "
                f"(x={x:.3f}m, y={y:+.3f}m, yaw={math.degrees(yaw):+.1f}deg, travel={travel:+.3f}m)"
            )
        if any(switches) and x > home_x + 0.30:
            raise MissionFault(f"Unexpected rear contact before home docking zone ({format_switches(switches)})")

        if switches[0]:
            self.left_seen = True
        if switches[1]:
            self.right_seen = True

        # Pass as soon as both switches have triggered at least once (even at different moments)
        if self.left_seen and self.right_seen:
            return None

        if (self.left_seen or self.right_seen) and self.first_contact is None:
            self.first_contact = (now, travel)
        if self.first_contact is not None:
            t, d = self.first_contact
            if now - t > 3.5 or abs(travel - d) >= 0.050:
                raise MissionFault(
                    f"Only one rear switch ever triggered "
                    f"(seen L={int(self.left_seen)}, R={int(self.right_seen)} | {format_switches(switches)})"
                )
            # Keep speed >= 60 mm/s (no trembling) and pivot toward whichever switch has not triggered yet
            pivot_omega = (
                -0.25 if self.left_seen and not self.right_seen
                else (0.25 if self.right_seen and not self.left_seen else 0.0)
            )
            return -0.060, pivot_omega

        # Fast reverse toward home wall (x = 0): max 120 mm/s, floor 55 mm/s
        desired = self.face + limit(3.5 * y, rad(15))
        speed = min(0.120, max(0.055, 0.36 * (x - home_x - 0.10)))
        return -speed, limit(3.5 * wrap(desired - yaw), 0.75)


class WheelPI:
    """Feed the two PID.py controllers from the same SPI sample as the EKF."""
    def __init__(self, drive, cfg):
        self.drive = drive
        self.controllers = (drive.pid_left, drive.pid_right)
        self.forward = [(p.kp, p.ki) for p in self.controllers]
        self.reverse = [cfg.reverse_left_pi, cfg.reverse_right_pi]
        self.signs = [0, 0]

    def apply(self, wheels, measured, dt):
        volts = []
        for i, (p, target, actual) in enumerate(zip(self.controllers, wheels, measured)):
            target = float(target)
            sign = (target > 0) - (target < 0)
            if sign != self.signs[i]:
                p.reset()
                p.kp, p.ki = self.reverse[i] if sign < 0 and self.reverse[i] else self.forward[i]
                self.signs[i] = sign
            volts.append(p.update(target, actual, dt) if sign else 0.0)
        self.drive.set_motor_voltage(*volts)


def control_worker(cpu, cfg):
    pin(cpu)
    import PID
    import ekf_localizer as e
    from buttons import MicroSwitches
    with ExitStack() as stack:
        drive = PID.MinibotDriveOdo()
        if drive.spi is not None:
            stack.callback(drive.spi.close)
        for pin_device in (drive.m1_pwm, drive.m2_pwm, drive.m1_dir, drive.m2_dir):
            stack.callback(pin_device.close)
        stack.callback(drive.emergency_stop)
        if drive.spi is None:
            raise MissionFault("PID.py could not open SPI0 CE1")
        switches = MicroSwitches()
        stack.callback(switches.close)
        wheel_pi = WheelPI(drive, cfg)
        drive.stop()
        prev_odo = drive.get_telemetry()[2:]
        prev_sw = None
        last_dock_log = 0.0
        ekf = maneuver = None
        stopping = False
        rest_since = None
        last_fix = 0.0
        missed_beacon_scans = 0
        next_tick = last_tick = clock()
        while not ipc.IPC.stop.value:
            now = clock()
            dt, last_tick = max(0.0001, now-last_tick), now
            sw_now = tuple(bool(s) for s in switches.read_both())
            if sw_now != prev_sw:
                logging.info("Rear switches: %s", format_switches(sw_now))
                prev_sw = sw_now
            now = clock()
            dt, last_tick = max(0.0001, now-last_tick), now
            lm, rm, left, right = drive.get_telemetry()
            odo = left, right
            dl, dr = left-prev_odo[0], right-prev_odo[1]
            prev_odo = odo
            if not all(math.isfinite(v) for v in (lm, rm, dl, dr)) or max(abs(dl), abs(dr)) > 0.10:
                raise MissionFault("Invalid odometry or encoder discontinuity")
            if ekf is not None:
                ekf.predict_odometry(dl, dr)
            latest = None
            while True:
                try:
                    latest = ipc.IPC.scans.get_nowait()
                except queue.Empty:
                    break
            if latest is not None and 0 <= now-latest[1] <= SCAN_AGE:
                kind, stamp, data = latest
                if kind == "fix" and ekf is None:
                    ekf = e.EKFLocalizer(init_pose=data)
                    last_fix = stamp
                    missed_beacon_scans = 0
                elif kind == "scan" and ekf is not None:
                    ekf.update_beacons(data, allow_reacquire=(missed_beacon_scans >= 12))
                    if ekf.last_matched_beacons:
                        last_fix = stamp
                        missed_beacon_scans = 0
                    else:
                        missed_beacon_scans += 1
            if ekf is not None:
                x, y, yaw, cov = ekf.get_pose()
                pose = (x, y, yaw)
                pos_std = math.hypot(math.sqrt(max(0.0, cov[0, 0])), math.sqrt(max(0.0, cov[1, 1])))
                if not all(math.isfinite(v) for v in pose):
                    raise MissionFault("Non-finite EKF pose")
                with ipc.IPC.pose.get_lock():
                    ipc.IPC.pose[:] = pose
                if maneuver is None:
                    try:
                        cmd = ipc.IPC.motion.get_nowait()
                    except queue.Empty:
                        pass
                    else:
                        maneuver = Maneuver(cmd, odo, pose, switches.read_both(), e)
                        stopping = False
                        rest_since = None
                        progress_at, progress_odo = now, odo
                if maneuver is not None:
                    if now >= maneuver.cmd.deadline:
                        raise MissionFault(f"{maneuver.cmd.kind} control timeout")
                    if dt > 0.20 or now-last_fix > 15.0 or pos_std > 0.50 or not on_table(e, *pose[:2]):
                        raise MissionFault(
                            f"Control guard: tick={dt:.3f}s, beacon age={now-last_fix:.2f}s, "
                            f"std={pos_std:.3f}m, EKF x={pose[0]:.3f}m y={pose[1]:.3f}m"
                        )
                    
                    sw = sw_now
                    if maneuver.cmd.kind == "dock" and (now - last_dock_log) >= 0.40:
                        logging.info(
                            "Docking: X=%.0f mm, Y=%+.0f mm | %s (seen L=%d, R=%d)",
                            1000 * pose[0], 1000 * pose[1], format_switches(sw),
                            int(maneuver.left_seen), int(maneuver.right_seen),
                        )
                        last_dock_log = now
                    targets = None if stopping else maneuver.targets(pose, odo, sw, now)
                    if targets is None or targets == (0.0, 0.0):
                        drive.stop()
                        progress_at, progress_odo = now, odo
                        stopping = targets is None
                        if stopping and max(abs(lm), abs(rm)) < 0.012 and max(abs(dl), abs(dr)) < 0.00025:
                            if rest_since is None:
                                rest_since = now
                            elif now-rest_since >= 0.10:
                                if (maneuver.cmd.kind in ("turn", "goto")
                                        and maneuver.targets(pose, odo, sw, now) is not None):
                                    stopping = False
                                    rest_since = None
                                else:
                                    if maneuver.cmd.kind == "dock":
                                        logging.info(
                                            "Docking complete at X=%.0f mm, Y=%+.0f mm | seen L=%d, R=%d (%s)",
                                            1000 * pose[0], 1000 * pose[1],
                                            int(maneuver.left_seen), int(maneuver.right_seen),
                                            format_switches(sw),
                                        )
                                    ipc.IPC.acks.put((maneuver.cmd.seq, pose))
                                    maneuver = None
                        else:
                            rest_since = None
                    else:
                        if max(abs(a-b) for a, b in zip(odo, progress_odo)) > 0.00035:
                            progress_at, progress_odo = now, odo
                        if now-progress_at > 1.4:
                            raise MissionFault("Commanded motion without passive odometer progress")
                        v, omega = targets
                        half = PID.DRIVE_WHEEL_BASE_M/2
                        if not ipc.IPC.stop.value:
                            wheel_pi.apply((v-omega*half, v+omega*half), (lm, rm), dt)
            next_tick += PERIOD
            delay = next_tick-clock()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = clock()
