"""Operator-stepped mission and correlated hardware acknowledgements."""

import select
import sys
import logging
import math
import queue
import time

from .config import FIRST_STACK_MM
from .control import Motion
from time import monotonic as clock

from .geometry import rad, rotate, transform, wrap
from .ipc import MissionFault, pose_of
from .vision import BottomLock, bottom_match, find_stack


GAP = 0.010
GAP_TOL = 0.001


class Mission:
    def __init__(self, cfg, pose, stack_target, channels, futures, interrupted, map_requested, map_open):
        self.cfg, self.pose, self.stack_target = cfg, pose, stack_target
        _, self.cam_cmd, self.cam_res, self.ctrl_cmd, self.ctrl_ack = channels
        self.futures, self.interrupted = futures, interrupted
        self.map_requested, self.map_open = map_requested, map_open
        self.seq = 0

    def check(self):
        if self.interrupted():
            raise KeyboardInterrupt
        for role, future in self.futures.items():
            if future.done():
                future.result()
                raise MissionFault(f"{role} worker exited before shutdown")

    def pause(self, seconds):
        end = clock()+seconds
        while clock() < end:
            self.check()
            time.sleep(min(0.025, max(0, end-clock())))

    def reply(self, channel, seq, deadline):
        while clock() < deadline:
            self.check()
            try:
                received, value = channel.get(timeout=min(0.035, max(0, deadline-clock())))
            except queue.Empty:
                continue
            if received != seq:
                raise MissionFault(f"Unexpected reply {received}, waiting for {seq}")
            return value
        raise MissionFault(f"Timeout waiting for request {seq}")

    def motion(self, kind, *args, timeout=30):
        self.check()
        self.seq += 1
        deadline = clock()+timeout
        self.ctrl_cmd.put_nowait(Motion(self.seq, kind, args, deadline))
        return self.reply(self.ctrl_ack, self.seq, deadline+0.25)

    def frame(self):
        self.check()
        self.seq += 1
        self.cam_cmd.put_nowait((self.seq, "frame"))
        stamp, tags = self.reply(self.cam_res, self.seq, clock()+2.0)
        if clock()-stamp > 0.65:
            raise MissionFault("Stale camera frame")
        return tags

    def acquire(self, heading, selector):
        # Search in place, always measure after the drive acknowledges rest.
        for offset in range(0, 360, 20):
            self.motion("turn", wrap(rad(heading+offset)), timeout=9)
            for _ in range(3):
                found = selector(self.frame())
                if found:
                    return found
        raise MissionFault("No unambiguous box target in a full turn")

    def bottom(self, learned):
        samples = []
        deadline = clock() + 3.5
        effective_tol = max(GAP_TOL, 0.0015)
        while clock() < deadline:
            tags = self.frame()
            t = bottom_match(tags, learned, pose_of(self.pose))
            if t:
                samples.append(t)
                samples = samples[-5:]
                if len(samples) >= 3:
                    by_gap = sorted(samples, key=lambda a: a.gap)
                    middle = by_gap[len(by_gap) // 2]
                    if middle.gap > 0.15:
                        depth_tolerance = max(0.010, min(0.030, 0.04 * middle.gap))
                        yaw_tolerance = rad(8.0)
                    else:
                        depth_tolerance = max(0.002, min(0.010, 0.015 * middle.gap))
                        yaw_tolerance = rad(3.0)

                    recent = samples[-3:]
                    if abs(middle.gap - GAP) <= effective_tol and any(abs(s.gap - GAP) > effective_tol for s in recent):
                        continue
                    if (max(abs(s.gap - middle.gap) for s in recent) <= depth_tolerance
                            and all(abs(wrap(s.inward - middle.inward)) <= yaw_tolerance for s in recent)):
                        return middle
            self.pause(0.03)
        raise MissionFault("Lost bottom tag or inconsistent close-range pose")

    def align(self, base):
        front = (self.cfg.camera_forward_mm + self.cfg.bumper_setback_mm) / 1000.0
        for _ in range(4):
            tag = self.bottom(base)
            if (tag.forward - front) < 0.025:
                raise MissionFault(
                    f"Insufficient forward clearance to align ({1000 * (tag.forward - front):.1f} mm)"
                )
            pose = pose_of(self.pose)
            aim_err = math.atan2(tag.left, tag.forward)
            if abs(aim_err) > rad(4.0):
                self.motion("turn", wrap(pose[2] + aim_err), timeout=8)
            else:
                return
        raise MissionFault("Could not centre on the bottom face normal")

    def approach(self, base, uart, i2c):
        # 1. Single stationary measurement after align() has placed us near the box normal
        tag = self.bottom(base)
        pose = pose_of(self.pose)
        front = (self.cfg.camera_forward_mm + self.cfg.bumper_setback_mm) / 1000.0

        # Clamp residual single-frame solvePnP yaw noise to +/-12 deg
        inward = max(-rad(12.0), min(rad(12.0), tag.inward))
        target_yaw = wrap(pose[2] + inward)

        along, cross = rotate(tag.forward, tag.left, -inward)
        dist_to_50 = along - (front + 0.050)
        dist_to_10 = along - (front + GAP)

        if dist_to_10 < -0.005:
            raise MissionFault(f"Already closer than 10 mm target ({1000 * (along - front):.1f} mm)")

        logging.info(
            "Blind approach locked: clearance=%.1f mm, lateral=%.1f mm, face_err=%+.1f deg",
            1000 * (along - front), 1000 * cross, math.degrees(inward),
        )

        # 2. Camera is no longer used: align & drive to computed 50 mm and 10 mm points
        if abs(cross) > 0.015 and dist_to_50 > 0.030:
            nx50, ny50 = rotate(front + 0.050, 0.0, inward)
            p50_table = transform(pose, (tag.forward - nx50, tag.left - ny50))
            self.motion("goto", *p50_table, timeout=15)
            if abs(wrap(target_yaw - pose_of(self.pose)[2])) > rad(2.5):
                self.motion("turn", target_yaw, timeout=8)
            i2c(True)
            logging.info("I2C LED on at computed 50.0 mm point")

            self.motion("step", 0.050 - GAP, 0.050, timeout=8)
        else:
            if abs(wrap(target_yaw - pose[2])) > rad(2.5):
                self.motion("turn", target_yaw, timeout=8)

            if dist_to_50 > 0.002:
                self.motion("step", dist_to_50, 0.055, timeout=10)
            i2c(True)
            logging.info("I2C LED on at computed 50.0 mm point")

            final_step = dist_to_10 - max(0.0, dist_to_50)
            if final_step > 0.001:
                self.motion("step", final_step, 0.050, timeout=8)

        uart(True)
        logging.info("UART LED on at computed %.1f mm point", 1000 * GAP)

    def prompt(self, number, action):
        print(f"[{number}/14] {action} — Enter/next to execute, q to end: ", end="", flush=True)
        while True:
            self.check()
            if select.select([sys.stdin], [], [], 0.05)[0]:
                line = sys.stdin.readline()
                if not line or line.strip().lower() in {"q", "quit"}:
                    raise KeyboardInterrupt
                if line.strip().lower() in {"", "n", "next"}:
                    return
                print("Type next, press Enter, or type q: ", end="", flush=True)

    def set_map(self, enabled):
        (self.map_requested.set if enabled else self.map_requested.clear)()
        deadline = clock() + 10
        while self.map_open.is_set() != enabled:
            if clock() >= deadline:
                raise MissionFault("LiDAR map did not change state")
            self.pause(0.05)

    def camera(self, action):
        self.seq += 1
        self.cam_cmd.put_nowait((self.seq, action))
        self.reply(self.cam_res, self.seq, clock()+25)

    def run(self, uart, i2c):
        cfg = self.cfg
        for number, (label, led, on) in enumerate((
                ("I2C LED on", i2c, True), ("I2C LED off", i2c, False),
                ("UART LED on", uart, True), ("UART LED off", uart, False)), 1):
            self.prompt(number, label)
            led(on)

        self.prompt(5, "Locate robot and open LiDAR map")
        self.set_map(True)
        logging.info("Map http://10.3.141.1:%d/", cfg.map_port)
        deadline = clock()+30
        while not math.isfinite(pose_of(self.pose)[0]):
            if clock() >= deadline:
                raise MissionFault("No unique repeated global beacon fix")
            self.pause(0.05)
        x, y, yaw = pose_of(self.pose)
        logging.info("X=%.0f Y=%.0f mm, yaw=%+.1f deg", 1000*x, 1000*y, math.degrees(yaw))

        # Wait briefly for LiDAR to lock onto one of the 10 grey-zone box rectangles
        scan_deadline = clock() + 1.5
        while clock() < scan_deadline and not math.isfinite(pose_of(self.stack_target)[0]):
            self.pause(0.05)

        target_data = pose_of(self.stack_target)
        if all(math.isfinite(v) for v in target_data):
            box_x_mm, box_y_mm, stage_x_mm, stage_y_mm, view_deg = target_data
            logging.info(
                "LiDAR detected box stack at (%.0f, %.0f) mm -> FIRST_STAGING_MM=(%.0f, %.0f), view=%+.1f deg",
                box_x_mm, box_y_mm, stage_x_mm, stage_y_mm, view_deg,
            )
        else:
            box_x_mm, box_y_mm = FIRST_STACK_MM
            stage_x_mm, stage_y_mm = cfg.first_waypoint_mm
            view_deg = cfg.first_view_deg
            logging.warning(
                "No box cluster found in the 10 slots; using fallback FIRST_STAGING_MM=(%.0f, %.0f)",
                stage_x_mm, stage_y_mm,
            )

        self.prompt(6, "Close LiDAR display")
        self.set_map(False)
        self.prompt(7, "Drive to first stack staging point")
        self.motion("goto", stage_x_mm / 1000.0, stage_y_mm / 1000.0)
        self.motion("turn", rad(view_deg))
        self.prompt(8, "Power on camera")
        self.camera("on")
        self.prompt(9, "Detect upright box stack and align")
        stack_xy = (box_x_mm / 1000.0, box_y_mm / 1000.0)
        def first_stack(tags):
            pose = pose_of(self.pose)
            nearby = [tag for tag in tags if math.dist(
                transform(pose, (tag.forward, tag.left)), stack_xy) <= 0.30]
            return find_stack(nearby)

        tag = self.acquire(view_deg, first_stack)
        base = BottomLock(tag.mid, tag.up, transform(pose_of(self.pose), (tag.forward, tag.left)))
        self.align(base)
        self.prompt(10, "Approach box; I2C at 50 mm, UART at 10 mm")
        self.approach(base, uart, i2c)
        self.prompt(11, "Switch off both LEDs and camera")
        i2c(False)
        uart(False)
        self.camera("off")
        self.prompt(12, "Clear box and drive to home centerline staging point")
        self.motion("step", -0.18, 0.055, timeout=10)
        self.motion("goto", 0.65, 0.0)
        self.prompt(13, "Face +X and reverse to home wall (0, 0) until both rear switches seat")
        self.motion("turn", 0.0)
        x_now, y_now, _ = pose_of(self.pose)
        if abs(y_now) > 0.025:
            self.motion("goto", max(0.45, x_now), 0.0, timeout=10)
            self.motion("turn", 0.0)
        self.motion("dock", timeout=45)
        self.prompt(14, "End run and finalize enabled recording")
