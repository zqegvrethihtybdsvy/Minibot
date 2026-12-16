import spidev
from gpiozero import PWMOutputDevice, OutputDevice
import time
import math
import struct
import os

# GPIO Pin Definitions (Raspberry Pi -> Pololu Dual MC33926)
LEFT_PWM_PIN  = 12
LEFT_DIR_PIN  = 5
RIGHT_PWM_PIN = 13
RIGHT_DIR_PIN = 6

# Motor Mounting Polarity (mirrored 180 deg on differential chassis)
LEFT_MOTOR_INVERTED  = True
RIGHT_MOTOR_INVERTED = False

# Chassis & Passive Dead-Wheel Encoder Parameters
DRIVE_WHEEL_BASE_M  = 0.180     # 180 mm track width (blue drive wheels)
ODO_WHEEL_OFFSET_M  = 0.030     # 30 mm outside each blue wheel
ODO_WHEEL_BASE_M    = DRIVE_WHEEL_BASE_M + 2.0 * ODO_WHEEL_OFFSET_M  # 0.240 m

AMT10_PPR           = 1024      # DIP switch setting on AMT10
ODO_ENCODER_CPR     = AMT10_PPR * 4
ODO_WHEEL_DIAM_M    = 0.0465     # 48 mm black passive wheel diameter
METERS_PER_ODO_TICK = (math.pi * ODO_WHEEL_DIAM_M) / ODO_ENCODER_CPR

# Open-loop speed-to-duty conversion (~0.52 m/s at 100% PWM / 12 V on 60 mm wheels)
MAX_WHEEL_SPEED_MPS = 0.52

# DE0-Nano SPI Register Map (Odometers only — no speed registers used)
REG_LEFT_ODO  = 0x13
REG_RIGHT_ODO = 0x14
REG_RESET     = 0x7F


class MinibotOdoOnly:
    def __init__(self):
        self.m1_pwm = PWMOutputDevice(pin=LEFT_PWM_PIN, frequency=10000, initial_value=0)
        self.m1_dir = OutputDevice(pin=LEFT_DIR_PIN, initial_value=False)
        self.m2_pwm = PWMOutputDevice(pin=RIGHT_PWM_PIN, frequency=10000, initial_value=0)
        self.m2_dir = OutputDevice(pin=RIGHT_DIR_PIN, initial_value=False)

        self._prev_l_m = 0.0
        self._prev_r_m = 0.0

        self.spi = spidev.SpiDev()
        try:
            self.spi.open(0, 1)
            self.spi.max_speed_hz = 1000000
            self.spi.mode = 0
            print("[SPI] Connected to DE0-Nano on SPI0 CE1")
            self.reset_odometry()
        except Exception as e:
            print(f"[SPI ERROR] {e}")
            self.spi = None

    def reset_odometry(self):
        if self.spi:
            self.spi.xfer2([0xFF, 0x00, 0x00, 0x00, 0x00])
        self._prev_l_m = 0.0
        self._prev_r_m = 0.0

    def set_target_speeds_open_loop(self, left_mps: float, right_mps: float):
        """Converts computed target speeds (m/s) directly to PWM duty cycles without a PID."""
        left_duty = max(min(left_mps / MAX_WHEEL_SPEED_MPS, 1.0), -1.0)
        right_duty = max(min(right_mps / MAX_WHEEL_SPEED_MPS, 1.0), -1.0)

        eff_left = -left_duty if LEFT_MOTOR_INVERTED else left_duty
        eff_right = -right_duty if RIGHT_MOTOR_INVERTED else right_duty

        self.m1_dir.value = eff_left < 0
        self.m1_pwm.value = abs(eff_left)

        self.m2_dir.value = eff_right < 0
        self.m2_pwm.value = abs(eff_right)

    def stop(self):
        self.set_target_speeds_open_loop(0.0, 0.0)

    def _read_spi_reg(self, reg_addr: int) -> int:
        if not self.spi:
            return 0
        rx = self.spi.xfer2([reg_addr & 0x7F, 0x00, 0x00, 0x00, 0x00])
        return struct.unpack(">i", bytes(rx[1:5]))[0]

    def get_odometry(self, dt: float = 0.0):
        """
        Reads passive odometer distances (m) and differentiates them (dl/dt, dr/dt)
        to estimate wheel speeds purely from odometry.
        """
        raw_l_odo = self._read_spi_reg(REG_LEFT_ODO)
        raw_r_odo = self._read_spi_reg(REG_RIGHT_ODO)

        if LEFT_MOTOR_INVERTED:
            raw_l_odo = -raw_l_odo
        if RIGHT_MOTOR_INVERTED:
            raw_r_odo = -raw_r_odo

        left_m = raw_l_odo * METERS_PER_ODO_TICK
        right_m = raw_r_odo * METERS_PER_ODO_TICK

        if dt > 0.0:
            odo_l_mps = (left_m - self._prev_l_m) / dt
            odo_r_mps = (right_m - self._prev_r_m) / dt
        else:
            odo_l_mps, odo_r_mps = 0.0, 0.0

        self._prev_l_m = left_m
        self._prev_r_m = right_m
        return left_m, right_m, odo_l_mps, odo_r_mps

    def drive_straight(self, distance_m: float, max_speed_mps: float = 0.25, loop_hz: int = 50):
        """Drives `distance_m` using passive odometer feedback only (no velocity PID)."""
        self.reset_odometry()
        time.sleep(0.02)

        dt_nominal = 1.0 / loop_hz
        last_time = time.perf_counter()
        kp_dist = 2.0
        kp_heading = 1.5

        while True:
            now = time.perf_counter()
            dt = now - last_time
            last_time = now

            l_m, r_m, _, _ = self.get_odometry(dt)
            avg_dist = 0.5 * (l_m + r_m)
            remaining = distance_m - avg_dist

            if abs(remaining) <= 0.005:  # 5 mm tolerance
                break

            # Compute desired speed from remaining odometer distance
            cmd_speed = max(min(kp_dist * remaining, max_speed_mps), -max_speed_mps)
            if 0 < cmd_speed < 0.09:
                cmd_speed = 0.09
            elif -0.09 < cmd_speed < 0:
                cmd_speed = -0.09

            # Heading correction from left/right odometer difference
            trim = kp_heading * (l_m - r_m)
            self.set_target_speeds_open_loop(cmd_speed - trim, cmd_speed + trim)
            time.sleep(dt_nominal)

        self.stop()

    def rotate_in_place(self, angle_deg: float, max_wheel_mps: float = 0.20, loop_hz: int = 50):
        """Rotates `angle_deg` using passive odometer yaw feedback only (no velocity PID)."""
        self.reset_odometry()
        time.sleep(0.02)

        target_rad = math.radians(angle_deg)
        dt_nominal = 1.0 / loop_hz
        last_time = time.perf_counter()
        kp_omega = 2.5

        while True:
            now = time.perf_counter()
            dt = now - last_time
            last_time = now

            l_m, r_m, _, _ = self.get_odometry(dt)
            current_rad = (r_m - l_m) / ODO_WHEEL_BASE_M
            remaining_rad = target_rad - current_rad

            if abs(remaining_rad) <= math.radians(1.0):  # 1 deg tolerance
                break

            omega = kp_omega * remaining_rad
            wheel_speed = omega * (0.5 * DRIVE_WHEEL_BASE_M)
            wheel_speed = max(min(wheel_speed, max_wheel_mps), -max_wheel_mps)

            if 0 < wheel_speed < 0.08:
                wheel_speed = 0.08
            elif -0.08 < wheel_speed < 0:
                wheel_speed = -0.08

            self.set_target_speeds_open_loop(-wheel_speed, +wheel_speed)
            time.sleep(dt_nominal)

        self.stop()

    def emergency_stop(self):
        try:
            self.stop()
        except Exception:
            pass
        os.system("pinctrl set 12,13,5,6 op dl > /dev/null 2>&1 || raspi-gpio set 12,13,5,6 op dl > /dev/null 2>&1")


if __name__ == "__main__":
    bot = MinibotOdoOnly()
    BIG_SIDE_LENGTH_M = 1.8
    SMALL_SIDE_LENGTH_M= 0.8   # 50 cm square sides
    TURN_ANGLE_DEG = -90.0  # +90 deg = CCW (right turn)

    try:
        for side in range(1):
            bot.drive_straight(SMALL_SIDE_LENGTH_M, max_speed_mps=0.25)
            time.sleep(0.4)

            bot.rotate_in_place(TURN_ANGLE_DEG, max_wheel_mps=0.20)
            time.sleep(0.4)

            bot.drive_straight(BIG_SIDE_LENGTH_M, max_speed_mps=0.25)
            time.sleep(0.4)

            bot.rotate_in_place(TURN_ANGLE_DEG, max_wheel_mps=0.20)
            time.sleep(0.4)

            bot.drive_straight(SMALL_SIDE_LENGTH_M, max_speed_mps=0.25)
            time.sleep(0.4)

            bot.rotate_in_place(TURN_ANGLE_DEG, max_wheel_mps=0.20)
            time.sleep(0.4)

            bot.drive_straight(BIG_SIDE_LENGTH_M, max_speed_mps=0.25)
            time.sleep(0.4)

            bot.rotate_in_place(TURN_ANGLE_DEG, max_wheel_mps=0.20)
            time.sleep(0.4)

        print("\n=== ODOMETRY-ONLY SQUARE COMPLETE ===")

    except KeyboardInterrupt:
        print("\n[STOP] Script interrupted.")
    finally:
        bot.emergency_stop()
        os._exit(0)