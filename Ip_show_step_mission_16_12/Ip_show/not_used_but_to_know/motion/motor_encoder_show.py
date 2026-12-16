import time
import math
import struct
import spidev

# Motor & Encoder Polarity
LEFT_MOTOR_INVERTED  = True
RIGHT_MOTOR_INVERTED = False

# Drive Wheel Speed Constants (Pololu 37D #4752: 30:1, 64 CPR)
DRIVE_WHEEL_DIAM_M    = 0.060
GEAR_RATIO            = 30.0
MOTOR_ENCODER_CPR     = 64
FPGA_SAMPLE_FREQ_HZ   = 100.0
METERS_PER_MOTOR_TICK = (math.pi * DRIVE_WHEEL_DIAM_M) / (MOTOR_ENCODER_CPR * GEAR_RATIO)

# Passive Odometer Constants (CUI AMT10: 1024 PPR -> 4096 CPR, calibrated 46.41 mm wheel)
AMT10_PPR             = 1024
ODO_ENCODER_CPR       = AMT10_PPR * 4
ODO_WHEEL_DIAM_M      = 0.04641
ODO_WHEEL_BASE_M      = 0.240
METERS_PER_ODO_TICK   = (math.pi * ODO_WHEEL_DIAM_M) / ODO_ENCODER_CPR

# DE0-Nano SPI Register Map
REG_LEFT_SPEED  = 0x10
REG_RIGHT_SPEED = 0x11
REG_LEFT_ODO    = 0x13
REG_RIGHT_ODO   = 0x14


class TelemetryReader:
    def __init__(self, bus: int = 0, device: int = 1):
        self.spi = spidev.SpiDev()
        self.spi.open(bus, device)
        self.spi.max_speed_hz = 1000000
        self.spi.mode = 0
        self.reset_odometry()

    def reset_odometry(self):
        self.spi.xfer2([0xFF, 0x00, 0x00, 0x00, 0x00])

    def _read_reg(self, reg_addr: int) -> int:
        rx = self.spi.xfer2([reg_addr & 0x7F, 0x00, 0x00, 0x00, 0x00])
        return struct.unpack(">i", bytes(rx[1:5]))[0]

    def read(self):
        raw_l_spd = self._read_reg(REG_LEFT_SPEED)
        raw_r_spd = self._read_reg(REG_RIGHT_SPEED)
        raw_l_odo = self._read_reg(REG_LEFT_ODO)
        raw_r_odo = self._read_reg(REG_RIGHT_ODO)

        if LEFT_MOTOR_INVERTED:
            raw_l_spd, raw_l_odo = -raw_l_spd, -raw_l_odo
        if RIGHT_MOTOR_INVERTED:
            raw_r_spd, raw_r_odo = -raw_r_spd, -raw_r_odo

        left_mps  = raw_l_spd * FPGA_SAMPLE_FREQ_HZ * METERS_PER_MOTOR_TICK
        right_mps = raw_r_spd * FPGA_SAMPLE_FREQ_HZ * METERS_PER_MOTOR_TICK
        left_m    = raw_l_odo * METERS_PER_ODO_TICK
        right_m   = raw_r_odo * METERS_PER_ODO_TICK

        return left_mps, right_mps, left_m, right_m

    def close(self):
        self.spi.close()


if __name__ == "__main__":
    reader = TelemetryReader()
    print("[SPI] Reading wheel speeds and odometers (Ctrl+C to stop)...\n")

    try:
        while True:
            l_mps, r_mps, l_m, r_m = reader.read()
            avg_dist_m = 0.5 * (l_m + r_m)
            yaw_deg = math.degrees((r_m - l_m) / ODO_WHEEL_BASE_M)

            print(
                f"\rSpeed [m/s]: L={l_mps:+.3f}, R={r_mps:+.3f}  |  "
                f"Odo [m]: L={l_m:+.4f}, R={r_m:+.4f}  |  "
                f"Dist={avg_dist_m:+.4f}m, Yaw={yaw_deg:+6.1f}°   ",
                end="",
                flush=True,
            )
            time.sleep(0.05)

    except KeyboardInterrupt:
        print("\n[STOP] Done.")
    finally:
        reader.close()