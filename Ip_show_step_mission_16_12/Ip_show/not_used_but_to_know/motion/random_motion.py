import os
import random
import math
import time
import signal
from Ip_show.motion.PID import MinibotDriveOdo

bot = MinibotDriveOdo()
x_mm, y_mm, theta_rad = 0.0, 0.0, 0.0

try:
    for i in range (15):
        tx = random.uniform(250.0, 2750.0)
        ty = random.uniform(-750.0, 750.0)

        dx, dy = tx - x_mm, ty - y_mm
        dist_m = math.hypot(dx, dy) / 1000.0
        target_theta = math.atan2(dy, dx)
        turn_deg = math.degrees((target_theta - theta_rad + math.pi) % (2 * math.pi) - math.pi)

        bot.rotate_in_place(turn_deg, max_wheel_mps=0.20)
        time.sleep(0.3)
        bot.drive_straight(dist_m, max_speed_mps=0.25)
        time.sleep(0.3)

        x_mm, y_mm, theta_rad = tx, ty, target_theta

except KeyboardInterrupt:
    print("\n[STOP] Script interrupted.")
finally:
    # Ignore un éventuel 2e Ctrl+C pendant la séquence d'arrêt d'urgence
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    bot.emergency_stop()
    # Quitte immédiatement sans laisser gpiozero repasser les broches en INPUT (pull-up)
    os._exit(0)