import time
from gpiozero import Button

# Raspberry Pi BCM GPIO mapping from schematic (J1-RASP Pin 40 & Pin 37)
USW0_GPIO = 21  # CN14 -> uSW0
USW1_GPIO = 20 # CN15 -> uSW1

# Set to True if pushing the switch connects the signal pin to GND (active-low),
# or False if pushing connects the signal pin to 3.3V (active-high).
ACTIVE_LOW = False


class MicroSwitches:
    def __init__(self, active_low: bool = ACTIVE_LOW, bounce_time: float = 0.02):
        self.usw0 = Button(USW0_GPIO, pull_up=active_low, bounce_time=bounce_time)
        self.usw1 = Button(USW1_GPIO, pull_up=active_low, bounce_time=bounce_time)

    def is_usw0_pushed(self) -> bool:
        """Returns True if uSW0 (CN14) is currently pushed, False otherwise."""
        return bool(self.usw0.is_pressed)

    def is_usw1_pushed(self) -> bool:
        """Returns True if uSW1 (CN15) is currently pushed, False otherwise."""
        return bool(self.usw1.is_pressed)

    def read_both(self) -> tuple[bool, bool]:
        """Returns (uSW0_pushed, uSW1_pushed)."""
        return self.is_usw0_pushed(), self.is_usw1_pushed()

    def any_pushed(self) -> bool:
        """Returns True if at least one microswitch is pushed."""
        return self.is_usw0_pushed() or self.is_usw1_pushed()

    def close(self):
        self.usw0.close()
        self.usw1.close()


if __name__ == "__main__":
    switches = MicroSwitches()
    try:
        while True:
            s0, s1 = switches.read_both()
            print(f"uSW0={s0} | uSW1={s1}")
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        switches.close()