"""
Pin-map check that needs no GPIO hardware: reads the constants from the source.

Run:
    python3 -m unittest discover -s tests -v
"""

import os
import re
import unittest

SOURCE = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src", "robot_gpio.py"
)


class PinMapTest(unittest.TestCase):
    def setUp(self):
        with open(SOURCE) as f:
            self.pins = {k: int(v) for k, v in re.findall(r"^(\w+_PIN) = (\d+)", f.read(), re.M)}

    def test_seven_pins_are_defined(self):
        self.assertEqual(len(self.pins), 7)

    def test_no_two_signals_share_a_pin(self):
        self.assertEqual(len(set(self.pins.values())), len(self.pins), self.pins)

    def test_camera_trigger_is_bcm17_and_forward_is_bcm6(self):
        self.assertEqual(self.pins["PLANT_DETECTED_PIN"], 17)
        self.assertEqual(self.pins["FORWARD_PIN"], 6)

    def test_pins_avoid_reserved_gpio(self):
        reserved = {0, 1, 2, 3, 14, 15}   # ID EEPROM, I2C1, UART0
        self.assertFalse(reserved & set(self.pins.values()))


if __name__ == "__main__":
    unittest.main()
