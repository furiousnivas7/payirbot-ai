"""
PayirBot - Raspberry Pi 4 pin map for the Python robot (BCM numbering).

The same assignment as pi_controller/include/payirbot/PinMap.h (the approved
wiring); tests/test_python_robot.py fails if the two ever differ.

Physical header pins are in the comments. Changing a number here is a wiring
change. BCM 0, 1, 2, 3, 14 and 15 (ID EEPROM, I2C1, UART0) are never used.

WARNING: the legacy ESP32 code (robot_gpio.py) uses some of these numbers for
other jobs - e.g. BCM 25 is its "servo 90" output but is STBY here. Never run
the legacy tools on the rewired robot.
"""

PINS = {
    # TB6612FNG motor driver
    "STBY": 25,          # physical 22 - LOW = driver disabled (safe state)
    "PWMA": 12,          # physical 32 - left motor pair speed
    "AIN1": 23,          # physical 16
    "AIN2": 24,          # physical 18
    "PWMB": 13,          # physical 33 - right motor pair speed
    "BIN1": 27,          # physical 13
    "BIN2": 22,          # physical 15
    # Five-channel IR line sensor, S1 = leftmost
    "IR_S1": 5,          # physical 29
    "IR_S2": 6,          # physical 31
    "IR_S3": 16,         # physical 36
    "IR_S4": 20,         # physical 38
    "IR_S5": 21,         # physical 40
    # HC-SR04 ultrasonic sensors (each ECHO needs a voltage divider to 3.3 V)
    "US_LEFT_TRIG": 17,  # physical 11
    "US_LEFT_ECHO": 18,  # physical 12
    "US_RIGHT_TRIG": 26, # physical 37
    "US_RIGHT_ECHO": 19, # physical 35
    # Camera servo
    "SERVO": 4,          # physical 7
}

IR_PINS = tuple(PINS[f"IR_S{i}"] for i in range(1, 6))
RESERVED_BCM = (0, 1, 2, 3, 14, 15)
