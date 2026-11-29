"""Pins, timings and limits for the Keyestudio KS0223 Raspberry Pi car."""

from __future__ import annotations

import math
from typing import Any

# --- Pins (BCM numbering) ---------------------------------------------------

# BCM pin numbers for the Keyestudio KS0223 Raspberry Pi Motor Drive Shield.
# Forward polarity follows Keyestudio's KS0223 hardware-control guide.
MOTORS: tuple[dict[str, Any], ...] = (
    {"name": "M1", "side": "left", "pwm": 1, "in1": 22, "in2": 23, "forward": (1, 0)},
    {"name": "M2", "side": "left", "pwm": 0, "in1": 20, "in2": 21, "forward": (0, 1)},
    {"name": "M3", "side": "right", "pwm": 12, "in1": 24, "in2": 25, "forward": (1, 0)},
    {"name": "M4", "side": "right", "pwm": 13, "in1": 26, "in2": 27, "forward": (0, 1)},
)
MOTOR_NAMES: tuple[str, ...] = tuple(str(m["name"]) for m in MOTORS)
MOTOR_LABELS: dict[str, str] = {
    "M1": "Левое заднее (M1)",
    "M2": "Левое переднее (M2)",
    "M3": "Правое переднее (M3)",
    "M4": "Правое заднее (M4)",
}
TRIG_PIN = 14
ECHO_PIN = 4
SERVO_PIN = 5

# --- Motors -----------------------------------------------------------------

# Motor PWM generator: "auto" uses DMA-timed pigpio for all 4 motors when
# pigpiod is connected and permits GPIO 0/1, falling back to "rpi_gpio"
# otherwise; "pigpio" requires pigpio; "rpi_gpio" always uses software PWM.
MOTOR_DRIVER = "auto"
MOTOR_PWM_FREQUENCY_HZ = 100  # software PWM frequency on the motor PWM pins
MOTOR_DEADBAND = 0.01  # |value| below this counts as zero (PWM % or direction)
MOTOR_MIN_PWM = 18.0  # lowest effective moving PWM, % (dead-zone skip; 0.0 disables)
MOTOR_KICKSTART_PWM = 40.0  # brief startup pulse to overcome static friction, % (capped by max_pwm; 0.0 disables)
MOTOR_KICKSTART_SECONDS = 0.08  # startup pulse duration, seconds
MAX_PWM_MIN = 20.0  # lowest allowed --max-pwm, %
MAX_PWM_LIMIT = 50.0  # highest allowed --max-pwm, %
DEFAULT_MAX_PWM = 50.0  # default --max-pwm, %
DEFAULT_SPEED_PWM = 30.0  # initial speed setting, % (capped by max PWM)

# --- Servo ------------------------------------------------------------------

SERVO_PWM_FREQUENCY_HZ = 50  # servo PWM frequency, Hz
SERVO_CENTER_DEG = 90.0  # straight ahead, degrees
SERVO_MIN_DEG = 10.0  # hardware limit, degrees
SERVO_MAX_DEG = 170.0  # hardware limit, degrees
SERVO_PERIOD_US = 20000.0  # PWM period at 50 Hz, microseconds

SCAN_MIN_DEG = 20.0  # scan sweep lower bound, degrees
SCAN_MAX_DEG = 160.0  # scan sweep upper bound, degrees
SERVO_MAX_SPEED_DEG_S = 120.0  # servo motion speed (moves and scan), degrees/second
SERVO_UPDATE_SECONDS = 0.02  # servo thread period, seconds
SERVO_MAX_STEP_SECONDS = 0.1  # longest elapsed time counted in one servo step, seconds

# --- Ultrasonic sensor (HC-SR04) ---------------------------------------------

ULTRASONIC_TRIGGER_SETTLE_SECONDS = 0.000003  # TRIG low before the pulse, seconds
ULTRASONIC_TRIGGER_PULSE_SECONDS = 0.000010  # TRIG high pulse width, seconds
ULTRASONIC_TIMEOUT_SECONDS = 0.03  # max wait for each ECHO edge, seconds
SPEED_OF_SOUND_CM_S = 34300.0  # speed of sound, cm/s
ULTRASONIC_MIN_CM = 2.0  # shortest valid reading, cm
ULTRASONIC_MAX_CM = 400.0  # longest valid reading, cm
SENSOR_READ_INTERVAL_SECONDS = 0.16  # time between readings, seconds

# --- Safety and timing ------------------------------------------------------

COMMAND_LEASE_SECONDS = 0.8  # motors stop if no drive command within this time
DRIVE_BLOCK_DISTANCE_MAX_AGE_SECONDS = 0.8  # reading age that can block forward drive
STATE_DISTANCE_MAX_AGE_SECONDS = 1.5  # reading age still reported in state
OBSTACLE_STOP_CM = 15.0  # forward motion stops below this distance, cm
FRONT_CONE_MIN_DEG = 70.0  # servo angle range treated as "looking ahead", degrees
FRONT_CONE_MAX_DEG = 110.0
BACKGROUND_TICK_SECONDS = 0.025  # background loop period, seconds
WORKER_JOIN_TIMEOUT_SECONDS = 1.0  # wait for the background thread on close, seconds
SERVE_POLL_INTERVAL_SECONDS = 0.2  # HTTP server shutdown poll interval, seconds

# --- Web --------------------------------------------------------------------

DEFAULT_HOST = "0.0.0.0"
DEFAULT_PORT = 8765
MAX_REQUEST_BYTES = 4096  # max JSON request body, bytes
PIN_LENGTH = 8  # generated access code length, characters

# --- Speed estimate (no encoders) -------------------------------------------

WHEEL_DIAMETER_M = 0.0675  # wheel diameter, metres
WHEEL_CIRCUMFERENCE_M = math.pi * WHEEL_DIAMETER_M
MOTOR_RPM_AT_RATED_VOLTAGE = 200.0  # motor speed at 100% PWM, rpm

# --- Simulation (fake distance = base + amplitude * sin(...)) ---------------

SIM_DISTANCE_BASE_CM = 155.0
SIM_DISTANCE_AMPLITUDE_CM = 34.0
SIM_PHASE_RATE = 0.65  # radians per second
SIM_ANGLE_DIVISOR_DEG = 75.0  # servo angle contribution to the phase
SIM_DISTANCE_MIN_CM = 35.0
SIM_DISTANCE_MAX_CM = 280.0

# --- servo calibration ---
# Pulse formula: SERVO_CENTER_PULSE_US + (angle + offset - SERVO_CENTER_DEG) * SERVO_US_PER_DEG.
# Default centre correction, degrees (calibration.json overrides).
SERVO_CENTER_OFFSET_DEG = 0.0
# Pulse at SERVO_CENTER_DEG with zero offset, microseconds.
SERVO_CENTER_PULSE_US = 1500.0
SERVO_US_PER_DEG = 11.0  # pulse width change per degree, microseconds
SERVO_OFFSET_LIMIT_DEG = 30.0  # centre correction is clamped to +-this, degrees
SERVO_TRIM_STEP_DEG = 1.0  # one trim button press, degrees
# Idle time after the last move before the pulse is switched off (RPi.GPIO
# only; pigpio keeps the pulse on), seconds.
SERVO_SETTLE_SECONDS = 0.6
# Wait after stopping the RPi.GPIO servo PWM so its thread ends the last period, seconds.
SERVO_PWM_STOP_WAIT_SECONDS = 0.03
# Time to let the servo reach the centre before GPIO cleanup, seconds.
SERVO_PARK_SECONDS = 0.3
# Servo pulse generator: "auto" uses pigpio (DMA-timed, no jitter) when the
# pigpiod daemon is running and falls back to RPi.GPIO software PWM otherwise;
# "pigpio" requires pigpio; "rpi_gpio" always uses software PWM.
SERVO_DRIVER = "auto"

# --- battery ---
# Power monitoring. The Pi has no ADC and the KS0223 shield does not measure the
# battery, so by default only the Pi's own undervoltage flags (vcgencmd) are shown.
# An optional ADS1115 on I2C can measure the 2S Li-ion pack (see DOCS.md).

BATTERY_ADC: str | None = None  # None = ADC off; the only other value is "ads1115"
BATTERY_ADC_I2C_BUS = 1  # I2C bus number (GPIO2 SDA / GPIO3 SCL)
BATTERY_ADC_I2C_ADDRESS = 0x48  # ADS1115 address with ADDR tied to GND
BATTERY_ADC_CHANNEL = 0  # ADS1115 single-ended input A0..A3
BATTERY_DIVIDER_RATIO = 3.0  # Vbat = Vadc * ratio (20k + 10k divider: 8.4 V -> 2.8 V)
BATTERY_ADC_FULL_SCALE_V = 4.096  # ADS1115 range used for readings, volts
BATTERY_FULL_V = 8.4  # pack voltage shown as 100%, volts (2S Li-ion, charged)
BATTERY_EMPTY_V = 6.4  # pack voltage shown as 0%, volts
BATTERY_LOW_V = 6.8  # warning threshold, volts
BATTERY_CRITICAL_V = 6.4  # smooth stop threshold, volts
BATTERY_AVERAGE_SAMPLES = 10  # moving average window, samples
BATTERY_POLL_SECONDS = 3.0  # ADC read period, seconds
BATTERY_CRITICAL_HOLD_SECONDS = 5.0  # voltage must stay critical this long, seconds
BATTERY_RAMP_DOWN_SECONDS = 1.0  # wheel speed ramp to zero at critical, seconds
BATTERY_RAMP_MAX_STEP_SECONDS = 0.1  # longest tick counted in one ramp-down step
BATTERY_THROTTLED_POLL_SECONDS = 3.0  # vcgencmd get_throttled period, seconds
BATTERY_VCGENCMD_TIMEOUT_SECONDS = 1.0  # vcgencmd call timeout, seconds

# --- drive calibration ---

LEFT_TRIM = 1.0  # left side output multiplier, 1.0 = no change
RIGHT_TRIM = 1.0  # right side output multiplier, 1.0 = no change
TRIM_MIN = 0.50  # lowest allowed trim multiplier
TRIM_MAX = 1.00  # highest allowed trim multiplier (trims only reduce a side)
MOTOR_TRIM_MIN = 0.50  # lowest allowed per-motor trim multiplier
MOTOR_TRIM_MAX = 1.25  # highest allowed per-motor trim multiplier
STEERING_TRIM_STEP = 0.02  # one steering trim adjustment step
DRIVE_RAMP_PCT_PER_SECOND = 80.0  # max change of wheel PWM, PWM points per second
