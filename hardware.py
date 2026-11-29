"""GPIO backends: a safe simulation and the RPi.GPIO driver for the KS0223 shield."""

from __future__ import annotations

import logging
import math
import re
import subprocess
import threading
import time
from collections.abc import Mapping
from typing import Any

from config import (
    ECHO_PIN,
    MOTOR_DEADBAND,
    MOTOR_DRIVER,
    MOTOR_LABELS,
    MOTOR_PWM_FREQUENCY_HZ,
    MOTORS,
    SERVO_CENTER_DEG,
    SERVO_CENTER_PULSE_US,
    SERVO_DRIVER,
    SERVO_MAX_DEG,
    SERVO_MIN_DEG,
    SERVO_OFFSET_LIMIT_DEG,
    SERVO_PARK_SECONDS,
    SERVO_PERIOD_US,
    SERVO_PIN,
    SERVO_PWM_FREQUENCY_HZ,
    SERVO_PWM_STOP_WAIT_SECONDS,
    SERVO_US_PER_DEG,
    SIM_ANGLE_DIVISOR_DEG,
    SIM_DISTANCE_AMPLITUDE_CM,
    SIM_DISTANCE_BASE_CM,
    SIM_DISTANCE_MAX_CM,
    SIM_DISTANCE_MIN_CM,
    SIM_PHASE_RATE,
    SPEED_OF_SOUND_CM_S,
    TRIG_PIN,
    ULTRASONIC_MAX_CM,
    ULTRASONIC_MIN_CM,
    ULTRASONIC_TIMEOUT_SECONDS,
    ULTRASONIC_TRIGGER_PULSE_SECONDS,
    ULTRASONIC_TRIGGER_SETTLE_SECONDS,
)

LOG = logging.getLogger("robot_control")

_PINCTRL_LINE_RE = re.compile(r"^\s*(\d+):\s*(\S+)")
_RASPI_GPIO_LINE_RE = re.compile(r"^\s*GPIO\s+(\d+):.*\bfunc=(\S+)")
_VALID_DRIVERS = ("auto", "pigpio", "rpi_gpio")


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def servo_pulse_us(angle: float, offset: float = 0.0) -> float:
    """Pulse width in microseconds for a logical angle plus the centre offset."""
    applied = clamp(angle + offset, SERVO_MIN_DEG, SERVO_MAX_DEG)
    return SERVO_CENTER_PULSE_US + (applied - SERVO_CENTER_DEG) * SERVO_US_PER_DEG


class SimulationBackend:
    """Safe desktop preview backend. It never imports or touches GPIO."""

    is_hardware = False
    servo_holds = True  # no release needed: there is no pulse to jitter

    def __init__(self) -> None:
        self.angle = SERVO_CENTER_DEG
        self.center_offset_deg = 0.0
        self._started = time.monotonic()
        self.servo_driver = "simulation"
        self.motor_driver = "simulation"
        self.gpio_warnings: list[str] = []
        self.last_motors: dict[str, float] = {m["name"]: 0.0 for m in MOTORS}

    def set_motors(self, duties: Mapping[str, float]) -> None:
        for motor in MOTORS:
            name = motor["name"]
            if name in duties:
                value = float(duties[name])
                self.last_motors[name] = 0.0 if abs(value) < MOTOR_DEADBAND else value

    def set_wheels(self, left: float, right: float) -> None:
        self.set_motors({"M1": left, "M2": left, "M3": right, "M4": right})

    def set_servo(self, angle: float) -> None:
        self.angle = angle

    def set_center_offset(self, deg: float) -> None:
        self.center_offset_deg = clamp(
            deg, -SERVO_OFFSET_LIMIT_DEG, SERVO_OFFSET_LIMIT_DEG
        )

    def release_servo(self) -> None:
        pass

    def read_distance_cm(self) -> float:
        phase = time.monotonic() - self._started
        return clamp(
            SIM_DISTANCE_BASE_CM
            + SIM_DISTANCE_AMPLITUDE_CM
            * math.sin(phase * SIM_PHASE_RATE + self.angle / SIM_ANGLE_DIVISOR_DEG),
            SIM_DISTANCE_MIN_CM,
            SIM_DISTANCE_MAX_CM,
        )

    def close(self) -> None:
        pass


class RaspberryPiBackend:
    """RPi.GPIO backend for the KS0223 motor shield."""

    is_hardware = True

    def __init__(self, max_pwm: float, center_offset_deg: float = 0.0):
        try:
            from RPi import GPIO
        except ImportError as exc:
            raise RuntimeError(
                "Не найдена RPi.GPIO. Установите пакет python3-rpi.gpio на Raspberry Pi "
                "или запустите программу с --simulate."
            ) from exc

        self.GPIO = GPIO
        self._lock = threading.RLock()
        self._sensor_lock = threading.Lock()
        self._closed = False
        self._pwm: dict[int, Any] = {}
        # Last IN1/IN2 pattern written per motor name (pins start LOW).
        self._pattern: dict[str, tuple[int, int]] = {}
        self.max_pwm = max_pwm
        self._configured: list[int] = []
        self.center_offset_deg = clamp(
            center_offset_deg, -SERVO_OFFSET_LIMIT_DEG, SERVO_OFFSET_LIMIT_DEG
        )
        self._servo_angle = SERVO_CENTER_DEG  # last logical angle
        self._servo_active = False  # True while a pulse is being sent
        self._servo_pwm: Any = None
        self.servo_driver = "rpi_gpio"
        self.servo_driver_reason = ""
        self.motor_driver = "rpi_gpio"
        self.motor_driver_reason = ""
        self._pigpio_unavailable_reason = ""
        self.gpio_warnings: list[str] = []
        self.last_motors: dict[str, float] = {m["name"]: 0.0 for m in MOTORS}
        self._pigpio: Any = self._connect_pigpio()
        # pigpio pulses are DMA-timed and stay on; software PWM is released when idle.
        self.servo_holds = self.servo_driver == "pigpio"

        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BCM)
        try:
            if not self._try_init_pigpio_motors():
                if self.servo_driver != "pigpio" and self._pigpio is not None:
                    # Neither servo nor motors use pigpio: release the unused handle.
                    try:
                        self._pigpio.stop()
                    except Exception:
                        LOG.exception("Failed to close unused pigpio handle")
                    self._pigpio = None
                for motor in MOTORS:
                    for pin in (motor["in1"], motor["in2"], motor["pwm"]):
                        GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)
                        self._configured.append(pin)
                    pwm = GPIO.PWM(motor["pwm"], MOTOR_PWM_FREQUENCY_HZ)
                    pwm.start(0)
                    self._pwm[motor["pwm"]] = pwm

            GPIO.setup(TRIG_PIN, GPIO.OUT, initial=GPIO.LOW)
            GPIO.setup(ECHO_PIN, GPIO.IN)
            self._configured.extend([TRIG_PIN, ECHO_PIN])
            if self.servo_driver != "pigpio":
                # With pigpio servo the daemon owns SERVO_PIN; RPi.GPIO must not touch it.
                GPIO.setup(SERVO_PIN, GPIO.OUT, initial=GPIO.LOW)
                self._configured.append(SERVO_PIN)
            # Starts the servo pulse directly at the centre (PWM created on demand).
            self.set_servo(SERVO_CENTER_DEG)
            self.set_wheels(0.0, 0.0)
        except Exception:
            for pwm in self._pwm.values():
                try:
                    pwm.stop()
                except Exception:
                    LOG.exception("Failed to stop motor PWM after failed initialisation")
            if self._servo_pwm is not None:
                try:
                    self._servo_pwm.stop()
                except Exception:
                    LOG.exception("Failed to stop servo PWM after failed initialisation")
            self._stop_pigpio()
            try:
                GPIO.cleanup(self._configured)
            except Exception:
                LOG.exception("GPIO cleanup after failed initialisation also failed")
            raise

        self.gpio_warnings = self.check_motor_pins()

    def _connect_pigpio(self) -> Any:
        """Return a connected pigpio handle, or None to use RPi.GPIO software PWM."""
        if SERVO_DRIVER not in _VALID_DRIVERS:
            raise RuntimeError(
                "SERVO_DRIVER в config.py должен быть auto, pigpio или rpi_gpio, "
                f"а не {SERVO_DRIVER!r}."
            )
        if MOTOR_DRIVER not in _VALID_DRIVERS:
            raise RuntimeError(
                "MOTOR_DRIVER в config.py должен быть auto, pigpio или rpi_gpio, "
                f"а не {MOTOR_DRIVER!r}."
            )

        if SERVO_DRIVER == "rpi_gpio":
            self.servo_driver = "rpi_gpio"
            self.servo_driver_reason = "задано SERVO_DRIVER = rpi_gpio"
        if MOTOR_DRIVER == "rpi_gpio":
            self.motor_driver = "rpi_gpio"
            self.motor_driver_reason = "задано MOTOR_DRIVER = rpi_gpio"

        if SERVO_DRIVER == "rpi_gpio" and MOTOR_DRIVER == "rpi_gpio":
            return None

        try:
            import pigpio  # type: ignore[import-not-found,unused-ignore]
        except ImportError:
            self._pigpio_unavailable_reason = "библиотека pigpio не установлена"
        else:
            pi = pigpio.pi()
            if pi.connected:
                if SERVO_DRIVER in ("auto", "pigpio"):
                    self.servo_driver = "pigpio"
                    LOG.info("Servo pulses generated by pigpio")
                return pi
            self._pigpio_unavailable_reason = "служба pigpiod не запущена"
            try:
                pi.stop()
            except Exception:
                LOG.exception("Failed to close an unconnected pigpio handle")

        if SERVO_DRIVER != "rpi_gpio":
            self.servo_driver_reason = self._pigpio_unavailable_reason
            if SERVO_DRIVER == "pigpio":
                raise RuntimeError(
                    f"Серво: {self.servo_driver_reason}. Установите pigpio (см. README) "
                    'или поставьте SERVO_DRIVER = "auto" в config.py.'
                )
            LOG.warning(
                "pigpio unavailable (%s); servo uses RPi.GPIO software PWM and may jitter",
                self.servo_driver_reason,
            )

        if MOTOR_DRIVER == "pigpio":
            raise RuntimeError(
                f"Моторы: {self._pigpio_unavailable_reason}. Установите/запустите pigpio "
                'или поставьте MOTOR_DRIVER = "auto" в config.py.'
            )
        if MOTOR_DRIVER == "auto":
            self.motor_driver_reason = self._pigpio_unavailable_reason
        return None

    def _try_init_pigpio_motors(self) -> bool:
        """Try configuring all 4 motors via pigpio DMA PWM; fall back cleanly on error."""
        if MOTOR_DRIVER == "rpi_gpio":
            self.motor_driver = "rpi_gpio"
            self.motor_driver_reason = "задано MOTOR_DRIVER = rpi_gpio"
            return False
        if self._pigpio is None:
            self.motor_driver = "rpi_gpio"
            if not self.motor_driver_reason:
                self.motor_driver_reason = self._pigpio_unavailable_reason
            return False

        try:
            import pigpio  # type: ignore[import-not-found,unused-ignore]

            output_mode = pigpio.OUTPUT
        except ImportError:
            output_mode = 1

        touched_outputs: list[int] = []
        touched_pwms: list[int] = []
        try:
            for motor in MOTORS:
                in1, in2, pwm_pin = motor["in1"], motor["in2"], motor["pwm"]
                for pin in (in1, in2, pwm_pin):
                    self._pigpio.set_mode(pin, output_mode)
                    touched_outputs.append(pin)
                self._pigpio.write(in1, 0)
                self._pigpio.write(in2, 0)
                self._pigpio.set_PWM_frequency(pwm_pin, MOTOR_PWM_FREQUENCY_HZ)
                self._pigpio.set_PWM_range(pwm_pin, 1000)
                self._pigpio.set_PWM_dutycycle(pwm_pin, 0)
                touched_pwms.append(pwm_pin)
        except Exception as exc:
            for pwm_pin in touched_pwms:
                try:
                    self._pigpio.set_PWM_dutycycle(pwm_pin, 0)
                except Exception:
                    LOG.exception("Failed to reset pigpio PWM pin %s", pwm_pin)
            for pin in touched_outputs:
                try:
                    self._pigpio.write(pin, 0)
                except Exception:
                    LOG.exception("Failed to reset pigpio output pin %s", pin)
            self.motor_driver = "rpi_gpio"
            self.motor_driver_reason = (
                "pigpiod не разрешил GPIO0/GPIO1 (запустите pigpiod с флагом -x -1)"
            )
            if MOTOR_DRIVER == "pigpio":
                raise RuntimeError(f"Моторы: {self.motor_driver_reason}.") from exc
            LOG.warning(
                "pigpio motor PWM unavailable (%s); falling back to RPi.GPIO",
                self.motor_driver_reason,
            )
            return False

        self.motor_driver = "pigpio"
        self.motor_driver_reason = ""
        LOG.info("Motor PWM generated by pigpio")
        return True

    def check_motor_pins(self) -> list[str]:
        """Inspect motor GPIO pin modes via pinctrl/raspi-gpio and report conflicts."""
        pin_map: dict[int, tuple[str, str]] = {}
        for motor in MOTORS:
            name = str(motor["name"])
            for role in ("pwm", "in1", "in2"):
                pin_map[int(motor[role])] = (name, role)
        pins_arg = ",".join(str(pin) for pin in sorted(pin_map))

        tool_used = ""
        stdout = ""
        for tool in ("pinctrl", "raspi-gpio"):
            try:
                proc = subprocess.run(
                    [tool, "get", pins_arg],
                    capture_output=True,
                    text=True,
                    timeout=1.0,
                    check=False,
                )
            except FileNotFoundError:
                continue
            except (OSError, subprocess.SubprocessError) as exc:
                LOG.debug("Failed to run %s get %s: %s", tool, pins_arg, exc)
                break
            if proc.returncode == 0 and proc.stdout:
                tool_used = tool
                stdout = proc.stdout
                break

        warnings: list[str] = []
        if not tool_used:
            self.gpio_warnings = warnings
            return warnings

        for line in stdout.splitlines():
            if tool_used == "pinctrl":
                match = _PINCTRL_LINE_RE.match(line)
                if not match:
                    continue
                pin = int(match.group(1))
                mode = match.group(2)
                is_output = mode == "op"
            else:
                match = _RASPI_GPIO_LINE_RE.match(line)
                if not match:
                    continue
                pin = int(match.group(1))
                mode = f"func={match.group(2)}"
                is_output = match.group(2) == "OUTPUT"

            if pin not in pin_map or is_output:
                continue
            motor_name, role = pin_map[pin]
            label = MOTOR_LABELS.get(motor_name, motor_name)
            warning = (
                f"{label}: пин {role.upper()} (GPIO {pin}) не в режиме выхода ({mode}). "
                "Проверьте /boot/firmware/config.txt: добавьте force_eeprom_read=0, "
                "disable_poe_fan=1 и отключите I2S/SPI1 на GPIO 20/21 при конфликте."
            )
            LOG.warning(warning)
            warnings.append(warning)

        self.gpio_warnings = warnings
        return warnings

    def _stop_pigpio(self) -> None:
        self._closed = True
        if self._pigpio is None:
            return
        if self.servo_driver == "pigpio":
            try:
                self._pigpio.set_servo_pulsewidth(SERVO_PIN, 0)
            except Exception:
                LOG.exception("Failed to switch off the pigpio servo pulse")
        if self.motor_driver == "pigpio":
            for motor in MOTORS:
                for pwm_or_pin, is_pwm in (
                    (motor["pwm"], True),
                    (motor["in1"], False),
                    (motor["in2"], False),
                ):
                    try:
                        if is_pwm:
                            self._pigpio.set_PWM_dutycycle(pwm_or_pin, 0)
                        else:
                            self._pigpio.write(pwm_or_pin, 0)
                    except Exception:
                        LOG.exception("Failed to switch off pigpio motor pin %s", pwm_or_pin)
        try:
            self._pigpio.stop()
        except Exception:
            LOG.exception("Failed to close the pigpio connection")
        self._pigpio = None

    def set_motors(self, duties: Mapping[str, float]) -> None:
        with self._lock:
            commands: dict[str, float] = {}
            for motor in MOTORS:
                name = str(motor["name"])
                val = float(duties.get(name, 0.0))
                if not math.isfinite(val):
                    raise ValueError(f"Мощность {name} должна быть конечным числом")
                commands[name] = val

            use_pigpio = self.motor_driver == "pigpio" and self._pigpio is not None
            if all(abs(val) < MOTOR_DEADBAND for val in commands.values()):
                # Full stop: cut every duty cycle at once, then release the IN pins.
                if use_pigpio:
                    for motor in MOTORS:
                        self._pigpio.set_PWM_dutycycle(motor["pwm"], 0)
                else:
                    for pwm in self._pwm.values():
                        pwm.ChangeDutyCycle(0)

            for motor in MOTORS:
                name = str(motor["name"])
                signed = commands[name]
                in1, in2, pwm_pin = motor["in1"], motor["in2"], motor["pwm"]
                if abs(signed) < MOTOR_DEADBAND:
                    if use_pigpio:
                        self._pigpio.set_PWM_dutycycle(pwm_pin, 0)
                        self._pigpio.write(in1, 0)
                        self._pigpio.write(in2, 0)
                    else:
                        self._pwm[pwm_pin].ChangeDutyCycle(0)
                        self.GPIO.output(in1, self.GPIO.LOW)
                        self.GPIO.output(in2, self.GPIO.LOW)
                    self._pattern[name] = (0, 0)
                    self.last_motors[name] = 0.0
                    continue

                forward1, forward2 = motor["forward"]
                pair = (forward1, forward2) if signed > 0 else (forward2, forward1)
                duty = clamp(abs(signed), 0.0, self.max_pwm)
                if self._pattern.get(name) != pair:
                    # Direction change or start: drop the duty before switching IN pins.
                    if use_pigpio:
                        self._pigpio.set_PWM_dutycycle(pwm_pin, 0)
                    else:
                        self._pwm[pwm_pin].ChangeDutyCycle(0)
                    self._pattern[name] = pair

                # Always write IN1/IN2 explicitly for non-zero speed without dropping
                # PWM when direction is unchanged (avoids power dips on repeat commands).
                if use_pigpio:
                    self._pigpio.write(in1, 1 if pair[0] else 0)
                    self._pigpio.write(in2, 1 if pair[1] else 0)
                    self._pigpio.set_PWM_dutycycle(
                        pwm_pin, max(0, min(1000, round(duty * 10.0)))
                    )
                else:
                    self.GPIO.output(in1, self.GPIO.HIGH if pair[0] else self.GPIO.LOW)
                    self.GPIO.output(in2, self.GPIO.HIGH if pair[1] else self.GPIO.LOW)
                    self._pwm[pwm_pin].ChangeDutyCycle(duty)
                self.last_motors[name] = math.copysign(duty, signed)

    def set_wheels(self, left: float, right: float) -> None:
        self.set_motors({"M1": left, "M2": left, "M3": right, "M4": right})

    def _apply_servo_locked(self) -> None:
        pulse = servo_pulse_us(self._servo_angle, self.center_offset_deg)
        if self.servo_driver == "pigpio" and self._pigpio is not None:
            self._pigpio.set_servo_pulsewidth(SERVO_PIN, round(pulse))
        else:
            duty = pulse / SERVO_PERIOD_US * 100.0
            if self._servo_pwm is None:
                # After a release (or at start): begin at the wanted duty, never 0.
                self._servo_pwm = self.GPIO.PWM(SERVO_PIN, SERVO_PWM_FREQUENCY_HZ)
                self._servo_pwm.start(duty)
            else:
                self._servo_pwm.ChangeDutyCycle(duty)
        self._servo_active = True

    def set_servo(self, angle: float) -> None:
        with self._lock:
            self._servo_angle = clamp(angle, SERVO_MIN_DEG, SERVO_MAX_DEG)
            self._apply_servo_locked()

    def set_center_offset(self, deg: float) -> None:
        with self._lock:
            self.center_offset_deg = clamp(
                deg, -SERVO_OFFSET_LIMIT_DEG, SERVO_OFFSET_LIMIT_DEG
            )
            if self._servo_active:
                self._apply_servo_locked()

    def release_servo(self) -> None:
        """Stop sending pulses so the servo does not jitter while idle."""
        pwm = None
        with self._lock:
            if self.servo_driver == "pigpio" and self._pigpio is not None:
                self._pigpio.set_servo_pulsewidth(SERVO_PIN, 0)
            elif self._servo_pwm is not None:
                # stop() ends the software PWM thread after its current period,
                # unlike ChangeDutyCycle(0), which can cut a pulse short.
                pwm = self._servo_pwm
                self._servo_pwm = None
                pwm.stop()
            self._servo_active = False
        if pwm is not None:
            # Let the old PWM thread exit before a new PWM may use the pin.
            time.sleep(SERVO_PWM_STOP_WAIT_SECONDS)

    def read_distance_cm(self) -> float | None:
        if self._closed:
            return None
        gpio = self.GPIO
        with self._sensor_lock:
            if self._closed:
                return None
            gpio.output(TRIG_PIN, gpio.LOW)
            time.sleep(ULTRASONIC_TRIGGER_SETTLE_SECONDS)
            gpio.output(TRIG_PIN, gpio.HIGH)
            time.sleep(ULTRASONIC_TRIGGER_PULSE_SECONDS)
            gpio.output(TRIG_PIN, gpio.LOW)

            deadline = time.monotonic() + ULTRASONIC_TIMEOUT_SECONDS
            while gpio.input(ECHO_PIN) == 0:
                if self._closed or time.monotonic() >= deadline:
                    return None
            pulse_start = time.monotonic()

            deadline = pulse_start + ULTRASONIC_TIMEOUT_SECONDS
            while gpio.input(ECHO_PIN) == 1:
                if self._closed or time.monotonic() >= deadline:
                    return None
            pulse_end = time.monotonic()

        distance = (pulse_end - pulse_start) * SPEED_OF_SOUND_CM_S / 2.0
        if distance < ULTRASONIC_MIN_CM or distance > ULTRASONIC_MAX_CM:
            return None
        return distance

    def close(self) -> None:
        self._closed = True
        with self._lock:
            try:
                self.set_wheels(0.0, 0.0)
                try:
                    self.set_servo(SERVO_CENTER_DEG)
                    time.sleep(SERVO_PARK_SECONDS)
                except Exception:
                    LOG.exception("Failed to centre the servo on close")
                for pwm in self._pwm.values():
                    try:
                        pwm.stop()
                    except Exception:
                        LOG.exception("Failed to stop motor PWM on close")
                if self._servo_pwm is not None:
                    try:
                        self._servo_pwm.stop()
                    except Exception:
                        LOG.exception("Failed to stop servo PWM on close")
            finally:
                with self._sensor_lock:
                    self._stop_pigpio()
                    self.GPIO.cleanup(self._configured)
