"""Robot state, command lease watchdog, servo scan and obstacle stop."""

from __future__ import annotations

import json
import logging
import math
import os
import threading
import time
from collections.abc import Mapping
from pathlib import Path
from typing import Any

import calibration
from battery import BatteryMonitor
from calibration import CALIBRATION_PATH, FORMAT_VERSION, load_section, save_section
from config import (
    BACKGROUND_TICK_SECONDS,
    BATTERY_RAMP_DOWN_SECONDS,
    BATTERY_RAMP_MAX_STEP_SECONDS,
    COMMAND_LEASE_SECONDS,
    DEFAULT_SPEED_PWM,
    DRIVE_BLOCK_DISTANCE_MAX_AGE_SECONDS,
    DRIVE_RAMP_PCT_PER_SECOND,
    FRONT_CONE_MAX_DEG,
    FRONT_CONE_MIN_DEG,
    LEFT_TRIM,
    MOTOR_DEADBAND,
    MOTOR_KICKSTART_PWM,
    MOTOR_KICKSTART_SECONDS,
    MOTOR_MIN_PWM,
    MOTOR_NAMES,
    MOTOR_RPM_AT_RATED_VOLTAGE,
    MOTOR_TRIM_MAX,
    MOTOR_TRIM_MIN,
    MOTORS,
    OBSTACLE_STOP_CM,
    RIGHT_TRIM,
    SCAN_MAX_DEG,
    SCAN_MIN_DEG,
    SENSOR_READ_INTERVAL_SECONDS,
    SERVO_CENTER_DEG,
    SERVO_CENTER_OFFSET_DEG,
    SERVO_MAX_DEG,
    SERVO_MAX_SPEED_DEG_S,
    SERVO_MAX_STEP_SECONDS,
    SERVO_MIN_DEG,
    SERVO_OFFSET_LIMIT_DEG,
    SERVO_SETTLE_SECONDS,
    SERVO_UPDATE_SECONDS,
    STATE_DISTANCE_MAX_AGE_SECONDS,
    TRIM_MAX,
    TRIM_MIN,
    WHEEL_CIRCUMFERENCE_M,
    WORKER_JOIN_TIMEOUT_SECONDS,
)
from hardware import clamp

LOG = logging.getLogger("robot_control")


def _checked_trim(
    name: str,
    value: float,
    default: float,
    low: float = TRIM_MIN,
    high: float = TRIM_MAX,
) -> float:
    """Clamp a stored trim to the allowed range; use default if not finite."""
    if not math.isfinite(value):
        LOG.warning("%s=%r is not finite, using %s", name, value, default)
        return default
    clamped = clamp(value, low, high)
    if clamped != value:
        LOG.warning(
            "%s=%s is outside %s..%s, using %s",
            name,
            value,
            low,
            high,
            clamped,
        )
    return clamped


def _default_motor_trims() -> dict[str, float]:
    return {name: 1.0 for name in MOTOR_NAMES}


def _default_motor_invert() -> dict[str, bool]:
    return {name: False for name in MOTOR_NAMES}


def _zero_motors() -> dict[str, float]:
    return {name: 0.0 for name in MOTOR_NAMES}


def load_drive_calibration(path: Path = CALIBRATION_PATH) -> dict[str, Any]:
    """Load drive calibration (side trims, per-motor trims and polarity inversions)."""
    with calibration._lock:
        section = calibration._read_all(path).get("drive")

    left_trim = LEFT_TRIM
    right_trim = RIGHT_TRIM
    motor_trims = _default_motor_trims()
    motor_invert = _default_motor_invert()

    if not isinstance(section, dict):
        return {
            "left_trim": left_trim,
            "right_trim": right_trim,
            "motor_trims": motor_trims,
            "motor_invert": motor_invert,
        }

    for key, attr_default, setter in (
        ("left_trim", LEFT_TRIM, "left"),
        ("right_trim", RIGHT_TRIM, "right"),
    ):
        raw = section.get(key)
        if isinstance(raw, bool) or not isinstance(raw, (int, float)):
            if key in section:
                LOG.warning(
                    "Ignoring non-numeric drive.%s in %s", key, path
                )
            continue
        checked = _checked_trim(key, float(raw), attr_default, TRIM_MIN, TRIM_MAX)
        if setter == "left":
            left_trim = checked
        else:
            right_trim = checked

    raw_trims = section.get("motor_trims")
    if isinstance(raw_trims, dict):
        for name in MOTOR_NAMES:
            if name not in raw_trims:
                continue
            raw_val = raw_trims[name]
            if isinstance(raw_val, bool) or not isinstance(raw_val, (int, float)):
                LOG.warning(
                    "Ignoring non-numeric drive.motor_trims.%s in %s", name, path
                )
                continue
            motor_trims[name] = _checked_trim(
                f"motor_trims.{name}",
                float(raw_val),
                1.0,
                MOTOR_TRIM_MIN,
                MOTOR_TRIM_MAX,
            )
    elif "motor_trims" in section:
        LOG.warning("Ignoring invalid drive.motor_trims in %s", path)

    raw_invert = section.get("motor_invert")
    if isinstance(raw_invert, dict):
        for name in MOTOR_NAMES:
            if name not in raw_invert:
                continue
            raw_flag = raw_invert[name]
            if isinstance(raw_flag, bool):
                motor_invert[name] = raw_flag
            else:
                LOG.warning(
                    "Ignoring non-boolean drive.motor_invert.%s in %s", name, path
                )
    elif "motor_invert" in section:
        LOG.warning("Ignoring invalid drive.motor_invert in %s", path)

    return {
        "left_trim": left_trim,
        "right_trim": right_trim,
        "motor_trims": motor_trims,
        "motor_invert": motor_invert,
    }


def save_drive_calibration(
    left_trim: float,
    right_trim: float,
    motor_trims: Mapping[str, float] | None = None,
    motor_invert: Mapping[str, bool] | None = None,
    path: Path = CALIBRATION_PATH,
) -> None:
    """Atomically save the extended ``drive`` section to calibration.json."""
    with calibration._lock:
        data = calibration._read_all(path)
        existing = data.get("drive")
        existing_trims = (
            existing.get("motor_trims") if isinstance(existing, dict) else None
        )
        existing_invert = (
            existing.get("motor_invert") if isinstance(existing, dict) else None
        )

        trims_out = _default_motor_trims()
        if isinstance(existing_trims, dict):
            for name in MOTOR_NAMES:
                raw_val = existing_trims.get(name)
                if not isinstance(raw_val, bool) and isinstance(raw_val, (int, float)):
                    trims_out[name] = _checked_trim(
                        f"motor_trims.{name}",
                        float(raw_val),
                        1.0,
                        MOTOR_TRIM_MIN,
                        MOTOR_TRIM_MAX,
                    )
        if motor_trims is not None:
            for name in MOTOR_NAMES:
                if name in motor_trims:
                    trims_out[name] = round(
                        _checked_trim(
                            f"motor_trims.{name}",
                            float(motor_trims[name]),
                            1.0,
                            MOTOR_TRIM_MIN,
                            MOTOR_TRIM_MAX,
                        ),
                        3,
                    )

        invert_out = _default_motor_invert()
        if isinstance(existing_invert, dict):
            for name in MOTOR_NAMES:
                if isinstance(existing_invert.get(name), bool):
                    invert_out[name] = existing_invert[name]
        if motor_invert is not None:
            for name in MOTOR_NAMES:
                if name in motor_invert:
                    invert_out[name] = bool(motor_invert[name])

        data["version"] = FORMAT_VERSION
        data["drive"] = {
            "left_trim": round(
                _checked_trim("left_trim", float(left_trim), LEFT_TRIM), 3
            ),
            "right_trim": round(
                _checked_trim("right_trim", float(right_trim), RIGHT_TRIM), 3
            ),
            "motor_trims": trims_out,
            "motor_invert": invert_out,
        }
        tmp = path.with_name(path.name + ".tmp")
        with open(tmp, "w", encoding="utf-8") as fh:
            fh.write(json.dumps(data, indent=2, sort_keys=True) + "\n")
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, path)


def load_servo_offset() -> float:
    """Saved servo centre offset from calibration.json, clamped to the allowed range."""
    return clamp(
        load_section("servo", {"center_offset_deg": SERVO_CENTER_OFFSET_DEG})[
            "center_offset_deg"
        ],
        -SERVO_OFFSET_LIMIT_DEG,
        SERVO_OFFSET_LIMIT_DEG,
    )


class RobotController:
    def __init__(
        self,
        backend: Any,
        max_pwm: float,
        ultrasonic_enabled: bool,
        battery: BatteryMonitor | None = None,
    ):
        self.backend = backend
        self.battery = battery
        self.max_pwm = max_pwm
        self.ultrasonic_enabled = ultrasonic_enabled
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.worker: threading.Thread | None = None
        self.servo_stop_event = threading.Event()
        self.servo_worker: threading.Thread | None = None
        # target_*: commanded direction x speed (PWM %). left/right: ramped
        # values actually applied (before trim).
        self.target_left = 0.0
        self.target_right = 0.0
        self.left = 0.0
        self.right = 0.0
        drive_cal = load_drive_calibration()
        self.left_trim: float = drive_cal["left_trim"]
        self.right_trim: float = drive_cal["right_trim"]
        self.motor_trims: dict[str, float] = dict(drive_cal["motor_trims"])
        self.motor_invert: dict[str, bool] = dict(drive_cal["motor_invert"])
        self._test_motor: str | None = None
        self._test_target: float = 0.0
        self._kickstart_until: dict[str, float] = {}
        self._applied_motors: dict[str, float] | None = None
        self._applied: tuple[float, float] | None = None
        self._last_loop_error: str | None = None
        self._last_motor_error: str | None = None
        self._last_ramp_time = time.monotonic()
        self._last_battery_check = time.monotonic()
        self.speed_setting = min(DEFAULT_SPEED_PWM, max_pwm)
        # servo_angle: current (smoothly moving) angle; servo_target: where it goes.
        self.servo_angle = SERVO_CENTER_DEG
        self.servo_target = SERVO_CENTER_DEG
        self.scan_enabled = False
        self.distance_cm: float | None = None
        self.distance_updated = 0.0
        self.distance_angle = SERVO_CENTER_DEG
        self.command_deadline = 0.0
        self.last_command = "Остановлена"
        self.message = "Готова к подключению"
        self.fault = ""
        self._last_sensor_read = 0.0
        # Last angle sent to the backend (the backend is centred at start);
        # None forces a re-send. Only the servo thread calls backend.set_servo
        # and writes _servo_sent; other threads request a re-send via the flag.
        self._servo_sent: float | None = SERVO_CENTER_DEG
        self._servo_resend = False
        self._servo_moved_at = time.monotonic()
        self._servo_released = False
        self._last_servo_error: str | None = None
        self.servo_offset_deg = load_servo_offset()
        self.backend.set_center_offset(self.servo_offset_deg)
        LOG.info("Servo centre offset: %+.1f deg", self.servo_offset_deg)

    def start(self) -> None:
        # The worker enforces the command lease and updates servo/sensor state.
        self.worker = threading.Thread(
            target=self._background_loop, name="robot-io", daemon=True
        )
        self.worker.start()
        # Separate thread: smooth servo motion is not delayed by the HC-SR04 read
        # and cannot delay the lease/stop logic.
        self.servo_worker = threading.Thread(
            target=self._servo_loop, name="robot-servo", daemon=True
        )
        self.servo_worker.start()

    def _has_active_motion_locked(self) -> bool:
        return bool(
            self.left
            or self.right
            or self.target_left
            or self.target_right
            or self._test_motor is not None
        )

    def _background_loop(self) -> None:
        while not self.stop_event.wait(BACKGROUND_TICK_SECONDS):
            try:
                self._background_tick(time.monotonic())
                self._last_loop_error = None
            except Exception as exc:
                text = f"{type(exc).__name__}: {exc}"
                is_new = text != self._last_loop_error
                self._last_loop_error = text
                if is_new:
                    LOG.exception("Background loop error; stopping motors")
                with self.lock:
                    self.fault = "Внутренняя ошибка: " + str(exc)
                    try:
                        self._stop_locked("Внутренняя ошибка — остановлена")
                    except Exception:
                        if is_new:
                            LOG.exception("Could not stop motors after a loop error")

    def _background_tick(self, now: float) -> None:
        with self.lock:
            self._check_battery_locked(now)
            if (
                self.command_deadline
                and now > self.command_deadline
                and self._has_active_motion_locked()
            ):
                try:
                    self._stop_locked("Потеряна связь — аварийная остановка")
                except Exception as exc:
                    LOG.exception("Motor error during lease stop")
                    self.fault = "Ошибка моторов: " + str(exc)
            self._ramp_locked(now)
            if self._motor_outputs_locked(now) != self._applied_motors:
                # Outputs changed without a ramp step (kickstart end, zero drive
                # during a wheel test) or a previous set_motors failed: re-send.
                self._safe_apply_locked(now, "output update")

        if (
            self.ultrasonic_enabled
            and now - self._last_sensor_read >= SENSOR_READ_INTERVAL_SECONDS
        ):
            try:
                measured = self.backend.read_distance_cm()
                with self.lock:
                    if measured is not None:
                        self.distance_cm = measured
                        self.distance_updated = time.monotonic()
                        self.distance_angle = self.servo_angle
                        if (
                            self.distance_cm < OBSTACLE_STOP_CM
                            and FRONT_CONE_MIN_DEG
                            <= self.distance_angle
                            <= FRONT_CONE_MAX_DEG
                            and (
                                (self.left > 0 and self.right > 0)
                                or (self.target_left > 0 and self.target_right > 0)
                                or (
                                    self._test_motor is not None
                                    and self._test_target > 0
                                )
                            )
                        ):
                            self._stop_locked("Препятствие ближе 15 см — остановлена")
            except Exception as exc:
                fault = "Ошибка датчика: " + str(exc)
                with self.lock:
                    if fault != self.fault:
                        LOG.error("Sensor error: %s", exc, exc_info=exc)
                    self.fault = fault
            self._last_sensor_read = now

    def _servo_loop(self) -> None:
        last = time.monotonic()
        while not self.servo_stop_event.wait(SERVO_UPDATE_SECONDS):
            now = time.monotonic()
            # Real elapsed time, capped so a stalled thread does not jump the servo.
            dt = clamp(now - last, 0.0, SERVO_MAX_STEP_SECONDS)
            last = now
            try:
                self._servo_tick(now, dt)
                self._last_servo_error = None
            except Exception as exc:
                text = f"{type(exc).__name__}: {exc}"
                if text != self._last_servo_error:
                    LOG.exception("Servo error; scan disabled")
                self._last_servo_error = text
                with self.lock:
                    self.fault = "Ошибка сервопривода: " + str(exc)
                    self.scan_enabled = False

    def _servo_tick(self, now: float, dt: float) -> None:
        """Move servo_angle toward servo_target; backend calls run outside self.lock."""
        with self.lock:
            if self._servo_resend:
                self._servo_resend = False
                self._servo_sent = None
            if self.scan_enabled and self.servo_angle == self.servo_target:
                self.servo_target = (
                    SCAN_MIN_DEG if self.servo_target == SCAN_MAX_DEG else SCAN_MAX_DEG
                )
            self.servo_angle = self._approach(
                self.servo_angle, self.servo_target, SERVO_MAX_SPEED_DEG_S * dt
            )
            send = self.servo_angle if self.servo_angle != self._servo_sent else None
            idle = not self.scan_enabled and self.servo_angle == self.servo_target
        if send is not None:
            # On failure _servo_sent keeps the old value, so the next step retries.
            self.backend.set_servo(send)
            self._servo_sent = send
            self._servo_moved_at = now
            self._servo_released = False
        elif (
            idle
            and not getattr(self.backend, "servo_holds", True)
            and not self._servo_released
            and now - self._servo_moved_at >= SERVO_SETTLE_SECONDS
        ):
            # Software PWM only: stop the pulse once settled, no idle jitter.
            self._servo_released = True
            self.backend.release_servo()

    def _check_battery_locked(self, now: float) -> None:
        """Ramp the wheels to zero and stop while the ADC reports a critical pack."""
        # Real time since the previous tick: HC-SR04 reads can make ticks longer.
        elapsed = clamp(
            now - self._last_battery_check, 0.0, BATTERY_RAMP_MAX_STEP_SECONDS
        )
        self._last_battery_check = now
        if self.battery is None or not self.battery.is_critical():
            return
        if not self._has_active_motion_locked():
            return
        # One step per background tick; no sleeping while holding the lock.
        step = self.max_pwm * elapsed / BATTERY_RAMP_DOWN_SECONDS
        # Keep the lease alive so the ramp is not cut short by the lease stop.
        self.command_deadline = now + COMMAND_LEASE_SECONDS
        self.left = math.copysign(max(0.0, abs(self.left) - step), self.left)
        self.right = math.copysign(max(0.0, abs(self.right) - step), self.right)
        # Targets follow the ramp-down so the drive ramp does not pull speed back up.
        self.target_left, self.target_right = self.left, self.right
        if self._test_motor is not None:
            self._test_target = math.copysign(
                max(0.0, abs(self._test_target) - step), self._test_target
            )
        try:
            if (
                abs(self.left) < MOTOR_DEADBAND
                and abs(self.right) < MOTOR_DEADBAND
                and (
                    self._test_motor is None
                    or abs(self._test_target) < MOTOR_DEADBAND
                )
            ):
                self._stop_locked("Критический заряд батареи — остановлена")
                return
            self._apply_locked(now)
        except Exception as exc:
            LOG.exception("Motor error during battery ramp-down")
            self.fault = "Ошибка моторов: " + str(exc)
            try:
                self._stop_locked("Критический заряд батареи — остановлена")
            except Exception:
                LOG.exception("Could not stop motors after a motor error")

    @staticmethod
    def _approach(current: float, target: float, step: float) -> float:
        if target > current:
            return min(target, current + step)
        return max(target, current - step)

    @classmethod
    def _approach_side(cls, current: float, target: float, step: float) -> float:
        """Ramp a side speed while skipping the motor dead-zone on start/stop."""
        if current == target:
            return current
        if MOTOR_MIN_PWM <= 0.0:
            return cls._approach(current, target, step)

        if abs(target) < MOTOR_DEADBAND:
            if abs(current) < MOTOR_MIN_PWM:
                return 0.0
            next_val = cls._approach(current, 0.0, step)
            return 0.0 if abs(next_val) < MOTOR_MIN_PWM else next_val

        if current != 0.0 and current * target < 0.0:
            if abs(current) <= step:
                return 0.0
            return cls._approach(current, 0.0, step)

        if (
            abs(current) < MOTOR_MIN_PWM
            and abs(target) >= MOTOR_MIN_PWM
            and (current == 0.0 or current * target > 0.0)
        ):
            return math.copysign(min(abs(target), MOTOR_MIN_PWM), target)

        return cls._approach(current, target, step)

    def _output_locked(self) -> tuple[float, float]:
        limit = self.max_pwm
        return (
            clamp(self.left * self.left_trim, -limit, limit),
            clamp(self.right * self.right_trim, -limit, limit),
        )

    def _motor_outputs_locked(self, now: float) -> dict[str, float]:
        """Compute per-motor PWM outputs with trims, inversion and kickstart."""
        outputs: dict[str, float] = {}
        kick_active = MOTOR_KICKSTART_PWM > 0.0 and MOTOR_KICKSTART_SECONDS > 0.0
        kick_pwm = min(MOTOR_KICKSTART_PWM, self.max_pwm)
        prev_motors = self._applied_motors or {}

        for motor in MOTORS:
            name = str(motor["name"])
            if self._test_motor is not None:
                raw = self._test_target if name == self._test_motor else 0.0
            else:
                side_val = self.left if motor["side"] == "left" else self.right
                side_trim = (
                    self.left_trim if motor["side"] == "left" else self.right_trim
                )
                raw = side_val * side_trim

            sign = -1.0 if self.motor_invert.get(name, False) else 1.0
            out = clamp(
                raw * self.motor_trims.get(name, 1.0) * sign,
                -self.max_pwm,
                self.max_pwm,
            )
            if abs(out) < MOTOR_DEADBAND:
                self._kickstart_until.pop(name, None)
                outputs[name] = 0.0
                continue

            if kick_active:
                prev = prev_motors.get(name, 0.0)
                if abs(prev) < MOTOR_DEADBAND and name not in self._kickstart_until:
                    self._kickstart_until[name] = now + MOTOR_KICKSTART_SECONDS
                deadline = self._kickstart_until.get(name)
                if deadline is not None:
                    if now < deadline:
                        out = math.copysign(max(abs(out), kick_pwm), out)
                    else:
                        self._kickstart_until.pop(name, None)
            else:
                self._kickstart_until.pop(name, None)

            outputs[name] = out
        return outputs

    def _apply_locked(self, now: float | None = None) -> None:
        """Send per-motor outputs (trims, inversion, kickstart) if changed."""
        if now is None:
            now = time.monotonic()
        outputs = self._motor_outputs_locked(now)
        if outputs != self._applied_motors:
            self.backend.set_motors(outputs)
            self._applied_motors = dict(outputs)
            self._applied = self._output_locked()

    def _safe_apply_locked(self, now: float, context: str) -> None:
        try:
            self._apply_locked(now)
            self._last_motor_error = None
        except Exception as exc:
            # The tick retries a failed apply every cycle: log each error once.
            text = f"{type(exc).__name__}: {exc}"
            is_new = text != self._last_motor_error
            self._last_motor_error = text
            if is_new:
                LOG.exception("Motor error during %s; motors stopped", context)
            self.fault = "Ошибка моторов: " + str(exc)
            self.left = self.right = 0.0
            self.target_left = self.target_right = 0.0
            self._test_motor = None
            self._test_target = 0.0
            self._kickstart_until.clear()
            self.command_deadline = 0.0
            self._applied = None
            self._applied_motors = None
            try:
                zeros = _zero_motors()
                self.backend.set_motors(zeros)
                self._applied = (0.0, 0.0)
                self._applied_motors = zeros
            except Exception:
                if is_new:
                    LOG.exception("Could not stop motors after a motor error")

    def _ramp_locked(self, now: float) -> None:
        dt = max(0.0, now - self._last_ramp_time)
        self._last_ramp_time = now
        if (self.left, self.right) == (self.target_left, self.target_right):
            return
        step = DRIVE_RAMP_PCT_PER_SECOND * dt
        self.left = self._approach_side(self.left, self.target_left, step)
        self.right = self._approach_side(self.right, self.target_right, step)
        self._safe_apply_locked(now, "ramp")

    def _stop_locked(self, reason: str = "Остановлена") -> None:
        self.left = self.right = 0.0
        self.target_left = self.target_right = 0.0
        self._test_motor = None
        self._test_target = 0.0
        self._kickstart_until.clear()
        self.command_deadline = 0.0
        # Unknown until the stop succeeds; while _applied_motors differs from
        # the computed outputs, the background tick re-sends them.
        self._applied = None
        self._applied_motors = None
        zeros = _zero_motors()
        self.backend.set_motors(zeros)
        self._applied = (0.0, 0.0)
        self._applied_motors = zeros
        self.last_command = reason
        self.message = reason

    def stop(self, reason: str = "Остановлена") -> dict[str, Any]:
        with self.lock:
            self._stop_locked(reason)
            return self.state_locked()

    def _check_drive_safety_locked(
        self, now: float, is_moving: bool, is_forward: bool
    ) -> bool:
        """Check critical battery and front obstacle; return True if drive is allowed."""
        if (
            self.battery is not None
            and self.battery.is_critical()
            and is_moving
        ):
            self.message = (
                "Критический заряд батареи — движение заблокировано до перезапуска"
            )
            return False
        if (
            is_forward
            and self.distance_cm is not None
            and now - self.distance_updated < DRIVE_BLOCK_DISTANCE_MAX_AGE_SECONDS
            and FRONT_CONE_MIN_DEG <= self.distance_angle <= FRONT_CONE_MAX_DEG
            and self.distance_cm < OBSTACLE_STOP_CM
        ):
            self._stop_locked(
                "Препятствие ближе 15 см — движение вперёд заблокировано"
            )
            return False
        return True

    def set_drive(
        self, left_dir: float, right_dir: float, speed: float
    ) -> tuple[bool, dict[str, Any]]:
        left_dir, right_dir, speed = float(left_dir), float(right_dir), float(speed)
        # clamp(NaN) returns the upper bound, which would mean full speed.
        if not all(math.isfinite(v) for v in (left_dir, right_dir, speed)):
            raise ValueError("left, right и speed должны быть конечными числами")
        left_dir = clamp(left_dir, -1.0, 1.0)
        right_dir = clamp(right_dir, -1.0, 1.0)
        speed = clamp(speed, 0.0, self.max_pwm)
        with self.lock:
            now = time.monotonic()
            is_moving = (
                abs(left_dir) > MOTOR_DEADBAND or abs(right_dir) > MOTOR_DEADBAND
            ) and speed > MOTOR_DEADBAND
            is_forward = (
                left_dir > MOTOR_DEADBAND
                and right_dir > MOTOR_DEADBAND
                and speed > MOTOR_DEADBAND
            )
            if not self._check_drive_safety_locked(now, is_moving, is_forward):
                return False, self.state_locked()

            self._test_motor = None
            self._test_target = 0.0
            self._kickstart_until.clear()
            self.speed_setting = speed
            self.target_left = left_dir * speed
            self.target_right = right_dir * speed
            self.command_deadline = now + COMMAND_LEASE_SECONDS
            if (
                abs(self.target_left) < MOTOR_DEADBAND
                and abs(self.target_right) < MOTOR_DEADBAND
            ):
                self.last_command = "Остановлена"
            else:
                self.last_command = "Движется"
                self.message = "Управление активно"
            return True, self.state_locked()

    def set_motor_test(
        self,
        motor: str,
        direction: float = 1.0,
        speed: float | None = None,
    ) -> tuple[bool, dict[str, Any]]:
        """Run a single wheel directly for wiring, polarity and trim diagnostics."""
        if motor not in MOTOR_NAMES:
            raise ValueError(f"Неизвестный мотор: {motor!r}")
        direction = float(direction)
        if not math.isfinite(direction):
            raise ValueError("direction должен быть конечным числом")
        if speed is not None:
            speed_f = float(speed)
            if not math.isfinite(speed_f):
                raise ValueError("speed должен быть конечным числом")
        else:
            speed_f = None

        with self.lock:
            now = time.monotonic()
            resolved_speed = (
                clamp(speed_f, 0.0, self.max_pwm)
                if speed_f is not None
                else clamp(max(self.speed_setting, MOTOR_KICKSTART_PWM), 0.0, self.max_pwm)
            )
            clamped_dir = clamp(direction, -1.0, 1.0)
            is_moving = (
                abs(clamped_dir) > MOTOR_DEADBAND and resolved_speed > MOTOR_DEADBAND
            )
            is_forward = (
                clamped_dir > MOTOR_DEADBAND and resolved_speed > MOTOR_DEADBAND
            )
            if not self._check_drive_safety_locked(now, is_moving, is_forward):
                return False, self.state_locked()

            if self._test_motor != motor:
                self._kickstart_until.clear()
            self.left = self.right = 0.0
            self.target_left = self.target_right = 0.0
            target = clamped_dir * resolved_speed
            if abs(target) < MOTOR_DEADBAND:
                self._test_motor = None
                self._test_target = 0.0
                self._kickstart_until.clear()
                self.last_command = "Остановлена"
                self.message = "Остановлена"
            else:
                self._test_motor = motor
                self._test_target = target
                self.last_command = f"Тест {motor}"
                self.message = f"Тест {motor}"
            self.command_deadline = now + COMMAND_LEASE_SECONDS
            self._apply_locked(now)
            return True, self.state_locked()

    def set_trim(
        self,
        left: float | None = None,
        right: float | None = None,
        steering_delta: float | None = None,
        motor_trims: Mapping[str, float] | None = None,
        motor_invert: Mapping[str, bool] | None = None,
        reset: bool = False,
        save: bool = False,
    ) -> dict[str, Any]:
        for label, value in (
            ("left", left),
            ("right", right),
            ("steering_delta", steering_delta),
        ):
            if value is not None and (
                isinstance(value, bool) or not math.isfinite(float(value))
            ):
                raise ValueError(f"{label} должна быть конечным числом")
        if motor_trims is not None:
            for name, value in motor_trims.items():
                if name not in MOTOR_NAMES:
                    raise ValueError(f"Неизвестный мотор: {name!r}")
                if isinstance(value, bool) or not math.isfinite(float(value)):
                    raise ValueError(f"motor_trims[{name}] должна быть конечным числом")
        if motor_invert is not None:
            for name, flag in motor_invert.items():
                if name not in MOTOR_NAMES:
                    raise ValueError(f"Неизвестный мотор: {name!r}")
                if not isinstance(flag, bool):
                    raise TypeError(f"motor_invert[{name}] должен быть bool")

        with self.lock:
            if reset:
                self.left_trim = LEFT_TRIM
                self.right_trim = RIGHT_TRIM
                self.motor_trims = _default_motor_trims()
            if left is not None:
                self.left_trim = round(clamp(float(left), TRIM_MIN, TRIM_MAX), 3)
            if right is not None:
                self.right_trim = round(clamp(float(right), TRIM_MIN, TRIM_MAX), 3)
            if steering_delta is not None:
                delta = float(steering_delta)
                if delta < 0.0:
                    amount = abs(delta)
                    delta_r = min(amount, TRIM_MAX - self.right_trim)
                    self.right_trim = clamp(
                        self.right_trim + delta_r, TRIM_MIN, TRIM_MAX
                    )
                    rem = amount - delta_r
                    self.left_trim = clamp(
                        self.left_trim - rem, TRIM_MIN, TRIM_MAX
                    )
                elif delta > 0.0:
                    amount = delta
                    delta_l = min(amount, TRIM_MAX - self.left_trim)
                    self.left_trim = clamp(
                        self.left_trim + delta_l, TRIM_MIN, TRIM_MAX
                    )
                    rem = amount - delta_l
                    self.right_trim = clamp(
                        self.right_trim - rem, TRIM_MIN, TRIM_MAX
                    )
                top = max(self.left_trim, self.right_trim)
                if top < TRIM_MAX:
                    lift = TRIM_MAX - top
                    self.left_trim = clamp(self.left_trim + lift, TRIM_MIN, TRIM_MAX)
                    self.right_trim = clamp(
                        self.right_trim + lift, TRIM_MIN, TRIM_MAX
                    )
                self.left_trim = round(self.left_trim, 3)
                self.right_trim = round(self.right_trim, 3)
            if motor_trims is not None:
                for name, value in motor_trims.items():
                    self.motor_trims[name] = round(
                        clamp(float(value), MOTOR_TRIM_MIN, MOTOR_TRIM_MAX), 3
                    )
            if motor_invert is not None:
                for name, flag in motor_invert.items():
                    self.motor_invert[name] = flag

            try:
                self._apply_locked()
            except Exception as exc:
                LOG.exception("Motor error while applying trim")
                self.fault = "Ошибка моторов: " + str(exc)
                try:
                    self._stop_locked("Ошибка моторов — остановлена")
                except Exception:
                    LOG.exception("Could not stop motors after a trim error")
            if save:
                try:
                    save_drive_calibration(
                        self.left_trim,
                        self.right_trim,
                        self.motor_trims,
                        self.motor_invert,
                    )
                    self.message = "Подстройка сохранена"
                except OSError as exc:
                    LOG.exception("Could not save drive trims")
                    self.fault = "Не удалось сохранить подстройку: " + str(exc)
            return self.state_locked()

    def set_servo(
        self, angle: float | None = None, scan: bool | None = None
    ) -> dict[str, Any]:
        if angle is not None and not math.isfinite(float(angle)):
            raise ValueError("angle должен быть конечным числом")
        with self.lock:
            # Only the target changes here; the servo thread moves the hardware.
            if scan is not None:
                self.scan_enabled = bool(scan)
                if not self.scan_enabled:
                    self.servo_target = SERVO_CENTER_DEG
                elif abs(self.servo_angle - SCAN_MIN_DEG) > abs(
                    self.servo_angle - SCAN_MAX_DEG
                ):
                    self.servo_target = SCAN_MIN_DEG  # start toward the farther limit
                else:
                    self.servo_target = SCAN_MAX_DEG
            elif angle is not None:
                self.scan_enabled = False
                self.servo_target = clamp(float(angle), SERVO_MIN_DEG, SERVO_MAX_DEG)
            return self.state_locked()

    def trim_servo(
        self, delta_deg: float | None = None, save: bool = False
    ) -> dict[str, Any]:
        """Adjust (delta_deg) or persist (save) the servo centre offset."""
        if delta_deg is not None and not math.isfinite(delta_deg):
            raise ValueError("delta_deg должен быть конечным числом")
        with self.lock:
            if save:
                try:
                    save_section("servo", {"center_offset_deg": self.servo_offset_deg})
                    self.message = (
                        f"Центр серво сохранён: {self.servo_offset_deg:+.1f}°"
                    )
                except OSError as exc:
                    LOG.exception("Could not save servo calibration")
                    self.fault = "Не удалось сохранить калибровку: " + str(exc)
            elif delta_deg is not None:
                self.servo_offset_deg = clamp(
                    self.servo_offset_deg + delta_deg,
                    -SERVO_OFFSET_LIMIT_DEG,
                    SERVO_OFFSET_LIMIT_DEG,
                )
                self.backend.set_center_offset(self.servo_offset_deg)
                self.scan_enabled = False
                self.servo_target = SERVO_CENTER_DEG
                # Re-send even when already centred: re-arms a released servo.
                self._servo_resend = True
            return self.state_locked()

    def state_locked(self) -> dict[str, Any]:
        max_speed = MOTOR_RPM_AT_RATED_VOLTAGE * WHEEL_CIRCUMFERENCE_M / 60.0
        left_speed = (
            math.copysign(abs(self.left) / 100.0 * max_speed, self.left)
            if self.left
            else 0.0
        )
        right_speed = (
            math.copysign(abs(self.right) / 100.0 * max_speed, self.right)
            if self.right
            else 0.0
        )
        fresh_distance = (
            self.distance_cm
            if time.monotonic() - self.distance_updated < STATE_DISTANCE_MAX_AGE_SECONDS
            else None
        )
        current_outputs = (
            self._applied_motors
            if self._applied_motors is not None
            else _zero_motors()
        )
        return {
            "mode": "hardware" if self.backend.is_hardware else "simulation",
            "max_pwm": self.max_pwm,
            "left_trim": self.left_trim,
            "right_trim": self.right_trim,
            "motor_trims": dict(self.motor_trims),
            "motor_invert": dict(self.motor_invert),
            "left_pwm": round(self.left, 1),
            "right_pwm": round(self.right, 1),
            "motors": {
                name: (0.0 if abs(val) < MOTOR_DEADBAND else round(val, 1))
                for name, val in current_outputs.items()
            },
            "servo_driver": getattr(self.backend, "servo_driver", "simulation"),
            "motor_driver": getattr(self.backend, "motor_driver", "simulation"),
            "gpio_warnings": list(getattr(self.backend, "gpio_warnings", [])),
            "speed_left_mps": round(left_speed, 3),
            "speed_right_mps": round(right_speed, 3),
            "speed_estimate_mps": round((left_speed + right_speed) / 2.0, 3),
            "rpm_left_est": round(
                abs(self.left) / 100.0 * MOTOR_RPM_AT_RATED_VOLTAGE, 1
            ),
            "rpm_right_est": round(
                abs(self.right) / 100.0 * MOTOR_RPM_AT_RATED_VOLTAGE, 1
            ),
            "servo_angle": round(self.servo_angle, 1),
            "servo_target": round(self.servo_target, 1),
            "servo_offset_deg": round(self.servo_offset_deg, 1),
            "distance_angle": round(self.distance_angle, 1),
            "scan_enabled": self.scan_enabled,
            "distance_cm": round(fresh_distance, 1)
            if fresh_distance is not None
            else None,
            "distance_age_s": round(time.monotonic() - self.distance_updated, 1)
            if fresh_distance is not None
            else None,
            "ultrasonic_enabled": self.ultrasonic_enabled,
            "command": self.last_command,
            "message": self.message,
            "fault": self.fault,
            "server_time": time.time(),
        }

    def state(self) -> dict[str, Any]:
        with self.lock:
            return self.state_locked()

    def close(self) -> None:
        self.stop_event.set()
        self.servo_stop_event.set()
        if self.worker and self.worker.is_alive():
            self.worker.join(timeout=WORKER_JOIN_TIMEOUT_SECONDS)
        # Stop the servo thread before backend.close() parks the servo.
        if self.servo_worker and self.servo_worker.is_alive():
            self.servo_worker.join(timeout=WORKER_JOIN_TIMEOUT_SECONDS)
        try:
            self.backend.close()
        except Exception:
            LOG.exception("Ошибка при отключении GPIO")
