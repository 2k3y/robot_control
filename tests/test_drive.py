import json
import subprocess
import sys
import time
import types
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest

import calibration
import hardware
from config import (
    DRIVE_RAMP_PCT_PER_SECOND,
    MOTOR_KICKSTART_PWM,
    MOTOR_KICKSTART_SECONDS,
    MOTOR_MIN_PWM,
    MOTOR_TRIM_MAX,
    MOTOR_TRIM_MIN,
    MOTORS,
    SERVO_PERIOD_US,
    SERVO_PIN,
    TRIM_MAX,
    TRIM_MIN,
)
from controller import RobotController, load_drive_calibration
from hardware import servo_pulse_us
from tests.conftest import MOTOR_NAMES, RecordingBackend, arm, hold_lease

ZEROS = dict.fromkeys(MOTOR_NAMES, 0.0)


def run_ticks(
    ctrl: RobotController, base: float, steps: int, dt: float = 0.1, start: int = 1
) -> float:
    """Run fake-time background ticks; return the last fake time."""
    now = base
    for i in range(start, start + steps):
        now = base + i * dt
        ctrl._background_tick(now)
    return now


def drive(ctrl: RobotController, left: float, right: float, speed: float) -> float:
    base = arm(ctrl)
    ok, _ = ctrl.set_drive(left, right, speed)
    assert ok
    hold_lease(ctrl, base)
    return base


# --- side trims and output ---------------------------------------------------


def test_trims_multiply_output(rec_controller: RobotController) -> None:
    ctrl = rec_controller
    ctrl.left_trim, ctrl.right_trim = 0.8, 0.5
    ctrl.left = ctrl.right = 40.0
    assert ctrl._output_locked() == pytest.approx((32.0, 20.0))


def test_negative_direction_gives_negative_output(
    rec_controller: RobotController,
) -> None:
    ctrl = rec_controller
    ctrl.left, ctrl.right = -30.0, 20.0
    left, right = ctrl._output_locked()
    assert left < 0 < right


def test_output_clamped_to_max_pwm(rec_controller: RobotController) -> None:
    ctrl = rec_controller
    ctrl.left, ctrl.right = 90.0, -90.0
    assert ctrl._output_locked() == (50.0, -50.0)


def test_set_trim_clamps_and_rejects_nan(rec_controller: RobotController) -> None:
    ctrl = rec_controller
    ctrl.set_trim(left=0.1, right=5.0)
    assert (ctrl.left_trim, ctrl.right_trim) == (TRIM_MIN, TRIM_MAX)
    with pytest.raises(ValueError):
        ctrl.set_trim(left=float("nan"))


def test_out_of_range_stored_trims_are_clamped(
    make_controller: Callable[..., RobotController],
) -> None:
    calibration.save_section("drive", {"left_trim": 1.5, "right_trim": 0.1})
    ctrl = make_controller(RecordingBackend())
    assert (ctrl.left_trim, ctrl.right_trim) == (TRIM_MAX, TRIM_MIN)


# --- set_drive with four motors ----------------------------------------------


def test_set_drive_speed_clamped_to_max_pwm(rec_controller: RobotController) -> None:
    ctrl = rec_controller
    ok, _ = ctrl.set_drive(1.0, -1.0, 500.0)
    assert ok
    assert (ctrl.target_left, ctrl.target_right) == (50.0, -50.0)


def test_set_drive_direction_clamped(rec_controller: RobotController) -> None:
    ok, _ = rec_controller.set_drive(5.0, -5.0, 30.0)
    assert ok
    assert (rec_controller.target_left, rec_controller.target_right) == (30.0, -30.0)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_set_drive_rejects_non_finite(
    rec_controller: RobotController, bad: float
) -> None:
    with pytest.raises(ValueError):
        rec_controller.set_drive(bad, 0.0, 10.0)
    with pytest.raises(ValueError):
        rec_controller.set_drive(0.0, bad, 10.0)
    with pytest.raises(ValueError):
        rec_controller.set_drive(1.0, 1.0, bad)
    assert (rec_controller.target_left, rec_controller.target_right) == (0.0, 0.0)


@pytest.mark.usefixtures("no_kick")
def test_four_motors_get_their_side_values(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    base = drive(ctrl, 1.0, -0.5, 30.0)
    run_ticks(ctrl, base, 10)
    assert backend.last_motors == {"M1": 30.0, "M2": 30.0, "M3": -15.0, "M4": -15.0}
    ctrl.set_drive(0.0, 0.0, 30.0)
    run_ticks(ctrl, base, 10, start=11)
    assert backend.last_motors == ZEROS


@pytest.mark.usefixtures("no_kick")
def test_ramp_not_faster_than_limit_and_skips_dead_zone(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    base = drive(ctrl, 1.0, 1.0, 40.0)
    dt = 0.05
    previous = 0.0
    for i in range(1, 30):
        ctrl._background_tick(base + i * dt)
        if i > 1:
            assert ctrl.left - previous <= DRIVE_RAMP_PCT_PER_SECOND * dt + 1e-9
        assert ctrl.left <= 40.0
        previous = ctrl.left
    # First step jumps straight over the motor dead zone.
    assert backend.motor_calls[0] == dict.fromkeys(MOTOR_NAMES, MOTOR_MIN_PWM)
    assert ctrl.left == ctrl.right == 40.0
    assert backend.last_motors == dict.fromkeys(MOTOR_NAMES, 40.0)


@pytest.mark.usefixtures("no_kick")
def test_reversal_ramps_through_zero(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    base = arm(ctrl)
    ctrl.left = ctrl.right = 20.0
    ctrl.set_drive(-1.0, -1.0, 20.0)
    hold_lease(ctrl, base)
    seen = []
    for i in range(1, 20):
        ctrl._background_tick(base + i * 0.05)
        seen.append(ctrl.left)
    assert any(abs(v) < 1e-9 for v in seen)
    assert seen[-1] == -20.0
    assert backend.last_motors == dict.fromkeys(MOTOR_NAMES, -20.0)


# --- kickstart ---------------------------------------------------------------


def test_kickstart_pulse_then_normal_speed(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    base = drive(ctrl, 1.0, 1.0, 30.0)
    ctrl._background_tick(base + 0.01)
    assert backend.last_motors == dict.fromkeys(MOTOR_NAMES, MOTOR_KICKSTART_PWM)
    ctrl._background_tick(base + 0.01 + MOTOR_KICKSTART_SECONDS / 2)
    assert backend.last_motors == dict.fromkeys(MOTOR_NAMES, MOTOR_KICKSTART_PWM)
    ctrl._background_tick(base + 0.01 + MOTOR_KICKSTART_SECONDS + 0.2)
    assert backend.last_motors == dict.fromkeys(MOTOR_NAMES, 30.0)
    # The pulse does not repeat while the wheels keep moving.
    ctrl._background_tick(base + 1.0)
    assert backend.last_motors == dict.fromkeys(MOTOR_NAMES, 30.0)


def test_kickstart_capped_by_max_pwm(
    make_controller: Callable[..., RobotController], backend: RecordingBackend
) -> None:
    ctrl = make_controller(backend, max_pwm=25.0)
    base = drive(ctrl, 1.0, 1.0, 20.0)
    ctrl._background_tick(base + 0.01)
    assert backend.last_motors == dict.fromkeys(MOTOR_NAMES, 25.0)


def test_kickstart_keeps_direction_and_applies_per_motor(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    base = drive(ctrl, 1.0, -1.0, 30.0)
    ctrl._background_tick(base + 0.01)
    assert backend.last_motors == {
        "M1": MOTOR_KICKSTART_PWM,
        "M2": MOTOR_KICKSTART_PWM,
        "M3": -MOTOR_KICKSTART_PWM,
        "M4": -MOTOR_KICKSTART_PWM,
    }


def test_kickstart_applies_to_wheel_test(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    rec_controller.set_motor_test("M3", 1.0, 30.0)
    assert backend.last_motors == {**ZEROS, "M3": MOTOR_KICKSTART_PWM}


# --- motor_trims / motor_invert ----------------------------------------------


@pytest.mark.usefixtures("no_kick")
def test_motor_trims_and_invert_shape_outputs(rec_controller: RobotController) -> None:
    ctrl = rec_controller
    ctrl.left_trim, ctrl.right_trim = 0.8, 0.5
    ctrl.left = ctrl.right = 40.0
    ctrl.motor_trims["M2"] = 1.25
    ctrl.motor_invert["M3"] = True
    now = time.monotonic()
    assert ctrl._motor_outputs_locked(now) == pytest.approx(
        {"M1": 32.0, "M2": 40.0, "M3": -20.0, "M4": 20.0}
    )


@pytest.mark.usefixtures("no_kick")
def test_motor_output_clamped_to_max_pwm(rec_controller: RobotController) -> None:
    ctrl = rec_controller
    ctrl.left = ctrl.right = 50.0
    ctrl.motor_trims["M1"] = MOTOR_TRIM_MAX
    ctrl.motor_invert["M4"] = True
    outputs = ctrl._motor_outputs_locked(time.monotonic())
    assert outputs == {"M1": 50.0, "M2": 50.0, "M3": 50.0, "M4": -50.0}


@pytest.mark.usefixtures("no_kick")
def test_set_trim_motor_values_reach_the_backend_while_driving(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    base = drive(ctrl, 1.0, 1.0, 30.0)
    run_ticks(ctrl, base, 5)
    ctrl.set_trim(motor_trims={"M1": 0.5}, motor_invert={"M4": True})
    assert backend.last_motors == {"M1": 15.0, "M2": 30.0, "M3": 30.0, "M4": -30.0}


def test_set_trim_rounds_and_clamps_motor_trims(
    rec_controller: RobotController,
) -> None:
    ctrl = rec_controller
    ctrl.set_trim(motor_trims={"M1": 9.0, "M2": 0.1, "M3": 1.23456})
    assert ctrl.motor_trims["M1"] == MOTOR_TRIM_MAX
    assert ctrl.motor_trims["M2"] == MOTOR_TRIM_MIN
    assert ctrl.motor_trims["M3"] == 1.235
    assert ctrl.motor_trims["M4"] == 1.0


def test_set_trim_reset_restores_motor_trims(rec_controller: RobotController) -> None:
    ctrl = rec_controller
    ctrl.set_trim(left=0.7, motor_trims={"M1": 1.2})
    ctrl.set_trim(reset=True)
    assert ctrl.left_trim == 1.0
    assert ctrl.motor_trims == dict.fromkeys(MOTOR_NAMES, 1.0)


@pytest.mark.parametrize(
    ("kwargs", "error"),
    [
        ({"motor_trims": {"M9": 1.0}}, ValueError),
        ({"motor_trims": {"M1": float("nan")}}, ValueError),
        ({"motor_trims": {"M1": float("inf")}}, ValueError),
        ({"motor_trims": {"M1": True}}, ValueError),
        ({"motor_invert": {"M9": True}}, ValueError),
        ({"motor_invert": {"M1": 1}}, TypeError),
        ({"motor_invert": {"M1": "yes"}}, TypeError),
        ({"left": True}, ValueError),
        ({"steering_delta": float("nan")}, ValueError),
    ],
)
def test_set_trim_validation_changes_nothing(
    rec_controller: RobotController, kwargs: dict[str, Any], error: type[Exception]
) -> None:
    ctrl = rec_controller
    with pytest.raises(error):
        ctrl.set_trim(**kwargs, save=True)
    assert ctrl.motor_trims == dict.fromkeys(MOTOR_NAMES, 1.0)
    assert ctrl.motor_invert == dict.fromkeys(MOTOR_NAMES, False)
    assert ctrl.left_trim == 1.0


def test_motor_calibration_persists_to_the_temp_file(
    make_controller: Callable[..., RobotController], _isolated_calibration: Path
) -> None:
    calibration.save_section("servo", {"center_offset_deg": 3.0})
    ctrl = make_controller(RecordingBackend())
    ctrl.set_trim(
        left=0.9,
        motor_trims={"M2": 1.2},
        motor_invert={"M3": True},
        save=True,
    )
    assert ctrl.message == "Подстройка сохранена"
    data = json.loads(_isolated_calibration.read_text(encoding="utf-8"))
    assert data["version"] == calibration.FORMAT_VERSION
    assert data["servo"] == {"center_offset_deg": 3.0}
    drive_section = data["drive"]
    assert drive_section["left_trim"] == 0.9
    assert drive_section["motor_trims"] == {"M1": 1.0, "M2": 1.2, "M3": 1.0, "M4": 1.0}
    assert drive_section["motor_invert"] == {
        "M1": False,
        "M2": False,
        "M3": True,
        "M4": False,
    }

    again = make_controller(RecordingBackend())
    assert again.left_trim == 0.9
    assert again.motor_trims["M2"] == 1.2
    assert again.motor_invert["M3"] is True
    assert again.motor_invert["M1"] is False


def test_nothing_is_saved_without_save_flag(
    rec_controller: RobotController, _isolated_calibration: Path
) -> None:
    rec_controller.set_trim(motor_trims={"M1": 1.1}, motor_invert={"M2": True})
    assert not _isolated_calibration.exists()


def test_set_trim_save_failure_reports_fault(
    rec_controller: RobotController, _isolated_calibration: Path
) -> None:
    # A directory in place of the temp file makes the atomic save fail with OSError.
    _isolated_calibration.with_name("calibration.json.tmp").mkdir()
    state = rec_controller.set_trim(motor_trims={"M1": 1.1}, save=True)
    assert state["fault"].startswith("Не удалось сохранить")
    assert rec_controller.motor_trims["M1"] == 1.1


def test_load_drive_calibration_defaults_and_garbage(
    _isolated_calibration: Path,
) -> None:
    loaded = load_drive_calibration()
    assert loaded["motor_trims"] == dict.fromkeys(MOTOR_NAMES, 1.0)
    assert loaded["motor_invert"] == dict.fromkeys(MOTOR_NAMES, False)
    _isolated_calibration.write_text(
        json.dumps(
            {
                "drive": {
                    "left_trim": "x",
                    "right_trim": 0.1,
                    "motor_trims": {"M1": 9.0, "M2": True, "M3": 0.9, "M9": 2.0},
                    "motor_invert": {"M1": True, "M2": "yes", "M3": 1},
                }
            }
        ),
        encoding="utf-8",
    )
    loaded = load_drive_calibration()
    assert loaded["left_trim"] == 1.0
    assert loaded["right_trim"] == TRIM_MIN
    assert loaded["motor_trims"] == {
        "M1": MOTOR_TRIM_MAX,
        "M2": 1.0,
        "M3": 0.9,
        "M4": 1.0,
    }
    assert loaded["motor_invert"] == {"M1": True, "M2": False, "M3": False, "M4": False}


def test_load_drive_calibration_ignores_non_object_sections(
    _isolated_calibration: Path,
) -> None:
    _isolated_calibration.write_text(
        json.dumps({"drive": {"motor_trims": [1, 2], "motor_invert": "no"}}),
        encoding="utf-8",
    )
    loaded = load_drive_calibration()
    assert loaded["motor_trims"] == dict.fromkeys(MOTOR_NAMES, 1.0)
    assert loaded["motor_invert"] == dict.fromkeys(MOTOR_NAMES, False)


# --- _applied_motors ---------------------------------------------------------


def test_applied_motors_reflects_backend_input(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    assert ctrl._applied_motors is None
    base = drive(ctrl, 1.0, -1.0, 30.0)
    for i in range(1, 12):
        ctrl._background_tick(base + i * 0.1)
        assert ctrl._applied_motors == backend.last_motors
    state = ctrl.state()
    assert state["motors"] == {"M1": 30.0, "M2": 30.0, "M3": -30.0, "M4": -30.0}
    ctrl.stop()
    assert ctrl._applied_motors == ZEROS == backend.last_motors
    assert ctrl.state()["motors"] == ZEROS


def test_state_motors_before_any_command(rec_controller: RobotController) -> None:
    assert rec_controller.state()["motors"] == ZEROS


def test_applied_motors_not_updated_when_backend_fails(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    ctrl.set_motor_test("M1", 1.0, 30.0)
    before = dict(backend.last_motors)
    backend.fail_motors = True
    with pytest.raises(RuntimeError):
        ctrl.set_motor_test("M2", 1.0, 30.0)
    assert ctrl._applied_motors == before


# --- set_motor_test ----------------------------------------------------------


@pytest.mark.usefixtures("no_kick")
@pytest.mark.parametrize(
    ("direction", "speed", "expected"),
    [
        (1.0, 30.0, 30.0),
        (-1.0, 30.0, -30.0),
        (0.5, 30.0, 15.0),
        (7.0, 30.0, 30.0),
        (1.0, 500.0, 50.0),
    ],
)
def test_motor_test_values(
    rec_controller: RobotController,
    backend: RecordingBackend,
    direction: float,
    speed: float | None,
    expected: float,
) -> None:
    ok, state = rec_controller.set_motor_test("M2", direction, speed)
    assert ok
    assert backend.last_motors == {**ZEROS, "M2": expected}
    assert state["command"] == "Тест M2"
    assert (rec_controller.left, rec_controller.right) == (0.0, 0.0)
    assert (rec_controller.target_left, rec_controller.target_right) == (0.0, 0.0)


def test_motor_test_default_speed_is_at_least_kickstart(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    rec_controller.set_motor_test("M2", 1.0)
    assert backend.last_motors == {**ZEROS, "M2": max(30.0, MOTOR_KICKSTART_PWM)}


@pytest.mark.usefixtures("no_kick")
def test_motor_test_switches_between_motors_and_stops_on_zero_speed(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    ctrl.set_motor_test("M1", 1.0, 30.0)
    ctrl.set_motor_test("M4", -1.0, 25.0)
    assert backend.last_motors == {**ZEROS, "M4": -25.0}
    _, state = ctrl.set_motor_test("M4", 1.0, 0.0)
    assert backend.last_motors == ZEROS
    assert ctrl._test_motor is None
    assert state["command"] == "Остановлена"


@pytest.mark.usefixtures("no_kick")
def test_motor_test_honours_trim_and_invert(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    ctrl.set_trim(motor_trims={"M2": 1.2}, motor_invert={"M2": True})
    ctrl.set_motor_test("M2", 1.0, 30.0)
    assert backend.last_motors == {**ZEROS, "M2": pytest.approx(-36.0)}


@pytest.mark.usefixtures("no_kick")
def test_drive_command_cancels_motor_test(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    base = arm(ctrl)
    ctrl.set_motor_test("M1", 1.0, 30.0)
    ctrl.set_drive(1.0, 1.0, 30.0)
    hold_lease(ctrl, base)
    assert ctrl._test_motor is None
    run_ticks(ctrl, base, 5)
    assert backend.last_motors == dict.fromkeys(MOTOR_NAMES, 30.0)


@pytest.mark.usefixtures("no_kick")
def test_motor_test_stops_when_lease_expires(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    ctrl.set_motor_test("M3", 1.0, 30.0)
    ctrl._background_tick(ctrl.command_deadline + 0.01)
    assert backend.last_motors == ZEROS
    assert ctrl._test_motor is None


@pytest.mark.parametrize("motor", ["M9", "", "m1", None, 5, ["M1"]])
def test_motor_test_rejects_unknown_motor(
    rec_controller: RobotController, backend: RecordingBackend, motor: Any
) -> None:
    with pytest.raises(ValueError):
        rec_controller.set_motor_test(motor, 1.0, 30.0)
    assert backend.motor_calls == []
    assert rec_controller._test_motor is None


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_motor_test_rejects_non_finite(
    rec_controller: RobotController, backend: RecordingBackend, bad: float
) -> None:
    with pytest.raises(ValueError):
        rec_controller.set_motor_test("M1", bad, 30.0)
    with pytest.raises(ValueError):
        rec_controller.set_motor_test("M1", 1.0, bad)
    assert backend.motor_calls == []
    assert rec_controller._test_motor is None


# --- RPi.GPIO pin patterns (fake module, no hardware) --------------------------


class FakePwm:
    def __init__(self, pin: int, freq: float) -> None:
        self.pin, self.freq = pin, freq
        self.history: list[float] = []
        self.stopped = False

    @property
    def duty(self) -> float | None:
        return self.history[-1] if self.history else None

    def start(self, duty: float) -> None:
        self.history.append(duty)

    def ChangeDutyCycle(self, duty: float) -> None:
        self.history.append(duty)

    def stop(self) -> None:
        self.stopped = True


class FakeGPIO:
    BCM, OUT, IN, LOW, HIGH = "BCM", "OUT", "IN", 0, 1

    def __init__(self) -> None:
        self.levels: dict[int, int] = {}
        self.pwms: dict[int, FakePwm] = {}
        self.all_pwms: list[FakePwm] = []

    def setwarnings(self, flag: bool) -> None:
        pass

    def setmode(self, mode: Any) -> None:
        pass

    def setup(self, pin: int, mode: Any, initial: int = 0) -> None:
        self.levels[pin] = initial

    def PWM(self, pin: int, freq: float) -> FakePwm:
        pwm = FakePwm(pin, freq)
        self.pwms[pin] = pwm
        self.all_pwms.append(pwm)
        return pwm

    def output(self, pin: int, value: int) -> None:
        self.levels[pin] = value

    def input(self, pin: int) -> int:
        return 0

    def cleanup(self, pins: Any = None) -> None:
        pass


@pytest.fixture
def fake_gpio(monkeypatch: pytest.MonkeyPatch) -> FakeGPIO:
    gpio = FakeGPIO()
    rpi = types.ModuleType("RPi")
    rpi.GPIO = gpio  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "RPi", rpi)
    monkeypatch.setitem(sys.modules, "RPi.GPIO", gpio)  # type: ignore[arg-type]
    monkeypatch.setattr(hardware, "SERVO_DRIVER", "rpi_gpio")
    monkeypatch.setattr(hardware, "MOTOR_DRIVER", "rpi_gpio")

    def no_tool(*args: Any, **kwargs: Any) -> Any:
        raise FileNotFoundError("pinctrl")

    monkeypatch.setattr(subprocess, "run", no_tool)
    monkeypatch.setattr(time, "sleep", lambda seconds: None)
    return gpio


def _pins(gpio: FakeGPIO, motor: dict[str, Any]) -> tuple[int, int]:
    return gpio.levels[motor["in1"]], gpio.levels[motor["in2"]]


def _reverse(motor: dict[str, Any]) -> tuple[int, int]:
    forward = tuple(motor["forward"])
    return forward[1], forward[0]


def test_gpio_motor_direction_pins(fake_gpio: FakeGPIO) -> None:
    backend = hardware.RaspberryPiBackend(max_pwm=50.0)
    assert backend.motor_driver == "rpi_gpio"
    backend.set_wheels(30.0, 30.0)
    for motor in MOTORS:
        assert _pins(fake_gpio, motor) == tuple(motor["forward"])
        assert fake_gpio.pwms[motor["pwm"]].duty == 30.0

    backend.set_wheels(-30.0, -30.0)
    for motor in MOTORS:
        assert _pins(fake_gpio, motor) == _reverse(motor)

    backend.set_wheels(30.0, -30.0)
    for motor in MOTORS:
        expected = (
            tuple(motor["forward"]) if motor["side"] == "left" else _reverse(motor)
        )
        assert _pins(fake_gpio, motor) == expected

    backend.set_wheels(0.0, 0.0)
    for motor in MOTORS:
        assert _pins(fake_gpio, motor) == (0, 0)
        assert fake_gpio.pwms[motor["pwm"]].duty == 0


def test_gpio_duty_dropped_before_direction_change_and_clamped(
    fake_gpio: FakeGPIO,
) -> None:
    backend = hardware.RaspberryPiBackend(max_pwm=40.0)
    backend.set_motors({"M1": 90.0})
    assert fake_gpio.pwms[1].duty == 40.0
    backend.set_motors({"M1": -90.0})
    assert fake_gpio.pwms[1].history[-3:] == [40.0, 0, 40.0]
    assert _pins(fake_gpio, MOTORS[0]) == _reverse(MOTORS[0])


def test_gpio_rejects_non_finite_duty(fake_gpio: FakeGPIO) -> None:
    backend = hardware.RaspberryPiBackend(max_pwm=40.0)
    with pytest.raises(ValueError):
        backend.set_motors({"M1": float("nan")})


@pytest.mark.usefixtures("no_kick")
def test_gpio_controller_invert_and_trim_reach_the_pins(
    make_controller: Callable[..., RobotController], fake_gpio: FakeGPIO
) -> None:
    ctrl = make_controller(hardware.RaspberryPiBackend(max_pwm=50.0))
    ctrl.set_trim(motor_trims={"M2": 1.2}, motor_invert={"M3": True})
    base = drive(ctrl, 1.0, 1.0, 30.0)
    run_ticks(ctrl, base, 10)
    by_name = {m["name"]: m for m in MOTORS}
    assert _pins(fake_gpio, by_name["M1"]) == tuple(by_name["M1"]["forward"])
    assert _pins(fake_gpio, by_name["M3"]) == _reverse(by_name["M3"])
    assert _pins(fake_gpio, by_name["M4"]) == tuple(by_name["M4"]["forward"])
    assert fake_gpio.pwms[by_name["M1"]["pwm"]].duty == 30.0
    assert fake_gpio.pwms[by_name["M2"]["pwm"]].duty == pytest.approx(36.0)
    assert fake_gpio.pwms[by_name["M3"]["pwm"]].duty == 30.0

    ctrl.set_drive(-1.0, -1.0, 30.0)
    hold_lease(ctrl, base)
    run_ticks(ctrl, base, 20, start=11)
    assert _pins(fake_gpio, by_name["M1"]) == _reverse(by_name["M1"])
    assert _pins(fake_gpio, by_name["M3"]) == tuple(by_name["M3"]["forward"])

    ctrl.stop()
    for motor in MOTORS:
        assert _pins(fake_gpio, motor) == (0, 0)
        assert fake_gpio.pwms[motor["pwm"]].duty == 0


@pytest.mark.usefixtures("no_kick")
def test_gpio_wheel_test_drives_one_motor(
    make_controller: Callable[..., RobotController], fake_gpio: FakeGPIO
) -> None:
    ctrl = make_controller(hardware.RaspberryPiBackend(max_pwm=50.0))
    ctrl.set_motor_test("M4", -1.0, 25.0)
    for motor in MOTORS:
        if motor["name"] == "M4":
            assert _pins(fake_gpio, motor) == _reverse(motor)
            assert fake_gpio.pwms[motor["pwm"]].duty == 25.0
        else:
            assert _pins(fake_gpio, motor) == (0, 0)
            assert fake_gpio.pwms[motor["pwm"]].duty == 0


def test_gpio_servo_pwm_duty_offset_and_release(fake_gpio: FakeGPIO) -> None:
    backend = hardware.RaspberryPiBackend(max_pwm=50.0)
    assert backend.servo_holds is False
    pwm = fake_gpio.pwms[SERVO_PIN]
    assert pwm.freq == 50
    assert pwm.duty == pytest.approx(servo_pulse_us(90.0) / SERVO_PERIOD_US * 100.0)

    backend.set_servo(120.0)
    assert pwm.duty == pytest.approx(servo_pulse_us(120.0) / SERVO_PERIOD_US * 100.0)
    backend.set_center_offset(5.0)
    assert pwm.duty == pytest.approx(
        servo_pulse_us(120.0, 5.0) / SERVO_PERIOD_US * 100.0
    )

    backend.release_servo()
    assert pwm.stopped
    backend.set_center_offset(6.0)  # idle: must not restart the pulse
    assert fake_gpio.pwms[SERVO_PIN] is pwm
    backend.set_servo(60.0)
    new_pwm = fake_gpio.pwms[SERVO_PIN]
    assert new_pwm is not pwm
    assert new_pwm.duty == pytest.approx(
        servo_pulse_us(60.0, 6.0) / SERVO_PERIOD_US * 100.0
    )
    assert new_pwm.duty != 0
