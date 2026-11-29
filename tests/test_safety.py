import time
from collections.abc import Callable

import pytest

from battery import AdcVoltageMonitor, battery_level, voltage_to_percent
from config import (
    BATTERY_CRITICAL_HOLD_SECONDS,
    BATTERY_CRITICAL_V,
    BATTERY_EMPTY_V,
    BATTERY_FULL_V,
    BATTERY_LOW_V,
    COMMAND_LEASE_SECONDS,
)
from controller import RobotController
from tests.conftest import (
    MOTOR_NAMES,
    BatteryStub,
    RecordingBackend,
    StopAfter,
    arm,
    hold_lease,
)

ZEROS = dict.fromkeys(MOTOR_NAMES, 0.0)


def _drive(ctrl: RobotController, speed: float = 40.0) -> float:
    arm(ctrl)
    ctrl.set_drive(1.0, 1.0, speed)
    return ctrl.command_deadline


# --- command lease -----------------------------------------------------------


def test_lease_expiry_stops_motors(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    deadline = _drive(ctrl)
    ctrl._background_tick(deadline - 0.01)
    assert (ctrl.target_left, ctrl.target_right) == (40.0, 40.0)
    assert backend.motor_calls
    assert all(any(v for v in call.values()) for call in backend.motor_calls)

    ctrl._background_tick(deadline + 0.01)
    assert (ctrl.left, ctrl.right) == (0.0, 0.0)
    assert (ctrl.target_left, ctrl.target_right) == (0.0, 0.0)
    assert backend.last_motors == ZEROS
    assert "связь" in ctrl.last_command
    assert ctrl.command_deadline == 0.0


def test_lease_is_command_time_plus_lease_seconds(
    rec_controller: RobotController,
) -> None:
    before = time.monotonic()
    rec_controller.set_drive(1.0, 1.0, 30.0)
    after = time.monotonic()
    assert before + COMMAND_LEASE_SECONDS <= rec_controller.command_deadline
    assert rec_controller.command_deadline <= after + COMMAND_LEASE_SECONDS


def test_fresh_command_extends_the_lease(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    deadline = _drive(ctrl)
    ctrl.command_deadline = deadline + 5.0  # a newer command moved it forward
    ctrl._background_tick(deadline + 1.0)
    assert (ctrl.target_left, ctrl.target_right) == (40.0, 40.0)


def test_lease_expiry_is_handled_once(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    deadline = _drive(ctrl)
    ctrl._background_tick(deadline + 0.01)
    calls = len(backend.motor_calls)
    ctrl._background_tick(deadline + 0.5)
    ctrl._background_tick(deadline + 1.0)
    assert len(backend.motor_calls) == calls


def test_no_stop_without_any_command(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    rec_controller._background_tick(time.monotonic() + 100.0)
    assert all(call == ZEROS for call in backend.motor_calls)
    assert rec_controller.fault == ""


def test_expired_lease_with_idle_motors_does_not_touch_the_backend(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    ctrl.set_drive(0.0, 0.0, 30.0)
    ctrl._background_tick(ctrl.command_deadline + 1.0)
    assert all(call == ZEROS for call in backend.motor_calls)


@pytest.mark.usefixtures("no_kick")
def test_lease_stop_survives_backend_error(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    deadline = _drive(ctrl)
    ctrl._background_tick(deadline - 0.1)
    backend.fail_motors = True
    ctrl._background_tick(deadline + 0.01)
    assert ctrl.fault.startswith("Ошибка моторов")
    backend.fail_motors = False
    ctrl._background_tick(deadline + 0.05)
    assert backend.last_motors == ZEROS


# --- battery -----------------------------------------------------------------


def test_battery_threshold_states() -> None:
    assert (
        battery_level(BATTERY_LOW_V + 0.01, BATTERY_LOW_V, BATTERY_CRITICAL_V) == "ok"
    )
    assert battery_level(BATTERY_LOW_V, BATTERY_LOW_V, BATTERY_CRITICAL_V) == "low"
    assert (
        battery_level(BATTERY_CRITICAL_V + 0.01, BATTERY_LOW_V, BATTERY_CRITICAL_V)
        == "low"
    )
    assert (
        battery_level(BATTERY_CRITICAL_V, BATTERY_LOW_V, BATTERY_CRITICAL_V)
        == "critical"
    )
    assert battery_level(0.0, BATTERY_LOW_V, BATTERY_CRITICAL_V) == "critical"
    assert voltage_to_percent(BATTERY_FULL_V, BATTERY_FULL_V, BATTERY_EMPTY_V) == 100.0
    assert voltage_to_percent(BATTERY_EMPTY_V, BATTERY_FULL_V, BATTERY_EMPTY_V) == 0.0
    assert voltage_to_percent(99.0, BATTERY_FULL_V, BATTERY_EMPTY_V) == 100.0


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now


def _adc(clock: FakeClock) -> AdcVoltageMonitor:
    return AdcVoltageMonitor(lambda: 0.0, 3.0, clock=clock)


def test_adc_critical_needs_to_hold_then_latches() -> None:
    clock = FakeClock()
    adc = _adc(clock)
    adc.process_reading(6.3 / 3.0)
    assert adc.snapshot()["level"] == "critical"
    assert not adc.is_critical()
    clock.now = BATTERY_CRITICAL_HOLD_SECONDS - 0.1
    assert not adc.is_critical()
    clock.now = BATTERY_CRITICAL_HOLD_SECONDS
    assert adc.is_critical()
    # Li-ion rebounds under no load; the stop stays until restart.
    for _ in range(20):
        adc.process_reading(8.4 / 3.0)
    assert adc.snapshot()["level"] == "ok"
    assert adc.is_critical()
    assert adc.snapshot()["latched"] is True


def test_adc_short_dip_is_not_critical() -> None:
    clock = FakeClock()
    adc = _adc(clock)
    adc.process_reading(6.3 / 3.0)
    clock.now = 2.0
    for _ in range(20):
        adc.process_reading(8.0 / 3.0)
    clock.now = 100.0
    assert not adc.is_critical()


def test_adc_low_level_is_not_critical() -> None:
    clock = FakeClock()
    adc = _adc(clock)
    adc.process_reading(6.6 / 3.0)
    snapshot = adc.snapshot()
    assert snapshot["level"] == "low"
    clock.now = 1000.0
    assert not adc.is_critical()


def test_low_battery_does_not_limit_driving(
    make_controller: Callable[..., RobotController], backend: RecordingBackend
) -> None:
    clock = FakeClock()
    adc = _adc(clock)
    adc.process_reading(6.6 / 3.0)
    clock.now = 1000.0
    ctrl = make_controller(backend, battery=adc)
    ok, _ = ctrl.set_drive(1.0, 1.0, 30.0)
    assert ok


def test_real_monitor_critical_blocks_driving(
    make_controller: Callable[..., RobotController], backend: RecordingBackend
) -> None:
    clock = FakeClock()
    adc = _adc(clock)
    adc.process_reading(6.2 / 3.0)
    clock.now = BATTERY_CRITICAL_HOLD_SECONDS + 1
    ctrl = make_controller(backend, battery=adc)
    ok, state = ctrl.set_drive(1.0, 1.0, 30.0)
    assert not ok
    assert "батаре" in state["message"]


@pytest.mark.usefixtures("no_kick")
def test_critical_battery_ramps_down_then_stops(
    make_controller: Callable[..., RobotController], backend: RecordingBackend
) -> None:
    battery = BatteryStub(critical=False)
    ctrl = make_controller(backend, battery=battery)
    base = arm(ctrl)
    ctrl.left = ctrl.right = ctrl.target_left = ctrl.target_right = 40.0
    hold_lease(ctrl, base)
    battery.critical = True

    values = []
    for i in range(1, 30):
        ctrl._background_tick(base + i * 0.1)
        values.append(ctrl.left)
        # The ramp keeps the lease alive so the lease stop cannot cut it short.
        if ctrl.command_deadline:
            assert ctrl.command_deadline == pytest.approx(
                base + i * 0.1 + COMMAND_LEASE_SECONDS
            )
    assert values[0] < 40.0
    assert values == sorted(values, reverse=True)
    assert values[-1] == 0.0
    assert backend.last_motors == ZEROS
    assert "батаре" in ctrl.last_command
    assert (ctrl.target_left, ctrl.target_right) == (0.0, 0.0)


@pytest.mark.usefixtures("no_kick")
def test_critical_battery_ramp_is_gradual(
    make_controller: Callable[..., RobotController], backend: RecordingBackend
) -> None:
    ctrl = make_controller(backend, battery=BatteryStub(critical=True))
    base = arm(ctrl)
    ctrl.left = ctrl.right = ctrl.target_left = ctrl.target_right = 40.0
    hold_lease(ctrl, base)
    ctrl._background_tick(base + 0.1)
    # max_pwm 50 over 1 s: one 0.1 s tick removes 5 points.
    assert ctrl.left == pytest.approx(35.0)
    assert backend.last_motors == dict.fromkeys(MOTOR_NAMES, pytest.approx(35.0))


@pytest.mark.usefixtures("no_kick")
def test_critical_battery_ramps_down_a_wheel_test(
    make_controller: Callable[..., RobotController], backend: RecordingBackend
) -> None:
    ctrl = make_controller(backend, battery=BatteryStub(critical=False))
    base = arm(ctrl)
    ctrl.set_motor_test("M2", 1.0, 30.0)
    hold_lease(ctrl, base)
    ctrl.battery.critical = True  # type: ignore[union-attr]
    for i in range(1, 20):
        ctrl._background_tick(base + i * 0.1)
    assert ctrl._test_motor is None
    assert backend.last_motors == ZEROS


def test_critical_battery_blocks_moving_commands_only(
    make_controller: Callable[..., RobotController], backend: RecordingBackend
) -> None:
    ctrl = make_controller(backend, battery=BatteryStub(critical=True))
    ok, state = ctrl.set_drive(1.0, 1.0, 30.0)
    assert not ok
    assert (ctrl.target_left, ctrl.target_right) == (0.0, 0.0)
    assert "батаре" in state["message"]
    ok, _ = ctrl.set_motor_test("M1", 1.0, 30.0)
    assert not ok
    assert ctrl._test_motor is None
    assert backend.motor_calls == []
    ok, _ = ctrl.set_drive(0.0, 0.0, 30.0)
    assert ok


@pytest.mark.usefixtures("no_kick")
def test_ok_battery_changes_nothing(
    make_controller: Callable[..., RobotController], backend: RecordingBackend
) -> None:
    ctrl = make_controller(backend, battery=BatteryStub(critical=False))
    base = arm(ctrl)
    ctrl.left = ctrl.right = ctrl.target_left = ctrl.target_right = 40.0
    hold_lease(ctrl, base)
    for i in range(1, 20):
        ctrl._background_tick(base + i * 0.1)
    assert (ctrl.left, ctrl.right) == (40.0, 40.0)
    ok, _ = ctrl.set_drive(1.0, 1.0, 30.0)
    assert ok


# --- obstacle stop -----------------------------------------------------------


def test_obstacle_in_front_stops_forward_motion(
    make_controller: Callable[..., RobotController], backend: RecordingBackend
) -> None:
    ctrl = make_controller(backend, ultrasonic_enabled=True)
    base = arm(ctrl)
    ctrl.set_drive(1.0, 1.0, 30.0)
    hold_lease(ctrl, base)
    backend.distance = 100.0
    ctrl._background_tick(base + 0.2)
    assert ctrl.target_left == 30.0
    backend.distance = 10.0
    ctrl._background_tick(base + 0.4)
    assert (ctrl.target_left, ctrl.target_right) == (0.0, 0.0)
    assert "Препятствие" in ctrl.last_command
    assert backend.last_motors == ZEROS

    ok, state = ctrl.set_drive(1.0, 1.0, 30.0)
    assert not ok
    assert "Препятствие" in state["message"]
    ok, _ = ctrl.set_drive(-1.0, -1.0, 30.0)
    assert ok


def test_obstacle_outside_front_cone_is_ignored(
    make_controller: Callable[..., RobotController], backend: RecordingBackend
) -> None:
    ctrl = make_controller(backend, ultrasonic_enabled=True)
    base = arm(ctrl)
    ctrl.servo_angle = 30.0
    ctrl.set_drive(1.0, 1.0, 30.0)
    hold_lease(ctrl, base)
    backend.distance = 5.0
    ctrl._background_tick(base + 0.2)
    assert ctrl.target_left == 30.0
    ok, _ = ctrl.set_drive(1.0, 1.0, 30.0)
    assert ok


def test_sensor_error_sets_fault_without_raising(
    make_controller: Callable[..., RobotController], backend: RecordingBackend
) -> None:
    ctrl = make_controller(backend, ultrasonic_enabled=True)
    backend.fail_distance = True
    ctrl._background_tick(time.monotonic() + 1.0)
    assert ctrl.fault.startswith("Ошибка датчика")


# --- stop --------------------------------------------------------------------


def test_stop_clears_everything_and_is_idempotent(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    base = _drive(ctrl)
    ctrl._background_tick(base + 0.3)
    ctrl.set_motor_test("M2", 1.0, 30.0)
    first = ctrl.stop()
    assert backend.last_motors == ZEROS
    assert (ctrl.left, ctrl.right, ctrl.target_left, ctrl.target_right) == (0, 0, 0, 0)
    assert ctrl._test_motor is None
    assert ctrl._test_target == 0.0
    assert ctrl._kickstart_until == {}
    assert ctrl.command_deadline == 0.0
    assert ctrl._applied_motors == ZEROS
    assert first["motors"] == ZEROS
    assert first["command"] == "Остановлена"

    calls = len(backend.motor_calls)
    second = ctrl.stop()
    assert second["motors"] == ZEROS
    assert second["command"] == "Остановлена"
    assert backend.last_motors == ZEROS
    assert len(backend.motor_calls) == calls + 1
    ctrl._background_tick(time.monotonic() + 5.0)
    assert len(backend.motor_calls) == calls + 1


def test_stop_reason_is_reported(rec_controller: RobotController) -> None:
    state = rec_controller.stop("Причина")
    assert state["command"] == "Причина"
    assert state["message"] == "Причина"


# --- failed set_motors -------------------------------------------------------


def test_set_motors_failure_does_not_raise_and_is_resent(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    base = _drive(ctrl)
    hold_lease(ctrl, base)
    backend.fail_motors = True
    ctrl._background_tick(base + 0.1)
    assert ctrl.fault.startswith("Ошибка моторов")
    assert (ctrl.left, ctrl.right) == (0.0, 0.0)
    assert (ctrl.target_left, ctrl.target_right) == (0.0, 0.0)
    assert ctrl._applied_motors is None
    assert backend.motor_calls == []

    backend.fail_motors = False
    ctrl._background_tick(base + 0.2)
    assert backend.last_motors == ZEROS
    assert ctrl._applied_motors == ZEROS
    assert ctrl._last_motor_error is None


def test_failed_stop_is_resent_on_next_tick(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    base = _drive(ctrl)
    hold_lease(ctrl, base)
    ctrl._background_tick(base + 1.0)
    assert any(backend.last_motors.values())

    backend.fail_motors = True
    with pytest.raises(RuntimeError):
        ctrl.stop()
    assert ctrl._applied_motors is None
    ctrl._background_tick(base + 1.1)
    assert ctrl.fault.startswith("Ошибка моторов")

    backend.fail_motors = False
    ctrl._background_tick(base + 1.2)
    assert backend.last_motors == ZEROS


def test_repeated_failures_keep_the_loop_state_consistent(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    backend.fail_motors = True
    base = _drive(ctrl)
    for i in range(1, 6):
        ctrl._background_tick(base + i * 0.1)
        assert (ctrl.target_left, ctrl.target_right) == (0.0, 0.0)
    assert ctrl._applied_motors is None


# --- the background loop wrapper --------------------------------------------


def test_exception_in_tick_does_not_kill_the_loop(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    ctrl.set_drive(1.0, 1.0, 30.0)
    calls: list[float] = []

    def tick(now: float) -> None:
        calls.append(now)
        if len(calls) == 1:
            raise RuntimeError("boom")

    ctrl._background_tick = tick  # type: ignore[method-assign]
    ctrl.stop_event = StopAfter(3)  # type: ignore[assignment]
    ctrl._background_loop()
    assert len(calls) == 3
    assert ctrl.fault == "Внутренняя ошибка: boom"
    assert (ctrl.target_left, ctrl.target_right) == (0.0, 0.0)
    assert backend.last_motors == ZEROS
    assert ctrl._last_loop_error is None  # cleared by the later good tick


def test_loop_survives_when_stopping_after_a_tick_error_also_fails(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    backend.fail_motors = True
    calls: list[float] = []

    def tick(now: float) -> None:
        calls.append(now)
        raise RuntimeError("boom")

    ctrl._background_tick = tick  # type: ignore[method-assign]
    ctrl.stop_event = StopAfter(4)  # type: ignore[assignment]
    ctrl._background_loop()
    assert len(calls) == 4
    assert ctrl.fault == "Внутренняя ошибка: boom"
    assert ctrl._last_loop_error == "RuntimeError: boom"


def test_loop_runs_real_ticks(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    ctrl.set_drive(1.0, 1.0, 30.0)
    ctrl.command_deadline = time.monotonic() + 1000.0
    ctrl.stop_event = StopAfter(30)  # type: ignore[assignment]
    ctrl._background_loop()
    assert backend.motor_calls
    assert ctrl.left > 0.0
