import time
from collections.abc import Callable
from itertools import pairwise
from pathlib import Path

import pytest

import calibration
from config import (
    SCAN_MAX_DEG,
    SCAN_MIN_DEG,
    SERVO_CENTER_DEG,
    SERVO_CENTER_PULSE_US,
    SERVO_MAX_DEG,
    SERVO_MAX_SPEED_DEG_S,
    SERVO_MIN_DEG,
    SERVO_OFFSET_LIMIT_DEG,
    SERVO_SETTLE_SECONDS,
    SERVO_TRIM_STEP_DEG,
    SERVO_US_PER_DEG,
)
from controller import RobotController, load_servo_offset
from hardware import SimulationBackend, servo_pulse_us
from tests.conftest import RecordingBackend, StopAfter

DT = 0.02


# --- pulse formula and limits ------------------------------------------------


def test_pulse_centre() -> None:
    assert servo_pulse_us(SERVO_CENTER_DEG) == SERVO_CENTER_PULSE_US


def test_pulse_per_degree() -> None:
    assert servo_pulse_us(SERVO_CENTER_DEG + 10) == pytest.approx(
        SERVO_CENTER_PULSE_US + 10 * SERVO_US_PER_DEG
    )
    assert servo_pulse_us(SERVO_CENTER_DEG - 10) == pytest.approx(
        SERVO_CENTER_PULSE_US - 10 * SERVO_US_PER_DEG
    )


def test_pulse_offset_equals_shifted_angle() -> None:
    assert servo_pulse_us(60.0, 5.0) == servo_pulse_us(65.0)
    assert servo_pulse_us(SERVO_CENTER_DEG, -7.0) == servo_pulse_us(
        SERVO_CENTER_DEG - 7.0
    )


def test_pulse_clamped_to_limits() -> None:
    assert servo_pulse_us(-500.0) == servo_pulse_us(SERVO_MIN_DEG)
    assert servo_pulse_us(500.0) == servo_pulse_us(SERVO_MAX_DEG)
    assert servo_pulse_us(SERVO_MIN_DEG) == pytest.approx(
        SERVO_CENTER_PULSE_US + (SERVO_MIN_DEG - SERVO_CENTER_DEG) * SERVO_US_PER_DEG
    )


def test_pulse_clamped_after_offset() -> None:
    assert servo_pulse_us(SERVO_MAX_DEG, 20.0) == servo_pulse_us(SERVO_MAX_DEG)
    assert servo_pulse_us(SERVO_MIN_DEG, -20.0) == servo_pulse_us(SERVO_MIN_DEG)


def test_backend_center_offset_clamped() -> None:
    backend = SimulationBackend()
    backend.set_center_offset(1000.0)
    assert backend.center_offset_deg == SERVO_OFFSET_LIMIT_DEG
    backend.set_center_offset(-1000.0)
    assert backend.center_offset_deg == -SERVO_OFFSET_LIMIT_DEG
    backend.set_center_offset(3.5)
    assert backend.center_offset_deg == 3.5


# --- centre offset: load and trim -------------------------------------------


def test_load_servo_offset_default_and_saved() -> None:
    assert load_servo_offset() == 0.0
    calibration.save_section("servo", {"center_offset_deg": -6.5})
    assert load_servo_offset() == -6.5


def test_load_servo_offset_clamped_and_garbage_ignored(
    _isolated_calibration: Path,
) -> None:
    calibration.save_section("servo", {"center_offset_deg": 99.0})
    assert load_servo_offset() == SERVO_OFFSET_LIMIT_DEG
    calibration.save_section("servo", {"center_offset_deg": -99.0})
    assert load_servo_offset() == -SERVO_OFFSET_LIMIT_DEG
    _isolated_calibration.write_text("not json", encoding="utf-8")
    assert load_servo_offset() == 0.0
    _isolated_calibration.write_text(
        '{"servo": {"center_offset_deg": "x"}}', encoding="utf-8"
    )
    assert load_servo_offset() == 0.0


def test_controller_passes_saved_offset_to_backend(
    make_controller: Callable[..., RobotController], backend: RecordingBackend
) -> None:
    calibration.save_section("servo", {"center_offset_deg": 4.5})
    ctrl = make_controller(backend)
    assert backend.offsets == [4.5]
    assert ctrl.servo_offset_deg == 4.5


def test_trim_servo_adjusts_clamps_and_rearms(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    ctrl.set_servo(scan=True)
    state = ctrl.trim_servo(delta_deg=SERVO_TRIM_STEP_DEG)
    assert state["servo_offset_deg"] == SERVO_TRIM_STEP_DEG
    assert backend.offsets[-1] == SERVO_TRIM_STEP_DEG
    assert not ctrl.scan_enabled
    assert ctrl.servo_target == SERVO_CENTER_DEG
    ctrl.trim_servo(delta_deg=1000.0)
    assert ctrl.servo_offset_deg == SERVO_OFFSET_LIMIT_DEG
    ctrl.trim_servo(delta_deg=-1000.0)
    assert ctrl.servo_offset_deg == -SERVO_OFFSET_LIMIT_DEG
    # Already centred, yet the next tick re-sends the angle (re-arms a released servo).
    sent_before = len(backend.servo)
    ctrl._servo_tick(time.monotonic(), DT)
    assert backend.servo[sent_before:] == [SERVO_CENTER_DEG]


def test_trim_servo_save_persists_to_calibration(
    rec_controller: RobotController,
) -> None:
    ctrl = rec_controller
    ctrl.trim_servo(delta_deg=2.5)
    assert calibration.load_section("servo", {"center_offset_deg": 0.0}) == {
        "center_offset_deg": 0.0
    }
    ctrl.trim_servo(save=True)
    assert calibration.load_section("servo", {"center_offset_deg": 0.0}) == {
        "center_offset_deg": 2.5
    }


def test_trim_servo_rejects_nan(rec_controller: RobotController) -> None:
    with pytest.raises(ValueError):
        rec_controller.trim_servo(delta_deg=float("nan"))
    with pytest.raises(ValueError):
        rec_controller.trim_servo(delta_deg=float("inf"))
    assert rec_controller.servo_offset_deg == 0.0


# --- smooth motion -----------------------------------------------------------


def test_step_never_exceeds_max_speed(rec_controller: RobotController) -> None:
    ctrl = rec_controller
    ctrl.set_servo(angle=150.0)
    previous = ctrl.servo_angle
    now = time.monotonic()
    for i in range(100):
        ctrl._servo_tick(now + i * DT, DT)
        assert ctrl.servo_angle - previous <= SERVO_MAX_SPEED_DEG_S * DT + 1e-9
        previous = ctrl.servo_angle


def test_zero_dt_does_not_move(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    rec_controller.set_servo(angle=150.0)
    rec_controller._servo_tick(time.monotonic(), 0.0)
    assert rec_controller.servo_angle == SERVO_CENTER_DEG
    assert backend.servo == []


@pytest.mark.parametrize("target", [33.3, 150.0])
def test_reaches_target_without_overshoot(
    rec_controller: RobotController, backend: RecordingBackend, target: float
) -> None:
    ctrl = rec_controller
    ctrl.set_servo(angle=target)
    low, high = sorted((SERVO_CENTER_DEG, target))
    now = time.monotonic()
    for i in range(200):
        ctrl._servo_tick(now + i * DT, DT)
        assert low <= ctrl.servo_angle <= high
    assert ctrl.servo_angle == target
    assert backend.servo[-1] == target
    assert all(low <= a <= high for a in backend.servo)


def test_target_is_clamped_to_hardware_limits(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    ctrl.set_servo(angle=500.0)
    assert ctrl.servo_target == SERVO_MAX_DEG
    ctrl.set_servo(angle=-500.0)
    assert ctrl.servo_target == SERVO_MIN_DEG
    now = time.monotonic()
    for i in range(300):
        ctrl._servo_tick(now + i * DT, 0.1)
    assert ctrl.servo_angle == SERVO_MIN_DEG
    assert all(SERVO_MIN_DEG <= a <= SERVO_MAX_DEG for a in backend.servo)


def test_set_servo_rejects_non_finite(rec_controller: RobotController) -> None:
    with pytest.raises(ValueError):
        rec_controller.set_servo(angle=float("nan"))
    with pytest.raises(ValueError):
        rec_controller.set_servo(angle=float("inf"))
    assert rec_controller.servo_target == SERVO_CENTER_DEG


def test_retarget_mid_motion_turns_around_smoothly(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    ctrl.set_servo(angle=150.0)
    now = time.monotonic()
    for i in range(3):
        ctrl._servo_tick(now + i * 0.1, 0.1)
    mid = ctrl.servo_angle
    assert SERVO_CENTER_DEG < mid < 150.0

    ctrl.set_servo(angle=40.0)
    previous = mid
    for i in range(3, 200):
        ctrl._servo_tick(now + i * 0.1, 0.1)
        assert ctrl.servo_angle <= previous
        assert previous - ctrl.servo_angle <= SERVO_MAX_SPEED_DEG_S * 0.1 + 1e-9
        previous = ctrl.servo_angle
    assert ctrl.servo_angle == 40.0
    assert backend.servo[-1] == 40.0
    assert max(backend.servo) == mid
    assert min(backend.servo) == 40.0


def test_scan_stays_in_range_and_flips(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    ctrl.set_servo(scan=True)
    now = time.monotonic()
    targets: list[float] = []
    for i in range(1000):
        ctrl._servo_tick(now + i * DT, 0.1)
        assert SCAN_MIN_DEG <= ctrl.servo_angle <= SCAN_MAX_DEG
        if not targets or targets[-1] != ctrl.servo_target:
            targets.append(ctrl.servo_target)
    assert {SCAN_MIN_DEG, SCAN_MAX_DEG} <= set(targets)
    assert len(targets) >= 4
    assert all(a != b for a, b in pairwise(targets))
    assert min(backend.servo) == SCAN_MIN_DEG
    assert max(backend.servo) == SCAN_MAX_DEG


def test_scan_off_returns_to_centre(rec_controller: RobotController) -> None:
    ctrl = rec_controller
    ctrl.set_servo(scan=True)
    now = time.monotonic()
    for i in range(10):
        ctrl._servo_tick(now + i * DT, 0.1)
    ctrl.set_servo(scan=False)
    assert not ctrl.scan_enabled
    assert ctrl.servo_target == SERVO_CENTER_DEG
    for i in range(10, 200):
        ctrl._servo_tick(now + i * DT, 0.1)
    assert ctrl.servo_angle == SERVO_CENTER_DEG


def test_manual_angle_cancels_scan(rec_controller: RobotController) -> None:
    ctrl = rec_controller
    ctrl.set_servo(scan=True)
    ctrl.set_servo(angle=70.0)
    assert not ctrl.scan_enabled
    assert ctrl.servo_target == 70.0


# --- release / hold ----------------------------------------------------------


def test_release_once_when_not_holding(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    backend.servo_holds = False
    ctrl = rec_controller
    ctrl.set_servo(angle=100.0)
    now = time.monotonic()
    for i in range(10):
        ctrl._servo_tick(now + i * 0.01, 0.1)
    assert ctrl.servo_angle == 100.0
    moved_at = ctrl._servo_moved_at
    ctrl._servo_tick(moved_at + SERVO_SETTLE_SECONDS - 0.01, DT)
    assert backend.releases == 0
    ctrl._servo_tick(moved_at + SERVO_SETTLE_SECONDS, DT)
    ctrl._servo_tick(moved_at + SERVO_SETTLE_SECONDS + 5, DT)
    assert backend.releases == 1

    # A new move re-arms the pulse and the next idle releases once more.
    ctrl.set_servo(angle=60.0)
    later = moved_at + 10.0
    for i in range(20):
        ctrl._servo_tick(later + i * 0.01, 0.1)
    assert ctrl.servo_angle == 60.0
    ctrl._servo_tick(ctrl._servo_moved_at + SERVO_SETTLE_SECONDS + 1, DT)
    assert backend.releases == 2


def test_trim_rearms_a_released_servo(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    backend.servo_holds = False
    ctrl = rec_controller
    start = ctrl._servo_moved_at
    ctrl._servo_tick(start + SERVO_SETTLE_SECONDS + 0.01, DT)
    assert backend.releases == 1
    assert backend.servo == []
    ctrl.trim_servo(delta_deg=1.0)
    ctrl._servo_tick(start + SERVO_SETTLE_SECONDS + 1, DT)
    assert backend.servo == [SERVO_CENTER_DEG]
    ctrl._servo_tick(ctrl._servo_moved_at + SERVO_SETTLE_SECONDS + 0.01, DT)
    assert backend.releases == 2


def test_no_release_while_scanning(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    backend.servo_holds = False
    ctrl = rec_controller
    ctrl.set_servo(scan=True)
    now = time.monotonic()
    for i in range(100):
        ctrl._servo_tick(now + i * 10.0, 0.1)
    assert backend.releases == 0


def test_no_release_when_holding(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    backend.servo_holds = True
    ctrl = rec_controller
    ctrl.set_servo(angle=100.0)
    now = time.monotonic()
    for i in range(10):
        ctrl._servo_tick(now + i * 0.1, 0.1)
    ctrl._servo_tick(now + 100.0, DT)
    assert backend.releases == 0


# --- error handling and the real thread --------------------------------------


def test_servo_loop_survives_backend_error_and_disables_scan(
    rec_controller: RobotController, backend: RecordingBackend
) -> None:
    ctrl = rec_controller
    ctrl.set_servo(scan=True)
    ctrl._servo_sent = None  # force a send even if no time passes between ticks
    backend.fail_servo = True
    ctrl.servo_stop_event = StopAfter(2)  # type: ignore[assignment]
    ctrl._servo_loop()
    assert ctrl.fault.startswith("Ошибка сервопривода")
    assert not ctrl.scan_enabled

    backend.fail_servo = False
    ctrl.servo_stop_event = StopAfter(1)  # type: ignore[assignment]
    ctrl._servo_loop()
    assert backend.servo


def test_servo_thread_moves_to_target(controller: RobotController) -> None:
    controller.start()
    controller.set_servo(angle=100.0)
    deadline = time.monotonic() + 1.5
    while controller.servo_angle != 100.0 and time.monotonic() < deadline:
        time.sleep(0.02)
    assert controller.servo_angle == 100.0
    assert controller.backend.angle == 100.0
