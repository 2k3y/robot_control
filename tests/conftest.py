"""Shared fixtures: isolated calibration file, controllers, a real HTTP server."""

from __future__ import annotations

import inspect
import json
import threading
import time
import urllib.error
import urllib.request
from collections.abc import Callable, Iterator, Mapping
from pathlib import Path
from typing import Any

import pytest

import battery
import calibration
import controller as controller_module
import hardware
import web
from controller import RobotController
from hardware import SimulationBackend
from web import ControlHTTPServer, create_handler

TEST_PIN = "test-pin"
REAL_CALIBRATION_PATH = calibration.CALIBRATION_PATH
MOTOR_NAMES = ("M1", "M2", "M3", "M4")


def _file_state(path: Path) -> tuple[bool, int | None]:
    try:
        return True, path.stat().st_mtime_ns
    except FileNotFoundError:
        return False, None


@pytest.fixture(autouse=True)
def _isolated_calibration(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> Iterator[Path]:
    """Point every calibration read/write at a temp file.

    ``path=CALIBRATION_PATH`` is a default argument bound at definition time
    (calibration.load_section/save_section and the controller's own
    load_drive_calibration/save_drive_calibration), so patching the module
    variable alone is not enough: every function default equal to the real
    path is replaced. Fails if the repo calibration.json is created or changed.
    """
    path = tmp_path / "calibration.json"
    before = _file_state(REAL_CALIBRATION_PATH)
    monkeypatch.setattr(calibration, "CALIBRATION_PATH", path)
    monkeypatch.setattr(controller_module, "CALIBRATION_PATH", path)
    patched: list[str] = []
    for module in (calibration, controller_module, battery, hardware, web):
        for name, obj in vars(module).items():
            defaults = getattr(obj, "__defaults__", None)
            if not inspect.isfunction(obj) or not defaults:
                continue
            if any(
                isinstance(d, Path) and d == REAL_CALIBRATION_PATH for d in defaults
            ):
                new = tuple(path if d == REAL_CALIBRATION_PATH else d for d in defaults)
                monkeypatch.setattr(obj, "__defaults__", new)
                patched.append(f"{module.__name__}.{name}")
    # A refactor that adds another path default must not silently escape isolation.
    assert {
        "calibration.load_section",
        "calibration.save_section",
        "controller.load_drive_calibration",
        "controller.save_drive_calibration",
    } <= set(patched)
    yield path
    assert _file_state(REAL_CALIBRATION_PATH) == before, (
        "a test touched the repo calibration.json"
    )


class RecordingBackend:
    """Backend stub that records every call (same interface as the real backends)."""

    is_hardware = False

    def __init__(self) -> None:
        self.servo_holds = True
        self.servo_driver = "recording"
        self.motor_driver = "recording"
        self.gpio_warnings: list[str] = []
        self.motor_calls: list[dict[str, float]] = []
        self.servo: list[float] = []
        self.offsets: list[float] = []
        self.releases = 0
        self.distance_reads = 0
        self.distance: float | None = None
        self.fail_motors = False
        self.fail_servo = False
        self.fail_distance = False
        self.closed = False

    def set_motors(self, duties: Mapping[str, float]) -> None:
        if self.fail_motors:
            raise RuntimeError("motor driver failure")
        self.motor_calls.append(
            {name: float(duties.get(name, 0.0)) for name in MOTOR_NAMES}
        )

    def set_servo(self, angle: float) -> None:
        if self.fail_servo:
            raise RuntimeError("servo failure")
        self.servo.append(angle)

    def set_center_offset(self, deg: float) -> None:
        self.offsets.append(deg)

    def release_servo(self) -> None:
        self.releases += 1

    def read_distance_cm(self) -> float | None:
        self.distance_reads += 1
        if self.fail_distance:
            raise RuntimeError("sensor failure")
        return self.distance

    def close(self) -> None:
        self.closed = True

    @property
    def last_motors(self) -> dict[str, float]:
        return self.motor_calls[-1]


class BatteryStub:
    def __init__(self, critical: bool = False) -> None:
        self.critical = critical

    def is_critical(self) -> bool:
        return self.critical


class StopAfter:
    """Stand-in for a thread's stop Event: wait() is False n times, then True."""

    def __init__(self, n: int) -> None:
        self.remaining = n

    def wait(self, timeout: float | None = None) -> bool:
        if self.remaining <= 0:
            return True
        self.remaining -= 1
        return False

    def set(self) -> None:
        self.remaining = 0


@pytest.fixture
def no_kick(monkeypatch: pytest.MonkeyPatch) -> None:
    """Disable the startup kick so outputs equal the plain computed values."""
    monkeypatch.setattr(controller_module, "MOTOR_KICKSTART_PWM", 0.0)


@pytest.fixture
def backend() -> RecordingBackend:
    return RecordingBackend()


@pytest.fixture
def make_controller() -> Iterator[Callable[..., RobotController]]:
    created: list[RobotController] = []

    def factory(backend: Any = None, **kwargs: Any) -> RobotController:
        kwargs.setdefault("max_pwm", 50.0)
        kwargs.setdefault("ultrasonic_enabled", False)
        ctrl = RobotController(backend or SimulationBackend(), **kwargs)
        created.append(ctrl)
        return ctrl

    yield factory
    for ctrl in created:
        ctrl.close()


@pytest.fixture
def controller(make_controller: Callable[..., RobotController]) -> RobotController:
    return make_controller()


@pytest.fixture
def rec_controller(
    make_controller: Callable[..., RobotController], backend: RecordingBackend
) -> RobotController:
    return make_controller(backend)


def arm(ctrl: RobotController) -> float:
    """Align the controller's clocks with a fake timeline; return its start."""
    base = time.monotonic()
    ctrl._last_ramp_time = ctrl._last_battery_check = base
    return base


def hold_lease(ctrl: RobotController, base: float) -> None:
    """Keep the command lease valid through the fake timeline."""
    ctrl.command_deadline = base + 1000.0


class Server:
    def __init__(self, port: int, ctrl: RobotController) -> None:
        self.port = port
        self.ctrl = ctrl
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def request(
        self,
        method: str,
        path: str,
        body: Any = None,
        token: str | None = None,
        raw: bytes | None = None,
    ) -> tuple[int, Any]:
        data = raw
        if data is None and body is not None:
            data = json.dumps(body).encode("utf-8")
        if method == "POST" and data is None:
            data = b"{}"
        req = urllib.request.Request(
            f"http://127.0.0.1:{self.port}{path}", data=data, method=method
        )
        if data is not None:
            req.add_header("Content-Type", "application/json")
        if token is not None:
            req.add_header("X-Control-Token", token)
        try:
            with self.opener.open(req, timeout=5) as resp:
                return resp.status, json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            return exc.code, json.loads(exc.read().decode("utf-8"))

    def get(self, path: str, token: str | None = None) -> tuple[int, Any]:
        return self.request("GET", path, token=token)

    def post(
        self, path: str, body: Any = None, token: str | None = None
    ) -> tuple[int, Any]:
        return self.request("POST", path, body, token)

    def auth(self, pin: str = TEST_PIN) -> str:
        status, data = self.post("/api/auth", {"pin": pin})
        assert status == 200
        return str(data["token"])


@pytest.fixture
def make_server() -> Iterator[Callable[[RobotController], Server]]:
    started: list[tuple[ControlHTTPServer, threading.Thread]] = []

    def factory(ctrl: RobotController) -> Server:
        httpd = ControlHTTPServer(
            ("127.0.0.1", 0), create_handler(ctrl, TEST_PIN, "<html>ok</html>")
        )
        thread = threading.Thread(
            target=httpd.serve_forever, kwargs={"poll_interval": 0.005}, daemon=True
        )
        thread.start()
        started.append((httpd, thread))
        return Server(httpd.server_address[1], ctrl)

    yield factory
    for httpd, thread in started:
        httpd.shutdown()
        httpd.server_close()
        thread.join(timeout=2)


@pytest.fixture
def server(
    rec_controller: RobotController, make_server: Callable[[RobotController], Server]
) -> Server:
    return make_server(rec_controller)
