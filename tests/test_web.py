import json
import socket
from collections.abc import Callable
from pathlib import Path

import pytest

from config import MAX_REQUEST_BYTES, SERVO_CENTER_DEG
from controller import RobotController
from tests.conftest import MOTOR_NAMES, BatteryStub, RecordingBackend, Server

DRIVE = {"left": 1, "right": 1, "speed": 30}


# --- auth --------------------------------------------------------------------


def test_auth_ok_and_wrong_pin(server: Server) -> None:
    status, data = server.post("/api/auth", {"pin": "test-pin"})
    assert status == 200 and data["token"]
    status, data = server.post("/api/auth", {"pin": "wrong"})
    assert status == 403 and "token" not in data
    status, data = server.post("/api/auth", {})
    assert status == 403 and "token" not in data


def test_tokens_are_unique_and_both_valid(server: Server) -> None:
    first, second = server.auth(), server.auth()
    assert first != second
    assert server.get("/api/state", first)[0] == 200
    assert server.get("/api/state", second)[0] == 200


def test_non_ascii_pin_is_403_and_server_survives(server: Server) -> None:
    status, _ = server.post("/api/auth", {"pin": "пин-é"})
    assert status == 403
    status, _ = server.request("POST", "/api/auth", raw='{"pin": "пин-é"}'.encode())
    assert status == 403
    assert server.auth()


def test_unauthorized_requests_get_401(server: Server) -> None:
    assert server.get("/api/state")[0] == 401
    assert server.get("/api/state", token="bogus")[0] == 401
    assert server.get("/api/battery")[0] == 401
    for path in (
        "/api/drive",
        "/api/stop",
        "/api/servo",
        "/api/servo/trim",
        "/api/drive/trim",
        "/api/motors/test",
    ):
        assert server.post(path, DRIVE)[0] == 401
        assert server.post(path, DRIVE, token="bogus")[0] == 401
    assert server.ctrl.target_left == 0.0
    assert server.ctrl._test_motor is None
    assert server.ctrl.backend.motor_calls == []  # type: ignore[attr-defined]


# --- read-only endpoints -----------------------------------------------------


def test_index_page(server: Server) -> None:
    with server.opener.open(f"http://127.0.0.1:{server.port}/", timeout=5) as resp:
        assert resp.status == 200
        assert b"ok" in resp.read()


def test_state(server: Server) -> None:
    token = server.auth()
    status, data = server.get("/api/state", token)
    assert status == 200
    for key in (
        "mode",
        "left_pwm",
        "right_pwm",
        "motors",
        "motor_trims",
        "motor_invert",
        "servo_angle",
        "servo_target",
        "scan_enabled",
        "command",
        "fault",
    ):
        assert key in data
    assert data["mode"] == "simulation"
    assert data["motors"] == dict.fromkeys(MOTOR_NAMES, 0.0)


def test_battery_endpoint(server: Server) -> None:
    token = server.auth()
    status, data = server.get("/api/battery", token)
    assert status == 200
    assert data["critical"] is False
    assert data["adc"]["enabled"] is False


# --- drive and stop ----------------------------------------------------------


def test_drive_sets_targets(server: Server) -> None:
    token = server.auth()
    status, data = server.post(
        "/api/drive", {"left": 1, "right": -1, "speed": 30}, token
    )
    assert status == 200
    assert (server.ctrl.target_left, server.ctrl.target_right) == (30.0, -30.0)
    assert data["command"] == "Движется"


def test_drive_defaults_to_current_speed_setting(server: Server) -> None:
    token = server.auth()
    status, _ = server.post("/api/drive", {"left": 1, "right": 1}, token)
    assert status == 200
    assert server.ctrl.target_left == server.ctrl.speed_setting


def test_drive_blocked_by_critical_battery_gives_409(
    make_controller: Callable[..., RobotController],
    make_server: Callable[[RobotController], Server],
) -> None:
    ctrl = make_controller(RecordingBackend(), battery=BatteryStub(critical=True))
    srv = make_server(ctrl)
    token = srv.auth()
    status, data = srv.post("/api/drive", DRIVE, token)
    assert status == 409
    assert "батаре" in data["error"]
    assert ctrl.target_left == 0.0


def test_stop_endpoint(server: Server) -> None:
    token = server.auth()
    server.post("/api/drive", DRIVE, token)
    status, data = server.post("/api/stop", {}, token)
    assert status == 200
    assert (server.ctrl.target_left, server.ctrl.target_right) == (0.0, 0.0)
    assert data["motors"] == dict.fromkeys(MOTOR_NAMES, 0.0)
    assert server.ctrl.backend.last_motors == dict.fromkeys(MOTOR_NAMES, 0.0)  # type: ignore[attr-defined]


def test_seq_stale_ignored_newer_passes(server: Server) -> None:
    token = server.auth()
    assert server.post("/api/drive", {**DRIVE, "seq": 5}, token)[0] == 200
    assert server.ctrl.target_left == 30.0
    status, _ = server.post("/api/drive", {**DRIVE, "speed": 10, "seq": 3}, token)
    assert status == 200
    assert server.ctrl.target_left == 30.0
    status, _ = server.post("/api/drive", {**DRIVE, "speed": 10, "seq": 5}, token)
    assert status == 200
    assert server.ctrl.target_left == 30.0  # equal seq is stale too
    server.post("/api/drive", {**DRIVE, "speed": 20, "seq": 6}, token)
    assert server.ctrl.target_left == 20.0


def test_requests_without_seq_are_always_applied(server: Server) -> None:
    token = server.auth()
    server.post("/api/drive", {**DRIVE, "seq": 50}, token)
    server.post("/api/drive", {**DRIVE, "speed": 12}, token)
    assert server.ctrl.target_left == 12.0
    server.post("/api/drive", {**DRIVE, "speed": 13, "seq": True}, token)
    assert server.ctrl.target_left == 13.0


def test_seq_is_per_token(server: Server) -> None:
    first, second = server.auth(), server.auth()
    server.post("/api/drive", {**DRIVE, "seq": 100}, first)
    server.post("/api/drive", {**DRIVE, "speed": 25, "seq": 1}, second)
    assert server.ctrl.target_left == 25.0
    server.post("/api/drive", {**DRIVE, "speed": 10, "seq": 2}, first)
    assert server.ctrl.target_left == 25.0  # still stale for the first token


def test_stop_and_late_drive(server: Server) -> None:
    token = server.auth()
    server.post("/api/drive", {**DRIVE, "seq": 1}, token)
    status, _ = server.post("/api/stop", {"seq": 10}, token)
    assert status == 200
    assert (server.ctrl.target_left, server.ctrl.target_right) == (0.0, 0.0)
    server.post("/api/drive", {**DRIVE, "seq": 9}, token)
    assert (server.ctrl.target_left, server.ctrl.target_right) == (0.0, 0.0)
    server.post("/api/drive", {**DRIVE, "seq": 11}, token)
    assert server.ctrl.target_left == 30.0


def test_stale_stop_is_still_executed(server: Server) -> None:
    token = server.auth()
    server.post("/api/drive", {**DRIVE, "seq": 20}, token)
    status, _ = server.post("/api/stop", {"seq": 5}, token)
    assert status == 200
    assert (server.ctrl.target_left, server.ctrl.target_right) == (0.0, 0.0)


# --- servo -------------------------------------------------------------------


def test_servo_angle_and_scan(server: Server) -> None:
    token = server.auth()
    status, _ = server.post("/api/servo", {"angle": 45}, token)
    assert status == 200
    assert server.ctrl.servo_target == 45.0
    assert not server.ctrl.scan_enabled
    server.post("/api/servo", {"scan": True}, token)
    assert server.ctrl.scan_enabled
    server.post("/api/servo", {"scan": False}, token)
    assert not server.ctrl.scan_enabled
    assert server.ctrl.servo_target == SERVO_CENTER_DEG


def test_servo_bad_angle_gives_400(server: Server) -> None:
    token = server.auth()
    for body in (b'{"angle": NaN}', b'{"angle": "abc"}', b'{"angle": null}'):
        assert server.request("POST", "/api/servo", raw=body, token=token)[0] == 400
    assert server.ctrl.servo_target == SERVO_CENTER_DEG


def test_servo_trim_and_save(server: Server, _isolated_calibration: Path) -> None:
    token = server.auth()
    status, data = server.post("/api/servo/trim", {"delta_deg": 2}, token)
    assert status == 200 and data["servo_offset_deg"] == 2.0
    assert not _isolated_calibration.exists()
    status, _ = server.post("/api/servo/trim", {"save": True}, token)
    assert status == 200
    saved = json.loads(_isolated_calibration.read_text(encoding="utf-8"))
    assert saved["servo"] == {"center_offset_deg": 2.0}
    assert (
        server.request(
            "POST", "/api/servo/trim", raw=b'{"delta_deg": NaN}', token=token
        )[0]
        == 400
    )


# --- wheel test and drive trim -----------------------------------------------


def test_motor_test_endpoint(server: Server) -> None:
    token = server.auth()
    status, data = server.post(
        "/api/motors/test", {"motor": "M2", "direction": -1, "speed": 25}, token
    )
    assert status == 200
    assert data["command"] == "Тест M2"
    assert server.ctrl._test_motor == "M2"
    assert server.ctrl._test_target == -25.0
    last = server.ctrl.backend.last_motors  # type: ignore[attr-defined]
    assert last["M2"] < 0
    assert all(last[name] == 0.0 for name in MOTOR_NAMES if name != "M2")


def test_motor_test_defaults_and_stop(server: Server) -> None:
    token = server.auth()
    status, _ = server.post("/api/motors/test", {"motor": "M1"}, token)
    assert status == 200
    assert server.ctrl._test_motor == "M1"
    assert server.ctrl._test_target > 0
    server.post("/api/stop", {}, token)
    assert server.ctrl._test_motor is None
    assert server.ctrl.backend.last_motors == dict.fromkeys(MOTOR_NAMES, 0.0)  # type: ignore[attr-defined]


@pytest.mark.parametrize(
    "body",
    [
        {"motor": "M9"},
        {"motor": 1},
        {"motor": None},
        {},
        {"motor": "M1", "direction": True},
        {"motor": "M1", "speed": True},
        {"motor": "M1", "direction": "up"},
        {"motor": "M1", "speed": "fast"},
    ],
)
def test_motor_test_bad_input_gives_400(
    server: Server, body: dict[str, object]
) -> None:
    token = server.auth()
    assert server.post("/api/motors/test", body, token)[0] == 400
    assert server.ctrl._test_motor is None


def test_motor_test_nan_gives_400(server: Server) -> None:
    token = server.auth()
    for raw in (
        b'{"motor": "M1", "direction": NaN}',
        b'{"motor": "M1", "speed": NaN}',
        b'{"motor": "M1", "speed": Infinity}',
    ):
        assert (
            server.request("POST", "/api/motors/test", raw=raw, token=token)[0] == 400
        )
    assert server.ctrl._test_motor is None


def test_motor_test_seq_stale_ignored(server: Server) -> None:
    token = server.auth()
    server.post("/api/motors/test", {"motor": "M1", "speed": 20, "seq": 7}, token)
    assert server.ctrl._test_motor == "M1"
    status, _ = server.post(
        "/api/motors/test", {"motor": "M3", "speed": 20, "seq": 4}, token
    )
    assert status == 200
    assert server.ctrl._test_motor == "M1"
    server.post("/api/stop", {"seq": 8}, token)
    server.post("/api/motors/test", {"motor": "M3", "speed": 20, "seq": 8}, token)
    assert server.ctrl._test_motor is None


def test_drive_trim_motor_values_and_save(
    server: Server, _isolated_calibration: Path
) -> None:
    token = server.auth()
    body = {"motor_trims": {"M1": 1.1}, "motor_invert": {"M2": True}, "save": True}
    status, data = server.post("/api/drive/trim", body, token)
    assert status == 200
    assert data["motor_trims"]["M1"] == 1.1
    assert data["motor_invert"]["M2"] is True
    saved = json.loads(_isolated_calibration.read_text(encoding="utf-8"))
    assert saved["drive"]["motor_trims"]["M1"] == 1.1
    assert saved["drive"]["motor_invert"]["M2"] is True


@pytest.mark.parametrize(
    "body",
    [
        {"motor_trims": {"M9": 1.0}},
        {"motor_trims": {"M1": True}},
        {"motor_trims": [1.0]},
        {"motor_invert": {"M1": 1}},
        {"motor_invert": {"M9": True}},
        {"motor_invert": ["M1"]},
        {"left_trim": True},
        {"left_trim": "x"},
    ],
)
def test_drive_trim_bad_input_gives_400(
    server: Server, _isolated_calibration: Path, body: dict[str, object]
) -> None:
    token = server.auth()
    assert server.post("/api/drive/trim", {**body, "save": True}, token)[0] == 400
    assert server.ctrl.motor_trims == dict.fromkeys(MOTOR_NAMES, 1.0)
    assert not _isolated_calibration.exists()


# --- malformed requests ------------------------------------------------------


def test_bad_bodies_give_400(server: Server) -> None:
    token = server.auth()
    assert server.request("POST", "/api/drive", raw=b"{broken", token=token)[0] == 400
    nan_body = b'{"left": NaN, "right": 1, "speed": 10}'
    assert server.request("POST", "/api/drive", raw=nan_body, token=token)[0] == 400
    assert server.request("POST", "/api/drive", raw=b"[1, 2]", token=token)[0] == 400
    assert server.request("POST", "/api/drive", raw=b"42", token=token)[0] == 400
    assert server.request("POST", "/api/drive", raw=b"\xff\xfe", token=token)[0] == 400
    assert (
        server.request("POST", "/api/drive", raw=b'{"left": "x"}', token=token)[0]
        == 400
    )
    assert server.ctrl.target_left == 0.0
    assert server.auth()  # still serving


def test_non_object_body_without_token_still_400(server: Server) -> None:
    assert server.request("POST", "/api/auth", raw=b'"pin"')[0] == 400


def test_oversized_body_gives_400(server: Server) -> None:
    # Headers only: the server rejects on Content-Length without reading the body.
    request = (
        f"POST /api/auth HTTP/1.0\r\nContent-Length: {MAX_REQUEST_BYTES + 1}\r\n\r\n"
    ).encode("ascii")
    with socket.create_connection(("127.0.0.1", server.port), timeout=5) as sock:
        sock.sendall(request)
        reply = sock.recv(4096)
    assert reply.startswith(b"HTTP/1.0 400")
    assert server.auth()


def test_body_at_the_size_limit_is_accepted(server: Server) -> None:
    padding = "x" * (MAX_REQUEST_BYTES - len('{"pin": "test-pin", "p": ""}'))
    raw = ('{"pin": "test-pin", "p": "' + padding + '"}').encode("ascii")
    assert len(raw) == MAX_REQUEST_BYTES
    assert server.request("POST", "/api/auth", raw=raw)[0] == 200


def test_unknown_paths_give_404(server: Server) -> None:
    token = server.auth()
    assert server.get("/nope")[0] == 404
    assert server.get("/api/nope", token)[0] == 404
    assert server.post("/api/nope", {}, token)[0] == 404
