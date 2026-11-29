"""HTTP server and JSON API for the control panel."""

from __future__ import annotations

import hmac
import json
import logging
import secrets
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

from battery import BatteryMonitor, default_snapshot
from config import MAX_REQUEST_BYTES, SERVO_CENTER_DEG
from controller import RobotController

LOG = logging.getLogger("robot_control")

INDEX_HTML_PATH = Path(__file__).resolve().parent / "web" / "index.html"


def load_index_html(path: Path = INDEX_HTML_PATH) -> str:
    """Read the panel page once at startup."""
    try:
        return path.read_text(encoding="utf-8")
    except FileNotFoundError as exc:
        raise RuntimeError(
            f"Не найден файл веб-пульта: {path}. Скопируйте папку web вместе с программой."
        ) from exc


def _parse_trim_number(value: Any, name: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{name} должна быть числом")  # noqa: TRY004
    return float(value)


class ControlHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def create_handler(
    controller: RobotController,
    pin: str,
    index_html: str,
    battery: BatteryMonitor | None = None,
) -> type[BaseHTTPRequestHandler]:
    valid_tokens: set[str] = set()
    token_lock = threading.Lock()
    # Highest motion/stop seq seen per token. seq_lock is held across the check
    # and the controller call, so a late command cannot overtake a STOP.
    # Lock order: seq_lock -> controller.lock, never the other way round.
    last_seq: dict[str, int] = {}
    seq_lock = threading.Lock()
    index_body = index_html.encode("utf-8")

    class Handler(BaseHTTPRequestHandler):
        server_version = "RobotControl/1.0"

        def log_message(self, fmt: str, *args: Any) -> None:
            LOG.info("%s - %s", self.address_string(), fmt % args)

        def _write_json(self, status: int, data: dict[str, Any]) -> None:
            payload = json.dumps(data, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(payload)

        def _authorized(self) -> bool:
            supplied = self.headers.get("X-Control-Token", "")
            with token_lock:
                return supplied in valid_tokens

        def _claim_seq(self, data: dict[str, Any], is_stop: bool = False) -> bool:
            """Record the request seq; False for a stale motion command.

            The caller must hold seq_lock. Requests without seq are always
            accepted; a stop is always accepted and only advances the seq.
            """
            seq = data.get("seq")
            if not isinstance(seq, int) or isinstance(seq, bool):
                return True
            client = self.headers.get("X-Control-Token", "")
            last = last_seq.get(client)
            if last is not None and seq <= last:
                return is_stop
            last_seq[client] = seq
            return True

        def _read_json(self) -> dict[str, Any]:
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                length = 0
            if length < 0 or length > MAX_REQUEST_BYTES:
                raise ValueError("Слишком большой запрос")
            raw = self.rfile.read(length) if length else b"{}"
            data = json.loads(raw.decode("utf-8"))
            if not isinstance(data, dict):
                # ValueError on purpose: do_POST maps it to a 400 response.
                raise ValueError("Ожидался объект JSON")  # noqa: TRY004
            return data

        def do_GET(self) -> None:
            path = urlparse(self.path).path
            if path == "/":
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(index_body)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.send_header(
                    "Content-Security-Policy",
                    "default-src 'self'; style-src 'unsafe-inline'; "
                    "script-src 'unsafe-inline'; connect-src 'self'; "
                    "img-src 'self' data:",
                )
                self.end_headers()
                self.wfile.write(index_body)
                return
            if path == "/api/state":
                if not self._authorized():
                    self._write_json(401, {"error": "Нужно подключиться заново"})
                    return
                self._write_json(200, controller.state())
                return
            if path == "/api/battery":
                if not self._authorized():
                    self._write_json(401, {"error": "Нужно подключиться заново"})
                    return
                # Reads cached values only; never runs vcgencmd or touches the ADC.
                self._write_json(
                    200, battery.snapshot() if battery else default_snapshot()
                )
                return
            self._write_json(404, {"error": "Страница не найдена"})

        def do_POST(self) -> None:
            path = urlparse(self.path).path
            try:
                data = self._read_json()
            except (ValueError, UnicodeDecodeError, json.JSONDecodeError) as exc:
                self._write_json(400, {"error": "Некорректный запрос: " + str(exc)})
                return

            if path == "/api/auth":
                supplied = str(data.get("pin", ""))
                # Bytes: compare_digest raises TypeError on non-ASCII str.
                if not hmac.compare_digest(
                    supplied.encode("utf-8"), pin.encode("utf-8")
                ):
                    self._write_json(403, {"error": "Неверный код доступа"})
                    return
                token = secrets.token_urlsafe(24)
                with token_lock:
                    valid_tokens.add(token)
                self._write_json(200, {"token": token})
                return

            if not self._authorized():
                self._write_json(401, {"error": "Нужно подключиться заново"})
                return

            try:
                if path == "/api/drive":
                    left_dir = float(data.get("left", 0))
                    right_dir = float(data.get("right", 0))
                    drive_speed = float(data.get("speed", controller.speed_setting))
                    with seq_lock:
                        if self._claim_seq(data):
                            accepted, result = controller.set_drive(
                                left_dir, right_dir, drive_speed
                            )
                        else:
                            # Late command: a newer motion or stop was handled.
                            accepted, result = True, controller.state()
                    if accepted:
                        self._write_json(200, result)
                    else:
                        self._write_json(
                            409, {"error": result["message"], "state": result}
                        )
                    return
                if path == "/api/stop":
                    with seq_lock:
                        self._claim_seq(data, is_stop=True)
                        result = controller.stop()
                    self._write_json(200, result)
                    return
                if path == "/api/drive/trim":
                    left = (
                        _parse_trim_number(data["left_trim"], "left_trim")
                        if "left_trim" in data
                        else None
                    )
                    right = (
                        _parse_trim_number(data["right_trim"], "right_trim")
                        if "right_trim" in data
                        else None
                    )
                    steering_delta = (
                        _parse_trim_number(data["steering_delta"], "steering_delta")
                        if "steering_delta" in data
                        else None
                    )
                    motor_trims: dict[str, float] | None = None
                    if "motor_trims" in data:
                        raw_trims = data["motor_trims"]
                        if not isinstance(raw_trims, dict):
                            raise ValueError("motor_trims должен быть словарём")
                        motor_trims = {}
                        for name, value in raw_trims.items():
                            if (
                                not isinstance(name, str)
                                or isinstance(value, bool)
                                or not isinstance(value, (int, float))
                            ):
                                raise ValueError(  # noqa: TRY004
                                    f"motor_trims[{name!r}] должен быть числом"
                                )
                            motor_trims[name] = float(value)
                    motor_invert: dict[str, bool] | None = None
                    if "motor_invert" in data:
                        raw_invert = data["motor_invert"]
                        if not isinstance(raw_invert, dict):
                            raise ValueError("motor_invert должен быть словарём")
                        motor_invert = {}
                        for name, flag in raw_invert.items():
                            if not isinstance(name, str) or not isinstance(flag, bool):
                                raise ValueError(  # noqa: TRY004
                                    f"motor_invert[{name!r}] должен быть bool"
                                )
                            motor_invert[name] = flag
                    result = controller.set_trim(
                        left=left,
                        right=right,
                        steering_delta=steering_delta,
                        motor_trims=motor_trims,
                        motor_invert=motor_invert,
                        reset=data.get("reset") is True,
                        save=data.get("save") is True,
                    )
                    self._write_json(200, result)
                    return
                if path == "/api/motors/test":
                    motor = data.get("motor")
                    if not isinstance(motor, str):
                        raise ValueError("motor должен быть строкой")
                    raw_dir = data.get("direction", 1.0)
                    if isinstance(raw_dir, bool):
                        raise ValueError("direction должен быть числом")
                    direction = float(raw_dir)
                    if "speed" in data and data["speed"] is not None:
                        if isinstance(data["speed"], bool):
                            raise ValueError("speed должен быть числом")
                        speed: float | None = float(data["speed"])
                    else:
                        speed = None
                    with seq_lock:
                        if self._claim_seq(data):
                            accepted, result = controller.set_motor_test(
                                motor, direction=direction, speed=speed
                            )
                        else:
                            # Late command: a newer motion or stop was handled.
                            accepted, result = True, controller.state()
                    if accepted:
                        self._write_json(200, result)
                    else:
                        self._write_json(
                            409, {"error": result["message"], "state": result}
                        )
                    return
                if path == "/api/servo":
                    if "scan" in data:
                        result = controller.set_servo(scan=bool(data["scan"]))
                    else:
                        result = controller.set_servo(
                            angle=float(data.get("angle", SERVO_CENTER_DEG))
                        )
                    self._write_json(200, result)
                    return
                if path == "/api/servo/trim":
                    if data.get("save"):
                        result = controller.trim_servo(save=True)
                    else:
                        result = controller.trim_servo(
                            delta_deg=float(data.get("delta_deg", 0))
                        )
                    self._write_json(200, result)
                    return
                self._write_json(404, {"error": "Команда не найдена"})
            except (TypeError, ValueError) as exc:
                self._write_json(400, {"error": "Некорректные параметры: " + str(exc)})
            except Exception as exc:
                LOG.exception("Ошибка команды")
                controller.stop("Ошибка команды — остановлена")
                self._write_json(500, {"error": str(exc)})

    return Handler
