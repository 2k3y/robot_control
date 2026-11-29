#!/usr/bin/env python3
"""Wi-Fi dashboard and GPIO controller for the Keyestudio KS0223 Raspberry Pi car."""

from __future__ import annotations

import argparse
import logging
import platform
import secrets
import signal
import socket
from types import FrameType
from typing import Any

import config
from battery import BatteryMonitor
from config import (
    DEFAULT_HOST,
    DEFAULT_MAX_PWM,
    DEFAULT_PORT,
    MAX_PWM_LIMIT,
    MAX_PWM_MIN,
    PIN_LENGTH,
    SERVE_POLL_INTERVAL_SECONDS,
)
from controller import RobotController, load_servo_offset
from hardware import RaspberryPiBackend, SimulationBackend
from web import ControlHTTPServer, create_handler, load_index_html

LOG = logging.getLogger("robot_control")


def local_ip_hint() -> str:
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.connect(("192.0.2.1", 80))
            return sock.getsockname()[0]
        finally:
            sock.close()
    except OSError:
        return "IP-адрес-Raspberry-Pi"


def _raise_keyboard_interrupt(signum: int, frame: FrameType | None) -> None:
    """Turn SIGTERM/SIGHUP into the Ctrl+C shutdown path (motors off, GPIO freed)."""
    raise KeyboardInterrupt


def install_signal_handlers() -> None:
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)
    if hasattr(signal, "SIGHUP"):  # Windows has no SIGHUP
        signal.signal(signal.SIGHUP, _raise_keyboard_interrupt)


def ignore_shutdown_signals() -> None:
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    if hasattr(signal, "SIGHUP"):
        signal.signal(signal.SIGHUP, signal.SIG_IGN)


def print_driver_status(backend: Any) -> None:
    """Print servo/motor PWM driver selection and GPIO pin warnings."""
    if not getattr(backend, "is_hardware", False):
        return
    if backend.servo_driver == "pigpio":
        print("Серво: pigpio, импульс точный, без дрожания.")
    else:
        print(
            f"Серво: программный ШИМ ({backend.servo_driver_reason}), "
            "возможно подёргивание. Как включить pigpio: README."
        )
    if backend.motor_driver == "pigpio":
        print("Моторы: pigpio (DMA-ШИМ, без джиттера).")
    else:
        reason = (
            f" ({backend.motor_driver_reason})"
            if getattr(backend, "motor_driver_reason", "")
            else ""
        )
        print(f"Моторы: программный ШИМ RPi.GPIO{reason}.")
    for warning in getattr(backend, "gpio_warnings", ()):
        print(f"ВНИМАНИЕ GPIO: {warning}")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Wi-Fi пульт машинки Keyestudio KS0223"
    )
    parser.add_argument(
        "--host",
        default=DEFAULT_HOST,
        help="адрес сервера (по умолчанию доступен в локальной сети)",
    )
    parser.add_argument(
        "--port", type=int, default=DEFAULT_PORT, help="порт веб-пульта"
    )
    parser.add_argument(
        "--pin", default=None, help="код входа; по умолчанию создаётся случайный"
    )
    parser.add_argument(
        "--max-pwm",
        type=float,
        default=DEFAULT_MAX_PWM,
        help="ограничение PWM, 20–50%% (по умолчанию 50)",
    )
    parser.add_argument(
        "--simulate",
        action="store_true",
        help="запустить безопасный демо-режим без GPIO",
    )
    parser.add_argument(
        "--hardware",
        action="store_true",
        help="обязательно подключить GPIO; ошибка вместо демо-режима",
    )
    parser.add_argument(
        "--no-ultrasonic", action="store_true", help="не читать HC-SR04"
    )
    args = parser.parse_args()

    if not MAX_PWM_MIN <= args.max_pwm <= MAX_PWM_LIMIT:
        parser.error("--max-pwm должен быть в диапазоне 20..50")
    if args.simulate and args.hardware:
        parser.error("Нельзя одновременно указать --simulate и --hardware")
    if not 1 <= args.port <= 65535:
        parser.error("--port должен быть в диапазоне 1..65535")
    if config.BATTERY_ADC not in (None, "ads1115"):
        parser.error('BATTERY_ADC в config.py: допустимо None или "ads1115"')
    if config.BATTERY_DIVIDER_RATIO <= 0:
        parser.error("BATTERY_DIVIDER_RATIO в config.py должен быть больше 0")
    if not (config.BATTERY_CRITICAL_V < config.BATTERY_LOW_V < config.BATTERY_FULL_V):
        parser.error(
            "В config.py напряжения батареи должны идти по порядку: "
            "BATTERY_CRITICAL_V < BATTERY_LOW_V < BATTERY_FULL_V"
        )
    if not (config.SERVO_MAX_SPEED_DEG_S > 0 and config.SERVO_UPDATE_SECONDS > 0):
        parser.error(
            "SERVO_MAX_SPEED_DEG_S и SERVO_UPDATE_SECONDS в config.py должны быть больше 0"
        )
    if config.SERVO_MAX_STEP_SECONDS < config.SERVO_UPDATE_SECONDS:
        parser.error(
            "SERVO_MAX_STEP_SECONDS в config.py должен быть не меньше SERVO_UPDATE_SECONDS"
        )
    if config.SERVO_PWM_STOP_WAIT_SECONDS < 0:
        parser.error("SERVO_PWM_STOP_WAIT_SECONDS в config.py не может быть меньше 0")

    logging.basicConfig(
        level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s"
    )
    # token_urlsafe(6) yields 8 characters; "-" and "_" are replaced for readability.
    pin = (
        args.pin
        or secrets.token_urlsafe(6).replace("-", "A").replace("_", "B")[:PIN_LENGTH]
    )
    # Load the page before touching GPIO so a missing file cannot leave pins configured.
    index_html = load_index_html()

    # systemctl stop, kill and SSH hang-up must run the same cleanup as Ctrl+C.
    install_signal_handlers()
    # Start the servo at the saved centre so it does not jump after start-up.
    servo_offset = load_servo_offset()

    backend: SimulationBackend | RaspberryPiBackend | None = None
    battery: BatteryMonitor | None = None
    controller: RobotController | None = None
    server: ControlHTTPServer | None = None
    serving = False
    interrupted = False
    try:
        if args.simulate:
            backend = SimulationBackend()
            hardware_note = "ДЕМО-режим: GPIO и моторы не подключены."
        elif args.hardware:
            backend = RaspberryPiBackend(args.max_pwm, center_offset_deg=servo_offset)
            hardware_note = "Управление GPIO активно."
        elif platform.system() == "Linux":
            try:
                import RPi.GPIO  # noqa: F401

                backend = RaspberryPiBackend(
                    args.max_pwm, center_offset_deg=servo_offset
                )
                hardware_note = "Управление GPIO активно."
            except ImportError:
                backend = SimulationBackend()
                hardware_note = "RPi.GPIO не найден; запущен безопасный демо-режим."
        else:
            backend = SimulationBackend()
            hardware_note = "Это не Raspberry Pi; запущен безопасный демо-режим."

        battery = BatteryMonitor(backend.is_hardware)
        battery.start()
        controller = RobotController(
            backend, args.max_pwm, not args.no_ultrasonic, battery=battery
        )
        controller.start()
        server = ControlHTTPServer(
            (args.host, args.port),
            create_handler(controller, pin, index_html, battery),
        )

        address = local_ip_hint()
        print()
        print("Пульт машинки запущен.")
        print(
            "Откройте на телефоне/ноутбуке в той же Wi-Fi сети: "
            f"http://{address}:{args.port}/"
        )
        print(f"Код доступа: {pin}")
        print(hardware_note)
        print_driver_status(backend)
        print(f"Ограничение PWM: {args.max_pwm:.0f}% (допустимый диапазон 20–50%).")
        if backend.is_hardware and not args.no_ultrasonic:
            print("HC-SR04 включён. Убедитесь, что уровень ECHO не превышает 3,3 В.")
        adc_state = battery.snapshot()["adc"]
        if adc_state["enabled"]:
            print(f"Монитор батареи через АЦП ({config.BATTERY_ADC}) включён.")
        elif config.BATTERY_ADC and backend.is_hardware:
            print(f"ВНИМАНИЕ: АЦП батареи не запущен: {adc_state['error']}")
        print("Для завершения нажмите Ctrl+C; программа остановит моторы.")
        print()

        serving = True
        server.serve_forever(poll_interval=SERVE_POLL_INTERVAL_SECONDS)
    except KeyboardInterrupt:
        interrupted = True
        print("\nОстанавливаю моторы и закрываю GPIO...")
    finally:
        # A second Ctrl+C / SIGTERM / SIGHUP must not interrupt the cleanup below.
        ignore_shutdown_signals()
        # Every step runs even if an earlier one fails; GPIO is released once:
        # controller.close() closes the backend, otherwise the backend directly.
        if server is not None:
            # serve_forever() runs in this thread and has already returned here,
            # so shutdown() is not needed (it would block if serving never began).
            try:
                server.server_close()
            except Exception:
                LOG.exception("Error while closing the HTTP server")
        if battery is not None:
            try:
                battery.stop()
            except Exception:
                LOG.exception("Error while stopping the battery monitor")
        if controller is not None:
            controller.close()
        elif backend is not None:
            try:
                backend.close()
            except Exception:
                LOG.exception("Ошибка при отключении GPIO")
        if serving or interrupted:
            print("Остановлено.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
