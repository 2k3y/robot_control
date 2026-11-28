"""Interactive servo centre calibration for the sensor servo (run on the Pi).

    sudo python3 calibrate_servo.py

Keys: + / - change the centre offset, s saves it to calibration.json, q quits.
"""

from __future__ import annotations

import sys
from typing import Any

from calibration import load_section, save_section
from config import (
    DEFAULT_MAX_PWM,
    SERVO_CENTER_DEG,
    SERVO_CENTER_OFFSET_DEG,
    SERVO_MAX_DEG,
    SERVO_MIN_DEG,
    SERVO_OFFSET_LIMIT_DEG,
    SERVO_TRIM_STEP_DEG,
)
from hardware import RaspberryPiBackend, clamp, servo_pulse_us

WARNING = """\
ВНИМАНИЕ: калибровка центра серво датчика.
Поднимите машинку, чтобы колёса не касались стола, и убедитесь, что датчик
может свободно поворачиваться. Моторы в этом режиме не включаются.

Серво ставится в «центр» (90°). Подстройте поправку так, чтобы датчик смотрел
строго вперёд.

  +   сдвинуть центр на +{step:g}°
  -   сдвинуть центр на -{step:g}°
  s   сохранить в calibration.json
  q   выйти (центр без сохранения не запоминается)
"""


def read_key() -> str:
    """Read one key: a single keypress on a TTY, a line otherwise."""
    if sys.platform != "win32" and sys.stdin.isatty():
        try:
            import termios
            import tty
        except ImportError:
            pass
        else:
            fd = sys.stdin.fileno()
            old = termios.tcgetattr(fd)
            try:
                tty.setcbreak(fd)
                return sys.stdin.read(1)
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, old)
    line = sys.stdin.readline()
    if not line:
        return "q"
    return line.strip()[:1]


def show(offset: float) -> None:
    applied = clamp(SERVO_CENTER_DEG + offset, SERVO_MIN_DEG, SERVO_MAX_DEG)
    pulse = servo_pulse_us(SERVO_CENTER_DEG, offset)
    print(f"поправка {offset:+.1f}°, угол {applied:.1f}°, импульс {pulse:.0f} мкс")


def run(backend: Any) -> None:
    offset = clamp(
        load_section("servo", {"center_offset_deg": SERVO_CENTER_OFFSET_DEG})[
            "center_offset_deg"
        ],
        -SERVO_OFFSET_LIMIT_DEG,
        SERVO_OFFSET_LIMIT_DEG,
    )
    backend.set_center_offset(offset)
    backend.set_servo(SERVO_CENTER_DEG)
    show(offset)
    while True:
        key = read_key()
        if key in ("+", "="):
            offset += SERVO_TRIM_STEP_DEG
        elif key in ("-", "_"):
            offset -= SERVO_TRIM_STEP_DEG
        elif key in ("s", "S"):
            try:
                save_section("servo", {"center_offset_deg": offset})
            except OSError as exc:
                print(f"Не удалось сохранить: {exc}")
            else:
                print(f"Сохранено: {offset:+.1f}°")
            continue
        elif key in ("q", "Q"):
            return
        else:
            continue
        offset = clamp(offset, -SERVO_OFFSET_LIMIT_DEG, SERVO_OFFSET_LIMIT_DEG)
        backend.set_center_offset(offset)
        backend.set_servo(SERVO_CENTER_DEG)
        show(offset)


def print_servo_status(backend: Any) -> None:
    """Print the active servo PWM driver in the same format as robot_control.py."""
    if backend.servo_driver == "pigpio":
        print("Серво: pigpio, импульс точный, без дрожания.")
    else:
        print(
            f"Серво: программный ШИМ ({backend.servo_driver_reason}), "
            "возможно подёргивание. Как включить pigpio: README."
        )


def main() -> int:
    print(WARNING.format(step=SERVO_TRIM_STEP_DEG))
    try:
        backend = RaspberryPiBackend(max_pwm=DEFAULT_MAX_PWM)
    except (RuntimeError, OSError) as exc:
        print(f"Не удалось запустить GPIO: {exc}")
        print("Запускайте на Raspberry Pi через sudo с установленным python3-rpi.gpio.")
        return 1
    try:
        print_servo_status(backend)
        run(backend)
    except KeyboardInterrupt:
        print()
    finally:
        backend.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
