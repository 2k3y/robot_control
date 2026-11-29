#!/usr/bin/env python3
"""Interactive straight-line calibration of the drive trims (run on the Pi).

    sudo python3 calibrate_drive.py [--pwm 30] [--seconds 3]

Stop the main program (robot_control.py) first: GPIO pins cannot have two owners.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from collections.abc import Mapping
from typing import Any

from calibration import CALIBRATION_PATH
from config import (
    DEFAULT_SPEED_PWM,
    MAX_PWM_LIMIT,
    MAX_PWM_MIN,
    MOTOR_LABELS,
    MOTORS,
    TRIM_MAX,
    TRIM_MIN,
)
from controller import load_drive_calibration, save_drive_calibration
from hardware import RaspberryPiBackend, clamp

RAMP_SECONDS = 0.5  # linear ramp-up and ramp-down time, seconds
RAMP_STEP_SECONDS = 0.02  # time between ramp updates, seconds
SIDE_CHECK_SECONDS = 1.0  # duration of the one-side-at-a-time check, seconds
TRIM_CORRECTION = 0.02  # trim change after an "l" or "r" answer
WHEEL_CHECK_ORDER: tuple[str, ...] = ("M2", "M1", "M3", "M4")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Калибровка прямолинейности")
    parser.add_argument(
        "--pwm",
        type=float,
        default=DEFAULT_SPEED_PWM,
        help="мощность ШИМ, %% (по умолчанию %(default)s)",
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=3.0,
        help="длительность одного заезда, с (по умолчанию %(default)s)",
    )
    args = parser.parse_args()
    if not math.isfinite(args.pwm) or not math.isfinite(args.seconds):
        parser.error("--pwm и --seconds должны быть конечными числами")
    args.pwm = clamp(args.pwm, MAX_PWM_MIN, MAX_PWM_LIMIT)
    args.seconds = clamp(args.seconds, 0.5, 10.0)
    return args


def ask(prompt: str) -> str:
    return input(prompt).strip().lower()


def compute_motor_targets(
    pwm: float,
    left_trim: float,
    right_trim: float,
    motor_trims: Mapping[str, float] | None = None,
    motor_invert: Mapping[str, bool] | None = None,
) -> dict[str, float]:
    """Compute per-motor PWM targets with side trims, motor trims and inversion."""
    targets: dict[str, float] = {}
    for motor in MOTORS:
        name = str(motor["name"])
        side_trim = left_trim if motor["side"] == "left" else right_trim
        trim = motor_trims.get(name, 1.0) if motor_trims else 1.0
        sign = -1.0 if (motor_invert and motor_invert.get(name, False)) else 1.0
        targets[name] = clamp(pwm * side_trim * trim, 0.0, MAX_PWM_LIMIT) * sign
    return targets


def ramp_motors(
    backend: Any, targets: Mapping[str, float], seconds: float, up: bool
) -> None:
    steps = max(1, int(seconds / RAMP_STEP_SECONDS))
    for i in range(1, steps + 1):
        k = i / steps
        k = k if up else 1.0 - k
        backend.set_motors({name: duty * k for name, duty in targets.items()})
        time.sleep(RAMP_STEP_SECONDS)


def run_straight(
    backend: Any,
    pwm: float,
    seconds: float,
    left_trim: float,
    right_trim: float,
    motor_trims: Mapping[str, float] | None = None,
    motor_invert: Mapping[str, bool] | None = None,
) -> None:
    targets = compute_motor_targets(
        pwm, left_trim, right_trim, motor_trims=motor_trims, motor_invert=motor_invert
    )
    try:
        ramp_motors(backend, targets, RAMP_SECONDS, up=True)
        cruise = max(0.0, seconds - 2 * RAMP_SECONDS)
        backend.set_motors(targets)
        time.sleep(cruise)
        ramp_motors(backend, targets, RAMP_SECONDS, up=False)
    finally:
        backend.set_wheels(0.0, 0.0)


def wheel_check(
    backend: Any,
    pwm: float,
    motor_trims: Mapping[str, float],
    motor_invert: dict[str, bool],
) -> None:
    """Check each wheel individually and optionally invert backward wheels."""
    print("\nПроверка отдельных колёс (M2, M1, M3, M4):")
    for name in WHEEL_CHECK_ORDER:
        label = MOTOR_LABELS.get(name, name)
        choice = ask(
            f"Enter — проверить {label} (или s — пропустить поштучную проверку): "
        )
        if choice == "s":
            break
        while True:
            trim = motor_trims.get(name, 1.0)
            sign = -1.0 if motor_invert.get(name, False) else 1.0
            duty = clamp(pwm * trim, 0.0, MAX_PWM_LIMIT) * sign
            try:
                backend.set_motors({name: duty})
                time.sleep(SIDE_CHECK_SECONDS)
            finally:
                backend.set_wheels(0.0, 0.0)
            ans = ask(
                f"{label}: крутится вперёд? "
                "(y = да, i = инвертировать и повторить, r = повторить, n = нет): "
            )
            if ans == "i":
                motor_invert[name] = not motor_invert.get(name, False)
                print(
                    f"Инверсия {name}: "
                    f"{'вкл' if motor_invert[name] else 'выкл'}."
                )
                continue
            if ans == "r":
                continue
            if ans == "n":
                print(
                    f"Если {label} не крутится или работает нестабильно, "
                    "запустите `sudo python3 diagnose_motors.py`."
                )
            break


def side_check(
    backend: Any,
    pwm: float,
    motor_trims: Mapping[str, float] | None = None,
    motor_invert: Mapping[str, bool] | None = None,
) -> None:
    print("\nПроверка бортов: каждый борт крутится вперёд по 1 секунде.")
    for side_label, side_key in (("ЛЕВЫЙ", "left"), ("ПРАВЫЙ", "right")):
        input(f"Enter — включить {side_label} борт... ")
        duties: dict[str, float] = {}
        for motor in MOTORS:
            name = str(motor["name"])
            if motor["side"] != side_key:
                duties[name] = 0.0
                continue
            trim = motor_trims.get(name, 1.0) if motor_trims else 1.0
            sign = -1.0 if (motor_invert and motor_invert.get(name, False)) else 1.0
            duties[name] = clamp(pwm * trim, 0.0, MAX_PWM_LIMIT) * sign
        try:
            backend.set_motors(duties)
            time.sleep(SIDE_CHECK_SECONDS)
        finally:
            backend.set_wheels(0.0, 0.0)
    answer = ask("Все четыре колеса крутились ВПЕРЁД? (y/n): ")
    if answer != "y":
        print(
            "Полярность можно инвертировать через `diagnose_motors.py` или "
            "проверить в config.py (MOTORS, forward). Калибровку лучше "
            "остановить (q), исправить и начать снова."
        )


def parse_trim(text: str) -> float | None:
    try:
        value = float(text.replace(",", "."))
    except ValueError:
        return None
    return value if math.isfinite(value) else None


def main() -> int:
    args = parse_args()
    print("Калибровка прямолинейности. Остановите основную программу")
    print("(robot_control.py) — иначе пины будут заняты ею.")
    print(f"Мощность {args.pwm:.0f}%, заезд {args.seconds:.1f} с.")
    print("Лучше поднять машинку, чтобы колёса крутились в воздухе, либо")
    print("поставить её на ровный свободный пол с запасом места впереди.")
    try:
        if ask("Колёса подняты или впереди чисто? (y/n): ") != "y":
            print("Отмена.")
            return 0
    except (EOFError, KeyboardInterrupt):
        print("\nОтмена.")
        return 0

    saved = load_drive_calibration()
    left_trim: float = saved["left_trim"]
    right_trim: float = saved["right_trim"]
    motor_trims: dict[str, float] = dict(saved["motor_trims"])
    motor_invert: dict[str, bool] = dict(saved["motor_invert"])
    exit_code = 0
    backend: RaspberryPiBackend | None = None
    try:
        try:
            backend = RaspberryPiBackend(MAX_PWM_LIMIT)
        except (RuntimeError, OSError, ImportError) as exc:
            print(f"Не удалось открыть GPIO: {exc}")
            print("Запускайте на Raspberry Pi через sudo, с установленным RPi.GPIO.")
            return 1
        wheel_check(backend, args.pwm, motor_trims, motor_invert)
        side_check(backend, args.pwm, motor_trims=motor_trims, motor_invert=motor_invert)
        while True:
            print(f"\nПодстройка: левый {left_trim:.2f}, правый {right_trim:.2f}")
            input("Enter — заезд прямо вперёд... ")
            run_straight(
                backend,
                args.pwm,
                args.seconds,
                left_trim,
                right_trim,
                motor_trims=motor_trims,
                motor_invert=motor_invert,
            )
            answer = ask(
                "Куда уводит? l = влево, r = вправо, s = прямо, q = выход "
                "(или число, напр. 0.95): "
            )
            if answer == "q":
                print("Выход без сохранения.")
                break
            if answer == "r":
                left_trim = round(
                    clamp(left_trim - TRIM_CORRECTION, TRIM_MIN, TRIM_MAX), 3
                )
            elif answer == "l":
                right_trim = round(
                    clamp(right_trim - TRIM_CORRECTION, TRIM_MIN, TRIM_MAX), 3
                )
            elif answer == "s":
                if ask("Сохранить подстройку в calibration.json? (y/n): ") == "y":
                    save_drive_calibration(
                        left_trim, right_trim, motor_trims, motor_invert
                    )
                    print(f"Сохранено: {CALIBRATION_PATH}")
                else:
                    print("Не сохранено.")
                break
            else:
                value = parse_trim(answer)
                if value is None:
                    print("Не понял ответ, повторяю заезд.")
                    continue
                which = ask("Для какого борта? l = левый, r = правый: ")
                value = round(clamp(value, TRIM_MIN, TRIM_MAX), 3)
                if which == "l":
                    left_trim = value
                elif which == "r":
                    right_trim = value
                else:
                    print("Не понял борт, значение не изменено.")
    except (EOFError, KeyboardInterrupt):
        print("\nПрервано, моторы остановлены.")
        exit_code = 130
    except OSError as exc:
        print(f"Ошибка записи calibration.json: {exc}")
        exit_code = 1
    finally:
        if backend is not None:
            try:
                backend.set_wheels(0.0, 0.0)
            finally:
                backend.close()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
