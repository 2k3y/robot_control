"""Per-wheel motor diagnostics and polarity/friction helper (run on the Pi).

    sudo python3 diagnose_motors.py [--pwm 30] [--seconds 1.2]

Stop robot_control.py first: GPIO pins cannot have two owners.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from typing import Any

from calibration import CALIBRATION_PATH
from config import (
    DEFAULT_SPEED_PWM,
    MAX_PWM_LIMIT,
    MAX_PWM_MIN,
    MOTOR_LABELS,
    MOTOR_TRIM_MAX,
    MOTOR_TRIM_MIN,
    MOTORS,
)
from controller import load_drive_calibration, save_drive_calibration
from hardware import RaspberryPiBackend, clamp
from robot_control import print_driver_status

DIAG_ORDER: tuple[str, ...] = ("M2", "M1", "M3", "M4")
RETRY_PWM = 45.0
FRICTION_TRIM_DEFAULT = 1.15
_MOTORS_BY_NAME: dict[str, dict[str, Any]] = {str(m["name"]): m for m in MOTORS}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Поканальная диагностика моторов M1–M4"
    )
    parser.add_argument(
        "--pwm",
        type=float,
        default=DEFAULT_SPEED_PWM,
        help="начальная мощность ШИМ, %% (по умолчанию %(default)s)",
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=1.2,
        help="длительность теста одного колеса, с (по умолчанию %(default)s)",
    )
    args = parser.parse_args()
    if not math.isfinite(args.pwm) or not math.isfinite(args.seconds):
        parser.error("--pwm и --seconds должны быть конечными числами")
    args.pwm = clamp(args.pwm, MAX_PWM_MIN, MAX_PWM_LIMIT)
    args.seconds = clamp(args.seconds, 0.3, 5.0)
    return args


def ask(prompt: str) -> str:
    return input(prompt).strip().lower()


def spin_wheel(
    backend: Any,
    motor: str,
    pwm: float,
    seconds: float,
    inverted: bool,
) -> None:
    """Spin one motor for ``seconds`` accounting for software inversion."""
    duty = -abs(pwm) if inverted else abs(pwm)
    try:
        backend.set_motors({motor: duty})
        time.sleep(seconds)
    finally:
        backend.set_wheels(0.0, 0.0)


def print_failure_checklist(motor: str) -> None:
    """Print hardware troubleshooting checklist tailored to the failing motor."""
    info = _MOTORS_BY_NAME[motor]
    label = MOTOR_LABELS.get(motor, motor)
    print(f"\nЧек-лист диагностики для {label}:")
    print(
        f"  Пины канала (BCM): PWM=GPIO {info['pwm']}, "
        f"IN1=GPIO {info['in1']}, IN2=GPIO {info['in2']}."
    )
    if motor == "M2":
        print(
            "  1. Конфликт GPIO 0 (ID_SD, контакт 27) и GPIO 20/21 "
            "(контакты 38/40):"
        )
        print("     добавьте в /boot/firmware/config.txt строки:")
        print("       force_eeprom_read=0")
        print("       disable_poe_fan=1")
        print(
            "     и отключите I2S/SPI1 на GPIO 20/21, если включены, затем "
            "перезагрузите Pi."
        )
        print(
            "  2. Если используется pigpio, запускайте демона с флагом "
            "`pigpiod -x -1` (разрешает GPIO 0/1)."
        )
        print(
            "  3. Проверьте посадку платы KS0223 на контактах 27, 38, 40 "
            "40-пиновой гребёнки Pi и контакты разъёма M2."
        )
        print(
            "  4. При ВЫКЛЮЧЕННОМ питании переставьте штекеры моторов M1 ↔ M2, "
            "чтобы проверить сам мотор."
        )
    elif motor == "M1":
        print(
            "  1. Конфликт GPIO 1 (ID_SC, контакт 28): добавьте "
            "force_eeprom_read=0 в /boot/firmware/config.txt."
        )
        print(
            "  2. При использовании pigpio запускайте `pigpiod -x -1` "
            "(разрешает GPIO 0/1)."
        )
        print(
            "  3. Проверьте контакты на гребёнке Pi и при ВЫКЛЮЧЕННОМ питании "
            "переставьте штекеры M1 ↔ M2 (или M3) для проверки мотора."
        )
    else:
        print(
            "  1. Проверьте контакты разъёма мотора и посадку платы KS0223 "
            "на гребёнке Pi."
        )
        print(
            f"  2. При ВЫКЛЮЧЕННОМ питании переставьте штекер {motor} с "
            "заведомо рабочим каналом (например, M1/M3), чтобы проверить мотор."
        )


def _prompt_friction_trim(motor: str, current_trim: float) -> float | None:
    answer = ask(
        f"Сохранить повышенный множитель для {motor} "
        f"(Enter = {FRICTION_TRIM_DEFAULT:.2f}, n = оставить {current_trim:.2f}, "
        f"или число {MOTOR_TRIM_MIN:.2f}..{MOTOR_TRIM_MAX:.2f}): "
    )
    if answer in ("", "y", "yes", "д", "да"):
        return FRICTION_TRIM_DEFAULT
    if answer in ("n", "no", "н", "нет"):
        return None
    try:
        val = float(answer.replace(",", "."))
    except ValueError:
        print("Не понял число, оставляю текущее значение.")
        return None
    if not math.isfinite(val):
        return None
    return round(clamp(val, MOTOR_TRIM_MIN, MOTOR_TRIM_MAX), 3)


def diagnose_wheel(
    backend: Any,
    motor: str,
    pwm: float,
    seconds: float,
    motor_trims: dict[str, float],
    motor_invert: dict[str, bool],
) -> tuple[bool, bool]:
    """Run interactive diagnostics for one motor.

    Returns ``(continue_diagnostics, changed)``.
    """
    label = MOTOR_LABELS.get(motor, motor)
    changed = False
    test_pwm = pwm
    retried_high = False

    while True:
        print(
            f"\nПроверка {label} — ШИМ {test_pwm:.0f}% на {seconds:.1f} с "
            f"(реверс={'вкл' if motor_invert[motor] else 'выкл'})..."
        )
        spin_wheel(backend, motor, test_pwm, seconds, motor_invert[motor])
        ans = ask(
            "Как крутится колесо? "
            "[f] вперёд, [b] назад, [n] не крутится, [r] повторить, [q] выход: "
        )
        if ans == "q":
            return False, changed
        if ans == "r":
            continue
        if ans == "f":
            if retried_high:
                print(
                    f"{label} стронулось на {test_pwm:.0f}%, но не крутилось на "
                    f"{pwm:.0f}% — вероятно повышенное трение покоя редуктора."
                )
                updated = _prompt_friction_trim(motor, motor_trims[motor])
                if updated is not None:
                    motor_trims[motor] = updated
                    changed = True
                    print(f"Установлен множитель {motor}: {updated:.2f}")
            else:
                print(f"{label}: OK.")
            return True, changed
        if ans == "b":
            if (
                ask(
                    f"{label} крутится назад. Включить программный реверс "
                    "и перепроверить? (y/n): "
                )
                == "y"
            ):
                motor_invert[motor] = not motor_invert[motor]
                changed = True
                print(
                    f"Программный реверс для {motor}: "
                    f"{'вкл' if motor_invert[motor] else 'выкл'}."
                )
                continue
            return True, changed
        if ans == "n":
            if not retried_high and test_pwm < RETRY_PWM:
                print(
                    f"{label} не крутится на {test_pwm:.0f}%. Запускаю повторный "
                    f"тест на {RETRY_PWM:.0f}% ШИМ..."
                )
                test_pwm = min(RETRY_PWM, MAX_PWM_LIMIT)
                retried_high = True
                continue
            print_failure_checklist(motor)
            return True, changed
        print("Неизвестный ответ, выберите f / b / n / r / q.")


def main() -> int:
    args = parse_args()
    print("Поканальная диагностика моторов (M2, M1, M3, M4).")
    print("Остановите основную программу (robot_control.py) перед запуском.")
    print("ВНИМАНИЕ: поднимите машинку так, чтобы все колёса висели над столом.")
    try:
        if ask("Колёса подняты над столом? (y/n): ") != "y":
            print("Отмена.")
            return 0
    except (EOFError, KeyboardInterrupt):
        print("\nОтмена.")
        return 0

    cal = load_drive_calibration()
    left_trim: float = cal["left_trim"]
    right_trim: float = cal["right_trim"]
    motor_trims: dict[str, float] = dict(cal["motor_trims"])
    motor_invert: dict[str, bool] = dict(cal["motor_invert"])

    backend: RaspberryPiBackend | None = None
    exit_code = 0
    changed = False
    try:
        try:
            backend = RaspberryPiBackend(MAX_PWM_LIMIT)
        except (RuntimeError, OSError, ImportError) as exc:
            print(f"Не удалось открыть GPIO: {exc}")
            print("Запускайте на Raspberry Pi через sudo с установленным RPi.GPIO.")
            return 1

        print_driver_status(backend)

        for motor in DIAG_ORDER:
            input(f"\nEnter — проверить {MOTOR_LABELS.get(motor, motor)}... ")
            keep_going, wheel_changed = diagnose_wheel(
                backend,
                motor,
                args.pwm,
                args.seconds,
                motor_trims,
                motor_invert,
            )
            changed = changed or wheel_changed
            if not keep_going:
                break

        if changed:
            if ask("\nСохранить изменения в calibration.json? (y/n): ") == "y":
                save_drive_calibration(
                    left_trim, right_trim, motor_trims, motor_invert
                )
                print(f"Сохранено: {CALIBRATION_PATH}")
            else:
                print("Изменения не сохранены.")
        else:
            print("\nДиагностика завершена, изменений нет.")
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
