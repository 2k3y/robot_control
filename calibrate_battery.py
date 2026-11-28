#!/usr/bin/env python3
"""Калибровка измерения напряжения батареи.

Запуск на Raspberry Pi:

    sudo python3 calibrate_battery.py

Скрипт не включает моторы. Без АЦП он просто показывает флаги питания Pi
(vcgencmd get_throttled). С АЦП он сверяет показания с мультиметром и после
подтверждения сохраняет делитель в calibration.json (раздел "battery").
"""

from __future__ import annotations

import subprocess
import sys
import time

import config
from battery import (
    THROTTLED_BITS,
    make_ads1115_reader,
    parse_throttled,
    parse_vcgencmd_output,
)
from calibration import load_section, save_section
from config import BATTERY_DIVIDER_RATIO, BATTERY_VCGENCMD_TIMEOUT_SECONDS

SAMPLES = 20  # ADC readings to average
SAMPLE_INTERVAL_SECONDS = 0.2  # pause between readings, seconds
MIN_ADC_VOLTS = 0.05  # below this the divider is most likely not connected, volts
MIN_BATTERY_V = 3.0  # accepted multimeter range, volts
MAX_BATTERY_V = 10.0
WARN_DIFF_PERCENT = 20.0  # warn if the new ratio is this far from the default, %

FLAG_TEXT = {
    "undervoltage_now": "недонапряжение прямо сейчас",
    "freq_capped_now": "частота процессора ограничена сейчас",
    "throttled_now": "процессор замедлен сейчас",
    "soft_temp_limit_now": "мягкий температурный предел сейчас",
    "undervoltage_occurred": "недонапряжение было с момента загрузки",
    "freq_capped_occurred": "частота ограничивалась с момента загрузки",
    "throttled_occurred": "процессор замедлялся с момента загрузки",
    "soft_temp_limit_occurred": "температурный предел был с момента загрузки",
}


def show_power_flags() -> None:
    """Read vcgencmd once and print the raw and decoded value."""
    print("Флаги питания Raspberry Pi (vcgencmd get_throttled):")
    try:
        result = subprocess.run(
            ["vcgencmd", "get_throttled"],
            capture_output=True,
            text=True,
            timeout=BATTERY_VCGENCMD_TIMEOUT_SECONDS,
            check=False,
        )
    except FileNotFoundError:
        print("  vcgencmd не найден (это не Raspberry Pi OS?).")
        return
    except subprocess.TimeoutExpired:
        print("  vcgencmd не ответил вовремя.")
        return
    raw = result.stdout.strip()
    print(f"  Ответ: {raw or '(пусто)'}")
    value = parse_vcgencmd_output(raw)
    if result.returncode != 0 or value is None:
        print("  Не удалось разобрать ответ.")
        return
    flags = parse_throttled(value)
    active = [FLAG_TEXT[name] for name in THROTTLED_BITS if flags[name]]
    if not active:
        print("  Всё в порядке: недонапряжения и ограничений нет.")
    for text in active:
        print(f"  - {text}")
    print("Это контроль только питания 5 В самой Pi, а не напряжения батареи.")


def ask_voltage() -> float | None:
    """Ask for the multimeter reading; None means cancelled."""
    while True:
        text = input(
            "Напряжение на клеммах батареи по мультиметру, В (пусто = отмена): "
        ).strip()
        if not text:
            return None
        try:
            value = float(text.replace(",", "."))
        except ValueError:
            print("Введите число, например 7,9.")
            continue
        if MIN_BATTERY_V <= value <= MAX_BATTERY_V:
            return value
        print(f"Ожидается значение от {MIN_BATTERY_V:g} до {MAX_BATTERY_V:g} В.")


def calibrate() -> int:
    if config.BATTERY_ADC != "ads1115":
        print("АЦП выключен (в config.py BATTERY_ADC = None).")
        show_power_flags()
        print("Как подключить АЦП: DOCS.md, раздел «Калибровка: батарея».")
        return 0
    try:
        reader = make_ads1115_reader(
            config.BATTERY_ADC_I2C_BUS,
            config.BATTERY_ADC_I2C_ADDRESS,
            config.BATTERY_ADC_CHANNEL,
        )
        reader()
    except Exception as exc:  # noqa: BLE001
        print(f"Не удалось запустить АЦП: {exc}")
        show_power_flags()
        print("Проверьте подключение: DOCS.md, раздел «Калибровка: батарея».")
        return 0

    print(f"Измеряю напряжение на входе АЦП ({SAMPLES} замеров)...")
    values: list[float] = []
    try:
        for _ in range(SAMPLES):
            values.append(reader())
            time.sleep(SAMPLE_INTERVAL_SECONDS)
    except Exception as exc:  # noqa: BLE001
        print(f"Ошибка чтения АЦП: {exc}")
        return 1
    average = sum(values) / len(values)
    print(f"Среднее на входе АЦП: {average:.4f} В")
    if average < MIN_ADC_VOLTS:
        print(
            "На входе АЦП почти ноль. Проверьте делитель, общую землю и "
            "включён ли выключатель батареи."
        )
        return 1

    old_ratio = load_section("battery", {"divider_ratio": BATTERY_DIVIDER_RATIO})[
        "divider_ratio"
    ]
    if old_ratio <= 0:
        # Same rule as battery.py: a non-positive stored ratio is ignored.
        print(
            f"ВНИМАНИЕ: divider_ratio {old_ratio:g} в calibration.json не больше 0, "
            f"использую {BATTERY_DIVIDER_RATIO:g}."
        )
        old_ratio = BATTERY_DIVIDER_RATIO
    print(f"Сейчас программа показывает: {average * old_ratio:.2f} В")
    measured = ask_voltage()
    if measured is None:
        print("Отменено, ничего не сохранено.")
        return 0

    new_ratio = measured / average
    diff = (new_ratio - old_ratio) / old_ratio * 100.0
    print(f"Старый коэффициент: {old_ratio:.4f}")
    print(f"Новый коэффициент:  {new_ratio:.4f} (разница {diff:+.1f}%)")
    default_diff = abs(new_ratio - BATTERY_DIVIDER_RATIO) / BATTERY_DIVIDER_RATIO * 100
    if default_diff > WARN_DIFF_PERCENT:
        print(
            f"ВНИМАНИЕ: коэффициент отличается от расчётного {BATTERY_DIVIDER_RATIO:g} "
            f"больше чем на {WARN_DIFF_PERCENT:g}%. Проверьте номиналы резисторов "
            "и значение мультиметра."
        )
    answer = input("Сохранить новый коэффициент в calibration.json? [y/N]: ")
    if answer.strip().lower() != "y":
        print("Ничего не сохранено.")
        return 0
    save_section("battery", {"divider_ratio": new_ratio})
    print("Сохранено. Перезапустите robot_control.py, чтобы применить.")
    return 0


def main() -> int:
    try:
        return calibrate()
    except (KeyboardInterrupt, EOFError):
        print("\nПрервано, ничего не сохранено.")
        return 0
    finally:
        print("Готово.")


if __name__ == "__main__":
    sys.exit(main())
