"""Battery and power monitoring.

Two independent sources:

* ``ThrottledMonitor`` polls ``vcgencmd get_throttled`` (Pi undervoltage flags).
  This only watches the Pi's own 5 V rail, not the battery pack.
* ``AdcVoltageMonitor`` reads the pack voltage through an optional ADS1115 on I2C.
  It is off unless ``BATTERY_ADC == "ads1115"``.

Importing this module never needs the ADC library; ``smbus2`` is imported lazily
and only when the ADC is enabled. Nothing here may crash the robot: every
failure is logged and reported through ``BatteryMonitor.snapshot()``.
"""

from __future__ import annotations

import logging
import re
import subprocess
import threading
import time
from collections import deque
from collections.abc import Callable
from typing import Any

import config
from calibration import load_section
from config import (
    BATTERY_ADC_FULL_SCALE_V,
    BATTERY_AVERAGE_SAMPLES,
    BATTERY_CRITICAL_HOLD_SECONDS,
    BATTERY_CRITICAL_V,
    BATTERY_DIVIDER_RATIO,
    BATTERY_EMPTY_V,
    BATTERY_FULL_V,
    BATTERY_LOW_V,
    BATTERY_POLL_SECONDS,
    BATTERY_THROTTLED_POLL_SECONDS,
    BATTERY_VCGENCMD_TIMEOUT_SECONDS,
    WORKER_JOIN_TIMEOUT_SECONDS,
)

LOG = logging.getLogger("robot_control")

DEMO_REASON = "недоступно в демо-режиме"

# Bit numbers of the vcgencmd get_throttled value.
THROTTLED_BITS: dict[str, int] = {
    "undervoltage_now": 0,
    "freq_capped_now": 1,
    "throttled_now": 2,
    "soft_temp_limit_now": 3,
    "undervoltage_occurred": 16,
    "freq_capped_occurred": 17,
    "throttled_occurred": 18,
    "soft_temp_limit_occurred": 19,
}

_THROTTLED_RE = re.compile(r"^throttled\s*=\s*(0[xX][0-9a-fA-F]+)$")


# --- Pure functions ----------------------------------------------------------


def parse_vcgencmd_output(text: str) -> int | None:
    """Parse ``throttled=0x50005`` into an int; None for anything else."""
    try:
        match = _THROTTLED_RE.match(text.strip())
        return int(match.group(1), 16) if match else None
    except (AttributeError, ValueError):
        return None


def parse_throttled(value: int) -> dict[str, bool]:
    """Decode the get_throttled bit field into named flags."""
    return {name: bool(value >> bit & 1) for name, bit in THROTTLED_BITS.items()}


def voltage_to_percent(voltage: float, full: float, empty: float) -> float:
    """Linear charge estimate, clamped to 0..100."""
    if full <= empty:
        return 0.0
    return max(0.0, min(100.0, (voltage - empty) / (full - empty) * 100.0))


def battery_level(voltage: float, low: float, critical: float) -> str:
    """Return "ok", "low" or "critical" (critical when voltage <= critical)."""
    if voltage <= critical:
        return "critical"
    if voltage <= low:
        return "low"
    return "ok"


class MovingAverage:
    """Average of the last ``size`` values.

    Not thread-safe by itself: use it from one thread or guard it with a lock
    (``AdcVoltageMonitor`` guards it with its own lock).
    """

    def __init__(self, size: int):
        self._values: deque[float] = deque(maxlen=max(1, size))

    def add(self, value: float) -> float:
        self._values.append(value)
        return self.value()

    def value(self) -> float:
        return sum(self._values) / len(self._values) if self._values else 0.0

    def __len__(self) -> int:
        return len(self._values)


# --- ADC reader --------------------------------------------------------------


def make_ads1115_reader(
    bus_number: int,
    address: int,
    channel: int,
    full_scale_v: float = BATTERY_ADC_FULL_SCALE_V,
) -> Callable[[], float]:
    """Return a function that reads one single-shot ADS1115 sample in volts.

    The optional smbus2 library is imported here, lazily.
    """
    try:
        from smbus2 import SMBus  # type: ignore[import-not-found,unused-ignore]
    except ImportError as exc:
        raise RuntimeError(
            "Не установлена библиотека smbus2 для АЦП. "
            "Установите: sudo apt install python3-smbus2"
        ) from exc
    if not 0 <= channel <= 3:
        raise RuntimeError("BATTERY_ADC_CHANNEL должен быть от 0 до 3")

    # OS=1 (start), MUX=single-ended channel, PGA=+-4.096 V, single-shot,
    # 128 SPS, comparator disabled.
    config_word = 0x8000 | (0x4000 + channel * 0x1000) | 0x0200 | 0x0100 | 0x0080 | 0x03
    bus = SMBus(bus_number)

    def read_volts() -> float:
        bus.write_i2c_block_data(
            address, 0x01, [config_word >> 8 & 0xFF, config_word & 0xFF]
        )
        time.sleep(0.012)  # one conversion at 128 SPS takes about 8 ms
        high, low = bus.read_i2c_block_data(address, 0x00, 2)
        raw = (high << 8) | low
        if raw >= 0x8000:
            raw -= 0x10000
        return raw * full_scale_v / 32768.0

    return read_volts


# --- Monitors ----------------------------------------------------------------


class ThrottledMonitor:
    """Polls ``vcgencmd get_throttled`` in a daemon thread and caches the result."""

    def __init__(self, hardware: bool):
        self._hardware = hardware
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._last_key: tuple[bool, str] | None = None
        self._snapshot: dict[str, Any] = self._unavailable(
            DEMO_REASON if not hardware else "ещё не опрошено"
        )

    @staticmethod
    def _unavailable(reason: str) -> dict[str, Any]:
        return {"available": False, "reason": reason}

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._snapshot)

    def poll_once(self) -> None:
        """Run vcgencmd once and store the result. Never raises."""
        snapshot = self._query()
        if snapshot["available"]:
            key = (True, "undervoltage" if snapshot["undervoltage_now"] else "")
            if key[1] and key != self._last_key:
                LOG.warning("Pi reports undervoltage right now")
        else:
            key = (False, str(snapshot["reason"]))
            if key != self._last_key:
                LOG.warning(
                    "vcgencmd get_throttled unavailable: %s", snapshot["reason"]
                )
        self._last_key = key
        with self._lock:
            self._snapshot = snapshot

    def _query(self) -> dict[str, Any]:
        try:
            result = subprocess.run(
                ["vcgencmd", "get_throttled"],
                capture_output=True,
                text=True,
                timeout=BATTERY_VCGENCMD_TIMEOUT_SECONDS,
                check=False,
            )
        except FileNotFoundError:
            return self._unavailable("vcgencmd не найден")
        except subprocess.TimeoutExpired:
            return self._unavailable("vcgencmd не ответил вовремя")
        except Exception as exc:  # noqa: BLE001
            return self._unavailable("ошибка vcgencmd: " + str(exc))
        if result.returncode != 0:
            return self._unavailable(f"vcgencmd вернул код {result.returncode}")
        value = parse_vcgencmd_output(result.stdout)
        if value is None:
            return self._unavailable("не удалось разобрать ответ vcgencmd")
        return {"available": True, "reason": "", **parse_throttled(value)}

    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                self.poll_once()
            except Exception:
                LOG.exception("Throttled monitor error")
            self._stop.wait(BATTERY_THROTTLED_POLL_SECONDS)

    def start(self) -> None:
        if not self._hardware or self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._loop, name="battery-throttled", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=WORKER_JOIN_TIMEOUT_SECONDS)


class AdcVoltageMonitor:
    """Reads the pack voltage through an ADC in a daemon thread."""

    def __init__(
        self,
        reader: Callable[[], float],
        divider_ratio: float,
        clock: Callable[[], float] = time.monotonic,
    ):
        self._reader = reader
        self._ratio = divider_ratio
        self._clock = clock
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._average = MovingAverage(BATTERY_AVERAGE_SAMPLES)
        self._voltage: float | None = None
        self._error = ""
        self._critical_since: float | None = None
        # Once the stop condition was met it stays until restart: Li-ion rebounds
        # when unloaded, which would otherwise cause stop/go cycling.
        self._critical_latched = False

    def process_reading(self, adc_volts: float) -> None:
        """Convert one ADC reading to pack voltage and update the state."""
        with self._lock:
            voltage = self._average.add(adc_volts * self._ratio)
            self._voltage = voltage
            self._error = ""
            if voltage <= BATTERY_CRITICAL_V:
                if self._critical_since is None:
                    self._critical_since = self._clock()
            else:
                self._critical_since = None

    def _set_error(self, message: str) -> None:
        with self._lock:
            if message != self._error:
                LOG.error("Battery ADC error: %s", message)
            self._error = message
            self._voltage = None
            self._critical_since = None

    def read_once(self) -> bool:
        """Read the ADC once; return False (and remember the error) on failure."""
        try:
            self.process_reading(self._reader())
        except Exception as exc:  # noqa: BLE001
            self._set_error("ошибка чтения АЦП: " + str(exc))
            return False
        return True

    def is_critical(self) -> bool:
        with self._lock:
            if (
                self._critical_since is not None
                and self._clock() - self._critical_since
                >= BATTERY_CRITICAL_HOLD_SECONDS
            ):
                if not self._critical_latched:
                    LOG.warning("Battery critical: driving blocked until restart")
                self._critical_latched = True
            return self._critical_latched

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            voltage = self._voltage
            error = self._error
            latched = self._critical_latched
        if voltage is None:
            return {
                "enabled": True,
                "voltage_v": None,
                "percent": None,
                "level": "unknown",
                "error": error,
                "latched": latched,
            }
        return {
            "enabled": True,
            "voltage_v": round(voltage, 2),
            "percent": round(
                voltage_to_percent(voltage, BATTERY_FULL_V, BATTERY_EMPTY_V)
            ),
            "level": battery_level(voltage, BATTERY_LOW_V, BATTERY_CRITICAL_V),
            "error": error,
            "latched": latched,
        }

    def _loop(self) -> None:
        while not self._stop.wait(BATTERY_POLL_SECONDS):
            try:
                self.read_once()
            except Exception:
                LOG.exception("ADC monitor error")

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._loop, name="battery-adc", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=WORKER_JOIN_TIMEOUT_SECONDS)


class BatteryMonitor:
    """Facade over the power flags and the optional ADC voltage monitor."""

    def __init__(
        self,
        hardware: bool,
        adc_reader: Callable[[], float] | None = None,
    ):
        self._hardware = hardware
        self._adc_reader = adc_reader
        self._throttled = ThrottledMonitor(hardware)
        self._adc: AdcVoltageMonitor | None = None
        self._adc_error = ""
        if adc_reader is None and config.BATTERY_ADC is not None and not hardware:
            self._adc_error = DEMO_REASON

    def start(self) -> None:
        """Start the monitors. Never raises: failures end up in snapshot()."""
        if (
            self._adc_reader is None
            and config.BATTERY_ADC == "ads1115"
            and self._hardware
        ):
            try:
                self._adc_reader = make_ads1115_reader(
                    config.BATTERY_ADC_I2C_BUS,
                    config.BATTERY_ADC_I2C_ADDRESS,
                    config.BATTERY_ADC_CHANNEL,
                )
            except Exception as exc:  # noqa: BLE001
                self._adc_error = str(exc)
                LOG.error("Battery ADC init failed: %s", exc)
        if self._adc_reader is not None:
            ratio = load_section("battery", {"divider_ratio": BATTERY_DIVIDER_RATIO})[
                "divider_ratio"
            ]
            if ratio <= 0:
                LOG.warning(
                    "divider_ratio %s in calibration.json is not positive; using %s",
                    ratio,
                    BATTERY_DIVIDER_RATIO,
                )
                ratio = BATTERY_DIVIDER_RATIO
            adc = AdcVoltageMonitor(self._adc_reader, ratio)
            if adc.read_once():
                self._adc = adc
                adc.start()
            else:
                self._adc_error = adc.snapshot()["error"]
                LOG.error("Battery ADC first read failed: %s", self._adc_error)
        self._throttled.start()

    def stop(self) -> None:
        if self._adc is not None:
            self._adc.stop()
        self._throttled.stop()

    def is_critical(self) -> bool:
        return self._adc.is_critical() if self._adc is not None else False

    def snapshot(self) -> dict[str, Any]:
        if self._adc is not None:
            adc = self._adc.snapshot()
        else:
            adc = {
                "enabled": False,
                "voltage_v": None,
                "percent": None,
                "level": "unknown",
                "error": self._adc_error,
                "latched": False,
            }
        power = self._throttled.snapshot()
        for name in THROTTLED_BITS:
            power.setdefault(name, False)
        critical = self.is_critical()
        return {
            "adc": adc,
            "power": power,
            "warning": self._warning(adc, power, critical),
            "critical": critical,
            "server_time": time.time(),
        }

    @staticmethod
    def _warning(adc: dict[str, Any], power: dict[str, Any], critical: bool) -> str:
        if adc["level"] == "critical" or critical:
            return "Критический заряд батареи"
        if adc["level"] == "low":
            return "Низкий заряд батареи"
        if power.get("undervoltage_now"):
            return "Недонапряжение питания Pi"
        if power.get("undervoltage_occurred"):
            return "Было недонапряжение питания Pi"
        return ""


def default_snapshot() -> dict[str, Any]:
    """Snapshot used when no monitor exists (e.g. in tests)."""
    return {
        "adc": {
            "enabled": False,
            "voltage_v": None,
            "percent": None,
            "level": "unknown",
            "error": "",
            "latched": False,
        },
        "power": {"available": False, "reason": "монитор питания не запущен"}
        | {name: False for name in THROTTLED_BITS},
        "warning": "",
        "critical": False,
        "server_time": time.time(),
    }
