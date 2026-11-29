# robot_control

Web control panel for a Keyestudio KS0223 4WD car on a Raspberry Pi 4B: four DC motors, an HC-SR04 ultrasonic sensor on a servo, optional ADS1115 battery ADC. Python 3.11+, standard library only (plus RPi.GPIO / pigpio on the Pi).

## Files

- `robot_control.py` — entry point: CLI args, backend choice, HTTP server, signal handling, shutdown.
- `config.py` — all pins, timings, limits and other numbers.
- `hardware.py` — `SimulationBackend` (no GPIO) and `RaspberryPiBackend` (RPi.GPIO motors/sensor, servo via pigpio or RPi.GPIO software PWM); `servo_pulse_us`, `clamp`.
- `controller.py` — `RobotController`: state under `self.lock`, background thread (command lease, drive ramp, sensor, battery stop) and `robot-servo` thread (smooth servo motion, scan, idle release on RPi.GPIO).
- `web.py` + `web/index.html` — HTTP server, JSON API (`/api/auth`, `/api/state`, `/api/drive`, `/api/stop`, `/api/motors/test`, `/api/servo`, ...), the panel page.
- `calibration.py` — `calibration.json` read/write (servo centre, drive trims, battery).
- `battery.py` — vcgencmd undervoltage flags and optional ADS1115 readings.
- `calibrate_*.py`, `diagnose_motors.py` — standalone calibration and per-wheel diagnostic scripts (run with the main program stopped).
- `README.md` — short user guide (Russian); `DOCS.md` — detailed docs; `CONNECTIONS.md` — wiring.

## Run

On the Pi (needs `python3-rpi.gpio`, optionally `pigpio` + `pigpiod` for the servo):

    sudo python3 robot_control.py --hardware

Simulation on any computer, no GPIO:

    python robot_control.py --simulate

## Tests

    pip install -r requirements-dev.txt
    python -m pytest

(The test suite and `requirements-dev.txt` arrive with the `feature/tests` branch.) Tests use `SimulationBackend` and mocks only; never real GPIO. Before finishing a change also run `ruff check .` and `ruff format .`.

## Rules

- Work in `feature/*` branches from `main`. `main` changes only through a Pull Request; never push or merge to `main` directly.
- Magic numbers live only in `config.py` (with a unit comment), never inline in other modules.
- Motors must stop on any error and when the command lease expires; never hold `controller.lock` while sleeping.
- Keep changes small. No extra comments, abstractions or dependencies beyond what the task needs.
- Code, identifiers and comments in English; user-facing text (panel, messages, README) in Russian.
