# PayirBot Training

**Repository Name:** `payirbot-training`

**Description:** Transfer learning pipeline and TensorFlow Lite deployment for
plant disease classification focused on the PayirBot field inspection robot.

PayirBot Training is a plant disease classification repository that uses
MobileNetV2 transfer learning to train, evaluate, and deploy a crop inspection
model for the PayirBot autonomous field robot.

This repository contains data preparation, model training, evaluation,
TensorFlow Lite conversion, and a Streamlit dashboard used to simulate
on-robot inference and inspection history.

## Quick start

1. Create and activate a virtual environment

```bash
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip setuptools wheel
```

2. Install pinned dependencies

```bash
pip install -r requirements.txt
```

Alternatively, use the provided helper commands:

```bash
make venv
make install
```

If you are behind a proxy, use:

```bash
make install-proxy PROXY=http://<proxy-host>:<proxy-port>
```

If the proxy uses self-signed certificates, the Makefile already passes
`--trusted-host` for PyPI hosts.

If you want to ignore proxy environment variables and use a direct connection,
use:

```bash
make install-direct
```

If `make install-direct` still fails due to SSL certificate verification, try:

```bash
SSL_CERT_FILE="$(python3 -c 'import certifi; print(certifi.where())')" make install-direct
```

If your default Python installation does not have `certifi`, install it in a working environment or use a known CA bundle path. For example:

```bash
SSL_CERT_FILE=/Library/Frameworks/Python.framework/Versions/3.10/lib/python3.10/site-packages/certifi/cacert.pem make install-direct
```

If you need offline setup, create a wheelhouse from a machine with internet access:

```bash
python3 -m venv .wheelenv
. .wheelenv/bin/activate
python -m pip install --upgrade pip
python -m pip wheel -r requirements.txt -w wheelhouse
```

Then copy the `wheelhouse/` directory to the target machine and install from it:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install --no-index --find-links=wheelhouse -r requirements.txt
```

3. Download the dataset (Kaggle)

```bash
cd data/raw
kaggle datasets download -d vipoooool/new-plant-diseases-dataset
unzip new-plant-diseases-dataset.zip
cd ../..
```

4. Prepare processed data

```bash
python src/prepare_data.py
```

5. Train (two-stage transfer learning)

```bash
caffeinate -i python src/train.py
```

6. Evaluate (writes `results/class_metrics.json` used by the dashboard)

```bash
python src/evaluate.py
```

7. Convert to TensorFlow Lite

```bash
python src/convert_to_tflite.py
```

8. Run the Streamlit dashboard

```bash
streamlit run src/dashboard.py
```

The dashboard controls the robot through the C++ controller in `pi_controller/`
by default (`PAYIRBOT_ROBOT_BACKEND=controller`). Use
`PAYIRBOT_ROBOT_BACKEND=none` for inspection only. See
`pi_controller/README.md` ("Python dashboard integration") for the modes, the
controller socket and the ESP32 migration checklist, and `deploy/README.md`
for running the controller as a systemd service on the Raspberry Pi.

## Python robot (`src/robot.py`)

`robot.py` is the one program that drives the robot: motors (TB6612FNG), the
5-channel IR line sensor, both HC-SR04 sensors, the camera servo and the
webcam. The dashboard talks to it over a local socket.

Flow: **START** on the dashboard -> line following (the steering from the
hand-tested lgpio script: PD on the weighted IR position, brake-turns, held
sharp turns, timed search). A side ultrasonic reading <= 10 cm twice in a row
= a plant: the robot stops, turns the camera (left -90 deg / right +90 deg),
takes a photo, checks it (not dark, and enough leaf colour - a wall or a
hand is rejected without running the model; `src/leaf_check.py`), reuses the
past result if the same photo is already in the database, otherwise runs the
TFLite model and saves the result (shown on the dashboard), turns the camera
back and drives on by itself. If the line is not under the sensors after a
scan it turns toward where it last was; if the line is lost it waits and
carries on by itself as soon as the line is back under the sensors. Each plant is scanned once
(re-arm on a gap, or 3 s after the scan for touching pots). SCAN PLANT on the
dashboard asks the robot for a manual scan.

Safety: starts IDLE with STBY LOW; the dashboard must keep talking (stops
2 s after it goes quiet); STOP stops at once (falling back to the emergency
route on its own connection if the normal stop is not confirmed); a watchdog stops
the motors if the loop stalls; Ctrl+C / SIGTERM / SSH hang-up stop the motors
and release the GPIO. There is no front obstacle sensor.

On the Raspberry Pi (two terminals; stop any other script that uses the pins):

```bash
pip install -r requirements-pi.txt          # once, in the venv (pins numpy<2 for tflite-runtime)
python src/robot.py --hardware gpio --socket /tmp/payirbot-robot.sock
PAYIRBOT_CONTROLLER_SOCKET=/tmp/payirbot-robot.sock streamlit run src/robot_dashboard.py --server.port 8502
```

`src/robot_dashboard.py` is the robot page: START and STOP,
live line and ultrasonic status, the latest camera photo with its result,
a pop-up for each scan (plant inspected, not a plant, camera problem) and the
totals. It reads results from wherever robot.py saves them. The older `src/dashboard.py` still works (upload testing, old modes).

Without hardware (Mac or Pi, nothing moves): replace `--hardware gpio` with
`--hardware mock --simulate`.

IR sensor check: stop robot.py, then `python src/robot.py --ir-test` shows the
raw S1..S5 pin values live (nothing moves). If the black line reads 1, start
the robot with `--ir-black high` (the default `low` means black reads 0).
If all five sensors read black for more than 0.25 s (the robot was picked up,
so nothing reflects), the robot stops and waits for START.

The webcam is found by itself (the first `/dev/videoN` with N < 10 that gives a
picture; robot.py prints which one at start-up). To force one, add `--camera N`.
Scan pace (slow camera turn, pause before the photo, how long the result stays
on screen) is `servo_speed_deg_s`, `pause_before_photo_s` and `show_result_s`
in `RobotConfig` (`src/robot.py`).

Tuning lives in `src/line_follower.py` (speeds, KP/KD, turns),
`src/plant_trigger.py` (10 cm trigger, hits, re-arm) and `src/robot_hw.py`
(`LgpioConfig`: PWM, kick-start, motor polarity, IR polarity, servo pulses).

## Project layout

Key folders and files:
- `data/` — raw and processed datasets (processed created by `prepare_data.py`)
- `src/` — scripts (config, data pipeline, model, train/evaluate, dashboard)
- `models/` — model artifacts (ignored by default; use Releases or LFS)
- `results/` — evaluation outputs (confusion matrix, metrics)
- `dashboard_data/` — local SQLite DB and captured images (ignored)

## Notes
- Large files (datasets, model binaries, results) are excluded via `.gitignore`.
	If you want to version small result artifacts like `results/class_metrics.json`,
	whitelist them in `.gitignore` instead of committing whole folders.
- For macOS Apple Silicon, prefer `tensorflow-macos` + `tensorflow-metal`.
- If `pip install` fails due to network or proxy restrictions, configure
	`HTTPS_PROXY` / `HTTP_PROXY` or use a local wheel cache. The repository can
	also be prepared via `make venv` and `make install` once connectivity is fixed.
- If you are behind a proxy, run `make install-proxy PROXY=http://<proxy-host>:<proxy-port>`.
- For an offline install, generate a `wheelhouse/` directory from a connected
	machine and install using `--no-index --find-links=wheelhouse`.

## Developer workflow
- Use `make venv` to bootstrap a local Python environment.
- Use `make install` to install dependencies.
- Use `make wheelhouse` to generate offline wheel files in `wheelhouse/`.
- Use `make test` to run repository sanity checks and import tests.

## Contributing
- Create feature branches and keep commits small and focused.
- Use clear commit messages that describe intent, e.g. `feat: add dashboard UI` or
  `fix: resolve dataset path handling`.
- Open a pull request when ready and document your changes in the PR description.

## License
This repository is released under the MIT License. See `LICENSE` for details.

