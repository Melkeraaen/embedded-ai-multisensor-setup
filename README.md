# Presence detection in a room

Part of my specialization project in TTK4551 at NTNU.

The goal is to find low-energy sensors that can tell if people are in a room, and how many, without identifying anyone. An ESP32-P4 reads seven sensors and sends the data over MQTT to a Raspberry Pi 5, which stores it in SQLite. A USB camera with YOLOv8m on a Hailo-8 counts people once a second as the reference. No images or audio are saved.

## Hardware

- Raspberry Pi 5 with Pi OS 64-bit, a Hailo-8 and a USB camera
- ESP32-P4-WIFI6 (32 MB flash, chip revision before 3.0)
- Seven sensors wired to the P4:

| Sensor | Measures | Interface | P4 GPIO |
| --- | --- | --- | --- |
| HC-SR501 | PIR motion | Digital | 20 |
| C4001 | mmWave radar, one target | UART 9600 | RX 23, TX 26 |
| HLK-LD2450 | mmWave radar, up to three targets | UART 256000 | RX 22, TX 21 |
| MLX90640 | Thermal image, 24 × 32 | I²C 400 kHz | SDA 4, SCL 5 |
| VL53L7CX | ToF, 4 × 4 zones | I²C 100 kHz | SDA 2, SCL 3 |
| SCD41 | CO2, temperature, humidity | I²C 100 kHz | SDA 2, SCL 3 |
| INMP441 | Sound level | I²S 16 kHz | SCK 27, WS 32, SD 33, L/R to GND |

RX/TX are seen from the P4. The ToF and MLX90640 both use address `0x33`, so they are on separate I²C buses.

## Setup on the Pi

1. Turn on a Wi-Fi hotspot called `PresenceLab` at `10.42.0.1`.
2. Install the packages and the YOLO model:

```bash
sudo apt install git curl python3-venv mosquitto mosquitto-clients hailo-all python3-picamera2
bash p4.sh setup
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r requirements-camera.txt
mkdir -p runtime/hailo-models
curl -fL https://hailo-model-zoo.s3.eu-west-2.amazonaws.com/ModelZoo/Compiled/v2.17.0/hailo8/yolov8m.hef -o runtime/hailo-models/yolov8m_h8.hef
```

3. Create the MQTT user `presence`:

```bash
sudo touch /etc/mosquitto/presence-passwd
sudo mosquitto_passwd /etc/mosquitto/presence-passwd presence
sudo chown root:mosquitto /etc/mosquitto/presence-passwd
sudo chmod 640 /etc/mosquitto/presence-passwd
sudo cp config/mosquitto-presence.conf /etc/mosquitto/conf.d/presence.conf
sudo systemctl restart mosquitto
```

4. Flash the P4 and start logging. `configure` asks for the MQTT password from step 3.

```bash
bash p4.sh configure
bash p4.sh broker
bash p4.sh compile
bash p4.sh upload
bash p4.sh start
```

5. Wait at least 65 s for the PIR, then run `bash p4.sh check`. `bash p4.sh logs` shows the log and `bash p4.sh stop` stops it.

## Report figures

`analysis/report_figures.ipynb` makes the figures and tables in chapter 6 of the report. The data isn't in the repo. Put the database copy from 22 November 2026 at `data/database/presence-kopi-2026-11-22.sqlite3`, or set `PRESENCE_DB` to its path.

```bash
python3 -m venv .venv-analysis
.venv-analysis/bin/python -m pip install -r requirements-analysis.txt
.venv-analysis/bin/python -m IPython analysis/report_figures.ipynb
```

Set `REBUILD = True` in the notebook if you switch databases.

## Repository layout

| Path | Contents |
| --- | --- |
| `firmware/` | Arduino code for the ESP32-P4 |
| `logger/` | Checks the MQTT messages and writes them to SQLite |
| `camera/` | People counting with YOLOv8m |
| `config/` | Mosquitto config and example local settings |
| `analysis/` | Notebook for the report figures |
| `tests/` | Unit tests |
| `p4.sh` | Builds, flashes and starts/stops everything |
