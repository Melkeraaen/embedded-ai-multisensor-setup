#!/usr/bin/env bash
# Bygger og laster opp fastvaren til ESP32-P4 og styrer tjenestene på Pi-en.
set -euo pipefail
cd "$(dirname "$0")"
ROOT=$PWD
CMD=${1:-}

ARDUINO_CONFIG=$ROOT/runtime/config/p4-arduino.yaml
BOARD='esp32:esp32:esp32p4:ChipVariant=prev3,FlashSize=32M,PSRAM=enabled,PartitionScheme=app5M_fat24M_32MB,CDCOnBoot=default,UploadSpeed=115200'
SKETCH=$ROOT/firmware/esp32_p4_presence
BUILD=$ROOT/runtime/build/esp32_p4_presence
LOGGER_PYTHON=$ROOT/runtime/logger-venv/bin/python
CAMERA_PYTHON=$ROOT/.venv/bin/python
ESP32_INDEX=https://espressif.github.io/arduino-esp32/package_esp32_index.json

arduino() {
  "${ARDUINO_CLI:-$ROOT/runtime/bin/arduino-cli}" --config-file "$ARDUINO_CONFIG" "$@"
}

fail() {
  echo "$*" >&2
  exit 1
}

# Velg automatisk bare når én port er tilkoblet.
find_port() {
  PORT=${1:-}
  if [[ -z $PORT ]]; then
    shopt -s nullglob
    local ports=(/dev/serial/by-id/*)
    [[ ${#ports[@]} -gt 0 ]] || ports=(/dev/ttyACM* /dev/ttyUSB*)
    case ${#ports[@]} in
      0) fail "Fant ingen USB-port. Koble P4 til med en USB-datakabel." ;;
      1) PORT=${ports[0]} ;;
      *) fail "Flere USB-porter: ${ports[*]}. Velg én: bash p4.sh $CMD <port>" ;;
    esac
  fi
  [[ -e $PORT ]] || fail "Finner ikke porten $PORT"
  echo "Bruker $PORT"
}

case $CMD in
  setup)
    mkdir -p runtime/config runtime/bin
    if [[ -z ${ARDUINO_CLI:-} && ! -x runtime/bin/arduino-cli ]]; then
      curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh |
        BINDIR=$ROOT/runtime/bin sh
    fi
    cat > "$ARDUINO_CONFIG" <<EOF
directories:
  data: "$ROOT/runtime/arduino/data"
  downloads: "$ROOT/runtime/arduino/downloads"
  user: "$ROOT/runtime/arduino/user"
EOF
    arduino core update-index --additional-urls "$ESP32_INDEX"
    arduino core install esp32:esp32@3.3.11 --additional-urls "$ESP32_INDEX"
    # Avhengighetene først, så de ikke byttes ut med nyere versjoner
    arduino lib install 'Adafruit BusIO@1.17.4' 'Sensirion Core@0.7.3'
    arduino lib install --no-deps 'Adafruit MLX90640@1.1.2' 'ArduinoMqttClient@0.1.8' \
      'DFRobot_C4001@1.0.0' 'Sensirion I2C SCD4x@1.1.0'
    # MatrixLidar finnes ikke i Arduino-indeksen.
    ARDUINO_LIBRARY_ENABLE_UNSAFE_INSTALL=true arduino lib install \
      --git-url https://github.com/DFRobot/DFRobot_MatrixLidar.git#V1.0.1

    python3 -m venv runtime/logger-venv
    runtime/logger-venv/bin/pip install -r requirements-logger.txt
    ;;

  configure)
    python3 logger/configure_p4.py
    ;;

  compile)
    # ToF i 4x4 (som i målingene) eller 8x8
    case ${2:-4x4} in
      4x4) TOF_SIZE=4 ;;
      8x8) TOF_SIZE=8 ;;
      *) fail "Ukjent ToF-modus: $2 (bruk 4x4 eller 8x8)" ;;
    esac
    [[ -f $ARDUINO_CONFIG ]] || fail "Kjør bash p4.sh setup først."
    [[ -f $SKETCH/secrets.h ]] || fail "Kjør bash p4.sh configure først."
    arduino compile --clean --fqbn "$BOARD" --build-path "$BUILD" \
      --build-property "compiler.cpp.extra_flags=-DTOF_SIZE=$TOF_SIZE" "$SKETCH"
    ;;

  upload)
    find_port "${2:-}"
    arduino upload --fqbn "$BOARD" --port "$PORT" --input-dir "$BUILD" "$SKETCH"
    ;;

  monitor)
    find_port "${2:-}"
    arduino monitor --port "$PORT" --config baudrate=115200
    ;;

  start)
    [[ -f runtime/config/p4-config.toml ]] || fail "Kjør bash p4.sh configure først."
    [[ -x $CAMERA_PYTHON ]] || fail "Mangler Python-miljøet til kameraet: $CAMERA_PYTHON (se README)"

    sudo tee /etc/systemd/system/presence-p4-logger.service > /dev/null <<EOF
[Unit]
Description=Presence ESP32-P4 MQTT SQLite logger
After=network-online.target mosquitto.service
Wants=network-online.target
Requires=mosquitto.service

[Service]
User=$(id -un)
WorkingDirectory=$ROOT
ExecStart="$LOGGER_PYTHON" "$ROOT/logger/mqtt_logger.py"
Restart=on-failure
RestartSec=5
UMask=0077
Environment=PYTHONUNBUFFERED=1

[Install]
WantedBy=multi-user.target
EOF

    # Kameraet trenger tabellen som loggeren oppretter.
    sudo tee /etc/systemd/system/presence-camera.service > /dev/null <<EOF
[Unit]
Description=Presence camera person count (YOLO)
After=presence-p4-logger.service
BindsTo=presence-p4-logger.service

[Service]
User=$(id -un)
WorkingDirectory=$ROOT
ExecStart="$CAMERA_PYTHON" "$ROOT/camera/auto_label.py"
Restart=on-failure
RestartSec=5
UMask=0077
Environment=PYTHONUNBUFFERED=1

[Install]
WantedBy=presence-p4-logger.service
EOF

    sudo systemctl daemon-reload
    sudo systemctl enable --now mosquitto
    sudo systemctl enable presence-p4-logger presence-camera
    sudo systemctl restart presence-p4-logger presence-camera
    sudo systemctl --no-pager status presence-p4-logger presence-camera
    ;;

  stop)
    sudo systemctl stop presence-camera presence-p4-logger
    ;;

  broker)
    "$LOGGER_PYTHON" logger/check_p4.py --broker
    ;;

  check)
    "$LOGGER_PYTHON" logger/check_p4.py
    ;;

  logs)
    journalctl -u presence-p4-logger -u presence-camera -n 30 -f
    ;;

  *)
    echo "Bruk: bash p4.sh {setup|configure|compile [4x4|8x8]|upload [PORT]|monitor [PORT]|start|stop|broker|check|logs}"
    exit 2
    ;;
esac
