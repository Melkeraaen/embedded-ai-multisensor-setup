# Sjekker meldingene fra P4 og lagrer målinger og avviste meldinger i SQLite.

import argparse
import fcntl
import json
import math
import signal
import sqlite3
import tomllib
from datetime import datetime, timezone
from pathlib import Path

import paho.mqtt.client as mqtt

ROOT = Path(__file__).resolve().parents[1]
DATABASE = ROOT / "data" / "database" / "presence.sqlite3"
CLIENT_ID = "presence-pi-logger"
MQTT_TOPIC = "presence/#"

# Fastvaren bak alle målingene. Andre meldinger sjekkes bare på felles felt.
FIRMWARE_VERSION = "p4-mqtt-6"

# Kompakt JSON sparer plass for temperaturmatrisene.
COMPACT = {"ensure_ascii": False, "allow_nan": False, "separators": (",", ":")}

# Eldre rader har også value i payload_json. Visningen støtter begge lagringsmåtene.
FULL_VIEW = """CREATE VIEW IF NOT EXISTS messages_full AS
    SELECT rowid AS id, received_at_utc, topic, device_id, boot_id, seq,
           uptime_ms, measured_at_utc, sensor_id, value_json, unit,
           CASE WHEN json_type(payload_json, '$.value') IS NULL
                     AND value_json IS NOT NULL
                THEN json_set(payload_json, '$.value', json(value_json))
                ELSE payload_json
           END AS payload_json
    FROM messages"""


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def optional_int(value):
    return value is None or (type(value) is int and value >= 0)


def full_payload(payload_json, value_json):
    data = json.loads(payload_json)
    if "value" not in data and value_json is not None:
        data["value"] = json.loads(value_json)
    return data


def validate_window(data, *fields):
    start, end = data.get("window_start_ms"), data.get("window_end_ms")
    if type(start) is not int or type(end) is not int or not 0 <= start <= end:
        raise ValueError("Ugyldig tidsvindu")
    for field in fields:
        if data.get(field) is not None and type(data[field]) is not int:
            raise ValueError(f"Ugyldig {field}")


def validate_radar(data, value):
    config = data.get("config")
    if not isinstance(config, dict) or config.get("mode") != "speed":
        raise ValueError("Radar mangler konfigurasjon")

    if not isinstance(value, dict):
        raise ValueError("Radar må ha et verdiobjekt")

    frames = value.get("frames")
    with_target = value.get("frames_with_target")

    if (type(frames) is not int or type(with_target) is not int
            or not 0 <= with_target <= frames):
        raise ValueError("Ugyldig antall radarrammer")

    count = value.get("target_count")
    if not optional_int(count) or not optional_int(value.get("target_id")):
        raise ValueError("Ugyldig antall mål")

    if (count is None) != (frames == 0):
        raise ValueError("target_count må være null bare uten rammer")

    expected_presence = None if count is None else int(count > 0)
    if value.get("presence") != expected_presence:
        raise ValueError("presence stemmer ikke med target_count")

    distance = value.get("range_m")
    speed = value.get("speed_m_s")
    energy = value.get("energy")
    if count:
        if not finite_number(distance) or not finite_number(speed):
            raise ValueError("Ugyldig avstand eller fart")
        if not 0 <= distance <= 30:
            raise ValueError("Ugyldig avstand")
        if type(energy) is not int or energy < 0:
            raise ValueError("Ugyldig energi")
    elif any(x is not None for x in (distance, speed, energy)):
        raise ValueError("Måldata uten mål")

    raw = value.get("raw")
    if (frames == 0 and raw is not None) or (frames > 0 and not isinstance(raw, str)):
        raise ValueError("Ugyldig råramme")

    validate_window(data, "last_frame_ms")
    if (data.get("last_frame_ms") is None) != (frames == 0):
        raise ValueError("last_frame_ms må være null bare uten rammer")

    extremes = [value.get(f) for f in ("range_min_m", "range_max_m", "energy_max")]
    if not with_target:
        if any(x is not None for x in extremes):
            raise ValueError("Min/maks uten rammer med mål")
    elif (
        not all(finite_number(x) for x in extremes)
        or not 0 <= extremes[0] <= extremes[1] <= 30
    ):
        raise ValueError("Ugyldig radar-min/maks")


def validate_ld_targets(targets):
    # Oppløsningen kontrolleres sammen med resten av rammene.
    if not isinstance(targets, list) or len(targets) > 3:
        raise ValueError("Ugyldige LD2450-mål")
    fields = ("x_mm", "y_mm", "speed_cm_s")
    for target in targets:
        if not isinstance(target, dict):
            raise ValueError("Ugyldig LD2450-mål")
        for field in fields:
            if type(target.get(field)) is not int:
                raise ValueError(f"Ugyldig LD2450-felt: {field}")
        if not all(-32767 <= target[f] <= 32767 for f in fields):
            raise ValueError("Ugyldig LD2450-verdi")


def validate_ld_frames(data, value):
    validate_window(data, "first_frame_ms", "queue_dropped_total")
    frames = value.get("frame_targets")
    if not isinstance(frames, list) or len(frames) != value["frames"]:
        raise ValueError("Ugyldige LD2450-rammer")
    previous = None
    max_targets = 0
    for frame in frames:
        if (
            not isinstance(frame, list) or len(frame) != 2
            or type(frame[0]) is not int or frame[0] > 0
            or (previous is not None and frame[0] < previous)
            or not isinstance(frame[1], list) or len(frame[1]) > 3
        ):
            raise ValueError("Ugyldig LD2450-ramme")
        for target in frame[1]:
            if (
                not isinstance(target, list) or len(target) != 4
                or not all(type(x) is int for x in target)
                or not all(-32767 <= x <= 32767 for x in target[:3])
                or not 0 <= target[3] <= 65535
            ):
                raise ValueError("Ugyldig LD2450-mål i ramme")
        previous = frame[0]
        max_targets = max(max_targets, len(frame[1]))
    last = [
        [t["x_mm"], t["y_mm"], t["speed_cm_s"], t.get("resolution_mm")]
        for t in value["targets"]
    ]
    if frames[-1][0] != 0 or frames[-1][1] != last:
        raise ValueError("Siste LD2450-ramme stemmer ikke med targets")
    if max_targets != value["max_target_count"]:
        raise ValueError("max_target_count stemmer ikke med rammene")
    if data["uptime_ms"] + frames[0][0] != data.get("first_frame_ms"):
        raise ValueError("first_frame_ms stemmer ikke med rammene")


def validate_ld2450(data, value):
    if not isinstance(value, dict):
        raise ValueError("LD2450 må ha et verdiobjekt")
    if data.get("tracking_mode") not in ("multi", "single", None):
        raise ValueError("Ugyldig LD2450-sporingsmodus")
    targets = value.get("targets")
    for field in ("frames", "max_target_count", "target_count"):
        if type(value.get(field)) is not int:
            raise ValueError(f"Ugyldig LD2450-felt: {field}")
    if (value["frames"] < 1 or not isinstance(targets, list)
            or value["target_count"] != len(targets)):
        raise ValueError("Ugyldig antall LD2450-mål")
    if not value["target_count"] <= value["max_target_count"] <= 3:
        raise ValueError("Ugyldig LD2450-maksimum")
    validate_ld_targets(targets)
    validate_ld_frames(data, value)


def validate_matrix(data, value, sensor):
    # ToF kan bytte mellom 4x4 og 8x8. Termokameraet har fast størrelse.
    if sensor == "mlx01":
        rows, cols = 24, 32
    else:
        rows = cols = 4 if data.get("rows") == 4 else 8

    if data.get("rows") != rows or data.get("cols") != cols:
        raise ValueError("Feil matrisedimensjoner")

    if not isinstance(value, list) or len(value) != rows:
        raise ValueError("Feil antall rader")

    valid = 0
    for row in value:
        if not isinstance(row, list) or len(row) != cols:
            raise ValueError("Feil antall kolonner")

        for cell in row:
            if cell is None:
                continue
            if not finite_number(cell):
                raise ValueError("Ugyldig matriseverdi")
            if sensor == "tof01" and not 20 <= cell < 4000:
                raise ValueError("Ugyldig avstand")
            if sensor == "mlx01" and not -40 <= cell <= 300:
                raise ValueError("Ugyldig temperatur")
            valid += 1

    if data.get("valid_cells") != valid:
        raise ValueError("valid_cells stemmer ikke")

    if sensor == "tof01":
        # Ufiltrerte tall fra biblioteket. Gyldige celler er like.
        raw = data.get("raw_mm")
        if (
            not isinstance(raw, list) or len(raw) != rows
            or not all(isinstance(r, list) and len(r) == cols for r in raw)
            or not all(type(x) is int and 0 <= x <= 65535 for r in raw for x in r)
        ):
            raise ValueError("Ugyldig raw_mm")
        if any(
            cell is not None and cell != x
            for row, raw_row in zip(value, raw)
            for cell, x in zip(row, raw_row)
        ):
            raise ValueError("raw_mm stemmer ikke med value")


def validate_scd41(value):
    if not isinstance(value, dict):
        raise ValueError("SCD41 må ha et verdiobjekt")

    for field in ("co2_ppm", "temperature_C", "humidity_pct"):
        if not finite_number(value.get(field)):
            raise ValueError(f"Ugyldig {field}")

    if not 0 < value["co2_ppm"] <= 65535 or not 0 <= value["humidity_pct"] <= 100:
        raise ValueError("Ugyldig CO2 eller fuktighet")


def validate_sound(data, value):
    if not isinstance(value, dict):
        raise ValueError("Lydmåling må ha et verdiobjekt")

    for field in ("rms", "peak"):
        if not finite_number(value.get(field)) or value[field] < 0:
            raise ValueError(f"Ugyldig {field}")

    dbfs = value.get("dbfs")
    if dbfs is not None and not finite_number(dbfs):
        raise ValueError("Ugyldig dBFS")

    samples = value.get("samples")
    if type(samples) is not int or samples < 16000:
        raise ValueError("Ugyldig antall lydprøver")

    if value.get("sample_rate_hz") != 16000:
        raise ValueError("Feil lydsamplingsrate")

    validate_window(data, "window_index", "queue_dropped_total")


def validate(data, topic):
    if not isinstance(data, dict):
        raise ValueError("Meldingen må være et JSON-objekt")

    if not isinstance(data.get("device_id"), str) or not data["device_id"]:
        raise ValueError("device_id må være tekst")

    for field in ("boot_id", "seq", "uptime_ms"):
        if type(data.get(field)) is not int or not 0 <= data[field] < 2**63:
            raise ValueError(f"Ugyldig {field}")

    if data.get("firmware_version") != FIRMWARE_VERSION:
        return

    if data.get("uptime_ref") not in (
        "read", "read_start", "window_end", "last_frame_read", "status",
    ):
        raise ValueError("Ugyldig uptime_ref")

    sensor = data.get("sensor_id")

    units = {
        "pir01": "binary",
        "radar01": "target",   # C4001 i hastighetsmodus
        "scd01": "environment",
        "tof01": "mm",
        "mlx01": "degC",
        "sound01": "normalized",
        "ld2450": "targets",
    }

    if sensor not in units or data.get("unit") != units[sensor]:
        raise ValueError("Ukjent P4-sensor eller feil enhet")

    if topic != f"presence/sensors/{sensor}":
        raise ValueError("Topic stemmer ikke med sensor_id")

    value = data.get("value")

    if data.get("type") == "sensor_status":
        if value is not None or not isinstance(data.get("error"), str):
            raise ValueError("Ugyldig feilstatus")
        return

    if data.get("type") != "measurement":
        raise ValueError("Ukjent meldingstype")

    if sensor == "radar01":
        validate_radar(data, value)
    elif sensor == "ld2450":
        validate_ld2450(data, value)
    elif sensor == "pir01":
        if type(value) is not int or value not in (0, 1):
            raise ValueError("Binær måling må være 0 eller 1")
    elif sensor in ("tof01", "mlx01"):
        validate_matrix(data, value, sensor)
    elif sensor == "scd01":
        validate_scd41(value)
    else:
        validate_sound(data, value)


def open_database(path):
    path.parent.mkdir(parents=True, exist_ok=True)

    database = sqlite3.connect(path, timeout=10)
    database.execute("PRAGMA journal_mode=WAL")
    database.execute("PRAGMA synchronous=FULL")

    database.execute(
        """CREATE TABLE IF NOT EXISTS messages (
            received_at_utc TEXT NOT NULL,
            topic TEXT NOT NULL,
            device_id TEXT NOT NULL,
            boot_id INTEGER NOT NULL,
            seq INTEGER NOT NULL,
            uptime_ms INTEGER NOT NULL,
            measured_at_utc TEXT,
            sensor_id TEXT,
            value_json TEXT,
            unit TEXT,
            payload_json TEXT NOT NULL,
            UNIQUE(device_id, boot_id, seq)
        )"""
    )

    database.execute(
        """CREATE INDEX IF NOT EXISTS messages_device_sensor
           ON messages(device_id, sensor_id)"""
    )

    # Avviste meldinger kan forklare hull i seq.
    database.execute(
        """CREATE TABLE IF NOT EXISTS rejected_messages (
            received_at_utc TEXT NOT NULL,
            topic TEXT NOT NULL,
            error TEXT NOT NULL,
            payload_text TEXT
        )"""
    )

    database.execute(FULL_VIEW)

    database.commit()
    return database


def on_connect(client, database, flags, reason_code, properties):
    if reason_code.is_failure:
        raise RuntimeError(f"MQTT-tilkobling feilet: {reason_code}")

    result, _ = client.subscribe(MQTT_TOPIC, qos=1)

    if result != mqtt.MQTT_ERR_SUCCESS:
        raise RuntimeError("Kunne ikke abonnere")

    print(f"Koblet til MQTT. Lytter på {MQTT_TOPIC}", flush=True)


def store_message(database, topic, payload, received_at):
    try:
        data = json.loads(payload.decode("utf-8"))
        validate(data, topic)

        # Behold eksplisitt null i statusmeldinger. Store målinger lagres bare én gang.
        value = data.get("value")
        value_json = None
        stored = data
        if value is not None:
            value_json = json.dumps(value, **COMPACT)
            stored = data.copy()
            del stored["value"]
        payload_json = json.dumps(stored, **COMPACT)
    except (KeyError, ValueError, TypeError, OverflowError) as error:
        print(f"Avvist ugyldig melding: {error}", flush=True)
        with database:
            database.execute(
                """INSERT INTO rejected_messages
                   (received_at_utc, topic, error, payload_text)
                   VALUES (?, ?, ?, ?)""",
                (
                    received_at, topic, str(error),
                    payload.decode("utf-8", "replace"),
                ),
            )
        return None

    with database:
        result = database.execute(
            """INSERT INTO messages (
                received_at_utc, topic, device_id,
                boot_id, seq, uptime_ms,
                measured_at_utc, sensor_id,
                value_json, unit, payload_json
            ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
            ON CONFLICT(device_id, boot_id, seq) DO NOTHING""",
            (
                received_at,
                topic,
                data["device_id"],
                data["boot_id"],
                data["seq"],
                data["uptime_ms"],
                data.get("measured_at_utc"),
                data.get("sensor_id"),
                value_json,
                data.get("unit"),
                payload_json,
            ),
        )

    data["_inserted"] = result.rowcount == 1
    return data


def on_message(client, database, message):
    received_at = datetime.now(timezone.utc).isoformat(timespec="milliseconds")

    if message.retain:
        client.ack(message.mid, message.qos)
        return

    # Vent med å bekrefte mottak til SQLite har lagret meldingen.
    data = store_message(database, message.topic, message.payload, received_at)

    client.ack(message.mid, message.qos)

    if data is not None and data["_inserted"]:
        sensor = data.get("sensor_id", data["device_id"])
        print(f"Lagret {sensor}: seq={data['seq']} kl. {received_at}", flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--config",
        type=Path,
        default=ROOT / "runtime" / "config" / "p4-config.toml",
    )
    args = parser.parse_args()

    with args.config.open("rb") as file:
        config = tomllib.load(file)

    DATABASE.parent.mkdir(parents=True, exist_ok=True)
    lock_path = DATABASE.parent / "mqtt_logger.lock"

    with lock_path.open("w") as lock:
        # Bare én logger kan skrive til databasen om gangen
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit("En annen P4-logger kjører allerede.")

        database = open_database(DATABASE)

        # Behold økten så Mosquitto kan sende ubekreftede meldinger på nytt.
        client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2,
            client_id=CLIENT_ID,
            clean_session=False,
            userdata=database,
            manual_ack=True,
        )
        client.username_pw_set(config["mqtt_user"], config["mqtt_password"])
        client.on_connect = on_connect
        client.on_message = on_message
        client.reconnect_delay_set(min_delay=1, max_delay=30)

        signal.signal(signal.SIGTERM, lambda *_: client.disconnect())

        print(f"Loggfil: {DATABASE}", flush=True)

        try:
            client.connect_async(config["logger_host"], config["mqtt_port"], keepalive=60)
            client.loop_forever(retry_first_connection=True)

        except KeyboardInterrupt:
            print("Logger avsluttet.")

        finally:
            client.disconnect()
            database.close()


if __name__ == "__main__":
    main()
