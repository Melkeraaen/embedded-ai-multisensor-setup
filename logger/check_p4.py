# Sjekker innlogging hos Mosquitto eller de siste målingene og kameratellingene i SQLite.

import argparse
import sqlite3
import threading
import tomllib
from contextlib import closing
from datetime import datetime, timezone
from pathlib import Path

import paho.mqtt.client as mqtt

ROOT = Path(__file__).resolve().parents[1]
DATABASE = ROOT / "data" / "database" / "presence.sqlite3"
RECENT_ROWS = 100


def check_broker():
    path = ROOT / "runtime" / "config" / "p4-config.toml"

    with path.open("rb") as file:
        config = tomllib.load(file)

    done = threading.Event()
    login_failed = True

    client = mqtt.Client(
        mqtt.CallbackAPIVersion.VERSION2,
        client_id="presence-p4-broker-check",
    )
    client.username_pw_set(config["mqtt_user"], config["mqtt_password"])

    def connected(client, userdata, flags, reason, properties):
        nonlocal login_failed
        login_failed = reason.is_failure
        done.set()

    client.on_connect = connected
    client.connect(config["logger_host"], config["mqtt_port"], keepalive=10)
    client.loop_start()

    try:
        if not done.wait(10) or login_failed:
            raise SystemExit(
                "Broker-sjekk feilet. Kontroller Mosquitto og passord."
            )

        print("Mosquitto svarer og godtar innlogging på Pi-en.")
    finally:
        client.disconnect()
        client.loop_stop()


def age_seconds(timestamp):
    return (datetime.now(timezone.utc) - datetime.fromisoformat(timestamp)).total_seconds()


def check_data():
    from mqtt_logger import FIRMWARE_VERSION, full_payload, validate

    problems = []

    with closing(sqlite3.connect(
        DATABASE.as_uri() + "?mode=ro", uri=True
    )) as database:
        # +device_id får SQLite til å søke bakfra. Med indeksen tok søket over ti minutter.
        latest = database.execute(
            """SELECT boot_id FROM messages
               WHERE +device_id='esp01'
                 AND json_extract(
                     payload_json, '$.firmware_version'
                 ) = ?
               ORDER BY rowid DESC LIMIT 1""",
            (FIRMWARE_VERSION,),
        ).fetchone()

        if latest is None:
            raise SystemExit(
                "Ingen P4-data ennå. Se seriellmonitor og journal."
            )

        boot_id = latest[0]
        print(f"Nyeste P4-oppstart: boot_id={boot_id}")

        sensors = (
            "pir01", "radar01", "scd01",
            "tof01", "mlx01", "sound01", "ld2450",
        )

        for sensor in sensors:
            row = database.execute(
                """SELECT received_at_utc, topic, payload_json, value_json
                   FROM messages
                   WHERE device_id='esp01'
                     AND boot_id=? AND sensor_id=?
                   ORDER BY rowid DESC LIMIT 1""",
                (boot_id, sensor),
            ).fetchone()

            if row is None:
                problems.append(
                    f"{sensor}: ingen måling fra denne oppstarten"
                )
                continue

            received_at, topic, payload, value = row
            data = full_payload(payload, value)
            age = age_seconds(received_at)

            try:
                validate(data, topic)

                if data.get("type") != "measurement":
                    raise ValueError(data.get("error", "sensorfeil"))

                limit = 15 if sensor == "scd01" else 10

                if not -2 <= age <= limit:
                    raise ValueError(
                        f"gammel måling eller feil klokke: {age:.1f} s"
                    )

                if sensor in ("tof01", "mlx01") and not data["valid_cells"]:
                    raise ValueError("ingen gyldige celler")

                if sensor == "ld2450" and data.get("tracking_mode") != "multi":
                    raise ValueError("LD2450 står ikke i flermålsmodus")

                if (
                    sensor == "radar01"
                    and isinstance(data.get("value"), dict)
                    and not data["value"].get("frames")
                ):
                    raise ValueError("ingen radarrammer siste sekund")

            except ValueError as error:
                problems.append(f"{sensor}: {error}")
                continue

            # En oppstart kan ha flere millioner rader.
            count = database.execute(
                """SELECT COUNT(*) FROM (
                       SELECT boot_id, payload_json FROM messages
                       WHERE device_id='esp01' AND sensor_id=?
                       ORDER BY rowid DESC LIMIT ?
                   )
                   WHERE boot_id=?
                     AND json_extract(
                         payload_json, '$.type'
                     )='measurement'""",
                (sensor, RECENT_ROWS, boot_id),
            ).fetchone()[0]

            print(
                f"OK {sensor}: {count} målinger blant de siste"
                f" {RECENT_ROWS} | alder {age:.1f} s | seq={data['seq']}"
            )

            if count < 3:
                problems.append(f"{sensor}: trenger minst tre målinger")

        camera = database.execute(
            """SELECT received_at_utc, value_json FROM messages
               WHERE sensor_id='camera01'
               ORDER BY rowid DESC LIMIT 1"""
        ).fetchone()

        if camera is None:
            problems.append(
                "camera01: ingen persontelling."
                " Se journalctl -u presence-camera"
            )
        else:
            age = age_seconds(camera[0])

            if not -2 <= age <= 10:
                problems.append(f"camera01: gammel telling: {age:.1f} s")
            else:
                print(f"OK camera01: {camera[1]} personer | alder {age:.1f} s")

    if problems:
        for problem in problems:
            print("VENT / FEIL:", problem)
        raise SystemExit(1)

    print("Alle sju sensorer har ferske, gyldige data i samme database.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--broker", action="store_true")
    args = parser.parse_args()

    if args.broker:
        check_broker()
    else:
        check_data()
