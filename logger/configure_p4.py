# Skriver nettverksinnstillingene til TOML på Pi-en og secrets.h for P4.

import getpass
import json
import os
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TARGET = ROOT / "runtime" / "config" / "p4-config.toml"


def private_write(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as file:
        # Eksisterende filer kan ha videre lesetilgang enn nye filer.
        os.fchmod(fd, 0o600)
        file.write(content)


def main():
    config = dict(
        wifi_name="PresenceLab",
        mqtt_host="10.42.0.1",
        mqtt_port=1883,
        mqtt_user="presence",
        logger_host="127.0.0.1",
    )

    if TARGET.is_file():
        with TARGET.open("rb") as file:
            config.update(tomllib.load(file))

    for key in ("wifi_password", "mqtt_password"):
        if not config.get(key):
            config[key] = getpass.getpass(key + ": ")
        if not config[key]:
            raise SystemExit("Passord kan ikke vaere tomt.")

    settings = "".join(f"{key} = {json.dumps(value)}\n" for key, value in config.items())
    private_write(TARGET, settings)

    header = "#pragma once\n"
    for key in ("wifi_name", "wifi_password", "mqtt_host", "mqtt_user", "mqtt_password"):
        header += f"const char *{key.upper()} = {json.dumps(config[key])};\n"
    header += f"const int MQTT_PORT = {int(config['mqtt_port'])};\n"
    private_write(ROOT / "firmware" / "esp32_p4_presence" / "secrets.h", header)

    print("Lokale innstillinger klare.")


if __name__ == "__main__":
    main()
