import json
import os
import shutil
import sys
from pathlib import Path


SOURCE_DIR = Path("/opt/bridge")
DATA_DIR = Path("/data")
BRIDGE_FILES = ("bridge.py", "bridge_mqtt.py", "read_static_values_modbustk.py")


def main() -> None:
    with (DATA_DIR / "options.json").open(encoding="utf-8") as options_file:
        options = json.load(options_file)

    serial_port = options["serial_port"].strip()
    if not serial_port:
        raise ValueError("serial_port must not be empty")
    host = options["mqtt_host"].strip()
    if not host:
        raise ValueError("mqtt_host must not be empty")
    user = options.get("mqtt_user") or ""
    password = options.get("mqtt_password") or ""
    if bool(user) != bool(password):
        raise ValueError("Configure both mqtt_user and mqtt_password, or neither")

    bridge_dir = DATA_DIR / "bridge"
    bridge_dir.mkdir(parents=True, exist_ok=True)
    for filename in BRIDGE_FILES:
        shutil.copy2(SOURCE_DIR / filename, bridge_dir / filename)

    environment = os.environ.copy()
    environment.update({
        "SERIAL_PORT": serial_port,
        "MQTT_HOST": host,
        "MQTT_PORT": str(options["mqtt_port"]),
        "MQTT_USER": user,
        "MQTT_PASS": password,
    })
    os.chdir(bridge_dir)
    os.execve(
        sys.executable,
        [sys.executable, "-u", str(bridge_dir / "bridge.py"), "--profile", "ha"],
        environment,
    )


if __name__ == "__main__":
    main()
