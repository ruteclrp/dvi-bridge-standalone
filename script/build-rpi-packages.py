#!/usr/bin/env python3
"""Build self-contained HA, sidecar and combined Raspberry Pi packages."""

import argparse
import re
import shutil
import tarfile
import tempfile
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PACKAGES = (
    ("ha", "bridge-basic", "dvi-bridge-basic"),
    ("sidecar", "sidecar-package", "dvi-sidecar"),
    ("combined", "complete-runtime", "dvi-complete-runtime"),
)


def build_packages(version: str, output: Path) -> list[Path]:
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]*", version):
        raise ValueError(f"Invalid release version: {version!r}")
    output.mkdir(parents=True, exist_ok=True)
    archives = []
    with tempfile.TemporaryDirectory(prefix="dvi-packages-", dir=output) as temporary:
        for profile, folder, artifact in PACKAGES:
            target = Path(temporary) / folder
            target.mkdir()
            bridge = ROOT / "src/bridge"
            for name in ("bridge.py", "read_static_values_modbustk.py", "requirements-core.txt"):
                shutil.copy2(bridge / name, target / name)
            if profile != "sidecar":
                shutil.copy2(bridge / "bridge_mqtt.py", target)
            if profile != "ha":
                shutil.copy2(bridge / "bridge_history.py", target)
                shutil.copy2(ROOT / "src/history_store.py", target)
                shutil.copytree(
                    ROOT / "src/sidecar/www", target / "sidecar/www",
                    ignore=shutil.ignore_patterns(".DS_Store", "__pycache__"),
                )
                for name in (
                    "webbridge.py", "entity_map.py", "registration.py", "pairing.py",
                    "device_channel.py", "heartbeat.py", "tunnel_watchdog.py",
                    "wait_for_tunnels.py", ".env.example",
                ):
                    shutil.copy2(ROOT / "src/sidecar" / name, target / "sidecar" / name)
                (target / "sidecar/requirements.txt").write_text(
                    "flask\npython-dotenv\nrequests\nwebsocket-client\nPyJWT[crypto]>=2.8,<3\n"
                )
                shutil.copytree(ROOT / "src/systemd", target / "systemd")
            else:
                (target / "systemd").mkdir()
                shutil.copy2(ROOT / "src/systemd/bridge.service.example", target / "systemd")
            if profile == "combined":
                for name in ("requirements.txt", "requirements-ha.txt", "requirements-sidecar.txt"):
                    shutil.copy2(bridge / name, target / name)
            else:
                shutil.copy2(bridge / f"requirements-{profile}.txt", target / "requirements.txt")
            (target / "PROFILE").write_text(profile + "\n")
            (target / "VERSION").write_text(version + "\n")
            (target / "README.md").write_text(
                f"# DVI Raspberry Pi package: {profile}\n\n"
                "Install requirements.txt in a virtual environment and configure .env.\n"
                "Keep PROFILE beside bridge.py; it selects this package's features.\n"
                "The HA package runs only bridge.service and records no local history.\n"
                "The sidecar package includes the bridge, history, web UI and remote-access "
                "components, without MQTT. The combined package also enables HA/MQTT.\n"
                "See the repository README for installation and configuration.\n"
            )
            archive = output / f"{artifact}-{version}.rpi.tar.gz"
            with tarfile.open(archive, "w:gz") as bundle:
                bundle.add(target, arcname=folder)
            archives.append(archive)
    return archives


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("version")
    parser.add_argument("--output", type=Path, default=ROOT / "release")
    args = parser.parse_args()
    for archive in build_packages(args.version, args.output):
        print(archive)


if __name__ == "__main__":
    main()
