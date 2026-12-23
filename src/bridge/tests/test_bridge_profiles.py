import argparse
import builtins
import importlib.util
import io
import json
import os
import runpy
import shutil
import struct
import subprocess
import sys
import tarfile
import tempfile
import threading
import unittest
from contextlib import redirect_stdout, redirect_stderr
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from test_sv_f9 import load_definitions


ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "bridge")]
import bridge_history
import bridge_mqtt
import dotenv
import minimalmodbus


class BridgeProfileTests(unittest.TestCase):
    def test_profile_precedence_and_invalid_configuration(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bridge.py"
            ns = load_definitions(ROOT / "bridge/bridge.py", {"load_profile"}, {
                "argparse": argparse, "Path": Path, "os": os, "__file__": str(path),
            })
            with patch.dict(os.environ, {}, clear=True), patch.object(sys, "argv", ["bridge.py"]):
                self.assertEqual(ns["load_profile"](), "combined")
                (path.parent / "PROFILE").write_text("sidecar\n")
                self.assertEqual(ns["load_profile"](), "sidecar")
                os.environ["DVI_BRIDGE_PROFILE"] = "ha"
                self.assertEqual(ns["load_profile"](), "ha")
                with patch.object(sys, "argv", ["bridge.py", "--profile", "combined"]):
                    self.assertEqual(ns["load_profile"](), "combined")
                os.environ["DVI_BRIDGE_PROFILE"] = "invalid"
                with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
                    ns["load_profile"]()
                self.assertEqual(error.exception.code, 2)

    def test_profiles_poll_and_route_commands_without_excluded_features(self):
        source = ROOT / "bridge/bridge.py"
        original_import = builtins.__import__
        for profile in ("ha", "sidecar", "combined"):
            with self.subTest(profile=profile), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                script = root / "bridge.py"
                shutil.copy2(source, script)
                (root / "PROFILE").write_text(profile)
                if profile != "ha":
                    (root / "commands.json").write_text(json.dumps([{
                        "entity_id": "select.cv_mode", "domain": "select",
                        "service": "select_option", "value": 1,
                        "command_topic": "dvi/command/cvstate",
                    }]))
                transport = Mock()
                recorder = Mock()
                mqtt_factory = Mock(return_value=transport)
                history_factory = Mock(return_value=recorder)
                instrument = Mock()
                instrument._perform_command.side_effect = (
                    lambda code, payload: b"\x02\x00\x00" if code == 1 else payload
                )
                instrument.read_register.return_value = 100
                stop = threading.Event()
                forbidden = (
                    ("bridge_history", "history_store", "flask", "requests", "websocket")
                    if profile == "ha" else ("bridge_mqtt", "paho") if profile == "sidecar" else ()
                )

                def import_module(name, *args, **kwargs):
                    if any(name == prefix or name.startswith(prefix + ".") for prefix in forbidden):
                        raise AssertionError(f"{profile} imported excluded dependency {name}")
                    return original_import(name, *args, **kwargs)

                environment = {
                    "SERIAL_PORT": "/dev/test", "PUMP_TYPE": "AW",
                    "CENTRAL_HEATING_CONFIG": "2", "SV_INSTALLED": "1",
                }
                previous = Path.cwd()
                try:
                    os.chdir(root)
                    with patch.dict(os.environ, environment, clear=True), \
                            patch.object(sys, "argv", [str(script)]), \
                            patch.object(sys, "path", list(sys.path)), \
                            patch.dict(sys.modules, {
                                "bridge_mqtt": SimpleNamespace(MqttBridge=mqtt_factory),
                                "bridge_history": SimpleNamespace(BridgeHistory=history_factory),
                            }), \
                            patch("builtins.__import__", side_effect=import_module), \
                            patch.object(minimalmodbus, "Instrument", return_value=instrument), \
                            patch.object(dotenv, "load_dotenv"), \
                            patch("subprocess.check_output", return_value=b"0.0.0.0"), \
                            patch("signal.signal"), patch("atexit.register"), \
                            patch.object(threading, "Event", return_value=stop), \
                            patch.object(stop, "wait", side_effect=lambda _: stop.set()), \
                            redirect_stdout(io.StringIO()):
                        namespace = runpy.run_path(str(script), run_name="__main__")
                        if profile != "sidecar":
                            callback = mqtt_factory.call_args.kwargs["on_command"]
                            callback("dvi/command/cvstate", "On")
                finally:
                    os.chdir(previous)

                self.assertTrue(instrument.read_register.called)
                self.assertEqual((root / "state.json").exists(), profile != "ha")
                self.assertEqual("open_request" in namespace["full_payload"], profile != "ha")
                self.assertEqual("dvi/command/open_request" in namespace["command_map"], profile != "ha")
                if profile == "sidecar":
                    mqtt_factory.assert_not_called()
                else:
                    transport.start.assert_called_once()
                    transport.publish.assert_called_once_with(namespace["full_payload"])
                    transport.close.assert_called_once()
                if profile == "ha":
                    history_factory.assert_not_called()
                    self.assertFalse((root / "commands.json").exists())
                    self.assertFalse((root / "sensor_history.sqlite3").exists())
                    self.assertFalse((root / "meter_usage_daily.json").exists())
                else:
                    recorder.start.assert_called_once()
                    recorder.record.assert_called_once()
                    recorder.close.assert_called_once()
                    self.assertEqual(json.loads((root / "commands.json").read_text()), [])
                writes = [call.args[1] for call in instrument._perform_command.call_args_list
                          if call.args[0] == 6]
                self.assertIn(struct.pack(">HH", 0x101, 1), writes)


class ExtractedModuleTests(unittest.TestCase):
    def test_history_samples_on_schedule_and_keeps_existing_usage_format(self):
        for pump, source_coil in (("AW", "4-way valve defrost"), ("BW", "Circ. pump geothermal")):
            with self.subTest(pump=pump), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                with patch.object(bridge_history, "HistoryStore") as store:
                    recorder = bridge_history.BridgeHistory(
                        root / "history", root, pump_type=pump, sensor_labels=["Outdoor", "SV F9"],
                    )
                inputs = {"Outdoor": 0.0, "SV F9": 25.0, "inactive": 99, "em23_energy": 123.45}
                coils = {source_coil: 1, "Heating element": 0}
                recorder.start()
                recorder.record(inputs, {"comp_hours": 20}, coils, 3600)
                recorder.record(inputs, {"comp_hours": 21}, coils, 3601)
                self.assertEqual(store.return_value.sample.call_count, 1)
                store.return_value.sample.assert_called_with({
                    "Outdoor": 0.0, "SV F9": 25.0, "Defrost": 1, "Aux heating": 0,
                })
                recorder.record(inputs, {"comp_hours": 21}, coils, 7200)
                recorder.close()
                saved = next(iter(json.loads((root / "meter_usage_daily.json").read_text()).values()))
                self.assertEqual(saved["first"]["comp_hours"], 20)
                self.assertEqual(saved["latest"]["comp_hours"], 21)
                self.assertEqual(len(saved["hourly"]), 2)
                store.return_value.close.assert_called_once()

    def test_mqtt_reconnect_restores_discovery_and_command_delivery(self):
        callback = Mock()
        with patch.object(bridge_mqtt.mqtt, "Client") as client:
            transport = bridge_mqtt.MqttBridge(
                pump_type="AW", pump_id=None, sw_top=None, sw_bot=None, coils={}, sensors={},
                inactive_sensors=set(), command_topics=["dvi/command/cvstate"],
                on_command=callback, remote_access=False,
            )
        transport.start()
        client = client.return_value
        for _ in range(2):
            client.on_connect(client, None, {}, 0)
        self.assertEqual(client.subscribe.call_count, 2)
        client.publish.assert_any_call(
            "homeassistant/binary_sensor/dvi_open_request/config", "", retain=True,
        )
        client.on_message(client, None, SimpleNamespace(
            topic="dvi/command/cvstate", payload=b" On ",
        ))
        callback.assert_called_once_with("dvi/command/cvstate", "On")
        transport.close()
        transport.close()
        client.disconnect.assert_called_once()
        client.loop_stop.assert_called_once()


class PackageTests(unittest.TestCase):
    def test_basic_installer_does_not_run_cloud_or_registration_setup(self):
        source = (ROOT.parent / "script/install.sh").read_text()
        start = source.rfind('if [ "$INSTALL_SIDECAR" = true ]; then',
                            0, source.index("== Installing cloudflared"))
        end = source.index('echo "== Installing systemd services =="', start)
        block = source[start:end]
        for enabled in ("false", "true"):
            result = subprocess.run(
                ["bash", "-s"], text=True, capture_output=True, check=True,
                input=(
                    'sudo() { printf "SUDO:%s\\n" "$*"; }\n'
                    'cloudflared() { :; }\n'
                    f"INSTALL_SIDECAR={enabled}\nRELEASE_DIR=/nonexistent\n" + block
                ),
            )
            self.assertEqual("SUDO:mkdir -p /etc/cloudflared" in result.stdout, enabled == "true")
            self.assertEqual("Setting up device registration" in result.stdout, enabled == "true")

    def test_archives_contain_only_their_selected_features_and_resolvable_requirements(self):
        spec = importlib.util.spec_from_file_location("build_packages", ROOT.parent / "script/build-rpi-packages.py")
        builder = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(builder)
        with tempfile.TemporaryDirectory() as directory:
            archives = builder.build_packages("v-test", Path(directory))
            self.assertEqual(len(archives), 3)
            for archive in archives:
                with tarfile.open(archive) as bundle:
                    members = {member.name.split("/", 1)[1]: member for member in bundle.getmembers()
                               if "/" in member.name}
                    profile = bundle.extractfile(members["PROFILE"]).read().decode().strip()
                    self.assertEqual("bridge_mqtt.py" in members, profile != "sidecar")
                    self.assertEqual("bridge_history.py" in members, profile != "ha")
                    self.assertEqual("history_store.py" in members, profile != "ha")
                    self.assertEqual("sidecar/webbridge.py" in members, profile != "ha")
                    if profile != "ha":
                        self.assertIn("sidecar/www/dvi-card/dvi/diagram/LV/A1-0.gif", members)
                    requirements = set()

                    def collect(name):
                        for line in bundle.extractfile(members[name]).read().decode().splitlines():
                            if line.startswith("-r "):
                                collect(line[3:])
                            elif line.strip():
                                requirements.add(line.strip())

                    collect("requirements.txt")
                    self.assertEqual("paho-mqtt" in requirements, profile != "sidecar")
                    self.assertEqual("flask" in requirements, profile != "ha")
                    if profile == "ha":
                        self.assertFalse(any("cloudflar" in name or "registration" in name for name in members))


if __name__ == "__main__":
    unittest.main()
