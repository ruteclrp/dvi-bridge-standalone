import importlib.util
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch


spec = importlib.util.spec_from_file_location("addon_run", Path(__file__).with_name("run.py"))
addon_run = importlib.util.module_from_spec(spec)
spec.loader.exec_module(addon_run)


class AddonStartupTests(unittest.TestCase):
    def test_prepares_bridge_without_overwriting_cache_and_passes_options(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source"
            data = root / "data"
            bridge = data / "bridge"
            source.mkdir()
            bridge.mkdir(parents=True)
            for name in addon_run.BRIDGE_FILES:
                (source / name).write_text(f"new {name}", encoding="utf-8")
                (bridge / name).write_text("old", encoding="utf-8")
            (bridge / ".env").write_text("PUMP_TYPE=AW\n", encoding="utf-8")
            (data / "options.json").write_text(json.dumps({
                "serial_port": "/dev/ttyACM0", "mqtt_host": "broker",
                "mqtt_port": 1883, "mqtt_user": "user", "mqtt_password": "secret",
            }), encoding="utf-8")
            with patch.object(addon_run, "SOURCE_DIR", source), \
                    patch.object(addon_run, "DATA_DIR", data), \
                    patch.object(addon_run.os, "chdir") as chdir, \
                    patch.object(addon_run.os, "execve") as execute:
                addon_run.main()
            self.assertEqual((bridge / ".env").read_text(), "PUMP_TYPE=AW\n")
            self.assertEqual((bridge / "bridge.py").read_text(), "new bridge.py")
            chdir.assert_called_once_with(bridge)
            executable, args, environment = execute.call_args.args
            self.assertEqual(executable, addon_run.sys.executable)
            self.assertEqual(args[-2:], ["--profile", "ha"])
            self.assertEqual(environment["SERIAL_PORT"], "/dev/ttyACM0")
            self.assertEqual(environment["MQTT_HOST"], "broker")
            self.assertEqual(environment["MQTT_PASS"], "secret")

    def test_rejects_incomplete_credentials_before_starting(self):
        with tempfile.TemporaryDirectory() as directory:
            data = Path(directory)
            (data / "options.json").write_text(json.dumps({
                "serial_port": "/dev/ttyACM0", "mqtt_host": "broker",
                "mqtt_port": 1883, "mqtt_user": "user",
            }), encoding="utf-8")
            with patch.object(addon_run, "DATA_DIR", data), \
                    patch.object(addon_run.os, "execve") as execute:
                with self.assertRaisesRegex(ValueError, "both mqtt_user and mqtt_password"):
                    addon_run.main()
                execute.assert_not_called()

    def test_requires_serial_device(self):
        with tempfile.TemporaryDirectory() as directory:
            data = Path(directory)
            (data / "options.json").write_text(json.dumps({
                "serial_port": "", "mqtt_host": "broker", "mqtt_port": 1883,
            }), encoding="utf-8")
            with patch.object(addon_run, "DATA_DIR", data), \
                    patch.object(addon_run.os, "execve") as execute:
                with self.assertRaisesRegex(ValueError, "serial_port must not be empty"):
                    addon_run.main()
                execute.assert_not_called()


if __name__ == "__main__":
    unittest.main()
