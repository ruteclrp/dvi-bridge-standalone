import ast
import importlib.util
import io
import json
import os
import stat
import struct
import tempfile
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from typing import Optional
from unittest.mock import Mock, patch

from modbus_tk import modbus, modbus_rtu

from test_sv_f9 import load_definitions


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "bridge"))
sys.path.insert(0, str(ROOT))
import bridge_history
import bridge_mqtt

BRIDGE = ROOT / "bridge/bridge.py"
spec = importlib.util.spec_from_file_location(
    "static_reader", ROOT / "bridge/read_static_values_modbustk.py"
)
static_reader = importlib.util.module_from_spec(spec)
spec.loader.exec_module(static_reader)


class FeatureMaster(modbus.Master):
    def __init__(self, values):
        super().__init__(timeout_in_sec=0.1)
        self.values = values
        self.requests = []

    def _do_open(self):
        return True

    def _do_close(self):
        return True

    def _make_query(self):
        return modbus_rtu.RtuQuery()

    def _send(self, request):
        self.requests.append(request)

    def _recv(self, expected_length):
        query = modbus_rtu.RtuQuery()
        _, pdu = query.parse_request(self.requests[-1])
        function, register, _ = struct.unpack(">BHH", pdu)
        return query.build_response(struct.pack(">BHH", function, register, self.values[register]))


class StaticFeatureReaderTests(unittest.TestCase):
    def test_reads_each_feature_once_using_low_address_fc06_protocol(self):
        for pump in (0, 1):
            for heating in (0, 1, 2):
                for sv in (0, 1):
                    with self.subTest(pump=pump, heating=heating, sv=sv):
                        master = FeatureMaster({0x15: pump, 0x1A: heating, 0x29: sv})
                        self.assertEqual(static_reader.read_static_features(master), {
                            "PUMP_TYPE": "AW" if pump == 0 else "BW",
                            "CENTRAL_HEATING_CONFIG": str(heating),
                            "SV_INSTALLED": str(sv),
                        })
                        self.assertEqual(
                            [struct.unpack(">BBHH", request[:-2]) for request in master.requests],
                            [(16, 6, 0x15, 0), (16, 6, 0x1A, 0), (16, 6, 0x29, 0)],
                        )
                        master.close()

    def test_bad_feature_does_not_replace_saved_configuration(self):
        master = FeatureMaster({0x15: 1, 0x1A: 2, 0x29: 9})
        with patch.object(static_reader, "open_master", return_value=master), patch.object(
            static_reader, "_update_env_keys"
        ) as save, patch.object(static_reader.time, "sleep"), redirect_stdout(io.StringIO()):
            with self.assertRaises(SystemExit) as error:
                static_reader.main()
            self.assertEqual(error.exception.code, 1)
            save.assert_not_called()

    def test_feature_cache_is_atomic_preserves_settings_and_avoids_unchanged_writes(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / ".env"
            path.write_text("# existing settings\nMQTT_HOST=localhost\nPUMP_TYPE=BW")
            path.chmod(0o640)
            features = {"PUMP_TYPE": "AW", "CENTRAL_HEATING_CONFIG": "2", "SV_INSTALLED": "1"}
            with patch.object(static_reader, "ENV_PATH", str(path)), redirect_stdout(io.StringIO()):
                self.assertTrue(static_reader._update_env_keys(features, force=True))
                saved = path.read_text()
                self.assertIn("MQTT_HOST=localhost\n", saved)
                self.assertIn("PUMP_TYPE=AW\n", saved)
                self.assertIn("CENTRAL_HEATING_CONFIG=2\n", saved)
                self.assertIn("SV_INSTALLED=1\n", saved)
                self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o640)
                with patch.object(static_reader.os, "replace") as replace:
                    self.assertFalse(static_reader._update_env_keys(features, force=True))
                    replace.assert_not_called()
                with patch.object(static_reader.os, "replace", side_effect=OSError("test disk failure")):
                    with self.assertRaisesRegex(OSError, "test disk failure"):
                        static_reader._update_env_keys({"SV_INSTALLED": "0"}, force=True)
                self.assertEqual(path.read_text(), saved)
                self.assertEqual(list(Path(directory).iterdir()), [path])


class BridgeStaticFeatureTests(unittest.TestCase):
    def definitions(self, extra=()):
        return load_definitions(BRIDGE, {
            "load_static_features", "filter_fc04_by_type", "update_fc04_readings",
            "fc04_labels_aw", "fc04_labels_bw", "omit_fc04", "CURVE_MAPS",
            "resolve_curve_register", *extra,
        }, {"os": os, "Optional": Optional})

    def test_static_refresh_uses_the_port_selected_by_the_bridge(self):
        run = Mock(return_value=SimpleNamespace(stdout="", stderr="", returncode=0))
        ns = load_definitions(BRIDGE, {"_refresh_static_values"}, {
            "os": os, "sys": SimpleNamespace(executable="python"),
            "STATIC_VALUES_SCRIPT": str(ROOT / "bridge/read_static_values_modbustk.py"),
            "subprocess": SimpleNamespace(run=run), "load_dotenv": Mock(),
            "serial_port": "/dev/serial/by-id/selected-STM32",
        })
        with patch.dict(os.environ, {"SERIAL_PORT": ""}, clear=True), redirect_stdout(io.StringIO()):
            ns["_refresh_static_values"]()
        self.assertEqual(run.call_args.kwargs["env"]["SERIAL_PORT"],
                         "/dev/serial/by-id/selected-STM32")

    def test_missing_or_invalid_cache_is_not_silently_defaulted(self):
        read = self.definitions()["load_static_features"]
        valid = {"PUMP_TYPE": "BW", "CENTRAL_HEATING_CONFIG": "2", "SV_INSTALLED": "1"}
        with patch.dict(os.environ, valid, clear=True):
            self.assertEqual(read(), ("BW", 2, 1))
        for invalid in ({}, {**valid, "SV_INSTALLED": "2"}, {**valid, "PUMP_TYPE": "other"}):
            with self.subTest(invalid=invalid), patch.dict(os.environ, invalid, clear=True):
                with self.assertRaisesRegex(RuntimeError, "static refresh|startup configuration"):
                    read()

    def test_curve_commands_use_cached_m6_without_modbus_reads(self):
        ns = self.definitions()
        ns["read_via_fc06"] = Mock(side_effect=AssertionError("Must not refetch static M6"))
        for config, write in ((0, 0x12F), (1, 0x131), (2, 0x133)):
            ns["CENTRAL_HEATING_CONFIG"] = config
            self.assertEqual(ns["resolve_curve_register"]("12"), {"read": write - 0x100, "write": write})
            self.assertEqual(ns["resolve_curve_register"]("-12"),
                             {"read": write + 1 - 0x100, "write": write + 1})

    def test_polling_and_history_use_startup_features_without_refetching_them(self):
        tree = ast.parse(BRIDGE.read_text())
        main = next(node for node in tree.body if isinstance(node, ast.While))
        blocks = [
            node for node in main.body if isinstance(node, ast.If)
            and ast.unparse(node.test) in {
                "now - last_fc04_update >= 17",
                "now - last_misc_update >= 60",
                "history_recorder is not None",
            }
        ]
        registers = next(
            node for node in tree.body if isinstance(node, ast.Assign)
            and any(isinstance(target, ast.Name) and target.id == "FC04_REGISTERS"
                    for target in node.targets)
        )
        code = compile(ast.Module(body=[registers, *blocks], type_ignores=[]), str(BRIDGE), "exec")
        for pump in ("AW", "BW"):
            for sv in (0, 1):
                with self.subTest(pump=pump, sv=sv):
                    ns = self.definitions()
                    read_input = Mock(return_value=100)
                    read_fc06 = Mock(return_value=25)
                    history = bridge_history.BridgeHistory(
                        Path("/unused"), Path("/unused"), pump_type=pump,
                        sensor_labels=ns["filter_fc04_by_type"](pump, sv).values(),
                    )
                    history.store = Mock()
                    ns.update({
                        "PUMP_TYPE": pump, "SV_INSTALLED": sv, "CENTRAL_HEATING_CONFIG": 2,
                        "last_writes": {"central_heating_config": 2, "sv_installed": sv},
                        "last_inputs": {}, "last_coils": {}, "last_fc04_update": 0,
                        "last_misc_update": 0, "read_input": read_input,
                        "read_via_fc06": read_fc06, "history_recorder": history,
                    })
                    for now in (60, 120):
                        ns["now"] = now
                        with redirect_stdout(io.StringIO()), patch.object(
                            bridge_history, "save_daily_usage_snapshot"
                        ):
                            exec(code, ns)
                    sensor_registers = {call.args[0] for call in read_input.call_args_list}
                    self.assertIn(7, sensor_registers)
                    self.assertEqual(6 in sensor_registers, pump == "AW")
                    self.assertEqual(13 in sensor_registers, pump == "BW")
                    self.assertEqual(14 in sensor_registers, pump == "BW")
                    self.assertEqual(9 in sensor_registers, sv == 1)
                    polled = {call.args[0] for call in read_fc06.call_args_list}
                    self.assertTrue({0x15, 0x1A, 0x29}.isdisjoint(polled))
                    self.assertIn(0x33, polled)
                    self.assertIn(0x34, polled)
                    self.assertFalse(any(register >= 0x100 for register in polled))
                    self.assertEqual(ns["last_writes"]["central_heating_config"], 2)
                    self.assertEqual(ns["last_writes"]["sv_installed"], sv)
                    self.assertEqual("SV F9" in history.store.sample.call_args.args[0], sv == 1)

    def test_discovery_removes_m6_select_and_inactive_sensors(self):
        for pump, sv in (("AW", 0), ("BW", 1)):
            with self.subTest(pump=pump, sv=sv):
                ns = self.definitions({"coil_names_aw", "coil_names_bw",
                                       "filter_coils_by_type", "command_map"})
                sensors = ns["filter_fc04_by_type"](pump, sv)
                with patch.object(bridge_mqtt.mqtt, "Client") as client:
                    transport = bridge_mqtt.MqttBridge(
                        pump_type=pump, pump_id=None, sw_top=None, sw_bot=None,
                        coils=ns["filter_coils_by_type"](pump), sensors=sensors,
                        inactive_sensors=(set(ns["fc04_labels_aw"]) | set(ns["fc04_labels_bw"])
                                          | {"sensor_9"}) - sensors.keys(),
                        command_topics=ns["command_map"], on_command=Mock(), remote_access=True,
                    )
                    transport.publish_all_discovery()
                client.return_value.publish.assert_any_call(
                    "homeassistant/select/dvi_fc06_central_heating_config/config", "", retain=True,
                )
                discovered = {
                    json.loads(call.args[1])["unique_id"]
                    for call in client.return_value.publish.call_args_list
                    if call.args[1] and call.args[0].startswith("homeassistant/sensor/")
                }
                self.assertIn("dvi_static_central_heating_config", discovered)
                self.assertEqual("dvi_fc04_sensor_9" in discovered, sv == 1)
                self.assertEqual("dvi_fc04_sensor_6" in discovered, pump == "AW")
                self.assertEqual("dvi_fc04_sensor_13" in discovered, pump == "BW")
                for key in ({"sensor_9", "sensor_13", "sensor_14"} if pump == "AW" else {"sensor_6"}):
                    client.return_value.publish.assert_any_call(
                        f"homeassistant/sensor/dvi_fc04_{key}/config", "", retain=True,
                    )
                self.assertNotIn("dvi/command/centralheatingconfig", ns["command_map"])
                self.assertFalse(any(
                    json.loads(call.args[1])["name"] == "central_heating_config"
                    for call in client.return_value.publish.call_args_list
                    if call.args[1] and call.args[0].startswith("homeassistant/select/")
                ))


if __name__ == "__main__":
    unittest.main()
