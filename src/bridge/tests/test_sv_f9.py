import ast
import io
import json
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from typing import Optional


ROOT = Path(__file__).resolve().parents[2]


def load_definitions(path, names, namespace):
    tree = ast.parse(path.read_text())
    nodes = []
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name in names:
            nodes.append(node)
        elif isinstance(node, ast.Assign) and any(
            isinstance(target, ast.Name) and target.id in names for target in node.targets
        ):
            nodes.append(node)
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), "exec"), namespace)
    return namespace


class HeatCurvePollingTests(unittest.TestCase):
    def test_poll_reads_only_readback_addresses_and_preserves_payload_keys(self):
        path = ROOT / "bridge/bridge.py"
        tree = ast.parse(path.read_text())
        polling = next(
            node for node in ast.walk(tree)
            if isinstance(node, ast.If)
            and ast.unparse(node.test) == "isinstance(config_val, int)"
        )
        code = compile(ast.Module(body=[polling], type_ignores=[]), str(path), "exec")
        for config, registers in (
            (0, (0x2F, 0x30)),
            (1, (0x31, 0x32)),
            (2, (0x33, 0x34)),
        ):
            with self.subTest(config=config):
                reads = []
                values = dict(zip(registers, (25, 45)))

                def read(register):
                    reads.append(register)
                    return values.get(register)

                ns = {
                    "config_val": config,
                    "last_writes": {},
                    "read_via_fc06": read,
                }
                exec(code, ns)
                self.assertEqual(reads, list(registers))
                self.assertEqual(ns["last_writes"], {
                    "curve_set_12_read": 25,
                    "curve_set_12": 25,
                    "curve_set_-12_read": 45,
                    "curve_set_-12": 45,
                })


class SVF9Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # bridge.py and webbridge.py start services on import.
        cls.bridge = load_definitions(
            ROOT / "bridge/bridge.py",
            {"omit_fc04", "fc04_labels_aw", "fc04_labels_bw",
             "filter_fc04_by_type", "update_fc04_readings"},
            {"Optional": Optional},
        )

    def test_f9_requires_sv_and_uses_signed_tenths(self):
        update = self.bridge["update_fc04_readings"]
        for pump_type in ("AW", "BW"):
            inputs = {}
            update({"sensor_1": 210, "sensor_9": -53}, pump_type, None, inputs)
            self.assertEqual(inputs, {"CV Forward": 21.0})
            update({"sensor_9": -53}, pump_type, 1, inputs)
            self.assertEqual(inputs["SV F9"], -5.3)
            update({"sensor_9": 375}, pump_type, 1, inputs)
            self.assertEqual(inputs["SV F9"], 37.5)
            update({"sensor_9": 375}, pump_type, 0, inputs)
            self.assertNotIn("SV F9", inputs)
            update({"sensor_9": 375}, pump_type, 1, inputs)
            update({}, pump_type, 1, inputs)
            self.assertNotIn("SV F9", inputs)

    def test_sv_status_poll_clears_cached_f9_immediately(self):
        path = ROOT / "bridge/bridge.py"
        tree = ast.parse(path.read_text())
        loop = next(
            node for node in ast.walk(tree)
            if isinstance(node, ast.For)
            and ast.unparse(node.iter) == "fc06_regs_60s.items()"
        )
        ns = {
            "fc06_regs_60s": {0x29: "sv_installed"},
            "signed_fc06": set(),
            "fc06_adjustments": {},
            "last_writes": {"sv_installed": 1},
            "last_inputs": {"SV F9": 37.5},
            "read_via_fc06": lambda _reg, signed: 0,
        }
        exec(compile(ast.Module(body=[loop], type_ignores=[]), str(path), "exec"), ns)
        self.assertEqual(ns["last_writes"]["sv_installed"], 0)
        self.assertNotIn("SV F9", ns["last_inputs"])

    def test_webbridge_clears_f9_when_value_is_removed(self):
        entity_map = {}
        exec((ROOT / "sidecar/entity_map.py").read_text(), entity_map)
        cfg = entity_map["ENTITY_MAP"]["sensor.sv_f9_temp"]
        payloads = iter([
            json.dumps({"input_registers": {"SV F9": 37.5}}),
            json.dumps({"input_registers": {}}),
        ])
        snapshots = []
        states = {"sensor.sv_f9_temp": {"state": None, "attributes": {}}}

        def sleep(_):
            snapshots.append(states["sensor.sv_f9_temp"]["state"])
            if len(snapshots) == 2:
                raise StopIteration

        ns = {
            "ENTITY_MAP": {"sensor.sv_f9_temp": cfg},
            "STATE_PATH": "state.json",
            "STATE_POLL_INTERVAL": 1,
            "states": states,
            "state_lock": threading.Lock(),
            "pump_type": "AW",
            "sv_installed": False,
            "sumalarm_latched": False,
            "os": SimpleNamespace(stat=lambda _: SimpleNamespace(st_mtime=len(snapshots) + 1)),
            "time": SimpleNamespace(sleep=sleep),
            "json": json,
            "open": lambda _: io.StringIO(next(payloads)),
        }
        load_definitions(ROOT / "sidecar/webbridge.py", {"load_state_loop"}, ns)
        with self.assertRaises(StopIteration):
            ns["load_state_loop"]()
        self.assertEqual(snapshots, [37.5, None])


if __name__ == "__main__":
    unittest.main()
