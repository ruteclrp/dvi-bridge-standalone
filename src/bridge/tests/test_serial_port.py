import ast
import io
import os
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch


BRIDGE_DIR = Path(__file__).resolve().parents[1]


class SerialPortTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = BRIDGE_DIR / "bridge.py"
        tree = ast.parse(path.read_text())
        startup = [
            node for node in tree.body
            if (isinstance(node, ast.Expr) and isinstance(node.value, ast.Call)
                and ast.unparse(node.value.func) == "load_dotenv")
            or (isinstance(node, ast.Assign) and any(
                isinstance(target, ast.Name) and target.id == "serial_port"
                for target in node.targets
            ))
            or (isinstance(node, ast.If) and ast.unparse(node.test) == "serial_port")
        ]
        cls.startup = compile(
            ast.Module(body=startup, type_ignores=[]), str(path), "exec"
        )
        instrument = next(
            node for node in tree.body
            if isinstance(node, ast.Assign)
            and any(isinstance(target, ast.Name) and target.id == "instrument"
                    for target in node.targets)
        )
        cls.open_instrument = compile(
            ast.Module(body=[instrument], type_ignores=[]), str(path), "exec"
        )

        path = BRIDGE_DIR / "read_static_values_modbustk.py"
        nodes = [
            node for node in ast.parse(path.read_text()).body
            if (isinstance(node, ast.Assign)
                and any(isinstance(target, ast.Name) and target.id == "MODBUS_PORT"
                        for target in node.targets))
            or (isinstance(node, ast.Expr) and isinstance(node.value, ast.Call)
                and isinstance(node.value.func, ast.Name) and node.value.func.id == "load_dotenv")
            or (isinstance(node, ast.FunctionDef) and node.name == "open_master")
        ]
        cls.static_reader = compile(ast.Module(body=nodes, type_ignores=[]), str(path), "exec")

    def test_dotenv_override_bypasses_missing_by_id_directory(self):
        def load_dotenv():
            os.environ["SERIAL_PORT"] = "/dev/ttyS1"

        glob = Mock(side_effect=AssertionError("Configured port must bypass auto-detection"))
        ns = {"os": os, "glob": SimpleNamespace(glob=glob), "load_dotenv": load_dotenv}
        with patch.dict(os.environ, {}, clear=True), redirect_stdout(io.StringIO()):
            exec(self.startup, ns)
        self.assertEqual(ns["serial_port"], "/dev/ttyS1")
        glob.assert_not_called()

    def test_invalid_override_reaches_driver_without_auto_fallback(self):
        driver = Mock(side_effect=OSError("Cannot open configured serial port"))
        glob = Mock(side_effect=AssertionError("Must not fall back to auto-detection"))
        ns = {
            "os": os, "glob": SimpleNamespace(glob=glob), "load_dotenv": Mock(),
            "minimalmodbus": SimpleNamespace(Instrument=driver),
        }
        with patch.dict(os.environ, {"SERIAL_PORT": "/missing/tty"}, clear=True):
            with redirect_stdout(io.StringIO()):
                exec(self.startup, ns)
            with self.assertRaisesRegex(OSError, "Cannot open configured serial port"):
                exec(self.open_instrument, ns)
        driver.assert_called_once_with("/missing/tty", 0x10)
        glob.assert_not_called()

    def test_unset_and_blank_override_preserve_auto_detection(self):
        for configured in (None, "", "   "):
            with self.subTest(configured=configured):
                environment = {} if configured is None else {"SERIAL_PORT": configured}
                glob = Mock(return_value=["/dev/serial/by-id/example-STM32"])
                ns = {"os": os, "glob": SimpleNamespace(glob=glob), "load_dotenv": Mock()}
                with patch.dict(os.environ, environment, clear=True), redirect_stdout(io.StringIO()):
                    exec(self.startup, ns)
                self.assertEqual(ns["serial_port"], "/dev/serial/by-id/example-STM32")

    def test_missing_auto_detected_device_explains_override(self):
        ns = {
            "os": os, "glob": SimpleNamespace(glob=Mock(return_value=[])),
            "load_dotenv": Mock(),
        }
        with patch.dict(os.environ, {}, clear=True), redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, "SERIAL_PORT"):
                exec(self.startup, ns)

    def test_static_reader_uses_dotenv_override_and_preserves_its_default(self):
        for configured, expected in (
            ("/dev/ttyS1", "/dev/ttyS1"),
            (None, "/dev/ttyACM0"),
            ("", "/dev/ttyACM0"),
        ):
            with self.subTest(configured=configured):
                def load_dotenv():
                    if configured is not None:
                        os.environ["SERIAL_PORT"] = configured

                serial = Mock()
                ns = {
                    "os": os, "load_dotenv": load_dotenv,
                    "serial": serial, "modbus_rtu": Mock(),
                }
                with patch.dict(os.environ, {}, clear=True):
                    exec(self.static_reader, ns)
                    ns["open_master"]()
                self.assertEqual(serial.Serial.call_args.kwargs["port"], expected)


if __name__ == "__main__":
    unittest.main()
