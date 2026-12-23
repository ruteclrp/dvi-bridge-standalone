import ast
import json
import os
import signal
import sqlite3
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from contextlib import closing
from datetime import date, datetime, timedelta
from pathlib import Path
from unittest.mock import patch


SRC = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SRC))
from history_store import HIGH_RES_AGE, INSERT, MAX_AGE, MAX_PENDING_POINTS, HistoryStore, read_history


class HistoryStoreTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="dvi-history-", dir="/tmp")
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)

    def start_store(self, legacy_file=None):
        store = HistoryStore(self.directory, legacy_file)
        store.start()
        self.addCleanup(store.close)
        return store

    def read_rows(self, store):
        with closing(sqlite3.connect(store.database)) as connection:
            return connection.execute(
                "SELECT sensor, timestamp, value FROM samples ORDER BY sensor, timestamp"
            ).fetchall()

    def test_samples_stay_in_memory_are_live_over_ipc_and_flush_on_close(self):
        store = self.start_store()
        before = store.database.read_bytes()
        store.sample({"Outdoor": -2, "Defrost": 1}, timestamp=100)
        store.sample({"Outdoor": -1}, timestamp=115)
        self.assertEqual(self.read_rows(store), [])
        self.assertEqual(store.database.read_bytes(), before)
        self.assertEqual(read_history(self.directory, "Outdoor", 100, 116), {
            "data": [{"timestamp": 100, "value": -2}, {"timestamp": 115, "value": -1}],
            "available": ["Defrost", "Outdoor"],
        })

        store.close()
        self.assertFalse(store.socket_path.exists())
        self.assertEqual(self.read_rows(store), [
            ("Defrost", 100, 1), ("Outdoor", 100, -2), ("Outdoor", 115, -1),
        ])
        with self.assertLogs("history_store", level="WARNING"):
            result = read_history(self.directory, "Outdoor", 100, 115)
        self.assertEqual(result["data"], [{"timestamp": 100, "value": -2}])

    def test_worker_commits_batches_without_waiting_for_shutdown(self):
        flushed = threading.Event()
        flush = HistoryStore._flush

        def capture_flush(store, connection):
            flush(store, connection)
            if connection.execute("SELECT COUNT(*) FROM samples").fetchone()[0]:
                flushed.set()

        with patch("history_store.FLUSH_INTERVAL", 0.05), patch.object(
            HistoryStore, "_flush", capture_flush
        ):
            store = self.start_store()
            store.sample({"Outdoor": 10}, timestamp=time.time())
            self.assertTrue(flushed.wait(5), "Background writer did not flush")
            self.assertEqual(len(self.read_rows(store)), 1)
            store.close()

    def test_sampling_is_not_blocked_by_slow_storage_and_queries_do_not_duplicate(self):
        store = self.start_store()
        store.sample({"Outdoor": 10}, timestamp=100)
        entered = threading.Event()
        release = threading.Event()
        self.addCleanup(release.set)

        with closing(store._connect()) as connection:
            with connection:
                connection.execute(INSERT, ("Outdoor", 100, 10))
            self.assertEqual(store.query("Outdoor", 0, 200)["data"],
                             [{"timestamp": 100, "value": 10}])

        def blocked_flush():
            with closing(store._connect()) as connection:
                connection.set_trace_callback(
                    lambda statement: (entered.set(), release.wait(5))
                    if statement == "BEGIN " else None
                )
                store._flush(connection)

        writer = threading.Thread(target=blocked_flush)
        writer.start()
        try:
            self.assertTrue(entered.wait(5))
            sampled = threading.Event()
            sampler = threading.Thread(
                target=lambda: (store.sample({"Outdoor": 11}, timestamp=115), sampled.set())
            )
            sampler.start()
            self.assertTrue(sampled.wait(1), "Sampling waited for SQLite")
            sampler.join(timeout=1)
        finally:
            release.set()
            writer.join(timeout=5)
        self.assertFalse(writer.is_alive())
        self.assertEqual(store.query("Outdoor", 0, 200)["data"], [
            {"timestamp": 100, "value": 10}, {"timestamp": 115, "value": 11},
        ])

    def test_failed_flush_keeps_pending_points_for_retry(self):
        store = self.start_store()
        store.sample({"Outdoor": 10}, timestamp=100)
        with closing(store._connect()) as connection:
            connection.execute(
                "CREATE TRIGGER reject_sample BEFORE INSERT ON samples "
                "BEGIN SELECT RAISE(FAIL, 'test write failure'); END"
            )
            with self.assertRaisesRegex(sqlite3.Error, "test write failure"):
                store._flush(connection)
            self.assertEqual(self.read_rows(store), [])
            self.assertEqual(store.query("Outdoor", 0, 200)["data"],
                             [{"timestamp": 100, "value": 10}])
            connection.execute("DROP TRIGGER reject_sample")
            store._flush(connection)
        self.assertEqual(self.read_rows(store), [("Outdoor", 100, 10)])

    def test_buffer_is_bounded_and_overflow_is_explicit(self):
        store = self.start_store()
        for timestamp in range(MAX_PENDING_POINTS):
            store.sample({"Outdoor": 10}, timestamp=timestamp)
        with self.assertRaisesRegex(BufferError, "buffer full"):
            store.sample({"Outdoor": 11}, timestamp=MAX_PENDING_POINTS)
        self.assertEqual(len(store.query("Outdoor", 0, MAX_PENDING_POINTS + 1)["data"]),
                         MAX_PENDING_POINTS)

    def test_json_migration_is_once_only_and_preserves_original(self):
        now = time.time()
        legacy = self.directory / "sensor_history.json"
        original = json.dumps({
            "Outdoor": [
                {"timestamp": now - MAX_AGE - 1, "value": -99},
                {"timestamp": now - 15, "value": -2},
                {"timestamp": now, "value": -1},
            ],
        })
        legacy.write_text(original)
        store = self.start_store(legacy)
        self.assertEqual(self.read_rows(store), [
            ("Outdoor", now - 15, -2), ("Outdoor", now, -1),
        ])
        self.assertEqual(legacy.read_text(), original)
        store.close()
        legacy.write_text("invalid json must not be reimported")
        restarted = self.start_store(legacy)
        self.assertEqual(len(self.read_rows(restarted)), 2)

    def test_bad_migration_rolls_back_and_can_be_retried(self):
        legacy = self.directory / "sensor_history.json"
        now = time.time()
        legacy.write_text(json.dumps({
            "Outdoor": [{"timestamp": now, "value": -1}],
            "Defrost": [{"timestamp": now}],
        }))
        with self.assertRaises(KeyError):
            HistoryStore(self.directory, legacy).start()
        with closing(sqlite3.connect(self.directory / "sensor_history.sqlite3")) as connection:
            self.assertEqual(connection.execute("SELECT COUNT(*) FROM samples").fetchone()[0], 0)
        legacy.write_text(json.dumps({"Outdoor": [{"timestamp": now, "value": -1}]}))
        store = self.start_store(legacy)
        self.assertEqual(self.read_rows(store), [("Outdoor", now, -1)])

    def test_retention_and_compaction_keep_latest_point_per_sensor_minute(self):
        store = self.start_store()
        now = int(time.time() // 60) * 60
        old_minute = now - HIGH_RES_AGE - 120
        recent_minute = now - 60
        rows = [
            ("Outdoor", now - MAX_AGE, -99),
            ("Outdoor", old_minute, 1),
            ("Outdoor", old_minute + 15, 2),
            ("Outdoor", old_minute + 45, 3),
            ("Defrost", old_minute + 15, 1),
            ("Defrost", old_minute + 45, 0),
            ("Outdoor", recent_minute, 4),
            ("Outdoor", recent_minute + 15, 5),
        ]
        with closing(store._connect()) as connection:
            with connection:
                connection.executemany(INSERT, rows)
            store._maintain(connection, now)
            self.assertEqual(self.read_rows(store), [
                ("Defrost", old_minute + 45, 0),
                ("Outdoor", old_minute + 45, 3),
                ("Outdoor", recent_minute, 4),
                ("Outdoor", recent_minute + 15, 5),
            ])
            with connection:
                connection.executemany(INSERT, [
                    ("Outdoor", now - HIGH_RES_AGE + 15, 6),
                    ("Outdoor", now - HIGH_RES_AGE + 45, 7),
                ])
            store._maintain(connection, now + 3600)
            self.assertIn(("Outdoor", now - HIGH_RES_AGE + 45, 7), self.read_rows(store))
            self.assertNotIn(("Outdoor", now - HIGH_RES_AGE + 15, 6), self.read_rows(store))

    def test_sigterm_flushes_pending_history(self):
        script = """
import ast, atexit, os, signal, sys, threading
from pathlib import Path
from typing import Optional
sys.path.insert(0, str(Path(sys.argv[2]).parent))
STATE_PATH = str(Path(sys.argv[1]) / "state.json")
SCRIPT_DIR = sys.argv[1]
MQTT_ENABLED = False
SIDECAR_ENABLED = True
PUMP_TYPE = "AW"
SV_INSTALLED = 0
filter_fc04_by_type = lambda *_: {"sensor_7": "Outdoor"}
tree = ast.parse(Path(sys.argv[2]).read_text())
nodes = [node for node in tree.body
         if (isinstance(node, ast.FunctionDef) and node.name == "start_optional_features")
         or (isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name)
             and node.targets[0].id == "shutdown_requested")
         or (isinstance(node, ast.Expr) and isinstance(node.value, ast.Call)
             and ast.unparse(node.value.func) == "signal.signal")]
exec(compile(ast.Module(body=nodes, type_ignores=[]), "bridge.py", "exec"))
_, recorder = start_optional_features()
recorder.store.sample({"Outdoor": 12}, timestamp=100)
print("ready", flush=True)
shutdown_requested.wait(10)
"""
        process = subprocess.Popen(
            [sys.executable, "-B", "-c", script, str(self.directory), str(SRC / "bridge/bridge.py")],
            env={**os.environ, "PYTHONPATH": str(SRC), "DVI_HISTORY_DIR": str(self.directory)},
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        )
        try:
            self.assertEqual(process.stdout.readline().strip(), "ready")
            process.send_signal(signal.SIGTERM)
            _, errors = process.communicate(timeout=10)
            self.assertEqual(process.returncode, 0, errors)
            self.assertEqual(self.read_rows(HistoryStore(self.directory)), [("Outdoor", 100, 12)])
        finally:
            if process.poll() is None:
                process.kill()
                process.communicate(timeout=5)
            process.stdout.close()
            process.stderr.close()


class HistoryAPITests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from flask import Flask, jsonify, request
        cls.app = Flask(__name__)
        tree = ast.parse((SRC / "sidecar/webbridge.py").read_text())
        nodes = [
            node for node in tree.body
            if isinstance(node, ast.FunctionDef) and node.name in {"api_history", "_parse_iso_date"}
        ]
        cls.namespace = {
            "app": cls.app, "jsonify": jsonify, "request": request,
            "date": date, "datetime": datetime, "timedelta": timedelta, "time": time,
            "logging": __import__("logging"), "read_history": read_history,
        }
        exec(compile(ast.Module(body=nodes, type_ignores=[]), "webbridge.py", "exec"), cls.namespace)

    def test_api_keeps_response_shape_and_date_filters_with_pending_samples(self):
        with tempfile.TemporaryDirectory(prefix="dvi-history-api-", dir="/tmp") as directory, closing(
            HistoryStore(Path(directory))
        ) as store:
            store.start()
            self.namespace["HISTORY_DIRECTORY"] = Path(directory)
            today = datetime.now().replace(hour=0, minute=0, second=0, microsecond=0)
            yesterday = today - timedelta(days=1)
            store.sample({"Outdoor": -5, "SV F9": 37.5}, timestamp=yesterday.timestamp() + 10)
            store.sample({"Outdoor": -2}, timestamp=yesterday.timestamp() + 20)
            store.sample({"Outdoor": 1}, timestamp=today.timestamp())
            client = self.app.test_client()
            response = client.get("/api/history/outdoor_temp?date=" + yesterday.date().isoformat())
            self.assertEqual(response.status_code, 200)
            self.assertEqual(response.get_json(), {
                "sensor": "outdoor_temp",
                "date": yesterday.date().isoformat(),
                "period": {"start_timestamp": yesterday.timestamp(), "end_timestamp": today.timestamp()},
                "data": [
                    {"timestamp": yesterday.timestamp() + 10, "value": -5},
                    {"timestamp": yesterday.timestamp() + 20, "value": -2},
                ],
            })
            self.assertEqual(client.get("/api/history/unknown").status_code, 404)
            self.assertEqual(client.get("/api/history/outdoor_temp?date=invalid").status_code, 400)
            solar = client.get("/api/history/sv_f9_temp?date=" + yesterday.date().isoformat())
            self.assertEqual(solar.status_code, 200)
            self.assertEqual(solar.get_json()["data"], [
                {"timestamp": yesterday.timestamp() + 10, "value": 37.5},
            ])


if __name__ == "__main__":
    unittest.main()
