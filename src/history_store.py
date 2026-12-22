"""Batched sensor history shared by the bridge and its local sidecar."""

import json
import logging
import math
import socket
import socketserver
import sqlite3
import threading
import time
from contextlib import closing
from pathlib import Path
from typing import Optional


LOG = logging.getLogger(__name__)
MAX_AGE = 30 * 86400
HIGH_RES_AGE = 48 * 3600
FLUSH_INTERVAL = 300
MAINTENANCE_INTERVAL = 3600
CHECKPOINT_INTERVAL = 1800
MAX_PENDING_POINTS = 4096
INSERT = (
    "INSERT INTO samples (sensor, timestamp, value) VALUES (?, ?, ?) "
    "ON CONFLICT(sensor, timestamp) DO UPDATE SET value = excluded.value "
    "WHERE samples.value != excluded.value"
)
INSERT_SENSOR = "INSERT INTO sensors (sensor) VALUES (?) ON CONFLICT(sensor) DO NOTHING"


def _read_database(connection: sqlite3.Connection, sensor: str,
                   start: float, end: float) -> dict:
    points = connection.execute(
        "SELECT timestamp, value FROM samples "
        "WHERE sensor = ? AND timestamp >= ? AND timestamp < ? ORDER BY timestamp",
        (sensor, start, end),
    ).fetchall()
    available = [row[0] for row in connection.execute("SELECT sensor FROM sensors ORDER BY sensor")]
    return {
        "data": [{"timestamp": timestamp, "value": value} for timestamp, value in points],
        "available": available,
    }


def read_history(directory: Path, sensor: str, start: float, end: float) -> Optional[dict]:
    """Include pending samples when running; otherwise read committed history."""
    directory = Path(directory)
    if not directory.is_absolute():
        raise ValueError("DVI_HISTORY_DIR must be an absolute path")
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(3)
        try:
            client.connect(str(directory / "sensor_history.sock"))
        except (FileNotFoundError, ConnectionRefusedError):
            LOG.warning("History bridge unavailable; reading committed history only")
        else:
            client.sendall(json.dumps({"sensor": sensor, "start": start, "end": end}).encode() + b"\n")
            with client.makefile("rb") as response:
                payload = response.readline(2 * 1024 * 1024)
            result = json.loads(payload)
            if "error" in result:
                raise RuntimeError(result["error"])
            return result

    database = directory / "sensor_history.sqlite3"
    if not database.exists():
        return None
    with closing(sqlite3.connect(database.resolve().as_uri() + "?mode=ro", uri=True)) as connection:
        return _read_database(connection, sensor, start, end)


class _HistoryHandler(socketserver.StreamRequestHandler):
    server: "_HistoryServer"

    def handle(self) -> None:
        self.request.settimeout(3)
        try:
            request = json.loads(self.rfile.readline(4096))
            sensor = request["sensor"]
            start = float(request["start"])
            end = float(request["end"])
            if (not isinstance(sensor, str) or not sensor or len(sensor) > 128
                    or not math.isfinite(start) or not math.isfinite(end)
                    or not 0 <= end - start <= 25 * 3600):
                raise ValueError("Invalid history query")
            response = self.server.store.query(sensor, start, end)
        except (KeyError, TypeError, ValueError, OSError, sqlite3.Error) as error:
            LOG.exception("Local history query failed")
            response = {"error": str(error)}
        try:
            self.wfile.write(json.dumps(response).encode() + b"\n")
        except OSError:
            LOG.exception("Could not send local history response")


class _HistoryServer(socketserver.UnixStreamServer):
    def __init__(self, path: Path, store: "HistoryStore") -> None:
        self.store = store
        super().__init__(str(path), _HistoryHandler)


class HistoryStore:
    def __init__(self, directory: Path, legacy_file: Optional[Path] = None) -> None:
        self.directory = Path(directory)
        if not self.directory.is_absolute():
            raise ValueError("DVI_HISTORY_DIR must be an absolute path")
        self.database = self.directory / "sensor_history.sqlite3"
        self.socket_path = self.directory / "sensor_history.sock"
        self.legacy_file = legacy_file
        self._pending: list[tuple[str, float, float]] = []
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._worker: Optional[threading.Thread] = None
        self._server: Optional[_HistoryServer] = None
        self._server_thread: Optional[threading.Thread] = None

    def _connect(self) -> sqlite3.Connection:
        connection = sqlite3.connect(str(self.database), timeout=5)
        try:
            connection.execute("PRAGMA journal_mode=WAL")
            connection.execute("PRAGMA synchronous=FULL")
            connection.execute("PRAGMA wal_autocheckpoint=0")
            connection.execute("PRAGMA cache_size=-2048")
        except sqlite3.Error:
            connection.close()
            raise
        return connection

    def start(self) -> None:
        self.directory.mkdir(parents=True, exist_ok=True)
        # Refuse a second owner, but recover the socket left by an interrupted bridge.
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as probe:
            try:
                probe.connect(str(self.socket_path))
            except FileNotFoundError:
                pass
            except ConnectionRefusedError:
                self.socket_path.unlink()
            else:
                raise RuntimeError("Another history bridge is already running")
        self._server = _HistoryServer(self.socket_path, self)
        try:
            with closing(self._connect()) as connection:
                with connection:
                    connection.execute(
                        "CREATE TABLE IF NOT EXISTS sensors (sensor TEXT PRIMARY KEY) WITHOUT ROWID"
                    )
                    connection.execute(
                        "CREATE TABLE IF NOT EXISTS samples ("
                        "sensor TEXT NOT NULL, timestamp REAL NOT NULL, value REAL NOT NULL, "
                        "PRIMARY KEY (sensor, timestamp)) WITHOUT ROWID"
                    )
                    connection.execute("CREATE INDEX IF NOT EXISTS samples_time ON samples(timestamp)")
                    connection.execute(
                        "CREATE TABLE IF NOT EXISTS metadata (key TEXT PRIMARY KEY, value TEXT NOT NULL)"
                    )
                self._migrate(connection)
                self._maintain(connection, time.time())
        except (OSError, ValueError, TypeError, KeyError, sqlite3.Error):
            self._server.server_close()
            self.socket_path.unlink(missing_ok=True)
            self._server = None
            raise
        self._worker = threading.Thread(target=self._run, name="history-writer", daemon=True)
        self._server_thread = threading.Thread(
            target=self._server.serve_forever,
            kwargs={"poll_interval": 0.1},
            name="history-reader", daemon=True,
        )
        self._worker.start()
        self._server_thread.start()

    def _migrate(self, connection: sqlite3.Connection) -> None:
        if connection.execute("SELECT 1 FROM metadata WHERE key = 'legacy_imported'").fetchone():
            return
        with connection:
            if self.legacy_file is not None and self.legacy_file.exists():
                # This one-time import leaves the JSON untouched as a recovery copy.
                with self.legacy_file.open() as source:
                    history = json.load(source)
                if not isinstance(history, dict):
                    raise ValueError("Legacy sensor history must be a JSON object")
                cutoff = time.time() - MAX_AGE
                for sensor, points in history.items():
                    connection.execute(INSERT_SENSOR, (sensor,))
                    connection.executemany(INSERT, (
                        (sensor, float(point["timestamp"]), float(point["value"]))
                        for point in points if point["timestamp"] > cutoff
                    ))
                LOG.info("Imported legacy sensor history from %s", self.legacy_file)
            connection.execute("INSERT INTO metadata VALUES ('legacy_imported', '1')")

    def sample(self, sensors: dict, timestamp: Optional[float] = None) -> None:
        if timestamp is None:
            timestamp = time.time()
        points = [(sensor, timestamp, float(value)) for sensor, value in sensors.items()]
        with self._lock:
            if self._stop.is_set():
                raise RuntimeError("History store is closed")
            if len(self._pending) + len(points) > MAX_PENDING_POINTS:
                raise BufferError("History buffer full; sample not recorded (check storage errors)")
            self._pending.extend(points)

    def _flush(self, connection: sqlite3.Connection) -> None:
        with self._lock:
            batch = list(self._pending)
        if not batch:
            return
        with connection:
            connection.executemany(INSERT_SENSOR, [(name,) for name in sorted({p[0] for p in batch})])
            connection.executemany(INSERT, batch)
        # Keep in-flight points visible to chart queries until the commit succeeds.
        with self._lock:
            del self._pending[:len(batch)]

    def query(self, sensor: str, start: float, end: float) -> dict:
        # Snapshot before reading SQLite so a concurrent commit cannot hide samples.
        with self._lock:
            pending = list(self._pending)
        with closing(sqlite3.connect(self.database.resolve().as_uri() + "?mode=ro", uri=True)) as connection:
            result = _read_database(connection, sensor, start, end)
        points = {point["timestamp"]: point["value"] for point in result["data"]}
        available = set(result["available"])
        for name, timestamp, value in pending:
            available.add(name)
            if name == sensor and start <= timestamp < end:
                points[timestamp] = value
        result["available"] = sorted(available)
        result["data"] = [
            {"timestamp": timestamp, "value": value}
            for timestamp, value in sorted(points.items())
        ]
        return result

    def _maintain(self, connection: sqlite3.Connection, now: float) -> None:
        cutoff = now - MAX_AGE
        while True:
            with connection:
                deleted = connection.execute(
                    "DELETE FROM samples WHERE (sensor, timestamp) IN "
                    "(SELECT sensor, timestamp FROM samples WHERE timestamp <= ? LIMIT 2000)",
                    (cutoff,),
                ).rowcount
            if deleted < 2000:
                break

        # Process complete minute buckets in hour-sized transactions. Remember the
        # frontier so old, already compacted history is not rescanned every hour.
        compact_before = int((now - HIGH_RES_AGE) // 60) * 60
        row = connection.execute(
            "SELECT value FROM metadata WHERE key = 'compacted_before'"
        ).fetchone()
        if row is None:
            earliest = connection.execute("SELECT MIN(timestamp) FROM samples").fetchone()[0]
            start = compact_before if earliest is None else int(earliest // 60) * 60
        else:
            start = int(row[0])
        start = max(start, int(cutoff // 60) * 60)
        while start < compact_before:
            end = min(start + 3600, compact_before)
            with connection:
                connection.execute(
                    "DELETE FROM samples WHERE timestamp >= ? AND timestamp < ? "
                    "AND (sensor, timestamp) NOT IN "
                    "(SELECT sensor, MAX(timestamp) FROM samples "
                    "WHERE timestamp >= ? AND timestamp < ? "
                    "GROUP BY sensor, CAST(timestamp / 60 AS INTEGER))",
                    (start, end, start, end),
                )
                connection.execute(
                    "INSERT OR REPLACE INTO metadata VALUES ('compacted_before', ?)", (str(end),)
                )
            start = end

    def _checkpoint(self, connection: sqlite3.Connection) -> None:
        busy, _, _ = connection.execute("PRAGMA wal_checkpoint(TRUNCATE)").fetchone()
        if busy:
            LOG.warning("History checkpoint deferred by an active reader")

    def _run(self) -> None:
        connection = None
        while connection is None:
            try:
                connection = self._connect()
            except sqlite3.Error:
                LOG.exception("Could not open history database; retrying in 30 seconds")
                if self._stop.wait(30):
                    return
        try:
            with closing(connection):
                last_maintenance = last_checkpoint = time.monotonic()
                delay = FLUSH_INTERVAL
                while True:
                    stopping = self._stop.wait(delay)
                    try:
                        self._flush(connection)
                        now = time.monotonic()
                        if now - last_maintenance >= MAINTENANCE_INTERVAL:
                            self._maintain(connection, time.time())
                            last_maintenance = now
                        wal = Path(str(self.database) + "-wal")
                        if (stopping or now - last_checkpoint >= CHECKPOINT_INTERVAL
                                or (wal.exists() and wal.stat().st_size >= 4 * 1024 * 1024)):
                            self._checkpoint(connection)
                            last_checkpoint = now
                        delay = FLUSH_INTERVAL
                    except (OSError, sqlite3.Error):
                        LOG.exception("History persistence failed; pending samples retained")
                        delay = 30
                    if stopping:
                        break
        except (OSError, sqlite3.Error):
            LOG.exception("History writer stopped unexpectedly")

    def close(self) -> None:
        if self._stop.is_set():
            return
        self._stop.set()
        if self._worker is not None:
            self._worker.join(timeout=25)
            if self._worker.is_alive():
                LOG.error("History writer did not finish before shutdown timeout")
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self.socket_path.unlink(missing_ok=True)
        with self._lock:
            if self._pending:
                LOG.error("History shutdown left %d uncommitted points", len(self._pending))
