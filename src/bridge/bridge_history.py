"""Optional sensor history and daily consumption recording."""

import json
import logging
import os
import tempfile
from datetime import datetime
from pathlib import Path
from typing import Iterable

from history_store import HistoryStore


SAMPLE_INTERVAL = 15
USAGE_RETENTION_DAYS = 400


def _safe_int(value):
    try:
        return int(round(float(value)))
    except (TypeError, ValueError):
        return None


def _safe_energy(value):
    try:
        return round(float(value), 1)
    except (TypeError, ValueError):
        return None


def save_daily_usage_snapshot(path: Path, inputs: dict, writes: dict, now: float) -> None:
    snapshot = {
        "comp_hours": _safe_int(writes.get("comp_hours")),
        "vv_hours": _safe_int(writes.get("vv_hours")),
        "heating_hours": _safe_int(writes.get("heating_hours")),
        "em23_energy": _safe_energy(inputs.get("em23_energy")),
    }
    if all(value is None for value in snapshot.values()):
        return
    try:
        history = json.loads(path.read_text())
    except FileNotFoundError:
        history = {}
    if not isinstance(history, dict):
        raise ValueError(f"Invalid daily usage history in {path}")

    now_dt = datetime.fromtimestamp(now)
    date_key = now_dt.strftime("%Y-%m-%d")
    existing = history.get(date_key)
    if isinstance(existing, dict) and "first" not in existing and "latest" not in existing:
        previous = {
            "comp_hours": _safe_int(existing.get("comp_hours")),
            "vv_hours": _safe_int(existing.get("vv_hours")),
            "heating_hours": _safe_int(existing.get("heating_hours")),
            "em23_energy": _safe_energy(existing.get("em23_energy")),
        }
        existing = {
            "first": dict(previous), "latest": dict(previous),
            "updated_at": int(existing.get("updated_at") or now), "hourly": {},
        }
    if not isinstance(existing, dict) or "first" not in existing or "latest" not in existing:
        history[date_key] = {
            "first": dict(snapshot), "latest": dict(snapshot), "updated_at": int(now),
            "hourly": {now_dt.strftime("%H"): dict(snapshot)},
        }
    else:
        updated_at = existing.get("updated_at")
        should_update = True
        if updated_at:
            try:
                previous_dt = datetime.fromtimestamp(int(updated_at))
                should_update = previous_dt.strftime("%Y-%m-%d-%H") != now_dt.strftime("%Y-%m-%d-%H")
            except (TypeError, ValueError, OverflowError, OSError):
                logging.warning("Invalid daily usage timestamp in %s: %r", path, updated_at)
        if should_update:
            existing["latest"] = dict(snapshot)
            existing["updated_at"] = int(now)
            hourly = existing.get("hourly") if isinstance(existing.get("hourly"), dict) else {}
            hourly[now_dt.strftime("%H")] = dict(snapshot)
            existing["hourly"] = hourly
        history[date_key] = existing

    for key in sorted(history)[:-USAGE_RETENTION_DAYS]:
        del history[key]
    temporary_path = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as temporary:
            temporary_path = Path(temporary.name)
            json.dump(history, temporary)
        os.replace(temporary_path, path)
    finally:
        if temporary_path is not None:
            temporary_path.unlink(missing_ok=True)


class BridgeHistory:
    def __init__(self, directory: Path, bridge_directory: Path, *,
                 pump_type: str, sensor_labels: Iterable[str]) -> None:
        self.store = HistoryStore(
            directory, legacy_file=bridge_directory / "sensor_history.json",
        )
        self.usage_file = bridge_directory / "meter_usage_daily.json"
        self.pump_type = pump_type
        self.sensor_labels = tuple(sensor_labels)
        self.last_sample = 0.0

    def start(self) -> None:
        self.store.start()

    def record(self, inputs: dict, writes: dict, coils: dict, now: float) -> None:
        if now - self.last_sample < SAMPLE_INTERVAL:
            return
        sensors = {label: inputs[label] for label in self.sensor_labels
                   if inputs.get(label) is not None}
        source_coil = "4-way valve defrost" if self.pump_type == "AW" else "Circ. pump geothermal"
        if source_coil in coils:
            sensors["Defrost"] = 1 if coils[source_coil] else 0
        if "Heating element" in coils:
            sensors["Aux heating"] = 1 if coils["Heating element"] else 0
        if sensors:
            try:
                self.store.sample(sensors)
            except BufferError:
                logging.exception("Sensor history sample dropped because persistence is falling behind")
        save_daily_usage_snapshot(self.usage_file, inputs, writes, now)
        self.last_sample = now

    def close(self) -> None:
        self.store.close()
