"""
Device heartbeat client for RPi sidecar.
Sends periodic keep-alive to Maker backend to update last_seen (and optional status).
"""
import argparse
import json
import os
import sys
from pathlib import Path
from typing import Optional

import requests
from dotenv import load_dotenv

# -----------------------------------------------------------------------------
# Environment loading
# -----------------------------------------------------------------------------
ENV_PATHS = [
    Path("/home/dviha/dvi-bridge/.env"),
    Path("/etc/dvi-bridge/.env"),
    Path(__file__).parent / ".env",
]
for env_path in ENV_PATHS:
    if env_path.exists():
        load_dotenv(env_path)
        break

# Configuration - loaded from .env file
BACKEND_URL = os.getenv("MAKER_BACKEND_URL", "https://your-backend-url.com")
HEARTBEAT_BASE_URL = os.getenv("HEARTBEAT_BASE_URL", BACKEND_URL)
CF_ACCESS_CLIENT_ID = os.getenv("CF_ACCESS_CLIENT_ID", "")
CF_ACCESS_CLIENT_SECRET = os.getenv("CF_ACCESS_CLIENT_SECRET", "")
HEARTBEAT_STATE_PATH = os.getenv("HEARTBEAT_STATE_PATH", "")

RUNTIME_ROOT = Path("/home/dviha/dvi-bridge")
RUNTIME_CURRENT = RUNTIME_ROOT / "current"

STATE_PATHS = [
    Path(HEARTBEAT_STATE_PATH) if HEARTBEAT_STATE_PATH else None,
    RUNTIME_ROOT / "state.json",
    RUNTIME_ROOT / "bridge" / "state.json",
    RUNTIME_CURRENT / "state.json",
    RUNTIME_CURRENT / "bridge" / "state.json",
    Path.cwd() / "state.json",
    Path(__file__).resolve().parent.parent / "bridge" / "state.json",
    Path(__file__).resolve().parent.parent / "state.json",
]


def get_pump_id() -> str:
    """
    Get the pump serial number (FABNR) from .env file.
    The FABNR is read from the heatpump by read_static_values_modbustk.py.
    """
    fabnr = os.getenv("FABNR")
    if fabnr:
        return f"pump-{fabnr}"

    print("⚠️  Warning: FABNR not found in .env file")
    print("   Run: sudo python3 /home/dviha/dvi-bridge/read_static_values_modbustk.py")
    return "pump-unknown"


def _load_state_snapshot() -> tuple[Optional[dict], Optional[Path]]:
    newest_state: Optional[dict] = None
    newest_path: Optional[Path] = None
    newest_mtime = -1.0

    for path in STATE_PATHS:
        if not path:
            continue
        try:
            if not path.exists() or not path.is_file():
                continue
            mtime = path.stat().st_mtime
            state = json.loads(path.read_text())
            if mtime > newest_mtime:
                newest_state = state
                newest_path = path
                newest_mtime = mtime
        except Exception:
            continue

    return newest_state, newest_path


def _load_state() -> Optional[dict]:
    state, _ = _load_state_snapshot()
    return state


def _normalize_text(value: object) -> str:
    return str(value).strip().lower().replace("_", " ")


def _parse_int(value: object) -> Optional[int]:
    if isinstance(value, bool):
        return int(value)
    if isinstance(value, int):
        return value
    if isinstance(value, float):
        return int(value)

    text = _normalize_text(value)
    if not text:
        return None

    try:
        return int(text)
    except ValueError:
        return None


def _heatpump_on(state: dict) -> bool:
    value = state.get("write_registers", {}).get("heatpump_state")
    parsed = _parse_int(value)
    if parsed is not None:
        return parsed == 4

    text = _normalize_text(value)
    return text in {"on", "running", "active", "heatpump on"}


def _sumalarm_ok(state: dict) -> bool:
    value = state.get("coils", {}).get("Sum alarm failure")
    parsed = _parse_int(value)
    if parsed is not None:
        return parsed == 0

    text = _normalize_text(value)
    if text in {"0", "off", "false", "normal", "ok", "clear", "no alarm"}:
        return True
    if text in {"1", "on", "true", "alarm", "failure", "sum alarm failure"}:
        return False
    return False


def _build_status_bits(state: Optional[dict] = None) -> str:
    # bit0=bridge up, bit1=heatpump on, bit2=sumalarm ok
    state = state or _load_state() or {}
    heatpump_on = _heatpump_on(state)
    sumalarm_ok = _sumalarm_ok(state)
    bits = (1 << 0) | (int(heatpump_on) << 1) | (int(sumalarm_ok) << 2)
    return f"{bits:03b}"


def send_heartbeat(status: Optional[str]) -> bool:
    pump_id = get_pump_id()
    state, state_path = _load_state_snapshot()
    status_bits = _build_status_bits(state)
    state = state or {}
    heatpump_state = state.get("write_registers", {}).get("heatpump_state")
    sum_alarm = state.get("coils", {}).get("Sum alarm failure")
    if not CF_ACCESS_CLIENT_ID or not CF_ACCESS_CLIENT_SECRET:
        print("✗ Missing CF Access credentials in .env")
        print("  Set CF_ACCESS_CLIENT_ID and CF_ACCESS_CLIENT_SECRET")
        return False
    payload = {"pump_id": pump_id, "status_bits": status_bits}
    if status:
        payload["status"] = status

    print(
        "Heartbeat payload: "
        f"pump_id={pump_id} status_bits={status_bits} "
        f"heatpump_state={heatpump_state!r} sum_alarm_failure={sum_alarm!r} "
        f"state_path={state_path or 'none'}"
    )

    try:
        base_url = HEARTBEAT_BASE_URL.rstrip("/")
        response = requests.post(
            f"{base_url}/device/heartbeat",
            headers={
                "Authorization": f"Bearer {CF_ACCESS_CLIENT_SECRET}",
                "CF-Access-Client-Id": CF_ACCESS_CLIENT_ID,
                "CF-Access-Client-Secret": CF_ACCESS_CLIENT_SECRET,
                "Content-Type": "application/json",
            },
            json=payload,
            timeout=15,
        )

        if response.status_code == 200:
            print(f"✓ Heartbeat sent for {pump_id}")
            return True

        print(f"✗ Heartbeat failed: {response.status_code}")
        print(f"  Response: {response.text}")
        return False

    except requests.exceptions.RequestException as e:
        print(f"✗ Heartbeat error: {str(e)}")
        return False


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Send heartbeat to Maker backend")
    parser.add_argument("--status", help="Optional status to report (e.g. online)")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    ok = send_heartbeat(args.status)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
