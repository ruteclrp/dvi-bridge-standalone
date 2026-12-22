"""
Device channel client for the bridge.
Maintains an outbound WebSocket connection to the backend.
"""
import base64
import json
import os
import threading
import time
import sys
from pathlib import Path
from urllib.parse import urlencode

from dotenv import load_dotenv
import requests
import websocket


ENV_PATHS = [
    Path("/home/dviha/dvi-bridge/.env"),
    Path("/etc/dvi-bridge/.env"),
    Path(__file__).parent / ".env",
]
for env_path in ENV_PATHS:
    if env_path.exists():
        load_dotenv(env_path)
        break

BACKEND_URL = os.getenv("MAKER_BACKEND_URL", "https://your-backend-url.com")
CF_ACCESS_CLIENT_ID = os.getenv("CF_ACCESS_CLIENT_ID", "")
CF_ACCESS_CLIENT_SECRET = os.getenv("CF_ACCESS_CLIENT_SECRET", "")
DEVICE_ID = os.getenv("DEVICE_ID", "")
LOCAL_UI_URL = os.getenv("FLASK_UI_URL", "http://127.0.0.1:5000")
BRIDGE_BASE = Path("/home/dviha/dvi-bridge")
OPEN_REQUEST_FILE = BRIDGE_BASE / "open_request.json"
OPEN_CONFIRM_FILE = BRIDGE_BASE / "open_confirm.json"
OPEN_CLOSE_FILE = BRIDGE_BASE / "open_close.json"
INACTIVITY_TIMEOUT = int(os.getenv("DEVICE_CHANNEL_INACTIVITY_TIMEOUT", "120"))
INACTIVITY_CHECK_INTERVAL = int(os.getenv("DEVICE_CHANNEL_INACTIVITY_CHECK", "5"))
OPEN_REQUEST_RESET_STATUSES = {"off", "reset", "timeout", "expired", "cancelled", "canceled", "closed"}

_ws_lock = threading.Lock()
_ws_instance = None
_confirm_thread_started = False
_watchdog_thread_started = False
_last_activity_lock = threading.Lock()
_last_activity_ts = time.time()


def _mark_activity() -> None:
    global _last_activity_ts
    with _last_activity_lock:
        _last_activity_ts = time.time()


def get_pump_id() -> str:
    fabnr = os.getenv("FABNR")
    if fabnr:
        return f"pump-{fabnr}"
    return "pump-unknown"


def build_ws_url(device_id: str) -> str:
    base = BACKEND_URL.rstrip("/")
    if base.startswith("https://"):
        base = "wss://" + base[len("https://"):]
    elif base.startswith("http://"):
        base = "ws://" + base[len("http://"):]
    query = urlencode({"device_id": device_id})
    return f"{base}/device/channel?{query}"


def send_periodic_ping(ws: websocket.WebSocketApp, interval: int) -> None:
    while True:
        time.sleep(interval)
        try:
            ws.send(json.dumps({"type": "ping", "ts": int(time.time())}))
        except Exception:
            break


def _monitor_inactivity() -> None:
    while True:
        time.sleep(INACTIVITY_CHECK_INTERVAL)
        with _ws_lock:
            ws = _ws_instance
        if ws is None:
            continue
        with _last_activity_lock:
            last_ts = _last_activity_ts
        if time.time() - last_ts <= INACTIVITY_TIMEOUT:
            continue
        print("Device channel watchdog: no activity, forcing restart")
        try:
            ws.close()
        except Exception:
            pass
        time.sleep(2)
        sys.exit(1)


def on_open(ws: websocket.WebSocketApp) -> None:
    global _confirm_thread_started
    global _ws_instance
    global _watchdog_thread_started
    device_id = ws.device_id
    hello = {
        "type": "hello",
        "device_id": device_id,
        "pump_id": get_pump_id(),
        "version": "1.0.0",
    }
    ws.send(json.dumps(hello))
    with _ws_lock:
        _ws_instance = ws
    _mark_activity()
    threading.Thread(target=send_periodic_ping, args=(ws, 30), daemon=True).start()
    if not _confirm_thread_started:
        _confirm_thread_started = True
        threading.Thread(target=_monitor_open_confirm, daemon=True).start()
    if not _watchdog_thread_started:
        _watchdog_thread_started = True
        threading.Thread(target=_monitor_inactivity, daemon=True).start()


def on_message(ws: websocket.WebSocketApp, message: str) -> None:
    _mark_activity()
    try:
        payload = json.loads(message)
    except json.JSONDecodeError:
        return
    msg_type = str(payload.get("type") or "").lower()
    if msg_type == "ping":
        ws.send(json.dumps({"type": "pong", "ts": int(time.time())}))
        return
    if msg_type in {"open_request", "openrequest"}:
        status = str(payload.get("status") or "").strip().lower()
        pending = payload.get("pending")
        active = payload.get("active")

        is_pending = pending is True or active is True or status == "pending"
        is_reset = pending is False or active is False or status in OPEN_REQUEST_RESET_STATUSES

        if is_pending:
            _write_open_request(get_pump_id())
            return
        if is_reset:
            _clear_open_state()
            return

        _write_open_request(get_pump_id())
        return
    if msg_type in {"open_request_reset", "openrequest_reset", "open_request_timeout", "openrequest_timeout"}:
        _clear_open_state()
        return
    if msg_type == "proxy_request":
        threading.Thread(target=_handle_proxy_request, args=(ws, payload), daemon=True).start()


def _sanitize_request_headers(headers: dict) -> dict:
    filtered = {}
    for key, value in (headers or {}).items():
        key_lower = str(key).lower()
        if key_lower in {"host", "content-length", "connection", "accept-encoding", "transfer-encoding"}:
            continue
        filtered[str(key)] = str(value)
    return filtered


def _sanitize_response_headers(headers: dict) -> dict:
    filtered = {}
    for key, value in (headers or {}).items():
        key_lower = str(key).lower()
        if key_lower in {"content-length", "connection", "transfer-encoding"}:
            continue
        filtered[str(key)] = str(value)
    return filtered


def _handle_proxy_request(ws: websocket.WebSocketApp, payload: dict) -> None:
    req_id = payload.get("id")
    if not req_id:
        return

    method = payload.get("method", "GET")
    path = payload.get("path", "/")
    headers = _sanitize_request_headers(payload.get("headers", {}))
    body_b64 = payload.get("body_b64", "") or ""
    body = base64.b64decode(body_b64) if body_b64 else b""

    url = f"{LOCAL_UI_URL.rstrip('/')}{path}"
    try:
        response = requests.request(
            method,
            url,
            headers=headers,
            data=body,
            timeout=10,
        )
        resp_body_b64 = base64.b64encode(response.content).decode("ascii")
        resp_payload = {
            "type": "proxy_response",
            "id": req_id,
            "status": response.status_code,
            "headers": _sanitize_response_headers(dict(response.headers)),
            "body_b64": resp_body_b64,
        }
    except Exception as exc:
        resp_payload = {
            "type": "proxy_response",
            "id": req_id,
            "status": 502,
            "headers": {"Content-Type": "text/plain"},
            "body_b64": base64.b64encode(str(exc).encode("utf-8")).decode("ascii"),
        }

    try:
        ws.send(json.dumps(resp_payload))
    except Exception:
        return


def on_error(ws: websocket.WebSocketApp, error: Exception) -> None:
    print(f"Device channel error: {error}")


def on_close(ws: websocket.WebSocketApp, status_code, msg) -> None:
    global _ws_instance
    print(f"Device channel closed: {status_code} {msg}")
    with _ws_lock:
        if _ws_instance is ws:
            _ws_instance = None


def on_pong(ws: websocket.WebSocketApp, _message: str) -> None:
    _mark_activity()


def _write_open_request(pump_id: str) -> None:
    payload = {
        "pending": True,
        "pump_id": pump_id,
        "requested_at": int(time.time()),
    }
    try:
        BRIDGE_BASE.mkdir(parents=True, exist_ok=True)
        OPEN_REQUEST_FILE.write_text(json.dumps(payload))
    except Exception:
        return


def _clear_open_request() -> None:
    try:
        if OPEN_REQUEST_FILE.exists():
            OPEN_REQUEST_FILE.unlink()
    except Exception:
        return


def _clear_open_state() -> None:
    _clear_open_request()
    try:
        OPEN_CONFIRM_FILE.unlink(missing_ok=True)
    except Exception:
        return


def _monitor_open_confirm() -> None:
    while True:
        time.sleep(0.5)
        try:
            if OPEN_CLOSE_FILE.exists():
                payload = json.loads(OPEN_CLOSE_FILE.read_text())
                pump_id = payload.get("pump_id") or get_pump_id()
                with _ws_lock:
                    ws = _ws_instance
                if ws is not None:
                    ws.send(json.dumps({"type": "open_closed", "pump_id": pump_id}))
                OPEN_CLOSE_FILE.unlink(missing_ok=True)

            if not OPEN_CONFIRM_FILE.exists():
                continue
            payload = json.loads(OPEN_CONFIRM_FILE.read_text())
            pump_id = payload.get("pump_id") or get_pump_id()
            with _ws_lock:
                ws = _ws_instance
            if ws is None:
                continue
            ws.send(json.dumps({"type": "open_confirmed", "pump_id": pump_id}))
            _clear_open_request()
        except Exception:
            continue


def main() -> None:
    device_id = DEVICE_ID or get_pump_id()
    if not CF_ACCESS_CLIENT_ID or not CF_ACCESS_CLIENT_SECRET:
        print("Missing CF Access device credentials in .env")
        return

    ws_url = build_ws_url(device_id)
    headers = [
        f"CF-Access-Client-Id: {CF_ACCESS_CLIENT_ID}",
        f"CF-Access-Client-Secret: {CF_ACCESS_CLIENT_SECRET}",
    ]

    ws = websocket.WebSocketApp(
        ws_url,
        header=headers,
        on_open=on_open,
        on_message=on_message,
        on_error=on_error,
        on_close=on_close,
        on_pong=on_pong,
    )
    ws.device_id = device_id

    while True:
        ws.run_forever(ping_interval=30, ping_timeout=10)
        time.sleep(5)


if __name__ == "__main__":
    main()
