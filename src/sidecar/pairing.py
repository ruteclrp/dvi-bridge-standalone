"""Persistent device-code registration; owner information stays on the backend."""
import json
import logging
import os
import subprocess
import threading
import time
from pathlib import Path
from urllib.parse import urlsplit

import requests
from dotenv import dotenv_values

import registration

logger = logging.getLogger(__name__)


class RegistrationPairing:
    def __init__(self):
        self.path = registration.BRIDGE_BASE / "registration_pairing.json"
        self.lock = threading.RLock()
        self.thread = None
        self.data = {}
        if self.path.exists():
            try:
                saved = json.loads(self.path.read_text())
                if not isinstance(saved, dict):
                    raise ValueError("Invalid pairing state")
                if ("device_code" in saved or "registration" in saved) and (
                    not isinstance(saved.get("device_code"), str)
                    or not isinstance(saved.get("expires_at"), (int, float))
                    or not isinstance(saved.get("base_url"), str)
                    or not isinstance(saved.get("pump_id"), str)
                    or ("registration" in saved and not isinstance(saved["registration"], dict))
                ):
                    raise ValueError("Incomplete pairing state")
                self.data = saved
            except (OSError, ValueError):
                logger.exception("Cannot read saved registration state")
                self.data = {"state": "error", "message": "Cannot read saved registration state; check the sidecar logs."}

    def _save(self, **updates):
        with self.lock:
            self.data.update(updates)
            registration.write_private_file(self.path, json.dumps(self.data))

    def status(self):
        with self.lock:
            if registration.DEVICE_REGISTRATION_FILE.exists() and not self.data.get("registration"):
                return {"state": "registered"}
            keys = ("state", "user_code", "verification_uri", "expires_at", "message")
            result = {key: self.data[key] for key in keys if key in self.data}
            result.setdefault("state", "unregistered")
            return result

    def resume(self):
        with self.lock:
            if self.thread and self.thread.is_alive():
                return
            if self.data.get("registration") or (
                self.data.get("device_code") and self.data.get("expires_at", 0) > time.time()
                and self.data.get("state") != "error"
            ):
                self.thread = threading.Thread(target=self._run, daemon=True)
                self.thread.start()

    def start(self):
        with self.lock:
            if registration.DEVICE_REGISTRATION_FILE.exists() and not self.data.get("registration"):
                return self.status()
            if self.thread and self.thread.is_alive():
                return self.status()
            if self.data.get("registration"):
                self.resume()
                return self.status()
            if self.data.get("device_code") and self.data.get("expires_at", 0) > time.time():
                self._save(state="pending", message="")
                self.resume()
                return self.status()
            config = dotenv_values(registration.resolve_env_write_path())
            base_url = (config.get("REGISTRATION_PORTAL_URL") or os.getenv("REGISTRATION_PORTAL_URL", "")).rstrip("/")
            parsed = urlsplit(base_url)
            if parsed.scheme != "https" or not parsed.hostname or parsed.path or parsed.username:
                raise ValueError("Configure REGISTRATION_PORTAL_URL as the HTTPS owner portal origin")
            fabnr = config.get("FABNR") or os.getenv("FABNR")
            if not fabnr:
                raise ValueError("Wait for the bridge to read the pump serial number before registering")
            pump_id = f"pump-{fabnr}"
            version_path = Path(__file__).resolve().parent.parent / "VERSION"
            version = version_path.read_text().strip() if version_path.exists() else "source"
            data = self._request(base_url, "start", {"pump_id": pump_id, "version": version})
            uri = urlsplit(data.get("verification_uri", ""))
            if uri.scheme != "https" or uri.netloc != parsed.netloc or uri.path != "/owner":
                raise ValueError("Backend returned an unexpected owner portal URL")
            if not isinstance(data.get("device_code"), str) or not isinstance(data.get("user_code"), str):
                raise ValueError("Backend returned an invalid pairing code")
            if not isinstance(data.get("expires_in"), int) or not 1 <= data["expires_in"] <= 900:
                raise ValueError("Backend returned an invalid pairing lifetime")
            self.data = {
                "base_url": base_url, "pump_id": pump_id,
                "device_code": data["device_code"], "user_code": data["user_code"],
                "verification_uri": data["verification_uri"],
                "expires_at": time.time() + data["expires_in"],
            }
            self._save(state="pending", message="")
            self.resume()
            return self.status()

    @staticmethod
    def _request(base_url, endpoint, payload):
        response = requests.post(
            f"{base_url}/onboarding/device/{endpoint}", json=payload,
            timeout=210, allow_redirects=False,
        )
        if response.is_redirect:
            raise ValueError("Device pairing is redirected to login; check Cloudflare pairing endpoint policies")
        try:
            data = response.json()
        except requests.exceptions.JSONDecodeError as exc:
            raise ValueError("Registration server did not return JSON; check Cloudflare configuration") from exc
        if not isinstance(data, dict):
            raise ValueError("Invalid registration response")
        if not response.ok:
            detail = data.get("detail")
            raise ValueError(detail if isinstance(detail, str) else "Registration request failed")
        return data

    def _run(self):
        try:
            while not self.data.get("registration"):
                if time.time() >= self.data["expires_at"]:
                    raise ValueError("Registration code expired. Start registration again.")
                time.sleep(5)
                try:
                    data = self._request(
                        self.data["base_url"], "poll", {"device_code": self.data["device_code"]},
                    )
                except (requests.ConnectionError, requests.Timeout):
                    logger.warning("Registration connection unavailable; retrying")
                    self._save(message="Connection unavailable; retrying automatically.")
                    continue
                state = data.get("state")
                if state == "complete":
                    if not isinstance(data.get("registration"), dict):
                        raise ValueError("Backend returned incomplete registration data")
                    self._save(state="installing", registration=data["registration"], message="")
                elif state in {"pending", "provisioning"}:
                    self._save(state=state, message="")
                else:
                    raise ValueError("Unexpected registration status; contact support")
            registration.install_paired_registration(self.data["registration"], self.data["pump_id"])
            try:
                self._request(self.data["base_url"], "ack", {"device_code": self.data["device_code"]})
            except (requests.RequestException, ValueError):
                logger.warning("Registration installed, but credential delivery acknowledgement failed")
            with self.lock:
                self.data = {"state": "registered"}
                self._save()
        except (requests.RequestException, ValueError, OSError, RuntimeError, subprocess.SubprocessError) as exc:
            logger.exception("Bridge registration failed")
            self._save(state="error", message=str(exc))
