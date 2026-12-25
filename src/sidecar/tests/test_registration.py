import json
import os
import stat
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import requests

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import registration
from pairing import RegistrationPairing


class RegistrationTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.env = self.root / ".env"
        self.env.write_text("FABNR=12345\nREGISTRATION_PORTAL_URL=https://register.example.test\nMQTT_PASS=keep-existing\n")
        for attribute, value in {
            "BRIDGE_BASE": self.root, "ENV_PATHS": [self.env],
            "DEVICE_REGISTRATION_FILE": self.root / "device_registration.json",
            "TUNNEL_CONFIG_FILE": self.root / "tunnel_config.json",
            "CLOUDFLARED_CONFIG_DIR": self.root / "cloudflared",
        }.items():
            patcher = patch.object(registration, attribute, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        user = patch("registration.os.geteuid", return_value=501)
        user.start()
        self.addCleanup(user.stop)
        self.session = {
            "device_code": "private-device-code-" + "a" * 24,
            "user_code": "ABCD-EFGH", "expires_in": 900, "interval": 5,
            "verification_uri": "https://register.example.test/owner",
        }

    def begin(self):
        manager = RegistrationPairing()
        with patch.object(manager, "_request", return_value=self.session), patch.object(manager, "resume"):
            status = manager.start()
        return manager, status

    def test_pairing_state_is_private_persistent_and_public_status_excludes_device_code(self):
        manager, status = self.begin()
        self.assertEqual(status["user_code"], "ABCD-EFGH")
        self.assertNotIn("device_code", status)
        self.assertEqual(stat.S_IMODE(manager.path.stat().st_mode), 0o600)
        resumed = RegistrationPairing()
        self.assertEqual(resumed.data["device_code"], self.session["device_code"])
        with patch.object(resumed, "_request") as request, patch.object(resumed, "resume"):
            resumed.start()
        request.assert_not_called()

    def test_corrupt_pairing_state_reports_error_without_disabling_local_ui(self):
        (self.root / "registration_pairing.json").write_text("{invalid")
        with self.assertLogs("pairing", level="ERROR"):
            manager = RegistrationPairing()
        self.assertEqual(manager.status()["state"], "error")
        self.assertIn("saved registration state", manager.status()["message"])

    def test_approved_credentials_are_installed_before_ack_and_removed_from_pairing_file(self):
        manager, _ = self.begin()
        credentials = {"device_id": "pump-12345", "tunnel_token": "private-token"}
        events = []
        def backend(base, endpoint, payload):
            events.append(endpoint)
            return {"state": "complete", "registration": credentials} if endpoint == "poll" else {"state": "delivered"}
        def install(data, pump_id):
            self.assertEqual(data, credentials)
            self.assertEqual(pump_id, "pump-12345")
            self.assertEqual(json.loads(manager.path.read_text())["registration"], credentials)
            events.append("install")
        with patch("pairing.time.sleep"), patch.object(manager, "_request", side_effect=backend), \
             patch.object(registration, "install_paired_registration", side_effect=install):
            manager._run()
        self.assertEqual(events, ["poll", "install", "ack"])
        self.assertEqual(json.loads(manager.path.read_text()), {"state": "registered"})

    def test_install_failure_retains_credentials_for_retry_without_reprovisioning(self):
        manager, _ = self.begin()
        manager._save(registration={"device_id": "pump-12345"})
        with patch.object(registration, "install_paired_registration", side_effect=RuntimeError("Tunnel unavailable")), \
             self.assertLogs("pairing", level="ERROR"):
            manager._run()
        self.assertEqual(manager.status()["state"], "error")
        self.assertNotIn("registration", manager.status())
        resumed = RegistrationPairing()
        with patch.object(registration, "install_paired_registration") as install, \
             patch.object(resumed, "_request", return_value={"state": "delivered"}) as backend:
            resumed._run()
        install.assert_called_once()
        self.assertEqual(backend.call_args.args[1], "ack")
        self.assertEqual(resumed.status()["state"], "registered")

    def test_network_failure_retries_without_losing_pairing(self):
        manager, _ = self.begin()
        with patch("pairing.time.sleep"), patch.object(manager, "_request", side_effect=[
            requests.ConnectionError("offline"),
            {"state": "complete", "registration": {"device_id": "pump-12345"}},
            {"state": "delivered"},
        ]), patch.object(registration, "install_paired_registration"), self.assertLogs("pairing", level="WARNING"):
            manager._run()
        self.assertEqual(manager.status()["state"], "registered")

    def test_invalid_portal_serial_and_expired_session_fail_explicitly(self):
        self.env.write_text("REGISTRATION_PORTAL_URL=http://insecure.example.test\nFABNR=123\n")
        with self.assertRaisesRegex(ValueError, "HTTPS"):
            RegistrationPairing().start()
        self.env.write_text("REGISTRATION_PORTAL_URL=https://register.example.test\n")
        with patch.dict(os.environ, {"FABNR": ""}), self.assertRaisesRegex(ValueError, "serial"):
            RegistrationPairing().start()
        manager, _ = self.begin_with_config()
        manager.data["expires_at"] = 0
        with patch.object(manager, "_request") as backend, self.assertLogs("pairing", level="ERROR"):
            manager._run()
        backend.assert_not_called()
        self.assertEqual(manager.status()["state"], "error")

    def begin_with_config(self):
        self.env.write_text("REGISTRATION_PORTAL_URL=https://register.example.test\nFABNR=12345\n")
        return self.begin()

    def test_environment_update_preserves_existing_configuration_and_secures_files(self):
        registration.apply_registration_response({
            "device_id": "pump-12345", "cf_access_client_secret": "device-secret",
            "owner_access_aud": "owner-aud", "cf_access_team_url": "https://team.cloudflareaccess.com",
        })
        text = self.env.read_text()
        self.assertIn("MQTT_PASS=keep-existing", text)
        self.assertIn("CF_ACCESS_CLIENT_SECRET=device-secret", text)
        self.assertIn("CF_OWNER_ACCESS_AUD=owner-aud", text)
        self.assertEqual(stat.S_IMODE(self.env.stat().st_mode), 0o600)
        with self.assertRaisesRegex(ValueError, "incomplete"):
            registration.install_paired_registration({"device_id": "pump-12345"}, "pump-12345")

    def test_installation_uses_private_token_file_and_waits_for_tunnel_readiness(self):
        data = {
            "device_id": "pump-12345", "backend_url": "https://backend.example.test",
            "tunnel_id": "tunnel", "tunnel_token": "private-token",
            "owner_hostname": "pump-12345-owner.example.test",
            "cf_access_client_id": "id", "cf_access_client_secret": "secret",
            "owner_access_aud": "aud", "cf_access_team_url": "https://team.cloudflareaccess.com",
        }
        with patch.object(registration, "write_private_file") as write, \
             patch("registration.subprocess.run") as run, \
             patch("registration.requests.get", return_value=Mock(status_code=200)), \
             patch.object(registration, "save_registration_config") as save:
            registration.install_paired_registration(data, "pump-12345")
        self.assertTrue(any(call.args == (self.root / "cloudflared/token", "private-token") for call in write.call_args_list))
        drop_in = next(call for call in write.call_args_list if call.args[0].name == "registration.conf")
        self.assertIsNone(drop_in.kwargs["owner"])
        self.assertIn("--token-file", drop_in.args[1])
        self.assertNotIn("private-token", drop_in.args[1])
        self.assertTrue(any(call.args[0][:3] == ["systemctl", "is-active", "--quiet"] for call in run.call_args_list))
        save.assert_called_once_with(data, "pump-12345")

    def test_login_redirects_and_non_json_responses_are_reported(self):
        response = Mock(is_redirect=True)
        with patch("pairing.requests.post", return_value=response), self.assertRaisesRegex(ValueError, "redirected"):
            RegistrationPairing._request("https://register.example.test", "start", {})
        response.is_redirect = False
        response.json.side_effect = requests.exceptions.JSONDecodeError("Invalid", "", 0)
        with patch("pairing.requests.post", return_value=response), self.assertRaisesRegex(ValueError, "JSON"):
            RegistrationPairing._request("https://register.example.test", "start", {})

    def test_local_routes_reject_remote_access_and_cross_origin_start(self):
        with patch("threading.Thread.start"):
            import webbridge
        client = webbridge.app.test_client()
        self.assertEqual(client.get("/api/registration").status_code, 200)
        self.assertEqual(client.get("/api/registration", environ_base={"REMOTE_ADDR": "8.8.8.8"}).status_code, 403)
        self.assertEqual(client.get("/api/registration", headers={"Cf-Ray": "test"}).status_code, 403)
        self.assertEqual(client.post("/api/registration/start", json={}).status_code, 403)
        with patch.object(webbridge.pairing, "start", return_value={"state": "pending", "user_code": "ABCD-EFGH"}):
            response = client.post("/api/registration/start", json={}, headers={"Origin": "http://localhost"})
        self.assertEqual(response.status_code, 200)
        self.assertNotIn("device_code", response.json)


if __name__ == "__main__":
    unittest.main()
