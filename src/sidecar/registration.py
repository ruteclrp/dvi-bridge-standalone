"""
Device Registration Client for RPi Sidecar
Registers with the Maker backend to receive owner tunnel configuration
"""
import requests
import json
import os
import subprocess
import time
import tempfile
import pwd
from pathlib import Path
from dotenv import load_dotenv

# Load environment variables - check common locations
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
CF_ACCESS_CLIENT_ID = os.getenv("CF_ACCESS_CLIENT_ID", "")
CF_ACCESS_CLIENT_SECRET = os.getenv("CF_ACCESS_CLIENT_SECRET", "")
BOOTSTRAP_ACCESS_CLIENT_ID = os.getenv("CF_ACCESS_BOOTSTRAP_CLIENT_ID", CF_ACCESS_CLIENT_ID)
BOOTSTRAP_ACCESS_CLIENT_SECRET = os.getenv("CF_ACCESS_BOOTSTRAP_CLIENT_SECRET", CF_ACCESS_CLIENT_SECRET)
REGISTRATION_API_TOKEN = os.getenv("REGISTRATION_API_TOKEN", "")

# Paths
SIDECAR_DIR = Path(__file__).parent
BRIDGE_BASE = Path("/home/dviha/dvi-bridge")
TUNNEL_CONFIG_FILE = BRIDGE_BASE / "tunnel_config.json"
DEVICE_REGISTRATION_FILE = BRIDGE_BASE / "device_registration.json"
CLOUDFLARED_CONFIG_DIR = BRIDGE_BASE / "cloudflared"


def resolve_env_write_path() -> Path:
    for candidate in ENV_PATHS:
        if candidate.exists():
            return candidate
    return Path("/home/dviha/dvi-bridge/.env")


def update_env_file(updates: dict) -> None:
    if not updates:
        return
    env_path = resolve_env_write_path()
    existing_lines = []
    if env_path.exists():
        existing_lines = env_path.read_text().splitlines()

    updated_lines = []
    updated_keys = set()
    for line in existing_lines:
        stripped = line.strip()
        if not stripped or stripped.startswith("#") or "=" not in line:
            updated_lines.append(line)
            continue

        key, _ = line.split("=", 1)
        key = key.strip()
        if key in updates:
            updated_lines.append(f"{key}={updates[key]}")
            updated_keys.add(key)
        else:
            updated_lines.append(line)

    for key, value in updates.items():
        if key not in updated_keys:
            updated_lines.append(f"{key}={value}")

    env_path.parent.mkdir(parents=True, exist_ok=True)
    write_private_file(env_path, "\n".join(updated_lines) + "\n")


def write_private_file(path: Path, content: str, owner="dviha") -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(dir=path.parent, prefix=f".{path.name}-")
    try:
        with os.fdopen(fd, "w") as stream:
            stream.write(content)
        if os.geteuid() == 0 and owner:
            account = pwd.getpwnam(owner)
            os.chown(temporary, account.pw_uid, account.pw_gid)
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def get_pump_id():
    """
    Get the pump serial number (FABNR) from .env file.
    The FABNR is read from the heatpump by read_static_values_modbustk.py.
    """
    # Load from .env in bridge directory
    env_path = Path("/home/dviha/dvi-bridge/.env")
    if env_path.exists():
        load_dotenv(env_path)
    
    fabnr = os.getenv("FABNR")
    if fabnr:
        return f"pump-{fabnr}"
    
    # Fallback if FABNR not yet read from heatpump
    print("⚠️  Warning: FABNR not found in /home/dviha/dvi-bridge/.env")
    print("   Run: python3 /home/dviha/dvi-bridge/read_static_values_modbustk.py")
    return "pump-unknown"
    
    # Fallback if FABNR not yet read from heatpump
    print("⚠️  Warning: FABNR not found in .env file")
    print("   Run: sudo python3 /home/dviha/dvi-bridge/read_static_values_modbustk.py")
    return "pump-unknown"


def get_local_ip():
    """Get the local IP address of the device"""
    try:
        result = subprocess.run(
            ["hostname", "-I"],
            capture_output=True,
            text=True,
            check=True
        )
        # Get first IP address
        ips = result.stdout.strip().split()
        return ips[0] if ips else "unknown"
    except subprocess.CalledProcessError:
        return "unknown"


def register_with_backend():
    """
    Register this device with the Maker backend.
    Returns tunnel configuration or None if registration fails.
    """
    pump_id = get_pump_id()
    local_ip = get_local_ip()

    if not BOOTSTRAP_ACCESS_CLIENT_ID or not BOOTSTRAP_ACCESS_CLIENT_SECRET:
        print("✗ Missing CF Access bootstrap credentials in .env")
        print("  Set CF_ACCESS_BOOTSTRAP_CLIENT_ID and CF_ACCESS_BOOTSTRAP_CLIENT_SECRET")
        return None
    
    print(f"Registering device: {pump_id}")
    print(f"Backend URL: {BACKEND_URL}")
    
    try:
        headers = {
            "CF-Access-Client-Id": BOOTSTRAP_ACCESS_CLIENT_ID,
            "CF-Access-Client-Secret": BOOTSTRAP_ACCESS_CLIENT_SECRET,
            "Content-Type": "application/json",
        }
        if REGISTRATION_API_TOKEN:
            headers["Authorization"] = f"Bearer {REGISTRATION_API_TOKEN}"

        response = requests.post(
            f"{BACKEND_URL}/device/register",
            headers=headers,
            json={
                "pump_id": pump_id,
                "version": "1.0.0",
                "ip": local_ip,
                "status": "online",
                "device_channel": "backend_access",
            },
            timeout=30,
        )
        
        if response.status_code == 200:
            data = response.json()
            print("✓ Registration successful!")
            if "device_id" in data:
                print(f"  Device ID: {data['device_id']}")
            if "backend_url" in data:
                print(f"  Backend URL: {data['backend_url']}")
            return data
        else:
            print(f"✗ Registration failed: {response.status_code}")
            print(f"  Response: {response.text}")
            return None
            
    except requests.exceptions.RequestException as e:
        print(f"✗ Registration error: {str(e)}")
        return None


def save_registration_config(registration_data, pump_id):
    """Save registration configuration to local file"""
    BRIDGE_BASE.mkdir(parents=True, exist_ok=True)

    payload = {
        "device_id": registration_data.get("device_id", pump_id),
        "pump_id": pump_id,
        "backend_url": registration_data.get("backend_url", BACKEND_URL),
        "mode": "backend_access",
        "registered_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
    }

    write_private_file(DEVICE_REGISTRATION_FILE, json.dumps(payload, indent=2))

    print(f"✓ Registration config saved to {DEVICE_REGISTRATION_FILE}")


def save_tunnel_config(tunnel_data) -> None:
    """Save owner tunnel configuration to local file"""
    BRIDGE_BASE.mkdir(parents=True, exist_ok=True)
    payload = {
        "tunnel_id": tunnel_data.get("tunnel_id"),
        "tunnel_token": tunnel_data.get("tunnel_token"),
        "owner_hostname": tunnel_data.get("owner_hostname"),
    }
    write_private_file(TUNNEL_CONFIG_FILE, json.dumps(payload, indent=2))
    print(f"✓ Owner tunnel config saved to {TUNNEL_CONFIG_FILE}")


def set_system_hostname(pump_id):
    """
    Set the RPi's system hostname to match the pump_id.
    This makes it easier to identify devices on the network.
    """
    try:
        # Get current hostname
        current_hostname = subprocess.run(
            ["hostname"],
            capture_output=True,
            text=True,
            check=True
        ).stdout.strip()
        
        # Convert pump_id to valid hostname (replace underscores, limit length)
        new_hostname = pump_id.replace("_", "-")[:63]  # Max hostname length
        
        if current_hostname == new_hostname:
            print(f"✓ System hostname already set to: {new_hostname}")
            return
        
        print(f"Setting system hostname from '{current_hostname}' to '{new_hostname}'...")
        
        # Set hostname using hostnamectl (systemd-based systems)
        subprocess.run(
            ["sudo", "hostnamectl", "set-hostname", new_hostname],
            check=True
        )
        
        print(f"✓ System hostname set to: {new_hostname}")
        print("  (Reboot may be required for all services to use new hostname)")
        
    except subprocess.CalledProcessError as e:
        print(f"⚠️  Failed to set system hostname: {e}")
        print("  Continuing with registration...")
    except Exception as e:
        print(f"⚠️  Unexpected error setting hostname: {e}")
        print("  Continuing with registration...")


def apply_registration_response(registration_data) -> None:
    updates = {}
    if "cf_access_client_id" in registration_data:
        updates["CF_ACCESS_CLIENT_ID"] = registration_data["cf_access_client_id"]
    if "cf_access_client_secret" in registration_data:
        updates["CF_ACCESS_CLIENT_SECRET"] = registration_data["cf_access_client_secret"]
    if "device_jwt" in registration_data:
        updates["DEVICE_JWT"] = registration_data["device_jwt"]
    if "device_id" in registration_data:
        updates["DEVICE_ID"] = registration_data["device_id"]
    if "backend_url" in registration_data:
        updates["MAKER_BACKEND_URL"] = registration_data["backend_url"]
    if "owner_access_aud" in registration_data:
        updates["CF_OWNER_ACCESS_AUD"] = registration_data["owner_access_aud"]
    if "cf_access_team_url" in registration_data:
        updates["CF_ACCESS_TEAM_URL"] = registration_data["cf_access_team_url"]

    update_env_file(updates)


def install_paired_registration(data: dict, pump_id: str) -> None:
    required = (
        "device_id", "backend_url", "tunnel_id", "tunnel_token", "owner_hostname",
        "cf_access_client_id", "cf_access_client_secret", "owner_access_aud", "cf_access_team_url",
    )
    if any(not isinstance(data.get(key), str) or not data[key] for key in required):
        raise ValueError("Backend returned incomplete registration credentials")
    if data["device_id"] != pump_id:
        raise ValueError("Backend returned credentials for a different pump")
    apply_registration_response(data)
    save_tunnel_config(data)
    write_private_file(CLOUDFLARED_CONFIG_DIR / "token", data["tunnel_token"])
    # Keep legacy installations unchanged; new registrations use a managed tunnel.
    drop_in = Path("/etc/systemd/system/dvi-tunnel.service.d/registration.conf")
    write_private_file(drop_in, (
        "[Service]\nExecStartPre=\nExecStart=\n"
        "ExecStart=/usr/local/bin/cloudflared tunnel --metrics 127.0.0.1:20080 "
        f"run --token-file {CLOUDFLARED_CONFIG_DIR / 'token'}\n"
    ), owner=None)
    subprocess.run(["systemctl", "daemon-reload"], check=True, timeout=30)
    subprocess.run(
        ["systemctl", "enable", "--now", "dvi-tunnel", "device-channel",
         "dvi-heartbeat.timer", "dvi-tunnel-watchdog.timer"], check=True, timeout=60,
    )
    subprocess.run(["systemctl", "restart", "dvi-tunnel", "device-channel"], check=True, timeout=60)
    deadline = time.monotonic() + 60
    ready = False
    while time.monotonic() < deadline:
        try:
            ready = requests.get("http://127.0.0.1:20080/ready", timeout=3).status_code == 200
        except requests.ConnectionError:
            ready = False
        if ready:
            break
        time.sleep(2)
    if not ready:
        raise RuntimeError("Tunnel did not become ready; check dvi-tunnel service logs")
    subprocess.run(["systemctl", "is-active", "--quiet", "device-channel"], check=True, timeout=10)
    save_registration_config(data, pump_id)


def configure_cloudflared(tunnel_data) -> str:
    """
    Configure cloudflared for the owner tunnel.
    Returns the tunnel token.
    """
    CLOUDFLARED_CONFIG_DIR.mkdir(parents=True, exist_ok=True)

    tunnel_id = tunnel_data.get("tunnel_id")
    tunnel_token = tunnel_data.get("tunnel_token")
    owner_hostname = tunnel_data.get("owner_hostname")

    if not tunnel_id or not tunnel_token or not owner_hostname:
        raise ValueError("Missing owner tunnel configuration")

    config_content = f"""tunnel: {tunnel_id}
credentials-file: {CLOUDFLARED_CONFIG_DIR}/credentials.json

ingress:
  - hostname: {owner_hostname}
    service: http://localhost:8080
    originRequest:
      noTLSVerify: true
  - service: http_status:404
"""

    config_file = CLOUDFLARED_CONFIG_DIR / "config.yml"
    with open(config_file, "w") as f:
        f.write(config_content)

    print(f"✓ Cloudflared config written to {config_file}")

    account_id = os.getenv("CLOUDFLARE_ACCOUNT_ID", "")
    credentials = {
        "AccountTag": account_id,
        "TunnelSecret": "",
        "TunnelID": tunnel_id,
    }

    credentials_file = CLOUDFLARED_CONFIG_DIR / "credentials.json"
    with open(credentials_file, "w") as f:
        json.dump(credentials, f, indent=2)

    os.chmod(credentials_file, 0o600)
    print(f"✓ Credentials written to {credentials_file}")

    return tunnel_token


def start_cloudflared(tunnel_token: str) -> bool:
    """Start cloudflared tunnel using the token"""
    print("\n🚀 Starting Cloudflare tunnel...")

    try:
        subprocess.run(["which", "cloudflared"], check=True, capture_output=True)
    except subprocess.CalledProcessError:
        print("✗ cloudflared not found. Please install it first:")
        print("  wget -q https://github.com/cloudflare/cloudflared/releases/latest/download/cloudflared-linux-arm")
        print("  sudo mv cloudflared-linux-arm /usr/local/bin/cloudflared")
        print("  sudo chmod +x /usr/local/bin/cloudflared")
        return False

    try:
        subprocess.Popen(
            ["cloudflared", "tunnel", "run", "--token", tunnel_token],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        print("✓ Cloudflared tunnel started successfully")
        return True
    except Exception as e:
        print(f"✗ Failed to start cloudflared: {str(e)}")
        return False


def main():
    """Main registration workflow"""
    print("=" * 60)
    print("DVI Bridge - Device Registration")
    print("=" * 60)
    
    # Get pump ID early
    pump_id = get_pump_id()
    print(f"\nDevice ID: {pump_id}")
    
    # Check if already registered
    if DEVICE_REGISTRATION_FILE.exists() or TUNNEL_CONFIG_FILE.exists():
        print("\n⚠️  Device already registered (existing config found)")
        response = input("Re-register? This will create a new device session and owner tunnel. (y/N): ")
        if response.lower() != 'y':
            print("Skipping registration.")
            return
    
    # Step 1: Set system hostname (optional, for easier device identification)
    print("\n[1/4] Setting system hostname...")
    set_system_hostname(pump_id)
    
    # Step 2: Register with backend
    print("\n[2/4] Registering with backend...")
    registration_data = register_with_backend()
    
    if not registration_data:
        print("\n✗ Registration failed. Please check:")
        print("  - Backend URL is correct")
        print("  - CF Access credentials are valid")
        print("  - Network connectivity")
        return

    apply_registration_response(registration_data)
    
    # Step 3: Save config
    print("\n[3/4] Saving registration configuration...")
    save_registration_config(registration_data, pump_id)

    owner_tunnel_ready = bool(
        registration_data.get("tunnel_id")
        and registration_data.get("tunnel_token")
        and registration_data.get("owner_hostname")
    )

    if owner_tunnel_ready:
        print("\n[4/4] Configuring owner tunnel...")
        save_tunnel_config(registration_data)
        tunnel_token = configure_cloudflared(registration_data)
        start_cloudflared(tunnel_token)
    else:
        print("\n[4/4] Owner tunnel not included in registration response")

    print("\n" + "=" * 60)
    print("✓ Registration Complete!")
    print("=" * 60)
    print("\nDevice Information:")
    print(f"  Device ID: {registration_data.get('device_id', pump_id)}")
    print(f"  System hostname: {pump_id}")
    if registration_data.get("backend_url"):
        print(f"\nBackend URL:")
        print(f"  {registration_data['backend_url']}")
    if registration_data.get("owner_hostname"):
        print("\nOwner URL:")
        print(f"  https://{registration_data['owner_hostname']}")
    print("\nNext steps:")
    print("  - Start webbridge and bridge services")
    print("  - Verify heartbeat connectivity")


if __name__ == "__main__":
    main()
