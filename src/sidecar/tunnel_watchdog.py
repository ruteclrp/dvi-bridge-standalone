"""
Watchdog for tunnel-related services.
Restarts services when they are inactive or cloudflared metrics endpoint is unavailable.
"""
import subprocess
import sys
import urllib.error
import urllib.request


SERVICES = ("dvi-tunnel.service", "device-channel.service")
METRICS_URL = "http://127.0.0.1:20080/metrics"


def is_active(service_name: str) -> bool:
    result = subprocess.run(
        ["systemctl", "is-active", service_name],
        capture_output=True,
        text=True,
    )
    return result.stdout.strip() == "active"


def restart(service_name: str) -> None:
    subprocess.run(["systemctl", "restart", service_name], check=False)


def cloudflared_metrics_ok() -> bool:
    try:
        with urllib.request.urlopen(METRICS_URL, timeout=5) as response:
            return response.status == 200
    except (urllib.error.URLError, TimeoutError):
        return False


def main() -> None:
    restarted = []

    for service_name in SERVICES:
        if not is_active(service_name):
            restart(service_name)
            restarted.append(service_name)

    if not cloudflared_metrics_ok():
        restart("dvi-tunnel.service")
        if "dvi-tunnel.service" not in restarted:
            restarted.append("dvi-tunnel.service")

    if restarted:
        print(f"Watchdog restarted: {', '.join(restarted)}")
        sys.exit(1)

    print("Watchdog check passed")
    sys.exit(0)


if __name__ == "__main__":
    main()
