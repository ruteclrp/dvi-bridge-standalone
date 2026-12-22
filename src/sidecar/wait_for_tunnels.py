"""
Wait until dvi-tunnel and device-channel are active.
"""
import argparse
import subprocess
import sys
import time


SERVICES = ("dvi-tunnel.service", "device-channel.service")


def is_active(service_name: str) -> bool:
    result = subprocess.run(
        ["systemctl", "is-active", service_name],
        capture_output=True,
        text=True,
    )
    return result.stdout.strip() == "active"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Wait until tunnel services are active")
    parser.add_argument("--timeout", type=int, default=120, help="Max seconds to wait")
    parser.add_argument("--interval", type=int, default=3, help="Polling interval seconds")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    deadline = time.time() + args.timeout

    print("Waiting for tunnel services to become active...")
    while time.time() < deadline:
        states = {service_name: is_active(service_name) for service_name in SERVICES}
        if all(states.values()):
            print("All tunnel services are active")
            sys.exit(0)
        time.sleep(args.interval)

    failed = [service_name for service_name in SERVICES if not is_active(service_name)]
    print(f"Timeout waiting for services: {', '.join(failed)}")
    sys.exit(1)


if __name__ == "__main__":
    main()
