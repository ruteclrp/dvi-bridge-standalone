from __future__ import annotations

from dotenv import load_dotenv
import argparse
import sys
import os
import minimalmodbus
import struct
import json
import time
import threading
import warnings
import glob
import subprocess
import socket  # <-- nødvendig til _get_default_gateway_linux
import tempfile
import atexit
import signal
from pathlib import Path
from typing import TYPE_CHECKING, Optional

if TYPE_CHECKING:
    from bridge_history import BridgeHistory
    from bridge_mqtt import MqttBridge

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
load_dotenv()  # Load serial configuration before attempting auto-detection.


def load_profile() -> str:
    profile_file = Path(__file__).with_name("PROFILE")
    default = os.getenv("DVI_BRIDGE_PROFILE")
    if default is None:
        default = profile_file.read_text().strip() if profile_file.exists() else "combined"
    parser = argparse.ArgumentParser(description="DVI heat pump bridge")
    profiles = ("ha", "sidecar", "combined")
    parser.add_argument("--profile", choices=profiles, default=default)
    profile = parser.parse_args().profile
    if profile not in profiles:
        parser.error(f"Invalid bridge profile: {profile!r}")
    return profile


PROFILE = load_profile()
SIDECAR_ENABLED = PROFILE != "ha"
MQTT_ENABLED = PROFILE != "sidecar"

serial_port = os.getenv("SERIAL_PORT", "").strip()
if serial_port:
    print(f"ℹ️ Using configured serial port: {serial_port}")
else:
    devices = glob.glob("/dev/serial/by-id/*STM32*")
    if not devices:
        message = "STM32 Virtual COM Port not found! Set SERIAL_PORT in .env or check the USB connection."
        print(f"❌ {message}")
        raise RuntimeError(message)
    else:
        serial_port = devices[0]
        print(f"✅ Connected to STM32 Virtual COM Port: {serial_port}")

warnings.filterwarnings("ignore", category=DeprecationWarning)

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
STATIC_VALUES_SCRIPT = os.path.join(SCRIPT_DIR, "read_static_values_modbustk.py")

BRIDGE_BASE = Path("/home/dviha/dvi-bridge")
OPEN_REQUEST_FILE = BRIDGE_BASE / "open_request.json"
OPEN_CONFIRM_FILE = BRIDGE_BASE / "open_confirm.json"
OPEN_CLOSE_FILE = BRIDGE_BASE / "open_close.json"
OPEN_REQUEST_TTL = int(os.getenv("OPEN_REQUEST_TTL", "900"))
OPEN_CONFIRM_TTL = 15 * 60


def _read_open_request() -> dict:
    if not OPEN_REQUEST_FILE.exists():
        return {"pending": False}
    try:
        payload = json.loads(OPEN_REQUEST_FILE.read_text())
        payload["pending"] = bool(payload.get("pending"))
        requested_at = payload.get("requested_at")
        if payload["pending"] and requested_at:
            expires_at = int(requested_at) + OPEN_REQUEST_TTL
            if int(time.time()) >= expires_at:
                OPEN_REQUEST_FILE.unlink(missing_ok=True)
                return {"pending": False, "expired": True}
        return payload
    except Exception:
        return {"pending": False}


def _read_open_confirm() -> dict:
    if not OPEN_CONFIRM_FILE.exists():
        return {"confirmed": False}
    try:
        payload = json.loads(OPEN_CONFIRM_FILE.read_text())
        confirmed_at = payload.get("confirmed_at")
        if not confirmed_at:
            return {"confirmed": False}
        expires_at = int(confirmed_at) + OPEN_CONFIRM_TTL
        if int(time.time()) >= expires_at:
            OPEN_CONFIRM_FILE.unlink(missing_ok=True)
            return {"confirmed": False, "expired": True}
        return {
            "confirmed": True,
            "confirmed_at": int(confirmed_at),
            "expires_at": expires_at,
        }
    except Exception:
        return {"confirmed": False}


def _clear_open_request() -> None:
    try:
        if OPEN_REQUEST_FILE.exists():
            OPEN_REQUEST_FILE.unlink()
    except Exception:
        return


def _get_pump_id() -> str:
    if PUMP_ID:
        return f"pump-{PUMP_ID}"
    return "pump-unknown"


def _write_open_confirm(pump_id: str | None) -> None:
    payload = {
        "pump_id": pump_id or _get_pump_id(),
        "confirmed_at": int(time.time()),
    }
    try:
        OPEN_CONFIRM_FILE.parent.mkdir(parents=True, exist_ok=True)
        OPEN_CONFIRM_FILE.write_text(json.dumps(payload))
        _clear_open_request()
    except Exception:
        return


def _write_open_close(pump_id: str | None) -> None:
    payload = {
        "pump_id": pump_id or _get_pump_id(),
        "closed_at": int(time.time()),
    }
    try:
        OPEN_CLOSE_FILE.parent.mkdir(parents=True, exist_ok=True)
        OPEN_CLOSE_FILE.write_text(json.dumps(payload))
        OPEN_CONFIRM_FILE.unlink(missing_ok=True)
        _clear_open_request()
    except Exception:
        return


def _build_open_request_payload() -> dict:
    open_request = _read_open_request()
    open_confirm = _read_open_confirm()
    status = "off"
    if open_request.get("pending"):
        status = "pending"
    elif open_confirm.get("confirmed"):
        status = "confirmed"
    state = "on" if status in {"pending", "confirmed"} else "off"
    payload = {
        "state": state,
        "status": status,
    }
    if open_request.get("requested_at"):
        payload["requested_at"] = open_request.get("requested_at")
    if open_confirm.get("expires_at"):
        payload["confirmed_until"] = open_confirm.get("expires_at")
    return payload

def _refresh_static_values() -> None:
    if not os.path.isfile(STATIC_VALUES_SCRIPT):
        print("⚠️ read_static_values_modbustk.py not found; skipping static refresh.")
        return
    print("ℹ️ Refreshing static values via read_static_values_modbustk.py ...")
    try:
        result = subprocess.run(
            [sys.executable, STATIC_VALUES_SCRIPT],
            cwd=os.path.dirname(STATIC_VALUES_SCRIPT),
            env={**os.environ, "SERIAL_PORT": serial_port},
            timeout=60,
            capture_output=True,
            text=True,
        )
        print(result.stdout, end="")
        if result.returncode != 0:
            print(f"⚠️ Static refresh incomplete (exit {result.returncode}); using saved configuration where available")
            if result.stderr:
                print(result.stderr, end="")
        load_dotenv(override=True)
    except Exception as e:
        print(f"⚠️ Failed to run read_static_values_modbustk.py: {e}")

STATE_PATH = "./state.json"
STATE_FILE_MODE = 0o644

def write_state_atomic(state: dict) -> None:
    """
    Atomically write JSON state to STATE_PATH.
    Readers will always see either the old or the new file, never a partial write.
    """
    dir_name = os.path.dirname(STATE_PATH)

    # Ensure directory exists
    os.makedirs(dir_name, exist_ok=True)

    with tempfile.NamedTemporaryFile(
        mode="w",
        dir=dir_name,
        delete=False
    ) as tmp:
        json.dump(state, tmp)
        tmp.flush()
        os.fsync(tmp.fileno())
        temp_name = tmp.name

    os.chmod(temp_name, STATE_FILE_MODE)

    # Atomic replace on POSIX
    os.replace(temp_name, STATE_PATH)
    os.chmod(STATE_PATH, STATE_FILE_MODE)

def _ensure_pump_id() -> Optional[str]:
    _refresh_static_values()
    return os.getenv("FABNR") or None

PUMP_ID: Optional[str] = _ensure_pump_id()

def load_static_features() -> tuple[str, int, int]:
    try:
        pump_type = os.environ["PUMP_TYPE"]
        heating_config = int(os.environ["CENTRAL_HEATING_CONFIG"])
        sv_installed = int(os.environ["SV_INSTALLED"])
    except (KeyError, ValueError) as error:
        raise RuntimeError("Missing or invalid startup configuration; check the static refresh and restart the bridge") from error
    if pump_type not in {"AW", "BW"} or heating_config not in {0, 1, 2} or sv_installed not in {0, 1}:
        raise RuntimeError("Invalid PUMP_TYPE, CENTRAL_HEATING_CONFIG or SV_INSTALLED; check the static refresh")
    return pump_type, heating_config, sv_installed


PUMP_TYPE, CENTRAL_HEATING_CONFIG, SV_INSTALLED = load_static_features()
SWBOT: Optional[str] = os.getenv("SWBOT") or None
SWTOP: Optional[str] = os.getenv("SWTOP") or None
INSTALL_DD: Optional[str] = os.getenv("INSTALL_DD") or None
INSTALL_MM: Optional[str] = os.getenv("INSTALL_MM") or None
INSTALL_YY: Optional[str] = os.getenv("INSTALL_YY") or None
SERVICE_DD: Optional[str] = os.getenv("SERVICE_DD") or None
SERVICE_MM: Optional[str] = os.getenv("SERVICE_MM") or None
SERVICE_YY: Optional[str] = os.getenv("SERVICE_YY") or None

if PUMP_ID:
    print(f"🆔 Fabrication ID set to: {PUMP_ID}")
else:
    print("⚠️ No fabrication ID (FABNR) found.")

if SWBOT or SWTOP:
    print(f"ℹ️ SW versions from .env: SWBOT={SWBOT or 'unknown'}, SWTOP={SWTOP or 'unknown'}")
else:
    print("ℹ️ No SWBOT/SWTOP set in .env")

if INSTALL_DD and INSTALL_MM and INSTALL_YY:
    print(f"ℹ️ Install date from .env: {INSTALL_DD}-{INSTALL_MM}-{INSTALL_YY}")
else:
    print("ℹ️ No install date (INDA) set in .env")

if SERVICE_DD and SERVICE_MM and SERVICE_YY:
    print(f"ℹ️ Service date from .env: {SERVICE_DD}-{SERVICE_MM}-{SERVICE_YY}")
else:
    print("ℹ️ No service date (SEDA) set in .env")

# Modbus setup
instrument = minimalmodbus.Instrument(serial_port, 0x10)
instrument.serial.baudrate = 9600
instrument.serial.bytesize = 8
instrument.serial.parity = minimalmodbus.serial.PARITY_NONE
instrument.serial.stopbits = 1
instrument.serial.timeout = 2
instrument.mode = minimalmodbus.MODE_RTU

modbus_lock = threading.Lock()

# Coil mapping
# Base coil names for AW (Air-to-Water) type - all coils valid
coil_names_aw = {
    0: "Soft starter Compressor",
    1: "3-Way shunt VV open/close",
    2: "Start/stop expansion valve",
    3: "Heating element",
    4: "Circ. pump warm side",
    5: "El-tracing CV/drain",
    8: "4-way valve defrost",
    9: "Liquid injection solenoid valve",
    10: "3-way shunt CV open",
    11: "3-way shunt CV close",
    12: "Circ. pump CV",
    13: "Circ. pump SV",
    14: "Sum alarm failure"
}

# Coil names for BW (Brine-to-Water/Geothermal) type
coil_names_bw = {
    0: "Soft starter Compressor",
    1: "3-Way shunt VV open/close",
    2: "Start/stop expansion valve",
    3: "Heating element",
    4: "Circ. pump warm side",
    # 5: not used for BW
    8: "Circ. pump geothermal",  # Different name for BW
    # 9: not used for BW
    10: "3-way shunt CV open",
    11: "3-way shunt CV close",
    12: "Circ. pump CV",
    13: "Circ. pump SV",
    # 14: not used for BW
}

def filter_coils_by_type(pump_type: Optional[str]) -> dict:
    """Return only the coils applicable to the detected pump type"""
    if pump_type is None:
        return coil_names_aw  # If type unknown, return AW (all coils)
    elif pump_type == "AW":
        return coil_names_aw
    elif pump_type == "BW":
        return coil_names_bw
    else:
        return coil_names_aw

# FC04 sensor mapping and filtering
omit_fc04 = {"sensor_4", "sensor_8", "sensor_9", "sensor_10"}

# FC04 sensors for AW (Air-to-Water) type
fc04_labels_aw = {
    "sensor_1": "CV Forward",
    "sensor_2": "CV Return",
    "sensor_3": "Storage tank VV",
    "sensor_5": "Storage tank CV",
    "sensor_6": "Evaporator",
    "sensor_7": "Outdoor",
    "sensor_11": "Compressor HP",
    "sensor_12": "Compressor LP"
}

# FC04 sensors for BW (Brine-to-Water/Geothermal) type
fc04_labels_bw = {
    "sensor_1": "CV Forward",
    "sensor_2": "CV Return",
    "sensor_3": "Storage tank VV",
    "sensor_5": "Storage tank CV",
    # sensor_6 excluded (AW-only: Evaporator)
    "sensor_7": "Outdoor",
    "sensor_11": "Compressor HP",
    "sensor_12": "Compressor LP",
    "sensor_13": "Cold side warm",   # BW-specific
    "sensor_14": "Cold side cold"    # BW-specific
}

def filter_fc04_by_type(pump_type: Optional[str], sv_installed: int = 0) -> dict:
    """Return only the FC04 sensors applicable to the detected pump type"""
    sensors = dict(fc04_labels_bw if pump_type == "BW" else fc04_labels_aw)
    if sv_installed == 1:
        sensors["sensor_9"] = "SV F9"
    return sensors

def update_fc04_readings(raw_readings, pump_type, sv_installed, inputs):
    active_fc04 = filter_fc04_by_type(pump_type)
    for key, raw in raw_readings.items():
        if key in omit_fc04 or key not in active_fc04:
            continue
        inputs[active_fc04[key]] = round(raw * 0.1, 1)

    if sv_installed == 1 and "sensor_9" in raw_readings:
        inputs["SV F9"] = round(raw_readings["sensor_9"] * 0.1, 1)
    else:
        inputs.pop("SV F9", None)

# Modbus-safe wrappers
def read_coils():
    try:
        with modbus_lock:
            payload = struct.pack('>HH', 0x0001, 0x000E)
            response = instrument._perform_command(1, payload)

        if len(response) < 3 or response[0] != 2:
            raise ValueError("FC01 response malformed")

        bitmask = (response[2] << 8) | response[1]
        bits = [(bitmask >> i) & 1 for i in range(16)]

        # Filter coils based on pump type
        active_coils = filter_coils_by_type(PUMP_TYPE)
        result = dict(sorted({active_coils[i]: bits[i] for i in active_coils}.items()))
        
        # TESTING OVERRIDE: Force geothermal pump on for BW testing
        # Uncomment the next line to test BW mode with brine circulation active
        # if "Circ. pump geothermal" in result:
        #     result["Circ. pump geothermal"] = 1
        
        return result
    except Exception as e:
        print(f"FC01 read failed: {e}")
        return {}

def read_input(register, signed=False):
    try:
        with modbus_lock:
            return instrument.read_register(register, number_of_decimals=0, functioncode=4, signed=signed)
    except Exception as e:
        print(f"FC04 read failed for 0x{register:02X}: {e}")
        return None

def read_via_fc06(register, signed=False):
    try:
        with modbus_lock:
            payload = struct.pack('>HH', register, 0x0000)
            response = instrument._perform_command(6, payload)
            _, value = struct.unpack('>HH', response)
            if signed:
                value = struct.unpack('>h', struct.pack('>H', value))[0]
            return value
    except Exception as e:
        print(f"FC06 echo failed for 0x{register:02X}: {e}")
        return None

def write_fc06(register, value):
    payload = struct.pack('>HH', register, value)
    try:
        with modbus_lock:
            instrument._perform_command(6, payload)  # Don't store or parse response
        print(f"✅ FC06 write sent: reg={register}, value={value}")
    except Exception as e:
        print(f"❌ FC06 write failed: {e}")

    # Store  raw values
def resolve_curve_register(which: str) -> Optional[dict]:
    """
    which: "-12" or "12"
    Returns {'read': int, 'write': int} using the startup heating configuration.
    """
    config = CURVE_MAPS[CENTRAL_HEATING_CONFIG]
    if which not in config["write"]:
        print(f"⚠️ Unknown curve selector '{which}'")
        return None

    return {"read": config["read"][which], "write": config["write"][which]}


# --- Shared command handling for Modbus writes ---
command_map = {
    "dvi/command/cvstate": {"register": 0x101, "scale": 1},
    "dvi/command/cvcurve": {"register": 0x102, "scale": 1},
    "dvi/command/cvnight": {"register": 0x104, "scale": 1},
    "dvi/command/vvstate": {"register": 0x10A, "scale": 1},
    "dvi/command/vvsetpoint": {"register": 0x10B, "scale": 1},
    "dvi/command/vvschedule": {"register": 0x10C, "scale": 1},
    "dvi/command/tvstate": {"register": 0x10F, "scale": 1},
    "dvi/command/heatpumpstate": {"register": 0x19C, "scale": 1},
    "dvi/command/cvmax": {"register": 0x11B, "scale": 1},
    "dvi/command/cvmin": {"register": 0x11C, "scale": 1},
#    "dvi/command/outdoorcal": {"register": 0x18D, "scale": 1}, 
    "dvi/command/curveset-12": {"dynamic_curve": "-12", "scale": 1},
    "dvi/command/curveset12": {"dynamic_curve": "12", "scale": 1},
    "dvi/command/open_request": {"special": "open_request"},
}
if not SIDECAR_ENABLED:
    command_map.pop("dvi/command/open_request")

# Map string payloads from HA selects to numeric register values
select_map = {
    "dvi/command/cvstate": {"Off": 0, "On": 1},
    "dvi/command/vvstate": {"Off": 0, "On": 1, "Timer": 2},
    "dvi/command/cvnight": {"Timer": 0, "Constant day": 1, "Constant night": 2},
    "dvi/command/vvschedule": {"Timer": 0, "Constant on": 1, "Constant off": 2},
    "dvi/command/tvstate": {"Off": 0, "Automatic": 1, "Backup operation": 2},
    "dvi/command/heatpumpstate": {"Stand by": 2, "On": 4},
}

def handle_command(topic: str, payload_str: str) -> None:
    try:
        cfg = command_map.get(topic)
        if not cfg:
            return

        if cfg.get("special") == "open_request":
            action = payload_str.strip().lower()
            if action == "confirm":
                _write_open_confirm(_get_pump_id())
                print("✅ Open request confirmed")
                return
            if action == "close":
                _write_open_close(_get_pump_id())
                print("✅ Open request closed")
                return
            print(f"⚠️ Unknown open_request action: {payload_str}")
            return

        # Handle HA Select payloads (e.g. "Off", "On", "Automatic")
        if topic in select_map:
            if payload_str not in select_map[topic]:
                print(f"⚠️ Unknown select option '{payload_str}' for topic {topic}")
                return
            value_raw = select_map[topic][payload_str]
        else:
            value_raw = int(payload_str)

        # Dynamic curve register resolution
        if "dynamic_curve" in cfg:
            reg_info = resolve_curve_register(cfg["dynamic_curve"])
            if reg_info is None:
                print(f"❌ Could not resolve register for {topic}")
                return
            print(f"Writing dynamic curve register 0x{reg_info['write']:02X} with value {value_raw}")
            write_fc06(reg_info["write"], value_raw)
            print(f"✅ FC06 write: topic={topic} value={value_raw} reg=0x{reg_info['write']:02X}")
            return

        # Static writes
        scaled = value_raw * cfg.get("scale", 1)
        print(f"Writing to register {cfg['register']} with value {scaled}")
        write_fc06(cfg["register"], scaled)
        print(f"✅ FC06 write: topic={topic} value={value_raw} reg=0x{cfg['register']:02X}")

    except Exception as e:
        print(f"❌ Command handling failed for {topic}: {e}")

# --- File-based command processing (standalone mode) ---

COMMANDS_FILE = os.path.join(SCRIPT_DIR, "commands.json")

def process_file_commands():
    """Read commands.json, execute all select and number commands, remove processed"""
    if not os.path.exists(COMMANDS_FILE):
        return
    
    try:
        with open(COMMANDS_FILE, "r") as f:
            commands = json.load(f)
        
        if not isinstance(commands, list):
            return
        
        remaining_commands = []
        
        for cmd in commands:
            entity_id = cmd.get("entity_id")
            domain = cmd.get("domain")
            service = cmd.get("service")
            value = cmd.get("value")
            command_topic = cmd.get("command_topic")
            
            if not entity_id or not domain or not service or value is None:
                print(f"⏭️ Skipping incomplete command: {cmd}")
                continue  # Remove from queue
            
            # Map command_topic to register configuration
            cmd_cfg = command_map.get(command_topic)
            if not cmd_cfg:
                print(f"⚠️ Unknown command_topic: {command_topic}")
                continue  # Remove from queue
            
            try:
                # Handle dynamic curve registers
                if "dynamic_curve" in cmd_cfg:
                    reg_info = resolve_curve_register(cmd_cfg["dynamic_curve"])
                    if reg_info is None:
                        print(f"❌ Could not resolve register for {command_topic}")
                        remaining_commands.append(cmd)
                        continue
                    
                    register = reg_info["write"]
                    print(f"📝 File command: {entity_id} = {value} (dynamic curve reg=0x{register:02X})")
                    write_fc06(register, value)
                    print(f"✅ Command executed: {entity_id} reg=0x{register:02X} value={value}")
                
                # Handle standard registers
                else:
                    register = cmd_cfg["register"]
                    scaled = value * cmd_cfg.get("scale", 1)
                    
                    print(f"📝 File command: {entity_id} = {value} (reg=0x{register:02X})")
                    write_fc06(register, scaled)
                    print(f"✅ Command executed: {entity_id} reg=0x{register:02X} value={scaled}")
                
                # Successfully executed - don't keep in queue
                
            except Exception as e:
                print(f"❌ Failed to write {entity_id}: {e}")
                # Keep failed command in queue for retry
                remaining_commands.append(cmd)
        
        # Atomically update commands.json with only remaining (failed) commands
        commands_dir = os.path.dirname(os.path.abspath(COMMANDS_FILE))
        with tempfile.NamedTemporaryFile(mode="w", dir=commands_dir, delete=False) as tmp:
            json.dump(remaining_commands, tmp, indent=2)
            tmp_path = tmp.name
        
        os.replace(tmp_path, COMMANDS_FILE)
            
    except Exception as e:
        print(f"❌ Error processing file commands: {e}")

# --- Netværksinfo helpers (replikeret fra functions.py) ---------------------

def _get_default_gateway_linux() -> list[str]:
    """Returnerer gateway som liste [a,b,c,d] eller ['0','0','0','0'] ved fejl."""
    try:
        with open("/proc/net/route") as fh:
            for line in fh:
                fields = line.strip().split()
                # iface, destination, flags etc.
                if fields[1] != '00000000' or not int(fields[3], 16) & 2:
                    continue
                g = socket.inet_ntoa(struct.pack("<L", int(fields[2], 16)))
                parts = g.split(".")
                if len(parts) == 4:
                    print(f"ℹ️ Detected default gateway from /proc/net/route: {g}")
                    return parts
    except Exception as e:
        print(f"⚠️ Failed to read default gateway: {e}")
    return ["0", "0", "0", "0"]


def _get_default_dns_linux() -> list[str]:
    """Returnerer DNS som liste [a,b,c,d] eller ['0','0','0','0'] ved fejl."""
    try:
        data = subprocess.check_output(
            "cat /etc/resolv.conf | grep -im 1 '^nameserver' | cut -d ' ' -f2",
            shell=True,
        ).decode("utf-8").strip()
        if not data:
            data = "0.0.0.0"
    except Exception as e:
        print(f"⚠️ Failed to read DNS from /etc/resolv.conf: {e}")
        data = "0.0.0.0"
    parts = data.split(".")
    if len(parts) != 4:
        return ["0", "0", "0", "0"]
    return parts


def _get_ip_address_first_if() -> list[str]:
    """Returnerer første IP som liste [a,b,c,d] eller ['0','0','0','0']."""
    try:
        g = subprocess.check_output("hostname -I", shell=True).decode("utf-8").strip()
        if not g:
            g = "0.0.0.0"
    except Exception as e:
        print(f"⚠️ Failed to read IP address via hostname -I: {e}")
        g = "0.0.0.0"
    parts = g.split()
    if not parts:
        return ["0", "0", "0", "0"]
    ip = parts[0].split(".")
    if len(ip) != 4:
        return ["0", "0", "0", "0"]
    return ip


def _push_network_config_to_modbus() -> None:
    """
    Skriv IP, gateway og DNS til Modbus registre 211–222 samt netstatus til 466,
    som i functions.py:setIP/setNetOn.
    """
    ip = _get_ip_address_first_if()
    gw = _get_default_gateway_linux()
    dns = _get_default_dns_linux()

    print(f"ℹ️ Network info: IP={'.'.join(ip)}, GW={'.'.join(gw)}, DNS={'.'.join(dns)}")

    try:
        # IP: 211–214
        write_fc06(211, int(ip[0]))
        write_fc06(212, int(ip[1]))
        write_fc06(213, int(ip[2]))
        write_fc06(214, int(ip[3]))

        # Gateway: 215–218
        write_fc06(215, int(gw[0]))
        write_fc06(216, int(gw[1]))
        write_fc06(217, int(gw[2]))
        write_fc06(218, int(gw[3]))

        # DNS: 219–222
        write_fc06(219, int(dns[0]))
        write_fc06(220, int(dns[1]))
        write_fc06(221, int(dns[2]))
        write_fc06(222, int(dns[3]))

        print("✅ Wrote IP/gateway/DNS to Modbus (regs 211–222)")
    except Exception as e:
        print(f"❌ Failed to push network config to Modbus: {e}")

    try:
        # Netværksstatus: 466, værdi 1 (on), svarer til setNetOn i functions.py
        write_fc06(466, 1)
        print("✅ Set network status ON in Modbus (reg 466)")
    except Exception as e:
        print(f"❌ Failed to set network status in Modbus: {e}")


# Timers and persistent cache
last_coil_update = 0
last_fc04_update = 0
last_misc_update = 0

last_coils = {}
last_inputs = {}
last_writes = {
    "central_heating_config": CENTRAL_HEATING_CONFIG,
    "sv_installed": SV_INSTALLED,
}
last_published = None
FC04_REGISTERS = sorted(
    int(key.split("_")[1]) for key in filter_fc04_by_type(PUMP_TYPE, SV_INSTALLED)
)

# Curve configuration maps (for command processing)
CURVE_MAPS = {
    0: {
        "write": {"12": 0x12F, "-12": 0x130},
        "read": {"12": 0x2F, "-12": 0x30},
    },
    1: {
        "write": {"12": 0x131, "-12": 0x132},
        "read": {"12": 0x31, "-12": 0x32},
    },
    2: {
        "write": {"12": 0x133, "-12": 0x134},
        "read": {"12": 0x33, "-12": 0x34},
    },
}

print(f"✅ Startup configuration: pump={PUMP_TYPE}, heating={CENTRAL_HEATING_CONFIG}, SV={SV_INSTALLED}")

def start_optional_features() -> tuple[Optional["MqttBridge"], Optional["BridgeHistory"]]:
    transport = None
    recorder = None
    active_sensors = filter_fc04_by_type(PUMP_TYPE, SV_INSTALLED)
    if MQTT_ENABLED:
        from bridge_mqtt import MqttBridge

        transport = MqttBridge(
            pump_type=PUMP_TYPE, pump_id=PUMP_ID, sw_top=SWTOP, sw_bot=SWBOT,
            coils=filter_coils_by_type(PUMP_TYPE), sensors=active_sensors,
            inactive_sensors=(set(fc04_labels_aw) | set(fc04_labels_bw) | {"sensor_9"})
                             - active_sensors.keys(),
            command_topics=command_map, on_command=handle_command,
            remote_access=SIDECAR_ENABLED,
        )
        transport.start()
        atexit.register(transport.close)
    if SIDECAR_ENABLED:
        from bridge_history import BridgeHistory

        directory = Path(os.getenv("DVI_HISTORY_DIR", str(Path(STATE_PATH).resolve().parent)))
        recorder = BridgeHistory(
            directory, Path(SCRIPT_DIR), pump_type=PUMP_TYPE,
            sensor_labels=active_sensors.values(),
        )
        recorder.start()
        atexit.register(recorder.close)
    return transport, recorder


mqtt_transport, history_recorder = start_optional_features()

# Skriv IP/gateway/DNS og netstatus til DVI via STM32 bridge ved opstart
_push_network_config_to_modbus()

shutdown_requested = threading.Event()
signal.signal(signal.SIGTERM, lambda _signum, _frame: shutdown_requested.set())
signal.signal(signal.SIGINT, lambda _signum, _frame: shutdown_requested.set())

while not shutdown_requested.is_set():
    now = time.time()

    # Process file-based commands (standalone mode)
    if SIDECAR_ENABLED:
        process_file_commands()

    # Coils every 13s
    if now - last_coil_update >= 13:
        coils = read_coils()
        last_coils = dict(sorted(coils.items()))
        last_coil_update = now

    # FC04 sensors every 17s
    if now - last_fc04_update >= 17:
        fc04_raw = {}
        for reg in FC04_REGISTERS:
            val = read_input(reg, signed=True)
            if val is not None:
                fc04_raw[f"sensor_{reg}"] = val

        update_fc04_readings(fc04_raw, PUMP_TYPE, SV_INSTALLED, last_inputs)

        # EM23 power (FC04) - 32-bit value from MSW (0x23) and LSW (0x24)
        msw = read_input(0x23)
        lsw = read_input(0x24)
        if msw is not None and lsw is not None:
            raw_power = (msw << 16) + lsw
            last_inputs["em23_power"] = round(raw_power * 0.0001, 3)

        last_fc04_update = now

    # EM23 energy + curve temp + FC06 reads every 60s
    if now - last_misc_update >= 60:
        msw = read_input(0x25)
        lsw = read_input(0x26)
        if msw is not None and lsw is not None:
            raw_energy = (msw << 16) + lsw
            last_inputs["em23_energy"] = round(raw_energy * 0.1, 1)

        # Base FC06 set (no static curve_set entries)
        fc06_regs_60s = {
            0x01: "cv_mode",
            0x02: "cv_curve",
            0x03: "cv_setpoint",
            0x04: "cv_night",
            0x0A: "vv_mode",
            0x0B: "vv_setpoint",
            0x0C: "vv_schedule",
            0x0F: "aux_heating",
            0x9C: "heatpump_state",
            0xA1: "comp_hours",
            0xA2: "vv_hours",
            0xA3: "heating_hours",
            0xD0: "curve_temp",
            0x1B: "cv_max",
            0x1C: "cv_min",
#            0x8D: "outdoor_cal"
        }

        # Define adjustments: reg -> (multiplier, decimals)
        fc06_adjustments = {
            0xD0: (0.1, 1),   # curve_temp
            0x8D: (0.1, 1)    # outdoor_cal
        }

        # Define which FC06 registers are signed
        signed_fc06 = {0x8D}  # outdoor_cal
        
        # Read base FC06 set
        for reg, label in fc06_regs_60s.items():
            val = read_via_fc06(reg, signed=(reg in signed_fc06))
            if val is not None:
                if reg in fc06_adjustments:
                    mult, decimals = fc06_adjustments[reg]
                    last_writes[label] = round(val * mult, decimals)
                else:
                    last_writes[label] = val

        # Use startup M6 configuration to decide curve_set registers.
        config_val = CENTRAL_HEATING_CONFIG
        if isinstance(config_val, int):
            curve_cfg = CURVE_MAPS.get(config_val)
            if curve_cfg:
                # FC06 on write addresses can change the curve; poll readback addresses only.
                for key, reg in curve_cfg["read"].items():
                    val = read_via_fc06(reg)
                    if val is not None:
                        read_key = f"curve_set_{key}_read"
                        last_writes[read_key] = val
                        last_writes[f"curve_set_{key}"] = val  # backwards compatibility

        last_misc_update = now

    if history_recorder is not None:
        history_recorder.record(last_inputs, last_writes, last_coils, now)

    # Final payload from cached values
    full_payload = {
        "coils": last_coils,
        "input_registers": dict(sorted(last_inputs.items())),
        "write_registers": dict(sorted(last_writes.items()))
    }
    full_payload["sv_installed"] = int(last_writes.get("sv_installed", 0))
    if SIDECAR_ENABLED:
        full_payload["open_request"] = _build_open_request_payload()
    # Eksponér pumpid, pump_type, SW-versioner + install/service date i measurement payload
    if PUMP_TYPE:
        full_payload["pump_type"] = PUMP_TYPE
    if PUMP_ID:
        full_payload["pumpid"] = PUMP_ID
    if SWBOT:
        full_payload["sw_bot"] = SWBOT
    if SWTOP:
        full_payload["sw_top"] = SWTOP
    if INSTALL_DD and INSTALL_MM and INSTALL_YY:
        full_payload["install_date"] = {
            "dd": INSTALL_DD,
            "mm": INSTALL_MM,
            "yy": INSTALL_YY,
        }
    if SERVICE_DD and SERVICE_MM and SERVICE_YY:
        full_payload["service_date"] = {
            "dd": SERVICE_DD,
            "mm": SERVICE_MM,
            "yy": SERVICE_YY,
        }

    # Only publish if payload changed
    if full_payload != last_published:
        if mqtt_transport is not None:
            mqtt_transport.publish(full_payload)
        if SIDECAR_ENABLED:
            write_state_atomic(full_payload)
        last_published = full_payload

    shutdown_requested.wait(1)

if history_recorder is not None:
    history_recorder.close()
if mqtt_transport is not None:
    mqtt_transport.close()