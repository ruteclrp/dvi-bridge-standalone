# -*- coding: utf-8 -*-
"""
Læser FABNR/pumpid, SW-versioner (bot/top) og datoer (install/service)
direkte fra DVI'en via modbus_tk og skriver resultaterne til:
  - ./config.cfg  (JSON med feltet "pumpid")
  - ./fabnr.cfg   (ren tekst med pumpid)
  - ./.env        (linjer FABNR=<pumpid>, SWBOT=<x.yz>, SWTOP=<x.yz>,
                   SERVICE_DD, SERVICE_MM, SERVICE_YY)
Kør dette script på en Pi, der er direkte forbundet til DVI'en (uden STM32-bridge).
"""

from __future__ import annotations

import json
import os
import stat
import sys
import tempfile
import time

import serial
from dotenv import load_dotenv
from modbus_tk import modbus_rtu

# ---- Konfiguration ---------------------------------------------------------

load_dotenv()
MODBUS_PORT = os.getenv("SERIAL_PORT", "").strip() or "/dev/ttyACM0"
SLAVE_ADDR = 16
FUNCTION_CODE = 6
FABNR_ADDR = 153  # register 153
SWBOT_ADDR = 154
SWTOP_ADDR = 155
INDA_ADDR = 151  # installation date (INDA)
SEDA_ADDR = 152  # service date (SEDA)
QUANTITY = 1

STATIC_FEATURE_REGISTERS = {
    "PUMP_TYPE": (0x15, {0: "AW", 1: "BW"}),
    "CENTRAL_HEATING_CONFIG": (0x1A, {0: "0", 1: "1", 2: "2"}),
    "SV_INSTALLED": (0x29, {0: "0", 1: "1"}),
}

# Filer placeres i samme dir som dette script
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(BASE_DIR, "config.cfg")
FABNR_PATH = os.path.join(BASE_DIR, "fabnr.cfg")
ENV_PATH = os.path.join(BASE_DIR, ".env")

# ---------------------------------------------------------------------------


def open_master():
    ser = serial.Serial(
        port=MODBUS_PORT,
        baudrate=9600,
        bytesize=8,
        parity="N",
        stopbits=1,
        xonxoff=0,
    )
    master = modbus_rtu.RtuMaster(ser, interchar_multiplier=20, interframe_multiplier=40)
    master.set_timeout(2.0)
    return master


def read_static_features(master):
    features = {}
    for key, (register, values) in STATIC_FEATURE_REGISTERS.items():
        echoed_register, value = master.execute(
            SLAVE_ADDR, FUNCTION_CODE, register, output_value=0,
        )
        if echoed_register != register or value not in values:
            raise ValueError(f"Invalid {key} response from 0x{register:02X}: {(echoed_register, value)}")
        features[key] = values[value]
    return features


def read_fabnr_raw(master):
    """
    Genskaber den gamle modbusopen(16, 6, 153, 1) med data_format="BBBBBB".
    Returnerer en sekvens med mindst 6 elementer, hvor index 3,4,5 er FABNR-bytes.
    """
    out = master.execute(
        SLAVE_ADDR,
        FUNCTION_CODE,
        FABNR_ADDR,
        QUANTITY,
        data_format="BBBBBB",
        expected_length=10,
    )
    return out


def convert_fabnr_to_pumpid(fabnr_seq):
    """
    Samme logik som i functions.checkFirstStart():
      FABNR = modbusopen(16, 6, 153, 1)
      FABconv = ("%0.2X" % (FABNR[3]), "%0.2X" % (FABNR[4]), "%0.2X" % (FABNR[5]))
      ... pad "1".."9" til "01".."09" ...
      FABarray = FABconv2[0] + FABconv2[1] + FABconv2[2]
      FABout = int(FABarray, 16)
    """
    if len(fabnr_seq) < 6:
        raise ValueError("FABNR sequence too short: %r" % (fabnr_seq,))

    b3, b4, b5 = fabnr_seq[3], fabnr_seq[4], fabnr_seq[5]

    def fmt_byte(val):
        s = "%0.2X" % (val,)
        # gammel kode lavede speciel håndtering af "1".."9"
        if s == "1":
            s = "01"
        elif s == "2":
            s = "02"
        elif s == "3":
            s = "03"
        elif s == "4":
            s = "04"
        elif s == "5":
            s = "05"
        elif s == "6":
            s = "06"
        elif s == "7":
            s = "07"
        elif s == "8":
            s = "08"
        elif s == "9":
            s = "09"
        return s

    h3 = fmt_byte(b3)
    h4 = fmt_byte(b4)
    h5 = fmt_byte(b5)
    fab_hex = h3 + h4 + h5
    fabout = int(fab_hex, 16)
    return fabout


def read_sw_version_raw(master, addr):
    """
    Genskaber SWBOT/SWTOP læsning:
      SWBOT = modbusopen(16, 6, 154, 1)  # data_format="BBBBB"
      SWTOP = modbusopen(16, 6, 155, 1)
    """
    out = master.execute(
        SLAVE_ADDR,
        FUNCTION_CODE,
        addr,
        QUANTITY,
        data_format="BBBBB",
        expected_length=10,
    )
    return out


def convert_sw_to_float(sw_seq):
    """
    Samme logik som i checkDVIVersion/getSystemStatusData:
      SWBOT2 = float(chr(SWBOT[2]) + "." + chr(SWBOT[3]) + chr(SWBOT[4]))
    """
    if len(sw_seq) < 5:
        raise ValueError("SW sequence too short: %r" % (sw_seq,))
    major = chr(sw_seq[2])
    minor1 = chr(sw_seq[3])
    minor2 = chr(sw_seq[4])
    s = f"{major}.{minor1}{minor2}"
    return float(s), s  # både float og strengrepræsentation


def _update_env_keys(values: dict[str, str], *, force: bool = False):
    env_lines = []
    original_stat = None
    if os.path.isfile(ENV_PATH):
        original_stat = os.stat(ENV_PATH)
        with open(ENV_PATH, "r", encoding="utf-8") as f:
            env_lines = f.readlines()

    changed = []
    for key, value in values.items():
        found_idx = next(
            (idx for idx, line in enumerate(env_lines) if line.startswith(f"{key}=")),
            None,
        )
        if found_idx is not None and not force:
            continue

        new_line = f"{key}={value}\n"
        if found_idx is not None and env_lines[found_idx] == new_line:
            continue
        if found_idx is None:
            if env_lines and not env_lines[-1].endswith("\n"):
                env_lines[-1] += "\n"
            env_lines.append(new_line)
        else:
            env_lines[found_idx] = new_line
        changed.append(key)

    if not changed:
        return False

    tmp_path = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=os.path.dirname(os.path.abspath(ENV_PATH)),
            prefix=".env-", delete=False,
        ) as tmp:
            tmp_path = tmp.name
            if original_stat is not None:
                current_stat = os.fstat(tmp.fileno())
                if (current_stat.st_uid, current_stat.st_gid) != (original_stat.st_uid, original_stat.st_gid):
                    os.fchown(tmp.fileno(), original_stat.st_uid, original_stat.st_gid)
                os.fchmod(tmp.fileno(), stat.S_IMODE(original_stat.st_mode))
            tmp.writelines(env_lines)
            tmp.flush()
            os.fsync(tmp.fileno())
        os.replace(tmp_path, ENV_PATH)
    finally:
        if tmp_path is not None and os.path.exists(tmp_path):
            os.unlink(tmp_path)
    print(f"💾 Updated {ENV_PATH}: {', '.join(changed)}")
    return True


def _update_env_key(key: str, value: str, *, force: bool = False):
    return _update_env_keys({key: value}, force=force)


def read_date_raw(master, addr):
    """
    Læser INDA/SEDA som i gammel kode:
      INDA = modbusopen(16, 6, 151, 1)  # data_format="BBBBB"
      SEDA = modbusopen(16, 6, 152, 1)
    Layout: [slave, func, DD, MM, YY, ...]
    """
    out = master.execute(
        SLAVE_ADDR,
        FUNCTION_CODE,
        addr,
        QUANTITY,
        data_format="BBBBB",
        expected_length=10,
    )
    return out


def convert_date_to_dict(date_seq):
    """
    Konverterer [slave, func, DD, MM, YY, ...] til dict:
      {"DD": int, "MM": int, "YY": int}
    """
    if len(date_seq) < 5:
        raise ValueError("Date sequence too short: %r" % (date_seq,))
    dd = int(date_seq[2])
    mm = int(date_seq[3])
    yy = int(date_seq[4])
    return {"DD": dd, "MM": mm, "YY": yy}


def persist_static_values(
    pumpid: int,
    swbot_str: str | None = None,
    swtop_str: str | None = None,
    install_date: dict | None = None,
    service_date: dict | None = None,
):
    # Skriv fabnr.cfg som ren tekst (kun hvis FABNR ikke allerede findes i .env)
    env_fabnr = None
    if os.path.isfile(ENV_PATH):
        try:
            with open(ENV_PATH, "r", encoding="utf-8") as f:
                for line in f:
                    if line.strip().startswith("FABNR="):
                        env_fabnr = line.strip().split("=", 1)[1]
                        break
        except Exception:
            env_fabnr = None

    if env_fabnr is None:
        with open(FABNR_PATH, "w", encoding="utf-8") as f:
            f.write(str(pumpid) + "\n")
        print(f"💾 Wrote FABNR to {FABNR_PATH}: {pumpid}")

        # Skriv/merge config.cfg som JSON
        cfg = {}
        if os.path.isfile(CONFIG_PATH):
            try:
                with open(CONFIG_PATH, "r", encoding="utf-8") as f:
                    cfg = json.load(f)
            except Exception:
                cfg = {}
        cfg["pumpid"] = pumpid
        if "accesstoken" not in cfg:
            cfg["accesstoken"] = ""
        with open(CONFIG_PATH, "w", encoding="utf-8") as f:
            json.dump(cfg, f)
        print(f"💾 Stored pumpid in {CONFIG_PATH}: {pumpid}")

        # Kun hvis FABNR ikke fandtes i .env, sæt FABNR=<pumpid>
        _update_env_key("FABNR", str(pumpid))
    else:
        print(f"ℹ️ FABNR already present in .env ({env_fabnr}), not overwriting.")

    # SWBOT/SWTOP opdateres altid i .env (de kan ændres ved firmwareopdatering)
    if swbot_str is not None:
        _update_env_key("SWBOT", swbot_str, force=True)
    if swtop_str is not None:
        _update_env_key("SWTOP", swtop_str, force=True)

    # Installationsdato: INSTALL_DD / INSTALL_MM / INSTALL_YY
    if install_date is not None:
        _update_env_key("INSTALL_DD", str(install_date["DD"]))
        _update_env_key("INSTALL_MM", str(install_date["MM"]))
        _update_env_key("INSTALL_YY", str(install_date["YY"]))

    # Service-dato: SERVICE_DD / SERVICE_MM / SERVICE_YY
    if service_date is not None:
        _update_env_key("SERVICE_DD", str(service_date["DD"]), force=True)
        _update_env_key("SERVICE_MM", str(service_date["MM"]), force=True)
        _update_env_key("SERVICE_YY", str(service_date["YY"]), force=True)


def main():
    print(f"Connecting to Modbus slave {SLAVE_ADDR} on {MODBUS_PORT} ...")
    try:
        master = open_master()
    except Exception as e:
        print(f"❌ Could not open Modbus master on {MODBUS_PORT}: {e}")
        sys.exit(1)

    try:
        time.sleep(0.5)

        features = read_static_features(master)
        _update_env_keys(features, force=True)
        print(f"✅ Static configuration: {features}")

        # FABNR
        fabnr_raw = read_fabnr_raw(master)
        print(f"✅ Raw FABNR response: {fabnr_raw!r}")
        pumpid = convert_fabnr_to_pumpid(fabnr_raw)
        print(f"🆔 Computed pumpid from FABNR: {pumpid}")

        # SWBOT/SWTOP
        try:
            swbot_raw = read_sw_version_raw(master, SWBOT_ADDR)
            swbot_float, swbot_str = convert_sw_to_float(swbot_raw)
            print(f"🧩 SWBOT raw: {swbot_raw!r} -> {swbot_str} ({swbot_float})")
        except Exception as e:
            print(f"⚠️ Failed to read/convert SWBOT: {e}")
            swbot_str = None

        try:
            swtop_raw = read_sw_version_raw(master, SWTOP_ADDR)
            swtop_float, swtop_str = convert_sw_to_float(swtop_raw)
            print(f"🧩 SWTOP raw: {swtop_raw!r} -> {swtop_str} ({swtop_float})")
        except Exception as e:
            print(f"⚠️ Failed to read/convert SWTOP: {e}")
            swtop_str = None

        # Install date (INDA)
        try:
            inda_raw = read_date_raw(master, INDA_ADDR)
            install_date = convert_date_to_dict(inda_raw)
            print(f"📅 INDA raw: {inda_raw!r} -> {install_date}")
        except Exception as e:
            print(f"⚠️ Failed to read/convert INDA: {e}")
            install_date = None

        # Service date (SEDA)
        try:
            seda_raw = read_date_raw(master, SEDA_ADDR)
            service_date = convert_date_to_dict(seda_raw)
            print(f"📅 SEDA raw: {seda_raw!r} -> {service_date}")
        except Exception as e:
            print(f"⚠️ Failed to read/convert SEDA: {e}")
            service_date = None

        persist_static_values(pumpid, swbot_str, swtop_str, install_date, service_date)
        print("✅ Done.")
    except Exception as e:
        print(f"❌ Failed to read/convert static values: {e}")
        sys.exit(1)
    finally:
        try:
            master.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
