# DVI LV Heatpump – Bridge & Home Assistant Card

This document describes both:

1. **DVI Modbus‑MQTT bridge** for Raspberry Pi (talks Modbus RTU with the heatpump and publishes data via MQTT with Home Assistant auto‑discovery).
2. **DVI LV Heatpump Lovelace card** – a custom frontend card that visualises the heatpump diagram, modes and temperatures and lets you change key settings directly from Home Assistant.

The repository is designed so both parts can live in the same project (bridge + card) and be distributed via Home Assistant Marketplace as a frontend card.

---

## A. Raspberry Pi Modbus‑MQTT Bridge

### Runtime packages

The Raspberry Pi releases share one Modbus bridge, with optional MQTT and history
modules:

| Installer mode | Runtime profile | Features |
| --- | --- | --- |
| `basic` | `ha` | Modbus, MQTT commands and HA discovery. HA records history; no local sensor history, usage snapshots, state/command files, web server or remote-access integration. |
| `sidecar` | `sidecar` | Modbus, SQLite history, daily usage, standalone web UI and remote-access components. No MQTT broker or HA installation required. |
| `complete` | `combined` | Both HA/MQTT and the standalone sidecar, history and remote-access components. |

Each package is self-contained. Install only the chosen package, not the basic
package followed by the sidecar package. Registration is still required to
activate remote access in the sidecar and combined installations.

`bridge_mqtt.py` owns MQTT connections, HA discovery and message delivery.
`bridge_history.py` owns sampling and daily consumption recording, using
`history_store.py` for SQLite persistence. The sidecar continues to exchange
state and commands with the bridge through local files, independently of MQTT.
Disabled modules are not imported or started.

The packaged `PROFILE` file beside `bridge.py` selects the runtime. An explicit
`--profile ha|sidecar|combined` argument overrides `DVI_BRIDGE_PROFILE` in the
environment, which overrides that file. Without any selection, existing manual
installations retain the combined behaviour. Only select profiles supported by
the modules and dependencies installed from that package.

For source installations, use `src/bridge/requirements-ha.txt`,
`src/bridge/requirements-sidecar.txt`, or the existing full
`src/bridge/requirements.txt`, respectively. Keep the matching runtime modules
beside the bridge when updating manually; copying only `bridge.py` is no longer
sufficient. Keep the shared `history_store.py` beside the bridge (or in its
parent directory) for sidecar/combined installations.

Build all three archives from a checkout with:

```sh
python3 script/build-rpi-packages.py v1.2.3
```

Archives are written to `release/`; the release workflow runs the same builder.
The updater preserves the selected profile. Older installations with a sidecar
and no `PROFILE` file upgrade to `combined` so MQTT is not unexpectedly disabled.
The HA-only package intentionally stops local history recording; existing history
files are not deleted.

### Publishing a beta or stable release on GitHub

1. Commit and push all source changes to the default branch (`main`), including
   the workflow and release-helper scripts.
2. Open **Actions > Build & Release DVI Packages > Run workflow** on GitHub.
3. Select `main`, enter an unused version such as `v8.0.0-beta-2`, and run it.
   Do not create the tag or GitHub release manually first.
4. Wait for both jobs, **prepare-release** and **build-release**, to succeed.
5. In Home Assistant Marketplace, enable beta/prerelease versions for the card
   and download the new version. Hard-refresh the browser or reopen the HA app.

The preparation job copies the complete card, its JavaScript modules, CSS and
diagram assets into `dist/`, writes `dist/VERSION`, and commits the result.
Only then does it create the version tag. The branch update and tag are pushed
atomically, so a rejected branch push cannot publish a tag with stale assets.
Actions must be allowed to push to the default branch and create tags.

The build job checks out that exact tag, verifies that `dist/` matches its card
source and version, builds all three Raspberry Pi packages plus the installer
archive, stores those archives under `bridge_assets/<version>/`, and publishes
the GitHub release. Versions containing `beta`, `alpha`, `pre` or `rc` are marked
as prereleases. The tagged card stays unchanged by the later archive commit.

For `v8.0.0-beta-2`, check the **tagged** `dist/VERSION`: it must say
`v8.0.0-beta-2`, not `v7.00`. Marketplace installs the selected tag, not the
latest files on `main`. Existing release tags must not be moved or reused.
Deleting and reinstalling a card cannot repair an already-stale release.

Tag-push builds remain supported, but reject tags whose card distribution is
outdated or incomplete. Prefer **Run workflow**, which prepares the tag safely.
If preparation succeeded and a later build job fails, use **Re-run failed jobs**
rather than starting another release with the same version.

### Prerequisites

- Raspberry Pi OS Lite (64‑bit) – when you install, **set the default username to `dviha`** to match the paths and examples in this guide.
- USB connection to DVI AW (LV) or BW (JV) heatpump
- MQTT broker for the HA or combined profile (e.g. Mosquitto in Home Assistant)
- Python 3.9+ and `wget`/`curl` on the Pi

### 1. Install required packages on the Pi

```bash
sudo apt update
sudo apt upgrade -y
sudo apt install -y wget curl python3 python3-pip python3-venv
```

### 2. Download a matching release and the installation scripts

Choose the release from the
[GitHub Releases](https://github.com/ruteclrp/dvi-bridge-standalone/releases)
page. Download `dvi-installation-scripts-<version>.rpi.tar.gz`, then extract and
run the installer:

```bash
cd /tmp
wget -O dvi-installation-scripts-vX.Y.Z.rpi.tar.gz \
  https://github.com/ruteclrp/dvi-bridge-standalone/releases/download/vX.Y.Z/dvi-installation-scripts-vX.Y.Z.rpi.tar.gz
tar xzf dvi-installation-scripts-vX.Y.Z.rpi.tar.gz
cd installation-scripts
./install.sh vX.Y.Z basic
```

Choose the installer mode that matches the desired runtime:

| Mode | Runtime profile | Use it for |
| --- | --- | --- |
| `basic` | `ha` | MQTT and Home Assistant discovery only |
| `sidecar` | `sidecar` | Standalone web UI, local history and remote access without MQTT |
| `complete` | `combined` | Home Assistant/MQTT plus the standalone web UI, history and remote access |

Install only one mode; do not run the basic package first and then add a
sidecar package. Replace `basic` in the command with `sidecar` or `complete`
when needed.

The installer creates `/home/dviha/dvi-bridge/venv`, extracts the selected
release, sets `/home/dviha/dvi-bridge/current`, creates a persistent `.env`,
and installs and starts the required systemd services.

### 3. Configure the bridge environment

Edit the persistent environment file:

```bash
nano /home/dviha/dvi-bridge/.env
```

For the `basic` and `complete` modes, set the broker and authentication values:

  MQTT_HOST=192.168.x.xxx
  MQTT_PORT=1883
  MQTT_USER=
  MQTT_PASS=

Leave `MQTT_USER` / `MQTT_PASS` empty if your broker does not require authentication.

#### Serial device override (including OpenWrt)

By default, the bridge auto-detects the STM32 device under
`/dev/serial/by-id/*STM32*`. If that directory is unavailable, as on some OpenWrt
installations, set the actual DVI serial device in `.env`, for example:

```dotenv
SERIAL_PORT=/dev/ttyACM0
```

The override applies to both the bridge and its startup static-value reader.
An exported `SERIAL_PORT` environment variable takes precedence over `.env`.
Unset or blank values preserve the existing defaults: STM32 auto-detection for
the bridge and `/dev/ttyACM0` for the standalone static-value reader.
A configured device that cannot be opened reports an error; the bridge does not
silently fall back to another port. Ensure the service user has permission to
access the selected device, then restart the bridge after changing the setting.

#### Startup hardware configuration (M1, M6 and M21)

The static-value reader reads these settings once on each bridge start and
automatically caches them in `.env`. They are not polled during normal operation
or re-read when Home Assistant reconnects.

| Pump setting | Register | Cached setting | Meaning |
| --- | --- | --- | --- |
| M1 | `0x15` | `PUMP_TYPE` | `0` = LV/AW, `1` = JV/BW; cached as `AW` or `BW` |
| M6 | `0x1A` | `CENTRAL_HEATING_CONFIG` | `0` = underfloor without shunt, `1` = underfloor with shunt, `2` = radiator/mixed |
| M21 | `0x29` | `SV_INSTALLED` | `0` = no solar installation, `1` = solar installed |

M1 selects the temperature sensors that are polled, published and recorded:
F6 (Evaporator) is AW-only; F13/F14 (brine temperatures) are BW-only.
**F7 (Outdoor) remains active on both types.** F9 is enabled only when M21 is `1`.
Discovery entries for inactive temperature sensors are removed on startup.
Previously recorded history is retained according to the normal retention policy.

M6 is installation configuration, not an operating mode. It is no longer
editable through HA, the card's CV chip, MQTT commands or the sidecar; HA exposes
it as a read-only diagnostic sensor instead and removes the old select discovery.
Normal heat-curve adjustments remain available and use the startup M6 value.
Change M1/M6/M21 on the pump during system configuration, then restart the bridge
to apply the new configuration. Do not edit the cached values as overrides.

If a static refresh fails, the bridge logs a warning and can use previously
saved, valid configuration. Missing or invalid cached settings fail startup
rather than guessing the pump type or heating system.
Update both `bridge.py` and `read_static_values_modbustk.py` together.

### 5. Check the bridge service

```bash
sudo systemctl status bridge.service
sudo journalctl -u bridge.service -f
```

The service should be `active (running)`. A working MQTT installation will log
the broker connection and publish JSON payloads on:

```text
dvi/measurement
```

If the bridge cannot open the serial device, ensure that `dviha` is a member of
the `dialout` group:

```bash
ls -l /dev/ttyACM0
```

Example ownership: `crw-rw---- 1 root dialout ... /dev/ttyACM0`

```bash
sudo usermod -aG dialout dviha
sudo systemctl restart bridge.service
```

Home Assistant will also receive MQTT discovery messages so entities are created automatically.
### 6. Running the bridge as standalone with sidecar

The sidecar package includes `src/sidecar/.env.example` with MQTT, backend,
and Cloudflare settings. Production owner onboarding does not require owners
to obtain tokens or Cloudflare credentials.

After installing `sidecar` or `complete`:

1. Set `REGISTRATION_PORTAL_URL=https://register.yourdomain.example` in the
   persistent `/home/dviha/dvi-bridge/.env`. This is a public address, not a secret.
2. Open the local sidecar UI and click **Register pump**.
3. Open the displayed owner-portal link and sign in using a Cloudflare Access
   email code. Enter the registration code shown on the bridge.
4. Confirm the pump identity and enter owner name, installation address and phone.
   The verified sign-in email becomes the registration email.
5. Approve linking. The bridge obtains its own credentials, configures remote
   access and starts its services automatically.

The owner portal is separate from the maker dashboard. Backend authorization
prevents owner identities from accessing administrative routes or another owner's
registration. Owner details remain on the backend, not on the bridge.
Local pump operation continues without registration or backend connectivity.
The production backend and Cloudflare applications must first be configured as
described in [Device registration](DEVICE_REGISTRATION.md#production-owner-onboarding).
Existing manually registered bridges remain registered; replacing or transferring
a registered bridge requires operator assistance, not another automatic claim.

For older installations, run `sudo ./setup-registration.sh` from the extracted
installation scripts to install the remote-access service units, then restart
`webbridge.service` after updating its Python dependencies and sidecar files.
The command-line `registration.py` flow remains available for legacy deployments
using manually supplied bootstrap credentials.

The sidecar web interface is available at:

```text
http://<Pi-IP-address>:5000
```

The standalone sidecar uses a copy of the Home Assistant card under
`src/sidecar/www/dvi-card`, including its AW (678 x 380) and BW (705 x 380)
diagram tiles. Keep this copy in sync with `src/dvi-card`.
After changing the card, update the copy with:

```sh
rsync -a --delete --exclude='.DS_Store' --exclude='/tests/' src/dvi-card/ src/sidecar/www/dvi-card/
```

The release workflow checks that the two copies match before packaging.
The shared diagram follows Home Assistant's light/dark theme, including changes
while the card is open. The standalone sidecar follows the device/browser's
light/dark preference: its page background and diagram update together without
a reload. In dark mode, the page background matches the charcoal diagram tiles.
Existing detail/history dialogs retain their dark styling.
Dark GIF tiles use a charcoal background and light-grey neutral details. Saturated
pipe colours are retained; white-blended colour shading is darkened to avoid pale
edges. Animation data and original light tiles are unchanged.
After editing the light GIFs, regenerate their dark palettes with
`python3 script/build-dark-diagrams.py`, then sync the sidecar copy as above.
This generator uses only the Python standard library and does not re-encode GIFs.
When SV is installed, the AW and BW diagrams display the solar collector and
animate it while the SV circulation pump (RE6) runs.
The F9 temperature is published while SV is installed.
The compressor and buffer-circulation pump are independent. AW defrost changes
the refrigerant diagram, swaps the compressor temperature indicator positions,
and stops the fan animation; each indicator retains its own sensor history.
The AW defrost icon below the evaporator stays visible when idle, turns orange
during defrost, and opens entity details when clicked.
Outside defrost, the compressor signal is used as the fan proxy because there
is no separate fan signal. BW source circulation follows the geothermal pump.
Central-heating circulation follows the CV pump. The auxiliary heater symbol is shown in
Automatic mode, and its animation follows the heating-element signal. Missing
or unavailable diagram states are identified by an on-diagram warning.

For both AW and BW, warm-side circulation animates the lower buffer-tank circuit
by default, or the upper circuit when the hot-water shunt (RE10) is on.
Only the selected circuit is drawn; when circulation is off, only the static
lower circuit is shown.
If the shunt state is unavailable, the lower circuit is shown with a warning.

The sidecar continues to run if the optional usage-summary module is absent,
with a warning and no usage chip. If the module is present, the chip is enabled.
The sidecar release workflow copies the sidecar `www` assets and the
shared card under `www/dvi-card`. For a Raspberry Pi update, use a verified
sidecar package or transfer the changed static files into the existing sidecar
`www` directory, preserving their paths and any locally installed optional
modules. This source change does not deploy anything to the Pi.

### Sensor history and SD-card writes

In the sidecar and combined profiles, the bridge samples history every 15 seconds,
but buffers samples in RAM and
commits them to `sensor_history.sqlite3` every five minutes in a background
worker. It no longer rewrites the complete JSON history on every sample.
SQLite uses WAL journaling with durable commits and periodic checkpoints.
The bounded buffer holds at most 4096 sensor points; storage failures are logged
and retried, and overflow is reported explicitly rather than blocking polling.

The sidecar includes buffered samples through a local Unix socket, so charts
do not wait for the next disk commit. If the bridge is stopped, charts show only
committed data and the sidecar logs a warning. The history API format is unchanged.
Update both bridge and sidecar together; sidecar and combined release packages
include `bridge_history.py` and the shared `history_store.py` module.

History keeps full resolution for 48 hours, then the latest point in each
minute bucket for 30 days. Hourly maintenance processes older history in small
transactions; compaction can lag by about an hour. Freed database pages are
reused instead of routinely vacuuming/rebuilding the file.

By default, the database and socket live beside the shared `state.json`.
The installation/update scripts set a stable history directory in the shared
`.env`, outside versioned releases. For manual installations, set an absolute,
**non-versioned** directory in the environment of **both** services, for example:

```dotenv
DVI_HISTORY_DIR=/home/dviha/dvi-bridge/history
```

Run both services as the same user, with write access to this directory.
On the first start, existing `sensor_history.json` beside the bridge script is
imported once, retaining unexpired data and leaving the JSON unchanged as a
recovery copy. Migration runs before polling starts and temporarily loads the
legacy JSON into memory. Invalid history fails startup rather than silently
discarding it. Migration completion is recorded transactionally in SQLite.
The update script stops the bridge before switching releases and carries the
legacy JSON forward for import. When upgrading manually into a new release
directory, copy the old JSON beside the new bridge script **before its first start**.

Normal stops/restarts (SIGTERM or Ctrl+C) flush pending samples. A power cut or
forced kill can lose approximately five minutes of recent history during normal operation
(longer if storage is failing). Back up a stopped database, or use SQLite's backup
API while running; do not copy just the main database file while WAL is active.


### 7. Install the systemd service (auto‑start on boot)

The `install.sh` script installs and starts the appropriate systemd units for
the selected mode:

- `basic`: `bridge.service`
- `sidecar`: `bridge.service` and `webbridge.service`
- `complete`: `bridge.service` and `webbridge.service`

Check the installed services with:

```bash
sudo systemctl status bridge.service
sudo systemctl status webbridge.service
```

When it is **active (running)** and your USB connection + Modbus wiring are correct, the heatpump data should be visible in Home Assistant via MQTT discovery.


---

## B. Home Assistant MQTT Entities

The bridge publishes a single JSON payload to:

```text
dvi/measurement
```

Example payload:

```json
{
  "coils": {
    "Soft starter Compressor": 1,
    "Circ. pump CV": 1
  },
  "input_registers": {
    "Outdoor": 4.6,
    "Storage tank CV": 36.9,
    "Storage tank VV": 52.9
  },
  "write_registers": {
    "cv_mode": 1,
    "vv_mode": 1,
    "vv_setpoint": 55,
    "curve_temp": 36.7
  }
}
```

On startup the bridge sends Home Assistant MQTT discovery messages for:

- Temperature sensors
- Binary sensors (coils)
- `number`/`select` entities for writable FC06 registers (modes, setpoints, etc.)

Heat-curve polling uses only the readback addresses (`0x2F`-`0x34`, selected
by the central-heating configuration). The corresponding write addresses
(`0x12F`-`0x134`) are used only for explicit heat-curve change commands, never
for polling.

As long as MQTT discovery is enabled in Home Assistant, all entities will appear automatically and are ready to be used by the custom Lovelace card.

---

## C. 

# DVI AW/BW Heatpump Lovelace Card

The **DVI Heatpump card** provides a full visual diagram of your AW or BW heatpump, live temperatures, compressor/pump status, mode controls, animated overlays, and popup panels for detailed settings.

It is fully compatible with Home Assistant Marketplace and includes a visual configuration editor.

---

## 🔧 Install via Marketplace

### 1. Open Marketplace
In Home Assistant Marketplace, open **Custom repositories**.

### 2. Add the repository  
- **URL:**  
  `https://github.com/ruteclrp/dvi-bridge-standalone`
- **Category:** `Dashboard`

Click **Add**.

### 3. Install the card  
In Marketplace, find:

**“DVI LV Heatpump Card”**

Click **Download**.  
Marketplace installs everything automatically into:

```
/config/www/community/dvi-bridge-standalone/
```

### 4. Reload browser  
Press **Ctrl+F5** (or full refresh on mobile) to ensure the new card files load.

---

## 🧩 Adding the card in Lovelace

1. Open any dashboard  
2. Click **Edit dashboard**  
3. Click **Add card**  
4. Select **DVI LV Heatpump Card**

### Automatic configuration (no YAML needed)
When adding the card in Lovelace, a full configuration UI appears.

1. Select your DVI LV MQTT device from the dropdown.
2. The card automatically detects all related entities on that device.
3. All fields are mapped instantly — no manual configuration required.

The auto-mapping includes:

* Heatpump state (Stand by / On)
* CV mode
* VV mode
* CV night mode
* VV schedule
* AUX electric heater mode
* Pump type (AW or BW) for correct diagram display
* All relevant temperature sensors (including BW cold side sensors)
* Pump / compressor / defrost binary sensors
* Entities for the popup panels (Info / CV / VV / AUX / Heatpump)

**Note:** The `pump_type` entity (sensor.pump_type) is automatically detected and used to display the correct diagram (AW = Air-to-Water with evaporator, BW = Brine-to-Water/Geothermal with cold side sensors). Make sure this entity is included in your configuration.

If you prefer full control, you can still override or manually edit any field in the Advanced entity mapping section.

---

## 📘 Requirements

### Optional (recommended)
**browser_mod** (installed from Marketplace)

Enables beautiful popup panels when clicking the top mode chips.

Add to configuration if required:

```yaml
browser_mod:
```

---

## 🎨 Features

- Animated AW or BW heating circuit diagram  
- Real‑time temperatures drawn directly in the diagram  
- Live compressor, CV pump, evaporator and defrost icon (AW), brine circuit (BW)   
- Mode bar with:
  - CV mode + sun/moon/clock based on night mode  
  - VV mode + schedule indicator  
  - AUX heating status  
  - Info chip showing EM23 power (if installed)
- Popups for Info, CV, VV, AUX  
- Buttons for:
  - CV/VV ON/OFF  
  - CV night mode (Timer / Day / Night)  
  - AUX modes (Off / Auto / On)  
  - VV setpoint ±1°C  
- Fully Marketplace-compatible asset loading (JS + images auto-loaded)

---

## 🛠 Troubleshooting

**Card does not appear in Add Card menu?**  
- Clear cache (Ctrl+F5)  
- Check **Settings → Dashboards → Resources**

**Popups not opening?**  
- Install `browser_mod`  
- Restart Home Assistant

**Entity not found?**  
- Check MQTT entity names: *Settings → Devices & Services → MQTT*

---

## 📄 License
MIT License


## E. Energy Dashboard (optional)

Home Assistant’s **Energy dashboard** can be extended with a sensor that reports the heatpump’s electricity consumption and (optionally) generated heat energy.

With the EM23 meter you already have:

- `sensor.dvi_lv_em23_power` (instant kW)
- `sensor.dvi_lv_em23_energy` (total kWh, `state_class: total_increasing`)

To use this in the Energy dashboard:

1. Make sure `sensor.dvi_lv_em23_energy` has:
   - `device_class: energy`
   - `unit_of_measurement: kWh`
   - `state_class: total_increasing`  
   (the bridge already publishes these via discovery)
2. Go to **Settings → Dashboards → Energy → Electricity grid → Setup** and select `sensor.dvi_lv_em23_energy` as a consumption source.

If you later add a calculated **heat output** sensor (COP × electric energy), you can add that as a custom energy source as well.

---

## F. Notes & Troubleshooting

- If the card does not load, open the browser console and check for 404 errors on the JS file or images.
- If popups do not appear when clicking the chips:
  - Confirm that `browser_mod` is installed and loaded.
  - Make sure your config includes the `browser_mod:` section (if required by your version).
- If some entities show as `entity not found`, open **Settings → Devices & Services → MQTT** and verify which entity IDs were created, then update the Lovelace YAML accordingly.
- If Modbus values look wrong (e.g. very large numbers instead of negative temperatures), double‑check the Modbus register format and scaling in `bridge.py`.
