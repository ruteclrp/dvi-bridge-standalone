# DVI Heat Pump Bridge

Experimental Home Assistant OS app that connects a DVI heat pump to Home
Assistant using MQTT. It runs the `ha` profile of bridge release
`v8.1.0-beta-2`; it does not include the standalone sidecar or an MQTT broker.

## Installation

1. Connect the heat pump's USB interface to the Home Assistant machine. If
   Home Assistant OS runs in a VM, pass the USB device through to the VM.
2. Install and start the Mosquitto broker app, and configure Home Assistant's
   MQTT integration. Another reachable MQTT broker can be used instead.
3. Add `https://github.com/ruteclrp/dvi-bridge-standalone` under **Settings >
   Apps > Install app > Repositories**, then install **DVI Heat Pump Bridge**.
   The app is built on the Home Assistant machine and requires internet access.
   This repository must contain the add-on changes on its selected branch.
4. On the app's Configuration tab, select the heat pump serial device and
   configure the MQTT host, port and, if required, username and password. For
   Mosquitto on the same Home Assistant installation, `127.0.0.1` is the
   default host; its port 1883 must be exposed on the host. Use a
   broker-authorized username and password.
5. Start the app and check its log. MQTT discovery should add the DVI device
   to Home Assistant. Restart the app after changing its options.

The selected serial device is made available to the app by the Supervisor.
The app also uses the host network: the existing bridge writes network
information to the heat pump at startup. Only one process should use the heat
pump serial device at a time.

For local development before the repository changes are published, copy the
`ha_addon` folder into the HAOS `local_apps` folder and check for updates in
the app store. It will appear under Local apps.

Pump configuration is read at startup and cached in the app's persistent data.
Restart the app after changing the pump's hardware configuration. The bridge
release is pinned in the Dockerfile and must be updated together with its
checksum when upgrading the app.

This packaging has not yet been tested on physical HAOS hardware.
