"""Optional MQTT transport and Home Assistant discovery."""

import json
import logging
import os
from typing import Callable, Iterable, Optional

import paho.mqtt.client as mqtt


class MqttBridge:
    def __init__(
        self, *, pump_type: str, pump_id: Optional[str], sw_top: Optional[str],
        sw_bot: Optional[str], coils: dict, sensors: dict, inactive_sensors: set,
        command_topics: Iterable[str], on_command: Callable[[str, str], None],
        remote_access: bool,
    ) -> None:
        identifiers = [f"dvi_{pump_type.lower()}"]
        if pump_id:
            identifiers.append(f"pump_{pump_id}")
        self.device = {
            "name": f"DVI {pump_type}",
            "identifiers": identifiers,
            "manufacturer": "DVI",
            "model": f"{pump_type} Heatpump",
        }
        if pump_id:
            self.device["serial_number"] = pump_id
        if sw_top or sw_bot:
            self.device["sw_version"] = sw_top or sw_bot
        self.coils = coils
        self.sensors = sensors
        self.inactive_sensors = inactive_sensors
        self.command_topics = tuple(command_topics)
        self.on_command = on_command
        self.remote_access = remote_access
        self.client = mqtt.Client()
        self.client.reconnect_delay_set(min_delay=1, max_delay=120)
        user = os.getenv("MQTT_USER")
        password = os.getenv("MQTT_PASS")
        if user and password:
            self.client.username_pw_set(user, password)
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self._started = False

    def start(self) -> None:
        self.client.connect(os.getenv("MQTT_HOST", "127.0.0.1"),
                            int(os.getenv("MQTT_PORT", "1883")), 60)
        self.client.loop_start()
        self._started = True

    def close(self) -> None:
        if self._started:
            self.client.disconnect()
            self.client.loop_stop()
            self._started = False

    def publish(self, payload: dict) -> None:
        self.client.publish("dvi/measurement", json.dumps(payload))

    def _on_connect(self, client, userdata, flags, rc) -> None:
        if rc != 0:
            logging.error("MQTT connection failed with code %s", rc)
            return
        for topic in self.command_topics:
            client.subscribe(topic)
        self.publish_all_discovery()

    def _on_message(self, client, userdata, message) -> None:
        try:
            payload = message.payload.decode().strip()
        except UnicodeDecodeError:
            logging.exception("Invalid UTF-8 command on %s", message.topic)
            return
        self.on_command(message.topic, payload)

    def _discover(self, domain: str, name: str, unique_id: str,
                  value_template: str, **attributes) -> None:
        payload = {
            "name": name,
            "state_topic": "dvi/measurement",
            "value_template": value_template,
            "unique_id": unique_id,
            "device": self.device,
            **attributes,
        }
        self.client.publish(f"homeassistant/{domain}/{unique_id}/config",
                            json.dumps(payload), retain=True)

    def _number(self, name: str, topic: str, template: str,
                minimum: int, maximum: int, **attributes) -> None:
        self._discover(
            "number", name, f"dvi_fc06_{name}", template,
            command_topic=f"dvi/command/{topic}", min=minimum, max=maximum,
            step=1, mode="box", **attributes,
        )

    def publish_all_discovery(self) -> None:
        self.client.publish(
            "homeassistant/select/dvi_fc06_central_heating_config/config", "", retain=True,
        )
        for key in self.inactive_sensors:
            self.client.publish(f"homeassistant/sensor/dvi_fc04_{key}/config", "", retain=True)
        for index, label in self.coils.items():
            self._discover(
                "binary_sensor", label, f"dvi_coil_{index}",
                f"{{{{ 'ON' if value_json.coils['{label}'] == 1 else 'OFF' }}}}",
                entity_category="diagnostic",
            )
        if self.remote_access:
            self._discover(
                "binary_sensor", "Open request", "dvi_open_request",
                "{{ 'ON' if value_json.open_request and value_json.open_request.state == 'on' else 'OFF' }}",
                json_attributes_topic="dvi/measurement",
                json_attributes_template="{{ value_json.open_request | default({}) | tojson }}",
            )
        else:
            self.client.publish("homeassistant/binary_sensor/dvi_open_request/config", "", retain=True)
        for key, label in self.sensors.items():
            self._discover(
                "sensor", label, f"dvi_fc04_{key}",
                f"{{{{ value_json.input_registers.get('{label}', 'unknown') }}}}",
                unit_of_measurement="\u00b0C", device_class="temperature", state_class="measurement",
            )

        self._discover(
            "sensor", "em23_power", "dvi_fc04_power",
            "{{ value_json.input_registers['em23_power'] | float | round(3) }}",
            unit_of_measurement="kW", device_class="power", state_class="measurement",
        )
        self._discover(
            "sensor", "em23_energy", "dvi_fc04_energy",
            "{{ value_json.input_registers['em23_energy'] }}",
            unit_of_measurement="kWh", device_class="energy", state_class="total_increasing",
        )
        static_sensors = (
            ("Installation Date", "install_date",
             "{{ '%s-%s-%s' | format(value_json.install_date.dd, value_json.install_date.mm, value_json.install_date.yy) }}"),
            ("Service Date", "service_date",
             "{{ '%s-%s-%s' | format(value_json.service_date.dd, value_json.service_date.mm, value_json.service_date.yy) }}"),
            ("Pump Type", "pump_type", "{{ value_json.pump_type }}"),
            ("Pump ID", "pumpid", "{{ value_json.pumpid }}"),
            ("Firmware Version Bottom", "sw_bot", "{{ value_json.sw_bot }}"),
            ("Firmware Version Top", "sw_top", "{{ value_json.sw_top }}"),
        )
        for name, key, template in static_sensors:
            attributes = {} if key == "pump_type" else {"entity_category": "diagnostic"}
            self._discover("sensor", name, f"dvi_static_{key}", template, **attributes)

        modes = (
            ("cv_mode", "cvstate", {0: "Off", 1: "On"}),
            ("cv_night", "cvnight", {0: "Timer", 1: "Constant day", 2: "Constant night"}),
            ("vv_mode", "vvstate", {0: "Off", 1: "On", 2: "Timer"}),
            ("vv_schedule", "vvschedule", {0: "Timer", 1: "Constant on", 2: "Constant off"}),
            ("aux_heating", "tvstate", {0: "Off", 1: "Automatic", 2: "Backup operation"}),
            ("heatpump_state", "heatpumpstate", {2: "Stand by", 4: "On"}),
        )
        for label, topic, mapping in modes:
            self._discover(
                "select", label, f"dvi_fc06_{label}",
                f"""
                      {{% set map = {mapping} %}}
                      {{{{ map[value_json.write_registers['{label}']] }}}}
                    """,
                command_topic=f"dvi/command/{topic}", options=list(mapping.values()),
            )
        self._number("cv_curve", "cvcurve", "{{ value_json.write_registers['cv_curve'] }}", 1, 20)
        self._number("vv_setpoint", "vvsetpoint", "{{ value_json.write_registers['vv_setpoint'] }}",
                     10, 60, unit_of_measurement="\u00b0C")
        for label, topic, minimum, maximum in (
            ("cv_max", "cvmax", 20, 55), ("cv_min", "cvmin", 10, 45),
        ):
            self._number(
                label, topic, f"{{{{ value_json.write_registers['{label}'] }}}}",
                minimum, maximum, unit_of_measurement="\u00b0C", entity_category="config",
            )
        for label in ("curve_temp", "cv_setpoint"):
            self._discover(
                "sensor", label, f"dvi_fc06_{label}",
                f"{{{{ value_json.write_registers['{label}'] }}}}",
                unit_of_measurement="\u00b0C", device_class="temperature", state_class="measurement",
            )
        for label in ("comp_hours", "vv_hours", "heating_hours"):
            self._discover(
                "sensor", label, f"dvi_fc06_{label}",
                f"{{{{ value_json.write_registers['{label}'] }}}}",
                unit_of_measurement="h", device_class="duration", state_class="total_increasing",
            )
        self._discover(
            "sensor", "Central heating configuration", "dvi_static_central_heating_config",
            """{% set map = {0: 'Under floor heating w/o shunt',
                        1: 'Under floor heating w. shunt', 2: 'Radiator and mixed systems'} %}
                        {{ map[value_json.write_registers['central_heating_config']] }}""",
            entity_category="diagnostic",
        )
        self._discover(
            "binary_sensor", "SV installed", "dvi_fc06_sv_installed",
            "{{ 'ON' if value_json.write_registers['sv_installed'] == 1 else 'OFF' }}",
            entity_category="diagnostic",
        )
        for point, topic in (("-12", "curveset-12"), ("12", "curveset12")):
            self._number(
                f"curve_set_{point}", topic,
                f"{{{{ value_json.write_registers['curve_set_{point}_read'] }}}}",
                10, 80, unit_of_measurement="\u00b0C", entity_category="config",
            )
