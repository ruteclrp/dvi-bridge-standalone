import assert from "node:assert/strict";
import test from "node:test";
import { selectDiagramArtwork } from "../dvi/diagram.js";

const config = {
	pump_type: "sensor.pump_type",
	comp_icon: "binary_sensor.soft_starter_compressor",
	circ_pump_warm_side: "binary_sensor.circ_pump_warm_side",
	three_way_shunt_vv_open_close: "binary_sensor.three_way_shunt_vv_open_close",
	cv_pump_icon: "binary_sensor.circ_pump_cv",
	heating_element: "binary_sensor.heating_element",
	aux_heating: "select.aux_heating",
	defrost_icon: "binary_sensor.four_way_valve_defrost",
	liquid_injection_solenoid_valve: "binary_sensor.liquid_injection_solenoid_valve",
	circ_pump_geothermal: "binary_sensor.circ_pump_geothermal",
};

function states(overrides = {}) {
	const defaults = {
		"sensor.pump_type": "AW",
		"binary_sensor.soft_starter_compressor": "off",
		"binary_sensor.circ_pump_warm_side": "off",
		"binary_sensor.three_way_shunt_vv_open_close": "off",
		"binary_sensor.circ_pump_cv": "off",
		"binary_sensor.heating_element": "off",
		"select.aux_heating": "Off",
		"binary_sensor.four_way_valve_defrost": "off",
		"binary_sensor.liquid_injection_solenoid_valve": "off",
		"binary_sensor.circ_pump_geothermal": "off",
		...overrides,
	};
	return Object.fromEntries(
		Object.entries(defaults).map(([entityId, state]) => [entityId, { state }]),
	);
}

function tileNames(result) {
	return result.tiles.map(({ path }) => path.split("/").pop());
}

test("AW artwork shows injection during normal compressor operation, but not during defrost", () => {
	const values = states({
		"binary_sensor.soft_starter_compressor": "on",
		"binary_sensor.circ_pump_warm_side": "on",
		"binary_sensor.three_way_shunt_vv_open_close": "on",
		"binary_sensor.liquid_injection_solenoid_valve": "on",
	});

	let selected = tileNames(selectDiagramArtwork(values, config));
	assert.equal(selected[3], "A4-5-4-injection-active.gif");
	assert.equal(selected[5], "A9-vv-4.gif");

	values["binary_sensor.four_way_valve_defrost"].state = "on";
	selected = tileNames(selectDiagramArtwork(values, config));
	assert.equal(selected[3], "A4-5-defrost-4.gif");
	assert.equal(selected[4], "A5-2-defrost-4.gif");
});

test("BW artwork uses geothermal circulation without AW-only status requirements", () => {
	const values = states({
		"sensor.pump_type": "BW",
		"binary_sensor.soft_starter_compressor": "on",
		"binary_sensor.circ_pump_geothermal": "on",
	});
	const result = selectDiagramArtwork(values, config);
	const selected = tileNames(result);

	assert.equal(selected[3], "A4-1-4.gif");
	assert.equal(selected[4], "A5-1-4.gif");
	assert.ok(!result.missing.includes("defrost"));
	assert.ok(!result.missing.includes("liquid injection"));
});

test("entity lookup supports device-prefixed HA entity IDs without explicit mappings", () => {
	const values = Object.fromEntries(
		Object.entries(states()).map(([entityId, state]) => [
			entityId.replace(".", ".dvi_lv12_"),
			state,
		]),
	);
	const result = selectDiagramArtwork(values);

	assert.equal(result.pumpType, "AW");
	assert.deepEqual(result.missing, []);
});
