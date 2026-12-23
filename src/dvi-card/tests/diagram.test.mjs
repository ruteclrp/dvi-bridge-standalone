import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import { buildDiagramView, selectDiagramArtwork, updateDiagramArtwork } from "../dvi/diagram.js";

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
	sv_installed: "binary_sensor.sv_installed",
	circ_pump_sv: "binary_sensor.circ_pump_sv",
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
		"binary_sensor.sv_installed": "off",
		"binary_sensor.circ_pump_sv": "off",
		...overrides,
	};
	return Object.fromEntries(
		Object.entries(defaults).map(([entityId, state]) => [entityId, { state }]),
	);
}

function tileNames(result) {
	return result.tiles.map(({ path }) => path.split("/").pop());
}

test("CV chip omits legacy M6 controls while retaining normal mode controls", () => {
	const result = buildDiagramView({
		hass: { states: states() },
		config: {
			...config,
			heating_config: "select.custom_system_type",
			cv_entities: [
				"select.cv_mode",
				"select.custom_system_type",
				{ entity: "select.dvi_aw_central_heating_config" },
				{ type: "section", label: "Settings" },
				"select.cv_night",
			],
		},
		pumpType: "AW",
	});
	assert.deepEqual(result.chipGroups.cv.entities, [
		"select.cv_mode",
		{ type: "section", label: "Settings" },
		"select.cv_night",
	]);
});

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

test("SV installation selects the solar A9 artwork variants", () => {
	const values = states({
		"binary_sensor.sv_installed": "on",
		"binary_sensor.circ_pump_warm_side": "on",
	});
	assert.equal(tileNames(selectDiagramArtwork(values, config))[5], "A9-1-4-solar.gif");

	values["binary_sensor.three_way_shunt_vv_open_close"].state = "on";
	assert.equal(tileNames(selectDiagramArtwork(values, config))[5], "A9-vv-4-solar.gif");

	values["binary_sensor.circ_pump_warm_side"].state = "off";
	assert.equal(tileNames(selectDiagramArtwork(values, config))[5], "A9-0-solar.gif");
});

test("solar collector follows the SV pump on AW and BW only when SV is installed", () => {
	for (const pumpType of ["AW", "BW"]) {
		const values = states({ "binary_sensor.circ_pump_sv": "on" });
		values["sensor.pump_type"].state = pumpType;
		assert.equal(tileNames(selectDiagramArtwork(values, config))[0], "A1-0.gif");
		values["binary_sensor.sv_installed"].state = "on";
		const result = selectDiagramArtwork(values, config);
		assert.equal(tileNames(result)[0], "A1-1-1.gif");
		assert.equal(result.tiles[0].path, `diagram/${pumpType === "BW" ? "VV" : "LV"}/A1-1-1.gif`);
		values["binary_sensor.circ_pump_sv"].state = "off";
		assert.equal(tileNames(selectDiagramArtwork(values, config))[0], "A1-1.gif");
		values["binary_sensor.circ_pump_sv"].state = "unavailable";
		const unknown = selectDiagramArtwork(values, config);
		assert.equal(tileNames(unknown)[0], "A1-1.gif");
		assert.ok(unknown.missing.includes("SV circulation"));
	}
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

test("AW and BW diagrams use image-free interaction targets even when pumps are off", () => {
	for (const pumpType of ["AW", "BW"]) {
		const values = states({ "sensor.pump_type": pumpType, "select.aux_heating": "Automatic" });
		const view = buildDiagramView({
			hass: { states: values },
			config: { ...config, aux_entities: ["select.aux_heating"] },
			pumpType,
		});

		assert.doesNotMatch(view.diagramHtml, /<img\b/);
		assert.match(view.diagramHtml, /class="diagram-icon icon-hp-loop" data-icon-key="comp"/);
		assert.match(view.diagramHtml, /class="diagram-icon icon-comp-unit" data-icon-key="comp"/);
		assert.match(view.diagramHtml, /class="diagram-icon icon-cv-pump" data-icon-key="cvPump"/);
		assert.match(view.diagramHtml, /class="diagram-icon icon-cv-flow" data-icon-key="cvPump"/);
		assert.match(view.diagramHtml, /class="diagram-icon icon-aux-gif" data-icon-key="aux"/);
		assert.match(view.chipsHtml, /class="icon-aux chip-icon"\s+style="color:inherit;"/);
	}
});

test("artwork positions interaction targets on the matching AW and BW tiles", () => {
	for (const [pumpType, width, a4Width, a5Left, a3Left, a7Left] of [
		["AW", 678, 164, 164, 484, 564],
		["BW", 705, 191, 191, 511, 591],
	]) {
		const properties = new Map();
		const diagram = {
			dataset: {},
			style: {
				getPropertyValue: (key) => properties.get(key) || "",
				setProperty: (key, value) => properties.set(key, value),
			},
		};
		updateDiagramArtwork(diagram, states({ "sensor.pump_type": pumpType }), config, "/dvi/", pumpType);
		const percent = (value) => `${(100 * value / width).toFixed(6)}%`;
		assert.equal(properties.get("--diagram-a4-width"), percent(a4Width));
		assert.equal(properties.get("--diagram-a5-left"), percent(a5Left));
		assert.equal(properties.get("--diagram-a5-width"), percent(174));
		assert.equal(properties.get("--diagram-a3-left"), percent(a3Left));
		assert.equal(properties.get("--diagram-a7-left"), percent(a7Left));
	}
});

test("theme switches replace every tile without resetting unchanged animations or layout", () => {
	for (const pumpType of ["AW", "BW"]) {
		const properties = new Map();
		let imageWrites = 0;
		const diagram = {
			dataset: {},
			style: {
				getPropertyValue: (key) => properties.get(key) || "",
				setProperty: (key, value) => {
					properties.set(key, value);
					if (key === "background-image") imageWrites++;
				},
			},
		};
		const values = states({
			"sensor.pump_type": pumpType,
			"binary_sensor.soft_starter_compressor": "on",
			"binary_sensor.sv_installed": "on",
			"binary_sensor.circ_pump_sv": "on",
		});
		const update = (darkMode) =>
			updateDiagramArtwork(diagram, values, config, "/dvi/", pumpType, darkMode);
		update(false);
		const lightImages = properties.get("background-image");
		const positions = properties.get("background-position");
		update(true);
		assert.equal(properties.get("background-image"), lightImages.replaceAll("/diagram/", "/diagram-dark/"));
		assert.equal(properties.get("background-position"), positions);
		update(true);
		assert.equal(imageWrites, 2);
		for (const { path, width, height } of selectDiagramArtwork(values, config).tiles) {
			const darkPath = path.replace("diagram/", "diagram-dark/");
			const file = readFileSync(new URL(`../dvi/${darkPath}`, import.meta.url));
			assert.deepEqual([file.readUInt16LE(6), file.readUInt16LE(8)], [width, height], darkPath);
		}
		update(false);
		assert.equal(properties.get("background-image"), lightImages);
		assert.equal(imageWrites, 3);
	}
});

test("card follows HA theme changes even when all sensor states are unchanged", async () => {
	const previousHTMLElement = globalThis.HTMLElement;
	const previousCustomElements = globalThis.customElements;
	const previousWindow = globalThis.window;
	let Card;
	globalThis.HTMLElement = class { constructor() { this.dataset = {}; } };
	globalThis.window = {};
	globalThis.customElements = {
		get: () => undefined,
		define: (name, element) => { if (name === "dvi-heatpump-card") Card = element; },
	};
	try {
		await import("../dvi-heatpump-card.js");
		const card = new Card();
		const themes = [];
		card._renderDiagram = () => themes.push(card.dataset.theme);
		const values = states();
		card.hass = { states: values, themes: { darkMode: false } };
		card.hass = { states: values, themes: { darkMode: true } };
		card.hass = { states: values, themes: { darkMode: false } };
		assert.deepEqual(themes, ["light", "dark", "light"]);
	} finally {
		globalThis.HTMLElement = previousHTMLElement;
		globalThis.customElements = previousCustomElements;
		globalThis.window = previousWindow;
	}
});
