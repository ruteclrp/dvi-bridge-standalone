import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import { selectDiagramArtwork, updateDiagramArtwork } from "../www/dvi-card/dvi/diagram.js";
import { HassAdapter } from "../www/hass-adapter.js";

test("sidecar starts in the device's light or dark mode rather than forcing dark", () => {
  const previousWindow = globalThis.window;
  try {
    for (const darkMode of [false, true]) {
      globalThis.window = {
        matchMedia: query => {
          assert.equal(query, "(prefers-color-scheme: dark)");
          return { matches: darkMode };
        },
      };
      assert.equal(new HassAdapter().themes.darkMode, darkMode);
    }
  } finally {
    globalThis.window = previousWindow;
  }
});

const config = {
  pump_type: "sensor.pump_type",
  comp_icon: "binary_sensor.soft_starter_compressor",
  circ_pump_warm_side: "binary_sensor.circ_pump_warm_side",
  three_way_shunt_vv_open_close: "binary_sensor.three_way_shunt_vv_open_close",
  cv_pump_icon: "binary_sensor.circ_pump_cv",
  heating_element: "binary_sensor.heating_element",
  defrost_icon: "binary_sensor.four_way_valve_defrost",
  liquid_injection_solenoid_valve: "binary_sensor.liquid_injection_solenoid_valve",
  circ_pump_geothermal: "binary_sensor.circ_pump_geothermal",
  sv_installed: "binary_sensor.sv_installed",
  circ_pump_sv: "binary_sensor.circ_pump_sv",
  aux_heating: "select.aux_heating",
};

const selectSidecarDiagram = values => selectDiagramArtwork(values, config);
const updateSidecarDiagram = (card, values) =>
  updateDiagramArtwork(card.shadowRoot.getElementById("diagram"), values, config, "/dvi-card/dvi/");

function states(overrides = {}) {
  const values = {
    "sensor.pump_type": "AW",
    "binary_sensor.soft_starter_compressor": "off",
    "binary_sensor.circ_pump_warm_side": "off",
    "binary_sensor.three_way_shunt_vv_open_close": "off",
    "binary_sensor.circ_pump_cv": "off",
    "binary_sensor.heating_element": "off",
    "binary_sensor.four_way_valve_defrost": "off",
    "binary_sensor.liquid_injection_solenoid_valve": "off",
    "binary_sensor.circ_pump_geothermal": "off",
    "binary_sensor.sv_installed": "off",
    "binary_sensor.circ_pump_sv": "off",
    "select.aux_heating": "Off",
    ...overrides,
  };
  return Object.fromEntries(Object.entries(values).map(([id, state]) => [id, { state }]));
}

function names(result) {
  return result.tiles.map(item => item.path.split("/").pop());
}

test("SV installation selects the solar A9 artwork variants", () => {
  const values = states({
    "binary_sensor.sv_installed": "on",
    "binary_sensor.circ_pump_warm_side": "on",
  });
  assert.equal(names(selectSidecarDiagram(values))[5], "A9-1-4-solar.gif");

  values["binary_sensor.three_way_shunt_vv_open_close"].state = "on";
  assert.equal(names(selectSidecarDiagram(values))[5], "A9-vv-4-solar.gif");

  values["binary_sensor.circ_pump_warm_side"].state = "off";
  assert.equal(names(selectSidecarDiagram(values))[5], "A9-0-solar.gif");
});

test("solar collector follows the SV pump on AW and BW only when SV is installed", () => {
  for (const pumpType of ["AW", "BW"]) {
    const values = states({ "binary_sensor.circ_pump_sv": "on" });
    values["sensor.pump_type"].state = pumpType;
    assert.equal(names(selectSidecarDiagram(values))[0], "A1-0.gif");
    values["binary_sensor.sv_installed"].state = "on";
    const running = selectSidecarDiagram(values);
    assert.equal(names(running)[0], "A1-1-1.gif");
    assert.equal(running.tiles[0].path, `diagram/${pumpType === "BW" ? "VV" : "LV"}/A1-1-1.gif`);
    values["binary_sensor.circ_pump_sv"].state = "off";
    assert.equal(names(selectSidecarDiagram(values))[0], "A1-1.gif");
    values["binary_sensor.circ_pump_sv"].state = "unavailable";
    const unknown = selectSidecarDiagram(values);
    assert.equal(names(unknown)[0], "A1-1.gif");
    assert.ok(unknown.missing.includes("SV circulation"));
  }
});

test("AW compressor, buffer circulation and defrost are independent", () => {
  const values = states({ "binary_sensor.circ_pump_warm_side": "on" });
  let selected = names(selectSidecarDiagram(values));
  assert.deepEqual([selected[3], selected[4], selected[5]], ["A4-5.gif", "A5-2.gif", "A9-1-4.gif"]);

  values["binary_sensor.four_way_valve_defrost"].state = "on";
  selected = names(selectSidecarDiagram(values));
  assert.deepEqual([selected[3], selected[4], selected[5]],
    ["A4-5-defrost.gif", "A5-2-defrost.gif", "A9-1-4.gif"]);

  values["binary_sensor.soft_starter_compressor"].state = "on";
  values["binary_sensor.circ_pump_warm_side"].state = "off";
  selected = names(selectSidecarDiagram(values));
  assert.deepEqual([selected[3], selected[4], selected[5]],
    ["A4-5-defrost-4.gif", "A5-2-defrost-4.gif", "A9-0.gif"]);

  values["binary_sensor.four_way_valve_defrost"].state = "off";
  selected = names(selectSidecarDiagram(values));
  assert.deepEqual([selected[3], selected[4]], ["A4-5-4.gif", "A5-2-4.gif"]);
});

test("AW liquid injection is shown only during normal compressor operation", () => {
  const values = states({ "binary_sensor.soft_starter_compressor": "on" });
  const a4 = () => names(selectSidecarDiagram(values))[3];
  assert.equal(a4(), "A4-5-4.gif");

  values["binary_sensor.liquid_injection_solenoid_valve"].state = "on";
  assert.equal(a4(), "A4-5-4-injection-active.gif");
  values["binary_sensor.four_way_valve_defrost"].state = "on";
  assert.equal(a4(), "A4-5-defrost-4.gif");
  values["binary_sensor.four_way_valve_defrost"].state = "off";
  values["binary_sensor.soft_starter_compressor"].state = "off";
  assert.equal(a4(), "A4-5.gif");

  values["binary_sensor.soft_starter_compressor"].state = "on";
  values["binary_sensor.liquid_injection_solenoid_valve"].state = "unavailable";
  const unknown = selectSidecarDiagram(values);
  assert.equal(names(unknown)[3], "A4-5-4.gif");
  assert.ok(unknown.missing.includes("liquid injection"));

  values["sensor.pump_type"].state = "BW";
  assert.ok(!selectSidecarDiagram(values).missing.includes("liquid injection"));
});

test("BW geothermal circulation is independent of compressor and buffer", () => {
  const selected = names(selectSidecarDiagram(states({
    "sensor.pump_type": "BW",
    "binary_sensor.circ_pump_geothermal": "on",
    "binary_sensor.circ_pump_warm_side": "on",
  })));
  assert.deepEqual([selected[3], selected[4], selected[5]], ["A4-1-4.gif", "A5-1.gif", "A9-1-4.gif"]);
});

test("buffer return follows the warm-side pump and hot-water valve on AW and BW", () => {
  for (const pumpType of ["AW", "BW"]) {
    const values = states({ "sensor.pump_type": pumpType });
    const bufferTile = () => names(selectSidecarDiagram(values))[5];
    assert.equal(bufferTile(), "A9-0.gif");

    values["binary_sensor.three_way_shunt_vv_open_close"].state = "on";
    assert.equal(bufferTile(), "A9-0.gif");
    values["binary_sensor.circ_pump_warm_side"].state = "on";
    assert.equal(bufferTile(), "A9-vv-4.gif");
    values["binary_sensor.three_way_shunt_vv_open_close"].state = "off";
    assert.equal(bufferTile(), "A9-1-4.gif");
    values["binary_sensor.circ_pump_warm_side"].state = "off";
    assert.equal(bufferTile(), "A9-0.gif");
    values["binary_sensor.circ_pump_warm_side"].state = "on";

    values["binary_sensor.three_way_shunt_vv_open_close"].state = "unavailable";
    const unknown = selectSidecarDiagram(values);
    assert.equal(names(unknown)[5], "A9-1-4.gif");
    assert.ok(unknown.missing.includes("hot water return"));
  }
});

test("heating element and central heating use their actual signals", () => {
  const values = states({
    "select.aux_heating": "Automatic",
    "binary_sensor.circ_pump_cv": "on",
  });
  let selected = names(selectSidecarDiagram(values));
  assert.deepEqual(selected.slice(6), ["A6-1.gif", "A7-1-4.gif", "A8-1-4.gif"]);

  values["select.aux_heating"].state = "Off";
  values["binary_sensor.heating_element"].state = "on";
  values["binary_sensor.circ_pump_cv"].state = "off";
  selected = names(selectSidecarDiagram(values));
  assert.deepEqual(selected.slice(6), ["A6-1-4.gif", "A7-1.gif", "A8-1.gif"]);

  values["binary_sensor.heating_element"].state = "off";
  values["select.aux_heating"].state = "Backup operation";
  assert.equal(names(selectSidecarDiagram(values))[6], "A6-0.gif");
});

test("unavailable states are reported rather than silently treated as known off", () => {
  const values = states({
    "sensor.pump_type": "unknown",
    "binary_sensor.soft_starter_compressor": "unavailable",
    "binary_sensor.circ_pump_warm_side": null,
    "select.aux_heating": "unknown",
  });
  const result = selectSidecarDiagram(values);
  assert.deepEqual(result.missing, ["pump type", "compressor", "buffer circulation", "auxiliary mode"]);
  assert.equal(result.pumpType, "AW");
});

test("both layouts cover their canvas exactly", () => {
  for (const pumpType of ["AW", "BW"]) {
    const result = selectSidecarDiagram(states({ "sensor.pump_type": pumpType }));
    const coverage = new Uint8Array(result.layout.width * 380);
    for (const item of result.tiles) {
      for (let y = item.y; y < item.y + item.height; y++) {
        for (let x = item.x; x < item.x + item.width; x++) {
          coverage[y * result.layout.width + x]++;
        }
      }
    }
    assert.ok(coverage.every(count => count === 1), `${pumpType} contains a gap or overlap`);
  }
});

test("all selected artwork variants exist with their expected tile dimensions", () => {
  const scenarios = [
    {},
    { "binary_sensor.soft_starter_compressor": "on", "binary_sensor.circ_pump_warm_side": "on",
      "binary_sensor.circ_pump_cv": "on", "binary_sensor.heating_element": "on" },
    { "binary_sensor.four_way_valve_defrost": "on", "select.aux_heating": "Automatic" },
    { "binary_sensor.four_way_valve_defrost": "on", "binary_sensor.soft_starter_compressor": "on" },
    { "binary_sensor.soft_starter_compressor": "on", "binary_sensor.liquid_injection_solenoid_valve": "on" },
    { "binary_sensor.circ_pump_warm_side": "on", "binary_sensor.three_way_shunt_vv_open_close": "on" },
    { "sensor.pump_type": "BW" },
    { "sensor.pump_type": "BW", "binary_sensor.circ_pump_geothermal": "on",
      "binary_sensor.soft_starter_compressor": "on" },
    { "sensor.pump_type": "BW", "binary_sensor.sv_installed": "on" },
    { "sensor.pump_type": "BW", "binary_sensor.sv_installed": "on", "binary_sensor.circ_pump_sv": "on" },
    { "sensor.pump_type": "BW", "binary_sensor.sv_installed": "on",
      "binary_sensor.circ_pump_warm_side": "on", "binary_sensor.three_way_shunt_vv_open_close": "on" },
  ];
  for (const scenario of scenarios) {
    for (const item of selectSidecarDiagram(states(scenario)).tiles) {
      const file = readFileSync(new URL(`../www/dvi-card/dvi/${item.path}`, import.meta.url));
      assert.equal(file.subarray(0, 3).toString(), "GIF", item.path);
      assert.deepEqual([file.readUInt16LE(6), file.readUInt16LE(8)], [item.width, item.height], item.path);
    }
  }
});

test("unchanged state does not reset GIF backgrounds", () => {
  const properties = new Map();
  const writes = [];
  const diagram = {
    dataset: {},
    style: {
      getPropertyValue: name => properties.get(name) || "",
      setProperty: (name, value) => {
        properties.set(name, value);
        writes.push(name);
      },
    },
  };
  const root = {
    getElementById: () => diagram,
    querySelector: () => true,
  };
  const card = { shadowRoot: root };
  const values = states();
  updateSidecarDiagram(card, values);
  updateSidecarDiagram(card, values);
  assert.equal(writes.filter(name => name === "background-image").length, 1);
  values["binary_sensor.circ_pump_warm_side"].state = "on";
  updateSidecarDiagram(card, values);
  assert.equal(writes.filter(name => name === "background-image").length, 2);
  values["binary_sensor.soft_starter_compressor"].state = "on";
  updateSidecarDiagram(card, values);
  values["binary_sensor.liquid_injection_solenoid_valve"].state = "on";
  updateSidecarDiagram(card, values);
  assert.equal(writes.filter(name => name === "background-image").length, 4);
  assert.ok(diagram.dataset.diagramImages.includes("A4-5-4-injection-active.gif"));
  values["binary_sensor.liquid_injection_solenoid_valve"].state = "off";
  updateSidecarDiagram(card, values);
  assert.ok(!diagram.dataset.diagramImages.includes("injection-active"));
});

test("AW defrost swaps compressor temperature positions and restores them afterwards", () => {
  const properties = new Map();
  const diagram = {
    dataset: {},
    style: {
      getPropertyValue: name => properties.get(name) || "",
      setProperty: (name, value) => properties.set(name, value),
    },
  };
  const card = { shadowRoot: { getElementById: () => diagram, querySelector: () => true } };
  const values = states({ "binary_sensor.soft_starter_compressor": "on" });
  const positions = () => [properties.get("--diagram-hp"), properties.get("--diagram-lp")];

  updateSidecarDiagram(card, values);
  const normal = positions();
  assert.notEqual(normal[0], normal[1]);

  values["binary_sensor.four_way_valve_defrost"].state = "on";
  updateSidecarDiagram(card, values);
  assert.deepEqual(positions(), [normal[1], normal[0]]);
  assert.ok(diagram.dataset.diagramImages.includes("A5-2-defrost-4.gif"));

  values["binary_sensor.four_way_valve_defrost"].state = "off";
  updateSidecarDiagram(card, values);
  assert.deepEqual(positions(), normal);

  values["binary_sensor.four_way_valve_defrost"].state = "unavailable";
  updateSidecarDiagram(card, values);
  assert.deepEqual(positions(), normal);
  assert.match(diagram.dataset.diagramWarning, /defrost/);

  values["sensor.pump_type"].state = "BW";
  updateSidecarDiagram(card, values);
  const bwNormal = positions();
  values["binary_sensor.four_way_valve_defrost"].state = "on";
  updateSidecarDiagram(card, values);
  assert.deepEqual(positions(), bwNormal);
});
