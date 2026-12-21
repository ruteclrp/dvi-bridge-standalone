const HEIGHT = 380;
const ASSET_ROOT = "/diagram";

const LAYOUTS = {
  AW: {
    width: 678,
    a1Width: 439,
    a4Width: 164,
    a5Left: 164,
    a9Left: 338,
    a2Left: 439,
    a3Left: 484,
    a7Left: 564,
    compressorShift: 27,
    tankShift: 128,
  },
  BW: {
    width: 705,
    a1Width: 466,
    a4Width: 191,
    a5Left: 191,
    a9Left: 365,
    a2Left: 466,
    a3Left: 511,
    a7Left: 591,
    compressorShift: 0,
    tankShift: 155,
  },
};

function binaryState(states, entityId, label, missing) {
  const state = states[entityId]?.state;
  if (state === "on") return true;
  if (state === "off") return false;
  missing.push(label);
  return false;
}

function tile(folder, name, x, y, width, height) {
  return { path: `${ASSET_ROOT}/${folder}/${name}`, x, y, width, height };
}

export function selectSidecarDiagram(states) {
  const missing = [];
  const type = states["sensor.pump_type"]?.state;
  if (type !== "AW" && type !== "BW") missing.push("pump type");
  const pumpType = type === "BW" ? "BW" : "AW";
  const layout = LAYOUTS[pumpType];
  const compressor = binaryState(states, "binary_sensor.soft_starter_compressor", "compressor", missing);
  const buffer = binaryState(states, "binary_sensor.circ_pump_warm_side", "buffer circulation", missing);
  const hotWater = binaryState(states, "binary_sensor.three_way_shunt_vv_open_close", "hot water return", missing);
  const heating = binaryState(states, "binary_sensor.circ_pump_cv", "central heating circulation", missing);
  const element = binaryState(states, "binary_sensor.heating_element", "heating element", missing);
  const auxiliaryMode = states["select.aux_heating"]?.state;
  if (!["Off", "Automatic", "Backup operation"].includes(auxiliaryMode)) {
    missing.push("auxiliary mode");
  }
  const auxiliary = element ? "A6-1-4.gif" : auxiliaryMode === "Automatic" ? "A6-1.gif" : "A6-0.gif";

  let a4;
  let a5;
  let defrost = false;
  if (pumpType === "AW") {
    defrost = binaryState(states, "binary_sensor.four_way_valve_defrost", "defrost", missing);
    const injection = binaryState(states, "binary_sensor.liquid_injection_solenoid_valve", "liquid injection", missing);
    a4 = defrost
      ? compressor ? "A4-5-defrost-4.gif" : "A4-5-defrost.gif"
      : compressor ? injection ? "A4-5-4-injection-active.gif" : "A4-5-4.gif" : "A4-5.gif";
    a5 = defrost
      ? compressor ? "A5-2-defrost-4.gif" : "A5-2-defrost.gif"
      : compressor ? "A5-2-4.gif" : "A5-2.gif";
  } else {
    const geothermal = binaryState(states, "binary_sensor.circ_pump_geothermal", "geothermal circulation", missing);
    a4 = geothermal ? "A4-1-4.gif" : "A4-1.gif";
    a5 = compressor ? "A5-1-4.gif" : "A5-1.gif";
  }

  const typeFolder = pumpType === "BW" ? "VV" : "LV";
  const tiles = [
    tile(typeFolder, "A1-0.gif", 0, 0, layout.a1Width, 92),
    tile("common", "A2-0.gif", layout.a2Left, 0, 45, 380),
    tile("common", "A3-1.gif", layout.a3Left, 0, 194, 212),
    tile(typeFolder, a4, 0, 92, layout.a4Width, 288),
    tile(typeFolder, a5, layout.a5Left, 92, 174, 288),
    tile("common", buffer ? (hotWater ? "A9-vv-4.gif" : "A9-1-4.gif") : "A9-0.gif",
      layout.a9Left, 92, 101, 288),
    tile("common", auxiliary, layout.a3Left, 212, 80, 85),
    tile("common", heating ? "A7-1-4.gif" : "A7-1.gif", layout.a7Left, 212, 114, 168),
    tile("common", heating ? "A8-1-4.gif" : "A8-1.gif", layout.a3Left, 297, 80, 83),
  ];
  return { pumpType, layout, tiles, missing, defrost };
}

function percent(value, total) {
  return `${(100 * value / total).toFixed(6)}%`;
}

function position(offset, canvasSize, tileSize) {
  return tileSize === canvasSize ? "0%" : percent(offset, canvasSize - tileSize);
}

function setStyle(style, name, value) {
  if (style.getPropertyValue(name) !== value) style.setProperty(name, value);
}

export function updateSidecarDiagram(card, states) {
  const root = card.shadowRoot;
  const diagram = root?.getElementById("diagram");
  if (!diagram) return;

  if (!root.querySelector('link[data-sidecar-diagram-style]')) {
    const stylesheet = document.createElement("link");
    stylesheet.rel = "stylesheet";
    stylesheet.href = new URL("../css/sidecar-diagram.css", import.meta.url).href;
    stylesheet.dataset.sidecarDiagramStyle = "";
    root.appendChild(stylesheet);
  }

  const { pumpType, layout, tiles, missing, defrost } = selectSidecarDiagram(states);
  diagram.dataset.sidecarPump = pumpType;
  diagram.dataset.sidecarWarning = missing.length ? `Diagram status unavailable: ${missing.join(", ")}` : "";
  setStyle(diagram.style, "aspect-ratio", `${layout.width} / ${HEIGHT}`);
  const imageSignature = tiles.map(item => item.path).join("|");
  if (diagram.dataset.sidecarImages !== imageSignature) {
    setStyle(diagram.style, "background-image", tiles.map(item => `url("${item.path}")`).join(", "));
    diagram.dataset.sidecarImages = imageSignature;
  }
  setStyle(diagram.style, "background-size", tiles.map(item =>
    `${percent(item.width, layout.width)} ${percent(item.height, HEIGHT)}`).join(", "));
  setStyle(diagram.style, "background-position", tiles.map(item =>
    `${position(item.x, layout.width, item.width)} ${position(item.y, HEIGHT, item.height)}`).join(", "));
  setStyle(diagram.style, "background-repeat", "no-repeat");
  setStyle(diagram.style, "background-color", "white");

  const positions = {
    outdoor: 71.5,
    evaporator: 88,
    coldWarm: 66,
    coldCold: 93.5,
    hp: (defrost ? 187 : 239.25) - layout.compressorShift,
    lp: (defrost ? 239.25 : 187) - layout.compressorShift,
    tankCv: 335.5 + layout.tankShift,
    tankVv: 440 + layout.tankShift,
    cvForward: 401.5 + layout.tankShift,
    cvReturn: 401.5 + layout.tankShift,
    defrost: 82.5,
    a4Width: layout.a4Width,
    a5Left: layout.a5Left,
    a5Width: 174,
    a3Left: layout.a3Left,
    a6Width: 80,
    a7Left: layout.a7Left,
    a7Width: 114,
  };
  for (const [name, value] of Object.entries(positions)) {
    setStyle(diagram.style, `--sidecar-${name.replace(/[A-Z]/g, c => `-${c.toLowerCase()}`)}`,
      percent(value, layout.width));
  }
  setStyle(diagram.style, "--sidecar-fit-width", `${(100 * layout.width / HEIGHT).toFixed(6)}vh`);
}
