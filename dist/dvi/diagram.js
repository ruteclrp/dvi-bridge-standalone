const CV_NIGHT_ICONS = {
	Timer: "mdi:clock-outline",
	"Constant day": "mdi:weather-sunny",
	"Constant night": "mdi:weather-night",
};

const VV_SCHEDULE_ICONS = {
	Timer: "mdi:clock-outline",
	"Constant on": "mdi:toggle-switch",
	"Constant off": "mdi:toggle-switch-off-outline",
};

const CHIP_TITLES = {
	heatpump: "Varmepumpe",
	info: "Information",
	cv: "Centralvarme",
	vv: "Varmtvandstemperatur",
	aux: "El-patron / AUX",
	tailscale: "Tailscale",
};

const DIAGRAM_HEIGHT = 380;
const DIAGRAM_ASSET_ROOT = "diagram";
const DIAGRAM_LAYOUTS = {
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

function findStateEntityByName(states, searchName) {
	const normalize = (value) => value.toLowerCase().replace(/[^a-z0-9]/g, "");
	const search = normalize(searchName);
	return Object.keys(states || {}).find((entityId) => {
		const attributes = states[entityId]?.attributes;
		const name = attributes?.name;
		const friendlyName = attributes?.friendly_name;
		return (
			(typeof name === "string" && normalize(name).includes(search)) ||
			(typeof friendlyName === "string" && normalize(friendlyName).includes(search)) ||
			normalize(entityId).endsWith(search)
		);
	});
}

function configuredOrNamedState(states, entityId, name) {
	return states?.[entityId]?.state ?? states?.[findStateEntityByName(states, name)]?.state ?? null;
}

function binaryDiagramState(states, entityId, name, label, missing) {
	const state = configuredOrNamedState(states, entityId, name);
	if (typeof state === "string" && state.toLowerCase() === "on") return true;
	if (typeof state === "string" && state.toLowerCase() === "off") return false;
	missing.push(label);
	return false;
}

function diagramTile(folder, filename, x, y, width, height) {
	return { path: `${DIAGRAM_ASSET_ROOT}/${folder}/${filename}`, x, y, width, height };
}

export function selectDiagramArtwork(states, config = {}, fallbackPumpType = "AW") {
	const missing = [];
	const configuredPumpType = configuredOrNamedState(states, config.pump_type, "Pump type");
	const type = configuredPumpType ?? (config.pump_type ? null : fallbackPumpType);
	if (type !== "AW" && type !== "BW") missing.push("pump type");
	const pumpType = type === "BW" ? "BW" : "AW";
	const layout = DIAGRAM_LAYOUTS[pumpType];
	const compressor = binaryDiagramState(
		states,
		config.comp_icon,
		"Soft starter compressor",
		"compressor",
		missing,
	);
	const buffer = binaryDiagramState(
		states,
		config.circ_pump_warm_side,
		"Circ. pump warm side",
		"buffer circulation",
		missing,
	);
	const hotWater = binaryDiagramState(
		states,
		config.three_way_shunt_vv_open_close,
		"Three way shunt VV open close",
		"hot water return",
		missing,
	);
	const svState = configuredOrNamedState(states, config.sv_installed, "SV installed");
	const svInstalled =
		svState === true ||
		svState === 1 ||
		(typeof svState === "string" && svState.toLowerCase() === "on");
	const svPumpRunning = svInstalled
		? binaryDiagramState(states, config.circ_pump_sv, "Circ. pump SV", "SV circulation", missing)
		: false;
	const heating = binaryDiagramState(
		states,
		config.cv_pump_icon,
		"Circ. pump CV",
		"central heating circulation",
		missing,
	);
	const element = binaryDiagramState(
		states,
		config.heating_element,
		"Heating element",
		"heating element",
		missing,
	);
	const auxiliaryMode = configuredOrNamedState(states, config.aux_heating, "Aux heating");
	if (!["Off", "Automatic", "Backup operation"].includes(auxiliaryMode)) {
		missing.push("auxiliary mode");
	}
	const auxiliary =
		element ? "A6-1-4.gif" : auxiliaryMode === "Automatic" ? "A6-1.gif" : "A6-0.gif";

	let a4;
	let a5;
	let defrost = false;
	if (pumpType === "AW") {
		defrost = binaryDiagramState(
			states,
			config.defrost_icon,
			"Four way valve defrost",
			"defrost",
			missing,
		);
		const injection = binaryDiagramState(
			states,
			config.liquid_injection_solenoid_valve,
			"Liquid injection solenoid valve",
			"liquid injection",
			missing,
		);
		a4 = defrost
			? compressor
				? "A4-5-defrost-4.gif"
				: "A4-5-defrost.gif"
			: compressor
				? injection
					? "A4-5-4-injection-active.gif"
					: "A4-5-4.gif"
				: "A4-5.gif";
		a5 = defrost
			? compressor
				? "A5-2-defrost-4.gif"
				: "A5-2-defrost.gif"
			: compressor
				? "A5-2-4.gif"
				: "A5-2.gif";
	} else {
		const geothermal = binaryDiagramState(
			states,
			config.circ_pump_geothermal,
			"Circ. pump geothermal",
			"geothermal circulation",
			missing,
		);
		a4 = geothermal ? "A4-1-4.gif" : "A4-1.gif";
		a5 = compressor ? "A5-1-4.gif" : "A5-1.gif";
	}

	const typeFolder = pumpType === "BW" ? "VV" : "LV";
	const tiles = [
		diagramTile(typeFolder, svInstalled
			? (svPumpRunning ? "A1-1-1.gif" : "A1-1.gif")
			: "A1-0.gif", 0, 0, layout.a1Width, 92),
		diagramTile("common", "A2-0.gif", layout.a2Left, 0, 45, DIAGRAM_HEIGHT),
		diagramTile("common", "A3-1.gif", layout.a3Left, 0, 194, 212),
		diagramTile(typeFolder, a4, 0, 92, layout.a4Width, 288),
		diagramTile(typeFolder, a5, layout.a5Left, 92, 174, 288),
		diagramTile("common", buffer
			? (hotWater
				? (svInstalled ? "A9-vv-4-solar.gif" : "A9-vv-4.gif")
				: (svInstalled ? "A9-1-4-solar.gif" : "A9-1-4.gif"))
			: (svInstalled ? "A9-0-solar.gif" : "A9-0.gif"),
			layout.a9Left, 92, 101, 288),
		diagramTile("common", auxiliary, layout.a3Left, 212, 80, 85),
		diagramTile("common", heating ? "A7-1-4.gif" : "A7-1.gif", layout.a7Left, 212, 114, 168),
		diagramTile("common", heating ? "A8-1-4.gif" : "A8-1.gif", layout.a3Left, 297, 80, 83),
	];
	return { pumpType, layout, tiles, missing, defrost };
}

function percent(value, total) {
	return `${(100 * value / total).toFixed(6)}%`;
}

function tilePosition(offset, canvasSize, tileSize) {
	return tileSize === canvasSize ? "0%" : percent(offset, canvasSize - tileSize);
}

function setStyle(style, name, value) {
	if (style.getPropertyValue(name) !== value) style.setProperty(name, value);
}

export function updateDiagramArtwork(diagram, states, config, imageBase, fallbackPumpType, darkMode = false) {
	const { pumpType, layout, tiles, missing, defrost } = selectDiagramArtwork(
		states,
		config,
		fallbackPumpType,
	);
	diagram.dataset.diagramPump = pumpType;
	diagram.dataset.diagramWarning = missing.length
		? `Diagram status unavailable: ${missing.join(", ")}`
		: "";
	setStyle(diagram.style, "aspect-ratio", `${layout.width} / ${DIAGRAM_HEIGHT}`);

	const imagePaths = tiles.map((item) =>
		darkMode ? item.path.replace("diagram/", "diagram-dark/") : item.path,
	);
	const imageSignature = imagePaths.join("|");
	if (diagram.dataset.diagramImages !== imageSignature) {
		setStyle(
			diagram.style,
			"background-image",
			imagePaths.map((path) => `url("${imageBase}${path}")`).join(", "),
		);
		diagram.dataset.diagramImages = imageSignature;
	}
	setStyle(
		diagram.style,
		"background-size",
		tiles.map((item) => `${percent(item.width, layout.width)} ${percent(item.height, DIAGRAM_HEIGHT)}`).join(", "),
	);
	setStyle(
		diagram.style,
		"background-position",
		tiles.map((item) =>
			`${tilePosition(item.x, layout.width, item.width)} ${tilePosition(item.y, DIAGRAM_HEIGHT, item.height)}`,
		).join(", "),
	);
	setStyle(diagram.style, "background-repeat", "no-repeat");
	setStyle(diagram.style, "background-color", "var(--dvi-diagram-background, white)");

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
		setStyle(
			diagram.style,
			`--diagram-${name.replace(/[A-Z]/g, (character) => `-${character.toLowerCase()}`)}`,
			percent(value, layout.width),
		);
	}
	setStyle(
		diagram.style,
		"--diagram-fit-width",
		`${(100 * layout.width / DIAGRAM_HEIGHT).toFixed(6)}vh`,
	);
}

export function buildDiagramView({ hass, config, pumpType }) {
	// Determine pump type (default to AW if not provided)
	const isPumpTypeBW = pumpType === "BW";
	
	const getState = (entityId) =>
		entityId && hass.states[entityId] ? hass.states[entityId].state : null;

	const getUnit = (entityId) =>
		entityId && hass.states[entityId]
			? hass.states[entityId].attributes.unit_of_measurement || ""
			: "";

	// Helper function to find entity by name (searches both 'name' and 'friendly_name' attributes)
	const findEntityByName = (searchName) => findStateEntityByName(hass.states, searchName);

	const getStateByName = (searchName) => {
		const entityId = findEntityByName(searchName);
		return entityId ? getState(entityId) : null;
	};

	const showUnit = config.show_temp_unit ?? false;

	const stateEntityMap = {
		outdoor: config.outdoor_temp,
		curve: config.curve_temp,
		tankCv: config.storage_tank_cv,
		tankVv: config.storage_tank_vv,
		evap: config.evaporator_temp,
		coldSideWarm: config.cold_side_warm_temp,
		coldSideCold: config.cold_side_cold_temp,
		hp: config.hp_temp,
		lp: config.lp_temp,
		cvForward: config.cv_forward_temp,
		cvReturn: config.cv_return_temp,
	};

	const unitForKey = (key) => {
		if (!showUnit) return "";
		const eid = stateEntityMap[key];
		if (!eid) return "";
		const unit = getUnit(eid);
		return unit ? ` ${unit}` : "";
	};

	const valueWithUnit = (key, value) =>
		value === null ? "" : `${value}<span class="diagram-unit">${unitForKey(key)}</span>`;

	const normalizeState = (state) => String(state).toLowerCase();
	const isModeActive = (state, schedule = null) => {
		const normalized = normalizeState(state);
		if (normalized === "off" || normalized === "0") return false;
		if (normalized === "on" || normalized === "1") return true;
		if (normalized === "automatic") return true;
		if (normalized === "backup operation") return true;
		if (normalized === "timer" || normalized === "2") {
			if (schedule) {
				const schedNorm = normalizeState(schedule);
				return schedNorm !== "constant off" && schedNorm !== "0";
			}
			return true;
		}
		return false;
	};
	const chipStateClass = (active) => (active ? "mode-chip--active" : "mode-chip--inactive");

	const cvMode = getState(config.cv_mode) ?? "unavailable";
	const vvMode = getState(config.vv_mode) ?? "unavailable";
	const cvNight = config.cv_night ? getState(config.cv_night) : null;
	const vvSchedule = config.vv_schedule ? getState(config.vv_schedule) : null;
	const auxHeating = config.aux_heating ? getState(config.aux_heating) : null;
	const heatpumpState = config.heatpump_state ? getState(config.heatpump_state) : null;
	const openRequestEntity = config.open_request_entity ? hass.states[config.open_request_entity] : null;
	const openRequestState = openRequestEntity ? openRequestEntity.state : null;
	const openRequestStatus = openRequestEntity?.attributes?.status || null;

	// geothermal/brine pump sensor used for BW pumps (to show brine loop & cold side temps)
	const geothermalPumpState = config.circ_pump_geothermal
		? getState(config.circ_pump_geothermal)
		: getStateByName("Circ. pump geothermal");
    
	let auxDiagramIconHtml = "";
	let auxChipIconHtml = "";
	if (auxHeating) {
		const auxNorm = String(auxHeating).toLowerCase();
		if (auxNorm === "off") {
			// both empty -> nothing shown
			auxDiagramIconHtml = "";
			auxChipIconHtml = "";
		} else {
			// compute chip icon color based on mode
			let chipIconColor;
			if (auxNorm === "backup operation") {
				chipIconColor = "var(--warning-color, #fdd835)";
				auxDiagramIconHtml = `<div class="diagram-icon icon-aux-gif" data-icon-key="aux"></div>`;
			} else if (auxNorm === "automatic") {
				chipIconColor = "inherit";
				auxDiagramIconHtml = `<div class="diagram-icon icon-aux-gif" data-icon-key="aux"></div>`;
			} else {
				// fallback keep disabled color
				chipIconColor = "var(--disabled-text-color)";
			}

			// chip icon: do NOT include diagram-element; give a chip-specific class so it flows inside the chip
			auxChipIconHtml = `<ha-icon
				class="icon-aux chip-icon"
				style="color:${chipIconColor};"
				icon="mdi:lightning-bolt-outline">
			</ha-icon>`;
		}
	}

	const outdoor = config.outdoor_temp ? getState(config.outdoor_temp) : null;
	const curveTemp = config.curve_temp ? getState(config.curve_temp) : null;
	const tankCv = config.storage_tank_cv ? getState(config.storage_tank_cv) : null;
	const tankVv = config.storage_tank_vv ? getState(config.storage_tank_vv) : null;
	const power = config.em23_power ? getState(config.em23_power) : null;

	const evapTemp = config.evaporator_temp ? getState(config.evaporator_temp) : null;
	// For BW testing: if config not set, try common entity IDs
	const coldSideWarmTemp = config.cold_side_warm_temp ? getState(config.cold_side_warm_temp) : 
		(isPumpTypeBW ? getState("sensor.cold_side_warm_temp") : null);
	const coldSideColdTemp = config.cold_side_cold_temp ? getState(config.cold_side_cold_temp) : 
		(isPumpTypeBW ? getState("sensor.cold_side_cold_temp") : null);
	const hpTemp = config.hp_temp ? getState(config.hp_temp) : null;
	const lpTemp = config.lp_temp ? getState(config.lp_temp) : null;
	const cvForwardTemp = config.cv_forward_temp ? getState(config.cv_forward_temp) : null;
	const cvReturnTemp = config.cv_return_temp ? getState(config.cv_return_temp) : null;

	const compState = config.comp_icon ? getState(config.comp_icon) : null;
	const defrostState = config.defrost_icon ? getState(config.defrost_icon) : null;

	const cvActive = isModeActive(cvMode);
	const vvActive = isModeActive(vvMode, vvSchedule);
	const auxActive = isModeActive(auxHeating);
	const heatpumpActive = heatpumpState && heatpumpState.toLowerCase() === "on";
	const heatpumpStandby = heatpumpState && heatpumpState.toLowerCase() === "stand by";
	const openRequestPending = openRequestStatus === "pending";
	const openRequestConfirmed = openRequestStatus === "confirmed";
	const openRequestFallback = !openRequestStatus && openRequestState && openRequestState.toLowerCase() === "on";
	const openRequestActive = openRequestPending || openRequestConfirmed || openRequestFallback;

	const cvIconColor = cvActive
			? "var(--state-climate-heat-color, var(--accent-color))"
			: "var(--disabled-text-color)";

	const vvIconColor = vvActive
			? "var(--state-water-heater-heat-color, var(--accent-color))"
			: "var(--disabled-text-color)";

	const auxIconColor = auxActive
			? "var(--warning-color, #fdd835)"
			: "var(--disabled-text-color)";

	const vvScheduleColor = vvActive
			? "var(--state-water-heater-heat-color, var(--accent-color))"
			: "var(--disabled-text-color)";

	const infoEntities = Array.isArray(config.info_entities) ? config.info_entities : [];
	const cvEntities = Array.isArray(config.cv_entities) ? config.cv_entities.filter((row) => {
		const entityId = typeof row === "string" ? row : row?.entity;
		if (!entityId) return true;
		return entityId !== config.heating_config &&
			!/^select\..*central_heating_config(?:_\d+)?$/.test(entityId);
	}) : [];
	const vvEntities = Array.isArray(config.vv_entities) ? config.vv_entities : [];
	const auxEntities = Array.isArray(config.aux_entities) ? config.aux_entities : [];
	const heatpumpEntities = config.heatpump_state ? [config.heatpump_state] : [];
	const tailscaleEntities = config.tailscale_entity ? [config.tailscale_entity] : [];

	const iconEntityMap = {
		defrost: config.defrost_icon,
		comp: config.comp_icon,
		cvPump: config.cv_pump_icon,
		aux: config.heating_element || config.aux_heating,
	};

	const cvNightIcon = cvNight ? CV_NIGHT_ICONS[cvNight] ?? null : null;
	const vvScheduleIcon = vvSchedule ? VV_SCHEDULE_ICONS[vvSchedule] ?? null : null;

	const tailscaleState = config.tailscale_entity ? getState(config.tailscale_entity) : null;
	const tailscaleActive = tailscaleState && (tailscaleState.toLowerCase() === "on" || tailscaleState.toLowerCase() === "connected");
	const tailscaleIconColor = tailscaleActive
			? "var(--success-color, #4caf50)"
			: "var(--error-color, #f44336)";

	const infoChipClasses = "mode-chip popup-chip mode-chip--info mode-chip--active";
	const cvChipClasses = `mode-chip popup-chip ${heatpumpStandby ? "mode-chip--inactive" : chipStateClass(cvActive)}`;
	const vvChipClasses = `mode-chip popup-chip ${heatpumpStandby ? "mode-chip--inactive" : chipStateClass(vvActive)}`;
	const auxChipClasses = `mode-chip popup-chip ${heatpumpStandby ? "mode-chip--inactive" : chipStateClass(auxActive)}`;
	const heatpumpChipClasses = `mode-chip popup-chip ${chipStateClass(heatpumpActive)}`;
	const tailscaleChipClasses = `mode-chip popup-chip ${chipStateClass(tailscaleActive)}`;
	const openRequestChipHtml = openRequestActive
		? openRequestPending || openRequestFallback
			? `<div class="mode-chip mode-chip--open-request mode-chip--open-request-active clickable" data-open-confirm="true">
				 <ha-icon icon="mdi:lock"></ha-icon>
				 <span class="chip-label">Open request</span>
			 </div>`
			: `<div class="mode-chip mode-chip--open-confirm mode-chip--open-confirm-active clickable" data-open-close="true">
				 <ha-icon icon="mdi:lock-open-variant"></ha-icon>
				 <span class="chip-label">Open</span>
			 </div>`
		: "";

	const heatCurveChipHtml = `
${
				heatpumpEntities.length
					? `<div class="${heatpumpChipClasses}" data-popup="heatpump">
               <ha-icon icon="mdi:heat-pump${heatpumpActive ? '' : '-outline'}" style="color:${heatpumpActive ? 'var(--success-color, #4caf50)' : 'var(--disabled-text-color)'};"></ha-icon>
               <ha-icon icon="mdi:power" style="color:${heatpumpActive ? 'var(--success-color, #4caf50)' : 'var(--disabled-text-color)'};"></ha-icon>
             </div>`
					: ""
			}
      <div class="mode-chip heat-curve-trigger mode-chip--info mode-chip--active clickable" data-heat-curve-trigger="true">
        <ha-icon icon="mdi:chart-bell-curve-cumulative"></ha-icon>
        <span class="chip-label">CV Curve</span>
        ${curveTemp !== null ? `<span class="chip-value">${valueWithUnit("curve", curveTemp)}</span>` : ""}
      </div>
  `;

	// Build mode chips HTML (to be rendered in the mode-chips-bar)
	const chipsHtml = `
	${openRequestChipHtml}
      ${
				infoEntities.length
					? `<div class="${infoChipClasses}" data-popup="info">
               <ha-icon icon="mdi:information-slab-circle"></ha-icon>
               <span class="chip-label">Info</span>
               ${power !== null ? `<span class="chip-value">${power} kW</span>` : ""}
             </div>`
					: ""
			}

      ${
				cvEntities.length
					? `<div class="${cvChipClasses}" data-popup="cv">
               <ha-icon icon="mdi:radiator" style="color:${cvIconColor};"></ha-icon>
               ${
									cvNightIcon
										? `<ha-icon class="small-mode-icon" icon="${cvNightIcon}" style="color:${cvIconColor};"></ha-icon>`
										: ""
								}
               <span class="chip-label">CV</span>
             </div>`
					: ""
			}

      ${
				vvEntities.length
					? `<div class="${vvChipClasses}" data-popup="vv">
               <ha-icon icon="mdi:shower-head" style="color:${vvIconColor};"></ha-icon>
               ${
									vvScheduleIcon
										? `<ha-icon class="small-mode-icon" icon="${vvScheduleIcon}" style="color:${vvScheduleColor};"></ha-icon>`
										: ""
								}
               <span class="chip-label">VV</span>
             </div>`
					: ""
			}

      ${
				auxEntities.length
					? `<div class="${auxChipClasses}" data-popup="aux">
               ${auxChipIconHtml ? auxChipIconHtml : `<ha-icon icon="mdi:lightning-bolt-outline" style="color:${auxIconColor};"></ha-icon>`}
                <span class="chip-label">AUX</span>
              </div>`
					: ""
			}
      ${
					tailscaleEntities.length
					? `<div class="${tailscaleChipClasses}" data-popup="tailscale">
               <ha-icon icon="mdi:lan${tailscaleActive ? '-connect' : '-disconnect'}" style="color:${tailscaleIconColor};"></ha-icon>
               <span class="chip-label">VPN</span>
             </div>`
					: ""
			}      
      ${heatCurveChipHtml}
  `;

	const diagramHtml = `
    ${
			outdoor !== null
				? `<div class="diagram-label label-outdoor" data-key="outdoor">${valueWithUnit(
						"outdoor",
						outdoor,
				  )}</div>`
				: ""
		}

    ${"" /* heat-curve label moved into bottom chip */}

    ${
			!isPumpTypeBW && evapTemp !== null && compState === "on"
				? `<div class="diagram-label label-evaporator" data-key="evap">${valueWithUnit(
						"evap",
						evapTemp,
				  )}</div>`
				: ""
		}

    ${
			isPumpTypeBW && coldSideWarmTemp !== null && geothermalPumpState === "on"
				? `<div class="diagram-label label-cold-side-warm" data-key="coldSideWarm">${valueWithUnit(
						"coldSideWarm",
						coldSideWarmTemp,
				  )}</div>`
				: ""
		}

    ${
			isPumpTypeBW && coldSideColdTemp !== null && geothermalPumpState === "on"
				? `<div class="diagram-label label-cold-side-cold" data-key="coldSideCold">${valueWithUnit(
						"coldSideCold",
						coldSideColdTemp,
				  )}</div>`
				: ""
		}

    ${
			hpTemp !== null && compState === "on"
				? `<div class="diagram-label label-hp" data-key="hp">${valueWithUnit("hp", hpTemp)}</div>`
				: ""
		}

    ${
			lpTemp !== null && compState === "on"
				? `<div class="diagram-label label-lp" data-key="lp">${valueWithUnit("lp", lpTemp)}</div>`
				: ""
		}

    ${
			tankCv !== null
				? `<div class="diagram-label label-tank-cv" data-key="tankCv">${valueWithUnit("tankCv", tankCv)}</div>`
				: ""
		}

    ${
			tankVv !== null
				? (vvActive
						? `<div class="diagram-label label-tank-vv" data-key="tankVv">${valueWithUnit(
								"tankVv",
								tankVv,
						  )}</div>`
						: "")
				: ""
		}

    ${
			cvForwardTemp !== null
				? `<div class="diagram-label label-cv-forward" data-key="cvForward">${valueWithUnit(
						"cvForward",
						cvForwardTemp,
				  )}</div>`
				: ""
		}

    ${
			cvReturnTemp !== null
				? `<div class="diagram-label label-cv-return" data-key="cvReturn">${valueWithUnit(
						"cvReturn",
						cvReturnTemp,
				  )}</div>`
				: ""
		}

    <div class="diagram-icon icon-cv-pump" data-icon-key="cvPump"></div>
    <div class="diagram-icon icon-cv-flow" data-icon-key="cvPump"></div>
    <div class="diagram-icon icon-hp-loop" data-icon-key="comp"></div>
    <div class="diagram-icon icon-comp-unit" data-icon-key="comp"></div>

    ${
			!isPumpTypeBW && defrostState !== null
				? `<ha-icon
             class="diagram-element icon-defrost"
             data-icon-key="defrost"
             style="color:${defrostState === "on" ? "orange" : "var(--disabled-text-color)"};"
             icon="mdi:snowflake-melt">
           </ha-icon>`
				: ""
		}

    ${auxDiagramIconHtml}
  `;

	return {
		diagramHtml,
		chipsHtml,
		stateEntityMap,
		iconEntityMap,
		chipGroups: {
			heatpump: { title: CHIP_TITLES.heatpump, entities: heatpumpEntities },
			info: { title: CHIP_TITLES.info, entities: infoEntities },
			cv: { title: CHIP_TITLES.cv, entities: cvEntities },
			vv: { title: CHIP_TITLES.vv, entities: vvEntities },
			aux: { title: CHIP_TITLES.aux, entities: auxEntities },
			tailscale: { title: CHIP_TITLES.tailscale, entities: tailscaleEntities },
		},
	};
}
