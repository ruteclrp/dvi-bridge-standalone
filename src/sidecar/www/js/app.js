import "../dvi-card/dvi-heatpump-card.js";
import "../dvi-card/dvi/heat_curve_card.js";
import "../dvi-card/dvi/history_card.js";
import { HassAdapter } from "../hass-adapter.js";

const usageSummaryReady = import("./usage_summary_card.js?v=20260314-usage-presets-v3")
  .then(() => {
    if (!customElements.get("usage-summary-card")) {
      throw new Error("The usage summary card did not register its custom element");
    }
    return true;
  })
  .catch(error => {
    console.warn("Usage summary is unavailable:", error);
    return false;
  });

window.addEventListener("DOMContentLoaded", async () => {
  const hass = new HassAdapter();
  await hass.refresh();
  const usageAvailable = await usageSummaryReady;
  if (!usageAvailable) {
    const warning = document.createElement("div");
    warning.className = "sidecar-warning";
    warning.setAttribute("role", "status");
    warning.textContent = "Usage summary is unavailable. Check the browser console for details.";
    document.body.prepend(warning);
  }

  const card = document.createElement("dvi-heatpump-card");
  card.setConfig({
    outdoor_temp: "sensor.outdoor_temp",
    curve_temp: "sensor.curve_temp",
    cv_forward_temp: "sensor.cv_forward_temp",
    cv_return_temp: "sensor.cv_return_temp",
    storage_tank_cv: "sensor.storage_tank_cv_temp",
    storage_tank_vv: "sensor.storage_tank_vv_temp",
    evaporator_temp: "sensor.evaporator_temp",
    cold_side_warm_temp: "sensor.cold_side_warm",
    cold_side_cold_temp: "sensor.cold_side_cold",
    pump_type: "sensor.pump_type",
    hp_temp: "sensor.compressor_hp",
    lp_temp: "sensor.compressor_lp",
    em23_power: "sensor.em23_power",
    em23_energy: "sensor.em23_energy",
    cv_mode: "select.cv_mode",
    vv_mode: "select.vv_mode",
    cv_night: "select.cv_night",
    vv_schedule: "select.vv_schedule",
    aux_heating: "select.aux_heating",
    heatpump_state: "select.heatpump_state",
    comp_icon: "binary_sensor.soft_starter_compressor",
    cv_pump_icon: "binary_sensor.circ_pump_cv",
    defrost_icon: "binary_sensor.four_way_valve_defrost",
    circ_pump_warm_side: "binary_sensor.circ_pump_warm_side",
    three_way_shunt_vv_open_close: "binary_sensor.three_way_shunt_vv_open_close",
    circ_pump_geothermal: "binary_sensor.circ_pump_geothermal",
    liquid_injection_solenoid_valve: "binary_sensor.liquid_injection_solenoid_valve",
    heating_element: "binary_sensor.heating_element",
    sumalarm: "binary_sensor.sum_alarm_failure",
    open_request_entity: "binary_sensor.open_request",
    cv_curve_number: "number.cv_curve",
    curve_set_minus12_number: "number.curve_set_minus12",
    curve_set_plus12_number: "number.curve_set_plus12",
    cv_min_number: "number.cv_min",
    cv_max_number: "number.cv_max",
    info_entities: [
      "sensor.em23_energy",
      "sensor.em23_power",
      "sensor.comp_hours",
      "sensor.vv_hours",
      "sensor.heating_hours"
    ],
    cv_entities: ["select.cv_mode", "number.cv_curve", "select.cv_night"],
    vv_entities: ["number.vv_setpoint", "select.vv_mode", "select.vv_schedule"],
    aux_entities: ["select.aux_heating"]
  });

  card.hass = hass;
  document.body.appendChild(card);

  const isIpad = () =>
    /iPad/.test(navigator.userAgent) ||
    (navigator.platform === "MacIntel" && navigator.maxTouchPoints > 1);
  const updateIpadLayout = () => {
    const isLandscape = window.matchMedia("(orientation: landscape)").matches;
    if (isIpad() && isLandscape) {
      card.classList.add("ipad-landscape");
    } else {
      card.classList.remove("ipad-landscape");
    }
  };
  updateIpadLayout();
  window.addEventListener("resize", updateIpadLayout);
  window.addEventListener("orientationchange", updateIpadLayout);

  setupPopupHandler(hass);
  const refreshDiagramInteractions = overrideTempSensorClicks(card, hass);
  if (usageAvailable) ensureUsageChip(card, hass);

  const colorScheme = window.matchMedia("(prefers-color-scheme: dark)");
  const updateTheme = () => {
    hass.themes = { darkMode: colorScheme.matches };
    card.hass = hass;
    refreshDiagramInteractions?.();
    if (usageAvailable) ensureUsageChip(card, hass);
  };
  colorScheme.addEventListener("change", updateTheme);
  updateTheme();

  const chartInterval = setInterval(() => {
    if (window.Chart && !window.Chart._darkModePatched) {
      applyChartDarkMode();
      clearInterval(chartInterval);
    }
  }, 100);

  setInterval(async () => {
    await hass.refresh();
    card.hass = hass;
    refreshDiagramInteractions?.();
    if (usageAvailable) ensureUsageChip(card, hass);
  }, 2000);

  window.addEventListener("beforeunload", closeOpenSession);
  window.addEventListener("beforeunload", () => colorScheme.removeEventListener("change", updateTheme));
});

function closeOpenSession() {
  try {
    const payload = new Blob([], { type: "application/json" });
    if (navigator.sendBeacon) {
      navigator.sendBeacon("/api/open_request/close", payload);
      return;
    }
  } catch (e) {
    return;
  }
  fetch("/api/open_request/close", { method: "POST", keepalive: true });
}

function ensureUsageChip(card, hass) {
  const shadowRoot = card?.shadowRoot;
  if (!shadowRoot) return;

  const modeBar = shadowRoot.getElementById("mode-chips-bar");
  if (!modeBar) return;

  if (modeBar.querySelector("[data-sidecar-usage-trigger]")) return;

  const usageChip = document.createElement("div");
  usageChip.className = "mode-chip mode-chip--info mode-chip--active clickable";
  usageChip.setAttribute("data-sidecar-usage-trigger", "true");
  usageChip.innerHTML = `
    <ha-icon icon="mdi:chart-box-outline"></ha-icon>
    <span class="chip-label">Forbrug</span>
  `;

  usageChip.onclick = () => {
    hass.popupCallback({
      title: "Forbrugsoversigt",
      content: {
        type: "custom:usage-summary-card",
        default_preset: "today"
      }
    });
  };

  const infoChip = modeBar.querySelector('[data-popup="info"]');
  if (infoChip?.nextSibling) {
    modeBar.insertBefore(usageChip, infoChip.nextSibling);
  } else {
    modeBar.appendChild(usageChip);
  }
}

function applyChartDarkMode() {
  if (!window.Chart || window.Chart._darkModePatched) return;

  const OriginalChart = window.Chart;
  window.Chart = function (ctx, config) {
    if (config?.options?.scales) {
      if (config.options.scales.x) {
        config.options.scales.x.grid = config.options.scales.x.grid || {};
        config.options.scales.x.grid.color = "rgba(255,255,255,0.3)";
        config.options.scales.x.grid.borderColor = "rgba(255,255,255,0.5)";
        config.options.scales.x.ticks = config.options.scales.x.ticks || {};
        config.options.scales.x.ticks.color = "#fff";
        if (config.options.scales.x.title) {
          config.options.scales.x.title.color = "#fff";
        }
      }
      if (config.options.scales.y) {
        config.options.scales.y.grid = config.options.scales.y.grid || {};
        config.options.scales.y.grid.color = "rgba(255,255,255,0.3)";
        config.options.scales.y.grid.borderColor = "rgba(255,255,255,0.5)";
        config.options.scales.y.ticks = config.options.scales.y.ticks || {};
        config.options.scales.y.ticks.color = "#fff";
        if (config.options.scales.y.title) {
          config.options.scales.y.title.color = "#fff";
        }
      }
    }
    if (config?.options?.plugins?.legend?.labels) {
      config.options.plugins.legend.labels.color = "#fff";
    }
    if (config?.options?.plugins?.tooltip) {
      config.options.plugins.tooltip.titleColor = "#fff";
      config.options.plugins.tooltip.bodyColor = "#fff";
    }
    return new OriginalChart(ctx, config);
  };
  Object.setPrototypeOf(window.Chart, OriginalChart);
  Object.assign(window.Chart, OriginalChart);
  window.Chart._darkModePatched = true;
}

function overrideTempSensorClicks(card, hass) {
  const shadowRoot = card.shadowRoot;
  if (!shadowRoot) {
    return;
  }

  const keyToEntityMap = {
    outdoor: { entityId: "sensor.outdoor_temp", historyKey: "outdoor_temp" },
    tankCv: { entityId: "sensor.storage_tank_cv_temp", historyKey: "storage_tank_cv" },
    tankVv: { entityId: "sensor.storage_tank_vv_temp", historyKey: "storage_tank_vv" },
    cvForward: { entityId: "sensor.cv_forward_temp", historyKey: "cv_forward_temp" },
    cvReturn: { entityId: "sensor.cv_return_temp", historyKey: "cv_return_temp" },
    evap: { entityId: "sensor.evaporator_temp", historyKey: "evaporator_temp" },
    coldSideWarm: { entityId: "sensor.cold_side_warm", historyKey: "cold_side_warm_temp" },
    coldSideCold: { entityId: "sensor.cold_side_cold", historyKey: "cold_side_cold_temp" },
    hp: { entityId: "sensor.compressor_hp", historyKey: "compressor_hp_temp" },
    lp: { entityId: "sensor.compressor_lp", historyKey: "compressor_lp_temp" }
  };

  function overrideHandlers() {
    const diagram = shadowRoot.querySelector(".diagram");
    if (!diagram) {
      return;
    }

    const clickableLabels = diagram.querySelectorAll(".diagram-label.clickable");

    let overriddenCount = 0;
    clickableLabels.forEach(label => {
      const dataKey = label.getAttribute("data-key");

      const mapping = keyToEntityMap[dataKey];
      if (!dataKey || !mapping) {
        return;
      }

      label.onclick = e => {
        e.preventDefault();
        e.stopPropagation();

        const entityState = hass.states[mapping.entityId];
        const friendlyName = entityState?.attributes?.friendly_name || mapping.entityId;

        hass.popupCallback({
          title: `${friendlyName} - historik`,
          content: {
            type: "custom:history-card",
            sensor: mapping.historyKey,
            title: friendlyName
          }
        });
      };
      overriddenCount++;
    });

    const defrostIcon = diagram.querySelector('[data-icon-key="defrost"]');
    if (defrostIcon) {
      defrostIcon.classList.add("clickable");
      defrostIcon.onclick = e => {
        e.preventDefault();
        e.stopPropagation();

        hass.popupCallback({
          title: "Afrimning - historik",
          content: {
            type: "custom:history-card",
            sensor: "defrost",
            title: "Defrost Activity"
          }
        });
      };
    }

    const auxIcons = diagram.querySelectorAll('[data-icon-key="aux"]');
    auxIcons.forEach(auxIcon => {
      if (auxIcon) {
        auxIcon.classList.add("clickable");
        auxIcon.onclick = e => {
          e.preventDefault();
          e.stopPropagation();

          hass.popupCallback({
            title: "El-patron - historik",
            content: {
              type: "custom:history-card",
              sensor: "aux_heating",
              title: "Aux Heating Activity"
            }
          });
        };
      }
    });
  }

  const observer = new MutationObserver(() => {
    overrideHandlers();
  });

  observer.observe(shadowRoot, {
    childList: true,
    subtree: true
  });

  overrideHandlers();
  return overrideHandlers;
}

function setupPopupHandler(hass) {
  const modal = document.getElementById("modal-overlay");
  const modalTitle = document.getElementById("modal-title");
  const modalBody = document.getElementById("modal-body");
  const modalClose = document.getElementById("modal-close");
  let popupSequence = 0;

  modalClose.onclick = () => {
    popupSequence++;
    modal.classList.remove("active");
  };
  modal.onclick = e => {
    if (e.target === modal) {
      popupSequence++;
      modal.classList.remove("active");
    }
  };

  hass.popupCallback = data => {
    const { title, content } = data;
    const sequence = ++popupSequence;

    if (content && content.type === "custom:history-card") {
      modalTitle.textContent = title || "Temperature History";
      const loading = document.createElement("div");
      loading.setAttribute("role", "status");
      loading.style.cssText = "padding: 20px; text-align: center;";
      loading.textContent = "Indlæser historik...";
      modalBody.replaceChildren(loading);

      (async () => {
        try {
          if (!window.Chart) {
            await import("https://cdn.jsdelivr.net/npm/chart.js@4.4.1/dist/chart.umd.min.js");
          }
          if (sequence !== popupSequence) return;
          applyChartDarkMode();

          const historyCard = document.createElement("history-card");
          historyCard.setConfig({
            sensor: content.sensor,
            title: content.title || title
          });
          historyCard.hass = hass;

          modalBody.replaceChildren(historyCard);
        } catch (error) {
          console.error("Could not load history popup:", error);
          if (sequence === popupSequence) {
            loading.textContent = "Kunne ikke indlæse historikvisningen.";
            loading.removeAttribute("role");
          }
        }
      })();

      modal.classList.add("active");
      return;
    }

    if (content && content.type === "custom:heat-curve-card") {
      modalTitle.textContent = title || "Heat Curve";

      (async () => {
        if (!window.Chart) {
            await import("https://cdn.jsdelivr.net/npm/chart.js@4.4.1/dist/chart.umd.min.js");
        }
        if (sequence !== popupSequence) return;
        applyChartDarkMode();

        const heatCurveCard = document.createElement("heat-curve-card");
        heatCurveCard.setConfig({
          title: content.title || title,
          entities: content.entities
        });
        heatCurveCard.hass = hass;

        modalBody.innerHTML = "";
        modalBody.appendChild(heatCurveCard);
        
        // Force the modal-content to not have a fixed max-width
        const modalContent = document.querySelector('.modal-content');
        if (modalContent) {
          modalContent.style.setProperty('max-width', '90vw', 'important');
          modalContent.style.setProperty('width', 'fit-content', 'important');
        }
      })();

      modal.classList.add("active");
      return;
    }

    if (content && content.type === "custom:usage-summary-card") {
      modalTitle.textContent = title || "Forbrugsoversigt";

      const usageCard = document.createElement("usage-summary-card");
      usageCard.setConfig({
        default_preset: content.default_preset || content.default_range || "today",
        start_date: content.start_date,
        end_date: content.end_date
      });
      usageCard.hass = hass;

      modalBody.innerHTML = "";
      modalBody.appendChild(usageCard);

      const modalContent = document.querySelector('.modal-content');
      if (modalContent) {
        modalContent.style.width = 'min(560px, 95vw)';
        modalContent.style.minWidth = 'unset';
        modalContent.style.maxWidth = '95vw';
      }

      modal.classList.add("active");
      return;
    }

    if (!content || !content.entities) return;

    modalTitle.textContent = title || "Details";
    
    // Reset modal-content to default sizing for mode chip popups (entities type)
    // This prevents inheriting fixed widths from previous heat curve or history popups
    const modalContent = document.querySelector('.modal-content');
    if (modalContent) {
      modalContent.style.width = 'fit-content';
      modalContent.style.minWidth = '400px';
      modalContent.style.maxWidth = '600px';
      modalContent.style.overflowX = 'visible';
    }
    // Reset modal-body padding to defaults
    modalBody.style.paddingLeft = '';
    modalBody.style.paddingRight = '';
    const entities = Array.isArray(content.entities) ? content.entities : Object.values(content.entities);

    modalBody.innerHTML = entities
      .map(entityId => {
        const state = hass.states[entityId];
        if (!state) return "";

        const name = state.attributes?.friendly_name || entityId;
        const stateValue = state.state;
        const unit = state.attributes?.unit_of_measurement || "";
        const domain = entityId.split(".")[0];

        if (domain === "select" && state.attributes?.options) {
          const options = state.attributes.options
            .map(opt => `<option value="${opt}" ${opt === stateValue ? "selected" : ""}>${opt}</option>`)
            .join("");
          return `
            <div class="entity-row">
              <div class="entity-name">${name}</div>
              <select class="entity-control" data-entity="${entityId}" data-domain="${domain}">
                ${options}
              </select>
            </div>
          `;
        }

        if (domain === "number") {
          const min = state.attributes?.min || 0;
          const max = state.attributes?.max || 100;
          const step = state.attributes?.step || 1;
          return `
            <div class="entity-row">
              <div class="entity-name">${name}</div>
              <input type="number" class="entity-control" data-entity="${entityId}" data-domain="${domain}"
                value="${stateValue}" min="${min}" max="${max}" step="${step}" />
            </div>
          `;
        }

        return `
          <div class="entity-row">
            <div class="entity-name">${name}</div>
            <div class="entity-state">${stateValue}${unit ? " " + unit : ""}</div>
          </div>
        `;
      })
      .join("");

    setTimeout(() => {
      modalBody.querySelectorAll(".entity-control").forEach(control => {
        control.addEventListener("change", async e => {
          const entityId = e.target.dataset.entity;
          const domain = e.target.dataset.domain;
          const value = e.target.value;

          if (domain === "select") {
            await hass.callService("select", "select_option", {
              entity_id: entityId,
              option: value
            });
          } else if (domain === "number") {
            await hass.callService("number", "set_value", {
              entity_id: entityId,
              value: parseFloat(value)
            });
          }

          setTimeout(() => hass.refresh(), 500);
        });
      });
    }, 0);

    modal.classList.add("active");
  };
}
