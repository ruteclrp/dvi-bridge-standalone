import assert from "node:assert/strict";
import test from "node:test";

globalThis.HTMLElement = class {};
globalThis.customElements = { get: () => undefined, define: () => {} };
const { HistoryCard } = await import("../dvi/history_card.js");

function deferred() {
  let resolve;
  const promise = new Promise((done) => { resolve = done; });
  return { promise, resolve };
}

function response(data, ok = true) {
  return { ok, json: async () => data };
}

function historyCard(sensor) {
  const card = new HistoryCard();
  const status = { hidden: true };
  const attributes = {};
  const element = { setAttribute: (name, value) => { attributes[name] = value; } };
  card.querySelector = (selector) =>
    selector === ".history-card__loading" ? status : selector === "ha-card" ? element : null;
  card._config = { sensor };
  card._selectedDate = "2026-12-21";
  card.updateDefrostOnly = () => {};
  card.updateChart = () => {};
  return { card, status, attributes };
}

test("loading remains visible until both evaporator and defrost history finish", async () => {
  const originalFetch = globalThis.fetch;
  const primary = deferred();
  const defrost = deferred();
  let requests = 0;
  globalThis.fetch = () => (++requests === 1 ? primary.promise : defrost.promise);
  try {
    const { card, status, attributes } = historyCard("evaporator_temp");
    const pending = card.loadHistoryData();
    assert.equal(status.hidden, false);
    assert.equal(attributes["aria-busy"], "true");

    primary.resolve(response({ period: {}, data: [{ value: 3 }] }));
    await new Promise((resolve) => setTimeout(resolve, 0));
    assert.equal(requests, 2);
    assert.equal(status.hidden, false);

    defrost.resolve(response({ data: [{ value: 1 }] }));
    await pending;
    assert.equal(status.hidden, true);
    assert.equal(attributes["aria-busy"], "false");
    assert.deepEqual(card._defrostData, [{ value: 1 }]);
  } finally {
    globalThis.fetch = originalFetch;
  }
});

test("older requests cannot clear loading or overwrite a newer date", async () => {
  const originalFetch = globalThis.fetch;
  const first = deferred();
  const second = deferred();
  let requests = 0;
  globalThis.fetch = () => (++requests === 1 ? first.promise : second.promise);
  try {
    const { card, status } = historyCard("defrost");
    const older = card.loadHistoryData();
    card._selectedDate = "2026-12-20";
    const newer = card.loadHistoryData();
    first.resolve(response({ period: {}, data: [{ value: 1 }] }));
    await older;
    assert.equal(status.hidden, false);
    assert.equal(card._defrostData, null);

    second.resolve(response({ period: {}, data: [{ value: 0 }] }));
    await newer;
    assert.equal(status.hidden, true);
    assert.deepEqual(card._defrostData, [{ value: 0 }]);
  } finally {
    globalThis.fetch = originalFetch;
  }
});

test("a late older response does not replace newer history", async () => {
  const originalFetch = globalThis.fetch;
  const first = deferred();
  const second = deferred();
  let requests = 0;
  globalThis.fetch = () => (++requests === 1 ? first.promise : second.promise);
  try {
    const { card, status } = historyCard("defrost");
    const older = card.loadHistoryData();
    card._selectedDate = "2026-12-20";
    const newer = card.loadHistoryData();
    second.resolve(response({ period: {}, data: [{ value: 0 }] }));
    await newer;
    first.resolve(response({ period: {}, data: [{ value: 1 }] }));
    await older;
    assert.equal(status.hidden, true);
    assert.deepEqual(card._defrostData, [{ value: 0 }]);
  } finally {
    globalThis.fetch = originalFetch;
  }
});

test("failed history requests end loading and display the error", async () => {
  const originalFetch = globalThis.fetch;
  globalThis.fetch = async () => response({ error: "No history data" }, false);
  try {
    const { card, status, attributes } = historyCard("defrost");
    let message;
    card.showError = (error) => { message = error; };
    await card.loadHistoryData();
    assert.equal(status.hidden, true);
    assert.equal(attributes["aria-busy"], "false");
    assert.equal(message, "No history data");
  } finally {
    globalThis.fetch = originalFetch;
  }
});
