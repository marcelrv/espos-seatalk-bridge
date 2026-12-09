// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
import assert from "node:assert/strict";
import { describe, it } from "node:test";
import { ACTIVITY_WINDOW_MS, classifyBus, createTracker, txState, updateActivity } from "./bus_state.ts";

void describe("txState", () => {
  const healthy = { bus_held_low: false, no_echo_pause: false, paused: false };
  void it("prefers tx_state and falls back to the flags in the firmware's order", () => {
    assert.equal(txState({ ...healthy, tx_state: "deaf" }), "deaf");
    assert.equal(txState({ ...healthy, bus_held_low: true, no_echo_pause: true }), "bus_held_low");
    assert.equal(txState({ ...healthy, no_echo_pause: true, paused: true }), "no_echo");
    assert.equal(txState({ ...healthy, paused: true }), "paused");
    assert.equal(txState(healthy), "ok");
  });
});

void describe("classifyBus", () => {
  const healthy = { running: true, bus_held_low: false, no_echo_pause: false, paused: false };

  void it("reports fault when bus is stopped or held low", () => {
    assert.equal(classifyBus({ ...healthy, running: false }, true, true).state, "fault");
    assert.equal(classifyBus({ ...healthy, bus_held_low: true }, true, true).state, "fault");
  });

  void it("reports warn when sending is paused or in no-echo pause", () => {
    assert.equal(classifyBus({ ...healthy, no_echo_pause: true }, true, false).state, "warn");
    assert.equal(classifyBus({ ...healthy, paused: true }, false, false).state, "warn");
    assert.deepEqual(
      classifyBus({ ...healthy, paused: true }, true, false),
      { state: "warn", label: "SeaTalk: receiving (sending paused)" },
    );
  });

  void it("uses tx_state when the firmware reports it", () => {
    assert.equal(classifyBus({ ...healthy, tx_state: "deaf" }, false, false).state, "fault");
    assert.equal(classifyBus({ ...healthy, tx_state: "bus_held_low" }, false, false).state, "fault");
    assert.equal(classifyBus({ ...healthy, tx_state: "no_echo" }, true, false).state, "warn");
    assert.equal(classifyBus({ ...healthy, tx_state: "paused" }, true, false).state, "warn");
    assert.equal(classifyBus({ ...healthy, tx_state: "rx_only" }, true, false).state, "rx");
    assert.equal(classifyBus({ ...healthy, tx_state: "rx_only" }, false, false).state, "idle");
    assert.equal(classifyBus({ ...healthy, tx_state: "rx_only", bus_held_low: true }, true, false).state, "fault");
    assert.equal(classifyBus({ ...healthy, tx_state: "ok" }, true, true).state, "both");
  });

  void it("distinguishes both, rx, tx, and idle when healthy", () => {
    assert.equal(classifyBus(healthy, true, true).state, "both");
    assert.equal(classifyBus(healthy, true, false).state, "rx");
    assert.equal(classifyBus(healthy, false, true).state, "tx");
    assert.equal(classifyBus(healthy, false, false).state, "idle");
  });
});

void describe("updateActivity", () => {
  void it("establishes baseline on first sample without false activity", () => {
    const t = createTracker();
    assert.deepEqual(updateActivity(t, { rx_datagrams: 500, tx_ok: 100 }, 1000), { rx: false, tx: false, baseline: true });
  });

  void it("tracks RX and TX activity independently and expires after the window", () => {
    const t = createTracker();
    updateActivity(t, { rx_datagrams: 10, tx_ok: 20 }, 1000);
    assert.deepEqual(updateActivity(t, { rx_datagrams: 11, tx_ok: 20 }, 2500), { rx: true, tx: false, baseline: false });
    assert.deepEqual(updateActivity(t, { rx_datagrams: 11, tx_ok: 21 }, 5500), { rx: true, tx: true, baseline: false });
    // Keep polling within the window so samples stay timely while RX ages out at 12500.
    assert.deepEqual(updateActivity(t, { rx_datagrams: 11, tx_ok: 21 }, 9500), { rx: true, tx: true, baseline: false });
    assert.deepEqual(updateActivity(t, { rx_datagrams: 11, tx_ok: 21 }, 2500 + ACTIVITY_WINDOW_MS), { rx: false, tx: true, baseline: false });
    assert.deepEqual(updateActivity(t, { rx_datagrams: 11, tx_ok: 21 }, 5500 + ACTIVITY_WINDOW_MS), { rx: false, tx: false, baseline: false });
  });

  void it("resets baseline after a long sampling gap instead of reporting stale activity", () => {
    const t = createTracker();
    updateActivity(t, { rx_datagrams: 10, tx_ok: 20 }, 1000);
    // Tab hidden for an hour while counters bumped once earlier.
    assert.deepEqual(
      updateActivity(t, { rx_datagrams: 15, tx_ok: 25 }, 1000 + 3600_000),
      { rx: false, tx: false, baseline: true },
    );
    // Timely follow-up confirms real live traffic.
    assert.deepEqual(
      updateActivity(t, { rx_datagrams: 16, tx_ok: 25 }, 1000 + 3600_000 + 1500),
      { rx: true, tx: false, baseline: false },
    );
  });

  void it("handles counter resets after device reboot", () => {
    const t = createTracker();
    updateActivity(t, { rx_datagrams: 500, tx_ok: 200 }, 1000);
    // Rebooted: RX already saw 2 datagrams, TX is at 0. When they came is unknown.
    assert.deepEqual(updateActivity(t, { rx_datagrams: 2, tx_ok: 0 }, 4000), { rx: false, tx: false, baseline: false });
    assert.deepEqual(updateActivity(t, { rx_datagrams: 5, tx_ok: 0 }, 7000), { rx: true, tx: false, baseline: false });
  });

  void it("does not mark TX after a restart that left tx_ok above 0 (#68)", () => {
    const t = createTracker();
    updateActivity(t, { rx_datagrams: 900, tx_ok: 40 }, 1000);
    // Sent two datagrams at boot, nothing since: only RX moves.
    assert.deepEqual(updateActivity(t, { rx_datagrams: 30, tx_ok: 2 }, 4000), { rx: false, tx: false, baseline: false });
    for (let i = 1; i <= 5; i++) {
      assert.deepEqual(updateActivity(t, { rx_datagrams: 30 + 27 * i, tx_ok: 2 }, 4000 + 3000 * i), { rx: true, tx: false, baseline: false });
    }
  });
});
