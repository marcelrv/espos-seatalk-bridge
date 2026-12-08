// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
import assert from "node:assert/strict";
import { describe, it } from "node:test";
import type { BusStatus } from "./bus_state.ts";
import { RATE_WINDOW_MS, RateWindow, summarizeBus, waitingTypes, type Rates } from "./bus_summary.ts";

const bus: BusStatus = {
  running: true, sk_running: true, bus_held_low: false, no_echo_pause: false, paused: false,
  rx_datagrams: 0, rx_errors: 0, tx_ok: 0, tx_collisions: 0, tx_dropped: 0,
};
const quiet: Rates = { rx_s: 10, tx_s: 1, errors_min: 0, collisions_min: 0, dropped_min: 0, span_ms: 60000 };

void describe("RateWindow", () => {
  void it("has no rates until the samples span 5 s", () => {
    const w = new RateWindow();
    w.add(bus, 0);
    w.add({ ...bus, rx_datagrams: 10 }, 3000);
    assert.equal(w.rates(), undefined);
  });
  void it("gives per-second and per-minute rates", () => {
    const w = new RateWindow();
    w.add(bus, 0);
    w.add({ ...bus, rx_datagrams: 100, tx_ok: 10, rx_errors: 2 }, 10000);
    const r = w.rates()!;
    assert.equal(r.rx_s, 10);
    assert.equal(r.tx_s, 1);
    assert.equal(r.errors_min, 12);
  });
  void it("keeps only the last minute", () => {
    const w = new RateWindow();
    w.add(bus, 0);
    for (let t = 3000; t <= 120000; t += 3000) w.add({ ...bus, rx_datagrams: t >= 90000 ? 100 : 0 }, t);
    assert.ok(w.rates()!.span_ms <= RATE_WINDOW_MS);
    assert.ok(w.rates()!.rx_s > 0);
  });
  void it("never spans more than the window with irregular samples", () => {
    const w = new RateWindow();
    w.add(bus, 0);
    w.add(bus, 30000);
    w.add({ ...bus, rx_datagrams: 59 }, 89000);
    assert.equal(w.rates()!.span_ms, 59000);
    assert.equal(w.rates()!.rx_s, 1);
  });

  void it("starts afresh when a counter goes down", () => {
    const w = new RateWindow();
    w.add({ ...bus, rx_datagrams: 500 }, 0);
    w.add({ ...bus, rx_datagrams: 5 }, 10000);
    assert.equal(w.rates(), undefined);
  });
  void it("forgets samples from before a gap longer than the window", () => {
    for (const gap of [RATE_WINDOW_MS + 1, 93000, 3 * RATE_WINDOW_MS]) {
      const w = new RateWindow();
      w.add(bus, 0);
      w.add({ ...bus, rx_datagrams: 600 }, gap);
      assert.equal(w.rates(), undefined, `gap ${gap}`);
      // timely samples after the gap give the rate of the last minute only
      w.add({ ...bus, rx_datagrams: 600 }, gap + 10000);
      assert.equal(w.rates()!.rx_s, 0, `gap ${gap}`);
    }
  });
});

void describe("summarizeBus", () => {
  void it("says when the bus is stopped", () => {
    const s = summarizeBus({ ...bus, running: false }, quiet, false, false);
    assert.equal(s.level, "bad");
    assert.equal(s.state, "Bus stopped");
  });
  void it("is ok with traffic and no problems", () => {
    const s = summarizeBus({ ...bus, tx_state: "ok" }, quiet, true, true);
    assert.equal(s.level, "ok");
    assert.equal(s.state, "Running: receiving and sending");
    assert.deepEqual(s.warnings, []);
  });
  void it("warns when there is no traffic", () => {
    assert.equal(summarizeBus(bus, quiet, false, false).level, "warn");
  });
  void it("reports deaf in plain words", () => {
    const s = summarizeBus({ ...bus, tx_state: "deaf", rx_idle_s: 95 }, quiet, false, false);
    assert.equal(s.level, "bad");
    assert.equal(s.badge, "deaf");
    assert.match(s.warnings[0]!.text, /hears nothing on the bus \(check the RX wiring\)/);
    assert.match(s.warnings[0]!.text, /Nothing received for 95 s/);
    const never = summarizeBus({ ...bus, tx_state: "deaf", rx_idle_s: -1 }, quiet, false, false);
    assert.match(never.warnings[0]!.text, /Nothing received since boot/);
  });
  void it("reports the no-echo pause with its length", () => {
    const s = summarizeBus({ ...bus, tx_state: "no_echo", no_echo_pause_s: 40, no_echo_streak: 5 }, quiet, true, false);
    assert.equal(s.level, "warn");
    assert.equal(s.warnings[0]!.text, "TX paused: a datagram sent got no echo from the bus. Paused for 40 s, 5 in a row.");
  });
  void it("shows receive only as a setting, not a warning", () => {
    const s = summarizeBus({ ...bus, tx_state: "rx_only" }, quiet, true, false);
    assert.equal(s.level, "ok");
    assert.equal(s.badge, "receive only");
    assert.deepEqual(s.warnings, []);
  });
  void it("does not say sending in receive only while old TX is still in the window", () => {
    const s = summarizeBus({ ...bus, tx_state: "rx_only" }, quiet, true, true);
    assert.equal(s.state, "Receive only: sending is switched off (setting rx_only); receiving");
  });
  void it("rates receive only by RX alone", () => {
    const s = summarizeBus({ ...bus, tx_state: "rx_only" }, quiet, false, true);
    assert.equal(s.level, "warn");
    assert.equal(s.state, "Receive only: sending is switched off (setting rx_only); nothing received in the last 10 s");
  });
  void it("still reports a held bus in receive only", () => {
    const s = summarizeBus({ ...bus, tx_state: "rx_only", bus_held_low: true }, quiet, false, false);
    assert.equal(s.level, "bad");
    assert.equal(s.badge, "bus held low");
  });
  void it("falls back to the older flags without tx_state", () => {
    assert.equal(summarizeBus({ ...bus, bus_held_low: true }, quiet, false, false).badge, "bus held low");
    assert.equal(summarizeBus({ ...bus, no_echo_pause: true }, quiet, true, false).badge, "no echo");
    assert.equal(summarizeBus({ ...bus, paused: true }, quiet, true, false).badge, "sending paused");
  });
  void it("names an unknown tx_state", () => {
    const s = summarizeBus({ ...bus, tx_state: "warp" }, quiet, true, true);
    assert.equal(s.level, "warn");
    assert.equal(s.warnings[0]!.text, "TX state: warp");
  });
  void it("turns rising error rates into warnings", () => {
    const s = summarizeBus(bus, { ...quiet, errors_min: 9, collisions_min: 0.5 }, true, true);
    assert.equal(s.level, "warn");
    assert.deepEqual(s.warnings.map((w) => w.text.split(":")[0]), ["Receive errors", "Collisions"]);
    assert.match(s.warnings[0]!.text, /9\.0\/min/);
  });
  void it("puts the worst warnings first", () => {
    const s = summarizeBus({ ...bus, tx_state: "deaf", sk_running: false }, { ...quiet, errors_min: 1 }, false, false);
    assert.equal(s.warnings[0]!.level, "bad");
  });
});

void describe("waitingTypes", () => {
  void it("counts to_bus/both types without a fresh value, not auto ones", () => {
    const d = { can_encode: true, live: true, period_ms: 1000, ready: false };
    assert.equal(waitingTypes([
      { ...d, mode: "to_bus" }, { ...d, mode: "both" }, { ...d, mode: "auto" },
      { ...d, mode: "to_bus", ready: true }, { ...d, mode: "to_bus", period_ms: 0 },
      { ...d, mode: "to_bus", can_encode: false }, { ...d, mode: "to_bus", live: false },
    ]), 2);
  });
});
