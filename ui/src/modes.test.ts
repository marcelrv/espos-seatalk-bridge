// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
import assert from "node:assert/strict";
import { describe, it } from "node:test";
import { closestMode, modeKeys, modeMix, offByDefault, planModes, resetBody, type ModeProp } from "./modes.ts";

const ALL = ["off", "to_sk", "to_bus", "both", "auto"];
const DECODE = ["off", "to_sk", "auto"];
const props: Record<string, ModeProp> = {
  m_00: { enum: ALL, default: "auto", "x-espos-group": "00 depth" },
  p_00: { default: 1000, "x-espos-group": "00 depth" },
  m_57: { enum: DECODE, default: "auto", "x-espos-group": "57 gps_info" },
  m_9e: { enum: DECODE, default: "off", description: "Turn on only when no course provider", "x-espos-group": "9E waypoint_def" },
  p_9e: { default: 0, "x-espos-group": "9E waypoint_def" },
  // not a per-type setting
  m_xx: { enum: ALL, "x-espos-group": "General" },
  rx_only: { default: false, "x-espos-group": "General" },
  src_depth: { default: "", "x-espos-group": "00 depth" },
};

void describe("modeKeys", () => {
  void it("finds the per-type mode keys from the schema", () => {
    assert.deepEqual(modeKeys(props).map((k) => k.key), ["m_00", "m_57", "m_9e"]);
    assert.deepEqual(modeKeys(props)[1]!.allowed, DECODE);
    assert.deepEqual(modeKeys(undefined), []);
  });
});

void describe("closestMode", () => {
  void it("keeps an allowed mode", () => {
    for (const m of ALL) assert.equal(closestMode(ALL, m), m);
  });
  void it("gives decode-only types to_sk for a send mode", () => {
    assert.equal(closestMode(DECODE, "to_bus"), "to_sk");
    assert.equal(closestMode(DECODE, "both"), "to_sk");
  });
  void it("returns undefined when nothing is close", () => {
    assert.equal(closestMode(["auto"], "off"), undefined);
  });
});

void describe("modeMix", () => {
  const keys = modeKeys(props);
  void it("counts the modes, most common first, defaults for missing values", () => {
    const mix = modeMix(keys, { m_00: "off" });
    assert.equal(mix.text, "2 off · 1 auto");
    assert.equal(mix.uniform, false);
  });
  void it("is uniform when every type is in the same mode", () => {
    assert.equal(modeMix(keys, { m_00: "auto", m_57: "auto", m_9e: "auto" }).uniform, true);
  });
});

void describe("planModes", () => {
  const keys = modeKeys(props);
  void it("sets every type to an allowed mode in one body", () => {
    const p = planModes(keys, "auto");
    assert.deepEqual(p.body, { m_00: "auto", m_57: "auto", m_9e: "auto" });
    assert.equal(p.adjusted.size, 0);
    assert.equal(p.text, "3 types set to auto.");
  });
  void it("gives decode-only types the closest mode and says so", () => {
    const p = planModes(keys, "to_bus");
    assert.deepEqual(p.body, { m_00: "to_bus", m_57: "to_sk", m_9e: "to_sk" });
    assert.deepEqual([...p.adjusted.keys()], ["m_57", "m_9e"]);
    assert.equal(p.text, "1 type set to to_bus; 2 types can't do to_bus (decode only): set to to_sk.");
  });
  void it("leaves a type without a close mode unchanged", () => {
    const p = planModes([{ key: "m_01", group: "01 x", allowed: ["auto"], def: "auto" }], "off");
    assert.deepEqual(p.body, {});
    assert.deepEqual(p.skipped, ["m_01"]);
  });
});

void describe("resetBody", () => {
  void it("resets the mode and period of every type to null", () => {
    assert.deepEqual(resetBody(props), { m_00: null, p_00: null, m_57: null, m_9e: null, p_9e: null });
  });
  void it("resets only the selected types", () => {
    assert.deepEqual(resetBody(props, new Set(["9E waypoint_def"])), { m_9e: null, p_9e: null });
  });
});

void describe("offByDefault", () => {
  const keys = modeKeys(props);
  void it("finds types that are off by default and would be switched on", () => {
    const found = offByDefault(keys, planModes(keys, "auto").body, {});
    assert.deepEqual(found.map((k) => k.key), ["m_9e"]);
    assert.equal(found[0]!.description, "Turn on only when no course provider");
  });
  void it("ignores them when they stay off or are on already", () => {
    assert.deepEqual(offByDefault(keys, planModes(keys, "off").body, {}), []);
    assert.deepEqual(offByDefault(keys, planModes(keys, "auto").body, { m_9e: "to_sk" }), []);
  });
});
