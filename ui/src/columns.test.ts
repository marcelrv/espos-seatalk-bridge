// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
import assert from "node:assert/strict";
import { describe, it } from "node:test";
import { typeColumns, type ColumnProp } from "./columns.ts";

const g = (group: string, title?: string): ColumnProp => ({ "x-espos-group": group, ...(title ? { title } : {}) });
const props: Record<string, ColumnProp> = {
  m_30: g("30 lamp", "Mode"),
  p_30: g("30 lamp", "Send period"),
  lamp_put: g("30 lamp", "Set from Signal K"),
  m_83: g("83 course_computer", "Mode"),
  track_confirm: g("83 course_computer", "Turn confirmations"),
  m_84: g("84 autopilot_status", "Mode"),
  ap_put: g("84 autopilot_status", "Autopilot keys from Signal K"),
  // not a per-type setting
  src_depth: g("Sources"),
  rx_only: g("General"),
};
const prefixes = (p: Record<string, ColumnProp>) => typeColumns(p).cols.map((c) => c.prefix);

void describe("typeColumns", () => {
  void it("leaves a setting of one type out of the columns", () => {
    const { cols, colOf } = typeColumns(props);
    assert.deepEqual(cols, [{ prefix: "m", title: "Mode" }, { prefix: "p", title: "Send period" }]);
    assert.deepEqual([...colOf.keys()], ["m_30", "p_30", "m_83", "m_84"]);
    assert.deepEqual(typeColumns(undefined).cols, []);
  });
  void it("does so for a new single-type setting, also in the column form", () => {
    assert.deepEqual(prefixes({ ...props, gain_30: g("30 lamp") }), ["m", "p"]);
  });
  void it("makes no column of the same first word in two types", () => {
    const { cols, colOf } = typeColumns({ ap_put: g("84 autopilot_status"), ap_hold: g("83 course_computer") });
    assert.deepEqual(cols, []);
    assert.equal(colOf.size, 0);
  });
  void it("makes a column of neither of two own settings in one type", () => {
    const { colOf } = typeColumns({ ap_put: g("84 autopilot_status"), ap_x: g("84 autopilot_status") });
    assert.equal(colOf.size, 0);
  });
  void it("makes a column of a new prefix used by several types", () => {
    const p = { ...props, off_30: g("30 lamp", "Offset"), off_84: g("84 autopilot_status", "Offset") };
    assert.deepEqual(prefixes(p), ["m", "p", "off"]);
    assert.equal(typeColumns(p).colOf.get("off_84"), "off");
  });
  void it("keeps m and p as columns when only one type has them", () => {
    assert.deepEqual(prefixes({ m_30: g("30 lamp"), p_30: g("30 lamp") }), ["m", "p"]);
  });
  void it("ignores the case of the hex", () => {
    assert.deepEqual(typeColumns({ m_9e: g("9E waypoint_def"), m_A2: g("a2 arrival") }).colOf.size, 2);
  });
});
