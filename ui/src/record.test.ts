// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
import assert from "node:assert/strict";
import { describe, it } from "node:test";
import { clock, group, isCaptureStatus, kb, statusLine, type CaptureStatus } from "./record.ts";

const base: CaptureStatus = {
  state: "recording", bus_running: true, records: 1234, bytes: 38 * 1024, capacity: 256 * 1024, dropped: 0,
  left_out: 0, elapsed_s: 151, length_s: 300, keep: "first", tx: true, no_position: false, psram: true,
  stop_reason: null, downloading: false, downloaded: false, id: 3,
};

void describe("record status line", () => {
  void it("shows progress while recording", () => {
    assert.equal(statusLine(base), "recording · 1 234 lines · 38 KB of 256 KB · 2:31 of 5:00");
  });
  void it("has no length for until stopped", () => {
    assert.equal(statusLine({ ...base, length_s: 0, elapsed_s: 3725 }), "recording · 1 234 lines · 38 KB of 256 KB · 1:02:05");
  });
  void it("says why it stopped, and what was dropped or left out", () => {
    assert.equal(statusLine({ ...base, state: "stopped", stop_reason: "buffer full", dropped: 3, left_out: 12 }),
      "stopped (buffer full) · 1 234 lines · 38 KB of 256 KB · 2:31 of 5:00 · 3 not recorded: buffer full · 12 position datagrams left out");
    assert.equal(statusLine({ ...base, state: "stopped", stop_reason: "stopped", keep: "latest", dropped: 1000 }),
      "stopped · 1 234 lines · 38 KB of 256 KB · 2:31 of 5:00 · 1 000 oldest dropped");
    assert.equal(statusLine({ ...base, records: 1 }).includes("1 line ·"), true);
  });
  void it("is short when idle", () => {
    assert.equal(statusLine({ ...base, state: "idle" }), "nothing recorded");
  });
});

void describe("record helpers", () => {
  void it("formats numbers, sizes and times", () => {
    assert.equal(group(0), "0");
    assert.equal(group(1234567), "1 234 567");
    assert.equal(kb(0), "0 KB");
    assert.equal(kb(10), "1 KB");
    assert.equal(kb(262144), "256 KB");
    assert.equal(clock(0), "0:00");
    assert.equal(clock(59.9), "0:59");
    assert.equal(clock(3600), "1:00:00");
  });
  void it("checks the status document", () => {
    assert.equal(isCaptureStatus(base), true);
    assert.equal(isCaptureStatus(null), false);
    assert.equal(isCaptureStatus({ state: "busy", records: 0, capacity: 0 }), false);
    assert.equal(isCaptureStatus({ state: "idle" }), false);
    assert.equal(isCaptureStatus({ state: "recording", records: 1, capacity: 4096 }), false);
    const noElapsed: Record<string, unknown> = { ...base };
    delete noElapsed["elapsed_s"];
    assert.equal(isCaptureStatus(noElapsed), false);
    const noId: Record<string, unknown> = { ...base };
    delete noId["id"];
    assert.equal(isCaptureStatus(noId), false); // Start and Clear must always name the recording
    assert.equal(isCaptureStatus({ ...base, downloaded: "yes" }), false);
    assert.equal(isCaptureStatus({ ...base, stop_reason: "length reached" }), true);
  });
});
