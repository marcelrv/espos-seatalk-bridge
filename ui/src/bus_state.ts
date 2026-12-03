// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
//
// Pure SeaTalk bus activity tracking and classification for the menu-bar dot.

/** GET /api/v1/seatalk, the fields read by the UI. */
export interface BusStatus {
  running: boolean; sk_running: boolean; bus_held_low: boolean; no_echo_pause: boolean; paused: boolean;
  rx_datagrams: number; rx_errors: number; tx_ok: number; tx_collisions: number; tx_dropped: number;
}

export type BusActivity = "fault" | "warn" | "idle" | "rx" | "tx" | "both";

export interface ActivityTracker {
  prevRx: number | null;
  prevTx: number | null;
  lastRxMs: number | null;
  lastTxMs: number | null;
  lastSampleMs: number | null;
}

/** Matches ST_SCHED_NATIVE_HOLD_MS so slower periodic datagrams (5–10 s) stay lit. */
export const ACTIVITY_WINDOW_MS = 10000;

export function createTracker(): ActivityTracker {
  return { prevRx: null, prevTx: null, lastRxMs: null, lastTxMs: null, lastSampleMs: null };
}

/** Update RX/TX timestamps from a new counter sample and return whether each direction is active. */
export function updateActivity(
  t: ActivityTracker,
  bus: Pick<BusStatus, "rx_datagrams" | "tx_ok">,
  nowMs: number,
): { rx: boolean; tx: boolean; baseline: boolean } {
  const staleGap = t.lastSampleMs === null || (nowMs - t.lastSampleMs) >= ACTIVITY_WINDOW_MS;
  t.lastSampleMs = nowMs;
  if (staleGap) {
    t.prevRx = bus.rx_datagrams;
    t.prevTx = bus.tx_ok;
    t.lastRxMs = null;
    t.lastTxMs = null;
    return { rx: false, tx: false, baseline: true };
  }
  if (t.prevRx !== null) {
    if (bus.rx_datagrams > t.prevRx) t.lastRxMs = nowMs;
    else if (bus.rx_datagrams < t.prevRx) t.lastRxMs = bus.rx_datagrams > 0 ? nowMs : null;
  }
  if (t.prevTx !== null) {
    if (bus.tx_ok > t.prevTx) t.lastTxMs = nowMs;
    else if (bus.tx_ok < t.prevTx) t.lastTxMs = bus.tx_ok > 0 ? nowMs : null;
  }
  t.prevRx = bus.rx_datagrams;
  t.prevTx = bus.tx_ok;
  return {
    rx: t.lastRxMs !== null && (nowMs - t.lastRxMs) < ACTIVITY_WINDOW_MS,
    tx: t.lastTxMs !== null && (nowMs - t.lastTxMs) < ACTIVITY_WINDOW_MS,
    baseline: false,
  };
}

/** Map bus health flags and recent RX/TX activity to a nav-dot state and tooltip. */
export function classifyBus(
  bus: Pick<BusStatus, "running" | "bus_held_low" | "no_echo_pause" | "paused">,
  rxActive: boolean,
  txActive: boolean,
): { state: BusActivity; label: string } {
  if (!bus.running) return { state: "fault", label: "SeaTalk: bus stopped" };
  if (bus.bus_held_low) return { state: "fault", label: "SeaTalk: bus held low" };
  if (bus.no_echo_pause) return { state: "warn", label: "SeaTalk: no echo (sending paused)" };
  if (bus.paused) {
    return {
      state: "warn",
      label: rxActive ? "SeaTalk: receiving (sending paused)" : "SeaTalk: sending paused",
    };
  }
  if (rxActive && txActive) return { state: "both", label: "SeaTalk: receiving and sending" };
  if (rxActive) return { state: "rx", label: "SeaTalk: receiving from bus" };
  if (txActive) return { state: "tx", label: "SeaTalk: sending to bus" };
  return { state: "idle", label: "SeaTalk: idle (no recent bus traffic)" };
}
