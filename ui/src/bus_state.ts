// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
//
// Pure SeaTalk bus activity tracking and classification for the menu-bar dot.

/** GET /api/v1/seatalk, the fields read by the UI. */
export interface BusStatus {
  running: boolean; sk_running: boolean; bus_held_low: boolean; no_echo_pause: boolean; paused: boolean;
  rx_datagrams: number; rx_errors: number; tx_ok: number; tx_collisions: number; tx_dropped: number;
  sk_published?: number; sk_received?: number; sk_stale?: number;
  /** #45; missing on older firmware: "ok" | "paused" | "rx_only" | "bus_held_low" | "no_echo" | "deaf" */
  tx_state?: string;
  tx_no_echo?: number; no_echo_streak?: number; no_echo_pause_s?: number;
  /** seconds since the last RX byte; -1 = nothing since boot */
  rx_idle_s?: number; deaf_count?: number;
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
  // A counter that went down (the board restarted) is a new baseline: what it
  // counted since the restart may be old, so only a rise after it marks activity.
  if (t.prevRx !== null) {
    if (bus.rx_datagrams > t.prevRx) t.lastRxMs = nowMs;
    else if (bus.rx_datagrams < t.prevRx) t.lastRxMs = null;
  }
  if (t.prevTx !== null) {
    if (bus.tx_ok > t.prevTx) t.lastTxMs = nowMs;
    else if (bus.tx_ok < t.prevTx) t.lastTxMs = null;
  }
  t.prevRx = bus.rx_datagrams;
  t.prevTx = bus.tx_ok;
  return {
    rx: t.lastRxMs !== null && (nowMs - t.lastRxMs) < ACTIVITY_WINDOW_MS,
    tx: t.lastTxMs !== null && (nowMs - t.lastTxMs) < ACTIVITY_WINDOW_MS,
    baseline: false,
  };
}

/**
 * The TX state: tx_state as GET /api/v1/seatalk reports it (#45), or the same
 * derived from the older flags for a firmware without it. When several apply
 * the firmware reports the first of: rx_only, bus_held_low, deaf, no_echo,
 * paused, ok.
 */
export function txState(
  bus: Pick<BusStatus, "tx_state" | "bus_held_low" | "no_echo_pause" | "paused">,
): string {
  if (typeof bus.tx_state === "string") return bus.tx_state;
  if (bus.bus_held_low) return "bus_held_low";
  if (bus.no_echo_pause) return "no_echo";
  if (bus.paused) return "paused";
  return "ok";
}

/** Map bus health flags and recent RX/TX activity to a nav-dot state and tooltip. */
export function classifyBus(
  bus: Pick<BusStatus, "running" | "tx_state" | "bus_held_low" | "no_echo_pause" | "paused">,
  rxActive: boolean,
  txActive: boolean,
): { state: BusActivity; label: string } {
  if (!bus.running) return { state: "fault", label: "SeaTalk: bus stopped" };
  const ts = txState(bus);
  // rx_only ranks above bus_held_low in tx_state; a held bus is still a fault.
  if (ts === "bus_held_low" || bus.bus_held_low) return { state: "fault", label: "SeaTalk: bus held low" };
  if (ts === "deaf") return { state: "fault", label: "SeaTalk: hears nothing on the bus (sending stopped)" };
  if (ts === "no_echo") return { state: "warn", label: "SeaTalk: no echo (sending paused)" };
  if (ts === "paused") {
    return {
      state: "warn",
      label: rxActive ? "SeaTalk: receiving (sending paused)" : "SeaTalk: sending paused",
    };
  }
  if (ts === "rx_only") {
    return rxActive
      ? { state: "rx", label: "SeaTalk: receiving (receive only)" }
      : { state: "idle", label: "SeaTalk: idle, receive only (no recent bus traffic)" };
  }
  if (ts !== "ok") return { state: "warn", label: `SeaTalk: ${ts}` };
  if (rxActive && txActive) return { state: "both", label: "SeaTalk: receiving and sending" };
  if (rxActive) return { state: "rx", label: "SeaTalk: receiving from bus" };
  if (txActive) return { state: "tx", label: "SeaTalk: sending to bus" };
  return { state: "idle", label: "SeaTalk: idle (no recent bus traffic)" };
}
