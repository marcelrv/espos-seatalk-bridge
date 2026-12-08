// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic of the SeaTalk card on the Status page (#64): rates over the
// last minute from successive GET /api/v1/seatalk samples, and the bus state
// and warnings in plain words. The card only renders what this returns.
import { txState, type BusStatus } from "./bus_state.ts";

/** Rates are taken over at most this much of the latest samples. */
export const RATE_WINDOW_MS = 60000;
/** Below this span the rates are too noisy to show. */
export const RATE_MIN_SPAN_MS = 5000;

type Counter = "rx_datagrams" | "tx_ok" | "rx_errors" | "tx_collisions" | "tx_dropped";
const COUNTERS: Counter[] = ["rx_datagrams", "tx_ok", "rx_errors", "tx_collisions", "tx_dropped"];

interface Sample { t: number; c: Record<Counter, number> }

export interface Rates {
  /** datagrams per second */
  rx_s: number; tx_s: number;
  /** events per minute */
  errors_min: number; collisions_min: number; dropped_min: number;
  /** the span the rates are taken over */
  span_ms: number;
}

/** A rolling window of counter samples. */
export class RateWindow {
  private samples: Sample[] = [];

  /**
   * Add a sample. The window starts afresh when a counter went down (a
   * reboot, a restart of the bus) or after a gap longer than the window (the
   * tab was hidden): what came before says nothing about the last minute.
   */
  add(bus: Pick<BusStatus, Counter>, nowMs: number): void {
    const c = Object.fromEntries(COUNTERS.map((k) => [k, bus[k]])) as Record<Counter, number>;
    const last = this.samples[this.samples.length - 1];
    if (last && (nowMs < last.t || nowMs - last.t > RATE_WINDOW_MS || COUNTERS.some((k) => c[k] < last.c[k]))) {
      this.samples = [];
    }
    this.samples.push({ t: nowMs, c });
    // Never older than the window: with the reset above, two samples are at most a window apart.
    while (this.samples.length > 2 && nowMs - this.samples[0]!.t > RATE_WINDOW_MS) this.samples.shift();
  }

  clear(): void { this.samples = []; }

  /** Rates over the window, or undefined until it spans RATE_MIN_SPAN_MS. */
  rates(): Rates | undefined {
    const a = this.samples[0];
    const b = this.samples[this.samples.length - 1];
    if (!a || !b) return undefined;
    const span = b.t - a.t;
    if (span < RATE_MIN_SPAN_MS) return undefined;
    const d = (k: Counter) => b.c[k] - a.c[k];
    const perS = (k: Counter) => (d(k) * 1000) / span;
    const perMin = (k: Counter) => (d(k) * 60000) / span;
    return {
      rx_s: perS("rx_datagrams"), tx_s: perS("tx_ok"),
      errors_min: perMin("rx_errors"), collisions_min: perMin("tx_collisions"), dropped_min: perMin("tx_dropped"),
      span_ms: span,
    };
  }
}

export type Level = "ok" | "warn" | "bad" | "muted";

export interface BusSummaryText {
  /** the badge in the card's title */
  level: Level;
  badge: string;
  /** one line: what the bus is doing */
  state: string;
  /** problems in plain words, worst first */
  warnings: { level: "warn" | "bad"; text: string }[];
}

function secs(s: number): string {
  if (s < 120) return `${s} s`;
  if (s < 7200) return `${Math.round(s / 60)} min`;
  return `${Math.round(s / 3600)} h`;
}

const fmtRate = (v: number) => (v === 0 ? "0" : v >= 10 ? v.toFixed(0) : v.toFixed(1));

/**
 * The bus state and warnings in plain words.
 * @param rxActive/txActive recent traffic, as the menu-bar dot sees it (bus_state.ts)
 */
export function summarizeBus(
  bus: BusStatus,
  rates: Rates | undefined,
  rxActive: boolean,
  txActive: boolean,
): BusSummaryText {
  const warnings: BusSummaryText["warnings"] = [];
  if (!bus.running) {
    return {
      level: "bad", badge: "stopped", state: "Bus stopped",
      warnings: [{ level: "bad", text: "The SeaTalk driver is not running: check the pins under SeaTalk hardware and the log, then restart." }],
    };
  }

  const traffic = rxActive && txActive ? "receiving and sending"
    : rxActive ? "receiving" : txActive ? "sending" : "no traffic in the last 10 s";
  let level: Level = rxActive || txActive ? "ok" : "warn";
  let badge = rxActive && txActive ? "rx + tx" : rxActive ? "receiving" : txActive ? "sending" : "idle";
  let state = `Running: ${traffic}`;

  // rx_only ranks above bus_held_low in tx_state, but a held bus is still the news.
  const ts = bus.bus_held_low ? "bus_held_low" : txState(bus);
  switch (ts) {
    case "ok":
      break;
    case "rx_only":
      // A setting, not a fault: say it, without a warning.
      // From RX only: TX seen just before the switch is still in the activity window.
      level = rxActive ? "ok" : "warn";
      badge = rxActive ? "receive only" : "receive only, idle";
      state = `Receive only: sending is switched off (setting rx_only); ${rxActive ? "receiving" : "nothing received in the last 10 s"}`;
      break;
    case "bus_held_low":
      level = "bad"; badge = "bus held low";
      state = "Bus held low: nothing can be sent or received";
      warnings.push({ level: "bad", text: "Bus held low: the data line stays low. Check the wiring and the other devices on the bus." });
      break;
    case "deaf": {
      level = "bad"; badge = "deaf";
      state = `TX stopped: this board hears nothing on the bus`;
      const idle = typeof bus.rx_idle_s === "number"
        ? (bus.rx_idle_s < 0 ? " Nothing received since boot." : ` Nothing received for ${secs(bus.rx_idle_s)}.`) : "";
      warnings.push({
        level: "bad",
        text: `TX stopped: this board hears nothing on the bus (check the RX wiring). Sending starts again once a valid datagram is heard.${idle}`,
      });
      break;
    }
    case "no_echo": {
      if (level === "ok") level = "warn";
      badge = "no echo";
      state = `TX paused: no echo from the bus; ${traffic}`;
      const streak = bus.no_echo_streak ? `, ${bus.no_echo_streak} in a row` : "";
      const pause = bus.no_echo_pause_s ? ` Paused for ${secs(bus.no_echo_pause_s)}${streak}.` : streak ? ` (${streak.slice(2)})` : "";
      warnings.push({ level: "warn", text: `TX paused: a datagram sent got no echo from the bus.${pause}` });
      break;
    }
    case "paused":
      if (level === "ok") level = "warn";
      badge = "sending paused";
      state = `Sending paused (bench console): periodic datagrams are not sent; ${traffic}`;
      warnings.push({ level: "warn", text: "Sending paused from the bench console: periodic datagrams are not sent." });
      break;
    default:
      if (level === "ok") level = "warn";
      warnings.push({ level: "warn", text: `TX state: ${ts}` });
  }

  if (rates) {
    if (rates.errors_min > 0) warnings.push({ level: "warn", text: `Receive errors: ${fmtRate(rates.errors_min)}/min` });
    if (rates.collisions_min > 0) warnings.push({ level: "warn", text: `Collisions: ${fmtRate(rates.collisions_min)}/min (the echo did not match what was sent, for example because another device sent at the same time)` });
    if (rates.dropped_min > 0) warnings.push({ level: "warn", text: `Dropped: ${fmtRate(rates.dropped_min)}/min (could not be sent)` });
  }
  if (!bus.sk_running) warnings.push({ level: "warn", text: "The Signal K adapter is not running: nothing goes to or comes from Signal K." });
  warnings.sort((a, b) => (a.level === b.level ? 0 : a.level === "bad" ? -1 : 1));
  if (level === "ok" && warnings.length) level = "warn";
  return { level, badge, state, warnings };
}

/** One type of GET /api/v1/seatalk/datagrams, the fields waitingTypes() reads. */
export interface DgramReady { can_encode: boolean; live: boolean; mode?: string; period_ms?: number; ready?: boolean }

/**
 * Types set to send (to_bus or both) that are not sent because Signal K has
 * no fresh value for them. Types in auto are left out: there a missing value
 * is the normal case of a board that only listens for that type.
 */
export function waitingTypes(types: readonly DgramReady[]): number {
  return types.filter((d) => d.live && d.can_encode && (d.mode === "to_bus" || d.mode === "both") &&
    (d.period_ms ?? 0) > 0 && d.ready === false).length;
}

export { fmtRate };
