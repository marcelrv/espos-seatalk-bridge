// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
//
// Shared SeaTalk bus status poller and menu bar indicator.
//
// Polls GET /api/v1/seatalk while the browser is authenticated and the tab is
// visible, tracks recent RX/TX activity over a rolling window, and reflects
// the bus state on the "SeaTalk" tab in espOS's navigation bar via
// document.documentElement.dataset.stBus (styled in seatalk.css).
import { useEffect, useState } from "preact/hooks";
import { ApiFailure, authStore, errText, get } from "../../espos/ui/src/api";
import { hrefFor } from "../../espos/ui/src/router";
import {
  classifyBus, createTracker, updateActivity,
  type BusActivity, type BusStatus,
} from "./bus_state";

export type { BusActivity, BusStatus };

export interface BusSnapshot {
  bus: BusStatus | undefined;
  error: string;
  activity: BusActivity | undefined;
  label: string;
}

export const POLL_MS = 3000;
/** Quick follow-up after the very first sample so live traffic lights the dot promptly. */
const FIRST_FOLLOWUP_MS = 1500;

function failText(e: unknown): string {
  if (e instanceof ApiFailure && e.status === 404) return "this firmware has no /api/v1/seatalk";
  return errText(e);
}

/* ---- singleton store + background poller */

type Listener = () => void;
const listeners = new Set<Listener>();
let snapshot: BusSnapshot = { bus: undefined, error: "", activity: undefined, label: "" };
let tracker = createTracker();
let started = false;
let timer: ReturnType<typeof setInterval> | undefined;
let followup: ReturnType<typeof setTimeout> | undefined;
let inFlight = false;
let gen = 0;

function emit() {
  applyNavDot(snapshot.activity, snapshot.label);
  for (const l of listeners) l();
}

function applyNavDot(activity: BusActivity | undefined, label: string) {
  if (typeof document === "undefined") return;
  const root = document.documentElement;
  if (activity) {
    if (root.dataset["stBus"] !== activity) root.dataset["stBus"] = activity;
  } else if ("stBus" in root.dataset) {
    delete root.dataset["stBus"];
  }
  const link = document.querySelector<HTMLAnchorElement>(`header.top nav a[href="${hrefFor("/seatalk")}"]`);
  if (link) {
    if (label) {
      if (link.title !== label) link.title = label;
    } else if (link.hasAttribute("title")) {
      link.removeAttribute("title");
    }
  }
}

function pollOnce() {
  if (inFlight || (typeof document !== "undefined" && document.hidden)) return;
  const auth = authStore.value;
  if (auth !== "ok" && auth !== "open") return;
  inFlight = true;
  const myGen = gen;
  const firstSample = tracker.prevRx === null;
  void get<BusStatus>("/seatalk").then(
    (v) => {
      if (myGen !== gen) return;
      if (!v) {
        snapshot = { ...snapshot, error: "unexpected answer" };
        emit();
        return;
      }
      const act = updateActivity(tracker, v, Date.now());
      const { state, label } = classifyBus(v, act.rx, act.tx);
      snapshot = { bus: v, error: "", activity: state, label };
      emit();
      if (firstSample && followup === undefined) {
        followup = setTimeout(() => {
          followup = undefined;
          pollOnce();
        }, FIRST_FOLLOWUP_MS);
      }
    },
    (e: unknown) => {
      if (myGen !== gen) return;
      snapshot = { ...snapshot, error: failText(e) };
      emit();
    },
  ).finally(() => {
    inFlight = false;
  });
}

function stopPolling() {
  gen++;
  if (timer !== undefined) { clearInterval(timer); timer = undefined; }
  if (followup !== undefined) { clearTimeout(followup); followup = undefined; }
  tracker = createTracker();
  snapshot = { bus: undefined, error: "", activity: undefined, label: "" };
  emit();
}

function syncAuth() {
  const auth = authStore.value;
  const live = auth === "ok" || auth === "open";
  if (live) {
    if (timer === undefined) {
      pollOnce();
      timer = setInterval(pollOnce, POLL_MS);
    }
  } else {
    stopPolling();
  }
}

/** Start the menu-bar bus status poller. Call once before mount(). */
export function startBusMonitor(): void {
  if (started || typeof document === "undefined") return;
  started = true;
  authStore.subscribe(syncAuth);
  syncAuth();
  document.addEventListener("visibilitychange", () => {
    if (!document.hidden) pollOnce();
  });
  // Re-apply the tooltip if espOS mounts or re-renders the header nav after
  // login or after gated routes resolve.
  const app = document.getElementById("app");
  if (app && typeof MutationObserver !== "undefined") {
    new MutationObserver(() => {
      if (snapshot.label) applyNavDot(snapshot.activity, snapshot.label);
    }).observe(app, { childList: true, subtree: true });
  }
}

/** Subscribe to the shared /api/v1/seatalk snapshot. */
export function useBusStatus(): BusSnapshot {
  const [snap, setSnap] = useState(snapshot);
  useEffect(() => {
    const l = () => setSnap(snapshot);
    listeners.add(l);
    setSnap(snapshot);
    return () => { listeners.delete(l); };
  }, []);
  return snap;
}
