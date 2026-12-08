// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
//
// Shared SeaTalk bus status poller and menu bar indicator.
//
// Polls GET /api/v1/seatalk while the browser is authenticated and the tab is
// visible, tracks recent RX/TX activity over a rolling window, and reflects
// the bus state on the "SeaTalk" tab in espOS's navigation bar via
// data-st-bus and title on the tab's anchor (styled in seatalk.css).
import { useEffect, useState } from "preact/hooks";
import { ApiFailure, authStore, errText, get } from "../../espos/ui/src/api";
import { hrefFor } from "../../espos/ui/src/router";
import {
  classifyBus, createTracker, updateActivity,
  type BusActivity, type BusStatus,
} from "./bus_state";
import { RateWindow, type Rates } from "./bus_summary";

export type { BusActivity, BusStatus };

export interface BusSnapshot {
  bus: BusStatus | undefined;
  error: string;
  activity: BusActivity | undefined;
  label: string;
  /** traffic in the last ACTIVITY_WINDOW_MS, as the dot shows it */
  rx: boolean; tx: boolean;
  /** over the last minute; undefined until enough samples */
  rates: Rates | undefined;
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
const EMPTY: BusSnapshot = { bus: undefined, error: "", activity: undefined, label: "", rx: false, tx: false, rates: undefined };
let snapshot: BusSnapshot = EMPTY;
let tracker = createTracker();
const rateWindow = new RateWindow();
let started = false;
let timer: ReturnType<typeof setInterval> | undefined;
let followup: ReturnType<typeof setTimeout> | undefined;
let inFlight = false;
let gen = 0;

function emit() {
  applyNavDot(snapshot.activity, snapshot.label);
  for (const l of listeners) l();
}

function findSeatalkLink(): HTMLAnchorElement | null {
  const nav = document.querySelector("header.top nav");
  if (!nav) return null;
  const want = hrefFor("/seatalk");
  for (const a of nav.querySelectorAll<HTMLAnchorElement>("a")) {
    if (a.getAttribute("href") === want) return a;
  }
  return null;
}

function applyNavDot(activity: BusActivity | undefined, label: string) {
  if (typeof document === "undefined") return;
  const link = findSeatalkLink();
  if (!link) return;
  if (activity) {
    if (link.dataset["stBus"] !== activity) link.dataset["stBus"] = activity;
  } else if ("stBus" in link.dataset) {
    delete link.dataset["stBus"];
  }
  if (label) {
    if (link.title !== label) link.title = label;
    if (link.getAttribute("aria-label") !== label) link.setAttribute("aria-label", label);
    if (link.dataset["stTip"] !== label) link.dataset["stTip"] = label;
  } else {
    if (link.hasAttribute("title")) link.removeAttribute("title");
    if (link.hasAttribute("aria-label")) link.removeAttribute("aria-label");
    if ("stTip" in link.dataset) delete link.dataset["stTip"];
  }
}

function setPollError(msg: string) {
  snapshot = {
    ...snapshot,
    error: msg,
    activity: "fault",
    label: `SeaTalk: status unavailable – ${msg}`,
  };
  emit();
}

function pollOnce() {
  if (inFlight || (typeof document !== "undefined" && document.hidden)) return;
  const auth = authStore.value;
  if (auth !== "ok" && auth !== "open") return;
  inFlight = true;
  const myGen = gen;
  void get<BusStatus>("/seatalk").then(
    (v) => {
      if (myGen !== gen) return;
      if (!v) {
        setPollError("unexpected answer");
        return;
      }
      const now = Date.now();
      const act = updateActivity(tracker, v, now);
      rateWindow.add(v, now);
      const { state, label } = classifyBus(v, act.rx, act.tx);
      snapshot = { bus: v, error: "", activity: state, label, rx: act.rx, tx: act.tx, rates: rateWindow.rates() };
      emit();
      if (act.baseline && followup === undefined) {
        followup = setTimeout(() => {
          followup = undefined;
          pollOnce();
        }, FIRST_FOLLOWUP_MS);
      }
    },
    (e: unknown) => {
      if (myGen !== gen) return;
      setPollError(failText(e));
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
  rateWindow.clear();
  snapshot = EMPTY;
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

/** Observe only #app (shallow) and header.top nav (shallow) so page content re-renders never trigger work. */
function watchNav() {
  const app = document.getElementById("app");
  if (!app || typeof MutationObserver === "undefined") return;
  let observedNav: Element | null = null;
  const navObserver = new MutationObserver(() => {
    applyNavDot(snapshot.activity, snapshot.label);
  });
  const attachNav = () => {
    const nav = app.querySelector("header.top nav");
    if (nav !== observedNav) {
      navObserver.disconnect();
      observedNav = nav;
      if (nav) navObserver.observe(nav, { childList: true });
    }
    applyNavDot(snapshot.activity, snapshot.label);
  };
  new MutationObserver(attachNav).observe(app, { childList: true });
  attachNav();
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
  watchNav();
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
