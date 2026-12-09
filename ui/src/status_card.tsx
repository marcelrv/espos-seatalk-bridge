// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
//
// The Status page with a SeaTalk card (#64). espOS has no way to add a card
// to its Status page, so this registers its own "/" (espos/docs/ui.md:
// registering an existing path replaces that page) and renders espOS's
// StatusPage unchanged, with the SeaTalk card below it. Nothing of espOS's
// page is copied, so an espOS update brings its Status cards as they are.
import type { ComponentChildren } from "preact";
import { useEffect, useState } from "preact/hooks";
import { get } from "../../espos/ui/src/api";
import { Badge, Msg, Row } from "../../espos/ui/src/app";
import { hrefFor, navigate } from "../../espos/ui/src/router";
import { StatusPage } from "../../espos/ui/src/pages/status";
import { useBusStatus } from "./bus";
import { fmtRate, summarizeBus, waitingTypes, type DgramReady } from "./bus_summary";

export function StatusWithSeatalk() {
  return (
    <>
      <StatusPage />
      <div class="grid st-status">
        <SeatalkCard />
      </div>
    </>
  );
}

/** Same refresh as espOS's Status page. */
const WAITING_POLL_MS = 10000;

/** Types waiting for Signal K data, from /seatalk/datagrams; undefined when unknown. */
function useWaiting(): number | undefined {
  const [n, setN] = useState<number>();
  useEffect(() => {
    let alive = true;
    let busy = false;
    const poll = () => {
      if (busy || document.hidden) return;
      busy = true;
      get<{ types?: DgramReady[] }>("/seatalk/datagrams").then(
        (v) => { if (alive) setN(Array.isArray(v?.types) ? waitingTypes(v.types) : undefined); },
        () => { if (alive) setN(undefined); },
      ).finally(() => { busy = false; });
    };
    poll();
    const t = setInterval(poll, WAITING_POLL_MS);
    return () => { alive = false; clearInterval(t); };
  }, []);
  return n;
}

/** An in-app link; `hash` goes after the path ("/config" + "#seatalk"). */
function Link({ path, hash = "", children }: { path: string; hash?: string; children: ComponentChildren }) {
  const to = path + hash;
  return (
    <a href={hrefFor(path) + hash}
      onClick={(e) => {
        if (e.button !== 0 || e.ctrlKey || e.metaKey || e.shiftKey || e.altKey) return;
        e.preventDefault();
        navigate(to);
      }}>{children}</a>
  );
}

export function SeatalkCard() {
  const { bus, error, rx, tx, rates } = useBusStatus();
  const waiting = useWaiting();
  const s = bus ? summarizeBus(bus, rates, rx, tx) : undefined;
  return (
    <section class="card wide st-card">
      <h2>
        <span>SeaTalk</span>
        {s ? <Badge kind={error ? "muted" : s.level}>{error ? "stale" : s.badge}</Badge> : <Badge kind="muted">…</Badge>}
      </h2>
      {error && <Msg kind="warn" text={`Bus status: ${error}${bus ? " (showing the last known status)" : ""}`} />}
      {bus && s && (
        <div class={error ? "st-stale" : undefined}>
          <Row k="Bus">{s.state}</Row>
          <Row k="Traffic">
            {rates ? <>received {fmtRate(rates.rx_s)}/s · sent {fmtRate(rates.tx_s)}/s</> : <span class="muted">measuring…</span>}
            <span class="muted"> · totals {bus.rx_datagrams} received, {bus.tx_ok} sent</span>
          </Row>
          <Row k="Problems">
            {rates
              ? <>{fmtRate(rates.errors_min)} errors · {fmtRate(rates.collisions_min)} collisions · {fmtRate(rates.dropped_min)} dropped per min</>
              : <span class="muted">measuring…</span>}
            <span class="muted"> · totals {bus.rx_errors} errors, {bus.tx_collisions} collisions, {bus.tx_dropped} dropped</span>
          </Row>
          <Row k="Signal K">
            {bus.sk_running ? (
              <>
                {bus.sk_published ?? "–"} values published, {bus.sk_received ?? "–"} received
                {waiting !== undefined && (waiting
                  ? <> · <span class="bad">{waiting} sending {waiting === 1 ? "type waits" : "types wait"} for fresh data</span></>
                  : <span class="muted"> · no sending type waits for data</span>)}
              </>
            ) : <span class="muted">adapter not running</span>}
          </Row>
          {s.warnings.length > 0 && (
            <ul class="st-warnings">
              {s.warnings.map((w) => <li key={w.text} class={w.level === "bad" ? "bad" : "st-warn"}>{w.text}</li>)}
            </ul>
          )}
        </div>
      )}
      <div class="row small">
        <Link path="/seatalk">SeaTalk page →</Link>
        <Link path="/seatalk" hash="#types">Datagram modes →</Link>
        <Link path="/config" hash="#seatalk">Settings →</Link>
      </div>
    </section>
  );
}
