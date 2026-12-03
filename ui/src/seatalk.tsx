// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
//
// SeaTalk overview: every SeaTalk setting on one page, with what differs from
// the default marked, and per datagram type what the bus is doing right now.
// The settings live on the Config page in one tab per datagram type; this
// page only reads, and every value links there to be edited.
//
// Nothing about the datagram types is written down here. The rows come from
// the config schema (a group named "<hex> <name>" is one type) and from
// GET /api/v1/seatalk/datagrams (the codec's table), so a type or a setting
// added to the firmware shows up without a change to this file. The Signal K
// section lists per path what came in and what went out, from
// GET /api/v1/seatalk/sk, so it shows why a value never reaches the bus.
import type { ComponentChildren } from "preact";
import { useEffect, useMemo, useState } from "preact/hooks";
import {
  ApiFailure, configChangeStore, errText, get, text, toDisplay, useStore,
  type ConfigDoc, type ConfigSchema, type JsonSchemaNs, type JsonSchemaProp,
} from "../../espos/ui/src/api";
import { Badge, Msg, useAsync } from "../../espos/ui/src/app";
import { hrefFor, navigate } from "../../espos/ui/src/router";

/** The namespace with the per-type settings (components/espos_seatalk/config/seatalk.json). */
const NS = "seatalk";
/** Every namespace of this firmware starts with it: seatalk, seatalk_hw, seatalk_console. */
const NS_PREFIX = "seatalk";
const POLL_MS = 3000;
/** A config group that is one datagram type: "52 sog", "9C heading_rudder". */
const TYPE_GROUP = /^([0-9A-Fa-f]{2})\s+(\S.*)$/;

/** GET /api/v1/seatalk/datagrams, one element of "types" (main/st_api.c). */
interface DgramLive {
  cmd: string; name: string; can_decode: boolean; can_encode: boolean;
  default_period_ms: number;
  /** source filters of the quantities it carries: config key "src_<name>" */
  src: string[];
  /** false while the bus is not running: the static table only */
  live: boolean;
  mode?: string; period_ms?: number; stale_ms?: number; prio?: string;
  /** the values it needs are present and fresh (what the scheduler checks) */
  to_sk?: boolean; ready?: boolean;
  /** the scheduler sends it when due: mode, period, no other sender in auto, and ready */
  sending?: boolean; native?: boolean; rx_age_ms?: number | null;
  rx?: number; tx?: number; retried_ok?: number; collisions?: number; dropped?: number;
  stale_skips?: number; native_pauses?: number;
}
interface DgramDoc { running: boolean; native_hold_ms?: number; types: DgramLive[] }
/** GET /api/v1/seatalk, the fields read here. */
interface BusStatus {
  running: boolean; sk_running: boolean; bus_held_low: boolean; no_echo_pause: boolean; paused: boolean;
  rx_datagrams: number; rx_errors: number; tx_ok: number; tx_collisions: number; tx_dropped: number;
}

/** GET /api/v1/seatalk/sk (main/st_api.c): per subscribed path, every update
 *  received counts once as used or as one of the ignore reasons. */
interface SkIn { path: string; received: number; used: number; own: number; filtered: number; stale: number; bad: number }
interface SkOut { path: string; published: number }
interface SkDoc { sk_running: boolean; in: SkIn[]; out: SkOut[] }

interface Setting { ns: string; key: string; p: JsonSchemaProp }
interface TypeRow {
  cmd: string; name: string; group: string;
  /** settings of the type's own config group, by key prefix ("m", "p", ...) */
  byPrefix: Map<string, Setting>;
  /** source filter settings that feed it */
  src: Setting[];
  live: DgramLive | undefined;
}
interface Column { prefix: string; title: string }

/** The part of a key before the first "_": "m_52" -> "m". */
const prefixOf = (key: string) => key.split("_")[0] ?? key;

export function SeatalkPage() {
  const schema = useAsync(() => get<ConfigSchema>("/config/schema"));
  const [cfg, setCfg] = useState<ConfigDoc | null>(null);
  const [cfgErr, setCfgErr] = useState("");
  const remote = useStore(configChangeStore);
  const live = useLive();

  // Reload the values when anyone saves a setting (the Config page in
  // another tab, an import): this page should never show an old setup.
  useEffect(() => {
    // Only the latest request may land: an older one answering late must
    // not put back settings a newer one already replaced.
    let current = true;
    get<ConfigDoc>("/config").then(
      (d) => { if (current) { setCfg(d); setCfgErr(""); } },
      (e: unknown) => { if (current) setCfgErr(errText(e)); },
    );
    return () => { current = false; };
  }, [remote?.n]);

  const nsSchema = schema.data?.properties[NS];
  const model = useMemo(() => buildModel(schema.data, live.dgrams), [schema.data, live.dgrams]);

  return (
    <>
      <h1>SeaTalk</h1>
      {schema.error && <Msg text={`Config schema: ${schema.error}`} />}
      <Msg text={cfgErr ? `Settings: ${cfgErr}` : ""} />
      <BusSummary bus={live.bus} error={live.busError} />
      {schema.data && !nsSchema && (
        <Msg kind="warn" text={`This firmware's settings have no "${NS}" namespace, so there is no datagram table to show.`} />
      )}
      {!schema.data && !schema.error && <p class="muted">Loading…</p>}
      {schema.data && cfg && (
        <>
          <General schema={schema.data} cfg={cfg} unmappedSrc={model.unmappedSrc} />
          {nsSchema && (
            <TypeTable rows={model.rows} cols={model.cols} cfg={cfg} nsSchema={nsSchema}
              liveError={live.dgramError} haveLive={!!live.dgrams} />
          )}
        </>
      )}
      <SkCounts sk={live.sk} error={live.skError} />
    </>
  );
}

/* ---- live state: the three endpoints every POLL_MS while the page is visible */

function useLive() {
  const [dgrams, setDgrams] = useState<DgramDoc>();
  const [bus, setBus] = useState<BusStatus>();
  const [dgramError, setDgramError] = useState("");
  const [busError, setBusError] = useState("");
  const [sk, setSk] = useState<SkDoc>();
  const [skError, setSkError] = useState("");
  useEffect(() => {
    let alive = true;
    // One in-flight guard per endpoint: a slow answer never holds back the
    // refresh of the others, and no endpoint gets a second request stacked on
    // one still running.
    const busy = new Set<string>();
    const track = (path: string, req: () => Promise<void>) => {
      if (busy.has(path)) return;
      busy.add(path);
      void req().finally(() => busy.delete(path));
    };
    const poll = () => {
      if (document.hidden) return;
      track("/seatalk/datagrams", () => get<DgramDoc>("/seatalk/datagrams").then(
        (v) => {
          if (!alive) return;
          if (v && Array.isArray(v.types)) { setDgrams(v); setDgramError(""); } else setDgramError("unexpected answer");
        },
        (e: unknown) => { if (alive) setDgramError(failText(e, "/seatalk/datagrams")); },
      ));
      track("/seatalk", () => get<BusStatus>("/seatalk").then(
        (v) => {
          if (!alive) return;
          if (v) { setBus(v); setBusError(""); } else setBusError("unexpected answer");
        },
        (e: unknown) => { if (alive) setBusError(failText(e, "/seatalk")); },
      ));
      track("/seatalk/sk", () => get<SkDoc>("/seatalk/sk").then(
        (v) => {
          if (!alive) return;
          if (v && Array.isArray(v.in) && Array.isArray(v.out)) { setSk(v); setSkError(""); } else setSkError("unexpected answer");
        },
        (e: unknown) => { if (alive) setSkError(failText(e, "/seatalk/sk")); },
      ));
    };
    poll();
    const t = setInterval(poll, POLL_MS);
    const onVis = () => { if (!document.hidden) poll(); };
    document.addEventListener("visibilitychange", onVis);
    return () => { alive = false; clearInterval(t); document.removeEventListener("visibilitychange", onVis); };
  }, []);
  return { dgrams, bus, dgramError, busError, sk, skError };
}

function failText(e: unknown, path: string): string {
  if (e instanceof ApiFailure && e.status === 404) return `this firmware has no /api/v1${path}`;
  return errText(e);
}

/* ---- the model: schema groups + the codec's table */

function buildModel(schema: ConfigSchema | undefined, dgrams: DgramDoc | undefined) {
  const ns = schema?.properties[NS];
  const props = ns?.properties ?? {};
  const rows = new Map<string, TypeRow>();
  const cols: Column[] = [];
  const row = (cmd: string, name: string, group: string): TypeRow => {
    let r = rows.get(cmd);
    if (!r) { r = { cmd, name, group, byPrefix: new Map(), src: [], live: undefined }; rows.set(cmd, r); }
    return r;
  };

  for (const [key, p] of Object.entries(props)) {
    const g = TYPE_GROUP.exec(p["x-espos-group"] ?? "");
    if (!g) continue;
    const r = row(g[1]!.toUpperCase(), g[2]!, g[0]);
    const pre = prefixOf(key);
    r.byPrefix.set(pre, { ns: NS, key, p });
    if (!cols.some((c) => c.prefix === pre)) cols.push({ prefix: pre, title: p.title ?? pre });
  }

  const usedSrc = new Set<string>();
  for (const d of dgrams?.types ?? []) {
    const cmd = d.cmd.toUpperCase();
    const r = rows.get(cmd) ?? row(cmd, d.name, "");
    r.live = d;
    for (const s of d.src ?? []) {
      const key = `src_${s}`;
      const p = props[key];
      if (!p) continue;
      r.src.push({ ns: NS, key, p });
      usedSrc.add(key);
    }
  }
  // Without the live table nothing says which filter feeds which type: they
  // stay in the general section instead.
  const unmappedSrc = new Set(Object.keys(props).filter((k) => k.startsWith("src_") && !usedSrc.has(k)));
  const sorted = [...rows.values()].sort((a, b) => parseInt(a.cmd, 16) - parseInt(b.cmd, 16));
  return { rows: sorted, cols, unmappedSrc };
}

/* ---- values */

function isDefault(p: JsonSchemaProp, v: unknown): boolean {
  if (p.default === undefined) return true;
  return JSON.stringify(v ?? null) === JSON.stringify(p.default);
}

function show(p: JsonSchemaProp, v: unknown, empty = "(empty)"): string {
  if (p["x-espos-secret"]) return v ? "set" : "not set";
  if (v === null || v === undefined || v === "") return p.type === "string" ? empty : "–";
  if (p.type === "boolean") return v ? "on" : "off";
  const d = toDisplay(p, v);
  const n = typeof d === "number" ? Math.round(d * 1000) / 1000 : d;
  return `${text(n)}${p["x-espos-unit"] ? ` ${p["x-espos-unit"]}` : ""}`;
}

/** A value as a link to the Config page, marked when it is not the default. */
function Value({ s, cfg, where, empty }: { s: Setting; cfg: ConfigDoc; where: string; empty?: string }) {
  const v = cfg[s.ns]?.[s.key];
  const changed = !s.p["x-espos-secret"] && !isDefault(s.p, v);
  const tip = `${s.ns}.${s.key}${changed ? ` · default: ${show(s.p, s.p.default, empty)}` : " · default"} · edit on Config › ${where}`;
  return (
    <ConfigLink ns={s.ns} title={tip} cls={changed ? "st-val st-changed" : "st-val"}>
      {show(s.p, v, empty)}
    </ConfigLink>
  );
}

/** The Config page has no deep link to a group tab: the namespace is as far as it goes. */
function ConfigLink({ ns, title, cls, children }: { ns: string; title: string; cls?: string; children: ComponentChildren }) {
  const to = `/config#${ns}`;
  return (
    <a href={hrefFor("/config") + `#${ns}`} class={cls} title={title}
      onClick={(e) => {
        // Ctrl/Cmd/Shift/middle click: let the browser open a new tab or window.
        if (e.button !== 0 || e.ctrlKey || e.metaKey || e.shiftKey || e.altKey) return;
        e.preventDefault();
        navigate(to);
      }}>{children}</a>
  );
}

/* ---- bus summary */

/** From the latest /seatalk answer only. When a refresh fails the error is
 *  shown, and what is left of the last good answer is marked as old. */
function BusSummary({ bus, error }: { bus: BusStatus | undefined; error: string }) {
  if (!bus) return error ? <Msg kind="warn" text={`Bus status: ${error}`} /> : null;
  const on = bus.running;
  return (
    <>
    {error && <Msg kind="warn" text={`Bus status: ${error} (showing the last known status)`} />}
    <div class={`row st-bus${error ? " st-stale" : ""}`} title={error ? "last known status, not current" : undefined}>
      {error && <Badge kind="muted">stale</Badge>}
      {on ? <Badge kind="ok">bus running</Badge> : <Badge kind="bad">bus stopped</Badge>}
      {on && (bus.sk_running ? <Badge kind="ok">Signal K adapter on</Badge> : <Badge kind="muted">Signal K adapter off</Badge>)}
      {bus.bus_held_low && <Badge kind="bad">bus held low</Badge>}
      {bus.no_echo_pause && <Badge kind="warn">no echo: sending paused</Badge>}
      {bus.paused && <Badge kind="warn">sending paused</Badge>}
      <span class="muted small">
        rx {bus.rx_datagrams} datagrams{bus.rx_errors ? <> · <span class="bad">{bus.rx_errors} errors</span></> : null}
        {" "}· tx {bus.tx_ok}{bus.tx_collisions ? ` · ${bus.tx_collisions} collisions` : ""}
        {bus.tx_dropped ? <> · <span class="bad">{bus.tx_dropped} dropped</span></> : null}
      </span>
      {!on && <span class="muted small">Check the pins under SeaTalk hardware and the log, then restart.</span>}
    </div>
    </>
  );
}

/* ---- general settings: everything that is not one datagram type */

function General({ schema, cfg, unmappedSrc }: { schema: ConfigSchema; cfg: ConfigDoc; unmappedSrc: Set<string> }) {
  const namespaces = Object.keys(schema.properties).filter((n) => n.startsWith(NS_PREFIX));
  // The bridge first, then hardware and the rest, in schema order.
  namespaces.sort((a, b) => (a === NS ? -1 : b === NS ? 1 : 0));
  if (!namespaces.length) return null;
  return (
    <div class="grid st-general">
      {namespaces.map((n) => <NsCard key={n} ns={n} s={schema.properties[n]!} cfg={cfg} unmappedSrc={unmappedSrc} />)}
    </div>
  );
}

function NsCard({ ns, s, cfg, unmappedSrc }: { ns: string; s: JsonSchemaNs; cfg: ConfigDoc; unmappedSrc: Set<string> }) {
  const groups = new Map<string, Setting[]>();
  for (const [key, p] of Object.entries(s.properties)) {
    const g = p["x-espos-group"] ?? "";
    if (TYPE_GROUP.test(g)) continue;
    if (ns === NS && key.startsWith("src_") && !unmappedSrc.has(key)) continue; // shown with its types
    const list = groups.get(g) ?? [];
    list.push({ ns, key, p });
    groups.set(g, list);
  }
  if (!groups.size) return null;
  const all = [...groups.values()].flat();
  const changed = all.filter((x) => !x.p["x-espos-secret"] && !isDefault(x.p, cfg[ns]?.[x.key])).length;
  const title = s.title ?? ns;
  return (
    <section class="card">
      <h2>
        <ConfigLink ns={ns} title={`Edit ${title} on the Config page`}>{title}</ConfigLink>
        {changed ? <Badge kind="warn">{changed} changed</Badge> : <Badge kind="muted">all default</Badge>}
      </h2>
      {cfg[ns] === undefined && <p class="muted small">No values for this namespace.</p>}
      {[...groups.entries()].map(([g, list]) => (
        <div key={g}>
          {groups.size > 1 && <h3>{g || "General"}</h3>}
          {list.map((x) => (
            <div class="kv" key={x.key}>
              <span class="k">{x.p.title ?? x.key}</span>
              <span class="v"><Value s={x} cfg={cfg} where={`${title}${g ? ` › ${g}` : ""}`} /></span>
            </div>
          ))}
        </div>
      ))}
    </section>
  );
}

/* ---- the datagram table */

function TypeTable({ rows, cols, cfg, nsSchema, liveError, haveLive }:
  { rows: TypeRow[]; cols: Column[]; cfg: ConfigDoc; nsSchema: JsonSchemaNs; liveError: string; haveLive: boolean }) {
  // After a failed refresh the live cells keep the last answer: dim them
  // and say so, as the bus summary does. A good refresh clears the error.
  const oldCls = liveError ? "st-stale" : undefined;
  const oldTip = liveError ? "last known state, not current" : undefined;
  const [onlyChanged, setOnlyChanged] = useState(false);
  const title = nsSchema.title ?? NS;
  const hasSrc = rows.some((r) => r.src.length > 0);
  const changedIn = (r: TypeRow) =>
    [...r.byPrefix.values(), ...r.src].some((s) => !isDefault(s.p, cfg[s.ns]?.[s.key]));
  const nChanged = rows.filter(changedIn).length;
  const shown = onlyChanged ? rows.filter(changedIn) : rows;
  return (
    <section class="card wide st-types">
      <h2>
        <span>Datagram types</span>
        <span class="row small" style="margin:0">
          {nChanged ? <Badge kind="warn">{nChanged} changed</Badge> : <Badge kind="muted">all default</Badge>}
          <label><input type="checkbox" checked={onlyChanged}
            onChange={(e) => setOnlyChanged((e.target as HTMLInputElement).checked)} /> only changed</label>
        </span>
      </h2>
      {liveError && <Msg kind="warn" text={`Live state unavailable: ${liveError}` +
        (haveLive ? ". The bus columns show the last known state." : "")} />}
      <p class="muted small">
        Values in <b>bold</b> differ from the default. Click one to edit it on the Config page
        ({title}; pick the type's tab there). Live state refreshes every {POLL_MS / 1000} s.
      </p>
      <table>
        <thead>
          <tr>
            <th>Type</th>
            {cols.map((c) => <th key={c.prefix}>{c.title}</th>)}
            {hasSrc && <th>Source filter</th>}
            {haveLive && <th>From the bus</th>}
            {haveLive && <th>To the bus</th>}
          </tr>
        </thead>
        <tbody>
          {shown.map((r) => (
            <tr key={r.cmd} class={changedIn(r) ? "st-row-changed" : ""}>
              <td>
                <span class="mono">{r.cmd}</span> {r.name}
                {r.live && <div class="muted small">{caps(r.live)}</div>}
              </td>
              {cols.map((c) => {
                const s = r.byPrefix.get(c.prefix);
                return (
                  <td key={c.prefix}>
                    {s ? <Value s={s} cfg={cfg} where={`${title} › ${r.group}`} /> : <span class="muted">–</span>}
                    {c.prefix === "m" && <ModeNote r={r} cfg={cfg} old={!!liveError} />}
                  </td>
                );
              })}
              {hasSrc && (
                <td>
                  {r.src.length ? r.src.map((s) => (
                    <div key={s.key}>
                      {r.src.length > 1 && <span class="muted small">{s.key.slice(4)}: </span>}
                      <Value s={s} cfg={cfg} where={`${title} › ${s.p["x-espos-group"] ?? ""}`} empty="any" />
                    </div>
                  )) : <span class="muted">–</span>}
                </td>
              )}
              {haveLive && <td class={oldCls} title={oldTip}><FromBus d={r.live} /></td>}
              {haveLive && <td class={oldCls} title={oldTip}><ToBus d={r.live} /></td>}
            </tr>
          ))}
          {!shown.length && (
            <tr><td colSpan={cols.length + 1 + (hasSrc ? 1 : 0) + (haveLive ? 2 : 0)} class="muted">
              {onlyChanged ? "Every datagram type is at its defaults." : "No datagram types."}
            </td></tr>
          )}
        </tbody>
      </table>
    </section>
  );
}

function caps(d: DgramLive): string {
  if (d.can_decode && d.can_encode) return "receive and send";
  if (d.can_decode) return "receive only";
  if (d.can_encode) return "send only";
  return "not handled";
}

/** The bridge refuses a mode it cannot honour; say so when what runs is not what is set. */
function ModeNote({ r, cfg, old }: { r: TypeRow; cfg: ConfigDoc; old: boolean }) {
  const s = r.byPrefix.get("m");
  const eff = r.live?.mode;
  // Without a current answer the running mode is unknown: a kept one may
  // predate the setting it would be compared with.
  if (old || !s || !r.live?.live || !eff) return null;
  const set = cfg[s.ns]?.[s.key];
  if (typeof set !== "string" || set === eff) return null;
  return <div class="small"><Badge kind="warn">in effect: {eff}</Badge></div>;
}

function age(ms: number): string {
  if (ms < 1000) return "just now";
  if (ms < 60000) return `${Math.round(ms / 1000)} s ago`;
  if (ms < 3600000) return `${Math.round(ms / 60000)} min ago`;
  return `${Math.round(ms / 3600000)} h ago`;
}

/** Live cells; the table has these columns only once /seatalk/datagrams answered. */
function FromBus({ d }: { d: DgramLive | undefined }) {
  if (!d) return <span class="muted" title="not in this firmware's codec table">–</span>;
  if (!d.live) return <span class="muted">bus not running</span>;
  if (!d.can_decode) return <span class="muted">not decoded</span>;
  const seen = d.rx_age_ms !== null && d.rx_age_ms !== undefined;
  return (
    <>
      {d.native ? <Badge kind="ok">other device sending</Badge>
        : seen ? <span class="muted">quiet</span> : <span class="muted">never seen</span>}
      {seen && <div class="small muted">{d.rx ?? 0} received · last {age(d.rx_age_ms!)}</div>}
      {!d.to_sk && seen && <div class="small muted">not forwarded to Signal K</div>}
    </>
  );
}

function ToBus({ d }: { d: DgramLive | undefined }) {
  if (!d) return <span class="muted">–</span>;
  if (!d.live) return <span class="muted">bus not running</span>;
  if (!d.can_encode) return <span class="muted">receive only</span>;
  const m = d.mode ?? "";
  let state: ComponentChildren;
  if (d.sending) state = <Badge kind="ok">sending every {d.period_ms} ms</Badge>;
  else if (m === "auto" && d.native && (d.period_ms ?? 0) > 0) state = <Badge kind="warn">held: other device sending</Badge>;
  else if (!d.period_ms) state = <span class="muted">period 0: not sent</span>;
  else if ((m === "to_bus" || m === "both" || m === "auto") && d.ready === false)
    state = <Badge kind="warn">no fresh value from Signal K</Badge>;
  else state = <span class="muted">not sent ({m})</span>;
  const problems = (d.dropped ?? 0) + (d.collisions ?? 0);
  const tip = `sent ${d.tx ?? 0} (retried ${d.retried_ok ?? 0}) · collisions ${d.collisions ?? 0} · dropped ${d.dropped ?? 0}` +
    ` · skipped, no fresh value ${d.stale_skips ?? 0} · held for another device ${d.native_pauses ?? 0}` +
    ` · priority ${d.prio ?? "?"} · value timeout ${d.stale_ms ?? "?"} ms`;
  return (
    <span title={tip}>
      {state}
      {(d.tx || d.stale_skips || problems) ? (
        <div class="small muted">
          {d.tx ?? 0} sent
          {d.stale_skips ? ` · ${d.stale_skips} skipped (no value)` : ""}
          {problems ? <> · <span class="bad">{d.dropped ?? 0} dropped, {d.collisions ?? 0} collisions</span></> : null}
        </div>
      ) : null}
    </span>
  );
}

/* ---- Signal K counts per path */

/** A counter; 0 dimmed so the reasons that matter stand out. */
function Num({ n }: { n: number }) {
  return n ? <>{n}</> : <span class="muted">0</span>;
}

/** From the latest /seatalk/sk answer; after a failed refresh the last good
 *  one stays, marked as old like the other live parts. */
function SkCounts({ sk, error }: { sk: SkDoc | undefined; error: string }) {
  if (!sk) return error ? <Msg kind="warn" text={`Signal K counts: ${error}`} /> : null;
  const oldTip = error ? "last known counts, not current" : undefined;
  return (
    <section class="card wide st-sk">
      <h2>
        <span>Signal K</span>
        {error && <Badge kind="muted">stale</Badge>}
      </h2>
      {error && <Msg kind="warn" text={`Signal K counts: ${error} (showing the last known counts)`} />}
      {!sk.sk_running && <p class="muted small">The Signal K adapter is not running: nothing is counted.</p>}
      {sk.sk_running && (
        <div class={`st-sk-tables${error ? " st-stale" : ""}`} title={oldTip}>
          <div>
            <h3>From Signal K, to the bus</h3>
            <p class="muted small">
              Updates per subscribed path since start. Only <b>used</b> ones can reach the bus; the rest were
              ignored: <b>own</b> came from this device (loop prevention), <b>filtered</b> from another source
              than the source filter takes, <b>stale</b> had an old or frozen timestamp, <b>bad</b> was not a
              valid value for its path (a number, or a position object or date string for those paths) or null.
            </p>
            <table>
              <thead>
                <tr><th>Path</th><th>Received</th><th>Used</th><th>Own</th><th>Filtered</th><th>Stale</th><th>Bad</th></tr>
              </thead>
              <tbody>
                {sk.in.map((r) => (
                  <tr key={r.path}>
                    <td class="mono">{r.path}</td>
                    <td><Num n={r.received} /></td>
                    <td><Num n={r.used} /></td>
                    <td><Num n={r.own} /></td>
                    <td><Num n={r.filtered} /></td>
                    <td><Num n={r.stale} /></td>
                    <td><Num n={r.bad} /></td>
                  </tr>
                ))}
                {!sk.in.length && <tr><td colSpan={7} class="muted">No subscriptions.</td></tr>}
              </tbody>
            </table>
          </div>
          <div>
            <h3>From the bus, to Signal K</h3>
            <p class="muted small">Values published per path since start.</p>
            <table>
              <thead><tr><th>Path</th><th>Published</th></tr></thead>
              <tbody>
                {sk.out.map((r) => (
                  <tr key={r.path}>
                    <td class="mono">{r.path}</td>
                    <td><Num n={r.published} /></td>
                  </tr>
                ))}
                {!sk.out.length && <tr><td colSpan={2} class="muted">No paths.</td></tr>}
              </tbody>
            </table>
          </div>
        </div>
      )}
    </section>
  );
}
