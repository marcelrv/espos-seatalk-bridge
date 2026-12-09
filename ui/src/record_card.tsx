// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
//
// The Record card on the SeaTalk page (#56): record the bus traffic in the
// device's RAM, then download it as a text file to attach to a bug report.
// Talks to /api/v1/seatalk/capture (see main/st_capture.h).
import { useEffect, useRef, useState } from "preact/hooks";
import { ApiFailure, BASE, errText, get, post } from "../../espos/ui/src/api";
import { Badge, Msg } from "../../espos/ui/src/app";
import { POLL_MS } from "./bus";
import { LENGTHS, isCaptureStatus, statusLine, type CaptureStatus } from "./record";
import "./record.css";

const PATH = "/seatalk/capture";
/** Poll faster while recording, so the counter moves. */
const RECORDING_POLL_MS = 1000;

export function RecordCard() {
  const [st, setSt] = useState<CaptureStatus>();
  const [err, setErr] = useState("");
  const [msg, setMsg] = useState<{ text: string; kind: "ok" | "bad" | "warn" }>();
  const [busy, setBusy] = useState(false);
  const [length, setLength] = useState(300);
  const [keep, setKeep] = useState<"first" | "latest">("first");
  const [tx, setTx] = useState(true);
  const [noPos, setNoPos] = useState(false);
  const [note, setNote] = useState("");
  // Bumped when an action starts: a status read that was already under way
  // answers about the state before it and must not overwrite its result.
  const epoch = useRef(0);

  const recording = st?.state === "recording";
  // While recording, the controls show the recording's own options (it may
  // have been started from another tab), not this page's choice.
  const shown = recording && st
    ? { length: st.length_s, keep: st.keep, tx: st.tx, noPos: st.no_position }
    : { length, keep, tx, noPos };

  useEffect(() => {
    let alive = true;
    let inFlight = false;
    const poll = () => {
      if (document.hidden || inFlight) return;
      inFlight = true;
      const at = epoch.current;
      get<unknown>(`${PATH}/status`).then(
        (v) => {
          if (!alive || at !== epoch.current) return;
          if (isCaptureStatus(v)) { setSt(v); setErr(""); } else setErr("unexpected answer");
        },
        (e: unknown) => {
          if (!alive || at !== epoch.current) return;
          setErr(e instanceof ApiFailure && e.status === 404 ? "this firmware cannot record the bus" : errText(e));
        },
      ).finally(() => { inFlight = false; });
    };
    poll();
    const t = setInterval(poll, recording ? RECORDING_POLL_MS : POLL_MS);
    const onVis = () => { if (!document.hidden) poll(); };
    document.addEventListener("visibilitychange", onVis);
    return () => { alive = false; clearInterval(t); document.removeEventListener("visibilitychange", onVis); };
  }, [recording]);

  async function act(body: Record<string, unknown>, done?: string) {
    setBusy(true);
    epoch.current++;
    try {
      const v = await post<unknown>(PATH, body);
      if (!isCaptureStatus(v)) throw new Error("unexpected answer from the device");
      setSt(v);
      setMsg(done ? { text: done, kind: "ok" } : undefined);
      return true;
    } catch (e) {
      setMsg({ text: errText(e), kind: "bad" });
      return false;
    } finally {
      epoch.current++; // a status read started during the action is older than its answer
      setBusy(false);
    }
  }

  // The device knows whether the recording went out completely (also to
  // another tab); a click on Download alone does not say it was saved.
  const unsaved = !!st && st.state === "stopped" && st.records > 0 && !st.downloaded;
  function start() {
    if (unsaved && !confirm("Start a new recording? The current one has not been downloaded and will be lost.")) return;
    void act({ action: "start", length_s: length, keep, tx, no_position: noPos, ...(st ? { id: st.id } : {}) });
  }
  function clear() {
    if (unsaved && !confirm("Clear the recording? It has not been downloaded.")) return;
    void act({ action: "clear", ...(st ? { id: st.id } : {}) }, "Cleared: the memory is free again.");
  }
  function mark() {
    const sent = note;
    // Clear only the note that was sent; keep it when the marker was refused.
    void act({ action: "mark", note: sent.trim(), ...(st ? { id: st.id } : {}) }, "Marker added.").then((ok) => { if (ok) setNote((n) => (n === sent ? "" : n)); });
  }

  const canDownload = !!st && st.state === "stopped" && !st.downloading;
  return (
    <section class="card wide st-record" id="record">
      <h2>Record bus traffic</h2>
      <p class="muted small">
        Something not working with an instrument? Record the bus while it happens, download the file and attach it to
        a <a href="https://github.com/marcelrv/espos-seatalk-bridge/issues" target="_blank" rel="noopener">GitHub issue</a>,
        with a sentence about what happened. The file is plain text: every datagram with what it means, your markers,
        and the bridge's name, version, SeaTalk settings and counters. No Wi-Fi details, passwords or keys. Have a look
        at it before you post it.
      </p>
      {err && <Msg kind="warn" text={`Recording: ${err}`} />}
      <div class="row">
        <label>Length{" "}
          <select value={shown.length} disabled={busy || recording} onChange={(e) => setLength(Number((e.target as HTMLSelectElement).value))}>
            {LENGTHS.map((l) => <option key={l.s} value={l.s}>{l.text}</option>)}
            {!LENGTHS.some((l) => l.s === shown.length) && <option value={shown.length}>{shown.length} s</option>}
          </select>
        </label>
        <label title="Keep the first: stop when the memory is full. Keep the latest: forget the oldest lines, so you can leave it running until the problem happens, then press Stop.">
          When full{" "}
          <select value={shown.keep} disabled={busy || recording} onChange={(e) => setKeep((e.target as HTMLSelectElement).value as "first" | "latest")}>
            <option value="first">keep the first</option>
            <option value="latest">keep the latest</option>
          </select>
        </label>
        <label title="Also record what the bridge sends: useful when an instrument doesn't react to the bridge.">
          <input type="checkbox" checked={shown.tx} disabled={busy || recording} onChange={(e) => setTx((e.target as HTMLInputElement).checked)} />
          {" "}Include what the bridge sends
        </label>
        <label title="Leaves out your position and your waypoints.">
          <input type="checkbox" checked={shown.noPos} disabled={busy || recording} onChange={(e) => setNoPos((e.target as HTMLInputElement).checked)} />
          {" "}Leave out position
        </label>
      </div>
      <div class="row">
        <button class="primary" disabled={busy || recording || !st?.bus_running || st.downloading} onClick={start}
          title={st && !st.bus_running ? "the SeaTalk bus is not running" : undefined}>Start</button>
        <button disabled={busy || !recording} onClick={() => void act({ action: "stop", ...(st ? { id: st.id } : {}) })}>Stop</button>
        {canDownload
          ? <a class="button" href={`${BASE}${PATH}?id=${st.id}`} download>Download</a>
          : <button disabled title="Stop the recording first">Download</button>}
        <button disabled={busy || !st || st.state !== "stopped" || st.downloading} onClick={clear}>Clear</button>
        {st && (
          <span class="small">
            {recording ? <Badge kind="warn">● recording</Badge> : null} <span class={recording ? "" : "muted"}>{statusLine(st)}</span>
          </span>
        )}
      </div>
      <div class="row">
        <label>Marker{" "}
          <input type="text" maxLength={64} size={32} value={note} disabled={!recording || busy}
            placeholder="pressed +10 on the ST2000"
            onInput={(e) => setNote((e.target as HTMLInputElement).value)}
            onKeyDown={(e) => { if (e.key === "Enter" && recording && !busy) mark(); }} />
        </label>
        <button disabled={busy || !recording} onClick={mark}
          title="Adds a line with your note to the file, so we can see what you pressed and when">Add marker</button>
      </div>
      {msg && <Msg kind={msg.kind} text={msg.text} />}
      <p class="muted small">
        The recording is kept in the bridge's memory only and is lost on a restart. Recording only listens and doesn't
        slow down the bus.
      </p>
    </section>
  );
}
