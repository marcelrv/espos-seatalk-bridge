// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
//
// Bus capture (#56): the status document of GET /api/v1/seatalk/capture/status
// and the text the Record card shows for it. Pure, so it is tested on its own.

export interface CaptureStatus {
  state: "idle" | "recording" | "stopped";
  bus_running: boolean;
  records: number;
  bytes: number;
  capacity: number;
  dropped: number;
  left_out: number;
  elapsed_s: number;
  length_s: number;
  keep: "first" | "latest";
  tx: boolean;
  no_position: boolean;
  psram: boolean;
  stop_reason: string | null;
  downloading: boolean;
  /** the current recording was streamed out completely */
  downloaded: boolean;
  /** which recording this is: Start and Clear name it, so they never act on one this page did not show */
  id: number;
}

/** The length choices: seconds, 0 = until stopped. */
export const LENGTHS: readonly { s: number; text: string }[] = [
  { s: 60, text: "1 min" },
  { s: 300, text: "5 min" },
  { s: 900, text: "15 min" },
  { s: 0, text: "until stopped" },
];

const NUMBERS = ["records", "bytes", "capacity", "dropped", "left_out", "elapsed_s", "length_s", "id"] as const;
const BOOLS = ["bus_running", "tx", "no_position", "psram", "downloading", "downloaded"] as const;

/** Every field the card uses is there, with its type. */
export function isCaptureStatus(v: unknown): v is CaptureStatus {
  if (!v || typeof v !== "object") return false;
  const o = v as Record<string, unknown>;
  return (o["state"] === "idle" || o["state"] === "recording" || o["state"] === "stopped") &&
    (o["keep"] === "first" || o["keep"] === "latest") &&
    (o["stop_reason"] === null || typeof o["stop_reason"] === "string") &&
    NUMBERS.every((k) => typeof o[k] === "number" && Number.isFinite(o[k])) &&
    BOOLS.every((k) => typeof o[k] === "boolean");
}

/** "1 234": thin grouping, as the card shows counts. */
export function group(n: number): string {
  return Math.round(n).toString().replace(/\B(?=(\d{3})+(?!\d))/g, " ");
}

/** Whole KB, at least 1 for anything not empty. */
export function kb(bytes: number): string {
  return `${bytes > 0 ? Math.max(1, Math.round(bytes / 1024)) : 0} KB`;
}

/** m:ss, or h:mm:ss from an hour. */
export function clock(s: number): string {
  s = Math.max(0, Math.floor(s));
  const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), sec = s % 60;
  const ss = String(sec).padStart(2, "0");
  return h ? `${h}:${String(m).padStart(2, "0")}:${ss}` : `${m}:${ss}`;
}

/** The live line: "recording · 1 234 datagrams · 38 KB of 256 KB · 2:31 of 5:00". */
export function statusLine(st: CaptureStatus): string {
  if (st.state === "idle") return "nothing recorded";
  const parts = [
    st.state === "recording" ? "recording" : `stopped${st.stop_reason && st.stop_reason !== "stopped" ? ` (${st.stop_reason})` : ""}`,
    `${group(st.records)} ${st.records === 1 ? "line" : "lines"}`,
    `${kb(st.bytes)} of ${kb(st.capacity)}`,
    st.length_s ? `${clock(st.elapsed_s)} of ${clock(st.length_s)}` : clock(st.elapsed_s),
  ];
  if (st.dropped) parts.push(st.keep === "latest" ? `${group(st.dropped)} oldest dropped` : `${group(st.dropped)} not recorded: buffer full`);
  if (st.left_out) parts.push(`${group(st.left_out)} position datagrams left out`);
  return parts.join(" · ");
}

