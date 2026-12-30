// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic of the mass update in the datagram table (#62): which settings
// are the per-type modes, what mix they are in now, and the one PUT body that
// puts the selected types (or all of them) into one mode or back to defaults.
//
// Nothing is hard-coded about the types: a mode setting is a key "m_<hex>"
// in a config group named "<hex> <name>", with the allowed modes in its enum,
// so a datagram type added to the firmware is covered without a change here.

import { TYPE_GROUP } from "./columns.ts";

/** The parts of a config schema property this module reads. */
export interface ModeProp { enum?: string[]; default?: unknown; description?: string; "x-espos-group"?: string }

export interface ModeKey {
  key: string;
  /** the config group, "52 sog" */
  group: string;
  /** allowed modes, in schema order */
  allowed: string[];
  def: unknown;
  /** the schema's description: why a type is off by default, for one */
  description?: string;
}

/** The modes the mass update offers, in the order its list shows them. */
export const MODES = ["off", "to_sk", "to_bus", "both", "auto"] as const;
export type Mode = (typeof MODES)[number];

/** Modes that put the bridge on the bus for every type at once: confirm first. */
export const RISKY: ReadonlySet<string> = new Set(["to_bus", "both"]);

/** Each mode in plain words, for the mass update's list. */
export const MODE_TEXT: Record<Mode, string> = {
  off: "off: neither receive nor send",
  to_sk: "to_sk: receive only, bus to Signal K",
  to_bus: "to_bus: send only, Signal K to bus",
  both: "both: receive and send",
  auto: "auto: receive; send while no other device does",
};

/**
 * When a type cannot do the chosen mode, the closest one it can, in order.
 * A decode-only type has no to_bus/both: it gets to_sk, so it still reports
 * what it hears; it is never switched off because of a send mode it lacks.
 */
const FALLBACK: Record<string, string[]> = {
  off: ["off"],
  to_sk: ["to_sk", "auto", "off"],
  auto: ["auto", "to_sk", "off"],
  to_bus: ["to_bus", "both", "to_sk", "off"],
  both: ["both", "to_bus", "to_sk", "off"],
};

const MODE_KEY = /^m_[0-9A-Fa-f]{2}$/;
const PERIOD_KEY = /^p_[0-9A-Fa-f]{2}$/;

/** The per-type mode settings of a namespace's schema, in schema order. */
export function modeKeys(props: Record<string, ModeProp> | undefined): ModeKey[] {
  const out: ModeKey[] = [];
  for (const [key, p] of Object.entries(props ?? {})) {
    const group = p["x-espos-group"] ?? "";
    if (!MODE_KEY.test(key) || !TYPE_GROUP.test(group) || !p.enum?.length) continue;
    out.push({ key, group, allowed: [...p.enum], def: p.default, ...(p.description ? { description: p.description } : {}) });
  }
  return out;
}

/** The closest mode a type allows to `want`, or undefined when it allows none of them. */
export function closestMode(allowed: readonly string[], want: string): string | undefined {
  for (const m of FALLBACK[want] ?? [want]) if (allowed.includes(m)) return m;
  return undefined;
}

export interface ModeMix {
  /** mode -> number of types in it, most common first */
  counts: [string, number][];
  /** every type is in the same mode */
  uniform: boolean;
  /** "32 auto · 3 off" */
  text: string;
}

/** The current mix of modes; a type with no value counts as its default. */
export function modeMix(keys: ModeKey[], values: Record<string, unknown> | undefined): ModeMix {
  const n = new Map<string, number>();
  for (const k of keys) {
    const v = values?.[k.key] ?? k.def;
    const m = typeof v === "string" ? v : "unknown";
    n.set(m, (n.get(m) ?? 0) + 1);
  }
  const counts = [...n.entries()].sort((a, b) => b[1] - a[1] || a[0].localeCompare(b[0]));
  return { counts, uniform: counts.length <= 1, text: counts.map(([m, c]) => `${c} ${m}`).join(" · ") };
}

export interface ModePlan {
  /** the namespace's part of the PUT /api/v1/config body */
  body: Record<string, string>;
  /** types that got another mode than asked: key -> the mode they got */
  adjusted: Map<string, string>;
  /** types that allow nothing close: left as they are */
  skipped: string[];
  /** the outcome in plain words */
  text: string;
}

const plural = (n: number, one: string, many = `${one}s`) => `${n} ${n === 1 ? one : many}`;

/** Every type into mode `want`, or the closest mode it allows. */
export function planModes(keys: ModeKey[], want: string): ModePlan {
  const body: Record<string, string> = {};
  const adjusted = new Map<string, string>();
  const skipped: string[] = [];
  for (const k of keys) {
    const m = closestMode(k.allowed, want);
    if (m === undefined) { skipped.push(k.key); continue; }
    body[k.key] = m;
    if (m !== want) adjusted.set(k.key, m);
  }
  const set = Object.keys(body).length;
  let text = `${plural(set, "type")} set to ${want}`;
  const byMode = new Map<string, number>();
  for (const m of adjusted.values()) byMode.set(m, (byMode.get(m) ?? 0) + 1);
  const parts = [...byMode.entries()].map(([m, c]) =>
    `${plural(c, "type")} can't do ${want} (${RISKY.has(want) ? "decode only" : "not allowed"}): set to ${m}`);
  if (parts.length) text = `${plural(set - adjusted.size, "type")} set to ${want}; ${parts.join("; ")}`;
  if (skipped.length) text += `; ${plural(skipped.length, "type")} left unchanged (no mode close to ${want}): ${skipped.join(", ")}`;
  return { body, adjusted, skipped, text: `${text}.` };
}

/**
 * Types that are off by default and that `body` would switch on from off.
 * A type ships off for a reason its description gives (9E and A2 can make a
 * chart plotter advance its route), so a mass update must not turn it on
 * without saying so.
 */
export function offByDefault(keys: ModeKey[], body: Record<string, string>, values: Record<string, unknown> | undefined): ModeKey[] {
  return keys.filter((k) => {
    const to = body[k.key];
    const now = values?.[k.key] ?? k.def;
    return k.def === "off" && now === "off" && to !== undefined && to !== "off";
  });
}

/**
 * The mode and send period of the types in `groups` (all types when not
 * given) back to their defaults: null resets a key (GET /config/schema's
 * description), so the device's own defaults apply, not a copy of them
 * taken by this page.
 */
export function resetBody(props: Record<string, ModeProp> | undefined, groups?: ReadonlySet<string>): Record<string, null> {
  const body: Record<string, null> = {};
  for (const [key, p] of Object.entries(props ?? {})) {
    const g = p["x-espos-group"] ?? "";
    if (!TYPE_GROUP.test(g) || (groups && !groups.has(g))) continue;
    if (MODE_KEY.test(key) || PERIOD_KEY.test(key)) body[key] = null;
  }
  return body;
}
