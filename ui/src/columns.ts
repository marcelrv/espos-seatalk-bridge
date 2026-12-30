// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
//
// Pure logic of the datagram table's columns (#93): which per-type settings
// get a column of their own, and which belong to one type only and are shown
// in that type's row. No setting is listed by name: the schema decides.

/** A config group that is one datagram type: "52 sog", "9C heading_rudder". */
export const TYPE_GROUP = /^([0-9A-Fa-f]{2})\s+(\S.*)$/;

/** The parts of a config schema property this module reads. */
export interface ColumnProp { title?: string; "x-espos-group"?: string }

export interface Column { prefix: string; title: string }

/** Mode and send period: columns however few types have them. */
const ALWAYS: ReadonlySet<string> = new Set(["m", "p"]);

/**
 * A setting is in a column when its key is "<prefix>_<hex of its type>" and
 * that prefix is used by more than one type (or is "m" or "p"). Every other
 * setting of a type group is that type's own, and is not in `colOf`.
 */
export function typeColumns(props: Record<string, ColumnProp> | undefined) {
  const found: { key: string; prefix: string; hex: string; title: string }[] = [];
  const types = new Map<string, Set<string>>();
  for (const [key, p] of Object.entries(props ?? {})) {
    const g = TYPE_GROUP.exec(p["x-espos-group"] ?? "");
    if (!g) continue;
    const hex = g[1]!.toLowerCase();
    const i = key.lastIndexOf("_");
    if (i < 1 || key.slice(i + 1).toLowerCase() !== hex) continue;
    const prefix = key.slice(0, i);
    found.push({ key, prefix, hex, title: p.title ?? prefix });
    types.set(prefix, (types.get(prefix) ?? new Set()).add(hex));
  }
  const cols: Column[] = [];
  /** key -> prefix of the column that shows it */
  const colOf = new Map<string, string>();
  for (const f of found) {
    if (!ALWAYS.has(f.prefix) && types.get(f.prefix)!.size < 2) continue;
    colOf.set(f.key, f.prefix);
    if (!cols.some((c) => c.prefix === f.prefix)) cols.push({ prefix: f.prefix, title: f.title });
  }
  return { cols, colOf };
}
