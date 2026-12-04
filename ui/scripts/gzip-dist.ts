// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
// dist/ -> dist-gz/: every file gzipped (level 9) as <name>.gz, nothing else,
// as espOS's own scripts/gzip-dist.ts does. The root CMakeLists.txt names
// dist-gz/ as ESPOS_HTTPD_UI_DIR, so espos_httpd embeds it in the app image.
// node:zlib writes no file name and a zero mtime into the gzip header, so the
// output depends on the input only and CI can compare it with the committed one.
// zlib does write the build machine's OS into header byte 9 (0x0a on Windows,
// 0x03 on Linux and macOS), so that byte is set to 0x03 (Unix) on every platform.
import { promises as fs } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { gzipSync } from "node:zlib";

// fileURLToPath, not .pathname: a checkout path with a space or other
// escaped character would otherwise name a directory that does not exist.
const src = fileURLToPath(new URL("../dist/", import.meta.url));
const dst = fileURLToPath(new URL("../dist-gz/", import.meta.url));

async function walk(dir: string): Promise<string[]> {
  const out: string[] = [];
  for (const e of await fs.readdir(dir, { withFileTypes: true })) {
    const p = path.join(dir, e.name);
    if (e.isDirectory()) out.push(...(await walk(p)));
    else out.push(p);
  }
  return out.sort();
}

await fs.rm(dst, { recursive: true, force: true });
let plain = 0, packed = 0;
for (const file of await walk(src)) {
  const rel = path.relative(src, file);
  const data = await fs.readFile(file);
  const gz = gzipSync(data, { level: 9 });
  gz[9] = 0x03; // gzip header OS field (RFC 1952): Unix
  const target = path.join(dst, rel + ".gz");
  await fs.mkdir(path.dirname(target), { recursive: true });
  await fs.writeFile(target, gz);
  plain += data.length; packed += gz.length;
  console.log(`${rel}  ${data.length} → ${gz.length}`);
}
console.log(`total ${plain} → ${packed} bytes gzipped`);
