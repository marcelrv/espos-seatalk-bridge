// SPDX-FileCopyrightText: 2026 Marcel Verpaalen
// SPDX-License-Identifier: Apache-2.0
//
// The espOS UI (../espos/ui/src) with this firmware's pages registered on top,
// built the way espOS builds its own (docs/ui.md, "Pages from a firmware").
// No mock and no demo build: `npm run dev` proxies /api to ESPOS_API, a
// device, or to espOS's mock when that is running (cd ../espos/ui && npm run mock).
import { defineConfig } from "vite";
import preact from "@preact/preset-vite";

const target = process.env["ESPOS_API"] ?? "http://127.0.0.1:8484";

/* Same as espOS's vite.config.ts: the device serves no CORS headers, and
 * iOS's captive-portal webview blocks a `crossorigin` module script. */
function stripCrossorigin() {
  return {
    name: "espos-strip-crossorigin",
    enforce: "post" as const,
    transformIndexHtml(html: string) {
      return html.replace(/\s+crossorigin(=("|')[^"']*\2)?/g, "");
    },
  };
}

export default defineConfig({
  base: "/",
  plugins: [preact(), stripCrossorigin()],
  // espOS's sources live outside this project and have no node_modules of
  // their own: dedupe resolves their preact imports from this project.
  resolve: { dedupe: ["preact"] },
  build: {
    outDir: "dist",
    emptyOutDir: true,
    sourcemap: false,
    target: "es2020",
    cssCodeSplit: false,
  },
  server: {
    port: 5173,
    fs: { allow: [".."] },
    proxy: { "/api": { target, changeOrigin: true, ws: false } },
  },
  preview: {
    port: 4173,
    proxy: { "/api": { target, changeOrigin: true, ws: false } },
  },
});
