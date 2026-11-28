#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Marcel Verpaalen
# SPDX-License-Identifier: Apache-2.0
"""Write the espOS update manifest (docs/ota.md, schema 1) for this firmware.

A device with ota.manifest_url pointing at the result checks for updates on
its own, with no Signal K plugin involved. The release workflow runs this
after every release and publishes the output to the ota-manifest branch.

Input is the GitHub releases list (`gh api repos/OWNER/REPO/releases`) on
stdin or as a file. The manifest offers:

  - the newest stable release, as channel "stable";
  - the newest release of either kind, as channel "beta".

Images are linked on the release-assets branch, where espOS's release workflow
mirrors them and keeps the newest stable releases and the prereleases newer
than them, so both picks are always there. Only releases whose OTA image for
a target is attached are listed for that target; a release still being built
simply has no builds yet.
"""

from __future__ import annotations

import argparse
import json
import re
import sys

TAG_RE = re.compile(r"^v(\d+)\.(\d+)\.(\d+)$")


def version_key(tag: str) -> tuple[int, int, int] | None:
    m = TAG_RE.match(tag)
    return tuple(int(g) for g in m.groups()) if m else None


def builds_for(release: dict, channel: str, *, repo: str, name: str,
               branch: str) -> list[dict]:
    tag = release["tag_name"]
    version = tag[1:]
    ota_re = re.compile(
        rf"^{re.escape(name)}-(?P<target>esp32[a-z0-9]*)-{re.escape(tag)}-ota\.bin$")
    builds = []
    for asset in release.get("assets", []):
        m = ota_re.match(asset["name"])
        if not m:
            continue
        build = {
            "version": version,
            "target": m["target"],
            "channel": channel,
            "url": f"https://raw.githubusercontent.com/{repo}/{branch}/{tag}/{asset['name']}",
            "size": asset["size"],
        }
        digest = asset.get("digest") or ""
        if digest.startswith("sha256:"):
            build["sha256"] = digest.removeprefix("sha256:")
        if release.get("published_at"):
            build["date"] = release["published_at"][:10]
        builds.append(build)
    return sorted(builds, key=lambda b: b["target"])


def make_manifest(releases: list[dict], *, repo: str, name: str, app: str,
                  branch: str) -> dict:
    published = [r for r in releases
                 if not r.get("draft") and version_key(r.get("tag_name", ""))]
    stable = [r for r in published if not r.get("prerelease")]
    pre = [r for r in published if r.get("prerelease")]
    newest_stable = max(stable, key=lambda r: version_key(r["tag_name"]), default=None)
    newest_pre = max(pre, key=lambda r: version_key(r["tag_name"]), default=None)

    # espOS matches a build's channel exactly, so a beta device sees only
    # "beta" builds: offer it whichever is newest, prerelease or stable, so it
    # is never left behind the stable channel.
    newest_any = max(filter(None, (newest_stable, newest_pre)),
                     key=lambda r: version_key(r["tag_name"]), default=None)

    builds = []
    if newest_stable:
        builds += builds_for(newest_stable, "stable", repo=repo, name=name, branch=branch)
    if newest_any:
        builds += builds_for(newest_any, "beta", repo=repo, name=name, branch=branch)
    return {"schema": 1, "app": app, "builds": builds}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--repo", required=True, help="owner/repo")
    ap.add_argument("--name", required=True, help="asset name prefix, e.g. seatalk-bridge")
    ap.add_argument("--app", required=True, help="CMake project() name the device reports")
    ap.add_argument("--branch", default="release-assets", help="branch the images are mirrored to")
    ap.add_argument("releases", nargs="?", help="releases JSON file (default: stdin)")
    args = ap.parse_args()

    if args.releases:
        with open(args.releases, encoding="utf-8") as f:
            releases = json.load(f)
    else:
        releases = json.load(sys.stdin)

    manifest = make_manifest(releases, repo=args.repo, name=args.name,
                             app=args.app, branch=args.branch)
    if not manifest["builds"]:
        print("no released OTA images found", file=sys.stderr)
        return 1
    text = json.dumps(manifest, indent=2) + "\n"
    # espOS refuses a manifest over CONFIG_ESPOS_OTA_MANIFEST_MAX (16 KiB).
    if len(text.encode()) > 16384:
        print(f"manifest is {len(text.encode())} bytes, over espOS's 16 KiB limit",
              file=sys.stderr)
        return 1
    sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
