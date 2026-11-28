#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Marcel Verpaalen
# SPDX-License-Identifier: Apache-2.0
"""Write the espOS update manifest (docs/ota.md, schema 1) for this firmware.

A device with ota.manifest_url pointing at the result checks for updates on
its own, with no Signal K plugin involved. The release workflow runs this
after every release and publishes the output to the ota-manifest branch.

Input is the GitHub releases list on stdin or as a file: one JSON array, or
the array of pages `gh api --paginate --slurp repos/OWNER/REPO/releases`
gives. Per target, the manifest offers:

  - the newest stable release with that target's OTA image, as "stable";
  - the newest release of either kind with it, as "beta".

A release still being built has no images attached yet, so the previous one
stays on offer until it does. Images are linked on the release-assets branch,
where espOS's release workflow mirrors them before attaching them to the
release; with --mirrored, an image that branch no longer holds (espOS prunes
older releases there) is never offered.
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


def ota_images(release: dict, *, repo: str, name: str, branch: str) -> dict[str, dict]:
    """The release's OTA images by target, as manifest builds (no channel)."""
    tag = release["tag_name"]
    ota_re = re.compile(
        rf"^{re.escape(name)}-(?P<target>esp32[a-z0-9]*)-{re.escape(tag)}-ota\.bin$")
    images = {}
    for asset in release.get("assets", []):
        m = ota_re.match(asset["name"])
        if not m:
            continue
        build = {
            "version": tag[1:],
            "target": m["target"],
            "url": f"https://raw.githubusercontent.com/{repo}/{branch}/{tag}/{asset['name']}",
            "size": asset["size"],
        }
        digest = asset.get("digest") or ""
        if digest.startswith("sha256:"):
            build["sha256"] = digest.removeprefix("sha256:")
        if release.get("published_at"):
            build["date"] = release["published_at"][:10]
        images[m["target"]] = build
    return images


def make_manifest(releases: list[dict], *, repo: str, name: str, app: str,
                  branch: str, mirrored: set[str] | None = None) -> dict:
    """`mirrored`: the paths on the mirror branch (<tag>/<file>). When given,
    only images there are offered: espOS prunes older releases from the
    mirror while their images stay attached to the release, and a link to a
    pruned file would be an update no device can download."""
    published = [r for r in releases
                 if not r.get("draft") and version_key(r.get("tag_name", ""))]
    published.sort(key=lambda r: version_key(r["tag_name"]), reverse=True)

    # Per channel and target, the newest release that has that target's image
    # attached. A release still being built has none yet, so the one before it
    # stays on offer instead of the channel going empty. espOS matches a
    # build's channel exactly, so "beta" offers the newest of either kind and
    # a beta device is never left behind the stable channel.
    channels = {
        "stable": [r for r in published if not r.get("prerelease")],
        "beta": published,
    }
    builds = []
    for channel, candidates in channels.items():
        picked: dict[str, dict] = {}
        for release in candidates:
            for target, build in ota_images(release, repo=repo, name=name,
                                            branch=branch).items():
                path = build["url"].split(f"/{branch}/", 1)[1]
                if mirrored is not None and path not in mirrored:
                    continue
                picked.setdefault(target, {**build, "channel": channel})
        builds += [picked[t] for t in sorted(picked)]
    return {"schema": 1, "app": app, "builds": builds}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--repo", required=True, help="owner/repo")
    ap.add_argument("--name", required=True, help="asset name prefix, e.g. seatalk-bridge")
    ap.add_argument("--app", required=True, help="CMake project() name the device reports")
    ap.add_argument("--branch", default="release-assets", help="branch the images are mirrored to")
    ap.add_argument("--mirrored", metavar="FILE",
                    help="paths on the mirror branch, one per line; only those images are offered")
    ap.add_argument("releases", nargs="?", help="releases JSON file (default: stdin)")
    args = ap.parse_args()

    if args.releases:
        with open(args.releases, encoding="utf-8") as f:
            releases = json.load(f)
    else:
        releases = json.load(sys.stdin)
    # `gh api --paginate --slurp` wraps each page in its own array.
    if releases and all(isinstance(page, list) for page in releases):
        releases = [r for page in releases for r in page]

    mirrored = None
    if args.mirrored:
        with open(args.mirrored, encoding="utf-8") as f:
            mirrored = {line.strip() for line in f if line.strip()}

    manifest = make_manifest(releases, repo=args.repo, name=args.name,
                             app=args.app, branch=args.branch, mirrored=mirrored)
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
