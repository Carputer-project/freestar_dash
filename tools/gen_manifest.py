#!/usr/bin/env python3
"""Generate ota/manifest.json for the dash updater.

The dash fetches this file over HTTPS, compares each image's ``version`` with
the version it is running, then downloads the ones it needs and verifies size +
SHA-256 before a single byte is written to flash.

Usage
-----
    python3 tools/gen_manifest.py --tag v0.3.0 \
        --dash   build/esp32_ms_dash.bin \
        --iobox  ../freestar_dash_iobox/.pio/build/esp32dev/firmware.bin \
        --pdb    ../freestar_pdb/.pio/build/esp32dev/firmware.bin \
        --bridge ../freestar_ecu_bridge/.pio/build/esp32dev/firmware.bin

Attach the same ``.bin`` files to the GitHub Release named by ``--tag``, with
these asset names:

    freestar_dash.bin
    freestar_dash_iobox.bin
    freestar_pdb.bin
    freestar_ecu_bridge.bin

An image you leave out is simply absent from the manifest: the dash reports it
as "not in this release" instead of downloading something stale.
"""

import argparse
import hashlib
import json
import os
import sys

REPO = "Carputer-project/freestar_dash"

# manifest key -> (release asset name, default version source)
IMAGES = {
    "dash":   "freestar_dash.bin",
    "iobox":  "freestar_dash_iobox.bin",
    "pdb":    "freestar_pdb.bin",
    "bridge": "freestar_ecu_bridge.bin",
}


def digest(path):
    h = hashlib.sha256()
    size = 0
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
            size += len(chunk)
    return size, h.hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tag", required=True, help="release tag, e.g. v0.3.0")
    ap.add_argument("--out", default="ota/manifest.json")
    ap.add_argument("--repo", default=REPO,
                    help=f"GitHub repo that hosts the release (default {REPO})")
    for key in IMAGES:
        ap.add_argument(f"--{key}", metavar="BIN", help=f"path to the {key} image")
        ap.add_argument(f"--{key}-version", help=f"version string for the {key} image")
    args = ap.parse_args()

    default_ver = args.tag[1:] if args.tag.startswith("v") else args.tag
    images = {}

    for key, asset in IMAGES.items():
        path = getattr(args, key)
        if not path:
            continue
        if not os.path.isfile(path):
            sys.exit(f"no such file: {path}")

        size, sha = digest(path)
        if size < 64 * 1024:
            sys.exit(f"{path}: {size} bytes - too small to be an app image")

        images[key] = {
            "version": getattr(args, f"{key}_version") or default_ver,
            "size": size,
            "sha256": sha,
            "url": f"https://github.com/{args.repo}/releases/download/"
                   f"{args.tag}/{asset}",
        }
        print(f"{key:7} {size:>9} B  {sha[:16]}...  {path}")

    if not images:
        sys.exit("no images given - the manifest would be empty")

    doc = {"tag": args.tag, "images": images}
    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    with open(args.out, "w") as f:
        json.dump(doc, f, indent=2)
        f.write("\n")
    print(f"\nwrote {args.out}")


if __name__ == "__main__":
    main()
