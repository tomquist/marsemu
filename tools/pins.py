#!/usr/bin/env python3
"""Which pins do shipped firmware images use for which signals?

Runs every distinct image below the given files and directories for a few emulated seconds
in strict mode, several at a time, and prints for each board the pins of each signal, with
the versions that use another one or none, and what strict mode found about the pins.
The tables in docs/internals.md and marsemu/wiring.py come from here:

    python tools/pins.py --seconds 5 --jobs 2 --out pins.jsonl <firmware directory> ...
    python tools/pins.py --table pins.jsonl

The image's directory names the board: ``VNSE3-0/BMS/115/x.bin``.
"""
import argparse
import hashlib
import json
import os
import re
import sys
import time
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))


def images(paths):
    """(board, version, path) of each distinct image."""
    seen = set()
    for top in paths:
        files = [top] if os.path.isfile(top) else sorted(
            os.path.join(d, f) for d, _, fs in os.walk(top) for f in fs if f.endswith(".bin"))
        for path in files:
            with open(path, "rb") as f:
                digest = hashlib.sha256(f.read()).digest()
            if digest in seen or "FC41D" in path:
                continue
            seen.add(digest)
            part = path.split(os.sep)
            kind = next((i for i, p in enumerate(part) if re.fullmatch(r"[A-Z0-9]{3,8}-\d+H?|JPLS-8H|[A-Z]{3}-0", p)), None)
            version = re.findall(r"V(\d+(?:\.\d+)?)|(\d{2,})", part[-1])
            if kind is None:
                yield part[-1].split("_V")[0], part[-1].split("_V")[-1][:-4], path
            elif part[kind + 1] in ("Control", "BMS", "Micro", "MPPT", "DCDC"):
                yield f"{part[kind]} {part[kind + 1]}", part[kind + 2], path
            else:
                yield f"{part[kind]} Control", part[kind + 1] if len(part) > kind + 2 else str(version), path


def run(job):
    board, version, path, seconds, limit = job
    from marsemu.emulator import Emulator
    t = time.time()
    r = {"board": board, "version": version}
    try:
        emu = Emulator(path, strict=True)
        r["profile"] = emu.profile.name
        emu.run(seconds=seconds, until=lambda: time.time() - t > limit)
        m = emu.machine
        r.update(seconds=round(emu.time, 2), resets=m.reset_count, fault=m.fault, used=m.pins.in_use(),
                 found=[{k: v[k] for k in ("kind", "text", "note", "count", "t")} for v in m.violations()
                        if v["kind"] == "pins" or not v["note"]])
    except Exception as e:                              # an image for a chip that marsemu lacks
        r["error"] = f"{type(e).__name__}: {e}"
    r["took"] = round(time.time() - t, 1)
    return r


def table(rows):
    """Board by board: signal, pin, and the versions that differ."""
    boards = {}
    for r in rows:
        if "used" in r:
            boards.setdefault(r["board"], []).append(r)
    for board, rs in sorted(boards.items()):
        print(f"\n{board}: {len(rs)} images ({', '.join(sorted({r['profile'] for r in rs}))})")
        signals = sorted({s for r in rs for s in r["used"]})
        for s in signals:
            where = {}
            for r in rs:
                where.setdefault(" ".join(r["used"].get(s, ["-"])), []).append(r["version"])
            most = max((w for w in where if w != "-"), key=lambda w: len(where[w]))
            rest = "; ".join(f"{w}: {', '.join(v)}" if len(v) < 12 else f"{w}: {len(v)} images"
                             for w, v in sorted(where.items()) if w != most)
            print(f"  {s:16} {most}" + (f"   ({rest})" if rest else ""))
        found = {}
        for r in rs:
            for f in r["found"]:
                found.setdefault(("note: " if f["note"] else "VIOLATION: ") + f["text"], []).append(r["version"])
        for text, v in sorted(found.items()):
            print(f"  {text}\n      {len(v)} images: {', '.join(v[:12])}")
    for r in rows:
        if "error" in r:
            print(f"{r['board']} {r['version']}: {r['error']}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="+", help="images and directories, or with --table files written by --out")
    ap.add_argument("--seconds", type=float, default=5)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--limit", type=float, default=120, help="give an image up after this many real seconds")
    ap.add_argument("--out", help="write one JSON line for each image here")
    ap.add_argument("--table", action="store_true")
    a = ap.parse_args()
    if a.table:
        table([json.loads(line) for p in a.paths for line in open(p)])
        return
    rows = []
    with ProcessPoolExecutor(a.jobs) as pool:
        out = open(a.out, "w") if a.out else None
        for r in pool.map(run, [(*i, a.seconds, a.limit) for i in images(a.paths)]):
            rows.append(r)
            if out:
                print(json.dumps(r), file=out, flush=True)
    table(rows)


if __name__ == "__main__":
    main()
