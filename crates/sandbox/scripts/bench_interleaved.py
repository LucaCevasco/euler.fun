#!/usr/bin/env python3
"""Runs `cargo bench -p physics-core --bench step` on REV and on the working
tree in alternating rounds and prints each bench's criterion estimate.

Usage: python3 crates/sandbox/scripts/bench_interleaved.py REV [--rounds N]
       [--codegen-units-1] [--out FILE]

REV is checked out in a temporary detached worktree, removed afterwards.
Its target directory starts as an APFS clone of this tree's, so shared
dependencies need no rebuild. --codegen-units-1 benches both sides with
CARGO_PROFILE_BENCH_CODEGEN_UNITS=1.
"""

import argparse
import json
import os
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
LINE = re.compile(r"^(\w+)\s+time:\s+\[([\d.]+) (\S+) ([\d.]+) (\S+) ([\d.]+) (\S+)\]", re.M)
SCALE = {"ns": 1e-6, "µs": 1e-3, "us": 1e-3, "ms": 1.0, "s": 1e3}


def bench(tree, target, env):
    print(f"+ cargo bench in {tree}", file=sys.stderr)
    out = subprocess.run(
        ["cargo", "bench", "-p", "physics-core", "--bench", "step"],
        cwd=tree, capture_output=True, text=True, check=True,
        env={**env, "CARGO_TARGET_DIR": str(target)},
    ).stdout
    found = {}
    for m in LINE.finditer(out):
        name, lo, lo_u, mid, mid_u, hi, hi_u = m.groups()
        found[name] = [float(lo) * SCALE[lo_u], float(mid) * SCALE[mid_u], float(hi) * SCALE[hi_u]]
    return found


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("rev")
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--codegen-units-1", action="store_true")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    env = dict(os.environ)
    if args.codegen_units_1:
        env["CARGO_PROFILE_BENCH_CODEGEN_UNITS"] = "1"
    work = Path(tempfile.mkdtemp(prefix="bench-"))
    tree = work / "tree"
    subprocess.run(["git", "-C", REPO, "worktree", "add", "--detach", tree, args.rev], check=True)
    base_target, head_target = work / "target", work / "head-target"
    try:
        for target in (base_target, head_target):
            subprocess.run(["cp", "-cR", REPO / "target", target], check=True)
        rounds = []
        for r in range(args.rounds):
            rounds.append({"round": r + 1, "base": bench(tree, base_target, env), "head": bench(REPO, head_target, env)})
    finally:
        subprocess.run(["git", "-C", REPO, "worktree", "remove", "--force", tree], check=True)
        subprocess.run(["git", "-C", REPO, "worktree", "prune"], check=True)
        shutil.rmtree(work, ignore_errors=True)

    names = sorted({n for r in rounds for side in ("base", "head") for n in r[side]})
    print(f"{'bench':<24} {'side':<5} " + " ".join(f"round {r['round']:<14}" for r in rounds) + " median ms")
    summary = {}
    for name in names:
        for side in ("base", "head"):
            runs = [r[side][name] for r in rounds if name in r[side]]
            if not runs:
                continue
            median = statistics.median(m for _, m, _ in runs)
            summary.setdefault(name, {})[side] = median
            cells = " ".join(f"{m:.4f} [{lo:.4f},{hi:.4f}]" for lo, m, hi in runs)
            print(f"{name:<24} {side:<5} {cells} {median:.4f}")
        if len(summary[name]) == 2:
            ratio = summary[name]["head"] / summary[name]["base"]
            print(f"{name:<24} head / base {ratio:.4f} ({100 * (ratio - 1):+.2f} %)")
    if args.out:
        args.out.write_text(json.dumps({"rev": args.rev, "codegen_units_1": args.codegen_units_1, "rounds": rounds}, indent=2))


if __name__ == "__main__":
    main()
