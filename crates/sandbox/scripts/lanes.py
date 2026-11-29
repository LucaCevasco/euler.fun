#!/usr/bin/env python3
"""Runs the ten E2 live lanes through the release sandbox and checks each
predicate from docs/PLAN.md.

Usage: python3 crates/sandbox/scripts/lanes.py [--out DIR] [--e1 REV]

Artifacts land in DIR/<slug>, /tmp/swarm-e2/worker-1 by default. Lane 1
steps the falling spheres preset headless on the physics-core of REV, the
E1 head by default, in a temporary detached worktree that is removed
afterwards. The summary is printed and written to DIR/summary.json.
"""

import argparse
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
SCRIPTS = REPO / "crates/sandbox/scripts"
SANDBOX = REPO / "target/release/sandbox"
PNGDIFF = REPO / "target/release/examples/pngdiff"
PHYSICS_KEYS = (
    "tick",
    "time",
    "kinetic_energy",
    "potential_energy",
    "total_energy",
    "linear_momentum",
    "angular_momentum",
)
# falling_spheres: 49 unit-mass spheres of radius 0.25 under g = 9.81.
SPHERES, RADIUS, RESTING_POTENTIAL = 49, 0.25, 49 * 1.0 * 9.81 * 0.25

E1_RUNNER = """\
#[path = "falling_spheres_scene.rs"]
#[allow(dead_code)]
mod falling_spheres;

use std::io::{BufWriter, Write};

fn main() -> std::io::Result<()> {
    let ticks: u64 = std::env::args().nth(1).map_or(1200, |n| n.parse().unwrap());
    let mut world = falling_spheres::build();
    let mut out = BufWriter::new(std::io::stdout().lock());
    for _ in 0..ticks {
        world.step();
        serde_json::to_writer(&mut out, &world.telemetry())?;
        writeln!(out)?;
    }
    out.flush()
}
"""


def run(cmd, **kwargs):
    print("+", " ".join(str(c) for c in cmd), file=sys.stderr)
    return subprocess.run(cmd, check=True, text=True, **kwargs)


def lines(path):
    """JSON lines with float literals kept as strings, so comparisons are
    byte for byte rather than through a float round trip."""
    with open(path) as f:
        return [json.loads(line, parse_float=str) for line in f if line.strip()]


def ticks_of(path):
    return [l for l in lines(path) if "kinetic_energy" in l]


def frames_of(path):
    return [l for l in lines(path) if "frame_time_ms" in l]


def physics(line):
    return {k: line[k] for k in PHYSICS_KEYS}


def pngdiff(*paths):
    return float(run([PNGDIFF, *paths], capture_output=True).stdout)


def percentile(values, q):
    values = sorted(values)
    return values[round((len(values) - 1) * q)]


def by_frame(frames):
    return {f["frame"]: f for f in frames}


def same_physics_as(reference_ticks, ticks):
    """Ticks are deterministic whatever the frame pacing, so a lane's tick n
    must match the regression run's tick n."""
    reference = {t["tick"]: physics(t) for t in reference_ticks}
    common = [t for t in ticks if t["tick"] in reference]
    mismatched = [t["tick"] for t in common if physics(t) != reference[t["tick"]]]
    return len(common), mismatched


def e1_headless(rev, out, ticks):
    work = Path(tempfile.mkdtemp(prefix="e2-lane1-"))
    tree = work / "tree"
    run(["git", "-C", REPO, "worktree", "add", "--detach", tree, rev])
    try:
        examples = tree / "crates/physics-core/examples"
        shutil.copy(REPO / "crates/presets/src/falling_spheres.rs", examples / "falling_spheres_scene.rs")
        (examples / "e2_falling_spheres.rs").write_text(E1_RUNNER)
        with open(out, "w") as f:
            run(
                ["cargo", "run", "--quiet", "--release", "-p", "physics-core", "--example", "e2_falling_spheres", "--", str(ticks)],
                cwd=tree,
                stdout=f,
                env={**os.environ, "CARGO_TARGET_DIR": str(work / "target")},
            )
    finally:
        run(["git", "-C", REPO, "worktree", "remove", "--force", tree])
        run(["git", "-C", REPO, "worktree", "prune"])
        shutil.rmtree(work, ignore_errors=True)


COVERED = {}


def sandbox(out, slug, preset="falling-spheres", telemetry="telemetry.json"):
    lane = out / slug
    shutil.rmtree(lane, ignore_errors=True)
    lane.mkdir(parents=True)
    result = run(
        [SANDBOX, "--preset", preset, "--script", SCRIPTS / f"{slug}.ron", "--capture", lane, "--telemetry", lane / telemetry],
        capture_output=True,
    )
    (lane / "stdout.txt").write_text(result.stdout)
    # Frame 0 runs before the window is on screen.
    COVERED[slug] = sum(1 for f in frames_of(lane / telemetry) if f["frame"] > 0 and not f["presented"])
    return lane, lane / telemetry


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default="/tmp/swarm-e2/worker-1", type=Path)
    parser.add_argument("--e1", default="e1-solver")
    args = parser.parse_args()
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    run(["cargo", "build", "--release", "-p", "sandbox", "--bins", "--example", "pngdiff"], cwd=REPO)
    results = []

    def record(lane, name, passed, measured, bound, artifacts):
        """A lane whose window was covered for a frame paced its frames
        without vsync, so it fails and must be rerun."""
        covered = COVERED[name]
        if covered:
            measured += f"; window covered for {covered} frames"
        results.append(dict(lane=lane, name=name, passed=bool(passed) and not covered, measured=measured, bound=bound, artifacts=[str(a) for a in artifacts]))

    lane, regression = sandbox(out, "regression", telemetry="regression.json")
    e1 = lane / "e1-headless.json"
    e1_headless(args.e1, e1, 1200)
    sandbox_ticks, headless = ticks_of(regression), ticks_of(e1)
    n = len(sandbox_ticks)
    contiguous = [t["tick"] for t in sandbox_ticks] == list(range(1, n + 1))
    mismatched = [i + 1 for i in range(min(n, len(headless))) if physics(sandbox_ticks[i]) != physics(headless[i])]
    record(1, "regression", contiguous and n >= 500 and n <= len(headless) and not mismatched,
           f"{n} ticks compared, {len(mismatched)} differ", "byte-identical physics over >= 500 ticks", [regression, e1])

    lane, telemetry = sandbox(out, "boot")
    snapshot = json.loads((lane / "boot.snapshot.json").read_text())
    spheres = [b for b in snapshot["bodies"] if "Sphere" in b["collider"]]
    height = max(abs(b["position"][1] - RADIUS) for b in spheres)
    speed = max(sum(v * v for v in b["linear_velocity"]) ** 0.5 for b in spheres)
    last = ticks_of(telemetry)[-1]
    colors = int(pngdiff(lane / "boot.png"))
    potential_error = abs(float(last["potential_energy"]) - RESTING_POTENTIAL) / RESTING_POTENTIAL
    record(2, "boot", colors > 1000 and len(spheres) == SPHERES and height < 1e-3 and speed < 1e-3 and potential_error < 1e-3,
           f"{colors} colors; {len(spheres)} spheres, max |y - r| {height:.2e} m, max speed {speed:.2e} m/s; "
           f"tick {last['tick']} KE {last['kinetic_energy']} J, PE off resting by {potential_error:.2e}",
           "frame not uniform, every sphere on the floor at rest", [lane / "boot.png", lane / "boot.snapshot.json", telemetry])

    lane, telemetry = sandbox(out, "pause")
    frames = by_frame(frames_of(telemetry))
    held = {frames[f]["tick"] for f in range(60, 120)} | {frames[59]["tick"]}
    stepped = sum(frames[f]["ticks"] for f in range(60, 120))
    resumed = frames[179]["tick"] - frames[120]["tick"]
    record(3, "pause", len(held) == 1 and stepped == 0 and resumed > 0,
           f"tick {frames[59]['tick']} held over frames 60-119, {stepped} ticks while paused, {resumed} ticks after resume",
           "tick count unchanged for 60 paused frames", [lane / "pause.png", telemetry])

    lane, telemetry = sandbox(out, "step")
    frames = by_frame(frames_of(telemetry))
    rise = frames[120]["tick"] - frames[59]["tick"]
    record(4, "step", rise == 3 and all(frames[f]["ticks"] == 1 for f in (80, 90, 100)),
           f"tick {frames[59]['tick']} -> {frames[120]['tick']}, +{rise}", "exactly +3", [lane / "step.png", telemetry])

    lane, telemetry = sandbox(out, "reset")
    initial, after = (lane / "initial.snapshot.json").read_bytes(), (lane / "reset.snapshot.json").read_bytes()
    ran = max(f["tick"] for f in frames_of(telemetry))
    record(5, "reset", initial == after and ran > 100,
           f"{len(after)} snapshot bytes {'identical' if initial == after else 'differ'} after running to tick {ran}",
           "state after reset equals initial byte for byte", [lane / "reset.png", lane / "initial.snapshot.json", lane / "reset.snapshot.json", telemetry])

    lane, telemetry = sandbox(out, "gravity-zero")
    ticks = ticks_of(telemetry)
    py = lambda t: t["linear_momentum"][1]
    after = [(a, b) for a, b in zip(ticks, ticks[1:]) if b["frame"] >= 12 and b["pairs"] == 0]
    before = [(a, b) for a, b in zip(ticks, ticks[1:]) if b["frame"] < 12 and b["pairs"] == 0]
    changed = [b["tick"] for a, b in after if py(a) != py(b)]
    accelerating = all(py(a) != py(b) for a, b in before)
    start = json.loads((lane / "gravity-zero-start.snapshot.json").read_text())["bodies"]
    later = json.loads((lane / "gravity-zero.snapshot.json").read_text())["bodies"]
    airborne = [i for i, b in enumerate(later) if "Sphere" in b["collider"] and b["position"][1] > RADIUS + 0.05]
    kept = [i for i in airborne if start[i]["linear_velocity"] == later[i]["linear_velocity"]]
    record(6, "gravity-zero", after and not changed and accelerating and before and len(kept) == len(airborne) > 0,
           f"vertical momentum constant over all {len(after)} contact-free ticks after the change ({len(before)} before it all accelerated); "
           f"{len(kept)} of {len(airborne)} airborne spheres kept their exact velocity from frame 13 to 20",
           "vertical velocity constant after the change", [lane / "gravity-zero.png", telemetry])

    lane, telemetry = sandbox(out, "time-scale")
    frames = by_frame(frames_of(telemetry))
    a, b = frames[20], frames[1200]
    timestep = 1.0 / 120.0
    ratio = (b["tick"] - a["tick"]) * timestep / (float(b["wall_time"]) - float(a["wall_time"]))
    record(7, "time-scale", abs(ratio / 0.25 - 1) < 0.02,
           f"{ratio:.4f} sim s per wall s over frames 20-1200 ({100 * (ratio / 0.25 - 1):+.2f} %)", "0.25 within 2 %",
           [lane / "time-scale.png", telemetry])

    reference = ticks_of(regression)
    lane, telemetry = sandbox(out, "debug-draw")
    fraction = pngdiff(lane / "debug-off.png", lane / "debug-on.png")
    same_state = (lane / "debug-off.snapshot.json").read_bytes() == (lane / "debug-on.snapshot.json").read_bytes()
    common, mismatched = same_physics_as(reference, ticks_of(telemetry))
    record(8, "debug-draw", fraction > 0.01 and same_state and common >= 200 and not mismatched,
           f"{100 * fraction:.2f} % of pixels differ; {common} ticks match the regression run, {len(mismatched)} differ",
           "> 1 % of pixels differ, physics identical", [lane / "debug-off.png", lane / "debug-on.png", telemetry])

    lane, telemetry = sandbox(out, "orbit")
    fraction = pngdiff(out / "boot/boot.png", lane / "orbit.png")
    common, mismatched = same_physics_as(reference, ticks_of(telemetry))
    record(9, "orbit", fraction > 0.01 and common >= 200 and not mismatched,
           f"{100 * fraction:.2f} % of pixels differ from boot.png; {common} ticks match the regression run, {len(mismatched)} differ",
           "frame differs from boot.png, physics identical", [lane / "orbit.png", telemetry])

    lane, telemetry = sandbox(out, "crowd", preset="crowd")
    frames = frames_of(telemetry)
    interval = [float(f["frame_time_ms"]) for f in frames]
    work = [float(f["work_ms"]) for f in frames]
    tick_us = [float(t["tick_time_us"]) for t in ticks_of(telemetry)]
    captured = [f for f in frames if f["captures"]]
    p95 = percentile(interval, 0.95)
    record(10, "crowd", p95 < 16.7,
           f"frame interval p50 {percentile(interval, 0.5):.2f} ms p95 {p95:.2f} ms max {max(interval):.2f} ms over {len(frames)} frames; "
           f"work p50 {percentile(work, 0.5):.2f} ms p95 {percentile(work, 0.95):.2f} ms; "
           f"tick mean {sum(tick_us) / len(tick_us) / 1000:.3f} ms p95 {percentile(tick_us, 0.95) / 1000:.3f} ms; "
           f"capture frame work {', '.join(f'{float(f['work_ms']):.1f}' for f in captured)} ms",
           "p95 frame time < 16.7 ms", [lane / "crowd.png", telemetry])

    width = max(len(r["name"]) for r in results)
    for r in results:
        print(f"{'PASS' if r['passed'] else 'FAIL'}  {r['lane']:>2} {r['name']:<{width}}  {r['measured']}")
    (out / "summary.json").write_text(json.dumps(results, indent=2))
    sys.exit(0 if all(r["passed"] for r in results) else 1)


if __name__ == "__main__":
    main()
