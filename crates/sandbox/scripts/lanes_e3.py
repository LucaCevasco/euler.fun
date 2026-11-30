#!/usr/bin/env python3
"""Runs the ten E3 live lanes through the release sandbox and checks each
predicate from docs/PLAN.md.

Usage: python3 crates/sandbox/scripts/lanes_e3.py [--out DIR] [--e2 REV]

Artifacts land in DIR/<slug>, /tmp/swarm-e3/worker-1 by default. Lane 1
runs E2's boot.ron through the sandbox of REV, the E2 head by default, in
a temporary detached worktree that is removed afterwards. Lanes 6 and 9
read the screen with ocr.swift. The summary is printed and written to
DIR/summary.json.
"""

import argparse
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

from lanes import PHYSICS_KEYS, REPO, SANDBOX, frames_of, physics, run, ticks_of

SCRIPTS = REPO / "crates/sandbox/scripts"
SCENES = REPO / "assets/scenes"
G = 9.81
TIMESTEP = 1.0 / 120.0


def sandbox(out, slug, *args, script=None, cwd=REPO, binary=SANDBOX):
    lane = out / slug
    shutil.rmtree(lane, ignore_errors=True)
    lane.mkdir(parents=True)
    telemetry = lane / "telemetry.json"
    script = script or SCRIPTS / f"{slug}.ron"
    result = run([binary, *args, "--script", script, "--capture", lane, "--telemetry", telemetry], capture_output=True, cwd=cwd)
    (lane / "stdout.txt").write_text(result.stdout)
    covered = sum(1 for f in frames_of(telemetry) if f["frame"] > 0 and not f["presented"])
    return lane, telemetry, covered


def trace(path):
    """Tick lines with every body's state, floats parsed as floats."""
    with open(path) as f:
        return [l for l in map(json.loads, f) if "bodies" in l]


def loads(path):
    with open(path) as f:
        return [l["load"] for l in map(json.loads, f) if "load" in l]


def scene(name):
    return json.loads((SCENES / f"{name}.json").read_text())


def speed(body):
    return math.sqrt(sum(v * v for v in body["linear_velocity"]))


def ocr(png):
    out = run(["swift", SCRIPTS / "ocr.swift", png], capture_output=True).stdout
    return [json.loads(l) for l in out.splitlines() if l.strip()]


def f32(x):
    return struct.unpack("f", struct.pack("f", x))[0]


def velocity_period(samples):
    """Mean time between peaks of a velocity sampled once per tick, found
    where it turns from rising to falling and interpolated between ticks."""
    peaks = []
    for (t0, v0), (t1, v1) in zip(samples, samples[1:]):
        if v0 > 0.0 >= v1:
            peaks.append(t1 - (t1 - t0) * v1 / (v1 - v0))
    return (peaks[-1] - peaks[0]) / (len(peaks) - 1), len(peaks)


def e2_sandbox(rev, work):
    """Builds the sandbox of REV in a detached worktree under WORK, with a
    target directory cloned from this tree's so shared crates do not
    rebuild, and returns the tree and the binary."""
    tree = work / "tree"
    run(["git", "-C", REPO, "worktree", "add", "--detach", tree, rev])
    target = work / "target"
    run(["cp", "-cR", REPO / "target", target])
    run(["cargo", "build", "--release", "-p", "sandbox", "--bins"], cwd=tree, env={**os.environ, "CARGO_TARGET_DIR": str(target)})
    return tree, target / "release/sandbox"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default="/tmp/swarm-e3/worker-1", type=Path)
    parser.add_argument("--e2", default="61c144e")
    args = parser.parse_args()
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    run(["cargo", "build", "--release", "-p", "sandbox", "--bins", "--example", "pngdiff"], cwd=REPO)
    results = []

    def record(lane, name, passed, measured, bound, artifacts, covered=0):
        """A lane whose window was covered for a frame paced its frames
        without vsync, so it fails and must be rerun."""
        if covered:
            measured += f"; window covered for {covered} frames"
        results.append(dict(lane=lane, name=name, passed=bool(passed) and not covered, measured=measured, bound=bound, artifacts=[str(a) for a in artifacts]))
        print(f"{'PASS' if results[-1]['passed'] else 'FAIL'}  {lane:>2} {name}  {measured}", file=sys.stderr)

    work = Path(tempfile.mkdtemp(prefix="e3-lane1-"))
    try:
        tree, e2_binary = e2_sandbox(args.e2, work)
        boot = tree / "crates/sandbox/scripts/boot.ron"
        e2_lane, e2_telemetry, e2_covered = sandbox(out, "regression-e2", script=boot, binary=e2_binary)
    finally:
        run(["git", "-C", REPO, "worktree", "remove", "--force", work / "tree"])
        run(["git", "-C", REPO, "worktree", "prune"])
        shutil.rmtree(work, ignore_errors=True)
    lane, telemetry, covered = sandbox(out, "regression", script=SCRIPTS / "boot.ron")
    shutil.copy(lane / "boot.png", lane / "regression.png")
    e2_ticks, e3_ticks = ticks_of(e2_telemetry), ticks_of(telemetry)
    n = min(len(e2_ticks), len(e3_ticks))
    contiguous = all([t["tick"] for t in ts[:n]] == list(range(1, n + 1)) for ts in (e2_ticks, e3_ticks))
    mismatched = [i + 1 for i in range(n) if physics(e2_ticks[i]) != physics(e3_ticks[i])]
    record(1, "regression", contiguous and n >= 200 and not mismatched,
           f"{n} ticks of E2 ({args.e2}) and E3 compared on {', '.join(PHYSICS_KEYS)}, {len(mismatched)} differ",
           "byte-identical physics telemetry", [lane / "regression.png", telemetry, e2_telemetry], covered + e2_covered)
    preset_ticks = e3_ticks

    lane, telemetry, covered = sandbox(out, "chaos", "--preset", "chaos-theory", "--trace")
    chaos = scene("chaos-theory")
    entities = chaos["entities"]
    pendulums = []
    for joint in entities:
        if joint["type"] == "distance" and joint["b"] is None:
            inner = joint["a"]
            outer = next(j for j in entities if j["type"] == "distance" and j["b"] == inner)
            pivot = joint["anchorB"]
            rest = [pivot[1] - joint["restLength"], pivot[1] - joint["restLength"] - outer["restLength"]]
            pendulums.append(dict(pivot=pivot, bobs=[inner, outer["a"]], rest=rest))

    def energy(p, bodies):
        return sum(entities[i]["mass"] * (0.5 * speed(bodies[i]) ** 2 + G * (bodies[i]["position"][1] - y0)) for i, y0 in zip(p["bobs"], p["rest"]))

    def angles(p, bodies):
        inner, outer = (bodies[i]["position"] for i in p["bobs"])
        return [math.atan2(inner[0] - p["pivot"][0], p["pivot"][1] - inner[1]), math.atan2(outer[0] - inner[0], inner[1] - outer[1])]

    wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi
    states = trace(telemetry)
    start = [energy(p, initial_bodies(chaos)) for p in pendulums]
    worst, split = [0.0, 0.0], None
    for line in states[:2400]:
        for k, p in enumerate(pendulums):
            worst[k] = max(worst[k], abs(energy(p, line["bodies"]) - start[k]) / start[k])
        a, b = (angles(p, line["bodies"]) for p in pendulums)
        gap = max(abs(wrap(a[0] - b[0])), abs(wrap(a[1] - b[1])))
        if split is None and gap > 0.1:
            split = line["tick"] * TIMESTEP
    record(2, "chaos", len(states) >= 2400 and split is not None and max(worst) < 0.05,
           f"{min(len(states), 2400)} ticks at {chaos['world']['substeps']} substeps; angle gap passed 0.1 rad at {split:.3f} s; "
           f"energy drift from each twin's rest pose at most {100 * worst[0]:.2f} % and {100 * worst[1]:.2f} % (start {start[0]:.2f} J each)",
           "gap > 0.1 rad and each drift < 5 % over 20 s", [lane / "chaos.png", telemetry], covered)

    cradle = scene("newtons-cradle")
    lane, telemetry, covered = sandbox(out, "cradle", "--preset", "newtons-cradle", "--trace")
    striker, far, middle_speed, middle_move, transfer = cradle_transfer(cradle, telemetry)
    touching = touching_cradle(cradle)
    touching_path = out / "cradle-touching.json"
    touching_path.write_text(json.dumps(touching, indent=2))
    touching_lane, touching_telemetry, _ = sandbox(out, "cradle-touching", "--scene", touching_path, "--trace", script=SCRIPTS / "cradle.ron")
    t_striker, t_far, t_middle, _, _ = cradle_transfer(touching, touching_telemetry)
    record(3, "cradle", far >= 0.9 * striker and middle_speed < 0.05 * striker and middle_move < 0.005,
           f"striker {striker:.4f} m/s before tick {transfer}, far ball {far:.4f} m/s ({100 * far / striker:.1f} %); "
           f"middle balls after the transfer {middle_speed:.4f} m/s ({100 * middle_speed / striker:.2f} %), moved at most {1000 * middle_move:.2f} mm; "
           f"recorded only, with the gaps closed the far ball left at {100 * t_far / t_striker:.1f} % and the middle balls kept {100 * t_middle / t_striker:.1f} %",
           "far >= 90 % of striker; middle < 5 % of striker and < 5 mm", [lane / "cradle.png", telemetry, touching_lane / "cradle.png", touching_telemetry], covered)

    lane, telemetry, covered = sandbox(out, "spring", "--preset", "springs", "--trace")
    springs = scene("springs")["entities"]
    states = trace(telemetry)
    errors, parts = [], []
    for joint in (e for e in springs if e["type"] == "distance"):
        i, k = joint["a"], 1.0 / joint["compliance"]
        expected = 2 * math.pi * math.sqrt(springs[i]["mass"] / k)
        period, peaks = velocity_period([(l["tick"] * TIMESTEP, l["bodies"][i]["linear_velocity"][1]) for l in states])
        errors.append(abs(period / expected - 1))
        parts.append(f"k {k:.0f}: {period:.5f} s vs {expected:.5f} s ({100 * (period / expected - 1):+.3f} %, {peaks} peaks)")
    record(4, "spring", len(errors) == 3 and max(errors) < 0.02, "; ".join(parts), "each period within 2 %", [lane / "spring.png", telemetry], covered)

    lane, telemetry, covered = sandbox(out, "scene-file", "--scene", SCENES / "falling-spheres.json")
    file_ticks = ticks_of(telemetry)
    n = min(len(file_ticks), len(preset_ticks))
    mismatched = [i + 1 for i in range(n) if physics(file_ticks[i]) != physics(preset_ticks[i])]
    starts = [json.dumps(loads(p)[0]["telemetry"]) for p in (telemetry, out / "regression/telemetry.json")]
    record(5, "scene-file", n >= 200 and not mismatched and starts[0] == starts[1],
           f"{n} ticks compared with lane 1's preset run, {len(mismatched)} differ; tick 0 telemetry {'equal' if starts[0] == starts[1] else 'differs'}",
           "telemetry matches the preset byte for byte", [lane / "scene-file.png", telemetry], covered)

    bad = scene("falling-spheres")
    del bad["entities"][1]["radius"]
    bad_path = out / "bad-scene.json"
    bad_path.write_text(json.dumps(bad, indent=2))
    lane, telemetry, covered = sandbox(out, "bad-scene", "--scene", bad_path)
    shutil.copy(bad_path, lane / "bad-scene.json")
    read = [o["text"] for o in ocr(lane / "bad-scene.png")]
    shown = [t for t in read if "radius" in t]
    frames = frames_of(telemetry)
    errors_logged = {f.get("error") for f in frames if f["frame"] < 120}
    after = [f for f in frames if f["frame"] >= 130]
    recovered = all("error" not in f for f in after) and after[-1]["tick"] > 100
    record(6, "bad-scene", shown and errors_logged == {f"{bad_path}: entities[1].radius: missing, a sphere needs it"} and recovered and len(frames) >= 300,
           f"screen reads {shown!r}; frames 0-119 log {sorted(map(str, errors_logged))}; ran {len(frames)} frames to exit 0, "
           f"and after LoadPreset at frame 120 the error cleared and the world reached tick {after[-1]['tick']}",
           "error naming radius on screen, sandbox keeps running", [lane / "bad-scene.png", lane / "recovered.png", telemetry], covered)

    lane, telemetry, covered = sandbox(out, "grab", "--preset", "falling-spheres", "--trace")
    states = trace(telemetry)
    held = [l for l in states if "grab" in l]
    lag = max(math.dist(*l["grab"]) for l in held)
    first, top = held[0], max(held, key=lambda l: l["grab"][0][1])
    body = max(range(len(top["bodies"])), key=lambda i: top["bodies"][i]["position"][1])
    lift = top["bodies"][body]["position"][1] - first["bodies"][body]["position"][1]
    released = [l for l in states if l["tick"] >= held[-1]["tick"]]
    radius = scene("falling-spheres")["entities"][body]["radius"]
    falling = []
    # Within 5 cm of the floor a tick of travel plus the contact slop can
    # reach it, so free fall is only checked above that.
    for a, b in zip(released, released[1:]):
        if b["bodies"][body]["position"][1] - radius < 0.05:
            break
        falling.append(b["bodies"][body]["linear_velocity"][1] - a["bodies"][body]["linear_velocity"][1] + G * TIMESTEP)
    worst_fall = max(map(abs, falling))
    record(7, "grab", lag < 0.05 and lift >= 1.0 and len(falling) >= 20 and worst_fall < 1e-4,
           f"body {body} held for {len(held)} ticks, anchor within {100 * lag:.2f} cm of the target, lifted {lift:.3f} m; "
           f"over {len(falling)} airborne ticks after release its vertical velocity changed by -g dt within {worst_fall:.2e} m/s",
           "follows within 5 cm while held, free fall after release", [lane / "grab.png", telemetry], covered)

    lane, telemetry, covered = sandbox(out, "compliance-live", "--preset", "springs", "--trace")
    frames = {f["frame"]: f for f in frames_of(telemetry)}
    change = frames[599]["tick"]
    states = trace(telemetry)
    i = next(e["a"] for e in springs if e["type"] == "distance")
    series = [(l["tick"] * TIMESTEP, l["bodies"][i]["linear_velocity"][1]) for l in states]
    before, _ = velocity_period([s for s in series if s[0] <= change * TIMESTEP])
    after_period, peaks = velocity_period([s for s in series if s[0] >= (change + 60) * TIMESTEP])
    want_before, want_after = 2 * math.pi * math.sqrt(1 / 20), 2 * math.pi * math.sqrt(1 / 80)
    e_before, e_after = before / want_before - 1, after_period / want_after - 1
    record(8, "compliance-live", abs(e_before) < 0.02 and abs(e_after) < 0.02,
           f"period {before:.5f} s before the edit at tick {change} ({100 * e_before:+.3f} % vs k 20), "
           f"{after_period:.5f} s after ({100 * e_after:+.3f} % vs k 80, {peaks} peaks)",
           "period moves to 2 pi sqrt(m / k) of the new compliance within 2 %", [lane / "compliance.png", telemetry], covered)

    lane, telemetry, covered = sandbox(out, "energy-panel", "--preset", "chaos-theory")
    tick = json.loads((lane / "energy-panel.snapshot.json").read_text())["tick"]
    total = next(float(t["total_energy"]) for t in ticks_of(telemetry) if t["tick"] == tick)
    base = float(loads(telemetry)[0]["telemetry"]["total_energy"])
    shown_change = f32(f32(f32(100.0 * f32(f32(total) - f32(base))) / abs(f32(base))))
    expected = f"{shown_change:+.3f} %"
    read = ocr(lane / "energy-panel.png")
    label = next(o for o in read if "vs start" in o["text"])
    value = next(o["text"] for o in read if "%" in o["text"] and abs(o["y"] - label["y"]) < label["h"])
    paused = [o["text"] for o in ocr(lane / "paused.png") if "Hz" in o["text"]]
    hz_zero = any(" 0 Hz" in t and "PAUSED" in t for t in paused)
    record(9, "energy-panel", value.replace(" ", "") == expected.replace(" ", "") and hz_zero,
           f"screen reads {label['text']!r} {value!r} at tick {tick}; telemetry gives {expected} from E0 {base} J and E {total} J; "
           f"paused overlay reads {paused!r}",
           "on-screen ΔE equals telemetry ΔE; 0 Hz while paused", [lane / "energy-panel.png", lane / "paused.png", telemetry], covered)

    lane, telemetry, covered = sandbox(out, "save-reload", "--preset", "chaos-theory", cwd=out / "save-reload")
    before, after = (json.loads((lane / f"{name}.snapshot.json").read_text()) for name in ("before", "save-reload"))
    saved = json.loads((lane / "saved.json").read_text())
    reloaded = [l for l in loads(telemetry) if l["scene"] == "saved.json"]
    same_bodies = before["bodies"] == after["bodies"]
    record(10, "save-reload", before["world_hash"] == after["world_hash"] and reloaded and same_bodies,
           f"world hash {before['world_hash']:#018x} at tick {before['tick']} before the save, {after['world_hash']:#018x} after the reload; "
           f"body states {'identical' if same_bodies else 'differ'}; saved.json has {len(saved['entities'])} entities",
           "world hash unchanged", [lane / "save-reload.png", lane / "saved.json", telemetry], covered)

    width = max(len(r["name"]) for r in results)
    for r in results:
        print(f"{'PASS' if r['passed'] else 'FAIL'}  {r['lane']:>2} {r['name']:<{width}}  {r['measured']}")
    (out / "summary.json").write_text(json.dumps(results, indent=2))
    sys.exit(0 if all(r["passed"] for r in results) else 1)


def cradle_transfer(cradle, telemetry):
    """The striker's speed before it first moves another ball, the far
    ball's top speed, and the middle balls' top speed after the transfer and
    largest distance from rest, over the first 150 ticks."""
    balls = [i for i, e in enumerate(cradle["entities"]) if e["type"] == "rigidBody" and e["bodyType"] == "dynamic"]
    middle = balls[1:-1]
    rest = {i: cradle["entities"][i]["position"] for i in middle}
    striker = far = middle_speed = middle_move = 0.0
    transfer = None
    for line in trace(telemetry)[:150]:
        bodies = line["bodies"]
        if transfer is None:
            striker = max(striker, speed(bodies[balls[0]]))
            if any(speed(bodies[i]) > 1e-3 for i in balls[1:]):
                transfer = line["tick"]
        far = max(far, speed(bodies[balls[-1]]))
        for i in middle:
            middle_move = max(middle_move, math.dist(bodies[i]["position"], rest[i]))
            if transfer is not None and line["tick"] > transfer + 1:
                middle_speed = max(middle_speed, speed(bodies[i]))
    return striker, far, middle_speed, middle_move, transfer


def touching_cradle(cradle):
    """The cradle with each ball and its string pivot moved in along x so
    neighbours touch, keeping the middle ball in place."""
    touching = json.loads(json.dumps(cradle))
    entities = touching["entities"]
    balls = [i for i, e in enumerate(entities) if e["type"] == "rigidBody" and e["bodyType"] == "dynamic"]
    radius = entities[balls[0]]["radius"]
    pivots = {j["a"]: j for j in entities if j["type"] == "distance"}
    centre = (len(balls) - 1) / 2
    for k, i in enumerate(balls):
        pivot = pivots[i]["anchorB"]
        shift = (k - centre) * 2 * radius - pivot[0]
        pivot[0] += shift
        entities[i]["position"][0] += shift
    touching["name"] += " without gaps"
    return touching


def initial_bodies(scene_json):
    """Body states at tick 0, in the trace's shape, from a scene file."""
    return [dict(position=e["position"], linear_velocity=e["velocity"]) if e["type"] == "rigidBody" else None for e in scene_json["entities"]]


if __name__ == "__main__":
    main()
