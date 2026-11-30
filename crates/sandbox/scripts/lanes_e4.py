#!/usr/bin/env python3
"""Runs the ten E4 live lanes through the release sandbox and checks each
predicate from docs/PLAN.md.

Usage: python3 crates/sandbox/scripts/lanes_e4.py [--out DIR] [--e3 REV]

Artifacts land in DIR/<slug>, /tmp/swarm-e4/worker-2 by default. Lane 1
runs E3's Chaos Theory and Newton's Cradle lanes through the sandbox of
REV, the E3 head by default, in a temporary detached worktree that is
removed afterwards. Every other lane loads assets/scenes/gravity-net.json
or a variant of it written to DIR. Lane 11 saves and reloads Gravity Net
mid-sag. The summary is printed and written to DIR/summary.json.
"""

import argparse
import json
import math
import shutil
import sys
import tempfile
from pathlib import Path

from lanes import PHYSICS_KEYS, REPO, frames_of, physics, run, ticks_of
from lanes_e3 import SCENES, SCRIPTS, e2_sandbox, sandbox, speed

G = 9.81
TIMESTEP = 1.0 / 120.0
CLOTH_PLANE = 2.0
TEAR_THRESHOLD = 400.0
RADIUS = 0.5


def numeric(path):
    """Tick lines with floats parsed as floats."""
    with open(path) as f:
        return [l for l in map(json.loads, f) if "kinetic_energy" in l]


def traced(path):
    with open(path) as f:
        return [l for l in map(json.loads, f) if "bodies" in l]


def snapshot(lane, name):
    return json.loads((lane / f"{name}.snapshot.json").read_text())


def gravity_net():
    return json.loads((SCENES / "gravity-net.json").read_text())


def variant(out, name, change):
    """gravity-net.json changed by `change`, written to DIR/scenes."""
    scene = gravity_net()
    change(scene)
    scene["name"] += f" ({name})"
    path = out / "scenes" / f"{name}.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(scene, indent=2))
    return path


def cloth_of(scene):
    return next(e for e in scene["entities"] if e["type"] == "cloth")


def body(scene, shape):
    return next(e for e in scene["entities"] if e["type"] == "rigidBody" and e["shape"] == shape)


def pinned(cloth):
    """Grid coordinates of the cloth's pins, as `ClothBuilder` reads them."""
    nx, nz = cloth["resolution"]
    pins = cloth["pins"]
    if pins == "corners":
        return {(0, 0), (nx - 1, 0), (0, nz - 1), (nx - 1, nz - 1)}
    if "grid" in pins:
        return set(map(tuple, pins["grid"]))
    every = pins["edges"]["every"]
    along = lambda n: [i for i in range(n) if i % every == 0 or i == n - 1]
    return {p for i in along(nx) for p in ((i, 0), (i, nz - 1))} | {p for i in along(nz) for p in ((0, i), (nx - 1, i))}


def free_mass(cloth):
    nx, nz = cloth["resolution"]
    return cloth["mass"] * (1 - len(pinned(cloth)) / (nx * nz))


def flat(cloth, i):
    """Particle i's x and z on the cloth's flat grid."""
    nx, nz = cloth["resolution"]
    (sx, sz), (cx, _, cz) = cloth["size"], cloth["position"]
    return cx - sx / 2 + sx * (i % nx) / (nx - 1), cz - sz / 2 + sz * (i // nx) / (nz - 1)


def over_sphere(snap):
    """Heights of the particles within the sphere's radius of its centre in x and z."""
    c = snap["bodies"][1]["position"]
    return [p[1] for p in snap["particles"] if math.hypot(p[0] - c[0], p[2] - c[2]) < RADIUS]


def quaternion(axis, degrees):
    norm = math.sqrt(sum(a * a for a in axis))
    s = math.sin(math.radians(degrees) / 2)
    return [a / norm * s for a in axis] + [math.cos(math.radians(degrees) / 2)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default="/tmp/swarm-e4/worker-2", type=Path)
    parser.add_argument("--e3", default="b4d0b88")
    args = parser.parse_args()
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    run(["cargo", "build", "--release", "-p", "sandbox", "--bins"], cwd=REPO)
    results = []

    def record(lane, name, passed, measured, bound, artifacts, covered=0):
        """A lane whose window was covered for a frame paced its frames
        without vsync, so it fails and must be rerun."""
        if covered:
            measured += f"; window covered for {covered} frames"
        results.append(dict(lane=lane, name=name, passed=bool(passed) and not covered, measured=measured, bound=bound, artifacts=[str(a) for a in artifacts]))
        print(f"{'PASS' if results[-1]['passed'] else 'FAIL'}  {lane:>2} {name}  {measured}", file=sys.stderr)

    work = Path(tempfile.mkdtemp(prefix="e4-lane1-"))
    old = {}
    try:
        tree, e3_binary = e2_sandbox(args.e3, work)
        for slug, preset in (("chaos", "chaos-theory"), ("cradle", "newtons-cradle")):
            old[slug] = sandbox(out, f"regression-e3-{slug}", "--preset", preset, "--trace", script=tree / f"crates/sandbox/scripts/{slug}.ron", binary=e3_binary)
    finally:
        run(["git", "-C", REPO, "worktree", "remove", "--force", work / "tree"])
        run(["git", "-C", REPO, "worktree", "prune"])
        shutil.rmtree(work, ignore_errors=True)
    parts, passed, covered, artifacts = [], True, 0, []
    for slug, preset in (("chaos", "chaos-theory"), ("cradle", "newtons-cradle")):
        lane, telemetry, new_covered = sandbox(out, f"regression-{slug}", "--preset", preset, "--trace", script=SCRIPTS / f"{slug}.ron")
        _, old_telemetry, old_covered = old[slug]
        a, b = ticks_of(old_telemetry), ticks_of(telemetry)
        n = min(len(a), len(b))
        contiguous = all([t["tick"] for t in ts[:n]] == list(range(1, n + 1)) for ts in (a, b))
        differ = [i + 1 for i in range(n) if physics(a[i]) != physics(b[i]) or a[i]["bodies"] != b[i]["bodies"]]
        passed &= contiguous and n >= 200 and not differ
        covered += new_covered + old_covered
        parts.append(f"{preset}: {n} ticks compared on {', '.join(PHYSICS_KEYS)} and every body's state, {len(differ)} differ")
        artifacts += [lane / f"{slug}.png", telemetry, old_telemetry]
    shutil.copy(out / "regression-chaos/chaos.png", out / "regression-chaos/regression.png")
    record(1, "regression", passed, f"E3 at {args.e3} against E4; " + "; ".join(parts),
           "byte-identical physics telemetry", [out / "regression-chaos/regression.png", *artifacts], covered)

    def hang(scene):
        del scene["entities"][1]
        cloth = cloth_of(scene)
        cloth["pins"] = {"grid": [[0, 0], [cloth["resolution"][0] - 1, 0]]}
        cloth["position"][1] = 7.5
    hang_scene = variant(out, "hang", hang)
    lane, telemetry, covered = sandbox(out, "hang", "--scene", hang_scene)
    last = numeric(telemetry)[-1]
    weight = free_mass(cloth_of(json.loads(hang_scene.read_text()))) * G
    pin = last["cloth"]["pin_force"]
    error = pin[1] / weight - 1
    sideways = math.hypot(pin[0], pin[2])
    record(2, "hang", abs(error) < 0.02 and sideways < 0.02 * weight and last["cloth"]["lowest"] > 0.05,
           f"pin force {pin[1]:.3f} N up against the free particles' weight {weight:.3f} N ({100 * error:+.2f} %), {sideways:.3f} N sideways, at tick {last['tick']}; lowest particle {last['cloth']['lowest']:.3f} m, clear of the floor",
           "pin reactions sum to the cloth weight within 2 %", [lane / "hang.png", hang_scene, telemetry], covered)

    lane, telemetry, covered = sandbox(out, "gravity-net", "--preset", "gravity-net", "--trace")
    final = snapshot(lane, "gravity-net")
    sphere = final["bodies"][1]
    center, radius = sphere["position"], sphere["collider"]["Sphere"]["radius"]
    nearest = min(math.dist(p, center) for p in final["particles"])
    under = [p for p in final["particles"] if math.hypot(p[0] - center[0], p[2] - center[2]) < radius]
    above = all(p[1] < center[1] for p in under)
    torn = numeric(telemetry)[-1]["cloth"]["torn"]
    record(3, "gravity-net", nearest > radius and above and under and torn == 0,
           f"at tick {final['tick']} the sphere centre is at {center[1]:.3f} m, above all {len(under)} particles under it; nearest particle {nearest:.4f} m from the centre against a {radius} m radius ({nearest - radius:+.4f} m); {torn} links torn; recorded only, the sphere still rolls in the bowl at {speed(sphere):.4f} m/s",
           "sphere ends above the cloth with no particle inside it", [lane / "gravity-net.png", telemetry], covered)

    sags, parts, artifacts, covered = [], [], [], 0
    for mass in (1, 4, 16):
        def heavier(scene, mass=mass):
            scene["entities"][1]["mass"] = float(mass)
        path = variant(out, f"sag-{mass}", heavier)
        lane, telemetry, lane_covered = sandbox(out, f"sag-{mass}", "--scene", path, "--trace", script=SCRIPTS / "sag.ron")
        lines = traced(telemetry)
        sag = CLOTH_PLANE - lines[-1]["cloth"]["lowest"]
        sags.append(sag)
        parts.append(f"{mass} kg: sag {sag:.4f} m, sphere at {lines[-1]['bodies'][1]['position'][1]:.3f} m moving {speed(lines[-1]['bodies'][1]):.4f} m/s at tick {lines[-1]['tick']}")
        covered += lane_covered
        artifacts += [lane / "sag.png", telemetry]
    shutil.copy(out / "sag-16/sag.png", out / "sag-16/sag-16kg.png")
    record(4, "sag", sags[0] < sags[1] < sags[2], "; ".join(parts), "sag depth rises with mass", artifacts, covered)

    nets, parts, artifacts, covered = {}, [], [], 0
    for name, compliance in (("stiff", 0.0), ("soft", 1e-3)):
        def soften(scene, compliance=compliance):
            material = cloth_of(scene)["material"]
            material["stretchCompliance"] = compliance
            material["shearCompliance"] = max(compliance, material["shearCompliance"])
        path = variant(out, f"rebound-{name}", soften)
        lane, telemetry, lane_covered = sandbox(out, f"rebound-{name}", "--scene", path, "--trace", script=SCRIPTS / "rebound.ron")
        material = cloth_of(json.loads(path.read_text()))["material"]
        lines = traced(telemetry)
        first = next(l for l in lines if l["contacts"] > 0)
        after = [l for l in lines if l["tick"] > first["tick"]]
        turned = next((l for l in after if l["bodies"][1]["linear_velocity"][1] > 0), None)
        lowest = min(after, key=lambda l: l["bodies"][1]["position"][1])
        net = nets[name] = dict(
            turned=turned, low=lowest["bodies"][1]["position"][1],
            speed=max(l["bodies"][1]["linear_velocity"][1] for l in after))
        parts.append(f"{name} (stretch {material['stretchCompliance']:g}, shear {material['shearCompliance']:g} m/N): first contact at tick {first['tick']} at {first['bodies'][1]['linear_velocity'][1]:.3f} m/s, "
                     f"low point {net['low']:.3f} m at tick {lowest['tick']}, "
                     + (f"vertical velocity positive from tick {turned['tick']}, rebound speed {net['speed']:.3f} m/s" if turned else "never turned positive"))
        covered += lane_covered
        artifacts += [lane / "rebound.png", path, telemetry]
    stiff, soft = nets["stiff"], nets["soft"]
    shutil.copy(out / "rebound-soft/rebound.png", out / "rebound-soft/rebound-soft.png")
    record(5, "rebound", stiff["turned"] and soft["turned"] and soft["low"] > RADIUS + 0.05 and soft["low"] < stiff["low"],
           "; ".join(parts) + f"; the soft net dips {stiff['low'] - soft['low']:.3f} m deeper; rebound speeds recorded only",
           "both spheres' vertical velocity turns positive after first contact, and the soft net dips deeper without the sphere reaching the floor", artifacts, covered)

    def tearing(mass):
        def change(scene):
            scene["entities"][1]["mass"] = float(mass)
            cloth_of(scene)["material"]["tearThreshold"] = TEAR_THRESHOLD
        return change
    path = variant(out, "tear", tearing(200))
    lane, telemetry, covered = sandbox(out, "tear", "--scene", path, "--trace", cwd=out / "tear")
    lines = traced(telemetry)
    end = lines[-1]
    first_tear = next((l for l in lines if l["cloth"]["torn"] > 0), None)
    cloth = cloth_of(json.loads((lane / "torn.json").read_text()))
    torn = cloth.get("state", {}).get("torn", [])
    nx = cloth["resolution"][0]
    pins = {z * nx + x for x, z in pinned(cloth)}
    drop = (first_tear or end)["bodies"][1]["position"]
    farthest = max((math.dist([(u + v) / 2 for u, v in zip(flat(cloth, a), flat(cloth, b))], (drop[0], drop[2])) for a, b in torn), default=math.inf)
    at_pins = sum(1 for ends in torn if pins & set(ends))
    final = snapshot(lane, "tear")
    top = final["bodies"][1]["position"][1] + RADIUS
    over = over_sphere(final)
    weakest = end["cloth"]["weakest_pin"]
    artifacts = [lane / "tear.png", lane / "torn.json", path, telemetry]
    light = []
    for mass in (4, 16):
        light_path = variant(out, f"tear-{mass}", tearing(mass))
        light_lane, light_telemetry, light_covered = sandbox(out, f"tear-{mass}", "--scene", light_path, script=SCRIPTS / "gravity-net.ron")
        last = numeric(light_telemetry)[-1]
        light.append((mass, last["cloth"]["torn"], last["tick"]))
        covered += light_covered
        artifacts += [light_lane / "gravity-net.png", light_telemetry]
    record(6, "tear", torn and len(torn) == end["cloth"]["torn"] and farthest < 1.0 and at_pins == 0 and top < min(over, default=CLOTH_PLANE) and top < CLOTH_PLANE
           and weakest > 0.01 and all(n == 0 for _, n, _ in light),
           f"200 kg at a {TEAR_THRESHOLD:.0f} N threshold: {len(torn)} links torn, the first at tick {first_tear['tick'] if first_tear else None}, the farthest {farthest:.3f} m from the sphere in x and z, {at_pins} at a pin; "
           f"at tick {final['tick']} the sphere's top is at {top:.3f} m, under the lowest of the {len(over)} particles over it at {min(over, default=math.nan):.3f} m; "
           f"weakest pin {weakest:.3f} N, pin force {end['cloth']['pin_force'][1]:.1f} N; "
           + "; ".join(f"{mass} kg: {n} torn by tick {tick}" for mass, n, tick in light),
           "links tear only within 1 m of the sphere and none at a pin, the sphere ends under the cloth through the hole, every pin holds over 0.01 N, and 4 and 16 kg tear nothing",
           artifacts, covered)

    def one_way(scene):
        cloth_of(scene)["material"]["coupling"] = "oneWay"
    path = variant(out, "one-way", one_way)
    lane, telemetry, covered = sandbox(out, "one-way", "--scene", path, "--trace")
    lines = traced(telemetry)
    airborne = []
    for a, b in zip(lines, lines[1:]):
        if b["bodies"][1]["position"][1] - 0.5 < 0.05:
            break
        airborne.append(b["bodies"][1]["linear_velocity"][1] - a["bodies"][1]["linear_velocity"][1] + G * TIMESTEP)
    worst = max(map(abs, airborne))
    deformed = CLOTH_PLANE - min(l["cloth"]["lowest"] for l in lines)
    landed = next(l for l in lines if l["bodies"][1]["position"][1] - 0.5 < 0.05)
    record(7, "one-way", len(airborne) > 100 and worst < 1e-4 and deformed > 0.2,
           f"over {len(airborne)} ticks from the drop to the floor, which it reached at tick {landed['tick']}, the sphere's vertical velocity changed by -g dt within {worst:.2e} m/s; "
           f"the cloth's lowest particle went {deformed:.3f} m below its plane",
           "free fall to the floor while the cloth deforms", [lane / "one-way.png", path, telemetry], covered)

    def box(scene):
        scene["entities"][1] = {
            "type": "rigidBody", "shape": "box", "halfExtents": [0.4, 0.25, 0.3], "mass": 4.0,
            "position": [0.0, 5.0, 0.0], "orientation": quaternion([1.0, 0.6, 0.3], 35.0),
            "material": {"restitution": 0.0, "staticFriction": 0.6, "dynamicFriction": 0.4},
        }
    path = variant(out, "box-on-cloth", box)
    lane, telemetry, covered = sandbox(out, "box-on-cloth", "--scene", path, "--trace")
    lines = traced(telemetry)
    end = lines[-1]["bodies"][1]
    spins = [(l["tick"], math.sqrt(sum(w * w for w in l["bodies"][1]["angular_velocity"]))) for l in lines]
    spin = spins[-1][1]
    settled = next((tick for tick, w in reversed(spins) if w >= 0.01), 0) + 1
    lowest = lines[-1]["cloth"]["lowest"]
    record(8, "box-on-cloth", spin < 0.01 and speed(end) < 0.01 and end["position"][1] > lowest and lowest > 0.3,
           f"box at {end['position'][1]:.3f} m above the cloth's lowest particle at {lowest:.3f} m, clear of the floor; final speed {speed(end):.5f} m/s and angular velocity {spin:.5f} rad/s, under 0.01 rad/s for good from tick {settled}",
           "box rests on the cloth with angular velocity under 0.01 rad/s", [lane / "box-on-cloth.png", path, telemetry], covered)

    lane, telemetry, covered = sandbox(out, "stiffness-live", "--preset", "gravity-net")
    frames = {f["frame"]: f for f in frames_of(telemetry)}
    change = frames[1199]["tick"]
    lines = numeric(telemetry)
    sag_at = {l["tick"]: CLOTH_PLANE - l["cloth"]["lowest"] for l in lines}
    if change > 120 and change + 120 in sag_at:
        before = sag_at[change]
        after = sag_at[change + 120]
        still = max(abs(sag_at[t] - before) for t in range(change - 120, change + 1))
        passed = after - before > 0.01 and after - before > 5 * still
        measured = f"stretch compliance 0 to 1e-3 m/N after tick {change}; sag {before:.4f} m then {after:.4f} m one second later ({1000 * (after - before):+.1f} mm), against a drift of {1000 * still:.2f} mm over the second before"
    else:
        passed, measured = False, f"the change landed at tick {change} and the run ended at tick {lines[-1]['tick']}, too few ticks to compare"
    record(9, "stiffness-live", passed, measured, "sag deepens within one second of the change", [lane / "stiffness.png", telemetry], covered)

    def fine(scene):
        cloth_of(scene)["resolution"] = [80, 80]
    path = variant(out, "cloth-80", fine)
    lane, telemetry, covered = sandbox(out, "cloth-80", "--scene", path)
    times = sorted(float(f["frame_time_ms"]) for f in frames_of(telemetry) if f["frame"] > 0)
    p95 = times[round(0.95 * (len(times) - 1))]
    ticks = [l["tick_time_us"] / 1000 for l in numeric(telemetry)]
    record(10, "cloth-80", p95 < 16.7,
           f"{len(times)} frames, frame time p95 {p95:.2f} ms, max {times[-1]:.2f} ms; tick mean {sum(ticks) / len(ticks):.3f} ms",
           "p95 frame time under 16.7 ms", [lane / "cloth-80.png", path, telemetry], covered)

    lane, telemetry, covered = sandbox(out, "save-reload", "--preset", "gravity-net", "--trace", cwd=out / "save-reload")
    before, reloaded, after = (snapshot(lane, name) for name in ("before", "reloaded", "after"))
    lines = traced(telemetry)
    restart = next(i for i in range(1, len(lines)) if lines[i]["tick"] < lines[i - 1]["tick"])
    resumed = lines[restart:]
    saved = cloth_of(json.loads((lane / "saved.json").read_text()))
    sphere = after["bodies"][1]
    nearest = min(math.dist(p, sphere["position"]) for p in after["particles"])
    over = over_sphere(after)
    low = min(l["bodies"][1]["position"][1] for l in resumed)
    record(11, "save-reload", before["world_hash"] == reloaded["world_hash"] and "state" in saved and over and max(over) < sphere["position"][1] and nearest > RADIUS,
           f"saved at tick {before['tick']} with the sphere at {before['bodies'][1]['position'][1]:.3f} m; world hash {before['world_hash']} before and {reloaded['world_hash']} after the reload; "
           f"over {len(resumed)} ticks after it the sphere stayed at or above {low:.3f} m and ended at {sphere['position'][1]:.3f} m, above all {len(over)} particles under it, nearest particle {nearest - RADIUS:+.4f} m outside it",
           "the reload keeps the world hash and the sphere stays above the cloth", [lane / "before.png", lane / "after.png", lane / "saved.json", telemetry], covered)

    width = max(len(r["name"]) for r in results)
    for r in results:
        print(f"{'PASS' if r['passed'] else 'FAIL'}  {r['lane']:>2} {r['name']:<{width}}  {r['measured']}")
    (out / "summary.json").write_text(json.dumps(results, indent=2))
    sys.exit(0 if all(r["passed"] for r in results) else 1)


if __name__ == "__main__":
    main()
