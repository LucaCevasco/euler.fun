# Euler

A physics engine written from scratch in Rust, with a 3D lab to play with it.

It is not a game engine. It is a place to experiment with computational physics. You can change gravity in the middle of a fall, slow time down, compare two numerical methods, grab a pendulum and throw it, or turn on the layers that show what you normally cannot see: contacts, normals, collision boxes.

The first big goal, now built, is **Gravity Net**. A sphere falls onto a hanging cloth, stretches it, and bounces back. A heavy enough sphere tears a hole in it and falls through.

![A 200 kg sphere tears through Gravity Net](docs/review/e4-review-tear.png)

## What you can do today

- **Watch rigid bodies fall and collide.** Spheres, boxes, and planes, with rotation, bounce, and friction.
- **Drop things on cloth.** A net sags under weight, throws objects back up, and tears when the tension passes a threshold. Soften or stiffen it live.
- **Grab anything with the mouse.** Drag a body and it follows the cursor with its own inertia. Let go and it falls freely.
- **Change the laws of the world live.** Gravity, time scale, solver precision, and the integration method, without restarting.
- **Edit a body or a joint.** Click a body to change its mass, bounce, or friction while it moves. Turn a rigid rod into a soft spring with one slider.
- **Watch chaos happen.** Two double pendulums start one millionth of a radian apart and end up doing completely different things.
- **Save and share experiments.** Every scene is a JSON file you can save, edit by hand, and load again.
- **Pause and step.** Each step is 1/120 of a simulated second.
- **Look inside the simulation.** Debug draw of collision boxes (AABBs), contact points, normals, wireframe, and trails.
- **Read the physics as numbers.** Kinetic, potential, and total energy, linear and angular momentum, contact count, and how long each step takes.
- **Script everything.** A script can drive the window, take screenshots, and record telemetry. That is how every stage is verified.

![Two double pendulums that start one millionth of a radian apart](docs/review/e3-review-chaos.png)

![Newton's Cradle](docs/review/e3-review-cradle.png)

## Running it

You need [Rust](https://rustup.rs). The repo pins the version in `rust-toolchain.toml` and `rustup` installs it for you. It is tested on macOS with Metal so far.

```sh
cargo run --release -p sandbox -- --preset gravity-net
```

| Preset | What it shows |
|---|---|
| `falling-spheres` | A 7 by 7 grid of spheres falling onto a floor. Bounces, contacts, and energy loss. |
| `chaos-theory` | Two double pendulums one millionth of a radian apart. Their trails split after about 7 seconds. |
| `newtons-cradle` | Five hanging balls. The far ball leaves with the striker's speed. |
| `springs` | Three masses on springs of different stiffness, each with its own period. |
| `gravity-net` | A 4 kg sphere onto a 40 by 40 cloth. Turn on Tearing and raise the mass to 200 kg to tear through it. |
| `crowd` | 1000 spheres in a pile, for performance. |

Every preset also exists as a file in `assets/scenes/`, so you can open one, change it, and load it:

```sh
cargo run --release -p sandbox -- --scene assets/scenes/newtons-cradle.json
```

### The window

| Area | What it does |
|---|---|
| Left, **PRESETS** | Pick a scene. |
| Center, viewport | The 3D scene. The top left shows how many frames per second it draws, how many physics steps per second it runs (Hz), and whether it is simulating or paused. |
| Right, **SCENE** | The scene name, a file path, and the **Save** and **Load** buttons. |
| Right, **WORLD** | Gravity, time scale, substeps, iterations, and integrator. |
| Right, **DEBUG DRAW** | Debug layers, including pendulum trails. |
| Right, **SELECTED BODY** | The body you clicked, with its mass, bounce, friction, position, and velocity. |
| Right, **JOINTS** | One slider per joint, from rigid to soft, shown in N/m. |
| Right, **CLOTH** | Stretch, shear, and bending stiffness, tearing, and the coupling mode. |
| Right, **TELEMETRY** | Energy, momentum, contacts, and time per step. |
| Bottom | Play or Pause, Step, Reset, and speeds from 0.1× to 2×. |

With the mouse:
- **Drag a body or the cloth** to grab it and move it.
- **Drag empty space** to orbit the camera.
- **Scroll** to zoom.
- **Click a body** to select it.

What every number and slider means is explained in [docs/ENGINE.md](docs/ENGINE.md).

![A grabbed sphere, marked with a white cross](docs/review/e3-review-grab.png)

### Without a window

The engine does not depend on the graphics. Some examples run in the terminal and print one JSON telemetry line per tick, to the screen or to a file with `--telemetry out.json`:

```sh
# Explicit Euler gains energy, semi-implicit Euler keeps it
cargo run --release -p physics-core --example mass_spring -- --dt 0.1

# A box tower, a pendulum, a box on a ramp, 1000 spheres
cargo run --release -p physics-core --example stack
cargo run --release -p physics-core --example pendulum
cargo run --release -p physics-core --example slide
cargo run --release -p physics-core --example crowd
```

### Lab mode

The sandbox takes a RON script. Each line says on which frame an action runs:

```ron
[
    (300, SetDebug(Contacts, true)),
    (1030, SetGravity((0.0, 0.0, 0.0))),
    (1700, SetTimeScale(0.25)),
    (2400, Pause),
    (2460, Step),
    (2600, Capture("final")),
]
```

```sh
cargo run --release -p sandbox -- --preset falling-spheres \
  --script crates/sandbox/scripts/demo.ron \
  --capture out/ --telemetry out/telemetry.json
```

The interface buttons, the mouse, and scripts all go through exactly the same code path. What works in a script works by hand.

## Roadmap

The MVP is built in five stages, each verified before the next one starts. The details are in [docs/PLAN.md](docs/PLAN.md).

| Stage | What it brings | Status |
|---|---|---|
| **E0** | The workspace, free bodies, Euler integrators, and a fixed time step. | Done |
| **E1** | The XPBD solver and collisions between rigid bodies. | Done |
| **E2** | The window: renderer, camera, inspector, telemetry, and debug draw. | Done |
| **E3** | Springs, grabbing with the mouse, the Chaos Theory and Newton's Cradle presets, and JSON scene files. | Done |
| **E4** | Cloth with two-way collisions, tearing, and the **Gravity Net** preset. | Done |

That completes the MVP.

### After the MVP

The ideas from [docs/SPEC.md](docs/SPEC.md) that come next:

- **More presets.**
  - The Wind Tunnel: a cloth in the wind.
  - Structural Collapse: towers that fall down.
  - Jelly World: soft objects that keep their volume.
  - Orbital Mechanics: gravity between bodies.
  - Probability Machine: a Galton board.
  - Breaking Point: a bridge that breaks under load.
- **Advanced interactions.** Soft bodies, cloth that collides with itself, and continuous collision detection for very fast objects.
- **Eulerian physics.** Fluids on a grid, with vortices and viscosity, in the Vortex Laboratory preset.
- **GPU and web.** Compute shaders for huge scenes and a browser version with WebAssembly and WebGPU.

## How it is built

```mermaid
flowchart LR
    S[sandbox<br/>window, UI, scripts] --> R[renderer<br/>wgpu, camera, shaders]
    S --> P[presets<br/>scenes]
    S --> C[physics-core<br/>the engine]
    R --> C
    P --> C
```

| Crate | What it holds |
|---|---|
| `physics-core` | The engine: world, bodies, cloth, integrators, collisions, the XPBD solver, telemetry, and scene files. It depends only on `glam`, `serde`, and `serde_json`. It never knows a window exists. |
| `renderer` | Draws one snapshot of the world per frame with wgpu. It never changes the physics. |
| `presets` | Each scene, built only through the engine's public API. |
| `sandbox` | The app: window, interface, scripts, screenshots, and telemetry. |

## How we know it works

- **Tests against analytic solutions.** Free fall against the exact formula, spring energy, angular momentum conservation, pendulum and spring periods, pins carrying the cloth's weight, momentum conserved through the cloth, and save and reload giving the same world. Run them with `cargo test --workspace`.
- **Determinism.** The same scene with the same inputs gives the same bits, every time.
- **Lanes.** Each stage runs ten checks on the real binary, with screenshots and telemetry, and each one has a numeric pass condition.
- **Measured performance.** With 1000 spheres, a physics step takes 3.5 ms and the p95 frame is 8.6 ms, against a 16.7 ms limit. Loading the largest scene file takes 0.9 ms, and an 80 by 80 cloth steps in 3 ms. The numbers are in [docs/perf.md](docs/perf.md).

## Documents

- [docs/ENGINE.md](docs/ENGINE.md) explains how the engine works and what every part of the interface means.
- [docs/PHYSICS.md](docs/PHYSICS.md) explains the math behind each scene, with formulas and code.
- [docs/SPEC.md](docs/SPEC.md) is the original project specification.
- [docs/PLAN.md](docs/PLAN.md) is the MVP plan, stage by stage, with its evidence.
- [docs/perf.md](docs/perf.md) holds the performance measurements.
