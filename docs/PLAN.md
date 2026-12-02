# Euler MVP plan

Euler is a from-scratch Rust physics engine with a 3D sandbox, specified in `docs/SPEC.md`. This plan delivers the MVP, spec phases 0 to 4, ending in the Gravity Net preset. A heavy sphere falls onto a pinned cloth, deforms it, rebounds, and can tear it.
The rule the program enforces is that no unit lands on how it looks. Each unit lands on headless physical tests with analytic predicates, plus scripted runs of the real binary.
One design call reorders the spec. A single XPBD solver handles rigid contacts, joints, and cloth from E1 on, so two-way cloth coupling in E4 needs no solver rewrite. Appendix B has the reasoning.
Units in order are E0, E1, E2, E3, E4. Each depends on the one before it.

## How to read this

One box is one unit of work. Every box names the evidence that checks it. A nested box is a sub-step of the box above it. Check a box only when its evidence exists, a file, a log line, a screenshot, a test run, or a SHA. The body is a how-to. The appendices explain and record.

The program runs `pstack/skills/poteto-mode/playbooks/autopilot-stack.md`, because the units are sequenced and coupled and the operator lands them. Every unit stops at stack-ready. The operator reviews and merges each branch into `main` bottom-up. E2, E3, and E4 are review-gated.

This plan wins where it differs from `docs/SPEC.md`. The deltas are these. XPBD arrives in E1 instead of phase 3, and tearing arrives in E4 instead of phase 5. `RigidBody` gains `prev_position` and `prev_orientation`, and `inverse_inertia_local` is a principal-axis `Vec3` instead of a `Mat3`. Solver defaults are 10 substeps of 1 iteration, from the E1 prototype, instead of the spec's 2 substeps and 8 iterations. Velocities take each positional correction divided by h as it lands, instead of differencing `prev_*`, because differencing f32 positions breaks the free-fall closed form. Static friction lives in the velocity pass. Scene files store the tick rate in Hz instead of a `timestep` float.

The repository is local with no remote yet, so a unit is a branch (`e0-foundation` and so on), not a forge PR. Each branch is based on the one before it. If the operator adds a GitHub remote, each branch becomes a PR with the same section as its body.

Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked.

## Program checklist

### Arm the program

- [ ] State the protocol and this plan to the operator, then stop. Start execution only on the operator's explicit go.
- [ ] Read these at program start. Re-read them at every tick.
  - [ ] Skipped in Claude Code. Reads of `git show origin/main:<path>` need a remote and there is none. Read the local plugin copies under `~/.claude/plugins/cache/cursor-plugins/pstack/0.15.30/` instead.
  - [ ] `skills/poteto-mode/playbooks/autopilot-stack.md` and `skills/poteto-mode/playbooks/autopilot-full.md`
  - [ ] `skills/swarm/SKILL.md`
  - [ ] `skills/poteto-mode/playbooks/opening-a-pr.md`
  - [ ] `docs/SPEC.md` in this repository, sections 4 to 7, 12, and 13
- [ ] On the operator's go, arm the audit tick as `/loop 1h` with the tick prompt below, but only if the operator steps away. In an attended session the operator is the audit.
- [ ] Use this tick prompt, verbatim. "Re-read the execution playbook. Audit the operation against it and fix drift in this tick. Probe every active lane and judge progress by side effects only. Stand down a stuck lane and dispatch its replacement now. Then post a short status message to the operator in chat only when the audit found a tracked change that no earlier status message reported, such as a branch opened, a code-ready head, a round launched or closed, a verdict, a merge, a stuck agent and the action taken, a blocker added or cleared, or a decision only the operator can make. Name every such change and nothing else. If the audit found none, end the turn with no reply text. Either way, log this tick's row in your decision trail."
- [ ] On the operator's hold or stand-down, send every owner a zero-writes order at once.

### Spawn owners

- [ ] Spawn one fresh `pstack:poteto-agent` owner per unit, with this plan section, `docs/SPEC.md`, and the parent branch tip in its brief.
- [ ] Follow this dependency graph. Each unit branches from the tip of the unit before it.
  - [ ] E0 is first and branches from `main`.
  - [ ] E1 after E0. E2 after E1. E3 after E2. E4 after E3.
- [ ] Hold the file boundaries.
  - [ ] `crates/physics-core/**` never imports `renderer`, `sandbox`, `wgpu`, `winit`, or `egui`. Check with `cargo tree -p physics-core` in every unit.
  - [ ] `crates/presets/**` builds scenes only through the public `physics-core` API and holds no physics of its own.
- [ ] Hold the review gate. E2, E3, and E4 change an interaction. They wait for the operator's review in chat with screenshots and a video before merge.

### PR mechanics, for every PR

- [ ] Resolve the forge once. There is no remote, so every unit is a local branch. Skipped in Claude Code. `gh pr create` and `origin pr` until the operator adds a remote.
- [ ] Run `cargo fmt --check`, `cargo clippy --workspace --all-targets -- -D warnings`, and `cargo test --workspace` before each stack-ready report.
- [ ] Run `/deslop` before each commit and `/no-comments` before review, from their local skill files.
- [ ] Skipped in Claude Code. Bugbot triage. No forge, so no Bugbot.
- [ ] Rebase onto the parent branch tip before the stack-ready report. Only the root rebases the chain.

### Verdict and merge, for every PR

- [ ] A full swarm runs once, at the stack-ready head, per `skills/swarm/SKILL.md`. One gates lane runs the commands in PR mechanics. The live lanes come from the unit's **Verify, live** block, the perf lane from its **Verify, perf** block, and two audit lanes read the diff and the receipts and distrust the report. Audit lane one checks the physics against `docs/SPEC.md`. Audit lane two checks the crate boundary and allocation-free ticks.
- [ ] Clean only when every lane is `PASS`. Findings go back to a fresh owner with consolidated scope.
- [ ] The root appends the clean branch to the chain. The operator merges bottom-up with `git merge --ff-only`. A rebase that leaves `git patch-id` unchanged keeps its verdict.

### Boot recipe, for every live lane

Lanes run locally on the operator's Mac (Apple M5, Metal). There are no cloud VMs, so lanes run in sequence through one script, not on separate machines.

- [ ] `git checkout <head SHA>` in a fresh worktree.
- [ ] Headless units (E0, E1) run `cargo run --release -p physics-core --example <scenario> -- --telemetry <out.json>`. Ready means the process exits 0.
- [ ] Visual units (E2 on) run `cargo run --release -p sandbox -- --preset <name> --script <lane.ron> --capture <dir> --telemetry <out.json>`. The sandbox replays the input script, writes PNG frames at the frames the script names, and exits. That script is the control surface, because no control skill drives a native winit window.
- [ ] Save every screenshot or telemetry artifact to `/tmp/swarm-<unit>/worker-<n>/<slug>` and return the paths with the report.

## Scaffold the workspace and integrate free bodies (E0)

**Depends on.** None.

**Files.**

- [x] Create `Cargo.toml` as a workspace with members `crates/physics-core`, `crates/renderer`, `crates/sandbox`, `crates/presets`. Only `physics-core` has code in E0, the rest are empty stubs.
- [x] Create `crates/physics-core/src/{lib.rs,world.rs,body.rs,integrator.rs,telemetry.rs}`.
- [x] Create `crates/physics-core/tests/analytic.rs` and `crates/physics-core/examples/{free_fall.rs,mass_spring.rs}`.
- [x] Create `crates/physics-core/benches/step.rs`.
- [x] Create `rust-toolchain.toml` pinned to 1.96.0.

**Build.**

- [x] Data shape first, in `body.rs`. `RigidBody` holds `position`, `orientation`, `prev_position`, `prev_orientation`, `linear_velocity`, `angular_velocity`, `force`, `torque`, `inverse_mass`, `inverse_inertia_local` as a principal-axis `Vec3`, `collider`, `material`, and `body_type`. `BodyType` is `Static`, `Dynamic`, or `Kinematic`, and a static body has zero inverse mass instead of a branch per call site. The `prev_*` fields are there now because the E1 solver derives velocities from them.
- [x] `World` in `world.rs` owns `config: WorldConfig`, `bodies: Vec<RigidBody>`, and `tick: u64`, with `spawn(RigidBodyBuilder) -> BodyId` and `step()`. `BodyId` is a newtype index.
- [x] `Integrator` in `integrator.rs` is an enum, `ExplicitEuler` or `SemiImplicitEuler`, chosen in `WorldConfig` and switchable at runtime. Rotation integrates the quaternion from angular velocity and renormalizes. The gyroscopic term is applied as in Müller 2020, equation 8.
- [x] `FixedStepper` owns the time accumulator, `advance(frame_dt) -> ticks_run`, clamped at `max_ticks_per_frame`, and exposes the interpolation alpha for rendering.
- [x] `Telemetry` reports kinetic, potential, and total energy, linear and angular momentum, and tick time. Examples write it as JSON lines.

**You see.**

- [x] `cargo run --release -p physics-core --example mass_spring -- --dt 0.1` prints final `E/E0` near 7.3 for explicit Euler and inside 0.9 to 1.1 for semi-implicit Euler.

**Verify, unit.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked.

- [x] `tests/analytic.rs` gains `free_fall_matches_discrete_solution`. Height at 1 s matches the semi-implicit closed form `y0 - g t² / 2 - g dt t / 2` within 1e-4 m. The `g dt t / 2` term is the method's exact first-order error, about 0.041 m at dt of 1/120 s. Run `cargo test -p physics-core`.
- [x] `free_fall_converges_first_order` halves dt and expects the error against `y0 - g t² / 2` to halve within 1 percent.
- [x] `mass_spring_energy` asserts explicit `E/E0` above 5 and semi-implicit `E/E0` inside 0.9 to 1.1 after 20 s at dt of 0.1 s.
- [x] `torque_free_spin_conserves_angular_momentum` spins a box with distinct principal moments near the intermediate axis for 10 s. World-frame angular momentum drifts under 1 percent.
- [x] `fixed_stepper_is_frame_rate_independent` feeds 1/30, 1/144, and jittered frame times and gets the same state as plain fixed ticks.
- [x] `same_input_same_bits` runs one scene twice and compares state bytes for equality.

**Verify, live.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked. Four lanes on `inherit-parent` at the PR head, per the boot recipe. E0 has no window, so its surface is the example binaries. Ten lanes would repeat the unit tests.

- [x] Lane 1. Regression lane against trunk. Trunk is an empty repository, so record that and gate the free fall example at head. Save `free-fall.json`. Pass when the final height matches the discrete closed form within 1e-4 m.
- [x] Lane 2. Run the mass spring example at dt of 0.02, 0.1, and 0.2 s. Save `mass-spring.json`. Pass when explicit `E/E0` grows with dt and semi-implicit stays inside 0.8 to 1.2 at every dt.
- [x] Lane 3. Run the free fall example twice with the same config. Save `determinism.txt`. Pass when the two telemetry files are byte-identical.
- [x] Lane 4. Run the free fall example with a forced 0.5 s frame hitch. Save `hitch.json`. Pass when one frame runs no more than `max_ticks_per_frame` ticks and the run finishes.

**Verify, perf.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked.

- [x] Metric. Mean tick time for 1000 free dynamic bodies. Trunk has no engine, so the metric is an absolute budget for the work the diff adds.
- [x] Probe. `cargo bench -p physics-core --bench step`, three runs.
- [x] Baseline. Record the E0 number in `docs/perf.md`. Every later unit compares against it.
- [x] Rule. Fail above 0.1 ms per tick on the M5.

**Review gate.** None. E0 is not review-gated.

**Merge.**

- [x] Root's clean verdict at the exact head SHA.
- [x] Skipped in Claude Code. Bugbot triage, no forge.
- [x] Rebased onto `main` after the verdict, patch-id unchanged.
- [x] The operator runs `git merge --ff-only e0-foundation` on `main`.

## Add the XPBD solver and rigid contacts (E1)

**Depends on.** E0.

**Files.**

- [x] Create `crates/physics-core/src/solver/{mod.rs,constraint.rs,contact.rs,joint.rs}`.
- [x] Create `crates/physics-core/src/collision/{mod.rs,broad.rs,narrow.rs}`.
- [x] Edit `world.rs` to run the substep loop.
- [x] Create `crates/physics-core/tests/contacts.rs` and examples `drop.rs`, `stack.rs`, `pendulum.rs`, `slide.rs`, `crowd.rs`.
- [x] Edit `benches/step.rs` with the 1000-sphere scene.

**Build.**

- [x] Data shape first. `BodyRef` is `Rigid(BodyId)` or `Static`, and E4 adds `Particle(ParticleId)`. `Constraint` is an enum over `Distance`, `Attachment`, and `Contact`. Each variant stores its `BodyRef`s, local anchor points, compliance, and its Lagrange multiplier. One `solve_position` per variant uses the generalized inverse mass `w = 1/m + (r × n)ᵀ I⁻¹ (r × n)`. That formula is what lets cloth particles join the same solver later.
- [x] `World::step` runs the spec section 5 pipeline as Müller 2020 algorithm 2. Each substep predicts with semi-implicit Euler, solves positions, derives velocities from `prev_*`, then solves velocities for restitution and dynamic friction.
- [x] Broad phase is sweep and prune on AABBs along the axis of largest variance. Narrow phase does sphere-sphere, sphere-plane, sphere-OBB, OBB-plane, and SAT box-box with contact manifolds.
- [x] Prototype first. Measure stacking stability at the spec default (2 substeps, 8 iterations) against Müller's choice (20 substeps, 1 iteration), then set the `WorldConfig` default from the result. Record it in Appendix A.

**You see.**

- [x] `cargo run --release -p physics-core --example stack` prints a 10-box tower settling with max speed under 0.01 m/s after 3 s.

**Verify, unit.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked.

- [x] `tests/contacts.rs` gains `elastic_head_on_swaps_velocities`. Equal spheres at restitution 1 exchange velocities with momentum error under 1e-4 and energy error under 1 percent. Run `cargo test -p physics-core`.
- [x] `inelastic_loses_expected_energy` checks the post-impact energy against `e²` of the normal kinetic energy, within 2 percent.
- [x] `bounce_apex_ratio` drops a sphere at restitution 0.6 and expects the apex ratio near 0.36, within 5 percent.
- [x] `friction_stopping_distance` slides a box at μ of 0.3 and expects `v² / (2 μ g)` within 5 percent.
- [x] `pendulum_small_angle_period` checks `2π √(L/g)` within 1 percent.
- [x] `tower_settles` checks 10 boxes for under 0.01 m/s and under 1 cm of top drift after 3 s.

**Verify, live.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked. Six lanes on `inherit-parent` at the PR head, per the boot recipe. The surface is still the example binaries.

- [x] Lane 1. Regression lane against trunk. Run the free fall example on E0 and on E1. Save `free-fall-regression.json`. The substep loop changes the step size, so the two runs differ by design. Pass when each matches the discrete closed form at its own step size `h = dt / substeps` within 1e-4 m.
- [x] Lane 2. Run `drop` at restitution 0, 0.6, and 1. Save `drop.json`. Pass when apex ratios are near 0, 0.36, and 1 within 5 percent.
- [x] Lane 3. Run `stack` for 30 s. Save `stack.json`. Pass when the tower stays standing and its max speed stays under 0.01 m/s from 3 s on.
- [x] Lane 4. Run `slide` at μ of 0, 0.3, and 0.8. Save `slide.json`. Pass when stopping distances match the analytic value within 5 percent and μ of 0 never stops.
- [x] Lane 5. Run `pendulum` at 5 and 60 degrees. Save `pendulum.json`. Pass when the 5 degree period is within 1 percent of `2π √(L/g)` and the 60 degree period is longer.
- [x] Lane 6. Run `crowd`, 1000 spheres in a box, for 10 s. Save `crowd.json`. Pass when no sphere ends below the floor or outside the walls.

**Verify, perf.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked.

- [x] Metric. Mean tick time for the 1000-sphere `crowd` scene, plus the E0 free-body bench.
- [x] Probe. `cargo bench -p physics-core --bench step` on E0 and on E1, interleaved three times each.
- [x] Baseline. Record the E0 free-body number first.
- [x] Rule. Run the free-body bench at 1 substep with bodies spread so no AABBs overlap. It fails above 0.1 ms, and the report states its ratio to E0's 8.66 µs, since the broad phase now runs on every tick. A 5 percent rule against E0 would fail by construction, because the default 2 substeps double the integration work. The crowd scene fails above 4 ms per tick, the budget that keeps two 120 Hz ticks inside one 60 FPS frame with room to render.

**Review gate.** None. E1 is not review-gated.

**Merge.**

- [x] Root's clean verdict at the exact head SHA.
- [x] Skipped in Claude Code. Bugbot triage, no forge.
- [x] Rebased onto `e0-foundation` after the verdict, patch-id unchanged.
- [x] The operator merges `e1-solver` into `main` with `--ff-only` after E0.

## Build the visual sandbox (E2)

**Depends on.** E1.

**Files.**

- [x] Create `crates/renderer/src/{lib.rs,camera.rs,mesh.rs,pipeline.rs,debug_draw.rs}` and `assets/shaders/{lit.wgsl,lines.wgsl}`.
- [x] Create `crates/sandbox/src/{main.rs,app.rs,inspector.rs,script.rs,capture.rs}`.
- [x] Create `crates/presets/src/{lib.rs,falling_spheres.rs}`.
- [x] Create `crates/sandbox/scripts/*.ron`, one per live lane.

**Build.**

- [x] The renderer reads one immutable `Snapshot` per frame from `physics-core` and interpolates with the stepper's alpha. It never holds a mutable world.
- [x] `sandbox` runs winit, wgpu, and egui. It has an orbital camera, a preset list, an inspector for world and body parameters, play, pause, step, reset, and time scale, plus debug draw toggles for AABBs, contacts, normals, and wireframe.
- [x] `physics-core` exposes read-only contact points and normals from the last substep for debug draw. E1 keeps them private.
- [x] `script.rs` replays a RON list of timed `UiCommand`s (pause, step, set a parameter, camera orbit, toggle, capture, quit). The inspector emits the same `UiCommand`s, so a scripted run and a hand run take one code path.
- [x] `capture.rs` reads the swapchain frame back to PNG at the frames the script names. `--telemetry` writes JSON lines each tick.

**You see.**

- [x] `cargo run --release -p sandbox -- --preset falling-spheres` opens a dark window where spheres fall and rest on a grid floor, with an FPS and Hz overlay.

**Verify, unit.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked.

- [x] `crates/sandbox/tests/script.rs` gains `script_replay_matches_direct_api`. A scripted pause, three steps, and a resume reach the same world state as the same calls on `World`. Run `cargo test --workspace`.
- [x] `crates/renderer/tests/camera.rs` gains `orbit_keeps_target_distance`.

**Verify, live.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked. Ten lanes on `inherit-parent` at the PR head, per the boot recipe.

- [x] Lane 1. Regression lane against trunk. Run the falling spheres scene headless on E1 and through the sandbox on E2. Save `regression.json`. Pass when the physics telemetry is byte-identical, since rendering must not change physics.
- [x] Lane 2. Run `boot.ron` and capture frame 240. Save `boot.png`. Pass when the frame is not uniform and every sphere rests on the floor in telemetry.
- [x] Lane 3. Run `pause.ron`, which pauses for 60 frames. Save `pause.png`. Pass when the tick count does not change during the pause.
- [x] Lane 4. Run `step.ron`, which pauses and steps three times. Save `step.png`. Pass when the tick count rises by exactly three.
- [x] Lane 5. Run `reset.ron`. Save `reset.png`. Pass when the state after reset equals the initial snapshot byte for byte.
- [x] Lane 6. Run `gravity-zero.ron`, which sets gravity to 0 mid-fall. Save `gravity-zero.png`. Pass when vertical velocity stays constant after the change.
- [x] Lane 7. Run `time-scale.ron` at 0.25. Save `time-scale.png`. Pass when simulated time per wall second is 0.25 within 2 percent.
- [x] Lane 8. Run `debug-draw.ron`, which toggles contacts and AABBs. Save `debug-on.png` and `debug-off.png`. Pass when the two frames differ by more than 1 percent of pixels and the physics telemetry is identical.
- [x] Lane 9. Run `orbit.ron`, which orbits the camera 90 degrees. Save `orbit.png`. Pass when the frame differs from `boot.png` and the physics telemetry is identical.
- [x] Lane 10. Run `crowd.ron` with 1000 spheres. Save `crowd.png`. Pass when p95 frame time in telemetry stays under 16.7 ms.

**Verify, perf.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked.

- [x] Metric. Physics tick time for `crowd` at E1 and E2, and p95 frame time for the sandbox with 1000 spheres at E2.
- [x] Probe. `cargo bench -p physics-core --bench step` on E1 and E2, interleaved three times each, then lane 10's telemetry.
- [x] Baseline. Record the E1 crowd tick first.
- [x] Rule. The tick regresses no more than 5 percent against E1. Frame p95 fails above 16.7 ms.

**Review gate.** The operator reviews before merge.

- [x] Copy the screenshots from lanes 2, 8, and 9 into `docs/review/e2-review-<slug>.png`.
- [x] Record a 30 to 60 second video of the sandbox with `screencapture -v`. Save it as `docs/review/e2-review.mp4`. Recorded at `a77c388` from `demo.ron`, 39.7 s, converted to 1080p HEVC with `avconvert` (73 MB), kept out of git.
- [x] Post the screenshots and the video in chat. Stop at stack-ready. Wait for the operator's click.

**Merge.**

- [x] Root's clean verdict at the exact head SHA. All ten lanes passed again at `a77c388`, the head before this docs-only commit.
- [x] Skipped in Claude Code. Bugbot triage, no forge.
- [x] Rebased onto `e1-solver` after the verdict, patch-id unchanged.
- [x] The operator merges `e2-sandbox` into `main` with `--ff-only` after E1. Done at `8673cd0` on the operator's word, then pushed to `origin`, which is `github.com/LucaCevasco/euler.fun`.

## Add joints, mouse grab, presets, and scene files (E3)

**Depends on.** E2.

**Files.**

- [x] Edit `crates/physics-core/src/solver/joint.rs` to add the `Spring` and `Grab` constraints.
- [x] Create `crates/physics-core/src/scene.rs` with serde types for scene files.
- [x] Create `crates/presets/src/{chaos_theory.rs,newtons_cradle.rs}` and `assets/scenes/{chaos-theory,newtons-cradle,falling-spheres}.json`.
- [x] Edit `crates/sandbox/src/app.rs` for `--scene <path>` and mouse grab.

**Build.**

- [x] `Spring` is a `Distance` constraint whose compliance is `1/k`, so it is a constructor and not a new solver path.
- [x] `Grab` is a temporary `Attachment` from a picked body point to the cursor ray, created on mouse down and removed on release.
- [x] `Scene` matches the spec section 12 JSON with a `version` field, parsed and validated at load. A bad file returns an error naming the field, and the sandbox shows it instead of crashing.
- [x] Every preset is a `Scene` value. The sandbox loads presets and files through one path.
- [x] A `Scene` can set its own `substeps`. Chaos Theory and Newton's Cradle raise theirs, because XPBD damping at the global default of 10 substeps costs a pendulum about 13 percent of its energy in 20 s, measured in E1.
- [x] `assets/scenes/*.json` are generated by serializing the preset `Scene` values, never written by hand, and the world block stores `tickRateHz` instead of `timestep`. The spec's `0.008333333` parses to a different f32 than `1.0 / 120.0`, which would break byte-identical lanes.

**You see.**

- [x] The Chaos Theory preset shows two double pendulums 1e-6 rad apart whose trails split after a few seconds.

**Verify, unit.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked.

- [x] `tests/joints.rs` gains `spring_period_matches_k`, which checks `2π √(m/k)` within 2 percent. Run `cargo test --workspace`.
- [x] `tests/scene.rs` gains `scene_round_trip`, where load, save, and reload give an identical world hash, and `bad_scene_names_field`.
- [x] `double_pendulum_energy_bounded` checks total energy drift under 5 percent over 20 s at the Chaos Theory preset's own substep count.

**Verify, live.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked. Ten lanes on `inherit-parent` at the PR head, per the boot recipe.

- [x] Lane 1. Regression lane against trunk. Run E2's `boot.ron` on E2 and on E3. Save `regression.png`. Pass when the physics telemetry is byte-identical.
- [x] Lane 2. Run the Chaos Theory preset for 20 s. Save `chaos.png`. Pass when the angle gap between the twin pendulums passes 0.1 rad and each energy drift stays under 5 percent.
- [x] Lane 3. Run the Newton's Cradle preset, built with 1 mm gaps between balls, with one ball pulled back. Save `cradle.png`. Pass when the far ball leaves with at least 90 percent of the striker's speed and the middle balls barely move.
- [x] Lane 4. Run a spring scene at three stiffness values. Save `spring.png`. Pass when the periods match `2π √(m/k)` within 2 percent.
- [x] Lane 5. Run `--scene assets/scenes/falling-spheres.json`. Save `scene-file.png`. Pass when the telemetry matches the built-in preset byte for byte.
- [x] Lane 6. Run `--scene` on a file with a missing `radius`. Save `bad-scene.png`. Pass when the sandbox shows an error naming `radius` and keeps running.
- [x] Lane 7. Run `grab.ron`, which grabs a sphere, lifts it 1 m, and releases it. Save `grab.png`. Pass when the sphere follows within 5 cm while held and falls freely after release.
- [x] Lane 8. Run `compliance-live.ron`, which edits a spring's compliance in the inspector mid-run. Save `compliance.png`. Pass when the oscillation period changes to the new analytic value.
- [x] Lane 9. Run the energy panel on the pendulum scene. Save `energy-panel.png`. Pass when the on-screen drift equals the telemetry drift.
- [x] Lane 10. Run a save from the sandbox, then reload the saved file. Save `save-reload.png`. Pass when the world hash is unchanged.

**Verify, perf.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked.

- [x] Metric. Crowd tick time at E2 and E3, and scene load time for the largest preset file at E3.
- [x] Probe. `cargo bench -p physics-core --bench step` on E2 and E3, interleaved three times each, plus a `scene_load` bench at E3.
- [x] Baseline. Record the E2 crowd tick first.
- [x] Rule. The tick regresses no more than 5 percent. Scene load fails above 50 ms.

**Review gate.** The operator reviews before merge.

- [x] Copy the screenshots from lanes 2, 3, and 7 into `docs/review/e3-review-<slug>.png`.
- [x] Record a 30 to 60 second video of Chaos Theory, Newton's Cradle, and a mouse grab with `screencapture -v`. Save it as `docs/review/e3-review.mp4`. 35.7 s from `demo-e3.ron`, trimmed so no desktop shows, kept out of git.
- [x] Post the screenshots and the video in chat. Stop at stack-ready. Wait for the operator's click. Posted with the PR.

**Merge.**

- [x] Root's clean verdict at the exact head SHA. The root reran the gates at `d3a2443` (46 tests) and reviewed the diff and screenshots. The ten lanes passed in the owner's run at `d3a2443`. The root's own lane rerun stopped at lane 1 because the display was asleep and no window could come on screen.
- [x] Skipped in Claude Code. Bugbot triage, no forge.
- [x] Branched from `main` at `61c144e`, which already holds E2, so no rebase was needed.
- [x] The operator merges `e3-joints` into `main` with `--ff-only` after E2. Merged as PR #2 at `621f8d4`, a merge commit instead of a fast-forward.

## Simulate cloth and ship Gravity Net (E4)

**Depends on.** E3.

**Files.**

- [x] Create `crates/physics-core/src/cloth.rs`.
- [x] Edit `crates/physics-core/src/solver/constraint.rs` to add `BodyRef::Particle`. No `Bending` variant was needed, since bending is a distance link across two cells.
- [x] Edit `crates/physics-core/src/collision/narrow.rs` for particle-sphere and particle-OBB contacts.
- [x] Create `crates/presets/src/gravity_net.rs`, `assets/scenes/gravity-net.json`, and `crates/physics-core/tests/cloth.rs`.
- [x] Edit `crates/renderer/src/mesh.rs` to upload a dynamic cloth mesh each frame.

**Build.**

- [x] `Cloth` from spec section 7 keeps particles in `World.particles` as one contiguous `Vec<Particle>`, and each cloth holds an index range. Constraints point at particles through `BodyRef::Particle`, so they join the E1 solver with no second loop.
- [x] `ClothBuilder::grid(n, m)` emits structural, shear, and bending constraints, each with its own compliance from `ClothMaterial`. Pins are particles with zero inverse mass.
- [x] Particle contacts with rigid bodies are `Contact` constraints between `Particle` and `Rigid`. The rigid side gets the reaction through the generalized inverse mass, which is two-way coupling with rotation. One-way coupling is a flag that gives the rigid side zero inverse mass in that constraint.
- [x] Tearing removes a link when `λ / h²` passes `tear_threshold`. The spec puts tearing in phase 5, but Gravity Net needs it and XPBD already computes the force. Any link kind can tear, and a torn stretch link also cuts the bending links across it. Tearing is off by default and the inspector turns it on at 400 N.

**You see.**

- [x] `cargo run --release -p sandbox -- --preset gravity-net` drops a 4 kg sphere on a 40 by 40 cloth pinned at every third edge particle, 52 pins. The cloth sags, the sphere rebounds and settles, and a 200 kg sphere tears a hole in the middle and falls through while the net stays hung. Corner pins were dropped because they tore the net off its corners, see Appendix A.

**Verify, unit.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked.

- [x] `tests/cloth.rs` gains `pins_carry_cloth_weight`. Pin reactions sum to the cloth weight within 2 percent at rest. Run `cargo test --workspace`.
- [x] `coupling_conserves_momentum` checks that, during impact, the sphere's momentum loss equals the cloth's gain plus the pin impulse within 5 percent.
- [x] `sag_grows_with_mass` checks that sag depth rises strictly for 1, 4, and 16 kg spheres.
- [x] `no_tunneling_at_drop_speed` drops the sphere from 5 m and checks that no particle passes inside the sphere by more than 1 cm.

**Verify, live.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked. Ten lanes on `inherit-parent` at the PR head, per the boot recipe.

- [x] Lane 1. Regression lane against trunk. Run E3's Chaos Theory and Newton's Cradle lanes on E3 and on E4. Save `regression.png`. Pass when the physics telemetry is byte-identical.
- [x] Lane 2. Run a cloth hanging from two corners. Save `hang.png`. Pass when pin reactions sum to the cloth weight within 2 percent.
- [x] Lane 3. Run Gravity Net with the 4 kg sphere. Save `gravity-net.png`. Pass when the sphere ends above the cloth with no particle inside it.
- [x] Lane 4. Run Gravity Net at 1, 4, and 16 kg. Save `sag.png`. Pass when sag depth rises with mass.
- [x] Lane 5. Run Gravity Net on a stiff net and on a soft one, stretch and shear compliance 1e-3. Save `rebound.png`. Pass when the sphere's vertical velocity turns positive after first contact on both, and the soft net dips deeper without the sphere reaching the floor.
- [x] Lane 6. Run Gravity Net with a 200 kg sphere and tearing on. Save `tear.png`. Pass when links break within 1 m of the sphere and none at a pin, the sphere ends below the cloth, every pin still carries over 0.01 N, and 4 kg and 16 kg drops tear nothing. Tightened after the first round, whose net fell off its corners and passed the old predicate on its letter.
- [x] Lane 7. Run Gravity Net with one-way coupling. Save `one-way.png`. Pass when the sphere's trajectory matches free fall to the floor while the cloth still deforms.
- [x] Lane 8. Drop a rotated box on the cloth. Save `box-on-cloth.png`. Pass when the box comes to rest on the cloth and its angular velocity decays to under 0.01 rad/s.
- [x] Lane 9. Run `stiffness-live.ron`, which lowers stretch stiffness in the inspector mid-run. Save `stiffness.png`. Pass when the sag deepens within one second of the change.
- [x] Lane 10. Run an 80 by 80 cloth with a sphere. Save `cloth-80.png`. Pass when p95 frame time stays under 16.7 ms.

**Verify, perf.** Tests alone are not sufficient verification. A PR is verified only when its unit, live, and perf boxes are all checked.

- [x] Metric. Crowd tick time at E3 and E4, plus tick time for an 80 by 80 cloth with one sphere at E4.
- [x] Probe. `cargo bench -p physics-core --bench step` on E3 and E4, interleaved three times each, plus a `cloth_80` bench at E4.
- [x] Baseline. Record the E3 crowd tick first.
- [x] Rule. The crowd tick regresses no more than 5 percent. The cloth tick fails above 4 ms.

**Review gate.** The operator reviews before merge.

- [x] Copy the screenshots from lanes 3, 5, and 6 into `docs/review/e4-review-<slug>.png`.
- [x] Record a 30 to 60 second video of Gravity Net at 4 kg and at 200 kg with `screencapture -v`. Save it as `docs/review/e4-review.mp4`. It runs 27.1 s, short of 30, because a calendar banner covered the window after that and was trimmed out. Kept out of git.
- [x] Post the screenshots and the video in chat. Stop at stack-ready. Wait for the operator's click. Posted with the PR.

**Merge.**

- [x] Root's clean verdict at the exact head SHA. The root reran the gates at `2b771cd` (59 tests) and reviewed the screenshots. Eleven lanes, the ten above plus a save-reload lane, passed in the fix owner's run. Commits `f32265c` and `c84cb69` are failing tests that land before their fixes, so they are red on their own.
- [x] Skipped in Claude Code. Bugbot triage, no forge.
- [x] Branched from `main` at `b4d0b88`, which already holds E3, so no rebase was needed.
- [ ] The operator merges `e4-cloth` into `main` with `--ff-only` after E3.

## Close the program

- [ ] Every box above is checked with its evidence.
- [ ] Reply to the operator with the report `autopilot-stack.md` names, with the stack root and tip, one verdict line per unit, and anything parked with its reason.

## Appendix A. Prototype evidence

- Solver defaults, settled in E1 on `e1-solver` at 9c32904. All runs at dt of 1/120 s. More substeps beat more iterations, as Müller 2020 reports. 10 substeps of 1 iteration is the most substeps that keeps the crowd tick under its 4 ms budget with margin.

| Substeps / iterations | Tower drift at 3 s | Tower drift at 30 s | 5 degree pendulum amplitude after 20 s | Settled crowd tick |
|---|---|---|---|---|
| 2 / 8 | 10.6 mm | 160 mm | 3.52 degrees | not benched |
| 4 / 2 | 9.8 mm | 92 mm | 4.20 degrees | not benched |
| 10 / 1 | 4.2 mm | 46 mm | 4.66 degrees | 3.33 ms |
| 12 / 1 | 1.6 mm | 13 mm | 4.72 degrees | 3.97 ms |
| 20 / 1 | 0.4 mm | 3 mm | 4.83 degrees | 6.08 ms |

- Newton's Cradle. A Gauss-Seidel position solver spreads the striker's momentum over touching balls instead of passing it to the far ball. Settled in E3 at d3a2443. With 1 mm gaps the far ball leaves at 100.0 percent of the striker's speed and the middle balls keep 0.21 percent. With the gaps closed it leaves at 30.2 percent.
- Pendulum substeps, settled in E3. Chaos Theory's worst twin drifts 7.8 percent at 120 substeps, 4.1 percent at 240, and 2.9 percent at 300, so the preset runs at 300. Newton's Cradle runs at 40.
- Gravity Net pins and tearing, settled in E4 at 2b771cd. All at 200 kg on the 40 by 40 net.

| Candidate | Outcome |
|---|---|
| Corner pins | 20 links torn, all at a pin. The net falls flat. Untorn peaks are 652 N at the pins and 219 N near the sphere. |
| Every edge particle pinned | Tears through the middle, but 12 pins carry under 0.01 N. |
| Every third edge particle, chosen | 63 links torn within 0.39 m of the sphere, none at a pin. The weakest pin holds 0.12 N. |
| Every thirteenth edge particle | Tears at the pins like corners. |
| 20 or 40 substeps, 4 or 10 iterations, corner pins | Still tears at the corners, at 2 to 4 times the cost. |
| Rigid inverse mass scaled at particle contacts | Tears at the corners at 10 times, and nothing tears at 100 times. It also breaks momentum. |
| Strain-based tearing, corner pins | No threshold separates a 16 kg drop at the pins from 200 kg near the sphere. Not built. |

  The threshold is 400 N, 2.2 times over the 16 kg peak of 181 N. Every threshold from 350 to 600 N tears a 200 kg drop through the middle.
- Readback cost, settled in E2. Capture renders into its own texture and encodes PNG off the frame thread. A capture frame costs 19.8 ms of CPU work against a 3.84 ms median, and the worst frame interval was 24.05 ms. Encoding on the frame thread had cost 310 ms per capture.

## Appendix B. Alternatives rejected

| Option | Why it lost |
|---|---|
| Sequential impulses for rigid bodies in E1, XPBD only for cloth | Two-way cloth coupling needs constraints shared by particles and rigid degrees of freedom. Two solvers means coupling by alternation, which jitters, or rewriting the contact solver in phase 4. The spec pipeline in section 5 (predict, solve positions, rebuild velocities, then restitution and friction) is already the XPBD rigid body algorithm, so choosing it costs nothing now. |
| Strict Eulerian engine from day one | The original idea said "eulerian physics for rigid bodies". Rigid bodies are naturally Lagrangian, and Eulerian grids model fluids. The spec keeps a grid solver for phase 6 behind the same world, and that is the default this plan applies. |
| Spec phase order with XPBD arriving in phase 3 | Joints come free once the solver exists, so the pendulum test and the distance constraint move into E1 and phase 3 shrinks to presets and scene files in E3. |
| Mass-spring cloth | Stiffness depends on timestep and iteration count, and stiff cloth explodes. XPBD compliance fixes both. |
| Ten lanes for E0 and E1 | Those units have no interactive surface. Extra lanes would rerun the unit tests under another name. |

## Appendix C. Risks

- No control skill drives a native window (E2 to E4). The `--script` replay and `--capture` readback are the control surface. The owner watches that the scripted path and the hand path stay one code path, which E2's `script_replay_matches_direct_api` guards.
- `screencapture -v` needs the macOS Screen Recording permission for the terminal (E2 to E4). The owner asks the operator to grant it before the first review gate. `ffmpeg` is not installed. `avconvert -p PresetHEVC1920x1080` turns the raw `.mov` into an `.mp4` about a quarter the size. Videos stay out of git because even 540p runs over 30 MB.
- Byte-identical regression lanes assume deterministic f32 math on one machine (E1 to E4). Any parallel reduction or hash-ordered iteration breaks them. The owner keeps the tick single-threaded and iterates in index order, as the spec requires for the MVP.
- Friction and stacking weak spots measured in E1 (E3, E4). A cube on a 15 degree slope creeps at 3.9e-3 m/s, because static friction lives in the velocity pass. A tower with ±1 mm and ±1 mrad start offsets reached 1.33e-2 m/s after 3 s in the worst of 8 seeds, over the 0.01 bound that the aligned tower meets. The aligned tower's top drifts 4.6 cm over 30 s. The fix candidate is holding slip in position for contacts that stuck in the previous substep. E4's lane 8 watches it.
- Codegen partitioning moves bench numbers by about 5 percent with no source change (E3, E4). E2's crowd tick read 4.5 percent slower than E1 with `step()` untouched, and both matched at 3.52 ms with `codegen-units = 1`. A unit that grows `physics-core` can cross the 5 percent rule with no real regression. The fix candidate is benching with `codegen-units = 1` on both sides.
- E2 sandbox details, fixed in E3. The energy panel now reads "ΔE vs start" and Hz reads 0 while paused. Hand input (orbit drag, zoom, click select, the pixel to viewport step of the grab, inspector widgets) still has no check, so the operator tries it by hand at each review gate.
- E3 leftovers. `lanes.py`, the E2 runner, no longer runs lane 1 because `falling_spheres.rs` now returns a `Scene`, and `lanes_e3.py` replaces it. `World::state_hash` uses `DefaultHasher`, which is stable only within one toolchain, and the toolchain is pinned. A scene file with a string where a number belongs names the entity but not the field. Hz at time scale 0 decays slowly instead of reading 0.
- E4 leftovers. The 4 kg default sags 0.355 m on edge pins against 0.64 m on corners, so it looks flatter. A 16 kg sphere takes 18 s to settle. The links next to the pins reach 308 N at 200 kg, only 1.3 times under the threshold. The codegen partitioning effect showed again, `cloth_80` reading 2.96 ms against 2.41 ms before a commit its step never runs, and matching with one codegen unit. A saved deformed cloth is about 148 KB.
- wgpu, winit, and egui change APIs between releases (E2). The owner pins exact versions in `Cargo.lock` and picks an egui release whose `egui-wgpu` matches the wgpu version.

## Appendix D. Links and reading list

- `docs/SPEC.md`, the full technical spec this plan delivers.
- Macklin, Müller, Chentanez. XPBD. Read before E1.
- Müller et al. 2020, Detailed Rigid Body Simulation with Extended Position Based Dynamics. Read before E1 and E4. Algorithm 2 is the E1 step loop.
- Glenn Fiedler, Integration Basics and Fix Your Timestep. Read before E0.
- Learn wgpu. Read before E2.
- E1 and E4 get `skills/how/SKILL.md` before design and `skills/interrogate/SKILL.md` before stack-ready, since the solver is the contested core.
- The decision trail lives in `docs/trail.md` per `skills/show-me-your-work/SKILL.md`.
