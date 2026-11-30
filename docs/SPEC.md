# Project Euler · Interactive Physics Engine

*Technical specification · v0.1 · Working name*

> This is the original specification, written before any code. Where [PLAN.md](PLAN.md) differs, the plan wins, and [ENGINE.md](ENGINE.md) describes what is actually built.

The idea is to build a **general-purpose physics simulation engine, developed from scratch**, together with an interactive visual environment where you can experiment with different physical phenomena, change their parameters in real time, and watch how the systems evolve.

I picture it as a mix of a physics engine, an experimental lab, and a creative sandbox. Not necessarily aimed at games, but at exploring computational physics as an end in itself.
**Cloth simulation**
*Cloth, deformation, and collisions.*
**Rigid bodies**
*Collisions, gravity, and structures.*
**Chaotic systems**
*Pendulums and dynamical systems.*
**Fluid dynamics**
*Fluids, vortices, and vector fields.*

## 1. Engine fundamentals

There is an important mathematical distinction for defining the architecture.

- **Euler's method.** A numerical integration algorithm for advancing a physical system in time.
- **Eulerian description.** Studies physical quantities at fixed points in space. It is used mainly in fluid dynamics.
- **Lagrangian description.** Follows each body or particle individually as it moves through space.

For what you propose, I would build a **hybrid engine**, Lagrangian at first, with semi-implicit Euler integration and an architecture that allows adding Eulerian grid simulations later.

This supports rigid bodies, cloth, springs, particles, and eventually fluids in the same simulation environment, without forcing every phenomenon to use the same algorithm.

## 2. Technology stack

I would choose **Rust** as the main language. It is an ideal project for working with applied math, memory optimization, concurrency, low-level programming, and the GPU.

| Component | Technology |
|---|---|
| Physics engine | Rust |
| 3D rendering | wgpu |
| Shaders | WGSL |
| Linear algebra | glam |
| User interface | egui |
| Window and events | winit |
| Scene serialization | Serde + JSON |
| Future parallelism | Rayon |
| Benchmarks | Criterion |
| Initial platform | Native desktop |
| Future platform | WebAssembly + WebGPU |

I would not use Unity, Unreal, Rapier, or other physics engines to solve the core simulation. The interesting part of the project is precisely implementing the algorithms.

I would use helper libraries for rendering, vector math, and UI. There is no point in reinventing the whole graphics stack to build a physics engine.

## 3. System architecture

The engine must work independently of the graphical application. That makes it possible to run headless simulations, write physics tests, run benchmarks, or eventually use it as a library in other projects.

```mermaid
flowchart TD
    A[Interactive Sandbox] --> B[Scene Manager]
    A --> C[Inspector & Controls]
    C --> D[Simulation World]
    B --> D
    D --> E[Rigid Body Solver]
    D --> F[Cloth & Soft Body Solver]
    D --> G[Eulerian Grid Solver]
    E <--> H[Collision & Coupling System]
    F <--> H
    G <--> H
    D --> I[State Snapshot]
    I --> J[wgpu Renderer]
    I --> K[Telemetry & Debugger]
```

### Repository layout

```text
project-euler/
├── Cargo.toml
├── crates/
│   ├── physics-core/
│   │   ├── math/
│   │   ├── world/
│   │   ├── rigid_body/
│   │   ├── integrators/
│   │   ├── collision/
│   │   ├── constraints/
│   │   ├── cloth/
│   │   ├── soft_body/
│   │   ├── fluids/
│   │   └── coupling/
│   ├── renderer/
│   ├── sandbox/
│   └── presets/
├── assets/
│   ├── shaders/
│   └── scenes/
├── tests/
├── benches/
└── docs/
    ├── SPEC.md
    └── PHYSICS.md
```

Dependencies must point one way. The renderer and the sandbox depend on the engine, but the engine must never depend on them.

## 4. Physics Core

### 4.1. Rigid bodies

Each rigid body has a translational and a rotational state, plus physical properties and a collision shape.

```rust
pub struct RigidBody {
    pub position: Vec3,
    pub orientation: Quat,

    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,

    pub force: Vec3,
    pub torque: Vec3,

    pub inverse_mass: f32,
    pub inverse_inertia_local: Mat3,

    pub collider: Collider,
    pub material: PhysicsMaterial,
    pub body_type: BodyType,
}

pub enum BodyType {
    Static,
    Dynamic,
    Kinematic,
}

pub enum Collider {
    Sphere { radius: f32 },
    Box { half_extents: Vec3 },
    Plane { normal: Vec3, offset: f32 },
}
```

The system must cover these:

- Gravity and external forces.
- Rotation and torque.
- Conservation of linear and angular momentum where it applies.
- Static and dynamic friction.
- Restitution and energy transfer.
- Static, dynamic, and kinematic bodies.

### 4.2. Numerical integration

The engine will start with **Semi-Implicit Euler** as the default integrator.

Acceleration comes from Newton's second law:

$$
\mathbf{a}=\frac{\mathbf{F}}{m}
$$

Then velocity is updated first and position second:

$$
\mathbf{v}_{t+\Delta t}=\mathbf{v}_t+\mathbf{a}_t\Delta t
$$

$$
\mathbf{x}_{t+\Delta t}=\mathbf{x}_t+\mathbf{v}_{t+\Delta t}\Delta t
$$

Rotation will use quaternions, the inertia tensor, and the Newton-Euler equations, including the gyroscopic term.

Semi-implicit integration is still simple to implement, but it usually behaves better than explicit Euler with respect to energy in oscillating systems.

An interesting differentiator for the project would be switching integrators in real time and comparing their results.

**Numerical integration lab.** An ideal undamped mass-spring system ($k = m = 1$, $x_0 = 1$, $v_0 = 0$), simulated for 20 s. With explicit Euler the relative energy $E/E_0$ grows on every step (by a factor of $1+\Delta t^2$), while with semi-implicit Euler it oscillates, bounded, around 1. With $\Delta t$ between 0.02 s and 0.2 s, the sandbox shows both curves and each method's final energy.

Additional planned integrators are Explicit Euler, Verlet, and Runge-Kutta 4. Each must document its limitations and its compatibility with the constraint solvers.

## 5. Simulation Pipeline

The simulation must run with a fixed timestep, independent of the rendering frame rate.

Proposed initial configuration:

| Parameter | Value |
|---|---:|
| Render target | 60 FPS |
| Physics tick | 120 Hz |
| Fixed timestep | 1/120 s |
| Solver substeps | 2 |
| Solver iterations | 8 |
| Earth gravity | -9.81 m/s² |
| Coordinate system | Y-up, right-handed |
| Units | SI, meters, kg, seconds |

```mermaid
flowchart TD
    A[Physics Tick] --> B[Apply External Forces]
    B --> C[Integrate Velocities]
    C --> D[Predict Transforms]
    D --> E[Broad Phase Collision]
    E --> F[Narrow Phase Collision]
    F --> G[Generate Constraints]
    G --> H[Solve Contacts and Constraints]
    H --> I[Reconstruct Velocities]
    I --> J[Apply Restitution and Friction]
    J --> K[Commit State]
    K --> L[Publish Snapshot]
```

A time accumulator will decouple the two loops, with visual interpolation between physics states and a cap on ticks per frame to avoid runaway backlogs.

The architecture will allow running physics on another thread later, but the MVP must be single-threaded to make debugging and reproducibility easier.

## 6. Collision Detection

The collision system will be split into three layers.
- **Broad phase.** Find potentially colliding pairs with AABBs and sweep and prune.
- **Narrow phase.** Compute whether they really collide, plus the normal, the depth, and the contact points.
- **Contact solver.** Resolve penetration, impulses, restitution, and friction while respecting masses and inertias.

Planned algorithms:

| Algorithm | Use | Stage |
|---|---|---|
| Sphere-sphere | Spheres | MVP |
| Sphere-plane | Surfaces | MVP |
| Sphere-OBB | Sphere against a rotated box | MVP |
| OBB-plane | Boxes against the ground | MVP |
| SAT | Box against box | MVP |
| GJK + EPA | General convex shapes | V2 |
| BVH | Meshes and complex scenes | V2 |
| Continuous Collision Detection | Fast objects | V2 |

Continuous detection will matter to avoid *tunneling*, when an object passes through a surface between two simulation steps without the collision being detected.

## 7. Cloth Simulation

This would be one of the core modules of the project, and probably one of the most visually fun.

A cloth is represented as a mesh of particles connected by physical constraints. Each vertex has a mass, a position, and a velocity.

I would implement Extended Position-Based Dynamics (**XPBD**) to solve the constraints. Unlike a traditional mass-spring system, it handles both stiff and elastic materials while reducing how much their stiffness depends on the timestep and the iteration count.

### Mathematical model

For two connected particles, the distance constraint is defined as follows.

$$
C(\mathbf{x}_i,\mathbf{x}_j)=
\|\mathbf{x}_i-\mathbf{x}_j\|-L_0
$$

Here $L_0$ is the original distance between the two particles.

XPBD adds a compliance parameter, inversely related to stiffness.

$$
\tilde{\alpha}=\frac{\alpha}{\Delta t^2}
$$

The solver iteratively computes the corrections needed to satisfy the constraints.

```rust
pub struct Cloth {
    pub particles: Vec<Particle>,
    pub triangles: Vec<[u32; 3]>,
    pub constraints: Vec<Constraint>,
    pub material: ClothMaterial,
}

pub struct Particle {
    pub position: Vec3,
    pub previous_position: Vec3,
    pub velocity: Vec3,
    pub inverse_mass: f32,
}

pub struct ClothMaterial {
    pub stretch_compliance: f32,
    pub shear_compliance: f32,
    pub bending_compliance: f32,
    pub damping: f32,
    pub friction: f32,
    pub tear_threshold: Option<f32>,
}
```

### Interaction between cloth and rigid bodies
*Two-way interaction. The body deforms the cloth and the cloth pushes back on the body.*

The interaction must support two modes.

- **One-way coupling.** The object changes the cloth, but the cloth does not affect the object.
- **Two-way coupling.** Both exchange forces and momentum. A cloth can hold, slow down, or bounce an object.

For the second mode, contacts must be solved through constraints shared by the cloth particles and the rigid body's degrees of freedom, including its rotational inertia.

Additional features are wind, self-collision, tearing, different densities, configurable elasticity, and dynamic anchor points.

## 8. Eulerian Fluid System

This would be the most mathematically ambitious extension, and the one that would make the project a truly hybrid Eulerian-Lagrangian engine.

Space will be discretized with a MAC grid, storing pressure at cell centers and velocity components on cell faces.

The physical model will be based on the Navier-Stokes equations for incompressible fluids.

$$
\frac{\partial \mathbf{u}}{\partial t}
+(\mathbf{u}\cdot\nabla)\mathbf{u}
=-\frac{1}{\rho}\nabla p
+\nu\nabla^2\mathbf{u}
+\mathbf{f}
$$

$$
\nabla\cdot\mathbf{u}=0
$$

```mermaid
flowchart TD
    A[Velocity Field] --> B[External Forces]
    B --> C[Advection]
    C --> D[Diffusion]
    D --> E[Pressure Poisson Solver]
    E --> F[Velocity Projection]
    F --> G[Updated Velocity Field]
    G --> H[Advect Density]
    G --> I[Fluid Solid Coupling]
```

I would start with a 2D fluid before extending it to three dimensions. Interaction with solids would start with static obstacles and later add dynamic objects pushed by the fluid's pressure.

## 9. Simulation Presets

Each preset must be a declarative scene, built through the engine's public APIs. It must not implement its own physics.

**01 · Gravity Net**

A hanging cloth onto which objects of different masses, speeds, and shapes are thrown. It can act as a net, a trampoline, or tear from too much tension.
*Cloth · Rigid bodies · Coupling*

**02 · The Wind Tunnel**

A hanging cloth exposed to gusts of wind. The user changes direction, strength, and turbulence. First with procedural forces, later with a simulated fluid.
*Cloth · Force fields*

**03 · Chaos Theory**

Several double pendulums that start with tiny angle differences. It shows how their trajectories diverge over time.
*Constraints · Chaos · Trajectories*

**04 · Structural Collapse**

Block towers that can be knocked down by objects or simulated earthquakes. It also serves to evaluate the contact solver's stability.
*Rigid bodies · Friction · Stacking*

**05 · Jelly World**

Deformable objects that roughly keep their volume, bounce, compress, and recover their shape.
*Soft bodies · Volume constraints*

**06 · Vortex Laboratory**

A fluid flowing around obstacles, showing how vortices form and letting you change its viscosity.
*Eulerian grid · Fluid dynamics*

**07 · Orbital Mechanics**

A system of celestial bodies under mutual gravitational attraction. You can change masses, velocities, and orbital conditions.
*N-body · Gravity · Energy conservation*

**08 · Newton's Cradle**

A configurable Newton's cradle for studying conservation of momentum and energy transfer.
*Momentum · Restitution · Constraints*

**09 · Probability Machine**

A Galton board where hundreds of spheres form an emergent statistical distribution from individual physical interactions.
*Collision · Emergent behavior · Statistics*

**10 · Breaking Point**

A suspension bridge loaded until its parts break.
*Stress · Constraints · Destruction*

## 10. User Interface

Aesthetically I would go for something minimal, dark, and scientific. A mix of Blender and a simulation lab, without needlessly complex textures.

The goal is for the physics to be the star.

Conceptual mockup of the desktop interface:
- **Top bar.** The name EULER · SIMULATION LAB.
- **Left.** The list of presets.
- **Center.** The 3D viewport with a status overlay (60 FPS · 120 Hz · SIMULATING).
- **Right.** The inspector, with sliders for gravity, time scale, iterations, substeps, stiffness, friction, and mass, and a wireframe toggle.
- **Bottom.** Playback controls (step back, pause, step forward, reset) and a timeline.

### Interface features

| Area | Feature |
|---|---|
| Scene explorer | Pick presets and load scenes |
| Inspector | Change physical properties in real time |
| Viewport | Orbit camera, zoom, and object selection |
| Simulation controls | Play, pause, reset, slow motion, and step |
| Object editor | Create bodies and apply forces by hand |
| Debug renderer | Normals, AABBs, contacts, vectors, and constraints |
| Telemetry | Kinetic and potential energy, momentum, and run times |
| Recording | Save and replay simulations, in V2 |

An especially interesting feature would be grabbing any object with the mouse through a temporary constraint and moving it physically within the scene.

## 11. Scientific Debugger

Instead of just showing FPS, the engine should help you understand what is happening physically.

Example panel (illustrative data, not real benchmarks):

| Metric | Value |
|---|---:|
| Total energy | 48.32 J (initial 48.50 J) |
| Energy drift | -0.37 % |
| Bodies | 128 |
| Contacts | 342 |
| Physics tick | 1.82 ms |

Next to the panel, a chart of kinetic, potential, and total energy over time.

The main metrics would be energy, momentum, constraint error, residual penetration, contact count, time per solver, and velocity field divergence for fluids.

This would give the project extra scientific value. Not just watching an attractive simulation, but judging whether the results make physical sense.

## 12. Public Engine API

The API must allow building scenes in code without depending on the visual interface.

An example of how it should look at the end of the MVP:

```rust
fn main() {
    let mut world = World::new(WorldConfig {
        gravity: Vec3::new(0.0, -9.81, 0.0),
        timestep: 1.0 / 120.0,
        substeps: 2,
        solver_iterations: 8,
        ..Default::default()
    });

    world.spawn(
        RigidBodyBuilder::sphere(0.5)
            .mass(4.0)
            .position(Vec3::new(0.0, 5.0, 0.0))
            .restitution(0.6)
            .build()
    );

    world.spawn_cloth(
        ClothBuilder::grid(40, 40)
            .size(6.0, 6.0)
            .position(Vec3::new(0.0, 2.0, 0.0))
            .pin_corners()
            .build()
    );

    Sandbox::new(world).run();
}
```

### Scene serialization

Scenes can also be written as JSON, to share them or change them without recompiling.

```json
{
  "version": 1,
  "name": "Gravity Net",
  "world": {
    "gravity": [0, -9.81, 0],
    "timestep": 0.008333333,
    "substeps": 2,
    "solverIterations": 8
  },
  "entities": [
    {
      "type": "cloth",
      "resolution": [40, 40],
      "size": [6, 6],
      "position": [0, 2, 0],
      "pins": "corners"
    },
    {
      "type": "rigidBody",
      "shape": "sphere",
      "radius": 0.5,
      "mass": 4,
      "position": [0, 5, 0]
    }
  ]
}
```

## 13. Testing & Physical Validation

The implementing AI should not consider a simulation working just because it looks right.

| Test | Validation |
|---|---|
| Free fall | Compare against the analytic solution |
| Elastic collision | Conservation of energy and momentum |
| Inelastic collision | Expected energy loss |
| Angular dynamics | Free rotation with no external torque |
| Pendulum | Compare the period for small angles |
| Static equilibrium | Stacked bodies without excessive jitter |
| Cloth equilibrium | Weight carried by the anchor points |
| Cloth coupling | Reaction on the bodies in contact |
| Fluid projection | Divergence goes down |
| Determinism | Same seed, configuration, and platform give the same result |

Every physics algorithm must have headless tests, even before there is an interface to visualize it.

## 14. Performance Requirements

These are initial performance targets, not guarantees.

| Scene | Target |
|---|---|
| Rigid bodies | 1,000 bodies |
| Cloth mesh | 80 × 80 vertices |
| 2D fluid grid | 256 × 256 cells |
| Rendering | 60 FPS |

*Individual targets for desktop test scenes, subject to benchmarks and reference hardware.*

Optimization strategy:
1. Start on the CPU.
2. Use contiguous data structures.
3. Avoid allocations during each tick.
4. Implement spatial partitioning.
5. Finally, move the massively parallel operations to compute shaders.

## 15. Development Roadmap

**Phase 0 · Mathematical Foundation**

Vectors, transforms, quaternions, integrators, world state, a fixed timestep, and analytic tests.

**Phase 1 · Rigid Body Engine**

Spheres, boxes, planes, collision detection, rotation, restitution, friction, and the contact solver.

**Phase 2 · Visual Sandbox**

The wgpu renderer, orbit camera, lighting, inspector, debug rendering, and object selection.

**Phase 3 · Constraint System**

XPBD, springs, distance constraints, pendulums, and anchors.

**Phase 4 · Cloth Dynamics**

Deformable meshes, structural, bending, and shear constraints, and collisions against rigid bodies. **MVP complete.**

**Phase 5 · Advanced Interactions**

Full two-way coupling, tearing, self-collision, soft bodies, and continuous collision detection.

**Phase 6 · Eulerian Physics**

MAC grid, advection, pressure solver, fluid-solid coupling, and extension to 3D.

**Phase 7 · GPU Acceleration**

Compute shaders, parallelism, massive scenes, and exploring WebAssembly.

## 16. Instructions for the implementing AI

This would be the initial prompt that goes with the spec.

```text
You are implementing Project Euler, a general-purpose interactive computational physics engine written in Rust.

The goal is to build a physically meaningful, extensible simulation engine from scratch, accompanied by an interactive 3D scientific sandbox.

Follow the provided technical specification.

**Core architectural principles:**

- Do not use existing physics engines such as Rapier, Bullet, PhysX or Box2D.
- Use Rust, wgpu, WGSL, glam, egui and winit.
- Keep physics, rendering, UI and scene management strictly decoupled.
- Use SI units and a right-handed, Y-up coordinate system.
- Use a fixed simulation timestep independent of rendering.
- Start with a single-threaded CPU implementation.
- Use semi-implicit Euler as the initial integrator.
- Use XPBD for positional constraints and document how contact response and velocity-level friction and restitution are integrated.
- Preserve the ability to extend the engine with Eulerian grid-based simulation.
- Do not simulate physical behavior through hardcoded animations or preset-specific logic.

**Development methodology:**

1. Implement one subsystem at a time.
2. Document its mathematical foundations.
3. Write headless physical validation tests.
4. Expose functionality through the public engine API.
5. Build a visual demonstration using that API.
6. Benchmark and document numerical limitations.

Prioritize correctness, numerical stability, simplicity and modularity over premature optimization.

Start by scaffolding the Cargo workspace, implementing the simulation world, basic rigid body representation and semi-implicit Euler integration. Then implement a minimal visual scene containing falling spheres and a static ground plane.

Do not implement advanced features until the foundational simulation passes its physical validation tests.
```

## 17. Technical references

| Resource | Use |
|---|---|
| [Integration Basics](https://gafferongames.com/post/integration_basics/) | Numerical integrators |
| [Fix Your Timestep](https://gafferongames.com/post/fix_your_timestep/) | Simulation loop |
| [XPBD, Macklin and Müller](https://mmacklin.com/xpbd.pdf) | Constraint solver |
| [Detailed Rigid Body Simulation with XPBD](https://diglib.eg.org/bitstream/handle/10.1111/cgf14105/v39i8pp101-112.pdf) | Rigid body dynamics |
| [Fluids on a Grid](https://courses.physics.illinois.edu/cs418/fa2026/text/grid-fluids.html) | Eulerian physics |
| [Variational Fluid-Solid Coupling](https://www.cs.ubc.ca/~rbridson/docs/batty-siggraph2007-variationalcoupling.pdf) | Fluid-solid interaction |
| [Learn wgpu](https://sotrh.github.io/learn-wgpu/) | Rendering in Rust |

---

## 18. Long-term vision

I would not try to compete with traditional physics engines. I would make **experimenting with computational physics** its differentiator.

Imagine opening the program and doing this:

- Change the physical laws of a universe.
- Compare two numerical methods side by side.
- Visualize the invisible forces acting on a system.
- Watch emergent phenomena and chaotic behavior.
- Design your own experiments and share them as JSON files.

It could even become an open source educational tool, as well as a technically interesting portfolio project.

**The first concrete goal would be Gravity Net.** A heavy sphere falls onto a hanging cloth, deforms it, bounces, and eventually tears it. That one scene involves enough mathematical, physical, and graphical challenges to justify a good part of the architecture.

The choices of Rust, 3D desktop, XPBD, and the hybrid approach were proposals at the time, not yet confirmed decisions. If the original intent had been a strictly Eulerian engine from the start, the implementation order would have to change. The plan kept the hybrid approach, as Appendix B of [PLAN.md](PLAN.md) records.
