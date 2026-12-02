# The physics behind each scene

Each preset in Euler is a small experiment. This document explains, scene by scene, why it does what it does. Every section follows the same pattern:

- **What you see** in the sandbox.
- **The math**, simplified to the level of a magazine article.
- **The code** that implements it, trimmed from the real source.
- **What we measured**, and how well it matches the math.

[ENGINE.md](ENGINE.md) explains the interface and the engine's parts. This document explains the physics. Units are SI and gravity is $g = 9.81\ \text{m/s}^2$ pointing down the Y axis.

## Contents

1. [Two ideas every scene shares](#1-two-ideas-every-scene-shares)
2. [Falling Spheres: bounces and lost energy](#2-falling-spheres-bounces-and-lost-energy)
3. [Crowd: a thousand bodies without a million checks](#3-crowd-a-thousand-bodies-without-a-million-checks)
4. [Springs: the harmonic oscillator](#4-springs-the-harmonic-oscillator)
5. [Chaos Theory: the double pendulum](#5-chaos-theory-the-double-pendulum)
6. [Newton's Cradle: why exactly one ball leaves](#6-newtons-cradle-why-exactly-one-ball-leaves)
7. [Gravity Net: cloth, sag, and tearing](#7-gravity-net-cloth-sag-and-tearing)
8. [Symbols](#8-symbols)

## 1. Two ideas every scene shares

### 1.1 Stepping time: the Euler method

A computer cannot follow motion continuously. It jumps forward in small steps of length $h$. From Newton's second law, $a = F/m$, the simplest rule is Euler's method:

$$
v_{n+1} = v_n + a_n h \qquad x_{n+1} = x_n + v_{?}\, h
$$

The question mark is the whole story. If position uses the **old** velocity $v_n$, this is **explicit Euler**. If it uses the **new** velocity $v_{n+1}$, this is **semi-implicit Euler**. The two look almost identical, but they behave very differently.

```rust
// crates/physics-core/src/integrator.rs
integrate_velocities(body, gravity, dt);           // v += a h
match integrator {
    Integrator::ExplicitEuler => integrate_transform(body, v, w, dt),   // old v
    Integrator::SemiImplicitEuler => {
        integrate_transform(body, body.linear_velocity, body.angular_velocity, dt) // new v
    }
}
```

**Why explicit Euler gains energy.** Take a mass on a spring with $k = m = 1$, so the energy is $E = \tfrac12 (x^2 + v^2)$. One explicit step gives $x' = x + hv$ and $v' = v - hx$. Then:

$$
x'^2 + v'^2 = (x + hv)^2 + (v - hx)^2 = (1 + h^2)(x^2 + v^2)
$$

Every step multiplies the energy by $1 + h^2$. With $h = 0.1\ \text{s}$, 20 s is 200 steps, and $(1.01)^{200} \approx 7.32$. The `mass_spring` example measures **7.3**.

**Why semi-implicit Euler does not.** It is a *symplectic* method. It does not conserve the exact energy, but it conserves a slightly shifted version of it forever. The energy wobbles around the right value instead of drifting away. The same spring ends between 0.9 and 1.1 times its starting energy.

**The free fall error.** Even semi-implicit Euler is not exact. Starting from rest, after $n$ steps of length $h$ at time $t = nh$:

$$
y_n = y_0 - \tfrac12 g t^2 - \tfrac12 g h t
$$

The last term is the method's error. It shrinks in proportion to $h$, which is what "first order" means. At $h = 1/120\ \text{s}$ it is 4.1 cm after one second. A test checks this formula to 0.1 mm, and another checks that halving $h$ halves the error.

### 1.2 Enforcing rules: XPBD

Most interesting physics is a **rule** between bodies:
- Two spheres must not overlap.
- A pendulum rod keeps its length.
- A spring wants to return to its rest length.

Each rule is written as a function $C$ that is zero when the rule holds. For a rod of length $L$ between points $x_a$ and $x_b$:

$$
C = \lvert x_a - x_b \rvert - L
$$

XPBD (Extended Position Based Dynamics) fixes a broken rule by moving the bodies along the direction $n$ that fixes it fastest. How much each body moves depends on how hard it is to move:

$$
w = \frac{1}{m} + (r \times n)^\top I^{-1} (r \times n)
$$

This is the **generalized inverse mass**. The first term resists sliding and the second resists turning, where $r$ is the arm from the body's center to the point the rule pulls. A heavy body barely moves. A body pushed off-center turns.

Each rule also has a **compliance** $\alpha$, its softness, measured in m/N. A rigid rule has $\alpha = 0$. The correction for one step is:

$$
\Delta\lambda = \frac{-C - \tilde\alpha\, \lambda}{w_a + w_b + \tilde\alpha}, \qquad \tilde\alpha = \frac{\alpha}{h^2}
$$

Then each body moves by $\Delta\lambda\, n$, scaled by its own $w$. Here $\lambda$ adds up all the corrections so far. Its physical meaning is the **force** the rule exerts:

$$
F = \frac{\lambda}{h^2}
$$

That is exactly what cloth tearing in section 7 uses.

```rust
// crates/physics-core/src/solver/constraint.rs
let alpha = compliance / (h * h);
let w = a.generalized_inverse_mass(r_a, n) + b.generalized_inverse_mass(r_b, n) + alpha;
let d_lambda = (-c - alpha * *lambda) / w;
*lambda += d_lambda;
let p = d_lambda * n;
a.apply_position_impulse(p, r_a, inv_h);
b.apply_position_impulse(-p, r_b, inv_h);
```

**The substep loop.** Each tick of 1/120 s is cut into 10 substeps by default. A scene can ask for more. Every substep runs four stages:

```rust
// crates/physics-core/src/world.rs, simplified
for _ in 0..substeps {
    for body in &mut self.bodies { integrate(body, integrator, gravity, h); } // 1. predict
    find_contacts(&self.bodies, self.broad_phase.pairs(), &mut self.contacts); // 2. detect
    solve_substep(/* joints, grab, contacts */);  // 3. fix positions, 4. velocity pass
}
```

Small substeps matter more than repeating the rules many times. Section 5 shows why.

## 2. Falling Spheres: bounces and lost energy

**What you see.** 49 spheres fall from heights between 0.5 and 1.5 m. They bounce a few times, each bounce lower than the last, and they are all still within about 1.3 s. The **ΔE vs start** readout ends near **−80 %**.

### The math

**The fall.** A sphere dropped from height $H$ reaches the floor after $t_0 = \sqrt{2H/g}$ at speed $v_0 = g t_0$.

**The bounce.** Restitution $e$ is the ratio of speeds after and before impact:

$$
v_{\text{out}} = -e\, v_{\text{in}}
$$

Kinetic energy goes as $v^2$, so each bounce keeps a fraction $e^2$ of it, and the bounce height follows the same ratio, $H_1 = e^2 H$. With $e = 0.4$, each bounce reaches 16 percent of the previous height.

**How long until it rests.** The flight after bounce $k$ lasts $2 e^k t_0$. Adding the geometric series:

$$
t_{\text{rest}} = t_0 + 2 t_0 (e + e^2 + e^3 + \dots) = t_0\, \frac{1 + e}{1 - e}
$$

For the highest sphere, $H = 1.5\ \text{m}$ gives $t_0 = 0.553\ \text{s}$, so $t_{\text{rest}} = 0.553 \times 1.4 / 0.6 = 1.29\ \text{s}$. The preset's own comment, written from the run, says "within 1.3 s".

**Why −80 percent is the right answer.** At the start, sphere $i$ has potential energy $m g (r + d_i)$, where $r = 0.25\ \text{m}$ is the radius and $d_i$ the drop. At rest it has $m g r$. The fraction lost is:

$$
\frac{\sum_i d_i}{\sum_i (r + d_i)} = \frac{\bar d}{r + \bar d} = \frac{1.0}{0.25 + 1.0} = 0.80
$$

The drops are spread evenly from 0.5 to 1.5 m, so their mean $\bar d$ is 1.0 m. The mass cancels. The panel reads −79.999 percent. The engine is not losing energy by mistake. It is losing exactly what the bounces should take.

### The code

```rust
// crates/presets/src/falling_spheres.rs
const RADIUS: f32 = 0.25;
const RESTITUTION: f32 = 0.4;
let drop = 0.5 + ((i + 2 * j) % SIDE) as f32 / (SIDE - 1) as f32; // 0.5 to 1.5 m
```

The restitution lives in the velocity pass, after positions are fixed. A very slow impact gets $e = 0$, so a sphere at rest does not keep hopping on solver noise:

```rust
// crates/physics-core/src/solver/contact.rs
let e = if self.approach_speed.abs() <= 2.0 * gravity.length() * h {
    0.0                      // resting contact: no bounce
} else {
    self.restitution
};
let target_n = (-e * self.approach_speed).min(0.0); // v_out = -e v_in
```

When two materials meet, the contact uses the average of their coefficients.

## 3. Crowd: a thousand bodies without a million checks

**What you see.** 1000 spheres fall into a pile, settle, and stay settled. The physics step takes about 3.5 ms.

### The math

**Too many pairs.** Checking every sphere against every other is $\binom{n}{2} = n(n-1)/2$ pairs, which is **499,500** for 1000 spheres, every substep. But a settled pile has only about 2,400 to 3,000 contacts. Almost every pair is far apart.

**Sweep and prune.** Wrap each body in an axis-aligned box. Project the boxes onto one axis, sort their start and end points, and walk the sorted list. Two bodies can only touch if their intervals overlap on that axis. The rest is skipped without any geometry.

Bodies barely move between ticks, so the sorted order from the last tick is almost right. Insertion sort on a nearly sorted list is close to $O(n)$ instead of $O(n \log n)$.

```rust
// crates/physics-core/src/collision/broad.rs
/// Sweep and prune along the axis of largest centroid variance. The sorted
/// order persists between ticks so insertion sort runs near O(n) on coherent
/// scenes. Pairs come out sorted by body index, which makes the solver order a
/// function of the bodies alone and not of the sort history.
```

**Why the pile stays still.** The solver visits contacts one at a time. This is Gauss-Seidel: each fix uses the result of the previous one, so information travels one contact per pass. A tall stack needs many passes to feel its own weight. Cutting the tick into more substeps gives more passes and smaller errors per pass. We measured the top of a box tower, after 30 s:

| Substeps / iterations | Tower top drift after 30 s | Tick with 1000 spheres |
|---|---|---|
| 2 / 8 | 160 mm | not measured |
| 10 / 1 | 46 mm | 3.33 ms |
| 20 / 1 | 3 mm | 6.08 ms |

Ten substeps of one pass is the most precision that fits the 4 ms budget.

## 4. Springs: the harmonic oscillator

**What you see.** Three 1 kg masses hang from springs of 20, 80, and 320 N/m. Each bobs up and down at its own rhythm. The stiffest one is fastest.

### The math

A spring pulls back in proportion to how far it is stretched, $F = -kx$. Newton's law becomes:

$$
m \ddot x = -k x \quad\Longrightarrow\quad x(t) = A \cos(\omega t), \qquad \omega = \sqrt{k/m}
$$

The period, the time for one full bob, is:

$$
T = 2\pi \sqrt{\frac{m}{k}}
$$

The period does not depend on the amplitude, or on gravity. Gravity only shifts where the mass rests, by the static stretch $m g / k$.

| $k$ (N/m) | Static stretch $mg/k$ | Predicted $T$ | Measured $T$ |
|---|---|---|---|
| 20 | 0.491 m | 1.40496 s | 1.40497 s |
| 80 | 0.123 m | 0.70248 s | 0.70249 s |
| 320 | 0.031 m | 0.35124 s | 0.35127 s |

The worst error is 0.007 percent.

### The code

In XPBD a spring is not a new kind of object. It is a distance rule with compliance $\alpha = 1/k$:

```rust
// crates/physics-core/src/solver/joint.rs
pub fn spring(a: BodyRef, local_a: Vec3, b: BodyRef, local_b: Vec3,
              rest_length: f32, stiffness: f32) -> Self {
    Self::distance(a, local_a, b, local_b, rest_length, 1.0 / stiffness)
}
```

The preset releases each mass 15 cm below its resting point, which needs the static stretch:

```rust
// crates/presets/src/springs.rs
let drop = REST_LENGTH + MASS * g / k + AMPLITUDE;
```

**Why the period survives any substep count.** The $\tilde\alpha = \alpha / h^2$ scaling in section 1.2 is chosen so that the rule pushes back with force $k\,C$ no matter how small $h$ is. Classic mass-spring codes apply $k$ per iteration, so a spring gets stiffer when you add iterations. XPBD does not have that problem. Lane 8 drags the JOINTS slider mid-run, from 20 to 80 N/m, and the period jumps from 1.405 s to 0.702 s within the same run.

## 5. Chaos Theory: the double pendulum

**What you see.** Two double pendulums hang side by side. Their upper arms start **one millionth of a radian** apart, a difference far too small to see. For several seconds they move as one. Then, around 7 to 8 seconds in, they split, and soon they have nothing to do with each other. The trails show it.

### The math

**The system.** Two point masses $m$ on two rigid rods of length $\ell$, the second hanging from the first. The preset's bobs are small spheres whose rods attach at their centers, so they never spin and behave as point masses. The state is four numbers: the two angles $\theta_1, \theta_2$ and their rates $\omega_1, \omega_2$. Writing the energy and applying Lagrange's equations gives, for equal masses and lengths:

$$
\ddot\theta_1 = \frac{-3 g \sin\theta_1 - g \sin(\theta_1 - 2\theta_2) - 2\sin(\theta_1 - \theta_2)\left(\omega_2^2 \ell + \omega_1^2 \ell \cos(\theta_1 - \theta_2)\right)}{\ell\left(3 - \cos(2\theta_1 - 2\theta_2)\right)}
$$

$$
\ddot\theta_2 = \frac{2\sin(\theta_1 - \theta_2)\left(2\omega_1^2 \ell + 2 g \cos\theta_1 + \omega_2^2 \ell \cos(\theta_1 - \theta_2)\right)}{\ell\left(3 - \cos(2\theta_1 - 2\theta_2)\right)}
$$

You do not need to follow every term. What matters is three things.
- **The equations are deterministic.** The same start always gives the same motion.
- **They are nonlinear.** There are sines of angles and products of rates everywhere.
- **Energy is conserved.** Yet the motion never settles into a repeating pattern.

At small angles, the sines become straight lines and the pendulum is calm and periodic. Released from **120°**, as the preset does, it has enough energy to flip over, and the nonlinear terms dominate.

**Sensitivity to initial conditions.** In a chaotic system, a small difference $\delta_0$ grows exponentially:

$$
\delta(t) \approx \delta_0\, e^{\lambda t}
$$

The rate $\lambda$ is the **Lyapunov exponent**. We can read it off the run. The gap went from $\delta_0 = 10^{-6}$ rad to $0.1$ rad at $t = 7.64\ \text{s}$:

$$
\lambda \approx \frac{\ln(0.1 / 10^{-6})}{7.64\ \text{s}} = \frac{11.5}{7.64\ \text{s}} \approx 1.5\ \text{s}^{-1}
$$

**What that means.** Every extra factor of 10 in how precisely you know the start buys only $\ln 10 / \lambda \approx 1.5$ seconds of prediction. To predict this pendulum one minute ahead, you would need to know its starting angle to about 40 decimal places. That is why weather cannot be forecast a month out, even with perfect equations.

**A computer can still do this honestly.** Euler is deterministic, so both pendulums would stay identical forever if they started identical. The split comes only from the $10^{-6}$ nudge. In 32-bit floats that nudge is about 3 units in the last place of the bob's height, so it is close to the smallest difference the machine can represent.

### The code

```rust
// crates/presets/src/chaos_theory.rs
const ARM: f32 = 0.8;
const START_ANGLE_DEGREES: f32 = 120.0;
const NUDGE: f32 = 1e-6;
const SUBSTEPS: u32 = 300;

for (z, nudge) in [(-0.5 * TWIN_SPACING, 0.0), (0.5 * TWIN_SPACING, NUDGE)] {
    let inner = pivot + arm(start + nudge);   // the only difference between the twins
    let outer = inner + arm(start);
    // two rigid rods: pivot to inner bob, inner bob to outer bob
    world.add_constraint(Constraint::distance(inner, Vec3::ZERO, BodyRef::Static, pivot, ARM, 0.0));
    world.add_constraint(Constraint::distance(outer, Vec3::ZERO, inner, Vec3::ZERO, ARM, 0.0));
}
```

Notice there is no double pendulum equation anywhere in the code. The engine only knows "two rods of fixed length". The chaos emerges from gravity plus two distance rules.

**Why 300 substeps.** Fixing a rod's length after each step removes a little energy, and the loss shrinks as the substep shrinks. With a chaotic system, any energy error changes which trajectory you are on, so we push it down hard. Worst-case energy loss over 20 s:

| Substeps | Energy lost in 20 s |
|---|---|
| 10, the default | about 13 % for a single pendulum, measured in E1 |
| 120 | 7.8 % |
| 240 | 4.1 % |
| 300 | 2.9 % |

With only four bodies, 300 substeps still cost about half a millisecond per tick.

## 6. Newton's Cradle: why exactly one ball leaves

**What you see.** Five steel-like balls hang in a row. The first is pulled back 30° and released. It strikes the row, stops dead, and the ball at the far end flies out with the same speed. The middle balls barely move.

### The math

**The striker's speed.** Falling from 30° on a string of length $L = 1\ \text{m}$, the ball drops $L(1 - \cos 30°)$. Energy conservation gives:

$$
v = \sqrt{2 g L (1 - \cos 30°)} = \sqrt{2 \times 9.81 \times 1 \times 0.134} \approx 1.62\ \text{m/s}
$$

The run measured **1.6203 m/s**.

**One collision between equal balls.** A perfectly elastic collision ($e = 1$) conserves both momentum and kinetic energy:

$$
m v_1 + m v_2 = m v_1' + m v_2' \qquad \tfrac12 m v_1^2 + \tfrac12 m v_2^2 = \tfrac12 m v_1'^2 + \tfrac12 m v_2'^2
$$

With the second ball at rest, the only solution besides "nothing happened" is $v_1' = 0$ and $v_2' = v_1$. **Equal masses swap velocities.** The striker stops, and the next ball takes all of its speed. That ball then hits the next one, and so on down the row.

**Why not two balls at half speed?** Momentum would allow it, because $2 \times m \times v/2 = m v$. Energy would not:

$$
2 \times \tfrac12 m \left(\tfrac v2\right)^2 = \tfrac14 m v^2 \neq \tfrac12 m v^2
$$

Only one ball leaving at full speed satisfies both laws at once.

### Why the balls have a 1 mm gap

This is the most interesting part, because a naive simulation gets it wrong.

**With the balls touching,** every contact in the row is active in the same substep. The solver fixes them one after another, Gauss-Seidel style. That makes the row behave like one rigid block, and the momentum gets shared. The far ball left with only **30 percent** of the striker's speed.

**With 1 mm gaps,** each impact happens on its own. A substep at 40 substeps per tick lasts $1/4800\ \text{s}$, during which the striker moves $1.62 / 4800 \approx 0.34\ \text{mm}$. Crossing the 1 mm gap to the next ball takes about 3 substeps. So each pair collides alone, swaps velocities exactly as the formula says, and only then does the next pair meet. The far ball leaves with **100.0 percent** of the striker's speed, and the middle balls keep 0.2 percent.

Real cradles have the same subtlety. The balls are not a rigid block, and the impact travels through them as a fast compression wave. The gap is our stand-in for that wave.

### The code

```rust
// crates/presets/src/newtons_cradle.rs
const GAP: f32 = 0.001;
const STRING: f32 = 1.0;
const PULL_DEGREES: f32 = 30.0;
const SUBSTEPS: u32 = 40;

let spacing = 2.0 * RADIUS + GAP;
RigidBodyBuilder::sphere(RADIUS)
    .restitution(1.0)      // perfectly elastic
    .friction(0.0, 0.0)    // no energy lost to sliding
```

## 7. Gravity Net: cloth, sag, and tearing

**What you see.** A cloth hangs from its edges, 2 m above the floor. A 4 kg sphere falls from 5 m and hits it at 7.5 m/s. The cloth stretches into a dip, throws the sphere back up, and the sphere settles in the dip. Turn on Tearing and give the sphere 200 kg, and it tears a hole in the middle and drops through, while the rest of the net stays hung.

### The math

**A cloth is particles and rules.** Gravity Net is a grid of $40 \times 40$ particles spread over 6 m, so neighbors sit 0.154 m apart. Each particle weighs 6.25 g, for 10 kg of cloth. Particles are joined by distance rules of three kinds:

| Rule | Joins | Resists | Default compliance |
|---|---|---|---|
| Structural | each particle and its neighbors left, right, up, and down | stretching | 0, rigid |
| Shear | diagonal neighbors | skewing into a diamond | $10^{-4}$ m/N |
| Bending | particles two apart | folding | $10^{-2}$ m/N |

Pinned particles get infinite mass ($1/m = 0$), so they never move. Gravity Net pins every third particle along each edge, 52 pins in all.

**Why heavier spheres sag deeper.** Picture one thread under tension $T$, holding a weight $W = mg$ at its middle, bent down by an angle $\theta$ on each side. Balancing the vertical forces:

$$
2 T \sin\theta = m g
$$

The thread is elastic, so $T$ grows only as the thread stretches, and stretching needs a deeper dip. A heavier sphere needs more tension, which needs more stretch, which means a deeper sag. A real cloth spreads the load over many threads, but the trend is the same:

| Sphere | Lowest particle below the cloth plane, at rest |
|---|---|
| 1 kg | 0.257 m |
| 4 kg | 0.355 m |
| 16 kg | 0.473 m |

**Why it bounces.** Stretching stores elastic energy, $\tfrac12 k x^2$ for each thread, just like the springs in section 4. When the sphere stops, the cloth gives that energy back and pushes it up. The sphere itself has restitution 0, so every bit of the rebound comes from the cloth.

Stiffness changes the shape more than the throw. The stiff net throws the sphere back at 3.72 m/s and the soft one at 3.51 m/s, almost the same. The soft net, with stretch and shear compliance $10^{-3}$ m/N, dips 0.41 m deeper on the way.

**Two-way coupling.** The sphere and the cloth particles meet through ordinary contact rules, with the generalized inverse mass $w$ of section 1.2 on both sides. Whatever momentum the sphere loses goes into the cloth, and through the cloth into the fixed pins:

$$
-\Delta p_{\text{sphere}} = \Delta p_{\text{cloth}} + J_{\text{pins}}
$$

Here $J_{\text{pins}}$ is the impulse the cloth pushes into its pins. A test measures it during an impact. The sphere lost 17.331 N·s, the cloth gained 14.450 N·s, and the pins took 2.881 N·s, which balances to 0.08 percent.

Since $w$ includes rotation, a box that lands off-center on the cloth also gets turned, and it comes to rest at under 0.01 rad/s. In **one-way** mode, the sphere's side of the contact gets $w = 0$. The cloth still deforms by 2 m, but the sphere follows free fall to within $1.5 \times 10^{-6}$ m/s per tick, as if nothing were there.

**Tearing.** Section 1.2 showed that every rule already knows its force, $F = \lambda / h^2$. Tearing needs no new physics. A link is cut when its force passes a threshold:

$$
\frac{\lambda}{h^2} > F_{\text{tear}} = 400\ \text{N}
$$

| Sphere | Peak link force | With tearing on |
|---|---|---|
| 4 kg | 76 N | nothing tears |
| 16 kg | 181 N | nothing tears |
| 200 kg | 732 N untorn | 63 links tear within 0.39 m of the sphere |

The threshold sits 2.2 times over the 16 kg peak, so light drops never tear. Every threshold from 350 to 600 N tears the 200 kg drop through the middle.

### Why the pins are on the edges and not the corners

The spec hung the net from its four corners. It looked natural, and it failed in an instructive way. At 200 kg the corners tore first and the whole net fell flat with the sphere sitting on top.

Follow the load. The sphere's weight has to reach the pins through the cloth. With four corner pins, all of it funnels into the two or three links touching each corner. Untorn, those links peaked at 652 N, against 219 N for the links right under the sphere. The weakest point of a corner-hung net is its corners, so that is where it breaks. A real hammock fails at its ropes for the same reason.

Pin the edges instead, and the same weight spreads over 52 pins, while under the sphere it is still carried by the ring of about 20 links that touch it. Now the links under the sphere carry the most, which is why a trampoline tears in the middle.

Pinning *every* edge particle has a catch. A pin whose neighbors are all pins has nothing to hold up, and 12 pins carried almost no load. Every third particle leaves each pin a free neighbor, so all 52 do work, and the weakest one still carries 0.12 N after the net is torn.

We also tried the alternatives the solver offers:
- **More substeps and iterations with corner pins.** The net still tore at the corners, at 2 to 4 times the cost.
- **Making the sphere act heavier in the solver.** This breaks momentum, and either still tore the corners or stopped tearing altogether.
- **Tearing by stretch instead of force.** With corner pins, a 16 kg drop already stretches the corner links as much as 200 kg stretches the middle, so no threshold separates them.

The geometry was the problem, so the fix is in the geometry.

### The code

The cloth uses the same solver as everything else. A cloth particle is one more kind of body a rule can point at:

```rust
// crates/physics-core/src/solver/constraint.rs
pub enum BodyRef {
    Rigid(BodyId),
    Static,
    Particle(ParticleId),
}
```

That single line is why two-way coupling comes for free. A contact between a `Particle` and a `Rigid` body goes through the same `correct_position` shown in section 1.2.

The pins are a small enum on the cloth builder:

```rust
// crates/physics-core/src/cloth.rs
pub enum Pins {
    Corners,
    /// Every `every`-th particle along each edge, counted from the first
    /// corner, and the last one, like the springs round a trampoline.
    Edges { every: u32 },
    Grid(Vec<[u32; 2]>),
}
```

Tearing reads the multiplier each link already has. XPBD stores tension as a negative $\lambda$, so the limit is $-F_{\text{tear}} h^2$:

```rust
// crates/physics-core/src/cloth.rs, simplified
let limit = -threshold * h * h;
links.retain(|link| {
    let keep = link.lambda() >= limit && !across_a_torn_stretch_link;
    if !keep { torn.push(particle_ends(link)); }
    keep
});
```

A torn stretch link also cuts the bending links across it. Bending links are soft enough to stretch a long way without tearing, and without the cut they held a torn net together at 160 N.

## 8. Symbols

| Symbol | Meaning | Unit |
|---|---|---|
| $h$ | time step, or substep inside the solver | s |
| $g$ | gravitational acceleration, 9.81 | m/s² |
| $m$, $1/m$ | mass and inverse mass | kg, 1/kg |
| $I$ | moment of inertia | kg·m² |
| $x$, $v$, $a$ | position, velocity, acceleration | m, m/s, m/s² |
| $e$ | restitution, 0 for a dead stop, 1 for a perfect bounce | none |
| $\mu_s$, $\mu_d$ | static and dynamic friction | none |
| $k$ | spring stiffness | N/m |
| $\alpha$ | compliance, $1/k$, the softness of a rule | m/N |
| $C$ | a rule's violation, zero when it holds | m |
| $w$ | generalized inverse mass | 1/kg |
| $\lambda$ | accumulated correction of a rule, force times $h^2$ | kg·m |
| $\lambda_{\text{L}}$ | Lyapunov exponent, the rate chaos grows (written $\lambda$ in section 5) | 1/s |
| $T$ | period, or tension in section 7 | s, N |
