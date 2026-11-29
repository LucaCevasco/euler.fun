use std::f32::consts::{PI, TAU};

use physics_core::{BodyRef, Constraint, Vec3, World};

/// A double pendulum found from its rods: the rod to the static pivot holds
/// the inner bob, and the rod to the inner bob holds the outer one.
struct Pendulum {
    pivot: Vec3,
    bobs: [usize; 2],
    arms: [f32; 2],
}

fn pendulums(world: &World) -> Vec<Pendulum> {
    let rod = |c: &Constraint| match *c {
        Constraint::Distance {
            a: BodyRef::Rigid(a),
            b,
            local_b,
            rest_length,
            ..
        } => Some((a.0 as usize, b, local_b, rest_length)),
        _ => None,
    };
    let rods: Vec<_> = world.constraints.iter().filter_map(rod).collect();
    rods.iter()
        .filter(|r| r.1 == BodyRef::Static)
        .map(|&(inner, _, pivot, upper)| {
            let &(outer, _, _, lower) = rods
                .iter()
                .find(|r| r.1 == BodyRef::Rigid(physics_core::BodyId(inner as u32)))
                .expect("an outer rod");
            Pendulum {
                pivot,
                bobs: [inner, outer],
                arms: [upper, lower],
            }
        })
        .collect()
}

impl Pendulum {
    /// Kinetic plus potential energy above both bobs hanging straight down,
    /// so the percentage counts against the energy the pendulum can lose.
    fn energy(&self, world: &World) -> f64 {
        let rest = [
            self.pivot.y - self.arms[0],
            self.pivot.y - self.arms[0] - self.arms[1],
        ];
        let g = -world.config.gravity.y as f64;
        self.bobs
            .iter()
            .zip(rest)
            .map(|(&i, rest)| {
                let b = &world.bodies[i];
                let m = b.mass() as f64;
                0.5 * m * b.linear_velocity.length_squared() as f64
                    + m * g * (b.position.y - rest) as f64
            })
            .sum()
    }

    fn angles(&self, world: &World) -> [f32; 2] {
        let [inner, outer] = self.bobs.map(|i| world.bodies[i].position);
        let angle = |d: Vec3| d.x.atan2(-d.y);
        [angle(inner - self.pivot), angle(outer - inner)]
    }
}

fn wrap(angle: f32) -> f32 {
    (angle + PI).rem_euclid(TAU) - PI
}

#[test]
fn double_pendulum_energy_bounded() {
    let scene = presets::chaos_theory::scene();
    let mut world = scene.build().unwrap();
    let twins = pendulums(&world);
    assert_eq!(twins.len(), 2);
    let start: Vec<f64> = twins.iter().map(|p| p.energy(&world)).collect();
    let mut worst = [0.0f64; 2];
    let mut split = None;
    let ticks = (20.0 / world.config.timestep).round() as u32;
    for _ in 0..ticks {
        world.step();
        for (k, pendulum) in twins.iter().enumerate() {
            let drift = (pendulum.energy(&world) - start[k]) / start[k];
            worst[k] = worst[k].max(drift.abs());
        }
        let [a, b] = [0, 1].map(|k| twins[k].angles(&world));
        let gap = wrap(a[0] - b[0]).abs().max(wrap(a[1] - b[1]).abs());
        if split.is_none() && gap > 0.1 {
            split = Some(world.time());
        }
    }
    eprintln!(
        "chaos theory at {} substeps: start energy {:.2} J, worst drift {:.2} % and {:.2} % over 20 s, angle gap passed 0.1 rad at {split:?} s",
        world.config.substeps,
        start[0],
        100.0 * worst[0],
        100.0 * worst[1]
    );
    assert!(worst.iter().all(|&w| w < 0.05), "drift {worst:?}");
    assert!(split.is_some(), "the twins never split by 0.1 rad");
}
