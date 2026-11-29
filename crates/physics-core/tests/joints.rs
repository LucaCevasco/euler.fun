use std::f64::consts::TAU;

use physics_core::{BodyId, BodyRef, Constraint, RigidBodyBuilder, Vec3, World, WorldConfig};

const ANCHOR: Vec3 = Vec3::new(0.0, 3.0, 0.0);

/// Mean time between velocity peaks, found where the vertical velocity
/// turns from rising to falling and interpolated between ticks. Peaks of
/// the velocity rather than crossings of the position keep the measure
/// free of the equilibrium shift that gravity adds.
fn velocity_period(world: &mut World, id: BodyId, seconds: f64) -> f64 {
    let dt = world.config.timestep as f64;
    let mut peaks = Vec::new();
    let mut prev = world.body(id).linear_velocity.y as f64;
    for _ in 0..(seconds / dt).round() as u32 {
        world.step();
        let v = world.body(id).linear_velocity.y as f64;
        if prev > 0.0 && v <= 0.0 {
            peaks.push(world.time() - dt * v / (v - prev));
        }
        prev = v;
    }
    assert!(peaks.len() >= 3, "only {} peaks", peaks.len());
    (peaks[peaks.len() - 1] - peaks[0]) / (peaks.len() - 1) as f64
}

#[test]
fn spring_period_matches_k() {
    let (mass, rest_length, amplitude) = (1.0f32, 1.0f32, 0.1f32);
    for stiffness in [10.0f32, 100.0, 1000.0] {
        let mut world = World::new(WorldConfig::default());
        let sag = mass * 9.81 / stiffness;
        let bob = world.spawn(
            RigidBodyBuilder::sphere(0.1)
                .mass(mass)
                .position(ANCHOR - Vec3::Y * (rest_length + sag + amplitude))
                .build(),
        );
        world.add_constraint(Constraint::spring(
            BodyRef::Rigid(bob),
            Vec3::ZERO,
            BodyRef::Static,
            ANCHOR,
            rest_length,
            stiffness,
        ));
        let period = velocity_period(&mut world, bob, 10.0);
        let expected = TAU * (mass as f64 / stiffness as f64).sqrt();
        let error = (period / expected - 1.0).abs();
        eprintln!(
            "spring k {stiffness}: period {period:.5} s, 2 pi sqrt(m/k) {expected:.5} s, error {error:.5}"
        );
        assert!(error < 0.02, "k {stiffness}: period error {error}");
    }
}

/// The grab holds a body point on a moving target, and once dropped the
/// body falls as if it had never been held.
#[test]
fn grab_holds_then_releases() {
    let mut world = World::new(WorldConfig::default());
    let ball = world.spawn(
        RigidBodyBuilder::sphere(0.25)
            .position(Vec3::new(0.0, 1.0, 0.0))
            .build(),
    );
    let top = Vec3::new(0.0, 0.25, 0.0);
    let compliance = 1e-4;
    let mut worst = 0.0f32;
    for i in 0..120 {
        let target = Vec3::new(0.0, 1.25 + i as f32 / 120.0, 0.0);
        world.grab = Some(Constraint::grab(ball, top, target, compliance));
        world.step();
        let body = world.body(ball);
        let anchor = body.position + body.orientation * top;
        worst = worst.max((anchor - target).length());
    }
    eprintln!("grab: worst anchor error {worst:.4} m while lifting 1 m in 1 s");
    assert!(worst < 0.05, "anchor lagged {worst} m");

    world.grab = None;
    let dt = world.config.timestep;
    let g = -world.config.gravity.y;
    for _ in 0..30 {
        let before = world.body(ball).linear_velocity.y;
        world.step();
        let change = world.body(ball).linear_velocity.y - before;
        assert!(
            (change + g * dt).abs() < 1e-5,
            "velocity changed by {change}, free fall gives {}",
            -g * dt
        );
    }
}
