use std::f64::consts::TAU;

use physics_core::{BodyId, BodyRef, Constraint, Quat, RigidBodyBuilder, Vec3, World, WorldConfig};

const PIVOT: Vec3 = Vec3::new(0.0, 2.0, 0.0);

/// Mean period from upward zero crossings of the body's x offset from the
/// pivot, interpolated between ticks.
fn measure_period(world: &mut World, id: BodyId, seconds: f64) -> f64 {
    let dt = world.config.timestep as f64;
    let mut crossings = Vec::new();
    let mut prev = (world.body(id).position.x - PIVOT.x) as f64;
    for _ in 0..(seconds / dt).round() as u32 {
        world.step();
        let x = (world.body(id).position.x - PIVOT.x) as f64;
        if prev < 0.0 && x >= 0.0 {
            crossings.push(world.time() - dt * x / (x - prev));
        }
        prev = x;
    }
    assert!(crossings.len() >= 3, "only {} crossings", crossings.len());
    (crossings[crossings.len() - 1] - crossings[0]) / (crossings.len() - 1) as f64
}

#[test]
fn pendulum_small_angle_period() {
    let length = 1.0;
    let angle = 5f32.to_radians();
    let mut world = World::new(WorldConfig::default());
    let bob = world.spawn(
        RigidBodyBuilder::sphere(0.05)
            .position(PIVOT + length * Vec3::new(angle.sin(), -angle.cos(), 0.0))
            .build(),
    );
    world.add_constraint(Constraint::distance(
        BodyRef::Rigid(bob),
        Vec3::ZERO,
        BodyRef::Static,
        PIVOT,
        length,
        0.0,
    ));

    let period = measure_period(&mut world, bob, 20.0);
    let g = -world.config.gravity.y as f64;
    let expected = TAU * (length as f64 / g).sqrt();
    let error = (period / expected - 1.0).abs();
    eprintln!("pendulum: period {period:.5} s, 2 pi sqrt(L/g) {expected:.5} s, error {error:.4}");
    assert!(error < 0.01, "period error {error}");
}

/// A slender box hung from the middle of its top face swings as a physical
/// pendulum, T = 2 pi sqrt(I_pivot / (m g d)), which only holds if the
/// attachment rotates the box through its inertia.
#[test]
fn attachment_swings_as_physical_pendulum() {
    let half = Vec3::new(0.05, 0.5, 0.05);
    let mass = 1.0;
    let angle = 5f32.to_radians();
    let rotation = Quat::from_rotation_z(angle);
    let top = Vec3::new(0.0, half.y, 0.0);
    let mut world = World::new(WorldConfig::default());
    let rod = world.spawn(
        RigidBodyBuilder::cuboid(half)
            .mass(mass)
            .position(PIVOT - rotation * top)
            .orientation(rotation)
            .build(),
    );
    world.add_constraint(Constraint::attachment(
        BodyRef::Rigid(rod),
        top,
        BodyRef::Static,
        PIVOT,
        0.0,
    ));

    let period = measure_period(&mut world, rod, 20.0);
    let (m, d) = (mass as f64, half.y as f64);
    let i_pivot = m / 3.0 * (half.x as f64).powi(2) + m / 3.0 * d * d + m * d * d;
    let g = -world.config.gravity.y as f64;
    let expected = TAU * (i_pivot / (m * g * d)).sqrt();
    let error = (period / expected - 1.0).abs();
    eprintln!(
        "physical pendulum: period {period:.5} s, expected {expected:.5} s, error {error:.4}"
    );
    assert!(error < 0.01, "period error {error}");
    let anchor = world.body(rod).position + world.body(rod).orientation * top;
    assert!(anchor.distance(PIVOT) < 1e-3, "anchor drifted to {anchor}");
}
