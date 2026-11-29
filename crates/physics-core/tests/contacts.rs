use std::f64::consts::TAU;

use physics_core::{
    BodyId, BodyRef, Constraint, Quat, RigidBodyBuilder, Snapshot, Vec3, World, WorldConfig,
};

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

fn zero_gravity() -> World {
    World::new(WorldConfig {
        gravity: Vec3::ZERO,
        ..Default::default()
    })
}

/// Sphere a moves at `speed` toward sphere b at rest, both of unit mass.
/// Returns the velocities after 2 s, long past the impact.
fn head_on(restitution: f32, speed: f32) -> (Vec3, Vec3) {
    let mut world = zero_gravity();
    let ball = |x: f32, v: f32| {
        RigidBodyBuilder::sphere(0.5)
            .position(Vec3::new(x, 1.0, 0.0))
            .velocity(Vec3::new(v, 0.0, 0.0))
            .restitution(restitution)
            .build()
    };
    let a = world.spawn(ball(-2.0, speed));
    let b = world.spawn(ball(0.0, 0.0));
    for _ in 0..240 {
        world.step();
    }
    (world.body(a).linear_velocity, world.body(b).linear_velocity)
}

#[test]
fn elastic_head_on_swaps_velocities() {
    let speed = 2.0;
    let (va, vb) = head_on(1.0, speed);
    let momentum_error = (va + vb - Vec3::new(speed, 0.0, 0.0)).length();
    let energy = 0.5 * (va.length_squared() + vb.length_squared());
    let energy_error = (energy / (0.5 * speed * speed) - 1.0).abs();
    eprintln!(
        "elastic: va {va} vb {vb}, momentum error {momentum_error:.2e}, energy error {energy_error:.2e}"
    );
    assert!(
        va.length() < 1e-3 && (vb.x - speed).abs() < 1e-3,
        "no swap: {va} {vb}"
    );
    assert!(momentum_error < 1e-4, "momentum error {momentum_error}");
    assert!(energy_error < 0.01, "energy error {energy_error}");
}

/// After impact the center of mass keeps its kinetic energy and the motion
/// relative to it, all along the normal here, keeps e^2 of its share.
#[test]
fn inelastic_loses_expected_energy() {
    let (speed, e) = (2.0f32, 0.5f32);
    let (va, vb) = head_on(e, speed);
    let center_of_mass = 0.5 * 2.0 * (speed / 2.0).powi(2);
    let relative_before = 0.5 * speed * speed - center_of_mass;
    let relative_after = 0.5 * (va.length_squared() + vb.length_squared()) - center_of_mass;
    let ratio = relative_after / relative_before;
    let error = (ratio / (e * e) - 1.0).abs();
    eprintln!(
        "inelastic: va {va} vb {vb}, normal energy kept {ratio:.5}, e^2 {:.5}, error {error:.4}",
        e * e
    );
    assert!(
        error < 0.02,
        "kept {ratio} of normal energy, expected {}",
        e * e
    );
}

/// The sphere's lowest point starts `drop` above the floor. Returns the
/// height of the first apex after the first bounce over `drop`.
fn apex_ratio(world: &mut World, restitution: f32, drop: f32) -> f32 {
    let radius = 0.1;
    world.spawn(
        RigidBodyBuilder::plane(Vec3::Y, 0.0)
            .restitution(restitution)
            .build(),
    );
    let ball = world.spawn(
        RigidBodyBuilder::sphere(radius)
            .position(Vec3::new(0.0, drop + radius, 0.0))
            .restitution(restitution)
            .build(),
    );
    let mut bounced = false;
    let mut apex = 0.0f32;
    for _ in 0..(3.0 / world.config.timestep) as u32 {
        world.step();
        let body = world.body(ball);
        if body.linear_velocity.y > 0.0 {
            bounced = true;
            apex = apex.max(body.position.y - radius);
        } else if bounced {
            break;
        }
    }
    apex / drop
}

#[test]
fn bounce_apex_ratio() {
    let ratio = apex_ratio(&mut World::new(WorldConfig::default()), 0.6, 1.0);
    let error = (ratio / 0.36 - 1.0).abs();
    eprintln!("bounce: apex ratio {ratio:.4}, e^2 0.36, error {error:.4}");
    assert!(error < 0.05, "apex ratio {ratio}");
}

/// A cube launched at `speed` along a floor where both surfaces have
/// mu_s = mu_d = `mu`. Returns the distance it slides in `seconds`.
fn slide_distance(mu: f32, speed: f32, seconds: f32) -> f32 {
    let half = 0.25;
    let mut world = World::new(WorldConfig::default());
    world.spawn(
        RigidBodyBuilder::plane(Vec3::Y, 0.0)
            .friction(mu, mu)
            .build(),
    );
    let cube = world.spawn(
        RigidBodyBuilder::cuboid(Vec3::splat(half))
            .position(Vec3::new(0.0, half, 0.0))
            .velocity(Vec3::new(speed, 0.0, 0.0))
            .friction(mu, mu)
            .build(),
    );
    for _ in 0..(seconds / world.config.timestep).round() as u32 {
        world.step();
    }
    world.body(cube).position.x
}

#[test]
fn friction_stopping_distance() {
    let (mu, speed) = (0.3, 3.0);
    let g = 9.81;
    let distance = slide_distance(mu, speed, 3.0);
    let expected = speed * speed / (2.0 * mu * g);
    let error = (distance / expected - 1.0).abs();
    eprintln!("friction: slid {distance:.4} m, v^2 / (2 mu g) {expected:.4} m, error {error:.4}");
    assert!(
        error < 0.05,
        "stopping distance {distance} m, expected {expected} m"
    );
}

#[test]
fn frictionless_slide_never_stops() {
    let (speed, seconds) = (3.0, 3.0);
    let distance = slide_distance(0.0, speed, seconds);
    eprintln!("frictionless: slid {distance:.4} m in {seconds} s");
    assert!(
        (distance / (speed * seconds) - 1.0).abs() < 1e-3,
        "slid {distance} m"
    );
}

/// Ten unit cubes stacked on the floor, touching. Returns the world and the
/// cube ids from the bottom up.
fn tower(config: WorldConfig) -> (World, Vec<BodyId>) {
    let mut world = World::new(config);
    world.spawn(RigidBodyBuilder::plane(Vec3::Y, 0.0).build());
    let cubes = (0..10)
        .map(|k| {
            world.spawn(
                RigidBodyBuilder::cuboid(Vec3::splat(0.5))
                    .position(Vec3::new(0.0, 0.5 + k as f32, 0.0))
                    .build(),
            )
        })
        .collect();
    (world, cubes)
}

/// Fastest point of any body, |v| + |w| times the bounding radius.
fn max_speed(world: &World) -> f32 {
    world
        .bodies
        .iter()
        .map(|b| b.linear_velocity.length() + b.angular_velocity.length() * 0.87)
        .fold(0.0, f32::max)
}

#[test]
fn tower_settles() {
    let (mut world, cubes) = tower(WorldConfig::default());
    let top = *cubes.last().unwrap();
    let start = world.body(top).position;
    for _ in 0..360 {
        world.step();
    }
    let speed = max_speed(&world);
    let drift = (world.body(top).position - start).with_y(0.0).length();
    eprintln!("tower: max speed {speed:.2e} m/s, top drift {drift:.2e} m after 3 s");
    assert!(speed < 0.01, "max speed {speed} m/s");
    assert!(drift < 0.01, "top drift {drift} m");
}

#[test]
fn snapshot_reports_resting_contacts() {
    let half = 0.25;
    let mut world = World::new(WorldConfig::default());
    world.spawn(RigidBodyBuilder::plane(Vec3::Y, 0.0).build());
    let cube = world.spawn(
        RigidBodyBuilder::cuboid(Vec3::splat(half))
            .position(Vec3::new(1.0, half, -2.0))
            .build(),
    );
    for _ in 0..120 {
        world.step();
    }
    let mut snapshot = Snapshot::default();
    world.snapshot_into(&mut snapshot);
    assert_eq!(snapshot.tick, 120);
    assert_eq!(snapshot.bodies[1].position, world.body(cube).position);
    assert_eq!(snapshot.contacts.len(), 4, "{:?}", snapshot.contacts);
    for contact in &snapshot.contacts {
        let corner = contact.point - world.body(cube).position;
        assert!((contact.normal.y.abs() - 1.0).abs() < 1e-6, "{contact:?}");
        assert!(contact.point.y.abs() < 1e-3, "{contact:?}");
        assert!((corner.x.abs() - half).abs() < 1e-3, "{contact:?}");
        assert!((corner.z.abs() - half).abs() < 1e-3, "{contact:?}");
    }
}
