use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use physics_core::{
    BodyId, BodyRef, BodyType, Constraint, FixedStepper, Integrator, Quat, RigidBodyBuilder, Vec3,
    World, WorldConfig,
};

const Y0: f32 = 10.0;

fn drop_ball(timestep: f32) -> World {
    let mut world = World::new(WorldConfig {
        timestep,
        ..Default::default()
    });
    world.spawn(
        RigidBodyBuilder::sphere(0.5)
            .position(Vec3::new(0.0, Y0, 0.0))
            .build(),
    );
    world
}

fn run_for(world: &mut World, seconds: f64) {
    let ticks = (seconds / world.config.timestep as f64).round() as u64;
    for _ in 0..ticks {
        world.step();
    }
}

fn height(world: &World) -> f64 {
    world.bodies[0].position.y as f64
}

/// Semi-implicit Euler at step h takes y_n = y0 - g h^2 n (n + 1) / 2 after n
/// steps, which is y0 - g t^2 / 2 - g h t / 2 at t = n h. Each tick runs
/// `substeps` steps, so h = dt / substeps.
#[test]
fn free_fall_matches_discrete_solution() {
    let mut world = drop_ball(1.0 / 120.0);
    run_for(&mut world, 1.0);

    let g = -world.config.gravity.y as f64;
    let h = world.substep() as f64;
    let t = world.time();
    let expected = Y0 as f64 - g * t * t / 2.0 - g * h * t / 2.0;
    let error = (height(&world) - expected).abs();
    eprintln!(
        "free fall: tick {} substeps {} error {error:.3e} m",
        world.tick, world.config.substeps
    );
    assert_eq!(world.tick, 120);
    assert!(error < 1e-4, "height error {error} m");
}

/// One substep per tick. At the default substep count the first-order term
/// g h t / 2 is 4.1e-3 m while f32 rounding over thousands of steps reaches
/// 4e-5 m, which alone moves the ratio by 1 percent.
#[test]
fn free_fall_converges_first_order() {
    let continuous_error = |timestep: f32| {
        let mut world = drop_ball(timestep);
        world.config.substeps = 1;
        run_for(&mut world, 1.0);
        let g = -world.config.gravity.y as f64;
        let t = world.time();
        (height(&world) - (Y0 as f64 - g * t * t / 2.0)).abs()
    };
    let coarse = continuous_error(1.0 / 120.0);
    let fine = continuous_error(1.0 / 240.0);
    let ratio = coarse / fine;
    eprintln!("free fall convergence: {coarse:.6e} / {fine:.6e} = {ratio:.5}");
    assert!((ratio - 2.0).abs() < 0.02, "error ratio {ratio}");
}

/// One substep per tick, because the spring force is set once per tick and the
/// (1 + dt^2)^n closed form assumes it is re-evaluated at every step.
fn spring_energy_ratio(integrator: Integrator, timestep: f32) -> f64 {
    let mut world = World::new(WorldConfig {
        gravity: Vec3::ZERO,
        timestep,
        substeps: 1,
        integrator,
        ..Default::default()
    });
    let id = world.spawn(
        RigidBodyBuilder::sphere(0.1)
            .mass(1.0)
            .position(Vec3::X)
            .build(),
    );
    let energy = |world: &World| {
        let body = world.body(id);
        let x = body.position.x as f64;
        let v = body.linear_velocity.x as f64;
        0.5 * x * x + 0.5 * v * v
    };
    let e0 = energy(&world);
    let ticks = (20.0 / timestep as f64).round() as u32;
    for _ in 0..ticks {
        let body = world.body_mut(id);
        body.force = -body.position;
        world.step();
    }
    energy(&world) / e0
}

#[test]
fn mass_spring_energy() {
    let dt = 0.1;
    let explicit = spring_energy_ratio(Integrator::ExplicitEuler, dt);
    let semi = spring_energy_ratio(Integrator::SemiImplicitEuler, dt);
    let exact_explicit = (1.0 + (dt as f64).powi(2)).powi(200);
    eprintln!("mass spring: explicit {explicit:.5} (exact {exact_explicit:.5}), semi {semi:.5}");
    assert!(explicit > 5.0, "explicit E/E0 {explicit}");
    assert!(
        ((explicit - exact_explicit) / exact_explicit).abs() < 1e-3,
        "explicit E/E0 {explicit} departs from (1 + dt^2)^n = {exact_explicit}"
    );
    assert!((0.9..=1.1).contains(&semi), "semi-implicit E/E0 {semi}");
}

#[test]
fn torque_free_spin_conserves_angular_momentum() {
    let mut world = World::new(WorldConfig {
        gravity: Vec3::ZERO,
        ..Default::default()
    });
    // Principal moments 1.6, 4.16, 5.44 kg m^2. Spin about y, the intermediate
    // axis, is unstable, so the box flips during the run. Explicit eq. 8 grows
    // |L| by a first-order error that accrues during the flip and scales with
    // the spin rate. 1.5 rad/s keeps it under 1 percent and still flips in 10 s.
    let id = world.spawn(
        RigidBodyBuilder::cuboid(Vec3::new(1.0, 0.6, 0.2))
            .mass(12.0)
            .angular_velocity(Vec3::new(0.01, 1.5, 0.01))
            .build(),
    );
    let l0 = world.telemetry().angular_momentum;
    let mut max_magnitude_drift: f32 = 0.0;
    let mut max_direction_drift: f32 = 0.0;
    let mut min_alignment: f32 = 1.0;
    let ticks = (10.0 / world.config.timestep as f64).round() as u32;
    for _ in 0..ticks {
        world.step();
        let l = world.telemetry().angular_momentum;
        max_magnitude_drift = max_magnitude_drift.max((l.length() / l0.length() - 1.0).abs());
        max_direction_drift = max_direction_drift.max(l.angle_between(l0));
        let body_y = world.body(id).orientation * Vec3::Y;
        min_alignment = min_alignment.min(body_y.dot(l0.normalize()));
    }
    eprintln!(
        "torque free: |L| drift {:.4}%, direction drift {:.4} deg, min body-y alignment {min_alignment:.3}",
        max_magnitude_drift * 100.0,
        max_direction_drift.to_degrees()
    );
    assert!(min_alignment < 0.0, "no flip about the intermediate axis");
    assert!(
        max_magnitude_drift < 0.01,
        "|L| drift {max_magnitude_drift}"
    );
    assert!(max_direction_drift.to_degrees() < 1.0, "L direction drift");
}

fn mixed_scene() -> World {
    let mut world = World::default();
    world.spawn(
        RigidBodyBuilder::sphere(0.5)
            .mass(4.0)
            .position(Vec3::new(0.0, 5.0, 0.0))
            .velocity(Vec3::new(1.0, 2.0, -0.5))
            .angular_velocity(Vec3::new(0.3, -1.0, 2.0))
            .build(),
    );
    world.spawn(
        RigidBodyBuilder::cuboid(Vec3::new(0.5, 0.25, 1.0))
            .mass(2.0)
            .position(Vec3::new(2.0, 3.0, 1.0))
            .orientation(Quat::from_rotation_z(0.4))
            .angular_velocity(Vec3::new(1.5, 0.2, -0.7))
            .build(),
    );
    world.spawn(
        RigidBodyBuilder::cuboid(Vec3::splat(1.0))
            .body_type(BodyType::Kinematic)
            .velocity(Vec3::new(0.0, 0.0, 1.0))
            .angular_velocity(Vec3::Y)
            .build(),
    );
    world.spawn(
        RigidBodyBuilder::cuboid(Vec3::new(10.0, 0.1, 10.0))
            .body_type(BodyType::Static)
            .build(),
    );
    world
}

fn state_bits(world: &World) -> Vec<u32> {
    world
        .bodies
        .iter()
        .flat_map(|b| {
            let mut floats = Vec::with_capacity(13);
            floats.extend(b.position.to_array());
            floats.extend(b.orientation.to_array());
            floats.extend(b.linear_velocity.to_array());
            floats.extend(b.angular_velocity.to_array());
            floats
        })
        .map(f32::to_bits)
        .collect()
}

fn frames(total: f64, sizes: &[f32]) -> Vec<f32> {
    let mut out = Vec::new();
    let mut elapsed = 0.0;
    for &size in sizes.iter().cycle() {
        if elapsed + size as f64 >= total {
            out.push((total - elapsed) as f32);
            return out;
        }
        out.push(size);
        elapsed += size as f64;
    }
    unreachable!()
}

#[test]
fn fixed_stepper_is_frame_rate_independent() {
    let timestep = WorldConfig::default().timestep as f64;
    // Half a tick past a boundary, so rounding in frame sums cannot change
    // how many ticks are due.
    let total = 2.0 + 0.5 * timestep;
    let expected_ticks = (total / timestep).floor() as u64;

    let mut reference = mixed_scene();
    for _ in 0..expected_ticks {
        reference.step();
    }

    let mut lcg: u32 = 12345;
    let jitter: Vec<f32> = (0..97)
        .map(|_| {
            lcg = lcg.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            1.0 / 240.0 + (lcg >> 8) as f32 / (1 << 24) as f32 * (1.0 / 25.0)
        })
        .collect();

    for (name, feed) in [
        ("1/30", frames(total, &[1.0 / 30.0])),
        ("1/144", frames(total, &[1.0 / 144.0])),
        ("jittered", frames(total, &jitter)),
    ] {
        let mut world = mixed_scene();
        let mut stepper = FixedStepper::default();
        let ticks: u64 = feed
            .iter()
            .map(|&dt| stepper.advance(&mut world, dt) as u64)
            .sum();
        assert_eq!(ticks, expected_ticks, "{name} feed tick count");
        assert_eq!(world.tick, reference.tick, "{name} feed world tick");
        assert_eq!(
            state_bits(&world),
            state_bits(&reference),
            "{name} feed state"
        );
    }
}

#[test]
fn fixed_stepper_drops_time_past_the_clamp() {
    let mut world = mixed_scene();
    let max = world.config.max_ticks_per_frame;
    let mut stepper = FixedStepper::default();
    assert_eq!(stepper.advance(&mut world, 0.5), max);
    assert_eq!(stepper.advance(&mut world, 1.0 / 60.0), 2);
}

/// Boxes stacked on a floor plane, a lattice of spheres dropped onto them,
/// and a pendulum that swings into the stack, so every contact pair type and
/// a joint take part.
fn contact_scene() -> World {
    let mut world = World::default();
    world.spawn(RigidBodyBuilder::plane(Vec3::Y, 0.0).build());
    for k in 0..3 {
        world.spawn(
            RigidBodyBuilder::cuboid(Vec3::splat(0.5))
                .position(Vec3::new(0.0, 0.5 + k as f32, 0.0))
                .orientation(Quat::from_rotation_y(0.2 * k as f32))
                .build(),
        );
    }
    for i in 0..27 {
        let (x, y, z) = ((i % 3) as f32, (i / 9) as f32, ((i / 3) % 3) as f32);
        world.spawn(
            RigidBodyBuilder::sphere(0.2)
                .position(Vec3::new(0.5 * x - 0.45, 4.0 + 0.5 * y, 0.5 * z - 0.4))
                .build(),
        );
    }
    let bob = world.spawn(
        RigidBodyBuilder::cuboid(Vec3::splat(0.2))
            .position(Vec3::new(-2.5, 4.0, 0.0))
            .build(),
    );
    world.add_constraint(Constraint::distance(
        BodyRef::Rigid(bob),
        Vec3::ZERO,
        BodyRef::Static,
        Vec3::new(0.0, 4.0, 0.0),
        2.5,
        0.0,
    ));
    world
}

#[test]
fn same_input_same_bits() {
    for (name, scene) in [
        ("mixed", mixed_scene as fn() -> World),
        ("contact", contact_scene),
    ] {
        let run = || {
            let mut world = scene();
            let mut contacts = 0;
            for _ in 0..600 {
                world.step();
                contacts += world.contacts().len();
            }
            (state_bits(&world), contacts)
        };
        let (bits, contacts) = run();
        assert!(contacts > 0, "{name} scene made no contacts");
        assert!(
            bits.iter().all(|&b| f32::from_bits(b).is_finite()),
            "{name} scene went non-finite"
        );
        assert_eq!(bits, run().0, "{name} scene differs between runs");
    }
}

/// The broad phase keeps its sort order between ticks, but pairs come out
/// sorted by index, so a world rebuilt from the same bodies and constraints
/// must continue bit for bit.
#[test]
fn rebuilt_world_continues_identically() {
    let mut original = contact_scene();
    for _ in 0..300 {
        original.step();
    }
    let mut rebuilt = World::new(original.config);
    for body in &original.bodies {
        rebuilt.spawn(body.clone());
    }
    for &constraint in &original.constraints {
        rebuilt.add_constraint(constraint);
    }
    rebuilt.tick = original.tick;
    for _ in 0..300 {
        original.step();
        rebuilt.step();
    }
    assert_eq!(state_bits(&original), state_bits(&rebuilt));
}

thread_local! {
    static ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
}

/// Counts allocations per thread so parallel tests do not pollute each other.
struct CountingAllocator;

unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let _ = ALLOCATIONS.try_with(|n| n.set(n.get() + 1));
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let _ = ALLOCATIONS.try_with(|n| n.set(n.get() + 1));
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

#[test]
fn step_does_not_allocate() {
    let mut world = contact_scene();
    for i in 0..1000 {
        world.spawn(
            RigidBodyBuilder::sphere(0.25)
                .position(Vec3::new(10.0 + i as f32, 10.0, 0.0))
                .build(),
        );
    }
    let hung = world.spawn(
        RigidBodyBuilder::sphere(0.1)
            .position(Vec3::new(-5.0, 2.0, 0.0))
            .build(),
    );
    world.add_constraint(Constraint::spring(
        BodyRef::Rigid(hung),
        Vec3::ZERO,
        BodyRef::Static,
        Vec3::new(-5.0, 3.0, 0.0),
        1.0,
        50.0,
    ));
    world.grab = Some(Constraint::grab(
        BodyId(1),
        Vec3::new(0.0, 0.5, 0.0),
        Vec3::new(0.0, 1.5, 0.0),
        1e-4,
    ));
    // Warm-up ticks land the falling spheres and size the broad phase and
    // contact buffers, which then keep their capacity.
    for _ in 0..240 {
        world.step();
    }
    let mut stepper = FixedStepper::default();
    let before = ALLOCATIONS.with(Cell::get);
    let mut contacts = 0;
    for _ in 0..30 {
        world.step();
        stepper.advance(&mut world, 1.0 / 60.0);
        contacts += world.contacts().len();
    }
    let allocations = ALLOCATIONS.with(Cell::get) - before;
    assert!(contacts > 0, "no contacts while counting");
    assert_eq!(allocations, 0, "step allocated {allocations} times");
}
