use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

use physics_core::{
    BodyId, ClothBuilder, ClothId, ClothMaterial, Coupling, RigidBodyBuilder, Scene, Vec3, World,
    WorldConfig,
};

const G: f32 = 9.81;
const CLOTH_HEIGHT: f32 = 2.0;

/// A smaller net that keeps debug tests fast: a 20 by 20 cloth, 3 m on a
/// side and pinned at the corners, with a 0.3 m sphere 1 m above it. The
/// cloth keeps Gravity Net's 10 kg and particle spacing, so the sphere and
/// cloth masses compare as in the preset. Hung by its corners, the net
/// settles a 16 kg sphere within 8 s, which the edge-pinned preset takes
/// 18 s to do.
fn net(sphere_mass: f32, material: ClothMaterial) -> (World, BodyId) {
    let mut world = World::new(WorldConfig::default());
    world.spawn_cloth(
        ClothBuilder::grid(20, 20)
            .size(3.0, 3.0)
            .position(Vec3::new(0.0, CLOTH_HEIGHT, 0.0))
            .mass(10.0)
            .material(material)
            .pin_corners(),
    );
    let sphere = world.spawn(
        RigidBodyBuilder::sphere(0.3)
            .mass(sphere_mass)
            .restitution(0.0)
            .position(Vec3::new(0.0, CLOTH_HEIGHT + 1.0, 0.0))
            .build(),
    );
    (world, sphere)
}

/// Gravity Net as the preset builds it: a 10 kg, 40 by 40 cloth, 6 m on a
/// side and pinned at every third edge particle 2 m up, with a 0.5 m sphere
/// dropped from 5 m onto it, over a floor.
fn gravity_net(sphere_mass: f32) -> (World, BodyId) {
    let mut world = World::new(WorldConfig::default());
    world.spawn(RigidBodyBuilder::plane(Vec3::Y, 0.0).build());
    world.spawn_cloth(
        ClothBuilder::grid(40, 40)
            .size(6.0, 6.0)
            .position(Vec3::new(0.0, CLOTH_HEIGHT, 0.0))
            .mass(10.0)
            .pin_edges(3),
    );
    let sphere = world.spawn(
        RigidBodyBuilder::sphere(0.5)
            .mass(sphere_mass)
            .restitution(0.0)
            .position(Vec3::new(0.0, 5.0, 0.0))
            .build(),
    );
    (world, sphere)
}

fn run(world: &mut World, seconds: f32) {
    for _ in 0..(seconds / world.config.timestep).round() as u32 {
        world.step();
    }
}

fn free_mass(world: &World) -> f32 {
    world
        .particles
        .iter()
        .filter(|p| p.inverse_mass > 0.0)
        .map(|p| 1.0 / p.inverse_mass)
        .sum()
}

/// A cloth hung from two corners of one edge settles into a curtain, and
/// the pins then hold exactly the weight of the free particles.
#[test]
fn pins_carry_cloth_weight() {
    let mut world = World::new(WorldConfig::default());
    world.spawn_cloth(
        ClothBuilder::grid(16, 16)
            .size(2.0, 2.0)
            .position(Vec3::new(0.0, 4.0, 0.0))
            .mass(1.5)
            .pin(0, 0)
            .pin(15, 0),
    );
    run(&mut world, 10.0);
    let cloth = world.telemetry().cloth.unwrap();
    let weight = free_mass(&world) * G;
    eprintln!(
        "pin force {:?} N against a weight of {weight:.4} N, lowest particle at {:.3} m",
        cloth.pin_force, cloth.lowest
    );
    assert!(cloth.lowest < 2.5, "the cloth never swung down");
    assert!((cloth.pin_force.y / weight - 1.0).abs() < 0.02);
    assert!(cloth.pin_force.x.hypot(cloth.pin_force.z) < 0.02 * weight);
}

/// Over the first 0.1 s of impact the momentum the sphere loses is the
/// momentum the cloth gains less what the pins pull back, once gravity is
/// taken out of both. Each tick is one substep here, so the pins' last
/// multipliers are their whole impulse, and the cloth has no drag.
#[test]
fn coupling_conserves_momentum() {
    let (mut world, sphere) = net(
        4.0,
        ClothMaterial {
            damping: 0.0,
            ..ClothMaterial::default()
        },
    );
    world.config.timestep /= world.config.substeps as f32;
    world.config.substeps = 1;
    let dt = world.config.timestep;
    let momentum = |world: &World| {
        let cloth: Vec3 = world
            .particles
            .iter()
            .filter(|p| p.inverse_mass > 0.0)
            .map(|p| p.velocity / p.inverse_mass)
            .sum();
        (
            world.body(sphere).linear_velocity * world.body(sphere).mass(),
            cloth,
        )
    };
    while world.contacts().is_empty() {
        world.step();
    }
    let (sphere_start, cloth_start) = momentum(&world);
    let mut pin_impulse = Vec3::ZERO;
    let ticks = (0.1 / dt).round() as u32;
    assert!(
        world.contacts().len() < 10,
        "the sphere landed between ticks"
    );
    for _ in 0..ticks {
        world.step();
        pin_impulse += world.telemetry().cloth.unwrap().pin_force * dt;
    }
    let (sphere_end, cloth_end) = momentum(&world);
    let gravity = Vec3::new(0.0, -G, 0.0) * dt * ticks as f32;
    let loss = sphere_end - sphere_start - gravity * world.body(sphere).mass();
    let gain = -(cloth_end - cloth_start - gravity * free_mass(&world));
    eprintln!("sphere lost {loss:?}, cloth gained {gain:?}, pins gave {pin_impulse:?} N s");
    assert!(loss.y > 4.0, "the cloth barely slowed the sphere");
    assert!((loss - (gain + pin_impulse)).length() < 0.05 * loss.length());
}

/// The lowest particle of each net after 8 s, by when the sphere has
/// settled, sinks further for each heavier sphere.
#[test]
fn sag_grows_with_mass() {
    let sags = [1.0, 4.0, 16.0].map(|mass| {
        let (mut world, sphere) = net(mass, ClothMaterial::default());
        run(&mut world, 8.0);
        let speed = world.body(sphere).linear_velocity.length();
        assert!(
            speed < 0.05,
            "the {mass} kg sphere still moves at {speed} m/s"
        );
        CLOTH_HEIGHT - world.telemetry().cloth.unwrap().lowest
    });
    eprintln!("sag at 1, 4, and 16 kg: {sags:?} m");
    assert!(sags[0] < sags[1] && sags[1] < sags[2]);
}

/// A 4 kg sphere dropped from 5 m hits Gravity Net at 7.5 m/s. No
/// particle ever gets more than 1 cm inside it.
#[test]
fn no_tunneling_at_drop_speed() {
    let (mut world, sphere) = gravity_net(4.0);
    let radius = 0.5;
    let (mut deepest, mut fastest) = (f32::NEG_INFINITY, 0.0f32);
    for _ in 0..240 {
        world.step();
        let center = world.body(sphere).position;
        fastest = fastest.max(-world.body(sphere).linear_velocity.y);
        for particle in &world.particles {
            deepest = deepest.max(radius - particle.position.distance(center));
        }
    }
    eprintln!("deepest particle {deepest:.4} m inside, impact speed up to {fastest:.2} m/s");
    assert!(fastest > 7.0);
    assert!(deepest < 0.01);
}

/// One-way coupling: the sphere falls as if the cloth were not there,
/// while the cloth under it is pushed down.
#[test]
fn one_way_sphere_falls_freely() {
    let (mut world, sphere) = net(
        4.0,
        ClothMaterial {
            coupling: Coupling::OneWay,
            ..ClothMaterial::default()
        },
    );
    let mut free = world.body(sphere).clone();
    free.position.y = CLOTH_HEIGHT + 1.0;
    let mut alone = World::new(world.config);
    let alone_sphere = alone.spawn(free);
    let mut lowest = f32::INFINITY;
    for _ in 0..120 {
        world.step();
        alone.step();
        lowest = lowest.min(world.telemetry().cloth.unwrap().lowest);
    }
    assert_eq!(
        world.body(sphere).position,
        alone.body(alone_sphere).position
    );
    eprintln!(
        "sphere at {:.3} m, cloth pushed down to {lowest:.3} m",
        world.body(sphere).position.y
    );
    assert!(lowest < CLOTH_HEIGHT - 0.2);
}

/// A threshold lowered under the corner tension of a cloth hung by its
/// corners tears links within a few ticks, drops whole triangles, and never
/// allocates. The cloth touches no body, so no contact buffer can grow.
#[test]
fn tearing_does_not_allocate() {
    let mut world = World::new(WorldConfig::default());
    world.spawn_cloth(
        ClothBuilder::grid(20, 20)
            .size(3.0, 3.0)
            .mass(10.0)
            .pin_corners(),
    );
    run(&mut world, 2.0);
    let triangles = world.cloth(ClothId(0)).triangles.len();
    world.cloth_mut(ClothId(0)).set_tear_threshold(Some(10.0));
    let before = ALLOCATIONS.with(Cell::get);
    for _ in 0..60 {
        world.step();
    }
    let allocations = ALLOCATIONS.with(Cell::get) - before;
    let cloth = world.cloth(ClothId(0));
    eprintln!(
        "{} links torn, {} of {triangles} triangles left",
        cloth.torn.len(),
        cloth.triangles.len()
    );
    assert!(!cloth.torn.is_empty());
    assert!(cloth.triangles.len() < triangles);
    assert_eq!(allocations, 0, "tearing allocated {allocations} times");
}

/// A cloth whose corner links tear lets go of its pins entirely, since the
/// soft bending links across each torn link go with it, and falls.
#[test]
fn torn_corners_let_go() {
    let mut world = World::new(WorldConfig::default());
    world.spawn_cloth(
        ClothBuilder::grid(20, 20)
            .size(3.0, 3.0)
            .position(Vec3::new(0.0, CLOTH_HEIGHT, 0.0))
            .mass(10.0)
            .pin_corners(),
    );
    run(&mut world, 2.0);
    let weight = free_mass(&world) * G;
    let hanging = world.telemetry().cloth.unwrap();
    world.cloth_mut(ClothId(0)).set_tear_threshold(Some(10.0));
    run(&mut world, 1.0);
    let cloth = world.telemetry().cloth.unwrap();
    eprintln!(
        "pins held {:.2} N of {weight:.2} N, then {:?} N after {} links tore; lowest particle {:.3} m, then {:.3} m",
        hanging.pin_force.y, cloth.pin_force, cloth.torn, hanging.lowest, cloth.lowest
    );
    assert!(hanging.pin_force.y > 0.98 * weight);
    assert_eq!(cloth.pin_force, Vec3::ZERO);
    assert!(
        cloth.lowest < hanging.lowest - 0.5,
        "the cloth did not fall"
    );
}

/// Once a drop has sized the contact and pair buffers, Gravity Net steps
/// with its sphere resting in the cloth without allocating.
#[test]
fn gravity_net_step_does_not_allocate() {
    let (mut world, _) = gravity_net(4.0);
    run(&mut world, 3.0);
    let before = ALLOCATIONS.with(Cell::get);
    let mut contacts = 0;
    for _ in 0..60 {
        world.step();
        contacts += world.contacts().len();
    }
    let allocations = ALLOCATIONS.with(Cell::get) - before;
    assert!(contacts > 0, "no contacts while counting");
    assert_eq!(allocations, 0, "step allocated {allocations} times");
}

/// A save taken while a 200 kg sphere sinks into the net, just after the
/// first links under it tore, reloads with the same hash, torn links, and
/// triangles, and both worlds then step on bit for bit.
#[test]
fn saved_cloth_resumes_where_it_was() {
    let (mut world, _) = gravity_net(200.0);
    world.cloth_mut(ClothId(0)).set_tear_threshold(Some(400.0));
    while world.telemetry().cloth.unwrap().torn == 0 {
        world.step();
    }
    let json = Scene::from_world("torn", &world).to_json();
    let mut reloaded = Scene::from_json(&json).unwrap().build().unwrap();
    let torn = |world: &World| {
        let cloth = world.cloth(ClothId(0));
        (world.telemetry().cloth.unwrap().torn, cloth.triangles.len())
    };
    eprintln!(
        "saved at tick {} with (torn, triangles) {:?}, {} bytes",
        world.tick,
        torn(&world),
        json.len()
    );
    assert_eq!(reloaded.state_hash(), world.state_hash());
    assert_eq!(torn(&reloaded), torn(&world));
    for _ in 0..120 {
        world.step();
        reloaded.step();
    }
    assert_eq!(reloaded.state_hash(), world.state_hash());
    assert_eq!(torn(&reloaded), torn(&world));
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
