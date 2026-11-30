use criterion::{Criterion, criterion_group, criterion_main};
use physics_core::{ClothBuilder, RigidBodyBuilder, Scene, Vec3, World, WorldConfig};
use std::hint::black_box;

#[path = "../examples/common/crowd_scene.rs"]
mod crowd_scene;

/// One substep and no gravity, so the cost is integration plus a broad phase
/// that finds nothing. Gravity would grow every speed, and with it every
/// motion margin, over the millions of ticks criterion runs, until the boxes
/// overlapped.
fn step_1000_free_bodies(c: &mut Criterion) {
    let mut world = World::new(WorldConfig {
        gravity: Vec3::ZERO,
        substeps: 1,
        ..Default::default()
    });
    for i in 0..1000 {
        let (x, z) = ((i % 32) as f32, (i / 32) as f32);
        world.spawn(
            RigidBodyBuilder::sphere(0.25)
                .position(Vec3::new(x, 10.0, z))
                .velocity(Vec3::new(0.1 * x, 0.0, -0.1 * z))
                .angular_velocity(Vec3::new(0.5, 1.0, -0.25))
                .build(),
        );
    }
    let start_tick = world.tick;
    c.bench_function("step_1000_free_bodies", |b| {
        b.iter(|| black_box(&mut world).step())
    });
    assert!(world.tick > start_tick, "bench never stepped the world");
    assert_eq!(world.candidate_pair_count(), 0, "free bodies overlapped");
}

/// The crowd example's 1000 spheres after 5 s, when the pile has landed and
/// is still compacting slowly, stepped at the default solver config.
fn crowd_1000(c: &mut Criterion) {
    let mut world = World::new(WorldConfig::default());
    crowd_scene::spawn_crowd(&mut world);
    for _ in 0..600 {
        world.step();
    }
    let start_tick = world.tick;
    c.bench_function("crowd_1000", |b| b.iter(|| black_box(&mut world).step()));
    assert!(world.tick > start_tick, "bench never stepped the world");
    assert!(!world.contacts().is_empty(), "the pile has no contacts");
}

/// Gravity Net with an 80 by 80 cloth pinned at every third edge particle,
/// 3 s after the drop, when the 4 kg sphere rests in the cloth, stepped at
/// the default solver config.
fn cloth_80(c: &mut Criterion) {
    let mut world = World::new(WorldConfig::default());
    world.spawn(RigidBodyBuilder::plane(Vec3::Y, 0.0).build());
    world.spawn(
        RigidBodyBuilder::sphere(0.5)
            .mass(4.0)
            .restitution(0.0)
            .position(Vec3::new(0.0, 5.0, 0.0))
            .build(),
    );
    world.spawn_cloth(
        ClothBuilder::grid(80, 80)
            .size(6.0, 6.0)
            .position(Vec3::new(0.0, 2.0, 0.0))
            .mass(10.0)
            .pin_edges(3),
    );
    for _ in 0..360 {
        world.step();
    }
    let start_tick = world.tick;
    c.bench_function("cloth_80", |b| b.iter(|| black_box(&mut world).step()));
    assert!(world.tick > start_tick, "bench never stepped the world");
    assert!(!world.contacts().is_empty(), "the sphere left the cloth");
}

/// Reads, parses, validates, and builds the largest preset file, the
/// 1000-sphere crowd.
fn scene_load(c: &mut Criterion) {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/scenes/crowd.json"
    );
    c.bench_function("scene_load", |b| {
        b.iter(|| {
            let text = std::fs::read_to_string(black_box(path)).unwrap();
            Scene::from_json(&text).unwrap().build().unwrap()
        })
    });
}

criterion_group!(
    benches,
    step_1000_free_bodies,
    crowd_1000,
    cloth_80,
    scene_load
);
criterion_main!(benches);
