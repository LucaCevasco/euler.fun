use criterion::{Criterion, criterion_group, criterion_main};
use physics_core::{RigidBodyBuilder, Vec3, World, WorldConfig};
use std::hint::black_box;

fn step_1000_free_bodies(c: &mut Criterion) {
    let mut world = World::new(WorldConfig::default());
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
}

criterion_group!(benches, step_1000_free_bodies);
criterion_main!(benches);
