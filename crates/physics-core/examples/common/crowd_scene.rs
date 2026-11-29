//! The crowd scene, shared by `examples/crowd.rs` and `benches/step.rs`.

use physics_core::{BodyId, RigidBodyBuilder, Vec3, World};

pub const HALF_WIDTH: f32 = 3.0;
pub const RADIUS: f32 = 0.2;
const SIDE: usize = 10;
const SPACING: f32 = 0.45;

/// The 1000 spheres start on a 10 by 10 by 10 lattice with a small
/// deterministic jitter so the pile does not stay symmetric.
pub fn spawn_crowd(world: &mut World) -> Vec<BodyId> {
    world.spawn(RigidBodyBuilder::plane(Vec3::Y, 0.0).build());
    for normal in [Vec3::X, -Vec3::X, Vec3::Z, -Vec3::Z] {
        world.spawn(RigidBodyBuilder::plane(normal, -HALF_WIDTH).build());
    }
    let mut lcg: u32 = 2024;
    let mut jitter = move || {
        lcg = lcg.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        ((lcg >> 8) as f32 / (1 << 24) as f32 - 0.5) * 0.04
    };
    let offset = -0.5 * SPACING * (SIDE - 1) as f32;
    let mut spheres = Vec::with_capacity(SIDE * SIDE * SIDE);
    for i in 0..SIDE * SIDE * SIDE {
        let (x, y, z) = (i % SIDE, i / (SIDE * SIDE), (i / SIDE) % SIDE);
        let position = Vec3::new(
            offset + SPACING * x as f32 + jitter(),
            0.5 + SPACING * y as f32,
            offset + SPACING * z as f32 + jitter(),
        );
        spheres.push(world.spawn(RigidBodyBuilder::sphere(RADIUS).position(position).build()));
    }
    spheres
}
