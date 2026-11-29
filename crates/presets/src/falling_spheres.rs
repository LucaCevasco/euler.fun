use physics_core::{RigidBodyBuilder, Scene, Vec3, World, WorldConfig};

pub const RADIUS: f32 = 0.25;
const SIDE: usize = 7;
const SPACING: f32 = 1.0;
const RESTITUTION: f32 = 0.4;

/// A 7 by 7 grid of equal spheres dropped from 0.5 to 1.5 m onto a floor.
/// The grid spacing keeps every sphere clear of its neighbours, so each one
/// bounces straight up and down and comes to rest on the floor, within
/// 1.3 s at this restitution.
pub fn scene() -> Scene {
    let mut world = World::new(WorldConfig::default());
    world.spawn(
        RigidBodyBuilder::plane(Vec3::Y, 0.0)
            .restitution(RESTITUTION)
            .build(),
    );
    let offset = -0.5 * SPACING * (SIDE - 1) as f32;
    for i in 0..SIDE {
        for j in 0..SIDE {
            let drop = 0.5 + ((i + 2 * j) % SIDE) as f32 / (SIDE - 1) as f32;
            let position = Vec3::new(
                offset + SPACING * i as f32,
                RADIUS + drop,
                offset + SPACING * j as f32,
            );
            world.spawn(
                RigidBodyBuilder::sphere(RADIUS)
                    .position(position)
                    .restitution(RESTITUTION)
                    .build(),
            );
        }
    }
    Scene::from_world("Falling Spheres", &world)
}
