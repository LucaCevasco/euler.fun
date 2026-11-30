use physics_core::{ClothBuilder, RigidBodyBuilder, Scene, Vec3, World, WorldConfig};

const RESOLUTION: u32 = 40;
const CLOTH_SIZE: f32 = 6.0;
const CLOTH_HEIGHT: f32 = 2.0;
/// About 0.28 kg/m², a heavy net, since the cloth's drag is what stops the
/// sphere. With a 2 kg cloth a 16 kg sphere still moved up or down at
/// 0.36 m/s after 8 s, against 0.14 m/s here.
const CLOTH_MASS: f32 = 10.0;
const SPHERE_RADIUS: f32 = 0.5;
const SPHERE_MASS: f32 = 4.0;
const DROP_HEIGHT: f32 = 5.0;

/// A 4 kg sphere dropped from 5 m onto a 40 by 40 cloth hung by its corners
/// 2 m above a floor. The sphere does not bounce on its own, so its rebound
/// comes from the cloth. Tearing is off until the inspector sets a
/// threshold.
pub fn scene() -> Scene {
    let mut world = World::new(WorldConfig::default());
    world.spawn(RigidBodyBuilder::plane(Vec3::Y, 0.0).build());
    world.spawn(
        RigidBodyBuilder::sphere(SPHERE_RADIUS)
            .mass(SPHERE_MASS)
            .restitution(0.0)
            .position(Vec3::new(0.0, DROP_HEIGHT, 0.0))
            .build(),
    );
    world.spawn_cloth(
        ClothBuilder::grid(RESOLUTION, RESOLUTION)
            .size(CLOTH_SIZE, CLOTH_SIZE)
            .position(Vec3::new(0.0, CLOTH_HEIGHT, 0.0))
            .mass(CLOTH_MASS)
            .pin_corners(),
    );
    Scene::from_world("Gravity Net", &world)
}
