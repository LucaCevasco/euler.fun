use physics_core::{BodyRef, Constraint, RigidBodyBuilder, Scene, Vec3, World, WorldConfig};

const STIFFNESS: [f32; 3] = [20.0, 80.0, 320.0];
const MASS: f32 = 1.0;
const REST_LENGTH: f32 = 1.0;
const AMPLITUDE: f32 = 0.15;
const ANCHOR_HEIGHT: f32 = 3.0;

/// Three 1 kg masses hung on springs of 20, 80, and 320 N/m, each released
/// 15 cm below its equilibrium, for periods of 2 pi sqrt(m / k).
pub fn scene() -> Scene {
    let mut world = World::new(WorldConfig::default());
    world.spawn(RigidBodyBuilder::plane(Vec3::Y, 0.0).build());
    let g = -world.config.gravity.y;
    for (i, k) in STIFFNESS.into_iter().enumerate() {
        let anchor = Vec3::new(i as f32 - 1.0, ANCHOR_HEIGHT, 0.0);
        let drop = REST_LENGTH + MASS * g / k + AMPLITUDE;
        let mass = world.spawn(
            RigidBodyBuilder::sphere(0.15)
                .mass(MASS)
                .position(anchor - Vec3::Y * drop)
                .build(),
        );
        world.add_constraint(Constraint::spring(
            BodyRef::Rigid(mass),
            Vec3::ZERO,
            BodyRef::Static,
            anchor,
            REST_LENGTH,
            k,
        ));
    }
    Scene::from_world("Springs", &world)
}
