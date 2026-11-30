use physics_core::{BodyRef, Constraint, RigidBodyBuilder, Scene, Vec3, World, WorldConfig};

const BALLS: usize = 5;
const RADIUS: f32 = 0.1;
/// Touching balls make every contact of the row live in one substep, and
/// the Gauss-Seidel solve then spreads the striker's momentum over the row:
/// the far ball left with 30 percent of the striker's speed. With 1 mm gaps
/// each impact lands in its own substep and passes the whole momentum on.
const GAP: f32 = 0.001;
const STRING: f32 = 1.0;
const PIVOT_HEIGHT: f32 = 2.0;
const PULL_DEGREES: f32 = 30.0;
/// Fewer substeps keep less of the swing, as in Chaos Theory.
const SUBSTEPS: u32 = 40;

/// Five elastic, frictionless balls on strings, with the first pulled back.
pub fn scene() -> Scene {
    let mut world = World::new(WorldConfig {
        substeps: SUBSTEPS,
        ..WorldConfig::default()
    });
    world.spawn(RigidBodyBuilder::plane(Vec3::Y, 0.0).build());
    let spacing = 2.0 * RADIUS + GAP;
    for i in 0..BALLS {
        let pivot = Vec3::new(
            (i as f32 - 0.5 * (BALLS - 1) as f32) * spacing,
            PIVOT_HEIGHT,
            0.0,
        );
        let angle = if i == 0 {
            -PULL_DEGREES.to_radians()
        } else {
            0.0
        };
        let ball = world.spawn(
            RigidBodyBuilder::sphere(RADIUS)
                .position(pivot + STRING * Vec3::new(angle.sin(), -angle.cos(), 0.0))
                .restitution(1.0)
                .friction(0.0, 0.0)
                .build(),
        );
        world.add_constraint(Constraint::distance(
            BodyRef::Rigid(ball),
            Vec3::ZERO,
            BodyRef::Static,
            pivot,
            STRING,
            0.0,
        ));
    }
    Scene::from_world("Newton's Cradle", &world)
}
