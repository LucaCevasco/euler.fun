use physics_core::{BodyRef, Constraint, RigidBodyBuilder, Scene, Vec3, World, WorldConfig};

const ARM: f32 = 0.8;
const BOB_RADIUS: f32 = 0.1;
/// The lowest a bob can reach is just above the floor, so potential energy
/// measured from y = 0 stays close to the energy each pendulum can lose.
const PIVOT_HEIGHT: f32 = 2.0 * ARM + BOB_RADIUS + 0.05;
/// More than the bob diameter plus the contact slop apart, so the twins
/// never touch and only the start angle sets them apart.
const TWIN_SPACING: f32 = 0.6;
const START_ANGLE_DEGREES: f32 = 120.0;
const NUDGE: f32 = 1e-6;
/// XPBD damping falls with the substep size. A 120 degree double pendulum
/// lost up to 7.8 percent of its energy in 20 s at 120 substeps, 4.1 at 240,
/// and 2.9 at 300.
const SUBSTEPS: u32 = 300;

/// Two double pendulums side by side whose upper arms start 1e-6 rad apart.
/// Rods join bob centers, so the bobs never spin.
pub fn scene() -> Scene {
    let mut world = World::new(WorldConfig {
        substeps: SUBSTEPS,
        ..WorldConfig::default()
    });
    world.spawn(RigidBodyBuilder::plane(Vec3::Y, 0.0).build());
    let start = START_ANGLE_DEGREES.to_radians();
    for (z, nudge) in [(-0.5 * TWIN_SPACING, 0.0), (0.5 * TWIN_SPACING, NUDGE)] {
        let pivot = Vec3::new(0.0, PIVOT_HEIGHT, z);
        let arm = |angle: f32| ARM * Vec3::new(angle.sin(), -angle.cos(), 0.0);
        let inner = pivot + arm(start + nudge);
        let outer = inner + arm(start);
        let bob = |position| {
            RigidBodyBuilder::sphere(BOB_RADIUS)
                .position(position)
                .build()
        };
        let inner = BodyRef::Rigid(world.spawn(bob(inner)));
        let outer = BodyRef::Rigid(world.spawn(bob(outer)));
        world.add_constraint(Constraint::distance(
            inner,
            Vec3::ZERO,
            BodyRef::Static,
            pivot,
            ARM,
            0.0,
        ));
        world.add_constraint(Constraint::distance(
            outer,
            Vec3::ZERO,
            inner,
            Vec3::ZERO,
            ARM,
            0.0,
        ));
    }
    Scene::from_world("Chaos Theory", &world)
}
