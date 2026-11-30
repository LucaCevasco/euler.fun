use physics_core::Collider;
use presets::falling_spheres::{RADIUS, scene};

/// The sandbox captures this preset at frame 240, which is 2 s on a 120 Hz
/// display, and expects every sphere at rest on the floor by then.
#[test]
fn every_sphere_rests_on_the_floor_within_two_seconds() {
    let mut world = scene().build().unwrap();
    let spheres: Vec<usize> = (0..world.bodies.len())
        .filter(|&i| matches!(world.bodies[i].collider, Collider::Sphere { .. }))
        .collect();
    let at_rest = |world: &physics_core::World| {
        spheres.iter().all(|&i| {
            let body = &world.bodies[i];
            (body.position.y - RADIUS).abs() < 1e-3 && body.linear_velocity.length() < 1e-3
        })
    };
    let settled = (1..=240).find(|_| {
        world.step();
        at_rest(&world)
    });
    eprintln!(
        "falling spheres: {} spheres at rest after tick {settled:?}",
        spheres.len()
    );
    assert_eq!(spheres.len(), 49);
    assert!(
        settled.is_some_and(|tick| tick <= 180),
        "settled at {settled:?}"
    );
    for _ in 0..240 {
        world.step();
    }
    assert!(at_rest(&world), "a sphere left the floor after settling");
}
