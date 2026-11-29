use glam::{Vec2, Vec3};
use renderer::OrbitCamera;

#[test]
fn orbit_keeps_target_distance() {
    let mut camera = OrbitCamera {
        target: Vec3::new(1.0, 2.0, -3.0),
        distance: 7.5,
        ..OrbitCamera::default()
    };
    let start = camera.eye();
    for _ in 0..90 {
        camera.orbit(1f32.to_radians(), 0.4f32.to_radians());
        let distance = camera.eye().distance(camera.target);
        assert!((distance - 7.5).abs() < 1e-4, "distance {distance}");
    }
    assert!(camera.eye().distance(start) > 1.0, "the eye did not move");
    let (origin, direction) = camera.ray(Vec2::ZERO, 1.6);
    let to_target = (camera.target - origin).normalize();
    assert!(
        direction.dot(to_target) > 0.9999,
        "center ray misses the target"
    );
}
