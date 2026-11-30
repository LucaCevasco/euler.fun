use physics_core::BodyType;

/// The striker's speed just before it first moves another ball, against
/// the far ball's top speed and the middle balls' speed once the transfer
/// is done. The middle balls must keep under 5 percent of the striker's
/// speed and stay within 5 mm of rest.
#[test]
fn cradle_passes_the_striker_speed_to_the_far_ball() {
    let mut world = presets::newtons_cradle::scene().build().unwrap();
    let balls: Vec<usize> = (0..world.bodies.len())
        .filter(|&i| world.bodies[i].body_type == BodyType::Dynamic)
        .collect();
    let rest: Vec<_> = balls[1..balls.len() - 1]
        .iter()
        .map(|&i| world.bodies[i].position)
        .collect();
    let speed = |world: &physics_core::World, i: usize| world.bodies[i].linear_velocity.length();
    let (mut striker, mut far, mut middle_speed, mut middle_move) =
        (0.0f32, 0.0f32, 0.0f32, 0.0f32);
    let mut transfer = None;
    for tick in 0..150 {
        world.step();
        if transfer.is_none() {
            striker = striker.max(speed(&world, balls[0]));
            if balls[1..].iter().any(|&i| speed(&world, i) > 1e-3) {
                transfer = Some(tick);
            }
        }
        far = far.max(speed(&world, balls[balls.len() - 1]));
        for (k, &i) in balls[1..balls.len() - 1].iter().enumerate() {
            middle_move = middle_move.max((world.bodies[i].position - rest[k]).length());
            if transfer.is_some_and(|t| tick > t + 1) {
                middle_speed = middle_speed.max(speed(&world, i));
            }
        }
    }
    eprintln!(
        "cradle: striker {striker:.4} m/s, far ball {far:.4} m/s ({:.1} %), middle balls after the transfer {middle_speed:.4} m/s, moved at most {:.2} mm",
        100.0 * far / striker,
        1000.0 * middle_move
    );
    assert!(far >= 0.9 * striker, "far ball left at {far} of {striker}");
    assert!(
        middle_speed < 0.05 * striker,
        "middle balls kept {middle_speed}"
    );
    assert!(middle_move < 0.005, "middle balls moved {middle_move} m");
}
