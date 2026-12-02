use std::collections::HashSet;

use physics_core::{BodyId, BodyRef, ClothId, Constraint, Vec3, World};
use presets::gravity_net;

/// The threshold the sandbox's Tearing box turns on.
const TEAR_THRESHOLD: f32 = 400.0;
const RADIUS: f32 = 0.5;

fn net(mass: f32) -> World {
    let mut world = gravity_net::scene().build().unwrap();
    world.body_mut(BodyId(1)).set_mass(mass);
    world
        .cloth_mut(ClothId(0))
        .set_tear_threshold(Some(TEAR_THRESHOLD));
    world
}

fn links(world: &World) -> HashSet<[u32; 2]> {
    world
        .cloth(ClothId(0))
        .links
        .iter()
        .flatten()
        .map(|link| match *link {
            Constraint::Distance {
                a: BodyRef::Particle(a),
                b: BodyRef::Particle(b),
                ..
            } => [a.0, b.0],
            _ => unreachable!("cloth links join two particles"),
        })
        .collect()
}

fn horizontal(a: Vec3, b: Vec3) -> f32 {
    (a.x - b.x).hypot(a.z - b.z)
}

/// A 200 kg sphere tears only links within a metre of where it lands and
/// falls through the hole to the floor, while the rest of the net hangs on
/// from every pin. Measured: the farthest torn link sits 0.39 m out and
/// the weakest pin holds 0.11 N, so the 0.01 N floor only rules out a pin
/// that holds nothing.
#[test]
fn heavy_sphere_tears_through_the_middle() {
    let mut world = net(200.0);
    let rest: Vec<Vec3> = world.particles.iter().map(|p| p.position).collect();
    let drop = world.body(BodyId(1)).position;
    let before = links(&world);
    for _ in 0..240 {
        world.step();
    }
    let torn: Vec<[u32; 2]> = before.difference(&links(&world)).copied().collect();
    let farthest = torn
        .iter()
        .map(|&[a, b]| horizontal(0.5 * (rest[a as usize] + rest[b as usize]), drop))
        .fold(0.0, f32::max);
    let at_pins = torn
        .iter()
        .filter(|ends| {
            ends.iter()
                .any(|&i| world.particles[i as usize].inverse_mass == 0.0)
        })
        .count();
    let sphere = world.body(BodyId(1)).position;
    let over = world
        .particles
        .iter()
        .filter(|p| horizontal(p.position, sphere) < RADIUS)
        .map(|p| p.position.y)
        .fold(f32::INFINITY, f32::min);
    let weakest = world.telemetry().cloth.unwrap().weakest_pin.unwrap();
    eprintln!(
        "{} links torn, the farthest {farthest:.3} m from the drop, {at_pins} at a pin; sphere top at {:.3} m under cloth at {over:.3} m; weakest pin {weakest:.3} N",
        torn.len(),
        sphere.y + RADIUS
    );
    assert!(!torn.is_empty(), "nothing tore");
    assert!(farthest < 1.0, "a link tore {farthest} m from the sphere");
    assert_eq!(at_pins, 0, "links tore at the pins");
    assert!(
        sphere.y + RADIUS < over,
        "the sphere is not below the cloth"
    );
    assert!(weakest > 0.01, "a pin carries {weakest} N");
}

/// At the same threshold the 4 and 16 kg spheres bounce without tearing
/// anything. Their links peak at 76 and 181 N.
#[test]
fn light_spheres_do_not_tear() {
    for mass in [4.0, 16.0] {
        let mut world = net(mass);
        let h = world.substep();
        let mut peak = 0.0f32;
        for _ in 0..240 {
            world.step();
            let links = world.cloth(ClothId(0)).links.iter().flatten();
            peak = links.fold(peak, |peak, link| peak.max(-link.lambda() / (h * h)));
        }
        eprintln!("{mass} kg: peak link tension {peak:.0} N");
        assert!(
            world.cloth(ClothId(0)).torn.is_empty(),
            "{mass} kg tore the net"
        );
    }
}
