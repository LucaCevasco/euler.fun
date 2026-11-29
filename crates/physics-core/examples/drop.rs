//! Drops a sphere 1 m onto the floor and measures the first apex after the
//! first bounce over the drop height, which should be e^2.
//!
//! Usage: `drop [--restitution <e>] [common flags]`. Without `--restitution`
//! it runs e = 0, 0.6 and 1 in turn.

mod common;

use common::{Args, ticks};
use physics_core::{RigidBodyBuilder, Vec3, World};
use serde::Serialize;

const DROP: f32 = 1.0;
const RADIUS: f32 = 0.1;

#[derive(Serialize, Clone, Copy)]
struct Sample {
    restitution: f32,
    height: f32,
    vertical_velocity: f32,
}

fn main() -> std::io::Result<()> {
    let args = Args::parse();
    let restitutions = match args.get::<f32>("--restitution") {
        Some(e) => vec![e],
        None => vec![0.0, 0.6, 1.0],
    };
    let mut recorder = args.recorder()?;
    let mut results = Vec::new();
    for restitution in restitutions {
        let mut world = World::new(args.config());
        world.spawn(
            RigidBodyBuilder::plane(Vec3::Y, 0.0)
                .restitution(restitution)
                .build(),
        );
        let ball = world.spawn(
            RigidBodyBuilder::sphere(RADIUS)
                .position(Vec3::new(0.0, DROP + RADIUS, 0.0))
                .restitution(restitution)
                .build(),
        );
        let (mut rising, mut apex) = (false, 0.0f32);
        for _ in 0..ticks(&world, 3.0) {
            let sample = recorder.step(&mut world, |w| Sample {
                restitution,
                height: w.body(ball).position.y - RADIUS,
                vertical_velocity: w.body(ball).linear_velocity.y,
            })?;
            if sample.vertical_velocity > 0.0 {
                rising = true;
                apex = apex.max(sample.height);
            } else if rising {
                break;
            }
        }
        results.push((restitution, apex / DROP));
    }
    println!("mean tick {:.1} us", recorder.mean_tick_us());
    recorder.finish()?;
    for (e, ratio) in results {
        let expected = e * e;
        println!(
            "restitution {e}: apex ratio {ratio:.4}, e^2 {expected:.4}, off by {:.4} ({:.2}% of e^2)",
            ratio - expected,
            if expected > 0.0 {
                100.0 * (ratio / expected - 1.0)
            } else {
                f32::NAN
            }
        );
    }
    Ok(())
}
