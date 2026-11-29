//! Launches a cube at 3 m/s along the floor, with mu_s = mu_d = mu on both
//! surfaces, and compares the stopping distance with v^2 / (2 mu g).
//!
//! Usage: `slide [--mu <mu>] [common flags]`. Without `--mu` it runs 0, 0.3,
//! and 0.8 in turn. Each run lasts 5 s, so at mu = 0 the cube must still be
//! moving at the end.

mod common;

use common::{Args, ticks};
use physics_core::{RigidBodyBuilder, Vec3, World};
use serde::Serialize;

const SPEED: f32 = 3.0;
const HALF: f32 = 0.25;
const STOPPED: f32 = 1e-3;

#[derive(Serialize, Clone, Copy)]
struct Sample {
    mu: f32,
    distance: f32,
    speed: f32,
}

fn main() -> std::io::Result<()> {
    let args = Args::parse();
    let mus = match args.get::<f32>("--mu") {
        Some(mu) => vec![mu],
        None => vec![0.0, 0.3, 0.8],
    };
    let mut recorder = args.recorder()?;
    let mut results = Vec::new();
    for mu in mus {
        let mut world = World::new(args.config());
        world.spawn(
            RigidBodyBuilder::plane(Vec3::Y, 0.0)
                .friction(mu, mu)
                .build(),
        );
        let cube = world.spawn(
            RigidBodyBuilder::cuboid(Vec3::splat(HALF))
                .position(Vec3::new(0.0, HALF, 0.0))
                .velocity(Vec3::new(SPEED, 0.0, 0.0))
                .friction(mu, mu)
                .build(),
        );
        let mut stopped_at = None;
        let mut last = None;
        for _ in 0..ticks(&world, 5.0) {
            let sample = recorder.step(&mut world, |w| Sample {
                mu,
                distance: w.body(cube).position.x,
                speed: w.body(cube).linear_velocity.length(),
            })?;
            if stopped_at.is_none() && sample.speed < STOPPED {
                stopped_at = Some(world.time());
            }
            last = Some(sample);
        }
        let g = -world.config.gravity.y;
        results.push((
            mu,
            last.expect("ran no ticks"),
            stopped_at,
            SPEED * SPEED / (2.0 * mu * g),
        ));
    }
    println!("mean tick {:.1} us", recorder.mean_tick_us());
    recorder.finish()?;
    for (mu, last, stopped_at, expected) in results {
        match stopped_at {
            Some(t) => println!(
                "mu {mu}: stopped at {t:.3} s after {:.4} m, v^2 / (2 mu g) {expected:.4} m ({:+.2}%)",
                last.distance,
                100.0 * (last.distance / expected - 1.0)
            ),
            None => println!(
                "mu {mu}: never stopped, {:.4} m in 5 s at {:.4} m/s",
                last.distance, last.speed
            ),
        }
    }
    Ok(())
}
