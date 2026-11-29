//! Stacks ten unit cubes on the floor and lets them settle.
//!
//! Reports the settle time (after which every body stays under 0.01 m/s),
//! the largest speed from 3 s on, and the horizontal drift of the top cube.
//! Speed is the fastest point of a body, |v| + |w| times its bounding radius.
//!
//! Usage: `stack [--seconds <s>] [common flags]`, 30 s by default.

mod common;

use common::{Args, ticks};
use physics_core::{RigidBodyBuilder, Vec3, World};
use serde::Serialize;

const CUBES: usize = 10;
const HALF: f32 = 0.5;
const SETTLED_SPEED: f32 = 0.01;

#[derive(Serialize, Clone, Copy)]
struct Sample {
    max_speed: f32,
    top_drift: f32,
    top_height: f32,
}

fn main() -> std::io::Result<()> {
    let args = Args::parse();
    let seconds = args.get("--seconds").unwrap_or(30.0);
    let mut world = World::new(args.config());
    world.spawn(RigidBodyBuilder::plane(Vec3::Y, 0.0).build());
    let cubes: Vec<_> = (0..CUBES)
        .map(|k| {
            world.spawn(
                RigidBodyBuilder::cuboid(Vec3::splat(HALF))
                    .position(Vec3::new(0.0, HALF * (2 * k + 1) as f32, 0.0))
                    .build(),
            )
        })
        .collect();
    let top = cubes[CUBES - 1];
    let start = world.body(top).position;
    let radius = Vec3::splat(HALF).length();

    let mut recorder = args.recorder()?;
    let (mut settle_time, mut max_after_3s) = (0.0, 0.0f32);
    let mut last = None;
    for _ in 0..ticks(&world, seconds) {
        let sample = recorder.step(&mut world, |w| Sample {
            max_speed: cubes
                .iter()
                .map(|&c| {
                    let b = w.body(c);
                    b.linear_velocity.length() + b.angular_velocity.length() * radius
                })
                .fold(0.0, f32::max),
            top_drift: (w.body(top).position - start).with_y(0.0).length(),
            top_height: w.body(top).position.y,
        })?;
        let t = world.time();
        if sample.max_speed >= SETTLED_SPEED {
            settle_time = t;
        }
        if t >= 3.0 {
            max_after_3s = max_after_3s.max(sample.max_speed);
        }
        last = Some(sample);
    }
    let mean_tick = recorder.mean_tick_us();
    recorder.finish()?;
    let last = last.expect("ran no ticks");
    let standing = (last.top_height - start.y).abs() < 0.01;
    println!(
        "substeps {} iterations {}: settled at {settle_time:.3} s, max speed from 3 s {max_after_3s:.2e} m/s, top drift after {seconds} s {:.2e} m, top height {:.4} m, standing {standing}, mean tick {:.1} us",
        world.config.substeps,
        world.config.solver_iterations,
        last.top_drift,
        last.top_height,
        mean_tick
    );
    Ok(())
}
