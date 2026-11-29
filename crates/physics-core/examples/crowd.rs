//! Drops 1000 spheres into a 6 m by 6 m box of five planes and lets them
//! pile up. At the end it counts spheres whose center left the box and
//! reports the deepest sphere penetration into the floor or a wall.
//!
//! Usage: `crowd [--seconds <s>] [common flags]`, 10 s by default.

mod common;
#[path = "common/crowd_scene.rs"]
mod crowd_scene;

use common::{Args, ticks};
use crowd_scene::{HALF_WIDTH, RADIUS, spawn_crowd};
use physics_core::World;
use serde::Serialize;

#[derive(Serialize, Clone, Copy)]
struct Sample {
    escaped: usize,
    max_penetration: f32,
}

fn main() -> std::io::Result<()> {
    let args = Args::parse();
    let seconds = args.get("--seconds").unwrap_or(10.0);
    let mut world = World::new(args.config());
    let spheres = spawn_crowd(&mut world);

    let mut recorder = args.recorder()?;
    let mut last = None;
    for _ in 0..ticks(&world, seconds) {
        last = Some(recorder.step(&mut world, |w| {
            let mut sample = Sample {
                escaped: 0,
                max_penetration: 0.0,
            };
            for &s in &spheres {
                let p = w.body(s).position;
                let reach = p.x.abs().max(p.z.abs());
                if p.y < 0.0 || reach > HALF_WIDTH {
                    sample.escaped += 1;
                }
                let penetration = (RADIUS - p.y).max(reach + RADIUS - HALF_WIDTH);
                sample.max_penetration = sample.max_penetration.max(penetration);
            }
            sample
        })?);
    }
    let mean_tick = recorder.mean_tick_us();
    recorder.finish()?;
    let last = last.expect("ran no ticks");
    println!(
        "substeps {} iterations {}: after {seconds} s {} of {} spheres outside the box, deepest penetration {:.4} m, mean tick {mean_tick:.1} us",
        world.config.substeps,
        world.config.solver_iterations,
        last.escaped,
        spheres.len(),
        last.max_penetration
    );
    Ok(())
}
