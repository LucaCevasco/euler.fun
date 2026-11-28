//! Drops a sphere from 10 m for one second and checks the height against the
//! exact semi-implicit Euler solution y_n = y0 - g h^2 n (n + 1) / 2, where
//! h = dt / substeps and n counts substeps.
//!
//! Flags: `--telemetry <path>` writes JSON lines there instead of stdout.
//! `--hitch` drives 60 Hz frames through `FixedStepper`, with one 0.5 s frame.
//! `--timing` adds wall-clock `tick_time_us`, which makes the output
//! nondeterministic.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::time::Instant;

use physics_core::{FixedStepper, RigidBodyBuilder, Vec3, World, WorldConfig};

const Y0: f32 = 10.0;
const TICKS: u32 = 120;
const FRAME_DT: f32 = 1.0 / 60.0;
const FRAMES: u32 = 60;
const HITCH_FRAME: u32 = 30;
const HITCH_DT: f32 = 0.5;

fn main() -> std::io::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let telemetry_path = args
        .iter()
        .position(|a| a == "--telemetry")
        .map(|i| args.get(i + 1).expect("--telemetry needs a path"));
    let hitch = args.iter().any(|a| a == "--hitch");
    let timing = args.iter().any(|a| a == "--timing");

    let mut out: Box<dyn Write> = match telemetry_path {
        Some(path) => Box::new(BufWriter::new(File::create(path)?)),
        None => Box::new(std::io::stdout().lock()),
    };

    let mut world = World::new(WorldConfig::default());
    let ball = world.spawn(
        RigidBodyBuilder::sphere(0.5)
            .position(Vec3::new(0.0, Y0, 0.0))
            .build(),
    );

    let tick_time = |us: f32| Some(us).filter(|_| timing);

    if hitch {
        let mut stepper = FixedStepper::default();
        for frame in 0..FRAMES {
            let frame_dt = if frame == HITCH_FRAME {
                HITCH_DT
            } else {
                FRAME_DT
            };
            let start = Instant::now();
            let ticks = stepper.advance(&mut world, frame_dt);
            let per_tick_us = start.elapsed().as_secs_f32() * 1e6 / ticks.max(1) as f32;
            if frame == HITCH_FRAME {
                println!(
                    "hitch frame {frame}: frame_dt {HITCH_DT} s ran {ticks} ticks, max_ticks_per_frame {}",
                    world.config.max_ticks_per_frame
                );
            }
            if ticks > 0 {
                emit(&mut out, &world, tick_time(per_tick_us))?;
            }
        }
    } else {
        for _ in 0..TICKS {
            let start = Instant::now();
            world.step();
            emit(
                &mut out,
                &world,
                tick_time(start.elapsed().as_secs_f32() * 1e6),
            )?;
        }
    }
    out.flush()?;

    let n = world.tick as f64 * world.config.substeps.max(1) as f64;
    let h = world.substep() as f64;
    let g = -world.config.gravity.y as f64;
    let discrete = Y0 as f64 - g * h * h * n * (n + 1.0) / 2.0;
    let y = world.body(ball).position.y as f64;
    println!(
        "final tick {} substeps {} t {:.6} s y {y:.6} m discrete {discrete:.6} m error {:.3e} m",
        world.tick,
        world.config.substeps,
        world.time(),
        (y - discrete).abs()
    );
    Ok(())
}

fn emit(out: &mut dyn Write, world: &World, tick_time_us: Option<f32>) -> std::io::Result<()> {
    let mut telemetry = world.telemetry();
    telemetry.tick_time_us = tick_time_us;
    serde_json::to_writer(&mut *out, &telemetry)?;
    writeln!(out)
}
