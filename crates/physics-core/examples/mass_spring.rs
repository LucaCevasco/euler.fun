//! Undamped mass on a spring, k = m = 1, x0 = 1, v0 = 0, for 20 s under both
//! integrators. Explicit Euler gains a factor of 1 + dt^2 in energy per tick.
//! Semi-implicit Euler keeps it bounded near 1. The world runs one substep per
//! tick because the spring force is only updated between ticks.
//!
//! Usage: `mass_spring --dt <seconds> [--telemetry <path>] [--timing]`.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::time::Instant;

use physics_core::{Integrator, RigidBodyBuilder, Telemetry, Vec3, World, WorldConfig};
use serde::Serialize;

const STIFFNESS: f32 = 1.0;
const DURATION: f64 = 20.0;

#[derive(Serialize)]
struct Line {
    integrator: &'static str,
    spring_energy: f64,
    energy_ratio: f64,
    #[serde(flatten)]
    telemetry: Telemetry,
}

fn main() -> std::io::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let flag = |name: &str| {
        args.iter().position(|a| a == name).map(|i| {
            args.get(i + 1)
                .unwrap_or_else(|| panic!("{name} needs a value"))
        })
    };
    let dt: f32 = flag("--dt")
        .map(|v| v.parse().expect("--dt must be a number"))
        .unwrap_or(0.1);
    let timing = args.iter().any(|a| a == "--timing");

    let mut out: Box<dyn Write> = match flag("--telemetry") {
        Some(path) => Box::new(BufWriter::new(File::create(path)?)),
        None => Box::new(std::io::stdout().lock()),
    };

    let ticks = (DURATION / dt as f64).round() as u32;
    let mut summary = Vec::new();
    for (integrator, label) in [
        (Integrator::ExplicitEuler, "explicit"),
        (Integrator::SemiImplicitEuler, "semi_implicit"),
    ] {
        let mut world = World::new(WorldConfig {
            gravity: Vec3::ZERO,
            timestep: dt,
            substeps: 1,
            integrator,
            ..Default::default()
        });
        let mass = world.spawn(
            RigidBodyBuilder::sphere(0.1)
                .mass(1.0)
                .position(Vec3::X)
                .build(),
        );
        let energy = |world: &World| {
            let body = world.body(mass);
            let x = body.position.x as f64;
            let v = body.linear_velocity.x as f64;
            0.5 * STIFFNESS as f64 * x * x + 0.5 * body.mass() as f64 * v * v
        };
        let e0 = energy(&world);
        for _ in 0..ticks {
            let body = world.body_mut(mass);
            body.force = -STIFFNESS * body.position;
            let start = Instant::now();
            world.step();
            let elapsed_us = start.elapsed().as_secs_f32() * 1e6;
            let mut telemetry = world.telemetry();
            telemetry.tick_time_us = Some(elapsed_us).filter(|_| timing);
            let spring_energy = energy(&world);
            let line = Line {
                integrator: label,
                spring_energy,
                energy_ratio: spring_energy / e0,
                telemetry,
            };
            serde_json::to_writer(&mut out, &line)?;
            writeln!(out)?;
        }
        summary.push((label, energy(&world) / e0));
    }
    out.flush()?;
    drop(out);

    let exact = (1.0 + (dt as f64).powi(2)).powi(ticks as i32);
    println!("dt {dt} s, {ticks} ticks");
    for (label, ratio) in summary {
        println!("{label}: final E/E0 {ratio:.4}");
    }
    println!("explicit closed form (1 + dt^2)^n {exact:.4}");
    Ok(())
}
