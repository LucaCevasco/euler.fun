//! A 1 m distance joint from a fixed pivot to a small bob, released from rest.
//! Measures the period from upward zero crossings over 20 s and compares it
//! with 2 pi sqrt(L/g) and with the exact large-amplitude period
//! 2 pi sqrt(L/g) 2 K(sin(theta0 / 2)) / pi. It also reports the amplitude
//! over the last 3 s, since the solver damps the swing.
//!
//! Usage: `pendulum [--angle <degrees>] [common flags]`. Without `--angle` it
//! runs 5 and 60 degrees in turn.

mod common;

use std::f64::consts::{FRAC_PI_2, TAU};

use common::{Args, ticks};
use physics_core::{BodyRef, Constraint, RigidBodyBuilder, Vec3, World};
use serde::Serialize;

const LENGTH: f32 = 1.0;
const PIVOT: Vec3 = Vec3::new(0.0, 2.0, 0.0);

#[derive(Serialize, Clone, Copy)]
struct Sample {
    amplitude_degrees: f32,
    angle: f32,
}

/// Complete elliptic integral of the first kind by the arithmetic-geometric
/// mean, K(k) = pi / (2 agm(1, sqrt(1 - k^2))).
fn elliptic_k(k: f64) -> f64 {
    let (mut a, mut b) = (1.0, (1.0 - k * k).sqrt());
    while (a - b).abs() > 1e-15 {
        (a, b) = (0.5 * (a + b), (a * b).sqrt());
    }
    FRAC_PI_2 / a
}

fn main() -> std::io::Result<()> {
    let args = Args::parse();
    let angles = match args.get::<f32>("--angle") {
        Some(a) => vec![a],
        None => vec![5.0, 60.0],
    };
    let mut recorder = args.recorder()?;
    let mut results = Vec::new();
    for degrees in angles {
        let theta = degrees.to_radians();
        let mut world = World::new(args.config());
        let bob = world.spawn(
            RigidBodyBuilder::sphere(0.05)
                .position(PIVOT + LENGTH * Vec3::new(theta.sin(), -theta.cos(), 0.0))
                .build(),
        );
        world.add_constraint(Constraint::distance(
            BodyRef::Rigid(bob),
            Vec3::ZERO,
            BodyRef::Static,
            PIVOT,
            LENGTH,
            0.0,
        ));
        let dt = world.config.timestep as f64;
        let mut crossings = Vec::new();
        let mut prev = theta;
        let mut final_amplitude = 0.0f32;
        let total = ticks(&world, 20.0);
        for tick in 0..total {
            let sample = recorder.step(&mut world, |w| {
                let offset = w.body(bob).position - PIVOT;
                Sample {
                    amplitude_degrees: degrees,
                    angle: offset.x.atan2(-offset.y),
                }
            })?;
            if prev < 0.0 && sample.angle >= 0.0 {
                let fraction = sample.angle as f64 / (sample.angle - prev) as f64;
                crossings.push(world.time() - dt * fraction);
            }
            prev = sample.angle;
            if tick + ticks(&world, 3.0) >= total {
                final_amplitude = final_amplitude.max(sample.angle.abs());
            }
        }
        let period = (crossings[crossings.len() - 1] - crossings[0]) / (crossings.len() - 1) as f64;
        let g = -world.config.gravity.y as f64;
        let small = TAU * (LENGTH as f64 / g).sqrt();
        let exact = small * 2.0 * elliptic_k((theta as f64 / 2.0).sin()) / std::f64::consts::PI;
        results.push((degrees, period, small, exact, final_amplitude.to_degrees()));
    }
    println!("mean tick {:.1} us", recorder.mean_tick_us());
    recorder.finish()?;
    for (degrees, period, small, exact, amplitude) in results {
        println!(
            "angle {degrees} deg: period {period:.5} s, 2 pi sqrt(L/g) {small:.5} s ({:+.3}%), exact {exact:.5} s ({:+.3}%), amplitude after 20 s {amplitude:.2} deg",
            100.0 * (period / small - 1.0),
            100.0 * (period / exact - 1.0)
        );
    }
    Ok(())
}
