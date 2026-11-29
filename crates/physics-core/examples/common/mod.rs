//! Flags and telemetry shared by the E1 scenario examples.
//!
//! Every scenario takes `--telemetry <path>` (JSON lines, stdout when absent),
//! `--substeps <n>` and `--iterations <n>` to override the solver defaults,
//! and `--timing` to add the wall-clock tick time, which makes the output
//! nondeterministic.

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::str::FromStr;
use std::time::Instant;

use physics_core::{Telemetry, World, WorldConfig};
use serde::Serialize;

pub struct Args(Vec<String>);

impl Args {
    pub fn parse() -> Self {
        Self(std::env::args().skip(1).collect())
    }

    pub fn get<T: FromStr>(&self, name: &str) -> Option<T> {
        let i = self.0.iter().position(|a| a == name)?;
        let value = self
            .0
            .get(i + 1)
            .unwrap_or_else(|| panic!("{name} needs a value"));
        Some(
            value
                .parse()
                .unwrap_or_else(|_| panic!("{name} got {value}")),
        )
    }

    pub fn config(&self) -> WorldConfig {
        let default = WorldConfig::default();
        WorldConfig {
            substeps: self.get("--substeps").unwrap_or(default.substeps),
            solver_iterations: self
                .get("--iterations")
                .unwrap_or(default.solver_iterations),
            ..default
        }
    }

    pub fn recorder(&self) -> io::Result<Recorder> {
        let out: Box<dyn Write> = match self.get::<String>("--telemetry") {
            Some(path) => Box::new(BufWriter::new(File::create(path)?)),
            None => Box::new(io::stdout().lock()),
        };
        Ok(Recorder {
            out,
            timing: self.0.iter().any(|a| a == "--timing"),
            ticks: 0,
            seconds: 0.0,
        })
    }
}

#[derive(Serialize)]
struct Line<T> {
    #[serde(flatten)]
    scenario: T,
    #[serde(flatten)]
    telemetry: Telemetry,
}

pub struct Recorder {
    out: Box<dyn Write>,
    timing: bool,
    ticks: u64,
    seconds: f64,
}

impl Recorder {
    /// Steps the world once, then writes its telemetry merged with the
    /// scenario fields that `measure` reads from the new state.
    pub fn step<T: Serialize + Copy>(
        &mut self,
        world: &mut World,
        measure: impl FnOnce(&World) -> T,
    ) -> io::Result<T> {
        let start = Instant::now();
        world.step();
        let elapsed = start.elapsed().as_secs_f64();
        self.ticks += 1;
        self.seconds += elapsed;
        let scenario = measure(world);
        let mut telemetry = world.telemetry();
        telemetry.tick_time_us = Some(elapsed as f32 * 1e6).filter(|_| self.timing);
        serde_json::to_writer(
            &mut self.out,
            &Line {
                scenario,
                telemetry,
            },
        )?;
        writeln!(self.out)?;
        Ok(scenario)
    }

    pub fn mean_tick_us(&self) -> f64 {
        self.seconds * 1e6 / self.ticks.max(1) as f64
    }

    pub fn finish(mut self) -> io::Result<()> {
        self.out.flush()
    }
}

pub fn ticks(world: &World, seconds: f64) -> u64 {
    (seconds / world.config.timestep as f64).round() as u64
}
