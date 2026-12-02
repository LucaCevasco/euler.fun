use glam::Vec3;
use serde::Serialize;

use crate::world::World;

/// Bodies and particles with zero inverse mass are excluded because their
/// mass is infinite.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Telemetry {
    pub tick: u64,
    pub time: f64,
    pub kinetic_energy: f32,
    /// Gravitational, zero where the position is orthogonal to gravity.
    pub potential_energy: f32,
    pub total_energy: f32,
    pub linear_momentum: Vec3,
    /// World frame, about the origin.
    pub angular_momentum: Vec3,
    /// Wall-clock cost of the last tick, measured by the host. `World` never
    /// reads a clock so its output stays deterministic.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tick_time_us: Option<f32>,
    /// Totals over every cloth, absent in a world without cloth.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cloth: Option<ClothTelemetry>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct ClothTelemetry {
    /// Force the pins exert on the cloth in the last substep, which equals
    /// the weight of the free particles at rest.
    pub pin_force: Vec3,
    pub torn: u32,
    /// Height of the lowest particle.
    pub lowest: f32,
    /// The least upward force any single pin exerts, `None` without pins.
    pub weakest_pin: Option<f32>,
}

impl World {
    pub fn telemetry(&self) -> Telemetry {
        let gravity = self.config.gravity;
        let mut kinetic_energy = 0.0;
        let mut potential_energy = 0.0;
        let mut linear_momentum = Vec3::ZERO;
        let mut angular_momentum = Vec3::ZERO;
        for body in self.bodies.iter().filter(|b| b.inverse_mass > 0.0) {
            let mass = body.mass();
            let omega_local = body.orientation.inverse() * body.angular_velocity;
            let momentum = mass * body.linear_velocity;
            kinetic_energy += 0.5 * mass * body.linear_velocity.length_squared()
                + 0.5 * omega_local.dot(body.inertia_local() * omega_local);
            potential_energy -= mass * gravity.dot(body.position);
            linear_momentum += momentum;
            angular_momentum += body.position.cross(momentum) + body.spin_angular_momentum();
        }
        for particle in self.particles.iter().filter(|p| p.inverse_mass > 0.0) {
            let mass = 1.0 / particle.inverse_mass;
            let momentum = mass * particle.velocity;
            kinetic_energy += 0.5 * mass * particle.velocity.length_squared();
            potential_energy -= mass * gravity.dot(particle.position);
            linear_momentum += momentum;
            angular_momentum += particle.position.cross(momentum);
        }
        Telemetry {
            tick: self.tick,
            time: self.time(),
            kinetic_energy,
            potential_energy,
            total_energy: kinetic_energy + potential_energy,
            linear_momentum,
            angular_momentum,
            tick_time_us: None,
            cloth: (!self.cloths.is_empty()).then(|| ClothTelemetry {
                pin_force: self
                    .cloths
                    .iter()
                    .map(|c| c.pin_force(&self.particles, self.substep()))
                    .sum(),
                torn: self.cloths.iter().map(|c| c.torn.len() as u32).sum(),
                lowest: self
                    .particles
                    .iter()
                    .map(|p| p.position.y)
                    .fold(f32::INFINITY, f32::min),
                weakest_pin: self
                    .cloths
                    .iter()
                    .filter_map(|c| c.weakest_pin(&self.particles, self.substep()))
                    .reduce(f32::min),
            }),
        }
    }
}
