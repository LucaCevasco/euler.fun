use std::hash::{DefaultHasher, Hasher};

use glam::Vec3;

use crate::body::{Collider, RigidBody};
use crate::cloth::{Cloth, ClothBuilder, ClothId, Particle, ParticleId};
use crate::collision::BroadPhase;
use crate::integrator::{Integrator, integrate};
use crate::solver::{
    BodyRef, Constraint, ConstraintId, find_contacts, find_particle_contacts, solve_substep,
};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WorldConfig {
    pub gravity: Vec3,
    pub timestep: f32,
    pub substeps: u32,
    pub solver_iterations: u32,
    pub integrator: Integrator,
    pub max_ticks_per_frame: u32,
}

/// Ten substeps of one iteration, from the E1 prototype at 120 Hz. More
/// substeps beat more iterations at equal cost: a ten-box tower drifted
/// 16 cm in 30 s at 2 substeps of 8 iterations and 0.3 to 1 cm at 20 of 1,
/// and a 60 degree pendulum kept 36 and 57 degrees of amplitude after 20 s.
/// On a landed 1000-sphere pile a tick costs 3.3 ms at ten substeps,
/// 4.0 ms at twelve, and 6.1 ms at twenty, against a 4 ms budget.
impl Default for WorldConfig {
    fn default() -> Self {
        Self {
            gravity: Vec3::new(0.0, -9.81, 0.0),
            timestep: 1.0 / 120.0,
            substeps: 10,
            solver_iterations: 1,
            integrator: Integrator::default(),
            max_ticks_per_frame: 8,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BodyId(pub u32);

#[derive(Debug, Clone, Default)]
pub struct World {
    pub config: WorldConfig,
    pub bodies: Vec<RigidBody>,
    /// Every cloth's particles, each cloth's in one contiguous run.
    pub particles: Vec<Particle>,
    pub cloths: Vec<Cloth>,
    pub constraints: Vec<Constraint>,
    /// A temporary joint, such as the cursor's hold on a body, solved after
    /// `constraints`. Kept apart so adding and dropping it never shifts a
    /// `ConstraintId`, and so a saved scene leaves it out.
    pub grab: Option<Constraint>,
    pub tick: u64,
    broad_phase: BroadPhase,
    contacts: Vec<Constraint>,
}

impl World {
    pub fn new(config: WorldConfig) -> Self {
        Self {
            config,
            bodies: Vec::new(),
            particles: Vec::new(),
            cloths: Vec::new(),
            constraints: Vec::new(),
            grab: None,
            tick: 0,
            broad_phase: BroadPhase::default(),
            contacts: Vec::new(),
        }
    }

    pub fn spawn(&mut self, body: RigidBody) -> BodyId {
        let id = BodyId(self.bodies.len() as u32);
        self.bodies.push(body);
        id
    }

    /// Appends the cloth's particles to `particles` and the cloth to
    /// `cloths`.
    pub fn spawn_cloth(&mut self, builder: ClothBuilder) -> ClothId {
        let id = ClothId(self.cloths.len() as u32);
        let first = self.particles.len() as u32;
        self.particles.extend(builder.particles());
        self.cloths.push(Cloth::new(builder, first));
        id
    }

    pub fn particle(&self, id: ParticleId) -> &Particle {
        &self.particles[id.0 as usize]
    }

    pub fn cloth(&self, id: ClothId) -> &Cloth {
        &self.cloths[id.0 as usize]
    }

    pub fn cloth_mut(&mut self, id: ClothId) -> &mut Cloth {
        &mut self.cloths[id.0 as usize]
    }

    pub fn add_constraint(&mut self, constraint: Constraint) -> ConstraintId {
        let id = ConstraintId(self.constraints.len() as u32);
        self.constraints.push(constraint);
        id
    }

    pub fn constraint(&self, id: ConstraintId) -> &Constraint {
        &self.constraints[id.0 as usize]
    }

    /// Pairs the broad phase passed to the narrow phase in the last tick.
    pub fn candidate_pair_count(&self) -> usize {
        self.broad_phase.pairs().len()
    }

    /// Contact constraints of the last substep, with their multipliers.
    pub fn contacts(&self) -> &[Constraint] {
        &self.contacts
    }

    pub fn body(&self, id: BodyId) -> &RigidBody {
        &self.bodies[id.0 as usize]
    }

    pub fn body_mut(&mut self, id: BodyId) -> &mut RigidBody {
        &mut self.bodies[id.0 as usize]
    }

    /// A hash of the bits of everything the next tick reads: the solver
    /// config, each body's pose, velocities, mass, inertia, shape, material
    /// and type, each particle, each cloth's material and links, and each
    /// joint and the grab, all without their multipliers. The tick count,
    /// the `prev_*` fields, which every substep overwrites before reading,
    /// and the multipliers, which restart each substep, are left out.
    pub fn state_hash(&self) -> u64 {
        fn floats(hasher: &mut DefaultHasher, values: &[f32]) {
            values.iter().for_each(|v| hasher.write_u32(v.to_bits()));
        }
        fn end(hasher: &mut DefaultHasher, body: BodyRef) {
            let (tag, id) = match body {
                BodyRef::Rigid(id) => (0, id.0),
                BodyRef::Static => (1, 0),
                BodyRef::Particle(id) => (2, id.0),
            };
            hasher.write_u8(tag);
            hasher.write_u32(id);
        }
        let h = &mut DefaultHasher::new();
        let c = self.config;
        floats(h, &[c.gravity.x, c.gravity.y, c.gravity.z, c.timestep]);
        h.write_u32(c.substeps);
        h.write_u32(c.solver_iterations);
        h.write_u8(c.integrator as u8);
        for body in &self.bodies {
            floats(h, &body.position.to_array());
            floats(h, &body.orientation.to_array());
            floats(h, &body.linear_velocity.to_array());
            floats(h, &body.angular_velocity.to_array());
            floats(h, &[body.inverse_mass]);
            floats(h, &body.inverse_inertia_local.to_array());
            let m = body.material;
            floats(h, &[m.restitution, m.static_friction, m.dynamic_friction]);
            h.write_u8(body.body_type as u8);
            match body.collider {
                Collider::Sphere { radius } => {
                    h.write_u8(0);
                    floats(h, &[radius]);
                }
                Collider::Box { half_extents } => {
                    h.write_u8(1);
                    floats(h, &half_extents.to_array());
                }
                Collider::Plane { normal, offset } => {
                    h.write_u8(2);
                    floats(h, &[normal.x, normal.y, normal.z, offset]);
                }
            }
        }
        for particle in &self.particles {
            floats(h, &particle.position.to_array());
            floats(h, &particle.velocity.to_array());
            floats(h, &[particle.inverse_mass]);
        }
        for cloth in &self.cloths {
            let m = cloth.material();
            floats(
                h,
                &[
                    m.stretch_compliance,
                    m.shear_compliance,
                    m.bending_compliance,
                    m.damping,
                    m.friction,
                    m.tear_threshold.unwrap_or(-1.0),
                    m.thickness,
                ],
            );
            h.write_u8(m.coupling as u8);
            h.write_u32(cloth.particles.start);
            h.write_u32(cloth.particles.end);
        }
        let links = self.cloths.iter().flat_map(|c| c.links.iter().flatten());
        for joint in self.constraints.iter().chain(&self.grab).chain(links) {
            match *joint {
                Constraint::Distance {
                    a,
                    b,
                    local_a,
                    local_b,
                    rest_length,
                    compliance,
                    ..
                } => {
                    h.write_u8(0);
                    end(h, a);
                    end(h, b);
                    floats(h, &local_a.to_array());
                    floats(h, &local_b.to_array());
                    floats(h, &[rest_length, compliance]);
                }
                Constraint::Attachment {
                    a,
                    b,
                    local_a,
                    local_b,
                    compliance,
                    ..
                } => {
                    h.write_u8(1);
                    end(h, a);
                    end(h, b);
                    floats(h, &local_a.to_array());
                    floats(h, &local_b.to_array());
                    floats(h, &[compliance]);
                }
                Constraint::Contact(_) => h.write_u8(2),
            }
        }
        h.finish()
    }

    pub fn time(&self) -> f64 {
        self.tick as f64 * self.config.timestep as f64
    }

    /// Step size of one solver substep.
    pub fn substep(&self) -> f32 {
        self.config.timestep / self.config.substeps.max(1) as f32
    }

    /// Advances one fixed tick of `substeps` substeps. Forces and torques set
    /// before the call act for this tick only and are cleared afterwards.
    pub fn step(&mut self) {
        let WorldConfig {
            gravity,
            timestep,
            integrator,
            substeps,
            solver_iterations,
            ..
        } = self.config;
        let h = self.substep();
        self.broad_phase.update(&self.bodies, gravity, timestep);
        self.broad_phase.update_particles(
            &self.bodies,
            &self.particles,
            &self.cloths,
            gravity,
            timestep,
        );
        for _ in 0..substeps.max(1) {
            for body in &mut self.bodies {
                body.prev_position = body.position;
                body.prev_orientation = body.orientation;
                integrate(body, integrator, gravity, h);
            }
            for cloth in &mut self.cloths {
                cloth.integrate(&mut self.particles, integrator, gravity, h);
                cloth.reset_lambdas();
            }
            find_contacts(&self.bodies, self.broad_phase.pairs(), &mut self.contacts);
            find_particle_contacts(
                &self.bodies,
                &self.particles,
                &self.cloths,
                self.broad_phase.particle_pairs(),
                &mut self.contacts,
            );
            solve_substep(
                &mut self.bodies,
                &mut self.particles,
                &mut self.constraints,
                &mut self.cloths,
                self.grab.as_mut_slice(),
                &mut self.contacts,
                solver_iterations,
                h,
                gravity,
            );
            for cloth in &mut self.cloths {
                cloth.tear(h);
            }
        }
        for body in &mut self.bodies {
            body.force = Vec3::ZERO;
            body.torque = Vec3::ZERO;
        }
        self.tick += 1;
    }
}

#[derive(Debug, Clone, Default)]
pub struct FixedStepper {
    accumulator: f64,
}

impl FixedStepper {
    /// Time past `max_ticks_per_frame` is dropped so a long hitch cannot
    /// snowball into ever longer frames.
    pub fn advance(&mut self, world: &mut World, frame_dt: f32) -> u32 {
        self.advance_with(world, frame_dt, World::step)
    }

    /// `advance` with `tick` run in place of `World::step`, for hosts that
    /// record every tick. `tick` must step the world exactly once.
    pub fn advance_with(
        &mut self,
        world: &mut World,
        frame_dt: f32,
        mut tick: impl FnMut(&mut World),
    ) -> u32 {
        let dt = world.config.timestep as f64;
        let max_ticks = world.config.max_ticks_per_frame;
        self.accumulator += frame_dt as f64;
        let mut ticks = 0;
        while self.accumulator >= dt && ticks < max_ticks {
            tick(world);
            self.accumulator -= dt;
            ticks += 1;
        }
        if self.accumulator >= dt {
            self.accumulator %= dt;
        }
        ticks
    }

    /// Fraction of a tick left in the accumulator, for blending the previous
    /// and current transforms when rendering.
    pub fn alpha(&self, timestep: f32) -> f32 {
        (self.accumulator / timestep as f64) as f32
    }
}
