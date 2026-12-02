use std::collections::HashSet;
use std::ops::Range;

use glam::Vec3;
use serde::{Deserialize, Serialize};

use crate::body::PhysicsMaterial;
use crate::integrator::Integrator;
use crate::solver::{BodyRef, Constraint};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ParticleId(pub u32);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ClothId(pub u32);

/// A cloth vertex. It has no orientation, so constraints move it but never
/// turn it. Zero inverse mass pins it in place.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Particle {
    pub position: Vec3,
    pub velocity: Vec3,
    pub inverse_mass: f32,
}

/// How a cloth's contacts treat the rigid body they touch.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum Coupling {
    /// The cloth and the body push each other.
    #[default]
    TwoWay,
    /// The body deforms the cloth but feels nothing back.
    OneWay,
}

/// The three kinds of link a cloth grid is woven from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Link {
    /// Each particle to its neighbours along x and z.
    Stretch,
    /// Each cell's two diagonals.
    Shear,
    /// Particles two apart along x and z. A distance link across two cells
    /// stiffens folds without a four-particle angle constraint, at the cost
    /// of also resisting stretch along the axis, as in Mueller's PBD cloth.
    Bending,
}

impl Link {
    pub const ALL: [Link; 3] = [Link::Stretch, Link::Shear, Link::Bending];
}

/// Compliances are per link in m/N, the inverse stiffness. At ten substeps
/// of a 120 Hz tick, one solver pass leaves a link about as soft as a
/// compliance of h^2 times its ends' summed inverse mass, 2.2e-4 m/N for
/// the particles of Gravity Net, so lower compliances look alike.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase", deny_unknown_fields)]
pub struct ClothMaterial {
    pub stretch_compliance: f32,
    pub shear_compliance: f32,
    pub bending_compliance: f32,
    /// Air drag on each particle, the rate in 1/s at which its velocity
    /// decays. Damping the links' stretch rate instead left a sphere
    /// bouncing on the cloth as long as with no damping at all, because
    /// one solver pass leaves stretch that the next substep's projection
    /// turns back into speed.
    pub damping: f32,
    pub friction: f32,
    /// Tension in N past which a link of any kind breaks, or `None` for a
    /// cloth that never tears.
    pub tear_threshold: Option<f32>,
    /// Collision radius of each particle in m. It keeps a body from sinking
    /// between particles, which are points to every other constraint.
    pub thickness: f32,
    pub coupling: Coupling,
}

/// Measured on Gravity Net's 10 kg, 40 by 40 cloth. At this damping the
/// vertical speed of a 1, 4, or 16 kg sphere dropped from 3 m above it
/// stays under 0.05 m/s from 2.6, 6.2, and 18 s on. A sphere may keep
/// rolling in the bowl, since nothing resists rolling.
impl Default for ClothMaterial {
    fn default() -> Self {
        Self {
            stretch_compliance: 0.0,
            shear_compliance: 1e-4,
            bending_compliance: 1e-2,
            damping: 10.0,
            friction: 0.4,
            tear_threshold: None,
            thickness: 0.02,
            coupling: Coupling::TwoWay,
        }
    }
}

impl ClothMaterial {
    pub fn compliance(&self, link: Link) -> f32 {
        match link {
            Link::Stretch => self.stretch_compliance,
            Link::Shear => self.shear_compliance,
            Link::Bending => self.bending_compliance,
        }
    }

    fn compliance_mut(&mut self, link: Link) -> &mut f32 {
        match link {
            Link::Stretch => &mut self.stretch_compliance,
            Link::Shear => &mut self.shear_compliance,
            Link::Bending => &mut self.bending_compliance,
        }
    }

    /// What a particle brings to a contact. Cloth does not bounce on its
    /// own, so any rebound comes from its links.
    pub(crate) fn contact_material(&self) -> PhysicsMaterial {
        PhysicsMaterial {
            restitution: 0.0,
            static_friction: self.friction,
            dynamic_friction: self.friction,
        }
    }
}

/// Pinned particles by grid coordinate, column along x then row along z.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum Pins {
    Corners,
    /// Every `every`-th particle along each edge, counted from the first
    /// corner, and the last one, like the springs round a trampoline.
    Edges {
        every: u32,
    },
    Grid(Vec<[u32; 2]>),
}

/// A flat grid of particles in the horizontal plane, centred on
/// `position`, or a saved cloth resuming from `state`. It is also the
/// scene file's cloth entity.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ClothBuilder {
    /// Particles along x and along z.
    pub resolution: [u32; 2],
    /// Side lengths along x and along z in m.
    pub size: [f32; 2],
    #[serde(default)]
    pub position: Vec3,
    pub pins: Pins,
    /// Total mass in kg, shared equally by the particles.
    #[serde(default = "default_mass")]
    pub mass: f32,
    #[serde(default)]
    pub material: ClothMaterial,
    /// Where a saved cloth resumes, or `None` to start flat and whole.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub state: Option<ClothState>,
}

/// A cloth's particles in row-major order, and its torn links by the
/// row-major indices of their ends, lower first.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClothState {
    pub particles: Vec<ParticleState>,
    pub torn: Vec<[u32; 2]>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ParticleState {
    pub position: Vec3,
    pub velocity: Vec3,
}

fn default_mass() -> f32 {
    1.0
}

impl ClothBuilder {
    pub fn grid(columns: u32, rows: u32) -> Self {
        Self {
            resolution: [columns, rows],
            size: [1.0, 1.0],
            position: Vec3::ZERO,
            pins: Pins::Grid(Vec::new()),
            mass: default_mass(),
            material: ClothMaterial::default(),
            state: None,
        }
    }

    pub fn size(mut self, x: f32, z: f32) -> Self {
        self.size = [x, z];
        self
    }

    pub fn position(mut self, position: Vec3) -> Self {
        self.position = position;
        self
    }

    pub fn mass(mut self, mass: f32) -> Self {
        self.mass = mass;
        self
    }

    pub fn material(mut self, material: ClothMaterial) -> Self {
        self.material = material;
        self
    }

    pub fn pin_corners(mut self) -> Self {
        self.pins = Pins::Corners;
        self
    }

    pub fn pin_edges(mut self, every: u32) -> Self {
        self.pins = Pins::Edges { every };
        self
    }

    pub fn pin(mut self, column: u32, row: u32) -> Self {
        let mut pins = self.pinned();
        pins.push([column, row]);
        self.pins = Pins::Grid(pins);
        self
    }

    fn pinned(&self) -> Vec<[u32; 2]> {
        let [nx, nz] = self.resolution;
        let [x, z] = [nx - 1, nz - 1];
        match &self.pins {
            Pins::Corners => vec![[0, 0], [x, 0], [0, z], [x, z]],
            &Pins::Edges { every } => {
                let along = |n: u32| (0..n).filter(move |&i| i % every == 0 || i == n - 1);
                along(nx)
                    .flat_map(|i| [[i, 0], [i, z]])
                    .chain(along(nz).flat_map(|i| [[0, i], [x, i]]))
                    .collect()
            }
            Pins::Grid(pins) => pins.clone(),
        }
    }

    pub fn particle_mass(&self) -> f32 {
        let [x, z] = self.resolution;
        self.mass / (x * z) as f32
    }

    /// The particles at rest on the flat grid, in row-major order from
    /// `-size / 2` to `size / 2`.
    pub(crate) fn flat_particles(&self) -> Vec<Particle> {
        let [nx, nz] = self.resolution;
        let step = [0, 1].map(|k| self.size[k] / (self.resolution[k] - 1) as f32);
        let corner = self.position - 0.5 * Vec3::new(self.size[0], 0.0, self.size[1]);
        let inverse_mass = 1.0 / self.particle_mass();
        let mut particles: Vec<Particle> = (0..nz)
            .flat_map(|z| (0..nx).map(move |x| (x, z)))
            .map(|(x, z)| Particle {
                position: corner + Vec3::new(x as f32 * step[0], 0.0, z as f32 * step[1]),
                velocity: Vec3::ZERO,
                inverse_mass,
            })
            .collect();
        for [x, z] in self.pinned() {
            particles[(z * nx + x) as usize].inverse_mass = 0.0;
        }
        particles
    }

    /// The particles a new cloth starts from, flat or as saved.
    pub(crate) fn particles(&self) -> Vec<Particle> {
        let mut particles = self.flat_particles();
        for (particle, saved) in particles
            .iter_mut()
            .zip(self.state.iter().flat_map(|s| &s.particles))
        {
            particle.position = saved.position;
            particle.velocity = saved.velocity;
        }
        particles
    }
}

/// A cloth whose particles sit at `particles` in `World::particles`. Its
/// links are distance constraints between particles, solved with the
/// joints by the same solver.
#[derive(Debug, Clone)]
pub struct Cloth {
    /// How the cloth was built, with the material it has now and without
    /// the state it resumed from.
    pub builder: ClothBuilder,
    pub particles: Range<u32>,
    /// Links of each kind, indexed by `Link as usize`. Within a kind no two
    /// consecutive links share a particle, so the solver can overlap them.
    pub links: [Vec<Constraint>; 3],
    /// Two per grid cell, by world particle index. A triangle goes when a
    /// link along one of its edges tears.
    pub triangles: Vec<[u32; 3]>,
    /// The ends of every link broken so far, by world particle index, lower
    /// first. It holds capacity for every link so tearing never allocates.
    pub torn: Vec<[u32; 2]>,
}

impl Cloth {
    /// The cloth `builder` describes, with its first particle at `first`.
    pub(crate) fn new(mut builder: ClothBuilder, first: u32) -> Self {
        let [nx, nz] = builder.resolution;
        let id = |x: u32, z: u32| first + z * nx + x;
        let mut links: [Vec<Constraint>; 3] = Default::default();
        let mut link = |kind: Link, a: u32, b: u32, positions: &[Vec3]| {
            let rest = positions[(a - first) as usize].distance(positions[(b - first) as usize]);
            links[kind as usize].push(Constraint::distance(
                BodyRef::Particle(ParticleId(a)),
                Vec3::ZERO,
                BodyRef::Particle(ParticleId(b)),
                Vec3::ZERO,
                rest,
                builder.material.compliance(kind),
            ));
        };
        let positions: Vec<Vec3> = builder
            .flat_particles()
            .iter()
            .map(|p| p.position)
            .collect();
        // Each kind is laid out in passes whose links share no particle, so
        // consecutive solves do not wait on each other's writes.
        for (kind, span, phases) in [(Link::Stretch, 1, 2), (Link::Bending, 2, 4)] {
            for phase in 0..phases {
                for z in 0..nz {
                    for x in (phase..nx.saturating_sub(span)).step_by(phases as usize) {
                        link(kind, id(x, z), id(x + span, z), &positions);
                    }
                }
                for x in 0..nx {
                    for z in (phase..nz.saturating_sub(span)).step_by(phases as usize) {
                        link(kind, id(x, z), id(x, z + span), &positions);
                    }
                }
            }
        }
        for phase in 0..2 {
            for z in 0..nz - 1 {
                for x in (phase..nx - 1).step_by(2) {
                    link(Link::Shear, id(x, z), id(x + 1, z + 1), &positions);
                    link(Link::Shear, id(x + 1, z), id(x, z + 1), &positions);
                }
            }
        }
        let mut triangles = (0..nz - 1)
            .flat_map(|z| (0..nx - 1).map(move |x| (x, z)))
            .flat_map(|(x, z)| {
                let (a, b, c, d) = (id(x, z), id(x + 1, z), id(x, z + 1), id(x + 1, z + 1));
                [[a, c, d], [a, d, b]]
            })
            .collect();
        let mut torn = Vec::with_capacity(links.iter().map(Vec::len).sum());
        if let Some(state) = builder.state.take() {
            torn.extend(state.torn.iter().map(|&[a, b]| [first + a, first + b]));
            let gone: HashSet<[u32; 2]> = torn.iter().copied().collect();
            for links in &mut links {
                links.retain(|link| !gone.contains(&particle_ends(link)));
            }
            drop_triangles(&mut triangles, &torn);
        }
        Self {
            builder,
            particles: first..first + nx * nz,
            links,
            triangles,
            torn,
        }
    }

    pub fn material(&self) -> &ClothMaterial {
        &self.builder.material
    }

    pub fn set_compliance(&mut self, kind: Link, value: f32) {
        *self.builder.material.compliance_mut(kind) = value;
        for link in &mut self.links[kind as usize] {
            if let Constraint::Distance { compliance, .. } = link {
                *compliance = value;
            }
        }
    }

    pub fn set_tear_threshold(&mut self, threshold: Option<f32>) {
        self.builder.material.tear_threshold = threshold;
    }

    pub fn set_coupling(&mut self, coupling: Coupling) {
        self.builder.material.coupling = coupling;
    }

    pub(crate) fn integrate(
        &self,
        particles: &mut [Particle],
        integrator: Integrator,
        gravity: Vec3,
        h: f32,
    ) {
        let keep = 1.0 / (1.0 + self.builder.material.damping * h);
        for particle in &mut particles[self.particles.start as usize..self.particles.end as usize] {
            if particle.inverse_mass == 0.0 {
                continue;
            }
            let v = particle.velocity;
            particle.velocity = (v + gravity * h) * keep;
            particle.position += match integrator {
                Integrator::ExplicitEuler => v,
                Integrator::SemiImplicitEuler => particle.velocity,
            } * h;
        }
    }

    pub(crate) fn reset_lambdas(&mut self) {
        self.links
            .iter_mut()
            .flatten()
            .for_each(Constraint::reset_lambda);
    }

    /// Drops every link whose tension in the substep just solved,
    /// -lambda / h^2, passed the tear threshold, with the triangles along
    /// it. A torn stretch link also takes the bending links across it,
    /// which are soft enough to stretch far without tearing and would
    /// otherwise keep the cloth whole: Gravity Net torn at its corners
    /// still hung from them at 160 N.
    pub(crate) fn tear(&mut self, h: f32) {
        let Self {
            builder,
            links,
            triangles,
            torn,
            ..
        } = self;
        let Some(threshold) = builder.material.tear_threshold else {
            return;
        };
        let limit = -threshold * h * h;
        let start = torn.len();
        let mut stretched = start;
        for (kind, links) in Link::ALL.into_iter().zip(links.iter_mut()) {
            links.retain(|link| {
                let ends = particle_ends(link);
                let across = kind == Link::Bending
                    && torn[start..stretched].iter().any(|&t| bridges(ends, t));
                let keep = link.lambda() >= limit && !across;
                if !keep {
                    torn.push(ends);
                }
                keep
            });
            if kind == Link::Stretch {
                stretched = torn.len();
            }
        }
        if torn.len() > start {
            drop_triangles(triangles, &torn[start..]);
        }
    }

    /// The force the pinned particles exert on the rest of the cloth
    /// through its links in the last substep of length `h`.
    pub fn pin_force(&self, particles: &[Particle], h: f32) -> Vec3 {
        let mut force = Vec3::ZERO;
        for link in self.links.iter().flatten() {
            let [a, b] = particle_ends(link).map(|i| &particles[i as usize]);
            let pull = link.lambda() * (a.position - b.position).normalize_or_zero() / (h * h);
            match (a.inverse_mass == 0.0, b.inverse_mass == 0.0) {
                (false, true) => force += pull,
                (true, false) => force -= pull,
                _ => {}
            }
        }
        force
    }

    /// The least upward force any one pin exerts on the cloth through its
    /// links in the last substep, or `None` for a cloth without pins. A pin
    /// the cloth tore away from reads zero, and one whose links push it
    /// down, as while a freshly hung cloth first drops, reads below zero.
    pub fn weakest_pin(&self, particles: &[Particle], h: f32) -> Option<f32> {
        let first = self.particles.start;
        let mut lift = vec![0.0; self.particles.len()];
        for link in self.links.iter().flatten() {
            let [a, b] = particle_ends(link);
            let [pa, pb] = [a, b].map(|i| &particles[i as usize]);
            let pull = link.lambda() * (pa.position - pb.position).normalize_or_zero().y / (h * h);
            match (pa.inverse_mass == 0.0, pb.inverse_mass == 0.0) {
                (false, true) => lift[(b - first) as usize] += pull,
                (true, false) => lift[(a - first) as usize] -= pull,
                _ => {}
            }
        }
        particles[self.particles.start as usize..self.particles.end as usize]
            .iter()
            .zip(lift)
            .filter(|(p, _)| p.inverse_mass == 0.0)
            .map(|(_, lift)| lift)
            .reduce(f32::min)
    }
}

/// Drops the triangles that have a link of `torn` along an edge.
fn drop_triangles(triangles: &mut Vec<[u32; 3]>, torn: &[[u32; 2]]) {
    triangles.retain(|t| !torn.iter().any(|&[a, b]| t.contains(&a) && t.contains(&b)));
}

/// Whether bending link `[p, q]` spans stretch link `[a, b]`. Both run
/// from the lower index, and a bending link is two stretch links long in
/// the same direction.
fn bridges([p, q]: [u32; 2], [a, b]: [u32; 2]) -> bool {
    let step = b - a;
    (p.wrapping_add(step) == a && q == b) || (p == a && q == b + step)
}

fn particle_ends(link: &Constraint) -> [u32; 2] {
    match *link {
        Constraint::Distance {
            a: BodyRef::Particle(a),
            b: BodyRef::Particle(b),
            ..
        } => [a.0, b.0],
        _ => unreachable!("cloth links join two particles"),
    }
}
