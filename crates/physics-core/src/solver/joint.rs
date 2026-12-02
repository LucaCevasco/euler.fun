use glam::Vec3;

use crate::body::RigidBody;
use crate::cloth::{Particle, ParticleId};
use crate::solver::constraint::{BodyRef, BodyView, Constraint, correct_position, multiplier_step};
use crate::world::BodyId;

/// Below this separation the direction between anchors is undefined and the
/// joint already holds.
const MIN_SEPARATION: f32 = 1e-9;

impl Constraint {
    /// A distance joint of stiffness `stiffness` in N/m. XPBD compliance is
    /// the inverse stiffness, so a spring needs no solver path of its own.
    pub fn spring(
        a: BodyRef,
        local_a: Vec3,
        b: BodyRef,
        local_b: Vec3,
        rest_length: f32,
        stiffness: f32,
    ) -> Self {
        Self::distance(a, local_a, b, local_b, rest_length, 1.0 / stiffness)
    }

    /// Holds `local_point` of `body` at the world point `target`, as
    /// `World::grab` does for the cursor.
    pub fn grab(body: BodyId, local_point: Vec3, target: Vec3, compliance: f32) -> Self {
        Self::attachment(
            BodyRef::Rigid(body),
            local_point,
            BodyRef::Static,
            target,
            compliance,
        )
    }
}

/// C = |p_a - p_b| - rest_length along n = (p_a - p_b) / |p_a - p_b|, which
/// covers both the distance joint and the attachment at rest length zero.
#[allow(clippy::too_many_arguments)]
pub(crate) fn solve_point_distance(
    bodies: &mut [RigidBody],
    particles: &mut [Particle],
    (a, local_a): (BodyRef, Vec3),
    (b, local_b): (BodyRef, Vec3),
    rest_length: f32,
    compliance: f32,
    lambda: &mut f32,
    h: f32,
) {
    if let (BodyRef::Particle(a), BodyRef::Particle(b)) = (a, b) {
        return solve_particle_distance(particles, [a, b], rest_length, compliance, lambda, h);
    }
    let mut va = BodyView::load(bodies, particles, a);
    let mut vb = BodyView::load(bodies, particles, b);
    let r_a = va.offset(local_a);
    let r_b = vb.offset(local_b);
    let delta = (va.position + r_a) - (vb.position + r_b);
    let length = delta.length();
    if length < MIN_SEPARATION {
        return;
    }
    correct_position(
        &mut va,
        &mut vb,
        r_a,
        r_b,
        delta / length,
        length - rest_length,
        compliance,
        lambda,
        h,
    );
    va.store(bodies, particles, a);
    vb.store(bodies, particles, b);
}

/// `solve_point_distance` between two particles, the bulk of a cloth. It
/// applies the same XPBD update, but a particle has no orientation or
/// anchor offset, so it reads the two particles in place instead of through
/// `BodyView` copies, which made an 80 by 80 cloth tick 5.25 ms instead of
/// 2.44 ms.
#[inline]
fn solve_particle_distance(
    particles: &mut [Particle],
    [a, b]: [ParticleId; 2],
    rest_length: f32,
    compliance: f32,
    lambda: &mut f32,
    h: f32,
) {
    let (pa, pb) = (particles[a.0 as usize], particles[b.0 as usize]);
    let delta = pa.position - pb.position;
    let length = delta.length();
    if length < MIN_SEPARATION {
        return;
    }
    let w = pa.inverse_mass + pb.inverse_mass;
    let d_lambda = multiplier_step(length - rest_length, w, compliance, lambda, h);
    let p = d_lambda * (delta / length);
    let inv_h = 1.0 / h;
    for (id, sign, particle) in [(a, 1.0, pa), (b, -1.0, pb)] {
        if particle.inverse_mass > 0.0 {
            let dx = sign * p * particle.inverse_mass;
            let moved = &mut particles[id.0 as usize];
            moved.position += dx;
            moved.velocity += dx * inv_h;
        }
    }
}
