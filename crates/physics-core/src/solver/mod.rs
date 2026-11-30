mod constraint;
mod contact;
mod joint;

pub use constraint::{BodyRef, Constraint, ConstraintId};
pub use contact::Contact;
pub(crate) use contact::{find_contacts, find_particle_contacts};

use glam::Vec3;

use crate::body::RigidBody;
use crate::cloth::{Cloth, Particle};

/// The position and velocity solves of one substep, Mueller et al. 2020,
/// algorithm 2. Joints go first in each pass, then cloth links, then the
/// grab, then contacts, each in index order. Multipliers start from zero in
/// every substep, and `Cloth::reset_lambdas` zeroes the links' own.
#[allow(clippy::too_many_arguments)]
pub(crate) fn solve_substep(
    bodies: &mut [RigidBody],
    particles: &mut [Particle],
    joints: &mut [Constraint],
    cloths: &mut [Cloth],
    grab: &mut [Constraint],
    contacts: &mut [Constraint],
    iterations: u32,
    h: f32,
    gravity: Vec3,
) {
    for joint in joints.iter_mut().chain(grab.iter_mut()) {
        joint.reset_lambda();
    }
    for _ in 0..iterations {
        for joint in joints.iter_mut() {
            joint.solve_position(bodies, particles, h);
        }
        for link in cloths.iter_mut().flat_map(|c| c.links.iter_mut().flatten()) {
            link.solve_position(bodies, particles, h);
        }
        for constraint in grab.iter_mut().chain(contacts.iter_mut()) {
            constraint.solve_position(bodies, particles, h);
        }
    }
    for constraint in joints.iter().chain(grab.iter()).chain(contacts.iter()) {
        constraint.solve_velocity(bodies, particles, h, gravity);
    }
}
