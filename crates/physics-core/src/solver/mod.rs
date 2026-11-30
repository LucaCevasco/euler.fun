mod constraint;
mod contact;
mod joint;

pub use constraint::{BodyRef, Constraint, ConstraintId};
pub use contact::Contact;
pub(crate) use contact::find_contacts;

use glam::Vec3;

use crate::body::RigidBody;

/// The position and velocity solves of one substep, Mueller et al. 2020,
/// algorithm 2. Joints go first in each pass, then the grab, then contacts,
/// each in index order. Multipliers start from zero in every substep.
pub(crate) fn solve_substep(
    bodies: &mut [RigidBody],
    joints: &mut [Constraint],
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
        for constraint in joints
            .iter_mut()
            .chain(grab.iter_mut())
            .chain(contacts.iter_mut())
        {
            constraint.solve_position(bodies, h);
        }
    }
    for constraint in joints.iter().chain(grab.iter()).chain(contacts.iter()) {
        constraint.solve_velocity(bodies, h, gravity);
    }
}
