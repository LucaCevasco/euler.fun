mod constraint;
mod joint;

pub use constraint::{BodyRef, Constraint, ConstraintId};

use crate::body::RigidBody;

/// The position and velocity solves of one substep, Mueller et al. 2020,
/// algorithm 2. Multipliers start from zero in every substep.
pub(crate) fn solve_substep(
    bodies: &mut [RigidBody],
    constraints: &mut [Constraint],
    iterations: u32,
    h: f32,
) {
    for constraint in constraints.iter_mut() {
        constraint.reset_lambda();
    }
    for _ in 0..iterations {
        for constraint in constraints.iter_mut() {
            constraint.solve_position(bodies, h);
        }
    }
}
