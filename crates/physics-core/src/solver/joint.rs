use glam::Vec3;

use crate::body::RigidBody;
use crate::solver::constraint::{BodyRef, BodyView, Constraint, correct_position};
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
pub(crate) fn solve_point_distance(
    bodies: &mut [RigidBody],
    (a, local_a): (BodyRef, Vec3),
    (b, local_b): (BodyRef, Vec3),
    rest_length: f32,
    compliance: f32,
    lambda: &mut f32,
    h: f32,
) {
    let mut va = BodyView::load(bodies, a);
    let mut vb = BodyView::load(bodies, b);
    let r_a = va.orientation * local_a;
    let r_b = vb.orientation * local_b;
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
    va.store(bodies, a);
    vb.store(bodies, b);
}
