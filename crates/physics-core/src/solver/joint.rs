use glam::Vec3;

use crate::body::RigidBody;
use crate::solver::constraint::{BodyRef, BodyView, correct_position};

/// Below this separation the direction between anchors is undefined and the
/// joint already holds.
const MIN_SEPARATION: f32 = 1e-9;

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
