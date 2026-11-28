mod broad;
mod narrow;

pub(crate) use broad::BroadPhase;
pub(crate) use narrow::{ContactPoint, collide};

use glam::{Mat3, Vec3};

use crate::body::{Collider, RigidBody};

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

impl Aabb {
    pub const EMPTY: Self = Self {
        min: Vec3::INFINITY,
        max: Vec3::NEG_INFINITY,
    };

    pub fn overlaps(&self, other: &Aabb) -> bool {
        self.min.cmple(other.max).all() && other.min.cmple(self.max).all()
    }
}

/// World-space bounds grown by `margin`, or `None` for an unbounded plane.
pub(crate) fn bounds(body: &RigidBody, margin: f32) -> Option<Aabb> {
    let extents = match body.collider {
        Collider::Sphere { radius } => Vec3::splat(radius),
        Collider::Box { half_extents } => Mat3::from_quat(body.orientation).abs() * half_extents,
        Collider::Plane { .. } => return None,
    } + Vec3::splat(margin);
    Some(Aabb {
        min: body.position - extents,
        max: body.position + extents,
    })
}

/// Radius of the sphere around the center that holds the collider.
pub(crate) fn bounding_radius(collider: &Collider) -> f32 {
    match *collider {
        Collider::Sphere { radius } => radius,
        Collider::Box { half_extents } => half_extents.length(),
        Collider::Plane { .. } => 0.0,
    }
}

/// The plane n . x = d in world space.
pub(crate) fn world_plane(body: &RigidBody, normal: Vec3, offset: f32) -> (Vec3, f32) {
    let n = body.orientation * normal;
    (n, offset + n.dot(body.position))
}
