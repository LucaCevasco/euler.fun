use glam::{Mat3, Quat, Vec3};
use physics_core::{Collider, ContactState};

use crate::mesh::LineVertex;

const AABB: [f32; 4] = [0.95, 0.78, 0.25, 0.85];
const CONTACT: [f32; 4] = [1.0, 0.22, 0.32, 1.0];
const NORMAL: [f32; 4] = [0.30, 0.85, 1.0, 1.0];
const CONTACT_SIZE: f32 = 0.06;
const NORMAL_LENGTH: f32 = 0.4;

/// World bounds at a pose, or `None` for an unbounded plane.
pub fn aabb(collider: &Collider, position: Vec3, orientation: Quat) -> Option<(Vec3, Vec3)> {
    let extents = match *collider {
        Collider::Sphere { radius } => Vec3::splat(radius),
        Collider::Box { half_extents } => Mat3::from_quat(orientation).abs() * half_extents,
        Collider::Plane { .. } => return None,
    };
    Some((position - extents, position + extents))
}

pub fn push_aabb(lines: &mut Vec<LineVertex>, (min, max): (Vec3, Vec3)) {
    let corner = |i: usize| {
        Vec3::new(
            if i & 1 == 0 { min.x } else { max.x },
            if i & 2 == 0 { min.y } else { max.y },
            if i & 4 == 0 { min.z } else { max.z },
        )
    };
    for i in 0..8 {
        for bit in [1, 2, 4] {
            if i & bit == 0 {
                lines.push(LineVertex::new(corner(i), AABB));
                lines.push(LineVertex::new(corner(i | bit), AABB));
            }
        }
    }
}

pub fn push_contact(lines: &mut Vec<LineVertex>, contact: &ContactState) {
    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        lines.push(LineVertex::new(
            contact.point - axis * CONTACT_SIZE,
            CONTACT,
        ));
        lines.push(LineVertex::new(
            contact.point + axis * CONTACT_SIZE,
            CONTACT,
        ));
    }
}

pub fn push_normal(lines: &mut Vec<LineVertex>, contact: &ContactState) {
    lines.push(LineVertex::new(contact.point, NORMAL));
    lines.push(LineVertex::new(
        contact.point + contact.normal * NORMAL_LENGTH,
        NORMAL,
    ));
}
