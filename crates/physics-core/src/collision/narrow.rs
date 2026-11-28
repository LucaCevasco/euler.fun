use glam::{Quat, Vec3};

use crate::body::{Collider, RigidBody};
use crate::collision::world_plane;

/// Points this far apart still become contacts. The solver only corrects a
/// contact once it penetrates, so a near contact costs one depth check but
/// lets a correction elsewhere in the same substep close it.
pub(crate) const CONTACT_SLOP: f32 = 0.005;

/// A contact as the deepest point of each surface in the other body. Depth is
/// (a - b) . normal, positive when the bodies overlap.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct ContactPoint {
    pub a: Vec3,
    pub b: Vec3,
}

/// Up to four contact points that share one unit normal pointing from body a
/// to body b.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Manifold {
    pub normal: Vec3,
    points: [ContactPoint; 4],
    len: usize,
}

impl Manifold {
    fn new(normal: Vec3) -> Self {
        Self {
            normal,
            points: [ContactPoint {
                a: Vec3::ZERO,
                b: Vec3::ZERO,
            }; 4],
            len: 0,
        }
    }

    fn single(normal: Vec3, a: Vec3, b: Vec3) -> Self {
        let mut manifold = Self::new(normal);
        manifold.push(a, b);
        manifold
    }

    fn push(&mut self, a: Vec3, b: Vec3) {
        self.points[self.len] = ContactPoint { a, b };
        self.len += 1;
    }

    pub fn points(&self) -> &[ContactPoint] {
        &self.points[..self.len]
    }

    fn flipped(mut self) -> Self {
        self.normal = -self.normal;
        for p in &mut self.points[..self.len] {
            std::mem::swap(&mut p.a, &mut p.b);
        }
        self
    }
}

pub(crate) fn collide(a: &RigidBody, b: &RigidBody) -> Option<Manifold> {
    use Collider::{Box, Plane, Sphere};
    match (a.collider, b.collider) {
        (Sphere { radius: ra }, Sphere { radius: rb }) => {
            sphere_sphere(a.position, ra, b.position, rb)
        }
        (Sphere { radius }, Plane { normal, offset }) => {
            let (n, d) = world_plane(b, normal, offset);
            sphere_plane(a.position, radius, n, d)
        }
        (Sphere { radius }, Box { half_extents }) => {
            sphere_box(a.position, radius, b.position, b.orientation, half_extents)
        }
        (Box { half_extents }, Plane { normal, offset }) => {
            let (n, d) = world_plane(b, normal, offset);
            box_plane(a.position, a.orientation, half_extents, n, d)
        }
        (Plane { .. }, Sphere { .. })
        | (Box { .. }, Sphere { .. })
        | (Plane { .. }, Box { .. }) => collide(b, a).map(Manifold::flipped),
        (Box { .. }, Box { .. }) => None,
        (Plane { .. }, Plane { .. }) => None,
    }
}

fn sphere_sphere(ca: Vec3, ra: f32, cb: Vec3, rb: f32) -> Option<Manifold> {
    let delta = cb - ca;
    let distance = delta.length();
    if distance > ra + rb + CONTACT_SLOP {
        return None;
    }
    let n = delta.try_normalize().unwrap_or(Vec3::Y);
    Some(Manifold::single(n, ca + ra * n, cb - rb * n))
}

/// Plane n . x = d with the solid side below.
fn sphere_plane(c: Vec3, r: f32, n: Vec3, d: f32) -> Option<Manifold> {
    let distance = n.dot(c) - d;
    if distance > r + CONTACT_SLOP {
        return None;
    }
    Some(Manifold::single(-n, c - r * n, c - distance * n))
}

/// Outside the box the normal runs from the center to the closest box point.
/// Inside it runs out through the face nearest the center.
fn sphere_box(c: Vec3, r: f32, position: Vec3, rotation: Quat, half: Vec3) -> Option<Manifold> {
    let local = rotation.inverse() * (c - position);
    let closest = local.clamp(-half, half);
    let (n_local, surface) = if local != closest {
        let outward = local - closest;
        if outward.length() > r + CONTACT_SLOP {
            return None;
        }
        (-outward.normalize(), closest)
    } else {
        let gap = half - local.abs();
        let k = if gap.x <= gap.y && gap.x <= gap.z {
            0
        } else if gap.y <= gap.z {
            1
        } else {
            2
        };
        let side = if local[k] < 0.0 { -1.0 } else { 1.0 };
        let mut n_local = Vec3::ZERO;
        n_local[k] = -side;
        let mut surface = local;
        surface[k] = side * half[k];
        (n_local, surface)
    };
    let n = rotation * n_local;
    Some(Manifold::single(
        n,
        c + r * n,
        position + rotation * surface,
    ))
}

/// The up to four corners deepest below the plane n . x = d.
fn box_plane(position: Vec3, rotation: Quat, half: Vec3, n: Vec3, d: f32) -> Option<Manifold> {
    let mut corners = [(0.0f32, Vec3::ZERO); 8];
    let mut count = 0;
    for k in 0..8 {
        let sign = Vec3::new(
            if k & 1 == 0 { -1.0 } else { 1.0 },
            if k & 2 == 0 { -1.0 } else { 1.0 },
            if k & 4 == 0 { -1.0 } else { 1.0 },
        );
        let corner = position + rotation * (sign * half);
        let height = n.dot(corner) - d;
        if height <= CONTACT_SLOP {
            corners[count] = (height, corner);
            count += 1;
        }
    }
    if count == 0 {
        return None;
    }
    let corners = &mut corners[..count];
    corners.sort_unstable_by(|x, y| x.0.total_cmp(&y.0));
    let mut manifold = Manifold::new(-n);
    for &(height, corner) in corners.iter().take(4) {
        manifold.push(corner, corner - height * n);
    }
    Some(manifold)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn depth(m: &Manifold, k: usize) -> f32 {
        let p = m.points()[k];
        (p.a - p.b).dot(m.normal)
    }

    fn assert_near(actual: Vec3, expected: Vec3) {
        assert!(actual.abs_diff_eq(expected, 1e-5), "{actual} != {expected}");
    }

    #[test]
    fn sphere_sphere_normal_points_from_a_to_b() {
        let m = sphere_sphere(Vec3::ZERO, 1.0, Vec3::new(1.5, 0.0, 0.0), 1.0).unwrap();
        assert_near(m.normal, Vec3::X);
        assert!((depth(&m, 0) - 0.5).abs() < 1e-6);
        assert_near(m.points()[0].a, Vec3::X);
        assert_near(m.points()[0].b, Vec3::new(0.5, 0.0, 0.0));
        assert!(sphere_sphere(Vec3::ZERO, 1.0, Vec3::new(2.1, 0.0, 0.0), 1.0).is_none());
    }

    #[test]
    fn sphere_plane_depth_is_radius_minus_height() {
        let m = sphere_plane(Vec3::new(3.0, 0.4, -1.0), 0.5, Vec3::Y, 0.0).unwrap();
        assert_near(m.normal, -Vec3::Y);
        assert!((depth(&m, 0) - 0.1).abs() < 1e-6);
        assert_near(m.points()[0].b, Vec3::new(3.0, 0.0, -1.0));
        assert!(sphere_plane(Vec3::new(0.0, 0.6, 0.0), 0.5, Vec3::Y, 0.0).is_none());
    }

    #[test]
    fn sphere_box_outside_edge_and_inside_face() {
        let rotation = Quat::from_rotation_y(0.3);
        let half = Vec3::new(1.0, 0.5, 0.5);
        let edge = rotation * Vec3::new(1.0, 0.5, 0.0);
        let out = rotation * Vec3::new(1.0, 1.0, 0.0).normalize();
        let m = sphere_box(edge + 0.2 * out, 0.3, Vec3::ZERO, rotation, half).unwrap();
        assert_near(m.normal, -out);
        assert!((depth(&m, 0) - 0.1).abs() < 1e-5);
        assert_near(m.points()[0].b, edge);

        let m = sphere_box(
            Vec3::new(0.0, 0.4, 0.0),
            0.2,
            Vec3::ZERO,
            Quat::IDENTITY,
            half,
        )
        .unwrap();
        assert_near(m.normal, -Vec3::Y);
        assert!((depth(&m, 0) - 0.3).abs() < 1e-6);

        assert!(
            sphere_box(
                Vec3::new(0.0, 1.0, 0.0),
                0.4,
                Vec3::ZERO,
                Quat::IDENTITY,
                half
            )
            .is_none()
        );
    }

    #[test]
    fn box_plane_flat_gives_four_corners_and_tilted_gives_one() {
        let half = Vec3::new(0.5, 0.25, 0.5);
        let m = box_plane(Vec3::new(0.0, 0.2, 0.0), Quat::IDENTITY, half, Vec3::Y, 0.0).unwrap();
        assert_eq!(m.points().len(), 4);
        assert_near(m.normal, -Vec3::Y);
        for k in 0..4 {
            assert!((depth(&m, k) - 0.05).abs() < 1e-6);
            assert!(m.points()[k].b.y.abs() < 1e-6);
        }

        let tilt = Quat::from_rotation_z(0.3) * Quat::from_rotation_x(0.2);
        let lowest = (0..8)
            .map(|k| {
                let s = Vec3::new(
                    if k & 1 == 0 { -1.0 } else { 1.0 },
                    if k & 2 == 0 { -1.0 } else { 1.0 },
                    if k & 4 == 0 { -1.0 } else { 1.0 },
                );
                (tilt * (s * half)).y
            })
            .fold(f32::INFINITY, f32::min);
        let center = Vec3::new(0.0, -lowest - 0.01, 0.0);
        let m = box_plane(center, tilt, half, Vec3::Y, 0.0).unwrap();
        assert_eq!(m.points().len(), 1);
        assert!((depth(&m, 0) - 0.01).abs() < 1e-5);

        assert!(box_plane(Vec3::new(0.0, 0.3, 0.0), Quat::IDENTITY, half, Vec3::Y, 0.0).is_none());
    }

    #[test]
    fn flipped_swaps_sides() {
        let m = sphere_sphere(Vec3::ZERO, 1.0, Vec3::new(1.5, 0.0, 0.0), 1.0).unwrap();
        let f = m.flipped();
        assert_near(f.normal, -Vec3::X);
        assert!((depth(&f, 0) - depth(&m, 0)).abs() < 1e-6);
    }
}
