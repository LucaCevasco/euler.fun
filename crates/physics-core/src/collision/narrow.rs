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
        (Box { half_extents: ha }, Box { half_extents: hb }) => box_box(
            (a.position, a.orientation, ha),
            (b.position, b.orientation, hb),
        ),
        (Plane { .. }, Plane { .. }) => None,
    }
}

/// A particle as a sphere of radius `radius` against `body`, with the
/// normal from the particle to the body.
pub(crate) fn collide_particle(position: Vec3, radius: f32, body: &RigidBody) -> Option<Manifold> {
    match body.collider {
        Collider::Sphere { radius: rb } => sphere_sphere(position, radius, body.position, rb),
        Collider::Box { half_extents } => sphere_box(
            position,
            radius,
            body.position,
            body.orientation,
            half_extents,
        ),
        Collider::Plane { normal, offset } => {
            let (n, d) = world_plane(body, normal, offset);
            sphere_plane(position, radius, n, d)
        }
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

/// Center, orientation, and half extents of a box.
type Obb = (Vec3, Quat, Vec3);

/// A face-normal axis beats the axes tested before it only by this relative
/// and absolute margin of depth, so near ties keep picking the same reference
/// face and resting stacks do not flicker between manifolds.
const FACE_TOLERANCE: (f32, f32) = (0.98, 0.0005);
const EDGE_TOLERANCE: (f32, f32) = (0.95, 0.001);

/// Edge pairs closer to parallel than this sine are covered by the face axes.
const MIN_EDGE_CROSS: f32 = 1e-3;

#[derive(Debug, Clone, Copy)]
enum SatAxis {
    FaceA(usize),
    FaceB(usize),
    Edge(usize, usize),
}

fn axes(rotation: Quat) -> [Vec3; 3] {
    [rotation * Vec3::X, rotation * Vec3::Y, rotation * Vec3::Z]
}

fn sign(x: f32) -> f32 {
    if x < 0.0 { -1.0 } else { 1.0 }
}

fn prefer(depth: f32, best: f32, (relative, absolute): (f32, f32)) -> bool {
    depth < relative * best - absolute
}

/// Separating axis test over the 15 axes of Gottschalk et al. 1996. The axis
/// of least overlap picks the contact type. A face axis clips the incident
/// face against the reference face, and an edge pair gives one point.
fn box_box(a: Obb, b: Obb) -> Option<Manifold> {
    let ((pa, qa, ha), (pb, qb, hb)) = (a, b);
    let (ua, ub) = (axes(qa), axes(qb));
    let t = pb - pa;
    let mut abs_r = [[0.0f32; 3]; 3];
    for (i, row) in abs_r.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = ua[i].dot(ub[j]).abs() + 1e-6;
        }
    }

    let mut best = (f32::INFINITY, SatAxis::FaceA(0), Vec3::ZERO);
    for i in 0..3 {
        let distance = t.dot(ua[i]);
        let rb = hb.x * abs_r[i][0] + hb.y * abs_r[i][1] + hb.z * abs_r[i][2];
        let depth = ha[i] + rb - distance.abs();
        if depth < -CONTACT_SLOP {
            return None;
        }
        if depth < best.0 {
            best = (depth, SatAxis::FaceA(i), sign(distance) * ua[i]);
        }
    }
    for j in 0..3 {
        let distance = t.dot(ub[j]);
        let ra = ha.x * abs_r[0][j] + ha.y * abs_r[1][j] + ha.z * abs_r[2][j];
        let depth = hb[j] + ra - distance.abs();
        if depth < -CONTACT_SLOP {
            return None;
        }
        if prefer(depth, best.0, FACE_TOLERANCE) {
            best = (depth, SatAxis::FaceB(j), sign(distance) * ub[j]);
        }
    }
    for i in 0..3 {
        for j in 0..3 {
            let axis = ua[i].cross(ub[j]);
            let length = axis.length();
            if length < MIN_EDGE_CROSS {
                continue;
            }
            let n = axis / length;
            let distance = t.dot(n);
            let ra =
                ha.x * ua[0].dot(n).abs() + ha.y * ua[1].dot(n).abs() + ha.z * ua[2].dot(n).abs();
            let rb =
                hb.x * ub[0].dot(n).abs() + hb.y * ub[1].dot(n).abs() + hb.z * ub[2].dot(n).abs();
            let depth = ra + rb - distance.abs();
            if depth < -CONTACT_SLOP {
                return None;
            }
            if prefer(depth, best.0, EDGE_TOLERANCE) {
                best = (depth, SatAxis::Edge(i, j), sign(distance) * n);
            }
        }
    }

    let (_, axis, n) = best;
    match axis {
        SatAxis::FaceA(i) => face_contact((pa, ua, ha), i, n, (pb, ub, hb)),
        SatAxis::FaceB(j) => face_contact((pb, ub, hb), j, -n, (pa, ua, ha)).map(Manifold::flipped),
        SatAxis::Edge(i, j) => Some(edge_contact((pa, ua, ha), i, (pb, ub, hb), j, n)),
    }
}

/// Center, axes, and half extents of a box.
type Frame = (Vec3, [Vec3; 3], Vec3);

#[derive(Debug, Clone, Copy)]
struct Polygon {
    vertices: [Vec3; 8],
    len: usize,
}

impl Polygon {
    fn push(&mut self, v: Vec3) {
        self.vertices[self.len] = v;
        self.len += 1;
    }

    /// Sutherland-Hodgman against the half-space n . x <= d. Each clip of a
    /// convex polygon adds at most one vertex, so a quad clipped four times
    /// fits in eight.
    fn clip(&self, n: Vec3, d: f32) -> Polygon {
        let mut out = Polygon {
            vertices: [Vec3::ZERO; 8],
            len: 0,
        };
        for k in 0..self.len {
            let (p, q) = (self.vertices[k], self.vertices[(k + 1) % self.len]);
            let (dp, dq) = (n.dot(p) - d, n.dot(q) - d);
            if dp <= 0.0 {
                out.push(p);
            }
            if (dp <= 0.0) != (dq <= 0.0) {
                out.push(p + (q - p) * (dp / (dp - dq)));
            }
        }
        out
    }
}

/// Manifold for reference face `i` of `reference` with outward normal `n`,
/// which points at `incident`. Points on side a lie on the reference face.
fn face_contact(reference: Frame, i: usize, n: Vec3, incident: Frame) -> Option<Manifold> {
    let (rp, ru, rh) = reference;
    let (ip, iu, ih) = incident;
    let j = (0..3)
        .max_by(|&x, &y| iu[x].dot(n).abs().total_cmp(&iu[y].dot(n).abs()))
        .unwrap_or(0);
    let center = ip - sign(iu[j].dot(n)) * ih[j] * iu[j];
    let (e1, e2) = (
        iu[(j + 1) % 3] * ih[(j + 1) % 3],
        iu[(j + 2) % 3] * ih[(j + 2) % 3],
    );
    let mut polygon = Polygon {
        vertices: [Vec3::ZERO; 8],
        len: 0,
    };
    for v in [
        center + e1 + e2,
        center - e1 + e2,
        center - e1 - e2,
        center + e1 - e2,
    ] {
        polygon.push(v);
    }
    for k in [(i + 1) % 3, (i + 2) % 3] {
        let offset = ru[k].dot(rp);
        polygon = polygon.clip(ru[k], offset + rh[k]);
        polygon = polygon.clip(-ru[k], rh[k] - offset);
    }

    let face = n.dot(rp) + rh[i];
    let mut candidates = [(0.0f32, Vec3::ZERO); 8];
    let mut count = 0;
    for &v in &polygon.vertices[..polygon.len] {
        let depth = face - n.dot(v);
        if depth > -CONTACT_SLOP {
            candidates[count] = (depth, v);
            count += 1;
        }
    }
    if count == 0 {
        return None;
    }
    let mut manifold = Manifold::new(n);
    for k in spread_four(&candidates[..count], n) {
        let (depth, v) = candidates[k];
        manifold.push(v + depth * n, v);
    }
    Some(manifold)
}

/// Picks at most four of the candidates: the deepest, the one farthest from
/// it, and the two that span the largest area on either side of that line.
fn spread_four(candidates: &[(f32, Vec3)], n: Vec3) -> impl Iterator<Item = usize> {
    let mut picked = [usize::MAX; 4];
    if candidates.len() <= 4 {
        for (k, slot) in picked.iter_mut().enumerate().take(candidates.len()) {
            *slot = k;
        }
    } else {
        let argmax = |score: &dyn Fn(Vec3) -> f32| {
            (0..candidates.len())
                .max_by(|&x, &y| score(candidates[x].1).total_cmp(&score(candidates[y].1)))
                .unwrap_or(0)
        };
        let deepest = (0..candidates.len())
            .max_by(|&x, &y| candidates[x].0.total_cmp(&candidates[y].0))
            .unwrap_or(0);
        let p0 = candidates[deepest].1;
        let far = argmax(&|v| v.distance_squared(p0));
        let p1 = candidates[far].1;
        let side = |v: Vec3| (v - p0).cross(p1 - p0).dot(n);
        let left = argmax(&side);
        let right = argmax(&|v| -side(v));
        picked = [deepest, far, left, right];
        for k in 1..4 {
            if picked[..k].contains(&picked[k]) {
                picked[k] = usize::MAX;
            }
        }
    }
    picked.into_iter().filter(|&k| k != usize::MAX)
}

/// Closest points between edge `i` of `a` that reaches farthest along `n` and
/// edge `j` of `b` that reaches farthest against it, Ericson 2005, 5.1.9.
fn edge_contact(a: Frame, i: usize, b: Frame, j: usize, n: Vec3) -> Manifold {
    let ((pa, ua, ha), (pb, ub, hb)) = (a, b);
    let mut ea = pa;
    let mut eb = pb;
    for k in 0..3 {
        if k != i {
            ea += sign(n.dot(ua[k])) * ha[k] * ua[k];
        }
        if k != j {
            eb -= sign(n.dot(ub[k])) * hb[k] * ub[k];
        }
    }
    let (d1, d2) = (ua[i], ub[j]);
    let r = ea - eb;
    let (along, c, f) = (d1.dot(d2), d1.dot(r), d2.dot(r));
    let denominator = 1.0 - along * along;
    let s = ((along * f - c) / denominator).clamp(-ha[i], ha[i]);
    let t = (along * s + f).clamp(-hb[j], hb[j]);
    let s = (along * t - c).clamp(-ha[i], ha[i]);
    Manifold::single(n, ea + s * d1, eb + t * d2)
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

    const CUBE: Vec3 = Vec3::splat(0.5);

    #[test]
    fn box_box_stacked_faces_give_four_points() {
        let a = (Vec3::ZERO, Quat::IDENTITY, CUBE);
        let b = (Vec3::new(0.1, 0.99, -0.2), Quat::IDENTITY, CUBE);
        let m = box_box(a, b).unwrap();
        assert_near(m.normal, Vec3::Y);
        assert_eq!(m.points().len(), 4);
        for k in 0..4 {
            assert!((depth(&m, k) - 0.01).abs() < 1e-5);
            assert!((m.points()[k].a.y - 0.5).abs() < 1e-5);
        }
        let flipped = box_box(b, a).unwrap();
        assert_near(flipped.normal, -Vec3::Y);
        assert!((depth(&flipped, 0) - 0.01).abs() < 1e-5);
    }

    #[test]
    fn box_box_rotated_face_clips_to_four_spread_points() {
        let a = (Vec3::ZERO, Quat::IDENTITY, CUBE);
        let b = (
            Vec3::new(0.0, 0.99, 0.0),
            Quat::from_rotation_y(std::f32::consts::FRAC_PI_4),
            CUBE,
        );
        let m = box_box(a, b).unwrap();
        assert_near(m.normal, Vec3::Y);
        assert_eq!(m.points().len(), 4);
        let mut reach = 0.0f32;
        for (k, p) in m.points().iter().enumerate() {
            assert!((depth(&m, k) - 0.01).abs() < 1e-4);
            assert!(p.a.x.abs() <= 0.5 + 1e-5 && p.a.z.abs() <= 0.5 + 1e-5);
            reach = reach.max(p.a.length());
        }
        assert!(reach > 0.5, "points bunched near the center");
    }

    #[test]
    fn box_box_crossed_edges_give_one_point() {
        let diagonal = 0.5 * 2f32.sqrt();
        let a = (
            Vec3::ZERO,
            Quat::from_rotation_z(std::f32::consts::FRAC_PI_4),
            CUBE,
        );
        let b = (
            Vec3::new(0.0, 2.0 * diagonal - 0.01, 0.0),
            Quat::from_rotation_x(std::f32::consts::FRAC_PI_4),
            CUBE,
        );
        let m = box_box(a, b).unwrap();
        assert_eq!(m.points().len(), 1);
        assert_near(m.normal, Vec3::Y);
        assert!((depth(&m, 0) - 0.01).abs() < 1e-4);
        assert!(
            m.points()[0]
                .a
                .abs_diff_eq(Vec3::new(0.0, diagonal, 0.0), 1e-4)
        );
    }

    #[test]
    fn box_box_separated_on_an_edge_axis_is_none() {
        let diagonal = 0.5 * 2f32.sqrt();
        let a = (
            Vec3::ZERO,
            Quat::from_rotation_z(std::f32::consts::FRAC_PI_4),
            CUBE,
        );
        let b = (
            Vec3::new(0.0, 2.0 * diagonal + 0.01, 0.0),
            Quat::from_rotation_x(std::f32::consts::FRAC_PI_4),
            CUBE,
        );
        assert!(box_box(a, b).is_none());
    }

    #[test]
    fn flipped_swaps_sides() {
        let m = sphere_sphere(Vec3::ZERO, 1.0, Vec3::new(1.5, 0.0, 0.0), 1.0).unwrap();
        let f = m.flipped();
        assert_near(f.normal, -Vec3::X);
        assert!((depth(&f, 0) - depth(&m, 0)).abs() < 1e-6);
    }
}
