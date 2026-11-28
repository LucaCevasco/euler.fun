use glam::Vec3;

use crate::body::RigidBody;
use crate::collision::{ContactPoint, collide};
use crate::solver::constraint::{BodyRef, BodyView, Constraint, correct_position};
use crate::world::BodyId;

/// Slip or velocity change below this has no usable direction.
const MIN_DIRECTION: f32 = 1e-9;

/// One contact point between two bodies, rebuilt every substep. The anchors
/// are the contact points in each body's frame, and the normal points from a
/// to b. Built only by the narrow phase.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Contact {
    a: BodyRef,
    b: BodyRef,
    local_a: Vec3,
    local_b: Vec3,
    normal: Vec3,
    /// Closing speed along the normal before the position solve, the
    /// v~_n that restitution reflects.
    approach_speed: f32,
    restitution: f32,
    static_friction: f32,
    dynamic_friction: f32,
    pub(crate) lambda_normal: f32,
    pub(crate) lambda_tangent: f32,
}

impl Contact {
    fn new(bodies: &[RigidBody], (i, j): (u32, u32), point: &ContactPoint, normal: Vec3) -> Self {
        let (body_a, body_b) = (&bodies[i as usize], &bodies[j as usize]);
        let (r_a, r_b) = (point.a - body_a.position, point.b - body_b.position);
        let velocity = (body_a.linear_velocity + body_a.angular_velocity.cross(r_a))
            - (body_b.linear_velocity + body_b.angular_velocity.cross(r_b));
        let (ma, mb) = (body_a.material, body_b.material);
        Self {
            a: BodyRef::Rigid(BodyId(i)),
            b: BodyRef::Rigid(BodyId(j)),
            local_a: body_a.orientation.inverse() * r_a,
            local_b: body_b.orientation.inverse() * r_b,
            normal,
            approach_speed: velocity.dot(normal),
            restitution: 0.5 * (ma.restitution + mb.restitution),
            static_friction: 0.5 * (ma.static_friction + mb.static_friction),
            dynamic_friction: 0.5 * (ma.dynamic_friction + mb.dynamic_friction),
            lambda_normal: 0.0,
            lambda_tangent: 0.0,
        }
    }

    /// Non-penetration, then static friction as a positional constraint on
    /// the tangential slip since the substep began, applied only while
    /// |lambda_t| < mu_s |lambda_n|, Mueller et al. 2020, section 3.5.
    pub(crate) fn solve_position(&mut self, bodies: &mut [RigidBody], h: f32) {
        let (mut a, mut b) = (
            BodyView::load(bodies, self.a),
            BodyView::load(bodies, self.b),
        );
        let n = self.normal;
        let (r_a, r_b) = (a.orientation * self.local_a, b.orientation * self.local_b);
        let depth = ((a.position + r_a) - (b.position + r_b)).dot(n);
        if depth <= 0.0 {
            return;
        }
        correct_position(
            &mut a,
            &mut b,
            r_a,
            r_b,
            n,
            depth,
            0.0,
            &mut self.lambda_normal,
            h,
        );

        let (r_a, r_b) = (a.orientation * self.local_a, b.orientation * self.local_b);
        let moved_a = a.position + r_a - (a.prev_position + a.prev_orientation * self.local_a);
        let moved_b = b.position + r_b - (b.prev_position + b.prev_orientation * self.local_b);
        let slip = moved_a - moved_b;
        let slip = slip - slip.dot(n) * n;
        let distance = slip.length();
        if distance > MIN_DIRECTION {
            let t = slip / distance;
            let w = a.generalized_inverse_mass(r_a, t) + b.generalized_inverse_mass(r_b, t);
            if w > 0.0
                && (self.lambda_tangent - distance / w).abs()
                    < self.static_friction * self.lambda_normal.abs()
            {
                correct_position(
                    &mut a,
                    &mut b,
                    r_a,
                    r_b,
                    t,
                    distance,
                    0.0,
                    &mut self.lambda_tangent,
                    h,
                );
            }
        }
        a.store(bodies, self.a);
        b.store(bodies, self.b);
    }

    /// Restitution, then dynamic friction, Mueller et al. 2020, section 3.6.
    /// Restitution sets the normal speed to -e v~_n, with e = 0 below 2 |g| h
    /// so resting contacts do not jitter. Friction then removes tangential
    /// speed with an impulse of at most mu_d times the substep's normal
    /// impulse, lambda_n / h plus the restitution impulse. The paper runs
    /// friction first and caps its speed change at h mu_d lambda_n / h^2.
    /// That cap is an impulse, not a speed, and it leaves out the restitution
    /// impulse, so a cube at mu 0.3 slid 3.7 times too far. This order slides
    /// it 0.5 percent too far at 2 substeps.
    pub(crate) fn solve_velocity(&self, bodies: &mut [RigidBody], h: f32, gravity: Vec3) {
        if self.lambda_normal == 0.0 {
            return;
        }
        let (mut a, mut b) = (
            BodyView::load(bodies, self.a),
            BodyView::load(bodies, self.b),
        );
        let n = self.normal;
        let (r_a, r_b) = (a.orientation * self.local_a, b.orientation * self.local_b);
        let e = if self.approach_speed.abs() <= 2.0 * gravity.length() * h {
            0.0
        } else {
            self.restitution
        };
        let target_n = (-e * self.approach_speed).min(0.0);
        let w_n = a.generalized_inverse_mass(r_a, n) + b.generalized_inverse_mass(r_b, n);

        let v_n = (a.point_velocity(r_a) - b.point_velocity(r_b)).dot(n);
        let restitution_impulse = (v_n - target_n) / w_n;
        let p = -n * restitution_impulse;
        a.apply_velocity_impulse(p, r_a);
        b.apply_velocity_impulse(-p, r_b);

        let v = a.point_velocity(r_a) - b.point_velocity(r_b);
        let v_t = v - v.dot(n) * n;
        let speed_t = v_t.length();
        let normal_impulse = -self.lambda_normal / h + restitution_impulse;
        if speed_t > MIN_DIRECTION && normal_impulse > 0.0 {
            let t = v_t / speed_t;
            let w_t = a.generalized_inverse_mass(r_a, t) + b.generalized_inverse_mass(r_b, t);
            let p = -t * (self.dynamic_friction * normal_impulse).min(speed_t / w_t);
            a.apply_velocity_impulse(p, r_a);
            b.apply_velocity_impulse(-p, r_b);
        }

        a.store(bodies, self.a);
        b.store(bodies, self.b);
    }
}

/// Replaces `contacts` with one contact constraint per manifold point of the
/// candidate pairs at the current poses.
pub(crate) fn find_contacts(
    bodies: &[RigidBody],
    pairs: &[(u32, u32)],
    contacts: &mut Vec<Constraint>,
) {
    contacts.clear();
    for &(i, j) in pairs {
        if let Some(manifold) = collide(&bodies[i as usize], &bodies[j as usize]) {
            for point in manifold.points() {
                contacts.push(Constraint::Contact(Contact::new(
                    bodies,
                    (i, j),
                    point,
                    manifold.normal,
                )));
            }
        }
    }
}
