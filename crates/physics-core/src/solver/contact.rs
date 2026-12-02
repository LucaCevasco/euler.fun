use glam::{Quat, Vec3};

use crate::body::{PhysicsMaterial, RigidBody};
use crate::cloth::{Cloth, Coupling, Particle, ParticleId};
use crate::collision::{ContactPoint, ParticlePair, collide, collide_particle};
use crate::solver::constraint::{BodyRef, BodyView, Constraint, correct_position, world_point};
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
    /// Body b takes no correction, as for a one-way cloth.
    one_way: bool,
    pub(crate) lambda_normal: f32,
}

/// One body of a new contact as the narrow phase saw it.
struct Side {
    body: BodyRef,
    position: Vec3,
    orientation: Quat,
    linear_velocity: Vec3,
    angular_velocity: Vec3,
    material: PhysicsMaterial,
}

impl Side {
    fn rigid(bodies: &[RigidBody], i: u32) -> Self {
        let b = &bodies[i as usize];
        Self {
            body: BodyRef::Rigid(BodyId(i)),
            position: b.position,
            orientation: b.orientation,
            linear_velocity: b.linear_velocity,
            angular_velocity: b.angular_velocity,
            material: b.material,
        }
    }

    fn particle(particles: &[Particle], i: u32, material: PhysicsMaterial) -> Self {
        let p = &particles[i as usize];
        Self {
            body: BodyRef::Particle(ParticleId(i)),
            position: p.position,
            orientation: Quat::IDENTITY,
            linear_velocity: p.velocity,
            angular_velocity: Vec3::ZERO,
            material,
        }
    }

    fn point_velocity(&self, r: Vec3) -> Vec3 {
        self.linear_velocity + self.angular_velocity.cross(r)
    }
}

impl Contact {
    /// Unit normal from body a to body b.
    pub fn normal(&self) -> Vec3 {
        self.normal
    }

    /// Midpoint of the two anchors at the bodies' current poses, so a contact
    /// read after a tick sits where the last substep's solve left it.
    pub fn point(&self, bodies: &[RigidBody], particles: &[Particle]) -> Vec3 {
        0.5 * (world_point(bodies, particles, self.a, self.local_a)
            + world_point(bodies, particles, self.b, self.local_b))
    }

    fn new(a: Side, b: Side, point: &ContactPoint, normal: Vec3, one_way: bool) -> Self {
        let (r_a, r_b) = (point.a - a.position, point.b - b.position);
        let velocity = a.point_velocity(r_a) - b.point_velocity(r_b);
        let (ma, mb) = (a.material, b.material);
        Self {
            a: a.body,
            b: b.body,
            local_a: a.orientation.inverse() * r_a,
            local_b: b.orientation.inverse() * r_b,
            normal,
            approach_speed: velocity.dot(normal),
            restitution: 0.5 * (ma.restitution + mb.restitution),
            static_friction: 0.5 * (ma.static_friction + mb.static_friction),
            dynamic_friction: 0.5 * (ma.dynamic_friction + mb.dynamic_friction),
            one_way,
            lambda_normal: 0.0,
        }
    }

    #[inline]
    fn load(&self, bodies: &[RigidBody], particles: &[Particle]) -> (BodyView, BodyView) {
        let b = BodyView::load(bodies, particles, self.b);
        (
            BodyView::load(bodies, particles, self.a),
            if self.one_way { b.immovable() } else { b },
        )
    }

    /// Non-penetration along the normal. Friction lives in the velocity pass.
    pub(crate) fn solve_position(
        &mut self,
        bodies: &mut [RigidBody],
        particles: &mut [Particle],
        h: f32,
    ) {
        let (mut a, mut b) = self.load(bodies, particles);
        let (r_a, r_b) = (a.orientation * self.local_a, b.orientation * self.local_b);
        let depth = ((a.position + r_a) - (b.position + r_b)).dot(self.normal);
        if depth <= 0.0 {
            return;
        }
        correct_position(
            &mut a,
            &mut b,
            r_a,
            r_b,
            self.normal,
            depth,
            0.0,
            &mut self.lambda_normal,
            h,
        );
        a.store(bodies, particles, self.a);
        b.store(bodies, particles, self.b);
    }

    /// Restitution, then friction, after Mueller et al. 2020, section 3.6.
    /// Restitution sets the normal speed to -e v~_n, with e = 0 below 2 |g| h
    /// so resting contacts do not jitter. J is the substep's normal impulse,
    /// lambda_n / h plus the restitution impulse. The contact sticks, losing
    /// all tangential speed, when that takes an impulse of at most mu_s J, and
    /// otherwise slides under mu_d J.
    ///
    /// The paper holds static friction as a positional constraint while
    /// |lambda_t| < mu_s |lambda_n|. That switch flips on solver noise and set
    /// a ten-box tower rocking at 0.14 to 0.44 m/s, against 1e-3 to 6e-3 m/s
    /// here. Its dynamic friction caps the speed change at h mu_d lambda_n / h^2,
    /// an impulse rather than a speed, and leaves out the restitution impulse,
    /// so a cube at mu 0.3 slid 3.7 times too far.
    pub(crate) fn solve_velocity(
        &self,
        bodies: &mut [RigidBody],
        particles: &mut [Particle],
        h: f32,
        gravity: Vec3,
    ) {
        if self.lambda_normal == 0.0 {
            return;
        }
        let (mut a, mut b) = self.load(bodies, particles);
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
            let stick = speed_t / w_t;
            let impulse = if stick <= self.static_friction * normal_impulse {
                stick
            } else {
                self.dynamic_friction * normal_impulse
            };
            a.apply_velocity_impulse(-impulse * t, r_a);
            b.apply_velocity_impulse(impulse * t, r_b);
        }

        a.store(bodies, particles, self.a);
        b.store(bodies, particles, self.b);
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
                    Side::rigid(bodies, i),
                    Side::rigid(bodies, j),
                    point,
                    manifold.normal,
                    false,
                )));
            }
        }
    }
}

/// Appends one contact per particle pair that touches at the current
/// poses, with the particle as body a.
pub(crate) fn find_particle_contacts(
    bodies: &[RigidBody],
    particles: &[Particle],
    cloths: &[Cloth],
    pairs: &[ParticlePair],
    contacts: &mut Vec<Constraint>,
) {
    for pair in pairs {
        let material = cloths[pair.cloth as usize].material();
        let particle = &particles[pair.particle as usize];
        let body = &bodies[pair.body as usize];
        if let Some(manifold) = collide_particle(particle.position, material.thickness, body) {
            contacts.push(Constraint::Contact(Contact::new(
                Side::particle(particles, pair.particle, material.contact_material()),
                Side::rigid(bodies, pair.body),
                &manifold.points()[0],
                manifold.normal,
                material.coupling == Coupling::OneWay,
            )));
        }
    }
}
