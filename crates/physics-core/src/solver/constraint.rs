use glam::{Quat, Vec3};

use crate::body::RigidBody;
use crate::solver::contact::Contact;
use crate::solver::joint::solve_point_distance;
use crate::world::BodyId;

/// One side of a constraint. `Static` is the immovable world frame, so a local
/// anchor on it is a world point.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BodyRef {
    Rigid(BodyId),
    Static,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ConstraintId(pub u32);

/// Anchors are in each body's local frame. Compliance is the inverse
/// stiffness in m/N, zero for a rigid link. `lambda` is the Lagrange
/// multiplier of the current substep, so `lambda / h^2` is the constraint
/// force magnitude.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Constraint {
    /// Holds two anchors `rest_length` apart, pulling and pushing.
    Distance {
        a: BodyRef,
        b: BodyRef,
        local_a: Vec3,
        local_b: Vec3,
        rest_length: f32,
        compliance: f32,
        lambda: f32,
    },
    /// Pins two anchors together, a ball joint.
    Attachment {
        a: BodyRef,
        b: BodyRef,
        local_a: Vec3,
        local_b: Vec3,
        compliance: f32,
        lambda: f32,
    },
    /// Non-penetration with friction and restitution, made by the narrow
    /// phase each substep. Its multiplier is the normal one.
    Contact(Contact),
}

impl Constraint {
    pub fn distance(
        a: BodyRef,
        local_a: Vec3,
        b: BodyRef,
        local_b: Vec3,
        rest_length: f32,
        compliance: f32,
    ) -> Self {
        Self::Distance {
            a,
            b,
            local_a,
            local_b,
            rest_length,
            compliance,
            lambda: 0.0,
        }
    }

    pub fn attachment(
        a: BodyRef,
        local_a: Vec3,
        b: BodyRef,
        local_b: Vec3,
        compliance: f32,
    ) -> Self {
        Self::Attachment {
            a,
            b,
            local_a,
            local_b,
            compliance,
            lambda: 0.0,
        }
    }

    pub fn lambda(&self) -> f32 {
        match *self {
            Self::Distance { lambda, .. } | Self::Attachment { lambda, .. } => lambda,
            Self::Contact(contact) => contact.lambda_normal,
        }
    }

    pub(crate) fn reset_lambda(&mut self) {
        match self {
            Self::Distance { lambda, .. } | Self::Attachment { lambda, .. } => *lambda = 0.0,
            Self::Contact(contact) => {
                contact.lambda_normal = 0.0;
                contact.lambda_tangent = 0.0;
            }
        }
    }

    pub(crate) fn solve_position(&mut self, bodies: &mut [RigidBody], h: f32) {
        match self {
            Self::Distance {
                a,
                b,
                local_a,
                local_b,
                rest_length,
                compliance,
                lambda,
            } => solve_point_distance(
                bodies,
                (*a, *local_a),
                (*b, *local_b),
                *rest_length,
                *compliance,
                lambda,
                h,
            ),
            Self::Attachment {
                a,
                b,
                local_a,
                local_b,
                compliance,
                lambda,
            } => solve_point_distance(
                bodies,
                (*a, *local_a),
                (*b, *local_b),
                0.0,
                *compliance,
                lambda,
                h,
            ),
            Self::Contact(contact) => contact.solve_position(bodies, h),
        }
    }

    /// Joints have no velocity pass yet. Joint damping would go here.
    pub(crate) fn solve_velocity(&self, bodies: &mut [RigidBody], h: f32, gravity: Vec3) {
        match self {
            Self::Distance { .. } | Self::Attachment { .. } => {}
            Self::Contact(contact) => contact.solve_velocity(bodies, h, gravity),
        }
    }
}

/// What the solver needs from one side of a constraint, copied out of its
/// owner so that rigid bodies, the static world, and later cloth particles
/// share one solver path.
#[derive(Debug, Clone, Copy)]
pub(crate) struct BodyView {
    pub position: Vec3,
    pub orientation: Quat,
    pub prev_position: Vec3,
    pub prev_orientation: Quat,
    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,
    pub inverse_mass: f32,
    pub inverse_inertia_local: Vec3,
}

impl BodyView {
    const STATIC: Self = Self {
        position: Vec3::ZERO,
        orientation: Quat::IDENTITY,
        prev_position: Vec3::ZERO,
        prev_orientation: Quat::IDENTITY,
        linear_velocity: Vec3::ZERO,
        angular_velocity: Vec3::ZERO,
        inverse_mass: 0.0,
        inverse_inertia_local: Vec3::ZERO,
    };

    pub fn load(bodies: &[RigidBody], body: BodyRef) -> Self {
        match body {
            BodyRef::Static => Self::STATIC,
            BodyRef::Rigid(id) => {
                let b = &bodies[id.0 as usize];
                Self {
                    position: b.position,
                    orientation: b.orientation,
                    prev_position: b.prev_position,
                    prev_orientation: b.prev_orientation,
                    linear_velocity: b.linear_velocity,
                    angular_velocity: b.angular_velocity,
                    inverse_mass: b.inverse_mass,
                    inverse_inertia_local: b.inverse_inertia_local,
                }
            }
        }
    }

    pub fn store(&self, bodies: &mut [RigidBody], body: BodyRef) {
        if let BodyRef::Rigid(id) = body
            && self.is_movable()
        {
            let b = &mut bodies[id.0 as usize];
            b.position = self.position;
            b.orientation = self.orientation;
            b.linear_velocity = self.linear_velocity;
            b.angular_velocity = self.angular_velocity;
        }
    }

    /// Static and kinematic bodies have zero inverse mass and never take
    /// corrections.
    pub fn is_movable(&self) -> bool {
        self.inverse_mass > 0.0
    }

    pub fn inverse_inertia_world(&self, v: Vec3) -> Vec3 {
        let q = self.orientation;
        q * (self.inverse_inertia_local * (q.inverse() * v))
    }

    /// w = 1/m + (r x n)^T I^-1 (r x n), Mueller et al. 2020, eq. 2 and 3.
    pub fn generalized_inverse_mass(&self, r: Vec3, n: Vec3) -> f32 {
        let rn = self.orientation.inverse() * r.cross(n);
        self.inverse_mass + rn.dot(self.inverse_inertia_local * rn)
    }

    pub fn point_velocity(&self, r: Vec3) -> Vec3 {
        self.linear_velocity + self.angular_velocity.cross(r)
    }

    /// Applies positional impulse `p` at offset `r`, Mueller et al. 2020,
    /// eq. 6 and 7. Velocities take the same correction divided by h, which
    /// equals deriving them as (x - x_prev) / h after the solve in exact
    /// arithmetic. Differencing f32 positions instead loses 1.9e-3 m of a 1 s
    /// free fall from 10 m at one substep and 0.59 m at twenty, and makes a
    /// free body under explicit Euler keep its old velocity forever.
    pub fn apply_position_impulse(&mut self, p: Vec3, r: Vec3, inv_h: f32) {
        if !self.is_movable() {
            return;
        }
        let dx = p * self.inverse_mass;
        self.position += dx;
        self.linear_velocity += dx * inv_h;
        let dtheta = self.inverse_inertia_world(r.cross(p));
        let q = self.orientation;
        let spin = Quat::from_xyzw(dtheta.x, dtheta.y, dtheta.z, 0.0) * q;
        self.orientation = (q + spin * 0.5).normalize();
        self.angular_velocity += dtheta * inv_h;
    }

    pub fn apply_velocity_impulse(&mut self, p: Vec3, r: Vec3) {
        if !self.is_movable() {
            return;
        }
        self.linear_velocity += p * self.inverse_mass;
        self.angular_velocity += self.inverse_inertia_world(r.cross(p));
    }
}

/// XPBD update for a violation `c` along unit `n`, which moves `a` along -n
/// and `b` along +n, Mueller et al. 2020, eq. 4 and 5 with
/// alpha~ = compliance / h^2. Returns the multiplier increment.
#[allow(clippy::too_many_arguments)]
pub(crate) fn correct_position(
    a: &mut BodyView,
    b: &mut BodyView,
    r_a: Vec3,
    r_b: Vec3,
    n: Vec3,
    c: f32,
    compliance: f32,
    lambda: &mut f32,
    h: f32,
) -> f32 {
    let alpha = compliance / (h * h);
    let w = a.generalized_inverse_mass(r_a, n) + b.generalized_inverse_mass(r_b, n) + alpha;
    if w <= 0.0 {
        return 0.0;
    }
    let d_lambda = (-c - alpha * *lambda) / w;
    *lambda += d_lambda;
    let p = d_lambda * n;
    let inv_h = 1.0 / h;
    a.apply_position_impulse(p, r_a, inv_h);
    b.apply_position_impulse(-p, r_b, inv_h);
    d_lambda
}
