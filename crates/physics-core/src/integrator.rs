use glam::{Quat, Vec3};

use crate::body::{BodyType, RigidBody};

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Integrator {
    /// Advances position with the velocity from the start of the step.
    ExplicitEuler,
    /// Advances velocity first, then position with the new velocity.
    #[default]
    SemiImplicitEuler,
}

pub(crate) fn integrate(body: &mut RigidBody, integrator: Integrator, gravity: Vec3, dt: f32) {
    let (v, w) = (body.linear_velocity, body.angular_velocity);
    match body.body_type {
        BodyType::Static => {}
        BodyType::Kinematic => integrate_transform(body, v, w, dt),
        BodyType::Dynamic => {
            integrate_velocities(body, gravity, dt);
            match integrator {
                Integrator::ExplicitEuler => integrate_transform(body, v, w, dt),
                Integrator::SemiImplicitEuler => {
                    integrate_transform(body, body.linear_velocity, body.angular_velocity, dt)
                }
            }
        }
    }
}

/// Angular velocity follows Mueller et al. 2020, eq. 8, in the body frame where
/// inertia is diagonal: w += h I^-1 (tau - w x (I w)).
fn integrate_velocities(body: &mut RigidBody, gravity: Vec3, dt: f32) {
    body.linear_velocity += (body.force * body.inverse_mass + gravity) * dt;

    let q = body.orientation;
    let q_inv = q.inverse();
    let omega = q_inv * body.angular_velocity;
    let torque = q_inv * body.torque;
    let inertia = body.inertia_local();
    let gyroscopic = omega.cross(inertia * omega);
    let omega = omega + body.inverse_inertia_local * (torque - gyroscopic) * dt;
    body.angular_velocity = q * omega;
}

fn integrate_transform(body: &mut RigidBody, v: Vec3, w: Vec3, dt: f32) {
    body.position += v * dt;
    let spin = Quat::from_xyzw(w.x, w.y, w.z, 0.0) * body.orientation;
    body.orientation = (body.orientation + spin * (0.5 * dt)).normalize();
}
