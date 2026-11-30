use glam::{Quat, Vec3};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum BodyType {
    Static,
    #[default]
    Dynamic,
    Kinematic,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub enum Collider {
    Sphere { radius: f32 },
    Box { half_extents: Vec3 },
    Plane { normal: Vec3, offset: f32 },
}

impl Collider {
    fn principal_inertia(&self, mass: f32) -> Vec3 {
        match *self {
            Collider::Sphere { radius } => Vec3::splat(0.4 * mass * radius * radius),
            Collider::Box { half_extents: h } => {
                let sq = h * h;
                Vec3::new(sq.y + sq.z, sq.x + sq.z, sq.x + sq.y) * (mass / 3.0)
            }
            Collider::Plane { .. } => Vec3::ZERO,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, rename_all = "camelCase", deny_unknown_fields)]
pub struct PhysicsMaterial {
    pub restitution: f32,
    pub static_friction: f32,
    pub dynamic_friction: f32,
}

impl Default for PhysicsMaterial {
    fn default() -> Self {
        Self {
            restitution: 0.5,
            static_friction: 0.6,
            dynamic_friction: 0.4,
        }
    }
}

/// Velocities, forces and torques are in world frame. Inertia is diagonal in
/// the body frame, so `inverse_inertia_local` holds its principal entries.
#[derive(Debug, Clone, PartialEq)]
pub struct RigidBody {
    pub position: Vec3,
    pub orientation: Quat,
    pub prev_position: Vec3,
    pub prev_orientation: Quat,
    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,
    pub force: Vec3,
    pub torque: Vec3,
    pub inverse_mass: f32,
    pub inverse_inertia_local: Vec3,
    pub collider: Collider,
    pub material: PhysicsMaterial,
    pub body_type: BodyType,
}

impl RigidBody {
    pub fn mass(&self) -> f32 {
        recip_or_zero(self.inverse_mass)
    }

    pub fn inertia_local(&self) -> Vec3 {
        let inv = self.inverse_inertia_local;
        Vec3::new(
            recip_or_zero(inv.x),
            recip_or_zero(inv.y),
            recip_or_zero(inv.z),
        )
    }

    /// Sets a dynamic body's mass and rebuilds its inertia from the collider,
    /// as the builder does, so the body matches one built at this mass.
    pub fn set_mass(&mut self, mass: f32) {
        if self.body_type == BodyType::Dynamic {
            self.inverse_mass = 1.0 / mass;
            self.inverse_inertia_local = self.collider.principal_inertia(mass).recip();
        }
    }

    /// World-frame angular momentum about the body's center of mass.
    pub fn spin_angular_momentum(&self) -> Vec3 {
        let omega_local = self.orientation.inverse() * self.angular_velocity;
        self.orientation * (self.inertia_local() * omega_local)
    }
}

/// Zero inverse mass means infinite mass, which contributes nothing to energy
/// or momentum sums.
fn recip_or_zero(x: f32) -> f32 {
    if x > 0.0 { 1.0 / x } else { 0.0 }
}

#[derive(Debug, Clone)]
pub struct RigidBodyBuilder {
    collider: Collider,
    mass: f32,
    position: Vec3,
    orientation: Quat,
    linear_velocity: Vec3,
    angular_velocity: Vec3,
    material: PhysicsMaterial,
    body_type: BodyType,
}

impl RigidBodyBuilder {
    fn new(collider: Collider) -> Self {
        Self {
            collider,
            mass: 1.0,
            position: Vec3::ZERO,
            orientation: Quat::IDENTITY,
            linear_velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            material: PhysicsMaterial::default(),
            body_type: BodyType::Dynamic,
        }
    }

    pub fn sphere(radius: f32) -> Self {
        Self::new(Collider::Sphere { radius })
    }

    pub fn cuboid(half_extents: Vec3) -> Self {
        Self::new(Collider::Box { half_extents })
    }

    /// The static half-space below normal . x = offset, in the body frame.
    pub fn plane(normal: Vec3, offset: f32) -> Self {
        Self::new(Collider::Plane {
            normal: normal.normalize(),
            offset,
        })
        .body_type(BodyType::Static)
    }

    pub fn mass(mut self, mass: f32) -> Self {
        self.mass = mass;
        self
    }

    pub fn position(mut self, position: Vec3) -> Self {
        self.position = position;
        self
    }

    pub fn orientation(mut self, orientation: Quat) -> Self {
        self.orientation = orientation;
        self
    }

    pub fn velocity(mut self, velocity: Vec3) -> Self {
        self.linear_velocity = velocity;
        self
    }

    pub fn angular_velocity(mut self, angular_velocity: Vec3) -> Self {
        self.angular_velocity = angular_velocity;
        self
    }

    pub fn restitution(mut self, restitution: f32) -> Self {
        self.material.restitution = restitution;
        self
    }

    pub fn friction(mut self, static_friction: f32, dynamic_friction: f32) -> Self {
        self.material.static_friction = static_friction;
        self.material.dynamic_friction = dynamic_friction;
        self
    }

    pub fn body_type(mut self, body_type: BodyType) -> Self {
        self.body_type = body_type;
        self
    }

    /// A plane has no finite mass or inertia, so it always builds static.
    pub fn build(self) -> RigidBody {
        let body_type = match self.collider {
            Collider::Plane { .. } => BodyType::Static,
            _ => self.body_type,
        };
        let (inverse_mass, inverse_inertia_local) = match body_type {
            BodyType::Dynamic => (
                1.0 / self.mass,
                self.collider.principal_inertia(self.mass).recip(),
            ),
            BodyType::Static | BodyType::Kinematic => (0.0, Vec3::ZERO),
        };
        let (linear_velocity, angular_velocity) = match body_type {
            BodyType::Static => (Vec3::ZERO, Vec3::ZERO),
            BodyType::Dynamic | BodyType::Kinematic => {
                (self.linear_velocity, self.angular_velocity)
            }
        };
        let orientation = self.orientation.normalize();
        RigidBody {
            position: self.position,
            orientation,
            prev_position: self.position,
            prev_orientation: orientation,
            linear_velocity,
            angular_velocity,
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
            inverse_mass,
            inverse_inertia_local,
            collider: self.collider,
            material: self.material,
            body_type,
        }
    }
}
