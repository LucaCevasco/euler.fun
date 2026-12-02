use std::fmt;

use glam::{Quat, Vec3};
use serde::{Deserialize, Serialize};

use crate::body::{BodyType, Collider, PhysicsMaterial, RigidBodyBuilder};
use crate::cloth::{ClothBuilder, ClothState, ParticleState, Pins};
use crate::integrator::Integrator;
use crate::solver::{BodyRef, Constraint};
use crate::world::{World, WorldConfig};

pub const SCENE_VERSION: u32 = 1;

/// Renormalizing a unit quaternion or normal moves its last bit for about a
/// third of inputs, so values already this close to unit length load as
/// stored and a saved pose reloads bit for bit. Normalized f32 values sit
/// within 3.5 epsilon of unit length.
const UNIT_TOLERANCE: f32 = 8.0 * f32::EPSILON;

/// A world as a JSON scene file, after spec section 12.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct Scene {
    pub version: u32,
    pub name: String,
    pub world: SceneWorld,
    pub entities: Vec<Entity>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct SceneWorld {
    pub gravity: Vec3,
    /// Stored instead of a timestep because the f32 nearest a decimal such
    /// as 0.008333333 is not the f32 of 1.0 / 120.0.
    pub tick_rate_hz: u32,
    pub substeps: u32,
    pub solver_iterations: u32,
    #[serde(default)]
    pub integrator: Integrator,
}

/// Joint ends name a rigid body by its index in `entities`, or the static
/// world frame by null, where the anchor is a world point. A cloth is its
/// flat starting grid, with its particles and torn links once it has moved
/// or torn.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(
    tag = "type",
    rename_all = "camelCase",
    rename_all_fields = "camelCase",
    deny_unknown_fields
)]
pub enum Entity {
    RigidBody(Body),
    Cloth(ClothBuilder),
    Distance {
        a: Option<u32>,
        b: Option<u32>,
        anchor_a: Vec3,
        anchor_b: Vec3,
        rest_length: f32,
        compliance: f32,
    },
    Attachment {
        a: Option<u32>,
        b: Option<u32>,
        anchor_a: Vec3,
        anchor_b: Vec3,
        compliance: f32,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum Shape {
    Sphere,
    Box,
    Plane,
}

/// The size fields that `shape` needs are optional here so a missing one is
/// reported by its own name when the scene is built.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct Body {
    pub shape: Shape,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub radius: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub half_extents: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub normal: Option<Vec3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub offset: Option<f32>,
    /// Ignored for static and kinematic bodies. A dynamic body without it
    /// weighs 1 kg, as with `RigidBodyBuilder`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass: Option<f32>,
    #[serde(default)]
    pub position: Vec3,
    #[serde(default)]
    pub orientation: Quat,
    #[serde(default)]
    pub velocity: Vec3,
    #[serde(default)]
    pub angular_velocity: Vec3,
    #[serde(default)]
    pub material: PhysicsMaterial,
    #[serde(default)]
    pub body_type: BodyType,
}

/// A scene field that failed to parse or validate, as a path such as
/// `entities[3].radius`, with what is wrong with it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SceneError {
    pub field: String,
    pub message: String,
}

impl SceneError {
    fn new(field: impl Into<String>, message: impl Into<String>) -> Self {
        Self {
            field: field.into(),
            message: message.into(),
        }
    }
}

impl fmt::Display for SceneError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.field.is_empty() {
            f.write_str(&self.message)
        } else {
            write!(f, "{}: {}", self.field, self.message)
        }
    }
}

impl std::error::Error for SceneError {}

impl Scene {
    pub fn from_json(text: &str) -> Result<Self, SceneError> {
        serde_json::from_str(text).map_err(|error| locate(text, error))
    }

    /// Pretty JSON with one entity per line, so a large scene stays
    /// diffable and a small one readable.
    pub fn to_json(&self) -> String {
        let mut out = format!(
            "{{\n  \"version\": {},\n  \"name\": {},\n  \"world\": {},\n  \"entities\": [",
            self.version,
            compact(&self.name),
            compact(&self.world)
        );
        for (i, entity) in self.entities.iter().enumerate() {
            out += if i == 0 { "\n    " } else { ",\n    " };
            out += &compact(entity);
        }
        out += "\n  ]\n}\n";
        out
    }

    /// The bodies, cloths, and joints of `world` at their current state,
    /// with each cloth's current material. A cloth still flat, at rest, and
    /// whole is saved as its grid alone, which keeps preset files small.
    /// The grab, the tick count, the contacts of the last substep, and
    /// joints that hold a particle are left out.
    pub fn from_world(name: &str, world: &World) -> Self {
        let config = world.config;
        let bodies = world.bodies.iter().map(|b| {
            let mut body = Body {
                shape: Shape::Sphere,
                radius: None,
                half_extents: None,
                normal: None,
                offset: None,
                mass: (b.body_type == BodyType::Dynamic).then(|| b.mass()),
                position: b.position,
                orientation: b.orientation,
                velocity: b.linear_velocity,
                angular_velocity: b.angular_velocity,
                material: b.material,
                body_type: b.body_type,
            };
            match b.collider {
                Collider::Sphere { radius } => body.radius = Some(radius),
                Collider::Box { half_extents } => {
                    body.shape = Shape::Box;
                    body.half_extents = Some(half_extents);
                }
                Collider::Plane { normal, offset } => {
                    body.shape = Shape::Plane;
                    body.normal = Some(normal);
                    body.offset = Some(offset);
                }
            }
            Entity::RigidBody(body)
        });
        let cloths = world.cloths.iter().map(|cloth| {
            let mut builder = cloth.builder.clone();
            let first = cloth.particles.start;
            let particles = &world.particles[first as usize..cloth.particles.end as usize];
            let bits = |v: Vec3| v.to_array().map(f32::to_bits);
            let fresh = cloth.torn.is_empty()
                && particles
                    .iter()
                    .zip(builder.flat_particles())
                    .all(|(p, flat)| {
                        bits(p.position) == bits(flat.position)
                            && bits(p.velocity) == bits(Vec3::ZERO)
                    });
            builder.state = (!fresh).then(|| ClothState {
                particles: particles
                    .iter()
                    .map(|p| ParticleState {
                        position: p.position,
                        velocity: p.velocity,
                    })
                    .collect(),
                torn: cloth
                    .torn
                    .iter()
                    .map(|&[a, b]| [a - first, b - first])
                    .collect(),
            });
            Entity::Cloth(builder)
        });
        let index = |body: BodyRef| match body {
            BodyRef::Rigid(id) => Some(Some(id.0)),
            BodyRef::Static => Some(None),
            BodyRef::Particle(_) => None,
        };
        let joints = world.constraints.iter().filter_map(|c| match *c {
            Constraint::Distance {
                a,
                b,
                local_a,
                local_b,
                rest_length,
                compliance,
                ..
            } => Some(Entity::Distance {
                a: index(a)?,
                b: index(b)?,
                anchor_a: local_a,
                anchor_b: local_b,
                rest_length,
                compliance,
            }),
            Constraint::Attachment {
                a,
                b,
                local_a,
                local_b,
                compliance,
                ..
            } => Some(Entity::Attachment {
                a: index(a)?,
                b: index(b)?,
                anchor_a: local_a,
                anchor_b: local_b,
                compliance,
            }),
            Constraint::Contact(_) => None,
        });
        Self {
            version: SCENE_VERSION,
            name: name.to_owned(),
            world: SceneWorld {
                gravity: config.gravity,
                tick_rate_hz: (1.0 / config.timestep).round() as u32,
                substeps: config.substeps,
                solver_iterations: config.solver_iterations,
                integrator: config.integrator,
            },
            entities: bodies.chain(cloths).chain(joints).collect(),
        }
    }

    /// Validates every field and builds the world. Bodies spawn in entity
    /// order, then cloths, then joints are added in entity order.
    pub fn build(&self) -> Result<World, SceneError> {
        if self.version != SCENE_VERSION {
            return Err(SceneError::new(
                "version",
                format!("expected {SCENE_VERSION}, got {}", self.version),
            ));
        }
        let mut world = World::new(self.world.config()?);
        let mut ids = vec![None; self.entities.len()];
        for (i, entity) in self.entities.iter().enumerate() {
            if let Entity::RigidBody(body) = entity {
                ids[i] = Some(world.spawn(body.build(&format!("entities[{i}]"))?));
            }
        }
        for (i, entity) in self.entities.iter().enumerate() {
            if let Entity::Cloth(cloth) = entity {
                validate_cloth(&format!("entities[{i}]"), cloth)?;
                world.spawn_cloth(cloth.clone());
            }
        }
        for (i, entity) in self.entities.iter().enumerate() {
            let at = format!("entities[{i}]");
            let end = |field: &str, index: Option<u32>| match index {
                None => Ok(BodyRef::Static),
                Some(k) => ids
                    .get(k as usize)
                    .copied()
                    .flatten()
                    .map(BodyRef::Rigid)
                    .ok_or_else(|| {
                        SceneError::new(
                            format!("{at}.{field}"),
                            format!("entity {k} is not a rigid body"),
                        )
                    }),
            };
            let joint = match *entity {
                Entity::RigidBody(_) | Entity::Cloth(_) => continue,
                Entity::Distance {
                    a,
                    b,
                    anchor_a,
                    anchor_b,
                    rest_length,
                    compliance,
                } => {
                    finite(&at, "anchorA", anchor_a.to_array())?;
                    finite(&at, "anchorB", anchor_b.to_array())?;
                    at_least_zero(&at, "restLength", rest_length)?;
                    at_least_zero(&at, "compliance", compliance)?;
                    Constraint::distance(
                        end("a", a)?,
                        anchor_a,
                        end("b", b)?,
                        anchor_b,
                        rest_length,
                        compliance,
                    )
                }
                Entity::Attachment {
                    a,
                    b,
                    anchor_a,
                    anchor_b,
                    compliance,
                } => {
                    finite(&at, "anchorA", anchor_a.to_array())?;
                    finite(&at, "anchorB", anchor_b.to_array())?;
                    at_least_zero(&at, "compliance", compliance)?;
                    Constraint::attachment(
                        end("a", a)?,
                        anchor_a,
                        end("b", b)?,
                        anchor_b,
                        compliance,
                    )
                }
            };
            world.add_constraint(joint);
        }
        Ok(world)
    }
}

fn validate_cloth(at: &str, cloth: &ClothBuilder) -> Result<(), SceneError> {
    let [nx, nz] = cloth.resolution;
    if nx < 2 || nz < 2 {
        return Err(SceneError::new(
            format!("{at}.resolution"),
            "needs at least 2 particles each way",
        ));
    }
    positive(at, "size", &cloth.size)?;
    finite(at, "position", cloth.position.to_array())?;
    positive(at, "mass", &[cloth.mass])?;
    if let Pins::Grid(pins) = &cloth.pins
        && let Some(k) = pins.iter().position(|&[x, z]| x >= nx || z >= nz)
    {
        return Err(SceneError::new(
            format!("{at}.pins[{k}]"),
            format!("outside the {nx} by {nz} grid"),
        ));
    }
    if cloth.pins == (Pins::Edges { every: 0 }) {
        return Err(SceneError::new(
            format!("{at}.pins.every"),
            "must be at least 1",
        ));
    }
    let m = &cloth.material;
    for (name, value) in [
        ("stretchCompliance", m.stretch_compliance),
        ("shearCompliance", m.shear_compliance),
        ("bendingCompliance", m.bending_compliance),
        ("damping", m.damping),
        ("friction", m.friction),
    ] {
        at_least_zero(at, &format!("material.{name}"), value)?;
    }
    positive(at, "material.thickness", &[m.thickness])?;
    if let Some(threshold) = m.tear_threshold {
        positive(at, "material.tearThreshold", &[threshold])?;
    }
    let Some(state) = &cloth.state else {
        return Ok(());
    };
    if state.particles.len() != (nx * nz) as usize {
        return Err(SceneError::new(
            format!("{at}.state.particles"),
            format!("needs {} particles, got {}", nx * nz, state.particles.len()),
        ));
    }
    for (k, p) in state.particles.iter().enumerate() {
        finite(
            at,
            &format!("state.particles[{k}].position"),
            p.position.to_array(),
        )?;
        finite(
            at,
            &format!("state.particles[{k}].velocity"),
            p.velocity.to_array(),
        )?;
    }
    let link = |a: u32, b: u32| {
        a < b && b < nx * nz && {
            let step = [(b % nx) as i64 - (a % nx) as i64, (b / nx - a / nx) as i64];
            matches!(step, [1 | 2, 0] | [0, 1 | 2] | [1 | -1, 1])
        }
    };
    if let Some(k) = state.torn.iter().position(|&[a, b]| !link(a, b)) {
        return Err(SceneError::new(
            format!("{at}.state.torn[{k}]"),
            "not a link of the grid",
        ));
    }
    Ok(())
}

impl SceneWorld {
    fn config(&self) -> Result<WorldConfig, SceneError> {
        finite("world", "gravity", self.gravity.to_array())?;
        for (field, value) in [
            ("tickRateHz", self.tick_rate_hz),
            ("substeps", self.substeps),
            ("solverIterations", self.solver_iterations),
        ] {
            if value == 0 {
                return Err(SceneError::new(
                    format!("world.{field}"),
                    "must be at least 1",
                ));
            }
        }
        Ok(WorldConfig {
            gravity: self.gravity,
            timestep: 1.0 / self.tick_rate_hz as f32,
            substeps: self.substeps,
            solver_iterations: self.solver_iterations,
            integrator: self.integrator,
            ..WorldConfig::default()
        })
    }
}

impl Body {
    fn build(&self, at: &str) -> Result<crate::RigidBody, SceneError> {
        let field = |name: &str| format!("{at}.{name}");
        let missing = |name: &str| {
            SceneError::new(
                field(name),
                format!("missing, a {} needs it", self.shape.name()),
            )
        };
        let (builder, used): (_, &[&str]) = match self.shape {
            Shape::Sphere => {
                let radius = self.radius.ok_or_else(|| missing("radius"))?;
                positive(at, "radius", &[radius])?;
                (RigidBodyBuilder::sphere(radius), &["radius"])
            }
            Shape::Box => {
                let half_extents = self.half_extents.ok_or_else(|| missing("halfExtents"))?;
                positive(at, "halfExtents", &half_extents.to_array())?;
                (RigidBodyBuilder::cuboid(half_extents), &["halfExtents"])
            }
            Shape::Plane => {
                let normal = self.normal.ok_or_else(|| missing("normal"))?;
                nonzero(at, "normal", normal.to_array())?;
                let offset = self.offset.unwrap_or(0.0);
                finite(at, "offset", [offset])?;
                (
                    RigidBodyBuilder::plane(normal, offset),
                    &["normal", "offset"],
                )
            }
        };
        for (name, present) in [
            ("radius", self.radius.is_some()),
            ("halfExtents", self.half_extents.is_some()),
            ("normal", self.normal.is_some()),
            ("offset", self.offset.is_some()),
        ] {
            if present && !used.contains(&name) {
                return Err(SceneError::new(
                    field(name),
                    format!("a {} has no {name}", self.shape.name()),
                ));
            }
        }
        if let Some(mass) = self.mass {
            positive(at, "mass", &[mass])?;
        }
        finite(at, "position", self.position.to_array())?;
        nonzero(at, "orientation", self.orientation.to_array())?;
        finite(at, "velocity", self.velocity.to_array())?;
        finite(at, "angularVelocity", self.angular_velocity.to_array())?;
        let m = self.material;
        for (name, value) in [
            ("restitution", m.restitution),
            ("staticFriction", m.static_friction),
            ("dynamicFriction", m.dynamic_friction),
        ] {
            at_least_zero(at, &format!("material.{name}"), value)?;
        }

        let mut body = builder
            .mass(self.mass.unwrap_or(1.0))
            .position(self.position)
            .velocity(self.velocity)
            .angular_velocity(self.angular_velocity)
            .restitution(m.restitution)
            .friction(m.static_friction, m.dynamic_friction)
            .body_type(self.body_type)
            .build();
        let orientation = keep_unit(self.orientation, Quat::length_squared, Quat::normalize);
        body.orientation = orientation;
        body.prev_orientation = orientation;
        if let Collider::Plane { normal, .. } = &mut body.collider {
            *normal = keep_unit(
                self.normal.unwrap_or(*normal),
                Vec3::length_squared,
                Vec3::normalize,
            );
        }
        Ok(body)
    }
}

impl Shape {
    fn name(self) -> &'static str {
        match self {
            Shape::Sphere => "sphere",
            Shape::Box => "box",
            Shape::Plane => "plane",
        }
    }
}

fn keep_unit<T: Copy>(value: T, length_squared: fn(T) -> f32, normalize: fn(T) -> T) -> T {
    if (length_squared(value) - 1.0).abs() <= UNIT_TOLERANCE {
        value
    } else {
        normalize(value)
    }
}

fn finite<const N: usize>(at: &str, name: &str, values: [f32; N]) -> Result<(), SceneError> {
    if values.iter().all(|v| v.is_finite()) {
        Ok(())
    } else {
        Err(SceneError::new(format!("{at}.{name}"), "must be finite"))
    }
}

fn nonzero<const N: usize>(at: &str, name: &str, values: [f32; N]) -> Result<(), SceneError> {
    finite(at, name, values)?;
    if values.iter().any(|&v| v != 0.0) {
        Ok(())
    } else {
        Err(SceneError::new(format!("{at}.{name}"), "must not be zero"))
    }
}

fn positive(at: &str, name: &str, values: &[f32]) -> Result<(), SceneError> {
    if values.iter().all(|v| v.is_finite() && *v > 0.0) {
        Ok(())
    } else {
        Err(SceneError::new(format!("{at}.{name}"), "must be positive"))
    }
}

fn at_least_zero(at: &str, name: &str, value: f32) -> Result<(), SceneError> {
    if value.is_finite() && value >= 0.0 {
        Ok(())
    } else {
        Err(SceneError::new(
            format!("{at}.{name}"),
            "must be zero or more",
        ))
    }
}

/// serde reports errors inside an internally tagged entity without a
/// position, so the entity that fails on its own is named instead.
fn locate(text: &str, error: serde_json::Error) -> SceneError {
    let entities = serde_json::from_str::<serde_json::Value>(text)
        .ok()
        .and_then(|mut scene| scene.get_mut("entities").map(serde_json::Value::take));
    if let Some(serde_json::Value::Array(entities)) = entities {
        for (i, entity) in entities.into_iter().enumerate() {
            if let Err(error) = serde_json::from_value::<Entity>(entity) {
                return SceneError::new(format!("entities[{i}]"), error.to_string());
            }
        }
    }
    SceneError::new("", error.to_string())
}

fn compact(value: &impl Serialize) -> String {
    serde_json::to_string(value).expect("scene values serialize")
}
