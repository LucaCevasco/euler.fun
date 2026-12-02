use glam::{Quat, Vec3};
use serde::Serialize;

use crate::body::Collider;
use crate::solver::Constraint;
use crate::world::World;

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct BodyState {
    pub collider: Collider,
    pub position: Vec3,
    pub orientation: Quat,
    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,
}

/// A contact of the last substep, as `Contact::point` and `Contact::normal`
/// report it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct ContactState {
    pub point: Vec3,
    pub normal: Vec3,
}

/// The state of a world at the end of one tick, copied out so a viewer can
/// keep two consecutive ticks and blend them while the world moves on.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct Snapshot {
    pub tick: u64,
    pub bodies: Vec<BodyState>,
    pub contacts: Vec<ContactState>,
    /// The two anchor points of each joint, in `World::constraints` order.
    pub joints: Vec<[Vec3; 2]>,
    /// The grabbed point and the point it is pulled to.
    pub grab: Option<[Vec3; 2]>,
    /// Every particle's position, by particle index.
    pub particles: Vec<Vec3>,
    /// Every cloth's untorn triangles, by particle index.
    pub triangles: Vec<[u32; 3]>,
}

impl World {
    pub fn snapshot_into(&self, snapshot: &mut Snapshot) {
        snapshot.tick = self.tick;
        snapshot.bodies.clear();
        snapshot
            .bodies
            .extend(self.bodies.iter().map(|b| BodyState {
                collider: b.collider,
                position: b.position,
                orientation: b.orientation,
                linear_velocity: b.linear_velocity,
                angular_velocity: b.angular_velocity,
            }));
        snapshot.contacts.clear();
        snapshot
            .contacts
            .extend(self.contacts().iter().filter_map(|c| match c {
                Constraint::Contact(contact) => Some(ContactState {
                    point: contact.point(&self.bodies, &self.particles),
                    normal: contact.normal(),
                }),
                Constraint::Distance { .. } | Constraint::Attachment { .. } => None,
            }));
        snapshot.joints.clear();
        snapshot.joints.extend(
            self.constraints
                .iter()
                .filter_map(|joint| joint.anchors(&self.bodies, &self.particles)),
        );
        snapshot.grab = self
            .grab
            .and_then(|grab| grab.anchors(&self.bodies, &self.particles));
        snapshot.particles.clear();
        snapshot
            .particles
            .extend(self.particles.iter().map(|p| p.position));
        snapshot.triangles.clear();
        for cloth in &self.cloths {
            snapshot.triangles.extend_from_slice(&cloth.triangles);
        }
    }
}
