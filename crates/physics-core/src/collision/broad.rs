use glam::Vec3;

use crate::body::{Collider, RigidBody};
use crate::cloth::{Cloth, Coupling, Particle};
use crate::collision::{Aabb, bounding_radius, bounds, world_plane};

/// Slack added to every box beyond the motion bound, so contacts within this
/// distance are found before they touch.
pub(crate) const MARGIN: f32 = 0.01;

/// The sweep axis changes only when another axis has this much more centroid
/// variance, so near-symmetric scenes do not resort every tick.
const AXIS_SWITCH_RATIO: f32 = 1.25;

/// Sweep and prune along the axis of largest centroid variance. The sorted
/// order persists between ticks so insertion sort runs near O(n) on coherent
/// scenes. Pairs come out sorted by body index, which makes the solver order a
/// function of the bodies alone and not of the sort history.
#[derive(Debug, Clone, Default)]
pub(crate) struct BroadPhase {
    aabbs: Vec<Aabb>,
    order: Vec<u32>,
    planes: Vec<u32>,
    axis: usize,
    pairs: Vec<(u32, u32)>,
    particle_pairs: Vec<ParticlePair>,
}

/// A cloth particle and a rigid body that may touch within the tick.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct ParticlePair {
    pub particle: u32,
    pub body: u32,
    pub cloth: u32,
}

impl BroadPhase {
    pub fn pairs(&self) -> &[(u32, u32)] {
        &self.pairs
    }

    pub fn particle_pairs(&self) -> &[ParticlePair] {
        &self.particle_pairs
    }

    /// Pairs each cloth particle with every rigid body whose box from the
    /// last `update` meets the particle's sphere grown by its motion over a
    /// tick of `dt`, skipping pairs where neither side can move.
    ///
    /// ponytail: a scan of particles times bodies, cheap for a few bodies
    /// over a cloth. Sweep particles with the bodies once scenes hold many
    /// bodies and cloths.
    pub fn update_particles(
        &mut self,
        bodies: &[RigidBody],
        particles: &[Particle],
        cloths: &[Cloth],
        gravity: Vec3,
        dt: f32,
    ) {
        self.particle_pairs.clear();
        let reach = gravity.length() * dt;
        for (c, cloth) in cloths.iter().enumerate() {
            let material = cloth.material();
            let two_way = material.coupling == Coupling::TwoWay;
            for (i, body) in bodies.iter().enumerate() {
                let body_moves = two_way && body.inverse_mass > 0.0;
                let plane = match body.collider {
                    Collider::Plane { normal, offset } => Some(world_plane(body, normal, offset)),
                    _ => None,
                };
                let aabb = &self.aabbs[i];
                for p in cloth.particles.clone() {
                    let particle = &particles[p as usize];
                    if particle.inverse_mass == 0.0 && !body_moves {
                        continue;
                    }
                    let center = particle.position;
                    let extent =
                        material.thickness + (particle.velocity.length() + reach) * dt + MARGIN;
                    let hit = match plane {
                        Some((n, d)) => n.dot(center) - extent <= d,
                        None => aabb.overlaps(&Aabb {
                            min: center - Vec3::splat(extent),
                            max: center + Vec3::splat(extent),
                        }),
                    };
                    if hit {
                        self.particle_pairs.push(ParticlePair {
                            particle: p,
                            body: i as u32,
                            cloth: c as u32,
                        });
                    }
                }
            }
        }
    }

    /// Finds every pair whose boxes, grown to cover the motion of one tick of
    /// `dt`, overlap and that has at least one movable body.
    pub fn update(&mut self, bodies: &[RigidBody], gravity: Vec3, dt: f32) {
        let mut resort = self.track(bodies);
        let reach = gravity.length() * dt;
        self.aabbs.clear();
        self.aabbs.extend(bodies.iter().map(|b| {
            let motion = (b.linear_velocity.length() + reach) * dt
                + b.angular_velocity.length() * dt * bounding_radius(&b.collider);
            bounds(b, motion + MARGIN).unwrap_or(Aabb::EMPTY)
        }));

        let axis = self.choose_axis(bodies);
        if axis != self.axis {
            self.axis = axis;
            resort = true;
        }
        let (aabbs, axis) = (&self.aabbs, self.axis);
        let key = |i: u32| aabbs[i as usize].min[axis];
        if resort {
            self.order
                .sort_unstable_by(|&i, &j| key(i).total_cmp(&key(j)).then(i.cmp(&j)));
        } else {
            insertion_sort(&mut self.order, key);
        }

        self.pairs.clear();
        let movable = |i: u32| bodies[i as usize].inverse_mass > 0.0;
        for (k, &i) in self.order.iter().enumerate() {
            let a = &aabbs[i as usize];
            for &j in &self.order[k + 1..] {
                let b = &aabbs[j as usize];
                if b.min[axis] > a.max[axis] {
                    break;
                }
                if (movable(i) || movable(j)) && a.overlaps(b) {
                    self.pairs.push((i.min(j), i.max(j)));
                }
            }
        }
        for &p in &self.planes {
            let plane = &bodies[p as usize];
            let Collider::Plane { normal, offset } = plane.collider else {
                unreachable!("planes holds only plane bodies");
            };
            let (n, d) = world_plane(plane, normal, offset);
            for &i in self.order.iter().filter(|&&i| movable(i)) {
                let aabb = &aabbs[i as usize];
                let center = 0.5 * (aabb.min + aabb.max);
                let extents = 0.5 * (aabb.max - aabb.min);
                if n.dot(center) - n.abs().dot(extents) <= d {
                    self.pairs.push((i.min(p), i.max(p)));
                }
            }
        }
        self.pairs.sort_unstable();
    }

    /// Rebuilds the body lists when the body count changed and reports
    /// whether the order needs a full sort.
    fn track(&mut self, bodies: &[RigidBody]) -> bool {
        if self.order.len() + self.planes.len() == bodies.len() {
            return false;
        }
        self.order.clear();
        self.planes.clear();
        for (i, body) in bodies.iter().enumerate() {
            match body.collider {
                Collider::Plane { .. } => self.planes.push(i as u32),
                _ => self.order.push(i as u32),
            }
        }
        true
    }

    fn choose_axis(&self, bodies: &[RigidBody]) -> usize {
        if self.order.is_empty() {
            return self.axis;
        }
        let (mut sum, mut sum_sq) = (Vec3::ZERO, Vec3::ZERO);
        for &i in &self.order {
            let p = bodies[i as usize].position;
            sum += p;
            sum_sq += p * p;
        }
        let n = self.order.len() as f32;
        let variance = sum_sq / n - (sum / n) * (sum / n);
        let best = if variance.x >= variance.y && variance.x >= variance.z {
            0
        } else if variance.y >= variance.z {
            1
        } else {
            2
        };
        if variance[best] > AXIS_SWITCH_RATIO * variance[self.axis] {
            best
        } else {
            self.axis
        }
    }
}

fn insertion_sort(order: &mut [u32], key: impl Fn(u32) -> f32) {
    for k in 1..order.len() {
        let item = order[k];
        let item_key = key(item);
        let mut j = k;
        while j > 0 && key(order[j - 1]).total_cmp(&item_key).is_gt() {
            order[j] = order[j - 1];
            j -= 1;
        }
        order[j] = item;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::{BodyType, RigidBodyBuilder};

    fn brute_force(bodies: &[RigidBody], aabbs: &[Aabb]) -> Vec<(u32, u32)> {
        let mut pairs = Vec::new();
        for i in 0..bodies.len() {
            for j in i + 1..bodies.len() {
                let movable = bodies[i].inverse_mass > 0.0 || bodies[j].inverse_mass > 0.0;
                let hit = match (bodies[i].collider, bodies[j].collider) {
                    (Collider::Plane { .. }, Collider::Plane { .. }) => false,
                    (Collider::Plane { normal, offset }, _) => {
                        let (n, d) = world_plane(&bodies[i], normal, offset);
                        let a = aabbs[j];
                        n.dot(0.5 * (a.min + a.max)) - n.abs().dot(0.5 * (a.max - a.min)) <= d
                    }
                    (_, Collider::Plane { normal, offset }) => {
                        let (n, d) = world_plane(&bodies[j], normal, offset);
                        let a = aabbs[i];
                        n.dot(0.5 * (a.min + a.max)) - n.abs().dot(0.5 * (a.max - a.min)) <= d
                    }
                    _ => aabbs[i].overlaps(&aabbs[j]),
                };
                if movable && hit {
                    pairs.push((i as u32, j as u32));
                }
            }
        }
        pairs
    }

    #[test]
    fn pairs_do_not_depend_on_sort_history() {
        let bodies: Vec<RigidBody> = (0..60)
            .map(|k| {
                let p = Vec3::new(
                    (k % 5) as f32 * 0.3,
                    (k / 25) as f32 * 0.3,
                    ((k / 5) % 5) as f32 * 0.3,
                );
                RigidBodyBuilder::sphere(0.2).position(p).build()
            })
            .collect();
        let mut fresh = BroadPhase::default();
        fresh.update(&bodies, Vec3::ZERO, 1.0 / 120.0);
        let mut scrambled = BroadPhase::default();
        scrambled.update(&bodies, Vec3::ZERO, 1.0 / 120.0);
        scrambled.axis = (fresh.axis + 1) % 3;
        scrambled.order.reverse();
        scrambled.update(&bodies, Vec3::ZERO, 1.0 / 120.0);
        assert_ne!(scrambled.axis, fresh.axis, "the history no longer differs");
        assert!(!fresh.pairs().is_empty());
        assert_eq!(scrambled.pairs(), fresh.pairs());
    }

    #[test]
    fn sweep_finds_the_brute_force_pairs() {
        let mut lcg: u32 = 7;
        let mut random = move || {
            lcg = lcg.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (lcg >> 8) as f32 / (1 << 24) as f32
        };
        let mut bodies = vec![
            RigidBodyBuilder::plane(Vec3::Y, 0.0).build(),
            RigidBodyBuilder::cuboid(Vec3::new(3.0, 0.2, 3.0))
                .body_type(BodyType::Static)
                .position(Vec3::new(0.0, 1.0, 0.0))
                .build(),
        ];
        for _ in 0..200 {
            let position = Vec3::new(random() * 8.0, random() * 3.0, random() * 4.0);
            let velocity = Vec3::new(random() - 0.5, random() - 0.5, random() - 0.5) * 4.0;
            let builder = if random() < 0.5 {
                RigidBodyBuilder::sphere(0.1 + 0.3 * random())
            } else {
                RigidBodyBuilder::cuboid(Vec3::new(0.3, 0.1, 0.2))
            };
            bodies.push(builder.position(position).velocity(velocity).build());
        }
        let mut broad = BroadPhase::default();
        let dt = 1.0 / 120.0;
        for _ in 0..30 {
            broad.update(&bodies, Vec3::ZERO, dt);
            assert!(!broad.pairs().is_empty());
            assert_eq!(broad.pairs(), brute_force(&bodies, &broad.aabbs));
            for body in &mut bodies {
                body.position += body.linear_velocity * 0.05;
            }
        }
    }
}
