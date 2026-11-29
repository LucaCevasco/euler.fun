#[path = "../../physics-core/examples/common/crowd_scene.rs"]
pub mod crowd;
pub mod falling_spheres;

use physics_core::{World, WorldConfig};

pub struct Preset {
    pub name: &'static str,
    pub build: fn() -> World,
}

/// Every preset by its command-line name, in menu order.
pub const PRESETS: &[Preset] = &[
    Preset {
        name: "falling-spheres",
        build: falling_spheres::build,
    },
    Preset {
        name: "crowd",
        build: build_crowd,
    },
];

pub fn find(name: &str) -> Option<&'static Preset> {
    PRESETS.iter().find(|preset| preset.name == name)
}

/// The scene of the `crowd` example and the `crowd_1000` bench.
fn build_crowd() -> World {
    let mut world = World::new(WorldConfig::default());
    crowd::spawn_crowd(&mut world);
    world
}
