pub mod chaos_theory;
#[path = "../../physics-core/examples/common/crowd_scene.rs"]
pub mod crowd;
pub mod falling_spheres;
pub mod gravity_net;
pub mod newtons_cradle;
pub mod springs;

use physics_core::{Scene, World, WorldConfig};

/// A named scene. The sandbox builds presets and scene files through the
/// same `Scene::build`, and `assets/scenes/<name>.json` holds each one.
pub struct Preset {
    pub name: &'static str,
    pub scene: fn() -> Scene,
}

pub const PRESETS: &[Preset] = &[
    Preset {
        name: "falling-spheres",
        scene: falling_spheres::scene,
    },
    Preset {
        name: "crowd",
        scene: crowd_scene,
    },
    Preset {
        name: "chaos-theory",
        scene: chaos_theory::scene,
    },
    Preset {
        name: "newtons-cradle",
        scene: newtons_cradle::scene,
    },
    Preset {
        name: "springs",
        scene: springs::scene,
    },
    Preset {
        name: "gravity-net",
        scene: gravity_net::scene,
    },
];

pub fn find(name: &str) -> Option<&'static Preset> {
    PRESETS.iter().find(|preset| preset.name == name)
}

/// The scene of the `crowd` example and the `crowd_1000` bench.
fn crowd_scene() -> Scene {
    let mut world = World::new(WorldConfig::default());
    crowd::spawn_crowd(&mut world);
    Scene::from_world("Crowd", &world)
}
