use std::path::Path;

use physics_core::Scene;
use presets::PRESETS;

/// `assets/scenes/<name>.json` is each preset's scene serialized. Run with
/// `EULER_WRITE_SCENES=1` to write the files instead of checking them.
#[test]
fn scene_files_match_presets() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/scenes");
    let write = std::env::var_os("EULER_WRITE_SCENES").is_some();
    if write {
        std::fs::create_dir_all(&dir).unwrap();
    }
    for preset in PRESETS {
        let path = dir.join(format!("{}.json", preset.name));
        let json = (preset.scene)().to_json();
        if write {
            std::fs::write(&path, &json).unwrap();
        }
        let on_disk = std::fs::read_to_string(&path).unwrap_or_default();
        assert!(
            on_disk == json,
            "{} is stale, rerun with EULER_WRITE_SCENES=1",
            path.display()
        );
    }
}

/// Building a preset and saving it again gives back the same scene, so the
/// preset worlds hold nothing a scene file cannot.
#[test]
fn preset_scenes_round_trip() {
    for preset in PRESETS {
        let scene = (preset.scene)();
        let world = scene.build().unwrap();
        assert_eq!(
            Scene::from_world(&scene.name, &world),
            scene,
            "{}",
            preset.name
        );
        let reloaded = Scene::from_json(&scene.to_json()).unwrap().build().unwrap();
        assert_eq!(reloaded.state_hash(), world.state_hash(), "{}", preset.name);
    }
}
