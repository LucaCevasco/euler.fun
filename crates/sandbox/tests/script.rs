use physics_core::World;
use sandbox::app::{App, UiCommand};
use sandbox::script::Script;

fn run(app: &mut App, script: &Script, frames: u64) {
    let dt = app.world.config.timestep;
    for frame in 0..frames {
        app.frame(script.due(frame), dt);
    }
}

/// A frame of exactly one timestep makes one tick, so 10 playing frames,
/// a pause, three steps, and 20 more playing frames are 33 ticks.
#[test]
fn script_replay_matches_direct_api() {
    let preset = presets::find("falling-spheres").unwrap();
    let script = Script::parse(
        "[(10, Pause), (11, Step), (12, Step), (12, Step), (15, SetGravity((0.0, -9.81, 0.0))), (20, Resume)]",
    )
    .unwrap();
    let mut app = App::new(preset);
    run(&mut app, &script, 40);

    let mut world: World = (preset.scene)().build().unwrap();
    for _ in 0..33 {
        world.step();
    }
    assert_eq!(app.world.tick, 33);
    assert_eq!(app.world.bodies, world.bodies);
    assert_eq!(app.ticks.len(), 33);
    let mut snapshot = Default::default();
    world.snapshot_into(&mut snapshot);
    assert_eq!(app.current, snapshot);
}

#[test]
fn reset_restores_the_initial_snapshot() {
    let preset = presets::find("falling-spheres").unwrap();
    let mut app = App::new(preset);
    let initial = app.current.clone();
    let script = Script::parse("[(30, Reset), (30, Pause)]").unwrap();
    run(&mut app, &script, 40);
    assert_eq!(app.current, initial);
    assert_eq!(app.previous, initial);
    assert_eq!(app.world.tick, 0);
    assert!(app.ticks.len() == 30);
}

#[test]
fn scripts_parse_every_command() {
    let text = std::fs::read_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/scripts"))
        .unwrap()
        .map(|entry| entry.unwrap().path())
        .filter(|path| path.extension().is_some_and(|ext| ext == "ron"));
    for path in text {
        let script = Script::load(&path).unwrap();
        let last: Vec<UiCommand> = script.due(script.last_frame()).collect();
        assert!(
            last.contains(&UiCommand::Quit),
            "{} never quits",
            path.display()
        );
    }
}
