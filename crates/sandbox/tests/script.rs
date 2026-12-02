use physics_core::{BodyRef, Constraint, Vec3, World};
use sandbox::app::{App, UiCommand};
use sandbox::script::Script;

fn falling_spheres() -> App {
    App::new(UiCommand::LoadPreset("falling-spheres".to_owned()))
}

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
    let mut app = falling_spheres();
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
    let mut app = falling_spheres();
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

/// The grab takes the same commands from a script as from the pointer. A
/// ray down the middle of the view hits the sphere under the camera target,
/// the grabbed point then follows the pointer, and after release the
/// sphere falls freely.
#[test]
fn scripted_grab_lifts_and_drops_a_sphere() {
    let mut app = falling_spheres();
    app.camera.target = Vec3::new(0.0, 0.25, 0.0);
    app.camera.pitch = 1.2;
    let mut lines = String::from("[(240, Grab(x: 0.0, y: 0.0))");
    for k in 1..=100 {
        lines += &format!(", ({}, MoveGrab(x: 0.0, y: {}))", 240 + k, 0.002 * k as f32);
    }
    lines += ", (420, Release)]";
    let script = Script::parse(&lines).unwrap();
    let dt = app.world.config.timestep;
    let mut worst = 0.0f32;
    let mut held = None;
    for frame in 0..=420 {
        app.frame(script.due(frame), dt);
        if let Some(record) = app.ticks.last()
            && let Some([anchor, target]) = record.grab
        {
            worst = worst.max((anchor - target).length());
            held = app.selected;
        }
        app.ticks.clear();
    }
    let body = held.expect("the ray grabbed nothing") as usize;
    let lifted = app.world.bodies[body].position.y;
    assert!(app.world.grab.is_none());
    eprintln!("grab: body {body} lifted to {lifted:.3} m, worst anchor error {worst:.4} m");
    assert!(lifted > 0.6, "lifted only to {lifted}");
    assert!(worst < 0.05, "anchor lagged {worst} m");
    let g = -app.world.config.gravity.y;
    for _ in 0..20 {
        let before = app.world.bodies[body].linear_velocity.y;
        app.frame([], dt);
        let change = app.world.bodies[body].linear_velocity.y - before;
        assert!((change + g * dt).abs() < 1e-5, "not in free fall: {change}");
    }
}

#[test]
fn saved_scene_reloads_with_the_same_hash() {
    let path = std::env::temp_dir().join(format!("euler-save-{}.json", std::process::id()));
    let path = path.to_str().unwrap().to_owned();
    let mut app = App::new(UiCommand::LoadPreset("chaos-theory".to_owned()));
    let dt = app.world.config.timestep;
    for _ in 0..90 {
        app.frame([], dt);
    }
    app.frame([UiCommand::Pause, UiCommand::SaveScene(path.clone())], dt);
    let before = app.world.state_hash();
    app.frame([UiCommand::LoadScene(path.clone())], dt);
    std::fs::remove_file(&path).unwrap();
    assert_eq!(app.error, None);
    assert_eq!(app.source, path);
    assert_eq!(app.world.state_hash(), before);
}

#[test]
fn bad_scene_keeps_the_world_and_names_the_field() {
    let path = std::env::temp_dir().join(format!("euler-bad-{}.json", std::process::id()));
    let mut scene: serde_json::Value =
        serde_json::from_str(&presets::falling_spheres::scene().to_json()).unwrap();
    scene["entities"][1]
        .as_object_mut()
        .unwrap()
        .remove("radius");
    std::fs::write(&path, scene.to_string()).unwrap();
    let mut app = falling_spheres();
    let before = app.world.state_hash();
    app.frame(
        [UiCommand::LoadScene(path.to_str().unwrap().to_owned())],
        0.0,
    );
    std::fs::remove_file(&path).unwrap();
    let error = app.error.clone().expect("no error shown");
    eprintln!("{error}");
    assert!(error.contains("entities[1].radius"), "{error}");
    assert_eq!(app.world.state_hash(), before);
    assert_eq!(app.source, "falling-spheres");
}

/// A grab that misses every body holds the cloth particle under the
/// pointer, which then follows the pointer across the view and drags the
/// cloth with it, and lets go on release.
#[test]
fn scripted_grab_drags_a_cloth_particle() {
    let mut app = App::new(UiCommand::LoadPreset("gravity-net".to_owned()));
    app.camera.target = Vec3::new(1.5, 2.0, 1.5);
    app.camera.pitch = 1.4;
    let mut lines = String::from("[(0, Grab(x: 0.0, y: 0.0))");
    for k in 1..=100 {
        lines += &format!(", ({k}, MoveGrab(x: 0.0, y: {}))", 0.002 * k as f32);
    }
    lines += ", (120, Release)]";
    let script = Script::parse(&lines).unwrap();
    let dt = app.world.config.timestep;
    let mut held = None;
    let mut worst = 0.0f32;
    for frame in 0..=110 {
        app.frame(script.due(frame), dt);
        if let Some(Constraint::Attachment {
            a: BodyRef::Particle(id),
            ..
        }) = app.world.grab
        {
            held = held.or(Some((id, app.world.particle(id).position)));
        }
        if let Some([anchor, target]) = app.current.grab {
            worst = worst.max(anchor.distance(target));
        }
    }
    let (particle, start) = held.expect("the ray grabbed no particle");
    let moved = app.world.particle(particle).position.distance(start);
    eprintln!(
        "grab: particle {} moved {moved:.3} m, anchor within {worst:.4} m of the pointer",
        particle.0
    );
    assert!(app.selected.is_none());
    assert!(moved > 0.5, "moved only {moved} m");
    assert!(worst < 0.05, "anchor lagged {worst} m");
    app.frame(script.due(120), dt);
    assert!(app.world.grab.is_none());
}
