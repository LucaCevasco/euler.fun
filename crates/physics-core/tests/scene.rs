use physics_core::{
    BodyId, BodyRef, BodyType, ClothBuilder, Constraint, Integrator, Quat, RigidBodyBuilder, Scene,
    Vec3, World, WorldConfig,
};
use serde_json::{Value, json};

/// Every shape, a rotated box, a kinematic body, an odd mass, all three
/// joint kinds, and a non-default config, so each scene field is exercised.
fn varied_world() -> World {
    let mut world = World::new(WorldConfig {
        gravity: Vec3::new(0.3, -9.0, 0.1),
        timestep: 1.0 / 240.0,
        substeps: 7,
        solver_iterations: 2,
        integrator: Integrator::ExplicitEuler,
        ..WorldConfig::default()
    });
    world.spawn(
        RigidBodyBuilder::plane(Vec3::new(0.0, 1.0, 0.1), -0.2)
            .restitution(0.3)
            .build(),
    );
    let spinner = world.spawn(
        RigidBodyBuilder::cuboid(Vec3::new(0.4, 0.2, 0.3))
            .mass(2.5)
            .position(Vec3::new(0.0, 2.0, 0.0))
            .orientation(Quat::from_euler(glam::EulerRot::XYZ, 0.3, 0.7, -0.2))
            .angular_velocity(Vec3::new(1.0, 2.0, -0.5))
            .build(),
    );
    let heavy = world.spawn(
        RigidBodyBuilder::sphere(0.3)
            .mass(7.3)
            .position(Vec3::new(1.0, 3.0, 0.2))
            .velocity(Vec3::new(-0.4, 0.0, 0.1))
            .friction(0.2, 0.1)
            .build(),
    );
    world.spawn(
        RigidBodyBuilder::cuboid(Vec3::splat(0.25))
            .position(Vec3::new(-2.0, 1.0, 0.0))
            .velocity(Vec3::new(0.2, 0.0, 0.0))
            .body_type(BodyType::Kinematic)
            .build(),
    );
    let bob = world.spawn(
        RigidBodyBuilder::sphere(0.1)
            .position(Vec3::new(2.0, 2.0, 0.0))
            .build(),
    );
    world.add_constraint(Constraint::distance(
        BodyRef::Rigid(bob),
        Vec3::ZERO,
        BodyRef::Static,
        Vec3::new(2.0, 3.0, 0.0),
        1.0,
        0.0,
    ));
    world.add_constraint(Constraint::spring(
        BodyRef::Rigid(heavy),
        Vec3::new(0.0, 0.3, 0.0),
        BodyRef::Rigid(bob),
        Vec3::ZERO,
        1.2,
        40.0,
    ));
    world.add_constraint(Constraint::attachment(
        BodyRef::Rigid(spinner),
        Vec3::new(0.4, 0.2, 0.0),
        BodyRef::Static,
        Vec3::new(0.5, 2.5, 0.0),
        1e-3,
    ));
    world
}

fn reload(world: &World) -> World {
    let json = Scene::from_world("varied", world).to_json();
    Scene::from_json(&json).unwrap().build().unwrap()
}

/// Load, run, save, and reload give the same world hash, and the reloaded
/// world then runs on bit for bit, so the file holds the whole state. The
/// tick count is not part of a scene and restarts at zero.
#[test]
fn scene_round_trip() {
    let json = Scene::from_world("varied", &varied_world()).to_json();
    let mut loaded = Scene::from_json(&json).unwrap().build().unwrap();
    assert_eq!(loaded.state_hash(), varied_world().state_hash());
    for _ in 0..150 {
        loaded.step();
    }
    loaded.body_mut(BodyId(2)).set_mass(3.7);

    let mut reloaded = reload(&loaded);
    assert_eq!(reloaded.state_hash(), loaded.state_hash());
    assert_eq!(
        Scene::from_world("varied", &reloaded).to_json(),
        Scene::from_world("varied", &loaded).to_json()
    );
    for _ in 0..300 {
        loaded.step();
        reloaded.step();
    }
    assert_eq!(reloaded.state_hash(), loaded.state_hash());
    assert_eq!(reloaded.bodies.len(), loaded.bodies.len());
    for (a, b) in reloaded.bodies.iter().zip(&loaded.bodies) {
        assert_eq!((a.position, a.orientation), (b.position, b.orientation));
    }
}

#[test]
fn scene_leaves_out_the_grab() {
    let mut world = varied_world();
    let joints = world.constraints.len();
    world.grab = Some(Constraint::grab(BodyId(4), Vec3::ZERO, Vec3::ONE, 0.0));
    let scene = Scene::from_world("grabbed", &world);
    let built = scene.build().unwrap();
    assert_eq!(built.constraints.len(), joints);
    assert!(built.grab.is_none());
}

fn varied_json() -> Value {
    serde_json::from_str(&Scene::from_world("varied", &varied_world()).to_json()).unwrap()
}

fn error_of(scene: &Value) -> physics_core::SceneError {
    Scene::from_json(&scene.to_string())
        .and_then(|scene| scene.build().map(|_| scene))
        .expect_err("the scene should not load")
}

type Breakage = fn(&mut Value);

#[test]
fn bad_scene_names_field() {
    let mut scene = varied_json();
    scene["entities"][2]
        .as_object_mut()
        .unwrap()
        .remove("radius");
    let error = error_of(&scene);
    eprintln!("missing radius: {error}");
    assert_eq!(error.field, "entities[2].radius");

    let cases: [(&str, Breakage, &str); 6] = [
        ("version", |s| s["version"] = json!(2), "version"),
        (
            "tick rate",
            |s| s["world"]["tickRateHz"] = json!(0),
            "world.tickRateHz",
        ),
        (
            "negative mass",
            |s| s["entities"][1]["mass"] = json!(-1.0),
            "entities[1].mass",
        ),
        (
            "joint end",
            |s| s["entities"][5]["a"] = json!(42),
            "entities[5].a",
        ),
        (
            "radius on a box",
            |s| s["entities"][1]["radius"] = json!(0.5),
            "entities[1].radius",
        ),
        (
            "unknown field",
            |s| s["entities"][2]["radus"] = json!(0.5),
            "entities[2]",
        ),
    ];
    for (name, break_it, field) in cases {
        let mut scene = varied_json();
        break_it(&mut scene);
        let error = error_of(&scene);
        eprintln!("{name}: {error}");
        assert_eq!(error.field, field, "{name}");
    }
}

fn cloth_json() -> Value {
    let mut world = World::new(WorldConfig::default());
    world.spawn_cloth(ClothBuilder::grid(4, 3).size(2.0, 1.0).pin(0, 0).pin(3, 0));
    serde_json::from_str(&Scene::from_world("cloth", &world).to_json()).unwrap()
}

#[test]
fn bad_cloth_names_field() {
    let built = Scene::from_json(&cloth_json().to_string())
        .unwrap()
        .build()
        .unwrap();
    assert_eq!(built.particles.len(), 12);

    let cases: [(&str, Breakage, &str); 7] = [
        (
            "one row",
            |s| s["entities"][0]["resolution"] = json!([4, 1]),
            "entities[0].resolution",
        ),
        (
            "pin off the grid",
            |s| s["entities"][0]["pins"] = json!({"grid": [[0, 0], [4, 0]]}),
            "entities[0].pins[1]",
        ),
        (
            "edge pins every 0",
            |s| s["entities"][0]["pins"] = json!({"edges": {"every": 0}}),
            "entities[0].pins.every",
        ),
        (
            "too few saved particles",
            |s| s["entities"][0]["state"] = json!({"particles": [], "torn": []}),
            "entities[0].state.particles",
        ),
        (
            "torn pair that is no link",
            |s| {
                let at_rest = json!({"position": [0.0, 0.0, 0.0], "velocity": [0.0, 0.0, 0.0]});
                s["entities"][0]["state"] =
                    json!({"particles": vec![at_rest; 12], "torn": [[0, 3]]});
            },
            "entities[0].state.torn[0]",
        ),
        (
            "zero tear threshold",
            |s| s["entities"][0]["material"]["tearThreshold"] = json!(0.0),
            "entities[0].material.tearThreshold",
        ),
        (
            "missing size",
            |s| {
                s["entities"][0].as_object_mut().unwrap().remove("size");
            },
            "entities[0]",
        ),
    ];
    for (name, break_it, field) in cases {
        let mut scene = cloth_json();
        break_it(&mut scene);
        let error = error_of(&scene);
        eprintln!("{name}: {error}");
        assert_eq!(error.field, field, "{name}");
    }
}
