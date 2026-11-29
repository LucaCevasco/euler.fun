use std::collections::VecDeque;
use std::time::Instant;

use glam::Vec2;
use physics_core::{
    BodyId, BodyRef, BodyState, BodyType, Collider, Constraint, FixedStepper, Integrator, Quat,
    RigidBody, Scene, Snapshot, Telemetry, Vec3, World,
};
use renderer::{DebugFlags, OrbitCamera};
use serde::{Deserialize, Serialize};

/// A grab pulls with this stiffness per kilogram, 100 rad/s for any mass.
/// It tracks the pointer within about a centimetre, sags 1 mm under
/// gravity, and still lets a body be thrown.
const GRAB_STIFFNESS_PER_KG: f32 = 1e4;
/// Two seconds of positions at 120 Hz.
const TRAIL_TICKS: usize = 240;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
pub enum DebugView {
    Aabbs,
    Contacts,
    Normals,
    Wireframe,
    Trails,
}

/// Every user action. The inspector and the script both produce these, and
/// `App::frame` is the only place they take effect. Angles are in degrees.
/// Pointer positions are viewport coordinates from -1 to 1 with y up.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub enum UiCommand {
    Pause,
    Resume,
    /// One tick, paused or not.
    Step,
    /// Restores the scene as it was loaded and keeps the view settings.
    Reset,
    LoadPreset(String),
    /// Loads a JSON scene file. A file that fails to load leaves the
    /// current world running and sets `App::error`.
    LoadScene(String),
    /// Saves the current world as a JSON scene file.
    SaveScene(String),
    SetGravity(Vec3),
    SetTimeScale(f32),
    SetSubsteps(u32),
    SetIterations(u32),
    SetIntegrator(Integrator),
    Select(Option<u32>),
    SetMass(u32, f32),
    SetRestitution(u32, f32),
    SetFriction(u32, f32, f32),
    /// Sets the compliance of joint `index` in m/N, the inverse stiffness.
    SetCompliance(u32, f32),
    /// Grabs the dynamic body under the pointer, if any, and selects it.
    Grab {
        x: f32,
        y: f32,
    },
    /// Pulls the grabbed point toward the pointer, at the depth it was
    /// grabbed at.
    MoveGrab {
        x: f32,
        y: f32,
    },
    Release,
    Orbit {
        yaw: f32,
        pitch: f32,
    },
    /// Keeps orbiting at this many degrees of yaw per wall second.
    Spin(f32),
    Zoom(f32),
    SetDebug(DebugView, bool),
    /// Saves `<name>.png` and `<name>.snapshot.json` at the end of this frame.
    Capture(String),
    Quit,
}

#[derive(Debug, Clone)]
pub struct TickRecord {
    pub telemetry: Telemetry,
    pub contacts: usize,
    pub pairs: usize,
    /// The grabbed point and its target at the end of the tick.
    pub grab: Option<[Vec3; 2]>,
    /// Every body's state, when `App::trace` is on.
    pub bodies: Option<Vec<BodyState>>,
}

/// A scene load or reset, with the telemetry of its tick 0.
#[derive(Debug, Clone, Serialize)]
pub struct LoadRecord {
    pub scene: String,
    pub telemetry: Telemetry,
}

#[derive(Debug, Clone, Copy)]
struct Hold {
    body: u32,
    local: Vec3,
    depth: f32,
    compliance: f32,
}

/// The sandbox without a window: the world, the clock, and the view settings
/// that commands change.
pub struct App {
    /// The preset name or file path the scene came from.
    pub source: String,
    /// The scene's own name.
    pub title: String,
    initial: World,
    pub world: World,
    stepper: FixedStepper,
    pub paused: bool,
    pub time_scale: f32,
    /// The last two ticks, which the renderer blends by `alpha`.
    pub previous: Snapshot,
    pub current: Snapshot,
    pub camera: OrbitCamera,
    /// Width over height of the viewport, for turning pointer positions
    /// into rays.
    pub aspect: f32,
    /// Degrees of yaw per wall second.
    pub spin: f32,
    pub debug: DebugFlags,
    pub selected: Option<u32>,
    hold: Option<Hold>,
    /// Recent positions of each dynamic body in a joint, oldest first.
    pub trails: Vec<(u32, VecDeque<Vec3>)>,
    /// Total energy at the last load or reset, the base of "ΔE vs start".
    pub start_energy: f32,
    /// Why the last load or save failed, until a load succeeds.
    pub error: Option<String>,
    /// Whether tick records carry every body's state.
    pub trace: bool,
    /// Ticks since the host last drained it.
    pub ticks: Vec<TickRecord>,
    /// Loads and resets since the host last drained it.
    pub loads: Vec<LoadRecord>,
    /// Capture names requested this frame.
    pub captures: Vec<String>,
    pub quit: bool,
}

impl App {
    /// An empty world that then takes `load`, so a scene that fails to load
    /// at startup leaves the sandbox running with the error on screen.
    pub fn new(load: UiCommand) -> Self {
        let mut app = Self {
            source: String::new(),
            title: "Empty".to_owned(),
            initial: World::default(),
            world: World::default(),
            stepper: FixedStepper::default(),
            paused: false,
            time_scale: 1.0,
            previous: Snapshot::default(),
            current: Snapshot::default(),
            camera: OrbitCamera::default(),
            aspect: 1.0,
            spin: 0.0,
            debug: DebugFlags {
                trails: true,
                ..DebugFlags::default()
            },
            selected: None,
            hold: None,
            trails: Vec::new(),
            start_energy: 0.0,
            error: None,
            trace: false,
            ticks: Vec::new(),
            loads: Vec::new(),
            captures: Vec::new(),
            quit: false,
        };
        app.apply(load);
        app
    }

    /// Applies `commands` in order, then advances the clock by `frame_dt`
    /// seconds of wall time scaled by the time scale, unless paused.
    pub fn frame(&mut self, commands: impl IntoIterator<Item = UiCommand>, frame_dt: f32) {
        for command in commands {
            self.apply(command);
        }
        self.camera.orbit((self.spin * frame_dt).to_radians(), 0.0);
        if self.paused {
            return;
        }
        let Self {
            world,
            stepper,
            previous,
            current,
            trails,
            ticks,
            trace,
            ..
        } = self;
        stepper.advance_with(world, frame_dt * self.time_scale, |world| {
            tick(world, previous, current, trails, ticks, *trace)
        });
    }

    /// Blend factor from `previous` to `current`. Paused, the view shows the
    /// last tick, so a single step lands on screen whole.
    pub fn alpha(&self) -> f32 {
        if self.paused {
            1.0
        } else {
            self.stepper.alpha(self.world.config.timestep)
        }
    }

    pub fn holding(&self) -> bool {
        self.hold.is_some()
    }

    /// The nearest body under the pointer.
    pub fn pick(&self, x: f32, y: f32) -> Option<u32> {
        let (origin, direction) = self.camera.ray(Vec2::new(x, y), self.aspect);
        pick(&self.world.bodies, origin, direction).map(|(i, _)| i)
    }

    fn apply(&mut self, command: UiCommand) {
        let config = &mut self.world.config;
        match command {
            UiCommand::Pause => self.paused = true,
            UiCommand::Resume => self.paused = false,
            UiCommand::Step => tick(
                &mut self.world,
                &mut self.previous,
                &mut self.current,
                &mut self.trails,
                &mut self.ticks,
                self.trace,
            ),
            UiCommand::Reset => self.restart(),
            UiCommand::LoadPreset(name) => match presets::find(&name) {
                Some(preset) => self.load(name, Ok((preset.scene)())),
                None => self.error = Some(format!("no preset named {name}")),
            },
            UiCommand::LoadScene(path) => {
                let scene = std::fs::read_to_string(&path)
                    .map_err(|e| e.to_string())
                    .and_then(|text| Scene::from_json(&text).map_err(|e| e.to_string()));
                self.load(path, scene);
            }
            UiCommand::SaveScene(path) => {
                let json = Scene::from_world(&self.title, &self.world).to_json();
                if let Err(error) = std::fs::write(&path, json) {
                    self.error = Some(format!("{path}: {error}"));
                }
            }
            UiCommand::SetGravity(gravity) => config.gravity = gravity,
            UiCommand::SetTimeScale(scale) => self.time_scale = scale.max(0.0),
            UiCommand::SetSubsteps(n) => config.substeps = n.max(1),
            UiCommand::SetIterations(n) => config.solver_iterations = n.max(1),
            UiCommand::SetIntegrator(integrator) => config.integrator = integrator,
            UiCommand::Select(body) => {
                self.selected = body.filter(|&i| (i as usize) < self.world.bodies.len());
            }
            UiCommand::SetMass(body, mass) => {
                if let Some(body) = self.world.bodies.get_mut(body as usize)
                    && mass > 0.0
                {
                    body.set_mass(mass);
                }
            }
            UiCommand::SetRestitution(body, restitution) => {
                if let Some(body) = self.world.bodies.get_mut(body as usize) {
                    body.material.restitution = restitution;
                }
            }
            UiCommand::SetFriction(body, static_friction, dynamic_friction) => {
                if let Some(body) = self.world.bodies.get_mut(body as usize) {
                    body.material.static_friction = static_friction;
                    body.material.dynamic_friction = dynamic_friction;
                }
            }
            UiCommand::SetCompliance(joint, value) => {
                if let Some(
                    Constraint::Distance { compliance, .. }
                    | Constraint::Attachment { compliance, .. },
                ) = self.world.constraints.get_mut(joint as usize)
                {
                    *compliance = value.max(0.0);
                }
            }
            UiCommand::Grab { x, y } => self.grab(x, y),
            UiCommand::MoveGrab { x, y } => {
                if let Some(hold) = self.hold {
                    let (origin, direction) = self.camera.ray(Vec2::new(x, y), self.aspect);
                    self.world.grab = Some(Constraint::grab(
                        BodyId(hold.body),
                        hold.local,
                        origin + hold.depth * direction,
                        hold.compliance,
                    ));
                }
            }
            UiCommand::Release => {
                self.hold = None;
                self.world.grab = None;
            }
            UiCommand::Orbit { yaw, pitch } => {
                self.camera.orbit(yaw.to_radians(), pitch.to_radians());
            }
            UiCommand::Spin(rate) => self.spin = rate,
            UiCommand::Zoom(factor) => self.camera.zoom(factor),
            UiCommand::SetDebug(view, on) => match view {
                DebugView::Aabbs => self.debug.aabbs = on,
                DebugView::Contacts => self.debug.contacts = on,
                DebugView::Normals => self.debug.normals = on,
                DebugView::Wireframe => self.debug.wireframe = on,
                DebugView::Trails => self.debug.trails = on,
            },
            UiCommand::Capture(name) => self.captures.push(name),
            UiCommand::Quit => self.quit = true,
        }
    }

    fn grab(&mut self, x: f32, y: f32) {
        let (origin, direction) = self.camera.ray(Vec2::new(x, y), self.aspect);
        let Some((i, depth)) = pick(&self.world.bodies, origin, direction) else {
            return;
        };
        let body = &self.world.bodies[i as usize];
        if body.body_type != BodyType::Dynamic {
            return;
        }
        let point = origin + depth * direction;
        let hold = Hold {
            body: i,
            local: body.orientation.inverse() * (point - body.position),
            depth,
            compliance: 1.0 / (GRAB_STIFFNESS_PER_KG * body.mass()),
        };
        self.world.grab = Some(Constraint::grab(
            BodyId(i),
            hold.local,
            point,
            hold.compliance,
        ));
        self.hold = Some(hold);
        self.selected = Some(i);
    }

    fn load(&mut self, source: String, scene: Result<Scene, String>) {
        match scene.and_then(|scene| {
            let world = scene.build().map_err(|e| e.to_string())?;
            Ok((scene.name, world))
        }) {
            Ok((title, world)) => {
                self.source = source;
                self.title = title;
                self.initial = world;
                self.error = None;
                self.restart();
            }
            Err(error) => self.error = Some(format!("{source}: {error}")),
        }
    }

    fn restart(&mut self) {
        self.world = self.initial.clone();
        self.stepper = FixedStepper::default();
        self.hold = None;
        self.selected = None;
        self.world.snapshot_into(&mut self.current);
        self.previous.clone_from(&self.current);
        let jointed = |i: usize| {
            self.world.bodies[i].body_type == BodyType::Dynamic
                && self.world.constraints.iter().any(|c| match *c {
                    Constraint::Distance { a, b, .. } | Constraint::Attachment { a, b, .. } => {
                        [a, b].contains(&BodyRef::Rigid(BodyId(i as u32)))
                    }
                    Constraint::Contact(_) => false,
                })
        };
        self.trails = (0..self.world.bodies.len())
            .filter(|&i| jointed(i))
            .map(|i| (i as u32, VecDeque::with_capacity(TRAIL_TICKS)))
            .collect();
        let telemetry = self.world.telemetry();
        self.start_energy = telemetry.total_energy;
        self.loads.push(LoadRecord {
            scene: self.source.clone(),
            telemetry,
        });
    }
}

fn tick(
    world: &mut World,
    previous: &mut Snapshot,
    current: &mut Snapshot,
    trails: &mut [(u32, VecDeque<Vec3>)],
    ticks: &mut Vec<TickRecord>,
    trace: bool,
) {
    let start = Instant::now();
    world.step();
    let elapsed = start.elapsed();
    std::mem::swap(previous, current);
    world.snapshot_into(current);
    for (body, points) in trails.iter_mut() {
        if points.len() == TRAIL_TICKS {
            points.pop_front();
        }
        points.push_back(world.bodies[*body as usize].position);
    }
    let mut telemetry = world.telemetry();
    telemetry.tick_time_us = Some(elapsed.as_secs_f32() * 1e6);
    ticks.push(TickRecord {
        telemetry,
        contacts: world.contacts().len(),
        pairs: world.candidate_pair_count(),
        grab: current.grab,
        bodies: trace.then(|| current.bodies.clone()),
    });
}

/// The nearest body hit by the ray and the distance along it, testing
/// spheres and boxes exactly.
fn pick(bodies: &[RigidBody], origin: Vec3, direction: Vec3) -> Option<(u32, f32)> {
    let mut nearest: Option<(u32, f32)> = None;
    for (i, body) in bodies.iter().enumerate() {
        let hit = match body.collider {
            Collider::Sphere { radius } => ray_sphere(origin - body.position, direction, radius),
            Collider::Box { half_extents } => {
                let inverse: Quat = body.orientation.inverse();
                ray_box(
                    inverse * (origin - body.position),
                    inverse * direction,
                    half_extents,
                )
            }
            Collider::Plane { .. } => None,
        };
        if let Some(t) = hit
            && nearest.is_none_or(|(_, best)| t < best)
        {
            nearest = Some((i as u32, t));
        }
    }
    nearest
}

fn ray_sphere(origin: Vec3, direction: Vec3, radius: f32) -> Option<f32> {
    let b = origin.dot(direction);
    let disc = b * b - (origin.length_squared() - radius * radius);
    (disc >= 0.0)
        .then(|| -b - disc.sqrt())
        .filter(|&t| t >= 0.0)
}

fn ray_box(origin: Vec3, direction: Vec3, half: Vec3) -> Option<f32> {
    let inverse = direction.recip();
    let (a, b) = ((-half - origin) * inverse, (half - origin) * inverse);
    let (near, far) = (a.min(b).max_element(), a.max(b).min_element());
    (near <= far && far >= 0.0).then_some(near.max(0.0))
}
