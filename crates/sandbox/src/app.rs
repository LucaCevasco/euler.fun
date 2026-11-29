use std::time::Instant;

use physics_core::{FixedStepper, Integrator, Snapshot, Telemetry, Vec3, World};
use presets::Preset;
use renderer::{DebugFlags, OrbitCamera};
use serde::Deserialize;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
pub enum DebugView {
    Aabbs,
    Contacts,
    Normals,
    Wireframe,
}

/// Every user action. The inspector and the script both produce these, and
/// `App::frame` is the only place they take effect. Angles are in degrees.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub enum UiCommand {
    Pause,
    Resume,
    /// One tick, paused or not.
    Step,
    /// Rebuilds the current preset and keeps the view settings.
    Reset,
    LoadPreset(String),
    SetGravity(Vec3),
    SetTimeScale(f32),
    SetSubsteps(u32),
    SetIterations(u32),
    SetIntegrator(Integrator),
    Select(Option<u32>),
    SetMass(u32, f32),
    SetRestitution(u32, f32),
    SetFriction(u32, f32, f32),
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

/// What one tick produced, for the host to log.
#[derive(Debug, Clone, Copy)]
pub struct TickRecord {
    pub telemetry: Telemetry,
    pub contacts: usize,
    pub pairs: usize,
}

/// The sandbox without a window: the world, the clock, and the view settings
/// that commands change.
pub struct App {
    pub preset: &'static Preset,
    pub world: World,
    stepper: FixedStepper,
    pub paused: bool,
    pub time_scale: f32,
    /// The last two ticks, which the renderer blends by `alpha`.
    pub previous: Snapshot,
    pub current: Snapshot,
    pub camera: OrbitCamera,
    /// Degrees of yaw per wall second.
    pub spin: f32,
    pub debug: DebugFlags,
    pub selected: Option<u32>,
    /// Ticks since the host last drained it.
    pub ticks: Vec<TickRecord>,
    /// Capture names requested this frame.
    pub captures: Vec<String>,
    pub quit: bool,
}

impl App {
    pub fn new(preset: &'static Preset) -> Self {
        let mut app = Self {
            preset,
            world: World::default(),
            stepper: FixedStepper::default(),
            paused: false,
            time_scale: 1.0,
            previous: Snapshot::default(),
            current: Snapshot::default(),
            camera: OrbitCamera::default(),
            spin: 0.0,
            debug: DebugFlags::default(),
            selected: None,
            ticks: Vec::new(),
            captures: Vec::new(),
            quit: false,
        };
        app.load(preset);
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
            ticks,
            ..
        } = self;
        stepper.advance_with(world, frame_dt * self.time_scale, |world| {
            tick(world, previous, current, ticks)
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

    fn apply(&mut self, command: UiCommand) {
        let config = &mut self.world.config;
        match command {
            UiCommand::Pause => self.paused = true,
            UiCommand::Resume => self.paused = false,
            UiCommand::Step => tick(
                &mut self.world,
                &mut self.previous,
                &mut self.current,
                &mut self.ticks,
            ),
            UiCommand::Reset => self.load(self.preset),
            UiCommand::LoadPreset(name) => match presets::find(&name) {
                Some(preset) => self.load(preset),
                None => eprintln!("no preset named {name}"),
            },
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
                    && body.inverse_mass > 0.0
                    && mass > 0.0
                {
                    // Inertia scales with mass at fixed shape.
                    body.inverse_inertia_local *= body.mass() / mass;
                    body.inverse_mass = 1.0 / mass;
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
            },
            UiCommand::Capture(name) => self.captures.push(name),
            UiCommand::Quit => self.quit = true,
        }
    }

    fn load(&mut self, preset: &'static Preset) {
        self.preset = preset;
        self.world = (preset.build)();
        self.stepper = FixedStepper::default();
        self.world.snapshot_into(&mut self.current);
        self.previous.clone_from(&self.current);
        self.selected = None;
    }
}

fn tick(
    world: &mut World,
    previous: &mut Snapshot,
    current: &mut Snapshot,
    ticks: &mut Vec<TickRecord>,
) {
    let start = Instant::now();
    world.step();
    let elapsed = start.elapsed();
    std::mem::swap(previous, current);
    world.snapshot_into(current);
    let mut telemetry = world.telemetry();
    telemetry.tick_time_us = Some(elapsed.as_secs_f32() * 1e6);
    ticks.push(TickRecord {
        telemetry,
        contacts: world.contacts().len(),
        pairs: world.candidate_pair_count(),
    });
}
