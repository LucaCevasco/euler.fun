use egui::{Align2, Color32, FontId, RichText, Sense, Ui};
use glam::{Quat, Vec2, Vec3};
use physics_core::{Collider, Integrator, Snapshot};
use sandbox::app::{App, DebugView, TickRecord, UiCommand};

const ACCENT: Color32 = Color32::from_rgb(90, 200, 240);
const DIM: Color32 = Color32::from_rgb(130, 136, 146);

/// Rates and the latest tick, smoothed for display.
#[derive(Default)]
pub struct Stats {
    /// Smoothed seconds per frame and ticks per frame. Rates are their
    /// ratios, since averaging 1 / dt overweights short frames.
    frame_dt: f32,
    ticks_per_frame: f32,
    last: Option<TickRecord>,
    /// Total energy after the first tick of the current world.
    base_energy: Option<f32>,
}

impl Stats {
    pub fn update(&mut self, frame_dt: f32, ticks: &[TickRecord]) {
        let smooth = |value: &mut f32, sample: f32| *value += 0.05 * (sample - *value);
        smooth(&mut self.frame_dt, frame_dt);
        smooth(&mut self.ticks_per_frame, ticks.len() as f32);
        for record in ticks {
            if record.telemetry.tick == 1 {
                self.base_energy = Some(record.telemetry.total_energy);
            }
        }
        if let Some(&last) = ticks.last() {
            self.last = Some(last);
        }
    }
}

pub fn style(ctx: &egui::Context) {
    let mut visuals = egui::Visuals::dark();
    visuals.panel_fill = Color32::from_rgb(14, 15, 18);
    visuals.extreme_bg_color = Color32::from_rgb(8, 9, 11);
    visuals.selection.bg_fill = Color32::from_rgb(28, 82, 104);
    visuals.hyperlink_color = ACCENT;
    ctx.set_visuals(visuals);
}

/// Lays out the panels and returns the viewport rectangle in points. Every
/// change the user makes goes into `commands`.
pub fn show(ui: &mut Ui, app: &App, stats: &Stats, commands: &mut Vec<UiCommand>) -> egui::Rect {
    egui::Panel::top("title").show(ui, |ui| {
        ui.horizontal(|ui| {
            ui.label(RichText::new("EULER").strong().color(ACCENT));
            ui.label(RichText::new("SIMULATION LAB").color(DIM));
        });
    });
    egui::Panel::bottom("controls").show(ui, |ui| controls(ui, app, commands));
    egui::Panel::left("presets")
        .resizable(false)
        .exact_size(170.0)
        .show(ui, |ui| {
            heading(ui, "PRESETS");
            for preset in presets::PRESETS {
                if ui
                    .selectable_label(app.preset.name == preset.name, preset.name)
                    .clicked()
                {
                    commands.push(UiCommand::LoadPreset(preset.name.to_owned()));
                }
            }
        });
    egui::Panel::right("inspector")
        .resizable(false)
        .exact_size(290.0)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                world(ui, app, commands);
                debug(ui, app, commands);
                body(ui, app, commands);
                telemetry(ui, app, stats);
            });
        });
    egui::CentralPanel::no_frame()
        .show(ui, |ui| viewport(ui, app, stats, commands))
        .inner
}

fn heading(ui: &mut Ui, text: &str) {
    ui.add_space(6.0);
    ui.label(RichText::new(text).small().strong().color(DIM));
    ui.separator();
}

fn controls(ui: &mut Ui, app: &App, commands: &mut Vec<UiCommand>) {
    ui.horizontal(|ui| {
        let (label, command) = if app.paused {
            ("Play", UiCommand::Resume)
        } else {
            ("Pause", UiCommand::Pause)
        };
        if ui.button(label).clicked() {
            commands.push(command);
        }
        if ui.button("Step").clicked() {
            commands.push(UiCommand::Step);
        }
        if ui.button("Reset").clicked() {
            commands.push(UiCommand::Reset);
        }
        ui.separator();
        for scale in [0.1, 0.25, 0.5, 1.0, 2.0] {
            if ui
                .selectable_label(app.time_scale == scale, format!("{scale}×"))
                .clicked()
            {
                commands.push(UiCommand::SetTimeScale(scale));
            }
        }
        ui.separator();
        ui.monospace(format!(
            "tick {}  t = {:.3} s",
            app.world.tick,
            app.world.time()
        ));
    });
}

fn world(ui: &mut Ui, app: &App, commands: &mut Vec<UiCommand>) {
    heading(ui, "WORLD");
    let config = app.world.config;
    egui::Grid::new("world").num_columns(2).show(ui, |ui| {
        ui.label("Gravity");
        let mut gravity = config.gravity;
        let changed = ui
            .horizontal(|ui| {
                [&mut gravity.x, &mut gravity.y, &mut gravity.z]
                    .into_iter()
                    .fold(false, |changed, axis| {
                        ui.add(egui::DragValue::new(axis).speed(0.05).max_decimals(2))
                            .changed()
                            | changed
                    })
            })
            .inner;
        if changed {
            commands.push(UiCommand::SetGravity(gravity));
        }
        ui.end_row();

        ui.label("Time scale");
        let mut scale = app.time_scale;
        if ui
            .add(egui::Slider::new(&mut scale, 0.0..=2.0).max_decimals(2))
            .changed()
        {
            commands.push(UiCommand::SetTimeScale(scale));
        }
        ui.end_row();

        ui.label("Substeps");
        let mut substeps = config.substeps;
        if ui.add(egui::Slider::new(&mut substeps, 1..=40)).changed() {
            commands.push(UiCommand::SetSubsteps(substeps));
        }
        ui.end_row();

        ui.label("Iterations");
        let mut iterations = config.solver_iterations;
        if ui.add(egui::Slider::new(&mut iterations, 1..=20)).changed() {
            commands.push(UiCommand::SetIterations(iterations));
        }
        ui.end_row();

        ui.label("Integrator");
        egui::ComboBox::from_id_salt("integrator")
            .selected_text(format!("{:?}", config.integrator))
            .show_ui(ui, |ui| {
                for integrator in [Integrator::SemiImplicitEuler, Integrator::ExplicitEuler] {
                    if ui
                        .selectable_label(
                            config.integrator == integrator,
                            format!("{integrator:?}"),
                        )
                        .clicked()
                    {
                        commands.push(UiCommand::SetIntegrator(integrator));
                    }
                }
            });
        ui.end_row();
    });
}

fn debug(ui: &mut Ui, app: &App, commands: &mut Vec<UiCommand>) {
    heading(ui, "DEBUG DRAW");
    let flags = app.debug;
    ui.horizontal_wrapped(|ui| {
        for (view, on, label) in [
            (DebugView::Aabbs, flags.aabbs, "AABBs"),
            (DebugView::Contacts, flags.contacts, "Contacts"),
            (DebugView::Normals, flags.normals, "Normals"),
            (DebugView::Wireframe, flags.wireframe, "Wireframe"),
        ] {
            let mut checked = on;
            if ui.checkbox(&mut checked, label).changed() {
                commands.push(UiCommand::SetDebug(view, checked));
            }
        }
    });
}

fn body(ui: &mut Ui, app: &App, commands: &mut Vec<UiCommand>) {
    heading(ui, "SELECTED BODY");
    let Some(id) = app.selected else {
        ui.label(RichText::new("Click a body in the viewport.").color(DIM));
        return;
    };
    let body = &app.world.bodies[id as usize];
    egui::Grid::new("body").num_columns(2).show(ui, |ui| {
        ui.label("Body");
        ui.monospace(format!("#{id} {:?}", body.body_type));
        ui.end_row();
        ui.label("Shape");
        ui.monospace(match body.collider {
            Collider::Sphere { radius } => format!("sphere r {radius:.2}"),
            Collider::Box { half_extents: h } => {
                format!("box {:.2}×{:.2}×{:.2}", 2.0 * h.x, 2.0 * h.y, 2.0 * h.z)
            }
            Collider::Plane { .. } => "plane".to_owned(),
        });
        ui.end_row();
        if body.inverse_mass > 0.0 {
            ui.label("Mass");
            let mut mass = body.mass();
            if ui
                .add(
                    egui::DragValue::new(&mut mass)
                        .speed(0.05)
                        .range(0.01..=1000.0)
                        .suffix(" kg"),
                )
                .changed()
            {
                commands.push(UiCommand::SetMass(id, mass));
            }
            ui.end_row();
        }
        ui.label("Restitution");
        let mut restitution = body.material.restitution;
        if ui
            .add(egui::Slider::new(&mut restitution, 0.0..=1.0))
            .changed()
        {
            commands.push(UiCommand::SetRestitution(id, restitution));
        }
        ui.end_row();
        ui.label("Friction");
        let (mut mu_s, mut mu_d) = (
            body.material.static_friction,
            body.material.dynamic_friction,
        );
        let changed = ui
            .horizontal(|ui| {
                ui.add(
                    egui::DragValue::new(&mut mu_s)
                        .speed(0.01)
                        .range(0.0..=2.0)
                        .prefix("μs "),
                )
                .changed()
                    | ui.add(
                        egui::DragValue::new(&mut mu_d)
                            .speed(0.01)
                            .range(0.0..=2.0)
                            .prefix("μd "),
                    )
                    .changed()
            })
            .inner;
        if changed {
            commands.push(UiCommand::SetFriction(id, mu_s, mu_d));
        }
        ui.end_row();
        ui.label("Position");
        ui.monospace(vector(body.position));
        ui.end_row();
        ui.label("Velocity");
        ui.monospace(vector(body.linear_velocity));
        ui.end_row();
        ui.label("Speed");
        ui.monospace(format!("{:.3} m/s", body.linear_velocity.length()));
        ui.end_row();
    });
    if ui.button("Deselect").clicked() {
        commands.push(UiCommand::Select(None));
    }
}

fn telemetry(ui: &mut Ui, app: &App, stats: &Stats) {
    heading(ui, "TELEMETRY");
    let Some(TickRecord {
        telemetry: t,
        contacts,
        ..
    }) = stats.last.filter(|r| r.telemetry.tick == app.world.tick)
    else {
        ui.label(RichText::new("No tick yet.").color(DIM));
        return;
    };
    egui::Grid::new("telemetry").num_columns(2).show(ui, |ui| {
        let mut row = |label: &str, value: String| {
            ui.label(label);
            ui.monospace(value);
            ui.end_row();
        };
        row("Kinetic", format!("{:.3} J", t.kinetic_energy));
        row("Potential", format!("{:.3} J", t.potential_energy));
        row("Total", format!("{:.3} J", t.total_energy));
        if let Some(base) = stats.base_energy.filter(|b| b.abs() > 1e-6) {
            row(
                "Drift",
                format!("{:+.3} %", 100.0 * (t.total_energy - base) / base.abs()),
            );
        }
        row("Momentum", vector(t.linear_momentum));
        row("Ang. mom.", vector(t.angular_momentum));
        row("Bodies", app.world.bodies.len().to_string());
        row("Contacts", contacts.to_string());
        row(
            "Tick",
            format!("{:.3} ms", t.tick_time_us.unwrap_or(0.0) / 1000.0),
        );
    });
}

fn vector(v: Vec3) -> String {
    format!("{:7.3} {:7.3} {:7.3}", v.x, v.y, v.z)
}

/// Orbits on drag, zooms on scroll, and selects on click.
fn viewport(ui: &mut Ui, app: &App, stats: &Stats, commands: &mut Vec<UiCommand>) -> egui::Rect {
    let rect = ui.max_rect();
    let response = ui.interact(rect, egui::Id::unique("viewport"), Sense::click_and_drag());
    if response.dragged() {
        let delta = response.drag_delta();
        commands.push(UiCommand::Orbit {
            yaw: -0.3 * delta.x,
            pitch: 0.3 * delta.y,
        });
    }
    if response.hovered() {
        let scroll = ui.input(|i| i.smooth_scroll_delta.y);
        if scroll != 0.0 {
            commands.push(UiCommand::Zoom((-0.002 * scroll).exp()));
        }
    }
    if response.clicked()
        && let Some(pointer) = response.interact_pointer_pos()
    {
        let ndc = Vec2::new(
            2.0 * (pointer.x - rect.left()) / rect.width() - 1.0,
            1.0 - 2.0 * (pointer.y - rect.top()) / rect.height(),
        );
        let (origin, direction) = app.camera.ray(ndc, rect.width() / rect.height());
        commands.push(UiCommand::Select(pick(&app.current, origin, direction)));
    }
    let status = if app.paused { "PAUSED" } else { "SIMULATING" };
    ui.painter().text(
        rect.left_top() + egui::vec2(12.0, 10.0),
        Align2::LEFT_TOP,
        format!(
            "{:.0} FPS · {:.0} Hz · {status}",
            1.0 / stats.frame_dt,
            stats.ticks_per_frame / stats.frame_dt
        ),
        FontId::monospace(13.0),
        Color32::from_rgb(200, 206, 214),
    );
    rect
}

/// The nearest body hit by the ray, testing spheres and boxes exactly.
fn pick(snapshot: &Snapshot, origin: Vec3, direction: Vec3) -> Option<u32> {
    let mut nearest: Option<(f32, u32)> = None;
    for (i, body) in snapshot.bodies.iter().enumerate() {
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
            && nearest.is_none_or(|(best, _)| t < best)
        {
            nearest = Some((t, i as u32));
        }
    }
    nearest.map(|(_, i)| i)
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
