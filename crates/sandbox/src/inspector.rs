use egui::{Align2, Color32, FontId, Pos2, RichText, Sense, Ui};
use glam::Vec3;
use physics_core::{Collider, Constraint, Coupling, Integrator, Link, Telemetry};
use sandbox::app::{App, DebugView, TickRecord, UiCommand};

const ACCENT: Color32 = Color32::from_rgb(90, 200, 240);
const DIM: Color32 = Color32::from_rgb(130, 136, 146);
const ERROR: Color32 = Color32::from_rgb(255, 110, 110);
/// More rows would push the telemetry out of reach in a large scene.
const JOINT_ROWS: usize = 16;
/// The threshold the Tearing box turns on, the one at which Gravity Net's
/// 200 kg sphere tears through the middle while the links under a 16 kg
/// one, peaking at 181 N, hold.
const TEAR_THRESHOLD: f32 = 400.0;

/// The inspector's own state, outside the `App`.
pub struct Inspector {
    /// Smoothed seconds per frame and ticks per frame. Rates are their
    /// ratios, since averaging 1 / dt overweights short frames.
    frame_dt: f32,
    ticks_per_frame: f32,
    /// Telemetry and contact count of the last tick.
    last: Option<(Telemetry, usize)>,
    /// The file the Save and Load buttons use.
    scene_path: String,
}

impl Default for Inspector {
    fn default() -> Self {
        Self {
            frame_dt: 0.0,
            ticks_per_frame: 0.0,
            last: None,
            scene_path: "euler-scene.json".to_owned(),
        }
    }
}

impl Inspector {
    pub fn update(&mut self, frame_dt: f32, ticks: &[TickRecord]) {
        let smooth = |value: &mut f32, sample: f32| *value += 0.05 * (sample - *value);
        smooth(&mut self.frame_dt, frame_dt);
        smooth(&mut self.ticks_per_frame, ticks.len() as f32);
        if let Some(last) = ticks.last() {
            self.last = Some((last.telemetry, last.contacts));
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
pub fn show(
    ui: &mut Ui,
    app: &App,
    inspector: &mut Inspector,
    commands: &mut Vec<UiCommand>,
) -> egui::Rect {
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
                    .selectable_label(app.source == preset.name, preset.name)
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
                scene(ui, app, &mut inspector.scene_path, commands);
                world(ui, app, commands);
                debug(ui, app, commands);
                body(ui, app, commands);
                joints(ui, app, commands);
                cloths(ui, app, commands);
                telemetry(ui, app, inspector);
            });
        });
    egui::CentralPanel::no_frame()
        .show(ui, |ui| viewport(ui, app, inspector, commands))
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

fn scene(ui: &mut Ui, app: &App, path: &mut String, commands: &mut Vec<UiCommand>) {
    heading(ui, "SCENE");
    ui.label(RichText::new(&app.title).strong());
    if !app.source.is_empty() {
        ui.label(RichText::new(&app.source).small().color(DIM));
    }
    if let Some(error) = &app.error {
        ui.label(RichText::new(error).color(ERROR));
    }
    ui.add(egui::TextEdit::singleline(path).desired_width(f32::INFINITY));
    ui.horizontal(|ui| {
        if ui.button("Save").clicked() {
            commands.push(UiCommand::SaveScene(path.clone()));
        }
        if ui.button("Load").clicked() {
            commands.push(UiCommand::LoadScene(path.clone()));
        }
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
        if ui.add(egui::Slider::new(&mut substeps, 1..=400)).changed() {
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
            (DebugView::Trails, flags.trails, "Trails"),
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

/// A logarithmic compliance slider that reads as stiffness, rigid at zero.
fn compliance_slider(compliance: &mut f32) -> egui::Slider<'_> {
    egui::Slider::new(compliance, 0.0..=1.0)
        .logarithmic(true)
        .smallest_positive(1e-6)
        .custom_formatter(|c, _| {
            if c == 0.0 {
                "rigid".to_owned()
            } else {
                format!("{:.0} N/m", 1.0 / c)
            }
        })
}

fn joints(ui: &mut Ui, app: &App, commands: &mut Vec<UiCommand>) {
    if app.world.constraints.is_empty() {
        return;
    }
    heading(ui, "JOINTS");
    egui::Grid::new("joints").num_columns(2).show(ui, |ui| {
        for (i, joint) in app.world.constraints.iter().enumerate().take(JOINT_ROWS) {
            let (kind, mut compliance) = match *joint {
                Constraint::Distance { compliance, .. } => ("distance", compliance),
                Constraint::Attachment { compliance, .. } => ("attachment", compliance),
                Constraint::Contact(_) => continue,
            };
            ui.label(format!("#{i} {kind}"));
            if ui.add(compliance_slider(&mut compliance)).changed() {
                commands.push(UiCommand::SetCompliance(i as u32, compliance));
            }
            ui.end_row();
        }
    });
}

fn cloths(ui: &mut Ui, app: &App, commands: &mut Vec<UiCommand>) {
    for (i, cloth) in app.world.cloths.iter().enumerate() {
        let id = i as u32;
        let material = cloth.material();
        heading(ui, &format!("CLOTH #{i}"));
        egui::Grid::new(("cloth", i)).num_columns(2).show(ui, |ui| {
            ui.label("Particles");
            ui.monospace(cloth.particles.len().to_string());
            ui.end_row();
            ui.label("Links torn");
            ui.monospace(cloth.torn.len().to_string());
            ui.end_row();
            for (kind, label) in [
                (Link::Stretch, "Stretch"),
                (Link::Shear, "Shear"),
                (Link::Bending, "Bending"),
            ] {
                ui.label(label);
                let mut compliance = material.compliance(kind);
                if ui.add(compliance_slider(&mut compliance)).changed() {
                    commands.push(UiCommand::SetClothCompliance(id, kind, compliance));
                }
                ui.end_row();
            }
            let mut tearing = material.tear_threshold.is_some();
            if ui.checkbox(&mut tearing, "Tearing").changed() {
                commands.push(UiCommand::SetTearThreshold(
                    id,
                    tearing.then_some(TEAR_THRESHOLD),
                ));
            }
            if let Some(mut threshold) = material.tear_threshold {
                if ui
                    .add(
                        egui::DragValue::new(&mut threshold)
                            .speed(5.0)
                            .range(1.0..=10_000.0)
                            .suffix(" N"),
                    )
                    .changed()
                {
                    commands.push(UiCommand::SetTearThreshold(id, Some(threshold)));
                }
            } else {
                ui.label(RichText::new("off").color(DIM));
            }
            ui.end_row();
            ui.label("Coupling");
            ui.horizontal(|ui| {
                for (coupling, label) in
                    [(Coupling::TwoWay, "Two-way"), (Coupling::OneWay, "One-way")]
                {
                    if ui
                        .selectable_label(material.coupling == coupling, label)
                        .clicked()
                    {
                        commands.push(UiCommand::SetCoupling(id, coupling));
                    }
                }
            });
            ui.end_row();
        });
    }
}

fn telemetry(ui: &mut Ui, app: &App, inspector: &Inspector) {
    heading(ui, "TELEMETRY");
    let Some((t, contacts)) = inspector.last.filter(|(t, _)| t.tick == app.world.tick) else {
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
        let start = app.start_energy;
        if start.abs() > 1e-6 {
            row(
                "ΔE vs start",
                format!("{:+.3} %", 100.0 * (t.total_energy - start) / start.abs()),
            );
        }
        row("Momentum", vector(t.linear_momentum));
        row("Ang. mom.", vector(t.angular_momentum));
        if let Some(cloth) = t.cloth {
            row("Pin force", vector(cloth.pin_force));
            if let Some(weakest) = cloth.weakest_pin {
                row("Weakest pin", format!("{weakest:.3} N"));
            }
            row("Lowest", format!("{:.3} m", cloth.lowest));
        }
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

/// Grabs a body or orbits on drag, zooms on scroll, and selects on click.
fn viewport(
    ui: &mut Ui,
    app: &App,
    inspector: &Inspector,
    commands: &mut Vec<UiCommand>,
) -> egui::Rect {
    let rect = ui.max_rect();
    let response = ui.interact(rect, egui::Id::unique("viewport"), Sense::click_and_drag());
    let to_viewport = |p: Pos2| {
        (
            2.0 * (p.x - rect.left()) / rect.width() - 1.0,
            1.0 - 2.0 * (p.y - rect.top()) / rect.height(),
        )
    };
    if response.drag_started() {
        if let Some(press) = ui.input(|i| i.pointer.press_origin()) {
            let (x, y) = to_viewport(press);
            commands.push(UiCommand::Grab { x, y });
        }
    } else if response.dragged() {
        if app.holding() {
            if let Some(pointer) = response.interact_pointer_pos() {
                let (x, y) = to_viewport(pointer);
                commands.push(UiCommand::MoveGrab { x, y });
            }
        } else {
            let delta = response.drag_delta();
            commands.push(UiCommand::Orbit {
                yaw: -0.3 * delta.x,
                pitch: 0.3 * delta.y,
            });
        }
    }
    if response.drag_stopped() {
        commands.push(UiCommand::Release);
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
        let (x, y) = to_viewport(pointer);
        commands.push(UiCommand::Select(app.pick(x, y)));
    }
    let status = if app.paused { "PAUSED" } else { "SIMULATING" };
    let hz = if app.paused {
        0.0
    } else {
        inspector.ticks_per_frame / inspector.frame_dt
    };
    ui.painter().text(
        rect.left_top() + egui::vec2(12.0, 10.0),
        Align2::LEFT_TOP,
        format!(
            "{:.0} FPS · {hz:.0} Hz · {status}",
            1.0 / inspector.frame_dt
        ),
        FontId::monospace(13.0),
        Color32::from_rgb(200, 206, 214),
    );
    if let Some(error) = &app.error {
        ui.painter().text(
            rect.left_top() + egui::vec2(12.0, 32.0),
            Align2::LEFT_TOP,
            error,
            FontId::monospace(14.0),
            ERROR,
        );
    }
    rect
}
