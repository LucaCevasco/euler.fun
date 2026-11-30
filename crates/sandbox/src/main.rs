mod capture;
mod inspector;

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use physics_core::{BodyState, Telemetry, Vec3};
use sandbox::app::{App, LoadRecord, TickRecord, UiCommand};
use sandbox::script::Script;
use serde::Serialize;
use winit::application::ApplicationHandler;
use winit::dpi::{LogicalPosition, LogicalSize};
use winit::event::WindowEvent;
use winit::event_loop::{ActiveEventLoop, EventLoop};
use winit::window::{Window, WindowId, WindowLevel};

const USAGE: &str = "usage: sandbox [--preset <name> | --scene <file.json>] [--script <file.ron>] [--capture <dir>] [--telemetry <out.json>] [--trace]";
/// A script that has not quit this many frames after its last command has
/// hung, and the run fails rather than waiting forever.
const SCRIPT_GRACE_FRAMES: u64 = 600;
const WINDOW_TIMEOUT: Duration = Duration::from_secs(10);
/// Top-left corner of a scripted run's window, in points.
const SCRIPTED_ORIGIN: (f64, f64) = (40.0, 40.0);

struct Args {
    preset: Option<String>,
    scene: Option<String>,
    /// Adds every body's state to each tick line of the telemetry.
    trace: bool,
    script: Option<PathBuf>,
    capture: Option<PathBuf>,
    telemetry: Option<PathBuf>,
}

fn parse_args() -> Result<Args, String> {
    let mut args = Args {
        preset: None,
        scene: None,
        trace: false,
        script: None,
        capture: None,
        telemetry: None,
    };
    let mut iter = std::env::args().skip(1);
    while let Some(flag) = iter.next() {
        let mut value = || iter.next().ok_or(format!("{flag} needs a value"));
        match flag.as_str() {
            "--preset" => args.preset = Some(value()?),
            "--scene" => args.scene = Some(value()?),
            "--trace" => args.trace = true,
            "--script" => args.script = Some(value()?.into()),
            "--capture" => args.capture = Some(value()?.into()),
            "--telemetry" => args.telemetry = Some(value()?.into()),
            _ => return Err(format!("unknown argument {flag}")),
        }
    }
    Ok(args)
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("sandbox: {error}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), String> {
    let args = parse_args().map_err(|e| format!("{e}\n{USAGE}"))?;
    let load = match (args.preset, args.scene) {
        (Some(_), Some(_)) => {
            return Err(format!("--preset and --scene exclude each other\n{USAGE}"));
        }
        (None, Some(path)) => UiCommand::LoadScene(path),
        (preset, None) => {
            let name = preset.unwrap_or_else(|| "falling-spheres".to_owned());
            if presets::find(&name).is_none() {
                let names: Vec<_> = presets::PRESETS.iter().map(|p| p.name).collect();
                return Err(format!("no preset {name}, try one of {}", names.join(", ")));
            }
            UiCommand::LoadPreset(name)
        }
    };
    let script = args.script.as_deref().map(Script::load).transpose()?;
    if let Some(dir) = &args.capture {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    let telemetry = args
        .telemetry
        .as_ref()
        .map(|path| {
            File::create(path)
                .map(BufWriter::new)
                .map_err(|e| format!("{}: {e}", path.display()))
        })
        .transpose()?;
    let event_loop = EventLoop::new().map_err(|e| e.to_string())?;
    let now = Instant::now();
    let mut app = App::new(load);
    app.trace = args.trace;
    let mut shell = Shell {
        app,
        script,
        pending: Vec::new(),
        capture_dir: args.capture,
        telemetry,
        inspector: inspector::Inspector::default(),
        aspect: 1.0,
        gpu: None,
        frame: 0,
        start: now,
        last_frame: now,
        frame_times: Vec::new(),
        writers: Vec::new(),
        started: false,
        error: None,
    };
    event_loop.run_app(&mut shell).map_err(|e| e.to_string())?;
    shell.finish()
}

struct Gpu {
    window: Arc<Window>,
    surface: wgpu::Surface<'static>,
    device: wgpu::Device,
    queue: wgpu::Queue,
    config: wgpu::SurfaceConfiguration,
    renderer: renderer::Renderer,
    egui: egui_winit::State,
    egui_renderer: egui_wgpu::Renderer,
}

impl Gpu {
    fn new(event_loop: &ActiveEventLoop, scripted: bool) -> Result<Self, String> {
        let mut attributes = Window::default_attributes()
            .with_title("Euler")
            .with_inner_size(LogicalSize::new(1440.0, 900.0));
        if scripted {
            // An occluded window gets no drawables and its frames stall. It
            // stays inactive so it does not take the keyboard from the user,
            // and at a fixed spot so a screen recording can crop to it.
            attributes = attributes
                .with_window_level(WindowLevel::AlwaysOnTop)
                .with_active(false)
                .with_position(LogicalPosition::new(SCRIPTED_ORIGIN.0, SCRIPTED_ORIGIN.1));
        }
        let window = Arc::new(
            event_loop
                .create_window(attributes)
                .map_err(|e| e.to_string())?,
        );
        let instance =
            wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle_from_env());
        let surface = instance
            .create_surface(window.clone())
            .map_err(|e| e.to_string())?;
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: Some(&surface),
            ..Default::default()
        }))
        .map_err(|e| e.to_string())?;
        let (device, queue) = pollster::block_on(adapter.request_device(&Default::default()))
            .map_err(|e| e.to_string())?;
        let size = window.inner_size();
        let mut config = surface
            .get_default_config(&adapter, size.width.max(1), size.height.max(1))
            .ok_or("the surface does not fit this adapter")?;
        config.format = surface
            .get_capabilities(&adapter)
            .formats
            .iter()
            .copied()
            .find(wgpu::TextureFormat::is_srgb)
            .unwrap_or(config.format);
        config.present_mode = wgpu::PresentMode::AutoVsync;
        surface.configure(&device, &config);

        let context = egui::Context::default();
        inspector::style(&context);
        let egui = egui_winit::State::new(
            context,
            egui::ViewportId::ROOT,
            &window,
            Some(window.scale_factor() as f32),
            None,
            Some(device.limits().max_texture_dimension_2d as usize),
        );
        let egui_renderer = egui_wgpu::Renderer::new(&device, config.format, Default::default());
        let renderer = renderer::Renderer::new(&device, config.format);
        Ok(Self {
            window,
            surface,
            device,
            queue,
            config,
            renderer,
            egui,
            egui_renderer,
        })
    }

    fn capture_target(&self) -> wgpu::Texture {
        self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("capture"),
            size: wgpu::Extent3d {
                width: self.config.width,
                height: self.config.height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: self.config.format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        })
    }

    fn draw(
        &self,
        encoder: &mut wgpu::CommandEncoder,
        target: &wgpu::Texture,
        primitives: &[egui::ClippedPrimitive],
        screen: &egui_wgpu::ScreenDescriptor,
    ) {
        let view = target.create_view(&Default::default());
        self.renderer.render(encoder, &view);
        let pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("egui"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &view,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Load,
                    store: wgpu::StoreOp::Store,
                },
                depth_slice: None,
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        self.egui_renderer
            .render(&mut pass.forget_lifetime(), primitives, screen);
    }

    fn resize(&mut self, width: u32, height: u32) {
        if width > 0 && height > 0 {
            self.config.width = width;
            self.config.height = height;
            self.surface.configure(&self.device, &self.config);
        }
    }
}

struct Shell {
    app: App,
    script: Option<Script>,
    /// Commands from the inspector, applied at the start of the next frame.
    pending: Vec<UiCommand>,
    capture_dir: Option<PathBuf>,
    telemetry: Option<BufWriter<File>>,
    inspector: inspector::Inspector,
    /// Width over height of the viewport in the last frame's layout.
    aspect: f32,
    gpu: Option<Gpu>,
    frame: u64,
    start: Instant,
    last_frame: Instant,
    frame_times: Vec<f32>,
    /// PNG writers still encoding off the frame thread.
    writers: Vec<JoinHandle<Result<(), String>>>,
    /// Whether the window has shown once and frame 0 has begun.
    started: bool,
    error: Option<String>,
}

/// One tick: physics telemetry first, so its bytes match a headless run.
#[derive(Serialize)]
struct TickLine<'a> {
    #[serde(flatten)]
    telemetry: Telemetry,
    contacts: usize,
    pairs: usize,
    frame: u64,
    wall_time: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    grab: Option<[Vec3; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    bodies: Option<&'a [BodyState]>,
}

/// A scene load or reset, nested so that tick filters skip it.
#[derive(Serialize)]
struct LoadLine<'a> {
    load: &'a LoadRecord,
    frame: u64,
}

#[derive(Serialize)]
struct FrameLine<'a> {
    frame: u64,
    wall_time: f64,
    /// Wall time since the previous frame started.
    frame_time_ms: f32,
    /// CPU time this frame spent outside waiting for a drawable.
    work_ms: f32,
    tick: u64,
    ticks: usize,
    paused: bool,
    captures: usize,
    /// False when the window was covered and got no drawable.
    presented: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    error: Option<&'a str>,
}

impl ApplicationHandler for Shell {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.gpu.is_some() {
            return;
        }
        match Gpu::new(event_loop, self.script.is_some()) {
            Ok(gpu) => {
                gpu.window.request_redraw();
                self.gpu = Some(gpu);
                self.start = Instant::now();
                self.last_frame = self.start;
            }
            Err(error) => {
                self.error = Some(error);
                event_loop.exit();
            }
        }
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _: WindowId, event: WindowEvent) {
        let Some(gpu) = self.gpu.as_mut() else {
            return;
        };
        let _ = gpu.egui.on_window_event(&gpu.window, &event);
        match event {
            WindowEvent::CloseRequested => event_loop.exit(),
            WindowEvent::Resized(size) => gpu.resize(size.width, size.height),
            WindowEvent::RedrawRequested => {
                if let Err(error) = self.redraw() {
                    self.error = Some(error);
                }
                if self.app.quit || self.error.is_some() {
                    event_loop.exit();
                } else if let Some(gpu) = &self.gpu {
                    gpu.window.request_redraw();
                }
            }
            _ => {}
        }
    }
}

impl Shell {
    fn redraw(&mut self) -> Result<(), String> {
        if !self.started {
            // Frames before the window first shows get no drawable and run
            // unpaced, so the clock and frame 0 start at the first drawable.
            let gpu = self.gpu.as_ref().expect("redraw before the window exists");
            match gpu.surface.get_current_texture() {
                wgpu::CurrentSurfaceTexture::Success(texture)
                | wgpu::CurrentSurfaceTexture::Suboptimal(texture) => drop(texture),
                _ if self.start.elapsed() > WINDOW_TIMEOUT => {
                    return Err("the window never came on screen".to_owned());
                }
                _ => return Ok(()),
            }
            self.started = true;
            self.start = Instant::now();
            self.last_frame = self.start;
        }
        let frame_start = Instant::now();
        let frame_dt = (frame_start - self.last_frame).as_secs_f32();
        self.last_frame = frame_start;
        if self.script.is_some() {
            // A scripted run takes its commands from the script alone, so a
            // stray click on the window cannot change what a lane measures.
            self.pending.clear();
        }
        let scripted = self.script.iter().flat_map(|script| script.due(self.frame));
        self.app.aspect = self.aspect;
        self.app
            .frame(scripted.chain(self.pending.drain(..)), frame_dt);
        self.inspector.update(frame_dt, &self.app.ticks);

        let gpu = self.gpu.as_mut().expect("redraw before the window exists");
        let input = gpu.egui.take_egui_input(&gpu.window);
        let mut viewport = egui::Rect::NOTHING;
        let output = gpu.egui.egui_ctx().run_ui(input, |ui| {
            viewport = inspector::show(ui, &self.app, &mut self.inspector, &mut self.pending);
        });
        if viewport.width() > 0.0 && viewport.height() > 0.0 {
            self.aspect = viewport.width() / viewport.height();
        }
        gpu.egui
            .handle_platform_output(&gpu.window, output.platform_output);
        let pixels_per_point = output.pixels_per_point;
        let primitives = gpu
            .egui
            .egui_ctx()
            .tessellate(output.shapes, pixels_per_point);

        let size = [gpu.config.width, gpu.config.height];
        let viewport = viewport * pixels_per_point;
        let left = viewport.left().clamp(0.0, size[0] as f32);
        let top = viewport.top().clamp(0.0, size[1] as f32);
        gpu.renderer.prepare(
            &gpu.device,
            &gpu.queue,
            &renderer::Frame {
                previous: &self.app.previous,
                current: &self.app.current,
                alpha: self.app.alpha(),
                trails: &self.app.trails,
                camera: &self.app.camera,
                debug: self.app.debug,
                selected: self.app.selected,
                viewport: [
                    left,
                    top,
                    viewport.right().clamp(left, size[0] as f32) - left,
                    viewport.bottom().clamp(top, size[1] as f32) - top,
                ],
            },
            size,
        );

        // Texture deltas arrive once, so they are uploaded even on a frame
        // that gets no drawable.
        for (id, deltas) in &output.textures_delta.set {
            for delta in deltas {
                gpu.egui_renderer
                    .update_texture(&gpu.device, &gpu.queue, *id, delta);
            }
        }

        let screen = egui_wgpu::ScreenDescriptor {
            size_in_pixels: size,
            pixels_per_point,
        };
        let mut encoder = gpu.device.create_command_encoder(&Default::default());
        let commands = gpu.egui_renderer.update_buffers(
            &gpu.device,
            &gpu.queue,
            &mut encoder,
            &primitives,
            &screen,
        );
        // Captures draw the same frame into a texture of their own, so a
        // covered window that gets no drawable can still be captured.
        let capture_target = (!self.app.captures.is_empty()).then(|| gpu.capture_target());
        if let Some(target) = &capture_target {
            gpu.draw(&mut encoder, target, &primitives, &screen);
        }
        let acquire_start = Instant::now();
        let surface_texture = match gpu.surface.get_current_texture() {
            wgpu::CurrentSurfaceTexture::Success(texture)
            | wgpu::CurrentSurfaceTexture::Suboptimal(texture) => Some(texture),
            wgpu::CurrentSurfaceTexture::Outdated | wgpu::CurrentSurfaceTexture::Lost => {
                gpu.surface.configure(&gpu.device, &gpu.config);
                None
            }
            _ => None,
        };
        let acquire = acquire_start.elapsed();
        if let Some(surface_texture) = &surface_texture {
            gpu.draw(&mut encoder, &surface_texture.texture, &primitives, &screen);
        }
        gpu.queue
            .submit(commands.into_iter().chain([encoder.finish()]));
        let captured = self.app.captures.len();
        if let Some(target) = &capture_target {
            let dir = self
                .capture_dir
                .as_deref()
                .ok_or("the script captures but --capture is not set")?;
            let image = capture::read(&gpu.device, &gpu.queue, target)?;
            let world_hash = self.app.world.state_hash();
            for name in self.app.captures.drain(..) {
                let (image, snapshot, dir) =
                    (image.clone(), self.app.current.clone(), dir.to_owned());
                self.writers.push(std::thread::spawn(move || {
                    capture::write(&image, &snapshot, world_hash, &dir, &name)
                }));
            }
        }
        let presented = surface_texture.is_some();
        if let Some(surface_texture) = surface_texture {
            gpu.window.pre_present_notify();
            gpu.queue.present(surface_texture);
        }
        for id in &output.textures_delta.free {
            gpu.egui_renderer.free_texture(id);
        }

        let work = frame_start.elapsed().saturating_sub(acquire);
        self.log_frame(frame_start, frame_dt, work, captured, presented)?;
        self.frame += 1;
        if let Some(script) = &self.script
            && self.frame > script.last_frame() + SCRIPT_GRACE_FRAMES
        {
            return Err(format!("the script did not quit by frame {}", self.frame));
        }
        Ok(())
    }

    fn log_frame(
        &mut self,
        frame_start: Instant,
        frame_dt: f32,
        work: Duration,
        captures: usize,
        presented: bool,
    ) -> Result<(), String> {
        let wall_time = (frame_start - self.start).as_secs_f64();
        self.frame_times.push(frame_dt * 1000.0);
        let ticks: Vec<TickRecord> = std::mem::take(&mut self.app.ticks);
        let loads: Vec<LoadRecord> = self.app.loads.drain(..).collect();
        if let Some(out) = self.telemetry.as_mut() {
            for load in &loads {
                write_line(
                    out,
                    &LoadLine {
                        load,
                        frame: self.frame,
                    },
                )?;
            }
            for record in &ticks {
                write_line(
                    out,
                    &TickLine {
                        telemetry: record.telemetry,
                        contacts: record.contacts,
                        pairs: record.pairs,
                        frame: self.frame,
                        wall_time,
                        grab: record.grab,
                        bodies: record.bodies.as_deref(),
                    },
                )?;
            }
            write_line(
                out,
                &FrameLine {
                    frame: self.frame,
                    wall_time,
                    frame_time_ms: frame_dt * 1000.0,
                    work_ms: work.as_secs_f32() * 1000.0,
                    tick: self.app.world.tick,
                    ticks: ticks.len(),
                    paused: self.app.paused,
                    captures,
                    presented,
                    error: self.app.error.as_deref(),
                },
            )?;
        }
        self.app.ticks = ticks;
        self.app.ticks.clear();
        Ok(())
    }

    fn finish(mut self) -> Result<(), String> {
        for writer in self.writers {
            writer.join().map_err(|_| "a capture writer panicked")??;
        }
        if let Some(out) = self.telemetry.as_mut() {
            out.flush().map_err(|e| e.to_string())?;
        }
        if let Some(error) = self.error {
            return Err(error);
        }
        let mut times = self.frame_times;
        if !times.is_empty() {
            times.sort_by(f32::total_cmp);
            let at = |q: f64| times[((times.len() - 1) as f64 * q).round() as usize];
            println!(
                "{} frames, frame time p50 {:.2} ms, p95 {:.2} ms, max {:.2} ms",
                times.len(),
                at(0.5),
                at(0.95),
                at(1.0)
            );
        }
        Ok(())
    }
}

fn write_line(out: &mut impl Write, line: &impl Serialize) -> Result<(), String> {
    serde_json::to_writer(&mut *out, line).map_err(|e| e.to_string())?;
    writeln!(out).map_err(|e| e.to_string())
}
