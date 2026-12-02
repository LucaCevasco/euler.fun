mod camera;
mod debug_draw;
mod mesh;
mod pipeline;

use std::collections::VecDeque;

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Quat, Vec3};
use physics_core::{BodyState, Collider, Snapshot};
use wgpu::util::DeviceExt;

pub use camera::OrbitCamera;
use mesh::{GpuMesh, LineVertex, Vertex};
use pipeline::{DEPTH_FORMAT, Pipelines, SAMPLES};

pub const BACKGROUND: wgpu::Color = wgpu::Color {
    r: 0.010,
    g: 0.011,
    b: 0.014,
    a: 1.0,
};

const LIGHT: Vec3 = Vec3::new(-0.35, 1.0, 0.45);
const PLANE_HALF_SIZE: f32 = 60.0;
const SELECTED: [f32; 4] = [1.0, 0.62, 0.12, 1.0];
const JOINT: [f32; 4] = [0.62, 0.66, 0.72, 0.9];
/// White, so it shows on the selected body it sits on.
const GRAB: [f32; 4] = [1.0, 1.0, 1.0, 1.0];
const CLOTH: [f32; 4] = [0.16, 0.24, 0.36, 1.0];
const CLOTH_WIRE: [f32; 4] = [0.32, 0.48, 0.70, 1.0];
/// Muted linear colors, cycled by body index.
const PALETTE: [[f32; 4]; 6] = [
    [0.09, 0.36, 0.42, 1.0],
    [0.55, 0.30, 0.08, 1.0],
    [0.20, 0.26, 0.55, 1.0],
    [0.52, 0.16, 0.15, 1.0],
    [0.24, 0.42, 0.20, 1.0],
    [0.38, 0.30, 0.52, 1.0],
];

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DebugFlags {
    pub aabbs: bool,
    pub contacts: bool,
    pub normals: bool,
    pub wireframe: bool,
    pub trails: bool,
}

/// Bodies, cloth particles, joints, and the grab blend from `previous` to
/// `current` by `alpha`, and contacts and cloth triangles come from
/// `current`.
pub struct Frame<'a> {
    pub previous: &'a Snapshot,
    pub current: &'a Snapshot,
    pub alpha: f32,
    /// Recent positions of a body, oldest first, by body index.
    pub trails: &'a [(u32, VecDeque<Vec3>)],
    pub camera: &'a OrbitCamera,
    pub debug: DebugFlags,
    pub selected: Option<u32>,
    /// The pixel rectangle the scene fills, as x, y, width, height.
    pub viewport: [f32; 4],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct Instance {
    model: [[f32; 4]; 4],
    color: [f32; 4],
}

impl Instance {
    fn new(model: Mat4, color: [f32; 4]) -> Self {
        Self {
            model: model.to_cols_array_2d(),
            color,
        }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct Globals {
    view_proj: [[f32; 4]; 4],
    eye: [f32; 4],
    light: [f32; 4],
}

struct Stream {
    buffer: wgpu::Buffer,
    len: u32,
    usage: wgpu::BufferUsages,
}

impl Stream {
    fn new(device: &wgpu::Device, usage: wgpu::BufferUsages) -> Self {
        Self {
            buffer: Self::allocate(device, 1 << 16, usage),
            len: 0,
            usage,
        }
    }

    fn allocate(device: &wgpu::Device, size: u64, usage: wgpu::BufferUsages) -> wgpu::Buffer {
        device.create_buffer(&wgpu::BufferDescriptor {
            label: None,
            size,
            usage: usage | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        })
    }

    fn write<T: Pod>(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, items: &[T]) {
        let bytes: &[u8] = bytemuck::cast_slice(items);
        if bytes.len() as u64 > self.buffer.size() {
            self.buffer =
                Self::allocate(device, (bytes.len() as u64).next_power_of_two(), self.usage);
        }
        queue.write_buffer(&self.buffer, 0, bytes);
        self.len = items.len() as u32;
    }
}

struct Targets {
    size: [u32; 2],
    color: wgpu::TextureView,
    depth: wgpu::TextureView,
}

/// Draws snapshots of a world. It never sees the world itself.
pub struct Renderer {
    format: wgpu::TextureFormat,
    pipelines: Pipelines,
    globals: wgpu::Buffer,
    bind_group: wgpu::BindGroup,
    sphere: GpuMesh,
    cube: GpuMesh,
    plane: GpuMesh,
    identity: wgpu::Buffer,
    cloth_instance: wgpu::Buffer,
    sphere_instances: Stream,
    cube_instances: Stream,
    plane_instances: Stream,
    scene_lines: Stream,
    lines: Stream,
    cloth_vertices: Stream,
    cloth_indices: Stream,
    targets: Option<Targets>,
    viewport: [f32; 4],
    wireframe: bool,
    scratch: Scratch,
}

/// Per-frame CPU buffers, kept so frames do not allocate.
#[derive(Default)]
struct Scratch {
    spheres: Vec<Instance>,
    cubes: Vec<Instance>,
    planes: Vec<Instance>,
    scene_lines: Vec<LineVertex>,
    lines: Vec<LineVertex>,
    cloth: Vec<Vertex>,
}

impl Renderer {
    pub fn new(device: &wgpu::Device, format: wgpu::TextureFormat) -> Self {
        let pipelines = Pipelines::new(device, format);
        let globals = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("globals"),
            size: size_of::<Globals>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("globals"),
            layout: &pipelines.layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: globals.as_entire_binding(),
            }],
        });
        let instance = |label, color| {
            device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some(label),
                contents: bytemuck::bytes_of(&Instance::new(Mat4::IDENTITY, color)),
                usage: wgpu::BufferUsages::VERTEX,
            })
        };
        let vertex = wgpu::BufferUsages::VERTEX;
        Self {
            format,
            pipelines,
            globals,
            bind_group,
            sphere: GpuMesh::new(device, &mesh::sphere(32, 16)),
            cube: GpuMesh::new(device, &mesh::cube()),
            plane: GpuMesh::new(device, &mesh::plane(PLANE_HALF_SIZE)),
            identity: instance("identity", [1.0; 4]),
            cloth_instance: instance("cloth", CLOTH),
            sphere_instances: Stream::new(device, vertex),
            cube_instances: Stream::new(device, vertex),
            plane_instances: Stream::new(device, vertex),
            scene_lines: Stream::new(device, vertex),
            lines: Stream::new(device, vertex),
            cloth_vertices: Stream::new(device, vertex),
            cloth_indices: Stream::new(device, wgpu::BufferUsages::INDEX),
            targets: None,
            viewport: [0.0; 4],
            wireframe: false,
            scratch: Scratch::default(),
        }
    }

    pub fn prepare(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        frame: &Frame,
        size: [u32; 2],
    ) {
        self.resize(device, size);
        let [_, _, width, height] = frame.viewport;
        let globals = Globals {
            view_proj: frame
                .camera
                .view_projection(width / height.max(1.0))
                .to_cols_array_2d(),
            eye: frame.camera.eye().extend(1.0).to_array(),
            light: LIGHT.normalize().extend(0.0).to_array(),
        };
        queue.write_buffer(&self.globals, 0, bytemuck::bytes_of(&globals));

        let Scratch {
            spheres,
            cubes,
            planes,
            scene_lines,
            lines,
            cloth,
        } = &mut self.scratch;
        spheres.clear();
        cubes.clear();
        planes.clear();
        scene_lines.clear();
        lines.clear();
        for (i, current) in frame.current.bodies.iter().enumerate() {
            let previous = frame.previous.bodies.get(i).unwrap_or(current);
            let (position, orientation) = blend(previous, current, frame.alpha);
            let color = if frame.selected == Some(i as u32) {
                SELECTED
            } else {
                body_color(i)
            };
            match current.collider {
                Collider::Sphere { radius } => spheres.push(Instance::new(
                    Mat4::from_scale_rotation_translation(
                        Vec3::splat(radius),
                        orientation,
                        position,
                    ),
                    color,
                )),
                Collider::Box { half_extents } => cubes.push(Instance::new(
                    Mat4::from_scale_rotation_translation(half_extents, orientation, position),
                    color,
                )),
                Collider::Plane { normal, offset } => {
                    let n = orientation * normal;
                    let origin = n * (offset + n.dot(position));
                    // A floor is filled with its axes drawn. A wall is faint
                    // lines, so it frames the scene without hiding it.
                    let style = if n.y > 0.9 {
                        [1.0, 1.0, 0.0, 0.92]
                    } else {
                        [0.3, 0.0, 0.0, 0.0]
                    };
                    planes.push(Instance::new(
                        Mat4::from_rotation_translation(
                            Quat::from_rotation_arc(Vec3::Y, n),
                            origin,
                        ),
                        style,
                    ));
                }
            }
            if frame.debug.aabbs
                && let Some(bounds) = debug_draw::aabb(&current.collider, position, orientation)
            {
                debug_draw::push_aabb(lines, bounds);
            }
        }
        let blend_line = |previous: Option<&[Vec3; 2]>, current: &[Vec3; 2]| {
            let previous = previous.unwrap_or(current);
            [0, 1].map(|k| previous[k].lerp(current[k], frame.alpha))
        };
        for (i, joint) in frame.current.joints.iter().enumerate() {
            let [a, b] = blend_line(frame.previous.joints.get(i), joint);
            scene_lines.push(LineVertex::new(a, JOINT));
            scene_lines.push(LineVertex::new(b, JOINT));
        }
        if let Some(grab) = &frame.current.grab {
            let [a, b] = blend_line(frame.previous.grab.as_ref(), grab);
            lines.push(LineVertex::new(a, GRAB));
            lines.push(LineVertex::new(b, GRAB));
            // A stiff grab keeps the anchor within a centimetre of its
            // target, so the line alone would not show.
            debug_draw::push_cross(lines, b, 0.12, GRAB);
        }
        if frame.debug.trails {
            for (body, points) in frame.trails {
                let [r, g, b, _] = body_color(*body as usize);
                let color = |age: f32| [0.25 + r, 0.25 + g, 0.25 + b, age];
                let fade = 1.0 / points.len().max(1) as f32;
                for (k, (from, to)) in points.iter().zip(points.iter().skip(1)).enumerate() {
                    scene_lines.push(LineVertex::new(*from, color(k as f32 * fade)));
                    scene_lines.push(LineVertex::new(*to, color((k + 1) as f32 * fade)));
                }
            }
        }
        for contact in &frame.current.contacts {
            if frame.debug.contacts {
                debug_draw::push_contact(lines, contact);
            }
            if frame.debug.normals {
                debug_draw::push_normal(lines, contact);
            }
        }
        mesh::cloth(
            &frame.previous.particles,
            &frame.current.particles,
            &frame.current.triangles,
            frame.alpha,
            cloth,
        );
        if frame.debug.wireframe {
            for triangle in &frame.current.triangles {
                for k in 0..3 {
                    for i in [triangle[k], triangle[(k + 1) % 3]] {
                        let position = Vec3::from(cloth[i as usize].position);
                        scene_lines.push(LineVertex::new(position, CLOTH_WIRE));
                    }
                }
            }
        }
        self.cloth_vertices.write(device, queue, cloth);
        let indices: &[u32] = bytemuck::cast_slice(&frame.current.triangles);
        self.cloth_indices.write(device, queue, indices);
        self.sphere_instances.write(device, queue, spheres);
        self.cube_instances.write(device, queue, cubes);
        self.plane_instances.write(device, queue, planes);
        self.scene_lines.write(device, queue, scene_lines);
        self.lines.write(device, queue, lines);
        self.viewport = frame.viewport;
        self.wireframe = frame.debug.wireframe;
    }

    /// Clears `target` and draws the prepared frame into it.
    pub fn render(&self, encoder: &mut wgpu::CommandEncoder, target: &wgpu::TextureView) {
        let targets = self.targets.as_ref().expect("render before prepare");
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("scene"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &targets.color,
                resolve_target: Some(target),
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(BACKGROUND),
                    store: wgpu::StoreOp::Discard,
                },
                depth_slice: None,
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &targets.depth,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(1.0),
                    store: wgpu::StoreOp::Discard,
                }),
                stencil_ops: None,
            }),
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        let [x, y, width, height] = self.viewport;
        if width < 1.0 || height < 1.0 {
            return;
        }
        pass.set_viewport(x, y, width, height, 0.0, 1.0);
        pass.set_bind_group(0, &self.bind_group, &[]);
        let meshes = [
            (&self.sphere, &self.sphere_instances),
            (&self.cube, &self.cube_instances),
        ];
        if self.wireframe {
            pass.set_pipeline(&self.pipelines.wire);
            for (mesh, instances) in meshes {
                pass.set_vertex_buffer(0, mesh.edges.slice(..));
                pass.set_vertex_buffer(1, instances.buffer.slice(..));
                pass.draw(0..mesh.edge_count, 0..instances.len);
            }
        } else {
            pass.set_pipeline(&self.pipelines.mesh);
            for (mesh, instances) in meshes {
                pass.set_vertex_buffer(0, mesh.vertices.slice(..));
                pass.set_vertex_buffer(1, instances.buffer.slice(..));
                pass.set_index_buffer(mesh.indices.slice(..), wgpu::IndexFormat::Uint16);
                pass.draw_indexed(0..mesh.index_count, 0, 0..instances.len);
            }
        }
        if self.cloth_indices.len > 0 && !self.wireframe {
            pass.set_pipeline(&self.pipelines.cloth);
            pass.set_vertex_buffer(0, self.cloth_vertices.buffer.slice(..));
            pass.set_vertex_buffer(1, self.cloth_instance.slice(..));
            pass.set_index_buffer(
                self.cloth_indices.buffer.slice(..),
                wgpu::IndexFormat::Uint32,
            );
            pass.draw_indexed(0..self.cloth_indices.len, 0, 0..1);
        }
        pass.set_pipeline(&self.pipelines.grid);
        pass.set_vertex_buffer(0, self.plane.vertices.slice(..));
        pass.set_vertex_buffer(1, self.plane_instances.buffer.slice(..));
        pass.set_index_buffer(self.plane.indices.slice(..), wgpu::IndexFormat::Uint16);
        pass.draw_indexed(0..self.plane.index_count, 0, 0..self.plane_instances.len);
        if self.scene_lines.len > 0 {
            pass.set_pipeline(&self.pipelines.line);
            pass.set_vertex_buffer(0, self.scene_lines.buffer.slice(..));
            pass.set_vertex_buffer(1, self.identity.slice(..));
            pass.draw(0..self.scene_lines.len, 0..1);
        }
        if self.lines.len > 0 {
            pass.set_pipeline(&self.pipelines.overlay);
            pass.set_vertex_buffer(0, self.lines.buffer.slice(..));
            pass.set_vertex_buffer(1, self.identity.slice(..));
            pass.draw(0..self.lines.len, 0..1);
        }
    }

    fn resize(&mut self, device: &wgpu::Device, size: [u32; 2]) {
        if self.targets.as_ref().is_some_and(|t| t.size == size) {
            return;
        }
        let texture = |format, label| {
            device
                .create_texture(&wgpu::TextureDescriptor {
                    label: Some(label),
                    size: wgpu::Extent3d {
                        width: size[0].max(1),
                        height: size[1].max(1),
                        depth_or_array_layers: 1,
                    },
                    mip_level_count: 1,
                    sample_count: SAMPLES,
                    dimension: wgpu::TextureDimension::D2,
                    format,
                    // Cleared and discarded every pass, so tile memory suffices.
                    usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                        | wgpu::TextureUsages::TRANSIENT_ATTACHMENT,
                    view_formats: &[],
                })
                .create_view(&Default::default())
        };
        self.targets = Some(Targets {
            size,
            color: texture(self.format, "msaa color"),
            depth: texture(DEPTH_FORMAT, "depth"),
        });
    }
}

fn body_color(i: usize) -> [f32; 4] {
    PALETTE[(i * 7 + i / 6) % PALETTE.len()]
}

fn blend(previous: &BodyState, current: &BodyState, alpha: f32) -> (Vec3, Quat) {
    (
        previous.position.lerp(current.position, alpha),
        previous.orientation.slerp(current.orientation, alpha),
    )
}
