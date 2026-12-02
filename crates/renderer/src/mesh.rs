use std::f32::consts::{PI, TAU};

use bytemuck::{Pod, Zeroable};
use glam::Vec3;
use wgpu::util::DeviceExt;

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
pub struct Vertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
pub struct LineVertex {
    pub position: [f32; 3],
    pub color: [f32; 4],
}

impl LineVertex {
    pub fn new(position: Vec3, color: [f32; 4]) -> Self {
        Self {
            position: position.to_array(),
            color,
        }
    }
}

pub struct MeshData {
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u16>,
    pub edges: Vec<LineVertex>,
}

const WHITE: [f32; 4] = [1.0; 4];

/// Unit sphere of `segments` around and `rings` from pole to pole.
pub fn sphere(segments: u16, rings: u16) -> MeshData {
    let point = |ring: u16, segment: u16| {
        let (theta, phi) = (
            PI * ring as f32 / rings as f32,
            TAU * segment as f32 / segments as f32,
        );
        Vec3::new(
            theta.sin() * phi.cos(),
            theta.cos(),
            theta.sin() * phi.sin(),
        )
    };
    let mut vertices = Vec::new();
    for ring in 0..=rings {
        for segment in 0..=segments {
            let p = point(ring, segment).to_array();
            vertices.push(Vertex {
                position: p,
                normal: p,
            });
        }
    }
    let row = segments + 1;
    let mut indices = Vec::new();
    for ring in 0..rings {
        for segment in 0..segments {
            let (a, b) = (ring * row + segment, (ring + 1) * row + segment);
            indices.extend([a, a + 1, b, a + 1, b + 1, b]);
        }
    }
    let mut edges = Vec::new();
    let mut segment_line = |a: Vec3, b: Vec3| {
        edges.extend([LineVertex::new(a, WHITE), LineVertex::new(b, WHITE)]);
    };
    for ring in (2..rings - 1).step_by(2) {
        for segment in 0..segments {
            segment_line(point(ring, segment), point(ring, segment + 1));
        }
    }
    for segment in (0..segments).step_by(2) {
        for ring in 0..rings {
            segment_line(point(ring, segment), point(ring + 1, segment));
        }
    }
    MeshData {
        vertices,
        indices,
        edges,
    }
}

/// The cube from -1 to 1 with flat faces.
pub fn cube() -> MeshData {
    let mut vertices = Vec::new();
    let mut indices = Vec::new();
    for axis in 0..3 {
        for sign in [-1.0f32, 1.0] {
            let n = unit(axis, sign);
            let u = unit((axis + 1) % 3, 1.0);
            let v = n.cross(u);
            let base = vertices.len() as u16;
            for (a, b) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                vertices.push(Vertex {
                    position: (n + a * u + b * v).to_array(),
                    normal: n.to_array(),
                });
            }
            indices.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
        }
    }
    let mut edges = Vec::new();
    for axis in 0..3 {
        for (a, b) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
            let offset = unit((axis + 1) % 3, a) + unit((axis + 2) % 3, b);
            let along = unit(axis, 1.0);
            edges.push(LineVertex::new(offset - along, WHITE));
            edges.push(LineVertex::new(offset + along, WHITE));
        }
    }
    MeshData {
        vertices,
        indices,
        edges,
    }
}

fn unit(axis: usize, value: f32) -> Vec3 {
    let mut v = Vec3::ZERO;
    v[axis] = value;
    v
}

/// A square of half size `half` in the local XZ plane, facing +Y.
pub fn plane(half: f32) -> MeshData {
    let vertices = [(-1.0, -1.0), (-1.0, 1.0), (1.0, 1.0), (1.0, -1.0)]
        .map(|(x, z)| Vertex {
            position: [x * half, 0.0, z * half],
            normal: [0.0, 1.0, 0.0],
        })
        .to_vec();
    MeshData {
        vertices,
        indices: vec![0, 1, 2, 0, 2, 3],
        edges: Vec::new(),
    }
}

/// The cloth for one frame: every particle blended from `previous` to
/// `current` by `alpha`, with the sum of the normals of the triangles around
/// it, which the shader normalizes. Torn triangles are gone from
/// `triangles`, so they are not drawn.
pub fn cloth(
    previous: &[Vec3],
    current: &[Vec3],
    triangles: &[[u32; 3]],
    alpha: f32,
    vertices: &mut Vec<Vertex>,
) {
    vertices.clear();
    vertices.extend(current.iter().enumerate().map(|(i, p)| Vertex {
        position: previous.get(i).unwrap_or(p).lerp(*p, alpha).to_array(),
        normal: [0.0; 3],
    }));
    for triangle in triangles {
        let [a, b, c] = triangle.map(|i| Vec3::from(vertices[i as usize].position));
        let normal = (b - a).cross(c - a);
        for &i in triangle {
            let n = &mut vertices[i as usize].normal;
            *n = (Vec3::from(*n) + normal).to_array();
        }
    }
}

pub struct GpuMesh {
    pub vertices: wgpu::Buffer,
    pub indices: wgpu::Buffer,
    pub index_count: u32,
    pub edges: wgpu::Buffer,
    pub edge_count: u32,
}

impl GpuMesh {
    pub fn new(device: &wgpu::Device, data: &MeshData) -> Self {
        let buffer = |contents: &[u8], usage| {
            device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: None,
                contents,
                usage,
            })
        };
        // A zero-sized buffer is invalid, so meshes without edges keep one
        // unused vertex.
        let edges = if data.edges.is_empty() {
            vec![LineVertex::new(Vec3::ZERO, WHITE)]
        } else {
            data.edges.clone()
        };
        Self {
            vertices: buffer(
                bytemuck::cast_slice(&data.vertices),
                wgpu::BufferUsages::VERTEX,
            ),
            indices: buffer(
                bytemuck::cast_slice(&data.indices),
                wgpu::BufferUsages::INDEX,
            ),
            index_count: data.indices.len() as u32,
            edges: buffer(bytemuck::cast_slice(&edges), wgpu::BufferUsages::VERTEX),
            edge_count: data.edges.len() as u32,
        }
    }
}
