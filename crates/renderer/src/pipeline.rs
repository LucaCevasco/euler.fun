use std::mem::size_of;

use crate::Instance;
use crate::mesh::{LineVertex, Vertex};

pub const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
pub const SAMPLES: u32 = 4;

pub struct Pipelines {
    pub layout: wgpu::BindGroupLayout,
    pub mesh: wgpu::RenderPipeline,
    /// Lit like `mesh` but from both sides.
    pub cloth: wgpu::RenderPipeline,
    pub grid: wgpu::RenderPipeline,
    /// Mesh edges, hidden behind nearer edges.
    pub wire: wgpu::RenderPipeline,
    /// Debug lines drawn over everything.
    /// Depth-tested lines for joints and trails.
    pub line: wgpu::RenderPipeline,
    pub overlay: wgpu::RenderPipeline,
}

const INSTANCE: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
    array_stride: size_of::<Instance>() as u64,
    step_mode: wgpu::VertexStepMode::Instance,
    attributes: &wgpu::vertex_attr_array![2 => Float32x4, 3 => Float32x4, 4 => Float32x4, 5 => Float32x4, 6 => Float32x4],
};

const MESH_VERTEX: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
    array_stride: size_of::<Vertex>() as u64,
    step_mode: wgpu::VertexStepMode::Vertex,
    attributes: &wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3],
};

const LINE_VERTEX: wgpu::VertexBufferLayout<'static> = wgpu::VertexBufferLayout {
    array_stride: size_of::<LineVertex>() as u64,
    step_mode: wgpu::VertexStepMode::Vertex,
    attributes: &wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x4],
};

struct Variant<'a> {
    module: &'a wgpu::ShaderModule,
    vertex: (&'a str, wgpu::VertexBufferLayout<'static>),
    fragment: &'a str,
    topology: wgpu::PrimitiveTopology,
    cull: Option<wgpu::Face>,
    blend: Option<wgpu::BlendState>,
    depth_write: bool,
    depth_compare: wgpu::CompareFunction,
}

impl Pipelines {
    pub fn new(device: &wgpu::Device, format: wgpu::TextureFormat) -> Self {
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("globals"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: None,
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let lit = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("lit.wgsl"),
            source: wgpu::ShaderSource::Wgsl(
                include_str!("../../../assets/shaders/lit.wgsl").into(),
            ),
        });
        let lines = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("lines.wgsl"),
            source: wgpu::ShaderSource::Wgsl(
                include_str!("../../../assets/shaders/lines.wgsl").into(),
            ),
        });
        let build = |v: Variant| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(v.vertex.0),
                layout: Some(&pipeline_layout),
                vertex: wgpu::VertexState {
                    module: v.module,
                    entry_point: Some(v.vertex.0),
                    compilation_options: Default::default(),
                    buffers: &[Some(v.vertex.1), Some(INSTANCE)],
                },
                primitive: wgpu::PrimitiveState {
                    topology: v.topology,
                    cull_mode: v.cull,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: DEPTH_FORMAT,
                    depth_write_enabled: Some(v.depth_write),
                    depth_compare: Some(v.depth_compare),
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: SAMPLES,
                    ..Default::default()
                },
                fragment: Some(wgpu::FragmentState {
                    module: v.module,
                    entry_point: Some(v.fragment),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format,
                        blend: v.blend,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        let blend = Some(wgpu::BlendState::ALPHA_BLENDING);
        Self {
            mesh: build(Variant {
                module: &lit,
                vertex: ("vs_mesh", MESH_VERTEX),
                fragment: "fs_mesh",
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull: Some(wgpu::Face::Back),
                blend: None,
                depth_write: true,
                depth_compare: wgpu::CompareFunction::Less,
            }),
            cloth: build(Variant {
                module: &lit,
                vertex: ("vs_mesh", MESH_VERTEX),
                fragment: "fs_cloth",
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull: None,
                blend: None,
                depth_write: true,
                depth_compare: wgpu::CompareFunction::Less,
            }),
            grid: build(Variant {
                module: &lit,
                vertex: ("vs_grid", MESH_VERTEX),
                fragment: "fs_grid",
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull: Some(wgpu::Face::Back),
                blend,
                depth_write: false,
                depth_compare: wgpu::CompareFunction::Less,
            }),
            wire: build(Variant {
                module: &lines,
                vertex: ("vs_line", LINE_VERTEX),
                fragment: "fs_line",
                topology: wgpu::PrimitiveTopology::LineList,
                cull: None,
                blend,
                depth_write: true,
                depth_compare: wgpu::CompareFunction::LessEqual,
            }),
            line: build(Variant {
                module: &lines,
                vertex: ("vs_line", LINE_VERTEX),
                fragment: "fs_line",
                topology: wgpu::PrimitiveTopology::LineList,
                cull: None,
                blend,
                depth_write: false,
                depth_compare: wgpu::CompareFunction::LessEqual,
            }),
            overlay: build(Variant {
                module: &lines,
                vertex: ("vs_line", LINE_VERTEX),
                fragment: "fs_line",
                topology: wgpu::PrimitiveTopology::LineList,
                cull: None,
                blend,
                depth_write: false,
                depth_compare: wgpu::CompareFunction::Always,
            }),
            layout,
        }
    }
}
