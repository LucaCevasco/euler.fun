mod camera;

pub use camera::OrbitCamera;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DebugFlags {
    pub aabbs: bool,
    pub contacts: bool,
    pub normals: bool,
    pub wireframe: bool,
}
