use glam::camera::rh::{proj::directx::perspective, view::look_at_mat4};
use glam::{Mat4, Vec2, Vec3};

const FOV_Y: f32 = std::f32::consts::FRAC_PI_4;
const NEAR: f32 = 0.05;
const FAR: f32 = 400.0;
/// Short of straight up or down, where the view's up vector degenerates.
const PITCH_LIMIT: f32 = 1.5;

/// Circles `target` at `distance`, always looking at it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrbitCamera {
    pub target: Vec3,
    pub distance: f32,
    /// Radians about +Y. Zero puts the eye on +Z.
    pub yaw: f32,
    /// Radians above the horizontal plane through the target.
    pub pitch: f32,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self {
            target: Vec3::new(0.0, 0.5, 0.0),
            distance: 13.0,
            yaw: 35f32.to_radians(),
            pitch: 28f32.to_radians(),
        }
    }
}

impl OrbitCamera {
    pub fn eye(&self) -> Vec3 {
        let (sin_yaw, cos_yaw) = self.yaw.sin_cos();
        let (sin_pitch, cos_pitch) = self.pitch.sin_cos();
        self.target + self.distance * Vec3::new(cos_pitch * sin_yaw, sin_pitch, cos_pitch * cos_yaw)
    }

    pub fn orbit(&mut self, yaw: f32, pitch: f32) {
        self.yaw += yaw;
        self.pitch = (self.pitch + pitch).clamp(-PITCH_LIMIT, PITCH_LIMIT);
    }

    pub fn zoom(&mut self, factor: f32) {
        self.distance = (self.distance * factor).clamp(1.0, 150.0);
    }

    /// Clip from world, with wgpu's 0 to 1 depth range.
    pub fn view_projection(&self, aspect: f32) -> Mat4 {
        perspective(FOV_Y, aspect, NEAR, FAR) * look_at_mat4(self.eye(), self.target, Vec3::Y)
    }

    /// The world ray through `ndc`, with x and y from -1 to 1 and y up.
    pub fn ray(&self, ndc: Vec2, aspect: f32) -> (Vec3, Vec3) {
        let inverse = self.view_projection(aspect).inverse();
        let near = inverse.project_point3(ndc.extend(0.0));
        let far = inverse.project_point3(ndc.extend(1.0));
        (near, (far - near).normalize())
    }
}
