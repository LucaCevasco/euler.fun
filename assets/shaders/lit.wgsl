struct Globals {
    view_proj: mat4x4<f32>,
    eye: vec4<f32>,
    light: vec4<f32>,
};

@group(0) @binding(0) var<uniform> globals: Globals;

struct Instance {
    @location(2) m0: vec4<f32>,
    @location(3) m1: vec4<f32>,
    @location(4) m2: vec4<f32>,
    @location(5) m3: vec4<f32>,
    @location(6) color: vec4<f32>,
};

struct MeshOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
};

@vertex
fn vs_mesh(@location(0) position: vec3<f32>, @location(1) normal: vec3<f32>, inst: Instance) -> MeshOut {
    let model = mat4x4<f32>(inst.m0, inst.m1, inst.m2, inst.m3);
    let world = model * vec4<f32>(position, 1.0);
    // The model is a rotation times a scale, so its inverse transpose is the
    // model with each axis divided by its squared length.
    let inv_scale2 = vec3<f32>(
        1.0 / dot(inst.m0.xyz, inst.m0.xyz),
        1.0 / dot(inst.m1.xyz, inst.m1.xyz),
        1.0 / dot(inst.m2.xyz, inst.m2.xyz),
    );
    var out: MeshOut;
    out.clip = globals.view_proj * world;
    out.world = world.xyz;
    out.normal = (model * vec4<f32>(normal * inv_scale2, 0.0)).xyz;
    out.color = inst.color;
    return out;
}

fn shade(world: vec3<f32>, normal: vec3<f32>, color: vec3<f32>) -> vec4<f32> {
    let n = normalize(normal);
    let v = normalize(globals.eye.xyz - world);
    let l = globals.light.xyz;
    let h = normalize(l + v);
    let sky = mix(vec3<f32>(0.035, 0.035, 0.04), vec3<f32>(0.16, 0.18, 0.22), 0.5 + 0.5 * n.y);
    let diffuse = max(dot(n, l), 0.0) * vec3<f32>(0.95, 0.92, 0.86);
    let specular = pow(max(dot(n, h), 0.0), 60.0) * 0.4;
    let rim = pow(1.0 - max(dot(n, v), 0.0), 4.0) * vec3<f32>(0.10, 0.13, 0.18);
    return vec4<f32>(color * (sky + diffuse) + specular + rim, 1.0);
}

@fragment
fn fs_mesh(in: MeshOut) -> @location(0) vec4<f32> {
    return shade(in.world, in.normal, in.color.rgb);
}

/// Cloth is drawn from both sides, so the back face takes the flipped normal.
@fragment
fn fs_cloth(in: MeshOut, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    return shade(in.world, select(-in.normal, in.normal, front), in.color.rgb);
}

/// `style` is line strength, axis strength, unused, and fill opacity.
struct GridOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) local: vec2<f32>,
    @location(1) style: vec4<f32>,
};

@vertex
fn vs_grid(@location(0) position: vec3<f32>, @location(1) normal: vec3<f32>, inst: Instance) -> GridOut {
    let model = mat4x4<f32>(inst.m0, inst.m1, inst.m2, inst.m3);
    var out: GridOut;
    out.clip = globals.view_proj * model * vec4<f32>(position, 1.0);
    out.local = position.xz;
    out.style = inst.color;
    return out;
}

/// Coverage of lines every `spacing` metres, about one pixel wide at any
/// distance. Lines fade as they crowd under a pixel so the far floor does
/// not shimmer.
fn grid_lines(coord: vec2<f32>, spacing: f32) -> f32 {
    let c = coord / spacing;
    let width = fwidth(c);
    let distance = abs(fract(c - 0.5) - 0.5) / width;
    let line = 1.0 - min(min(distance.x, distance.y), 1.0);
    return line * (1.0 - smoothstep(0.15, 0.5, max(width.x, width.y)));
}

@fragment
fn fs_grid(in: GridOut) -> @location(0) vec4<f32> {
    let minor = grid_lines(in.local, 0.25) * in.style.x;
    let major = grid_lines(in.local, 1.0) * in.style.x;
    let axes = (1.0 - min(abs(in.local) / fwidth(in.local) * 0.5, vec2<f32>(1.0))) * in.style.y;
    var color = vec3<f32>(0.022, 0.024, 0.028);
    color = mix(color, vec3<f32>(0.05, 0.055, 0.065), minor);
    color = mix(color, vec3<f32>(0.12, 0.13, 0.15), major);
    color = mix(color, vec3<f32>(0.40, 0.10, 0.10), axes.y);
    color = mix(color, vec3<f32>(0.10, 0.18, 0.42), axes.x);
    let fade = 1.0 - smoothstep(5.0, 30.0, length(in.local));
    let alpha = max(in.style.w, max(major, max(axes.x, axes.y)) * 0.9) * fade;
    return vec4<f32>(color, alpha);
}
