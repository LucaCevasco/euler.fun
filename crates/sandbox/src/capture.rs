use std::fs::File;
use std::io::BufWriter;
use std::path::Path;

use physics_core::Snapshot;
use serde::Serialize;

#[derive(Clone)]
pub struct Image {
    width: u32,
    height: u32,
    rgba: Vec<u8>,
}

/// Reads `texture`, which must allow `COPY_SRC`, back to the CPU. Blocks
/// until the GPU has finished the frame.
pub fn read(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    texture: &wgpu::Texture,
) -> Result<Image, String> {
    let (width, height) = (texture.width(), texture.height());
    let padded = (width * 4).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT);
    let buffer = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("capture"),
        size: (padded * height) as u64,
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let mut encoder = device.create_command_encoder(&Default::default());
    encoder.copy_texture_to_buffer(
        texture.as_image_copy(),
        wgpu::TexelCopyBufferInfo {
            buffer: &buffer,
            layout: wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(padded),
                rows_per_image: None,
            },
        },
        texture.size(),
    );
    queue.submit([encoder.finish()]);
    buffer.map_async(wgpu::MapMode::Read, .., |result| {
        result.expect("capture readback failed");
    });
    device
        .poll(wgpu::PollType::wait_indefinitely())
        .map_err(|e| e.to_string())?;

    let swap_red_blue = match texture.format() {
        wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb => true,
        wgpu::TextureFormat::Rgba8Unorm | wgpu::TextureFormat::Rgba8UnormSrgb => false,
        other => return Err(format!("cannot capture {other:?}")),
    };
    let mut rgba = Vec::with_capacity((width * height * 4) as usize);
    let mapped = buffer.get_mapped_range(..).map_err(|e| e.to_string())?;
    for row in mapped.chunks(padded as usize) {
        for pixel in row[..(width * 4) as usize].chunks_exact(4) {
            let [r, g, b, a] = [pixel[0], pixel[1], pixel[2], pixel[3]];
            rgba.extend(if swap_red_blue {
                [b, g, r, a]
            } else {
                [r, g, b, a]
            });
        }
    }
    Ok(Image {
        width,
        height,
        rgba,
    })
}

/// The snapshot with the world's `state_hash`, so two captures can be
/// checked for the same full state.
#[derive(Serialize)]
struct State<'a> {
    world_hash: u64,
    #[serde(flatten)]
    snapshot: &'a Snapshot,
}

pub fn write(
    image: &Image,
    snapshot: &Snapshot,
    world_hash: u64,
    dir: &Path,
    name: &str,
) -> Result<(), String> {
    let png_path = dir.join(format!("{name}.png"));
    let file = File::create(&png_path).map_err(|e| format!("{}: {e}", png_path.display()))?;
    let mut encoder = png::Encoder::new(BufWriter::new(file), image.width, image.height);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    encoder.set_source_srgb(png::SrgbRenderingIntent::Perceptual);
    encoder
        .write_header()
        .and_then(|mut writer| writer.write_image_data(&image.rgba))
        .map_err(|e| format!("{}: {e}", png_path.display()))?;

    let json_path = dir.join(format!("{name}.snapshot.json"));
    let file = File::create(&json_path).map_err(|e| format!("{}: {e}", json_path.display()))?;
    serde_json::to_writer(
        BufWriter::new(file),
        &State {
            world_hash,
            snapshot,
        },
    )
    .map_err(|e| format!("{}: {e}", json_path.display()))
}
