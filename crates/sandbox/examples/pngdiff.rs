//! Compares the sandbox's PNG captures. `pngdiff a.png` prints how many
//! distinct colors `a` has, and `pngdiff a.png b.png` prints the fraction
//! of pixels that differ between two captures of the same size.

use std::collections::HashSet;
use std::error::Error;
use std::fs::File;
use std::io::BufReader;

fn read(path: &str) -> Result<(u32, u32, Vec<u8>), Box<dyn Error>> {
    let mut reader = png::Decoder::new(BufReader::new(File::open(path)?)).read_info()?;
    let mut pixels = vec![0; reader.output_buffer_size().ok_or("image too large")?];
    let info = reader.next_frame(&mut pixels)?;
    if info.color_type != png::ColorType::Rgba || info.bit_depth != png::BitDepth::Eight {
        return Err(format!("{path} is not 8-bit RGBA").into());
    }
    pixels.truncate(info.buffer_size());
    Ok((info.width, info.height, pixels))
}

fn main() -> Result<(), Box<dyn Error>> {
    let paths: Vec<String> = std::env::args().skip(1).collect();
    match paths.as_slice() {
        [a] => {
            let (_, _, pixels) = read(a)?;
            let colors: HashSet<&[u8]> = pixels.chunks_exact(4).collect();
            println!("{}", colors.len());
        }
        [a, b] => {
            let (a, b) = (read(a)?, read(b)?);
            if (a.0, a.1) != (b.0, b.1) {
                return Err("the images differ in size".into());
            }
            let differing =
                a.2.chunks_exact(4)
                    .zip(b.2.chunks_exact(4))
                    .filter(|(x, y)| x != y)
                    .count();
            println!("{}", differing as f64 / (a.0 * a.1) as f64);
        }
        _ => return Err("usage: pngdiff <a.png> [b.png]".into()),
    }
    Ok(())
}
