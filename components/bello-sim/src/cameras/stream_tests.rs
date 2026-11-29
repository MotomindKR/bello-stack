use super::*;

use image::{Rgb, RgbImage};
use rand::{RngExt, SeedableRng, rngs::SmallRng};
#[test]
fn packed_stereo_jpegs_preserve_both_eyes_at_full_resolution() -> Result<()> {
    check_stereo_stream(1600, 1200, 2 * 1024 * 1024)?;
    check_stereo_stream(2048, 2160, 4 * 1024 * 1024)
}

fn check_stereo_stream(eye_width: u32, height: u32, minimum_bytes: usize) -> Result<()> {
    let mut rng = SmallRng::seed_from_u64(23);
    let mut eye = |marker| {
        RgbImage::from_fn(eye_width, height, |x, y| {
            if x < 32 && y < 32 {
                Rgb(marker)
            } else {
                Rgb([rng.random(); 3])
            }
        })
    };
    let jpeg =
        jpeg::Encoder::new()?.encode(side_by_side(eye([250, 0, 0]), eye([0, 0, 250])), 30)?;
    assert!(jpeg.len() > minimum_bytes);
    let image = image::load_from_memory(&jpeg)?.to_rgb8();
    assert!(image.get_pixel(16, 16)[0] > 240);
    assert!(image.get_pixel(eye_width + 16, 16)[2] > 240);
    Ok(())
}
