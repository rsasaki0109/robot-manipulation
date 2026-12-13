//! GIF encoding: one global palette, ordered dithering, and frames cropped
//! to the region that changed (unchanged pixels transparent).

use std::fs::File;
use std::path::Path;

use color_quant::NeuQuant;
use gif::{DisposalMethod, Encoder, Frame, Repeat};
use image::RgbImage;

const TRANSPARENT: u8 = 255;
const BAYER4: [[i32; 4]; 4] = [[0, 8, 2, 10], [12, 4, 14, 6], [3, 11, 1, 9], [15, 7, 13, 5]];

/// Encodes `frames`, each shown for `delay_cs` hundredths of a second;
/// identical consecutive frames merge into one longer frame.
pub(crate) fn write(path: &Path, frames: &[RgbImage], delay_cs: u16) -> std::io::Result<()> {
    let (w, h) = frames[0].dimensions();
    let mut sample = Vec::new();
    for f in frames.iter().step_by(6) {
        for p in f.pixels() {
            sample.extend_from_slice(&[p.0[0], p.0[1], p.0[2], 255]);
        }
    }
    let nq = NeuQuant::new(10, 255, &sample);
    let palette: Vec<u8> = nq.color_map_rgb();
    // 5-bit-per-channel lookup cache for index_of
    let mut lut = vec![u8::MAX; 32 * 32 * 32];
    let mut lookup = |r: i32, g: i32, b: i32| -> u8 {
        let key = ((r >> 3) << 10 | (g >> 3) << 5 | (b >> 3)) as usize;
        if lut[key] == u8::MAX {
            let c = |v: i32| ((v >> 3) << 3 | 4) as u8;
            lut[key] = nq.index_of(&[c(r), c(g), c(b), 255]) as u8;
        }
        lut[key]
    };

    let mut enc = Encoder::new(File::create(path)?, w as u16, h as u16, &palette)
        .map_err(std::io::Error::other)?;
    enc.set_repeat(Repeat::Infinite)
        .map_err(std::io::Error::other)?;

    let mut prev: Option<Vec<u8>> = None;
    let mut pending: Option<Frame<'static>> = None;
    for f in frames {
        let idx: Vec<u8> = f
            .enumerate_pixels()
            .map(|(x, y, p)| {
                let d = BAYER4[(y % 4) as usize][(x % 4) as usize] - 8;
                let ch = |v: u8| (i32::from(v) + d).clamp(0, 255);
                lookup(ch(p.0[0]), ch(p.0[1]), ch(p.0[2]))
            })
            .collect();
        let frame = match &prev {
            None => Frame {
                width: w as u16,
                height: h as u16,
                buffer: idx.clone().into(),
                delay: delay_cs,
                ..Frame::default()
            },
            Some(old) => {
                let (mut x0, mut y0, mut x1, mut y1) = (w, h, 0, 0);
                for y in 0..h {
                    for x in 0..w {
                        let i = (y * w + x) as usize;
                        if old[i] != idx[i] {
                            x0 = x0.min(x);
                            y0 = y0.min(y);
                            x1 = x1.max(x + 1);
                            y1 = y1.max(y + 1);
                        }
                    }
                }
                if x1 <= x0 {
                    if let Some(p) = pending.as_mut() {
                        p.delay += delay_cs;
                    }
                    continue;
                }
                let mut buf = Vec::with_capacity(((x1 - x0) * (y1 - y0)) as usize);
                for y in y0..y1 {
                    for x in x0..x1 {
                        let i = (y * w + x) as usize;
                        buf.push(if old[i] == idx[i] {
                            TRANSPARENT
                        } else {
                            idx[i]
                        });
                    }
                }
                Frame {
                    left: x0 as u16,
                    top: y0 as u16,
                    width: (x1 - x0) as u16,
                    height: (y1 - y0) as u16,
                    buffer: buf.into(),
                    transparent: Some(TRANSPARENT),
                    dispose: DisposalMethod::Keep,
                    delay: delay_cs,
                    ..Frame::default()
                }
            }
        };
        if let Some(p) = pending.take() {
            enc.write_frame(&p).map_err(std::io::Error::other)?;
        }
        pending = Some(frame);
        prev = Some(idx);
    }
    if let Some(p) = pending {
        enc.write_frame(&p).map_err(std::io::Error::other)?;
    }
    Ok(())
}
