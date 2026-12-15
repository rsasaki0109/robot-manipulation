//! Renders the README media with the Robot Native Engine wgpu renderer (a
//! software Vulkan driver such as Mesa's lavapipe is enough): every pose
//! comes from the planners' output, the arm is drawn as its collision model
//! (5 cm-radius cylinders between DH frame origins) and a hand as the
//! forecast agent's 6 cm sphere.
//!
//! ```text
//! # docs/hero.gif, from the arm_shared_workspace example's trace
//! cargo run --example arm_shared_workspace -- --trace > target/hero-trace.jsonl
//! cargo run --release --manifest-path tools/hero/Cargo.toml -- target/hero-trace.jsonl docs/hero.gif
//! # docs/montage.gif, planned here
//! cargo run --release --manifest-path tools/hero/Cargo.toml -- montage docs/montage.gif
//! # docs/active.gif, planned and simulated here
//! cargo run --release --manifest-path tools/hero/Cargo.toml -- active docs/active.gif
//! # docs/probe.gif, reactive against active grasping
//! cargo run --release --manifest-path tools/hero/Cargo.toml -- probe docs/probe.gif
//! # docs/conveyor.gif, simulated here with robot_manipulation::run_episode
//! cargo run --release --manifest-path tools/hero/Cargo.toml -- conveyor docs/conveyor.gif
//! ```

mod active;
mod conveyor;
mod gif_out;
mod hero;
mod hud;
mod montage;
mod render;
mod scene;

use std::path::{Path, PathBuf};

use image::RgbImage;

/// Writes the GIF and a still poster (the last frame) beside it.
fn finish(out: &Path, frames: &[RgbImage]) {
    gif_out::write(out, frames, (100.0 / hero::FPS).round() as u16).expect("write gif");
    let poster = out.with_extension("png");
    frames.last().unwrap().save(&poster).expect("write poster");
    eprintln!(
        "wrote {} ({} frames) and {}",
        out.display(),
        frames.len(),
        poster.display()
    );
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let usage = "usage: hero TRACE OUT.gif | hero montage OUT.gif | hero active OUT.gif | hero probe OUT.gif | hero conveyor OUT.gif";
    match args.get(1).map(String::as_str) {
        Some("conveyor") => conveyor::run(&PathBuf::from(args.get(2).expect(usage))),
        Some("probe") => active::run_probe(&PathBuf::from(args.get(2).expect(usage))),
        Some("active") => active::run(&PathBuf::from(args.get(2).expect(usage))),
        Some("montage") => montage::run(&PathBuf::from(args.get(2).expect(usage))),
        Some(trace) => hero::run(Path::new(trace), &PathBuf::from(args.get(2).expect(usage))),
        None => panic!("{usage}"),
    }
}
