//! Labels, statuses and the timeline drawn over the two rendered panels.

use ab_glyph::{FontVec, PxScale};
use image::{Rgb, RgbImage, RgbaImage};
use imageproc::drawing::{draw_filled_circle_mut, draw_filled_rect_mut, draw_text_mut, text_size};
use imageproc::rect::Rect;

pub(crate) const PANEL_W: u32 = 480;
pub(crate) const PANEL_H: u32 = 540;
pub(crate) const BAR_H: u32 = 72;
pub(crate) const W: u32 = PANEL_W * 2;
pub(crate) const H: u32 = PANEL_H + BAR_H;

const FG: Rgb<u8> = Rgb([230, 237, 243]);
const MUTED: Rgb<u8> = Rgb([139, 148, 158]);
const GRID: Rgb<u8> = Rgb([48, 54, 61]);
const BG: Rgb<u8> = Rgb([13, 17, 23]);
pub(crate) const HAND: Rgb<u8> = Rgb([248, 81, 73]);
pub(crate) const CLASSICAL: Rgb<u8> = Rgb([240, 136, 62]);
pub(crate) const LEARNED: Rgb<u8> = Rgb([63, 185, 80]);

/// One panel's fixed labels.
pub(crate) struct Panel {
    pub(crate) title: &'static str,
    pub(crate) subtitle: &'static str,
    pub(crate) row_label: &'static str,
    pub(crate) color: Rgb<u8>,
    pub(crate) arrival_s: f64,
}

/// What a panel's arm is doing at the frame's time.
#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Status {
    Moving,
    Waiting,
    Arrived,
}

pub(crate) struct Fonts {
    bold: FontVec,
    regular: FontVec,
}

impl Fonts {
    /// Loads Inter or DejaVu Sans from the system, or the files named by
    /// `HERO_FONT_BOLD` / `HERO_FONT_REGULAR`.
    pub(crate) fn load() -> Self {
        let find = |env: &str, names: &[&str]| -> FontVec {
            let candidates = std::env::var(env)
                .into_iter()
                .chain(names.iter().map(|s| (*s).to_owned()));
            for path in candidates {
                if let Ok(bytes) = std::fs::read(&path) {
                    if let Ok(font) = FontVec::try_from_vec(bytes) {
                        return font;
                    }
                }
            }
            panic!("no font found: install Inter or DejaVu Sans, or set {env}");
        };
        Self {
            bold: find(
                "HERO_FONT_BOLD",
                &[
                    "/usr/share/fonts/opentype/inter/Inter-Bold.otf",
                    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
                    "/Library/Fonts/Arial Bold.ttf",
                    "/System/Library/Fonts/Supplemental/Arial Bold.ttf",
                ],
            ),
            regular: find(
                "HERO_FONT_REGULAR",
                &[
                    "/usr/share/fonts/opentype/inter/Inter-Medium.otf",
                    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
                    "/Library/Fonts/Arial.ttf",
                    "/System/Library/Fonts/Supplemental/Arial.ttf",
                ],
            ),
        }
    }
}

#[derive(Clone, Copy)]
enum Anchor {
    MiddleTop,
    MiddleBottom,
    LeftMiddle,
    RightMiddle,
}

#[allow(clippy::too_many_arguments)] // position, anchor and style of one label
fn text(
    img: &mut RgbImage,
    font: &FontVec,
    px: f32,
    color: Rgb<u8>,
    x: f32,
    y: f32,
    anchor: Anchor,
    s: &str,
) {
    // PxScale is ascent-to-descent height; sizes here are em sizes.
    let scale = PxScale::from(px * 1.2);
    let (w, h) = text_size(scale, font, s);
    let (w, h) = (w as f32, h as f32);
    let (x, y) = match anchor {
        Anchor::MiddleTop => (x - w / 2.0, y),
        Anchor::MiddleBottom => (x - w / 2.0, y - h),
        Anchor::LeftMiddle => (x, y - h / 2.0),
        Anchor::RightMiddle => (x - w, y - h / 2.0),
    };
    draw_text_mut(
        img,
        color,
        x.round() as i32,
        y.round() as i32,
        scale,
        font,
        s,
    );
}

fn pill(img: &mut RgbImage, x0: f32, x1: f32, y: i32, h: u32, color: Rgb<u8>) {
    let r = (h / 2) as i32;
    let (a, b) = (x0.round() as i32, x1.round() as i32);
    if b - a < 2 * r {
        draw_filled_circle_mut(img, (a + r, y + r), r, color);
        return;
    }
    draw_filled_rect_mut(
        img,
        Rect::at(a + r, y).of_size((b - a - 2 * r) as u32, h),
        color,
    );
    draw_filled_circle_mut(img, (a + r, y + r), r, color);
    draw_filled_circle_mut(img, (b - r, y + r), r, color);
}

fn shade_row(img: &mut RgbImage, y: u32, alpha: f32) {
    for x in 0..W {
        let p = img.get_pixel_mut(x, y);
        for c in 0..3 {
            p.0[c] = (f32::from(p.0[c]) * (1.0 - alpha) + f32::from(BG.0[c]) * alpha) as u8;
        }
    }
}

/// Composes the two panels and the overlay for time `t_s`.
pub(crate) fn compose(
    fonts: &Fonts,
    panels: &[Panel; 2],
    images: [&RgbaImage; 2],
    statuses: [Status; 2],
    t_s: f64,
    sim_end_s: f64,
    hand_leaves_s: f64,
) -> RgbImage {
    let mut img = RgbImage::from_pixel(W, H, BG);
    for (p, panel) in images.iter().enumerate() {
        for (x, y, px) in panel.enumerate_pixels() {
            img.put_pixel(x + PANEL_W * p as u32, y, Rgb([px.0[0], px.0[1], px.0[2]]));
        }
    }
    for y in 0..90 {
        shade_row(&mut img, y, 0.75 * (1.0 - y as f32 / 90.0).powf(1.5));
    }
    for y in 0..70 {
        shade_row(
            &mut img,
            PANEL_H - 1 - y,
            0.67 * (1.0 - y as f32 / 70.0).powf(1.5),
        );
    }
    draw_filled_rect_mut(
        &mut img,
        Rect::at(PANEL_W as i32 - 1, 0).of_size(2, PANEL_H),
        GRID,
    );

    let (bold, regular) = (&fonts.bold, &fonts.regular);
    for (p, (panel, status)) in panels.iter().zip(statuses).enumerate() {
        let cx = (PANEL_W / 2 + PANEL_W * p as u32) as f32;
        text(
            &mut img,
            bold,
            22.0,
            panel.color,
            cx,
            16.0,
            Anchor::MiddleTop,
            panel.title,
        );
        text(
            &mut img,
            regular,
            14.0,
            MUTED,
            cx,
            46.0,
            Anchor::MiddleTop,
            panel.subtitle,
        );
        let (label, color) = match status {
            Status::Arrived => (format!("arrived  {:.2} s", panel.arrival_s), panel.color),
            Status::Waiting => ("waiting for the hand…".to_owned(), HAND),
            Status::Moving => ("moving".to_owned(), FG),
        };
        text(
            &mut img,
            bold,
            26.0,
            color,
            cx,
            PANEL_H as f32 - 22.0,
            Anchor::MiddleBottom,
            &label,
        );
    }

    // timeline
    let (x0, x1) = (205.0_f32, W as f32 - 70.0);
    let sx = |s: f64| x0 + (x1 - x0) * (s / sim_end_s) as f32;
    let top = PANEL_H as i32;
    for (r, panel) in panels.iter().enumerate() {
        let y = top + 14 + 22 * r as i32;
        text(
            &mut img,
            bold,
            13.0,
            MUTED,
            x0 - 10.0,
            y as f32 + 6.0,
            Anchor::RightMiddle,
            panel.row_label,
        );
        pill(&mut img, x0, x1, y, 12, GRID);
        if t_s > 0.0 {
            pill(
                &mut img,
                x0,
                sx(t_s.min(panel.arrival_s)),
                y,
                12,
                panel.color,
            );
        }
        let end = format!("{:.2} s", panel.arrival_s);
        text(
            &mut img,
            bold,
            13.0,
            FG,
            x1 + 8.0,
            y as f32 + 6.0,
            Anchor::LeftMiddle,
            &end,
        );
    }
    let hx = sx(hand_leaves_s).round() as i32;
    for y in (top + 8..top + BAR_H as i32 - 16).step_by(6) {
        draw_filled_rect_mut(&mut img, Rect::at(hx - 1, y).of_size(2, 3), HAND);
    }
    text(
        &mut img,
        bold,
        11.0,
        HAND,
        hx as f32,
        (top + BAR_H as i32 - 3) as f32,
        Anchor::MiddleBottom,
        "hand forecast to leave",
    );
    let tx = sx(t_s).round() as i32;
    draw_filled_rect_mut(&mut img, Rect::at(tx - 1, top + 6).of_size(2, 46), FG);
    text(
        &mut img,
        bold,
        15.0,
        FG,
        16.0,
        (top + 31) as f32,
        Anchor::LeftMiddle,
        &format!("t = {t_s:.2} s"),
    );
    img
}
