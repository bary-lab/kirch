//! Pure-Rust SDF anti-aliased 2D vector rasterizer and crisp CAD vector stroke font engine.

use std::path::Path;

use crate::png::{encode_rgba_png, save_rgba_png};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Color {
    pub r: u8,
    pub g: u8,
    pub b: u8,
    pub a: u8,
}

impl Color {
    pub const fn rgba(r: u8, g: u8, b: u8, a: u8) -> Self {
        Self { r, g, b, a }
    }

    pub const fn rgb(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b, a: 255 }
    }

    pub const fn with_alpha(self, a: u8) -> Self {
        Self { a, ..self }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TextAlign {
    Left,
    Center,
    Right,
}

/// RGBA8 software rasterization canvas with sub-pixel SDF anti-aliasing.
pub struct Canvas {
    pub width: u32,
    pub height: u32,
    pub data: Vec<u8>,
}

impl Canvas {
    pub fn new(width: u32, height: u32, bg: Color) -> Self {
        let len = (width as usize) * (height as usize) * 4;
        let mut data = vec![0u8; len];
        for px in data.chunks_exact_mut(4) {
            px[0] = bg.r;
            px[1] = bg.g;
            px[2] = bg.b;
            px[3] = bg.a;
        }
        Self { width, height, data }
    }

    #[inline]
    pub fn blend_pixel(&mut self, x: i32, y: i32, color: Color, coverage: f32) {
        if x < 0 || y < 0 || x >= self.width as i32 || y >= self.height as i32 {
            return;
        }
        let cov = coverage.clamp(0.0, 1.0);
        if cov <= 1e-4 {
            return;
        }
        let sa = (color.a as f32 / 255.0) * cov;
        if sa <= 1e-4 {
            return;
        }
        let idx = ((y as usize) * (self.width as usize) + (x as usize)) * 4;
        if sa >= 0.999 {
            self.data[idx] = color.r;
            self.data[idx + 1] = color.g;
            self.data[idx + 2] = color.b;
            self.data[idx + 3] = 255;
        } else {
            let inv = 1.0 - sa;
            self.data[idx] = (color.r as f32 * sa + self.data[idx] as f32 * inv + 0.5) as u8;
            self.data[idx + 1] = (color.g as f32 * sa + self.data[idx + 1] as f32 * inv + 0.5) as u8;
            self.data[idx + 2] = (color.b as f32 * sa + self.data[idx + 2] as f32 * inv + 0.5) as u8;
            self.data[idx + 3] = 255;
        }
    }

    pub fn fill_rect(&mut self, x: f32, y: f32, w: f32, h: f32, color: Color) {
        let x0 = x.floor().max(0.0) as i32;
        let y0 = y.floor().max(0.0) as i32;
        let x1 = (x + w).ceil().min(self.width as f32) as i32;
        let y1 = (y + h).ceil().min(self.height as f32) as i32;
        for py in y0..y1 {
            let cy = ((py as f32 + 1.0).min(y + h) - (py as f32).max(y)).clamp(0.0, 1.0);
            for px in x0..x1 {
                let cx = ((px as f32 + 1.0).min(x + w) - (px as f32).max(x)).clamp(0.0, 1.0);
                self.blend_pixel(px, py, color, cx * cy);
            }
        }
    }

    pub fn stroke_rect(&mut self, x: f32, y: f32, w: f32, h: f32, thickness: f32, color: Color) {
        self.draw_line(x, y, x + w, y, thickness, color);
        self.draw_line(x + w, y, x + w, y + h, thickness, color);
        self.draw_line(x + w, y + h, x, y + h, thickness, color);
        self.draw_line(x, y + h, x, y, thickness, color);
    }

    /// SDF anti-aliased rounded rectangle fill.
    pub fn fill_rounded_rect(&mut self, x: f32, y: f32, w: f32, h: f32, radius: f32, color: Color) {
        let r = radius.min(w * 0.5).min(h * 0.5).max(0.0);
        let cx = x + w * 0.5;
        let cy = y + h * 0.5;
        let hx = w * 0.5 - r;
        let hy = h * 0.5 - r;

        let x0 = (x - 1.5).floor().max(0.0) as i32;
        let y0 = (y - 1.5).floor().max(0.0) as i32;
        let x1 = (x + w + 1.5).ceil().min(self.width as f32) as i32;
        let y1 = (y + h + 1.5).ceil().min(self.height as f32) as i32;

        for py in y0..y1 {
            let dy = (py as f32 + 0.5 - cy).abs() - hy;
            for px in x0..x1 {
                let dx = (px as f32 + 0.5 - cx).abs() - hx;
                let dist = dx.max(0.0).hypot(dy.max(0.0)) + dx.max(dy).min(0.0) - r;
                let cov = (0.5 - dist).clamp(0.0, 1.0);
                if cov > 0.0 {
                    self.blend_pixel(px, py, color, cov);
                }
            }
        }
    }

    /// SDF anti-aliased rounded rectangle outline.
    #[allow(clippy::too_many_arguments)]
    pub fn stroke_rounded_rect(
        &mut self,
        x: f32,
        y: f32,
        w: f32,
        h: f32,
        radius: f32,
        thickness: f32,
        color: Color,
    ) {
        let r = radius.min(w * 0.5).min(h * 0.5).max(0.0);
        let cx = x + w * 0.5;
        let cy = y + h * 0.5;
        let hx = w * 0.5 - r;
        let hy = h * 0.5 - r;
        let half_t = thickness * 0.5;

        let pad = half_t + 1.5;
        let x0 = (x - pad).floor().max(0.0) as i32;
        let y0 = (y - pad).floor().max(0.0) as i32;
        let x1 = (x + w + pad).ceil().min(self.width as f32) as i32;
        let y1 = (y + h + pad).ceil().min(self.height as f32) as i32;

        for py in y0..y1 {
            let dy = (py as f32 + 0.5 - cy).abs() - hy;
            for px in x0..x1 {
                let dx = (px as f32 + 0.5 - cx).abs() - hx;
                let dist = (dx.max(0.0).hypot(dy.max(0.0)) + dx.max(dy).min(0.0) - r).abs() - half_t;
                let cov = (0.5 - dist).clamp(0.0, 1.0);
                if cov > 0.0 {
                    self.blend_pixel(px, py, color, cov);
                }
            }
        }
    }

    /// SDF anti-aliased filled convex quad (used for PCB teardrop transitions).
    pub fn fill_convex_quad(&mut self, pts: [(f32, f32); 4], color: Color) {
        let min_x = pts.iter().map(|p| p.0).fold(f32::INFINITY, f32::min);
        let max_x = pts.iter().map(|p| p.0).fold(f32::NEG_INFINITY, f32::max);
        let min_y = pts.iter().map(|p| p.1).fold(f32::INFINITY, f32::min);
        let max_y = pts.iter().map(|p| p.1).fold(f32::NEG_INFINITY, f32::max);
        let x0 = (min_x - 1.5).floor().max(0.0) as i32;
        let y0 = (min_y - 1.5).floor().max(0.0) as i32;
        let x1 = (max_x + 1.5).ceil().min(self.width as f32) as i32;
        let y1 = (max_y + 1.5).ceil().min(self.height as f32) as i32;

        // Compute signed area to normalize winding
        let area2 = (pts[1].0 - pts[0].0) * (pts[2].1 - pts[0].1)
            - (pts[1].1 - pts[0].1) * (pts[2].0 - pts[0].0);
        let sign = if area2 >= 0.0 { 1.0_f32 } else { -1.0_f32 };

        for py in y0..y1 {
            let fy = py as f32 + 0.5;
            for px in x0..x1 {
                let fx = px as f32 + 0.5;
                let mut max_sd = f32::NEG_INFINITY;
                for e in 0..4 {
                    let a = pts[e];
                    let b = pts[(e + 1) % 4];
                    let ex = b.0 - a.0;
                    let ey = b.1 - a.1;
                    let elen = ex.hypot(ey);
                    if elen < 1e-5 {
                        continue;
                    }
                    // Signed distance outside edge (negative inside)
                    let cross = (fx - a.0) * ey - (fy - a.1) * ex;
                    let sd = (cross * sign) / elen;
                    if sd > max_sd {
                        max_sd = sd;
                    }
                }
                let cov = (0.5 - max_sd).clamp(0.0, 1.0);
                if cov > 0.0 {
                    self.blend_pixel(px, py, color, cov);
                }
            }
        }
    }

    /// SDF anti-aliased filled circle.
    pub fn fill_circle(&mut self, cx: f32, cy: f32, radius: f32, color: Color) {
        let x0 = (cx - radius - 1.5).floor().max(0.0) as i32;
        let y0 = (cy - radius - 1.5).floor().max(0.0) as i32;
        let x1 = (cx + radius + 1.5).ceil().min(self.width as f32) as i32;
        let y1 = (cy + radius + 1.5).ceil().min(self.height as f32) as i32;
        for py in y0..y1 {
            let dy = py as f32 + 0.5 - cy;
            for px in x0..x1 {
                let dx = px as f32 + 0.5 - cx;
                let dist = dx.hypot(dy) - radius;
                let cov = (0.5 - dist).clamp(0.0, 1.0);
                if cov > 0.0 {
                    self.blend_pixel(px, py, color, cov);
                }
            }
        }
    }

    /// SDF anti-aliased stroked circle.
    pub fn stroke_circle(&mut self, cx: f32, cy: f32, radius: f32, thickness: f32, color: Color) {
        let half_t = thickness * 0.5;
        let pad = radius + half_t + 1.5;
        let x0 = (cx - pad).floor().max(0.0) as i32;
        let y0 = (cy - pad).floor().max(0.0) as i32;
        let x1 = (cx + pad).ceil().min(self.width as f32) as i32;
        let y1 = (cy + pad).ceil().min(self.height as f32) as i32;
        for py in y0..y1 {
            let dy = py as f32 + 0.5 - cy;
            for px in x0..x1 {
                let dx = px as f32 + 0.5 - cx;
                let dist = (dx.hypot(dy) - radius).abs() - half_t;
                let cov = (0.5 - dist).clamp(0.0, 1.0);
                if cov > 0.0 {
                    self.blend_pixel(px, py, color, cov);
                }
            }
        }
    }

    /// Capsule-SDF anti-aliased thick line segment with round caps (ideal for PCB traces, waveforms & schematics).
    pub fn draw_line(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, thickness: f32, color: Color) {
        let half_t = (thickness * 0.5).max(0.35);
        let pad = half_t + 1.5;
        let min_x = (x0.min(x1) - pad).floor().max(0.0) as i32;
        let min_y = (y0.min(y1) - pad).floor().max(0.0) as i32;
        let max_x = (x0.max(x1) + pad).ceil().min(self.width as f32) as i32;
        let max_y = (y0.max(y1) + pad).ceil().min(self.height as f32) as i32;

        let dx = x1 - x0;
        let dy = y1 - y0;
        let len_sq = dx * dx + dy * dy;

        for py in min_y..max_y {
            let ry = py as f32 + 0.5 - y0;
            for px in min_x..max_x {
                let rx = px as f32 + 0.5 - x0;
                let dist = if len_sq <= 1e-6 {
                    rx.hypot(ry)
                } else {
                    let t = ((rx * dx + ry * dy) / len_sq).clamp(0.0, 1.0);
                    (rx - t * dx).hypot(ry - t * dy)
                };
                let cov = (0.5 - (dist - half_t)).clamp(0.0, 1.0);
                if cov > 0.0 {
                    self.blend_pixel(px, py, color, cov);
                }
            }
        }
    }

    /// Dashed anti-aliased line segment.
    #[allow(clippy::too_many_arguments)]
    pub fn draw_dashed_line(
        &mut self,
        x0: f32,
        y0: f32,
        x1: f32,
        y1: f32,
        thickness: f32,
        dash: f32,
        gap: f32,
        color: Color,
    ) {
        let total = (x1 - x0).hypot(y1 - y0);
        if total < 1e-4 {
            return;
        }
        let ux = (x1 - x0) / total;
        let uy = (y1 - y0) / total;
        let step = (dash + gap).max(1.0);
        let mut d = 0.0;
        while d < total {
            let d_end = (d + dash).min(total);
            self.draw_line(
                x0 + ux * d,
                y0 + uy * d,
                x0 + ux * d_end,
                y0 + uy * d_end,
                thickness,
                color,
            );
            d += step;
        }
    }

    /// Anti-aliased circular arc from `start_deg` to `end_deg`.
    #[allow(clippy::too_many_arguments)]
    pub fn draw_arc(
        &mut self,
        cx: f32,
        cy: f32,
        radius: f32,
        start_deg: f32,
        end_deg: f32,
        thickness: f32,
        color: Color,
    ) {
        let segs = (((end_deg - start_deg).abs() / 10.0).ceil() as usize).clamp(6, 48);
        let mut prev_x = cx + radius * start_deg.to_radians().cos();
        let mut prev_y = cy + radius * start_deg.to_radians().sin();
        for i in 1..=segs {
            let t = i as f32 / segs as f32;
            let ang = (start_deg + t * (end_deg - start_deg)).to_radians();
            let nx = cx + radius * ang.cos();
            let ny = cy + radius * ang.sin();
            self.draw_line(prev_x, prev_y, nx, ny, thickness, color);
            prev_x = nx;
            prev_y = ny;
        }
    }

    /// Filled triangle with 2x2 supersampled anti-aliasing.
    pub fn fill_triangle(&mut self, p0: (f32, f32), p1: (f32, f32), p2: (f32, f32), color: Color) {
        let min_x = p0.0.min(p1.0).min(p2.0).floor().max(0.0) as i32;
        let min_y = p0.1.min(p1.1).min(p2.1).floor().max(0.0) as i32;
        let max_x = p0.0.max(p1.0).max(p2.0).ceil().min(self.width as f32) as i32;
        let max_y = p0.1.max(p1.1).max(p2.1).ceil().min(self.height as f32) as i32;

        let edge = |a: (f32, f32), b: (f32, f32), c: (f32, f32)| -> f32 {
            (c.0 - a.0) * (b.1 - a.1) - (c.1 - a.1) * (b.0 - a.0)
        };
        let area = edge(p0, p1, p2);
        if area.abs() < 1e-6 {
            return;
        }
        let sign = if area > 0.0 { 1.0 } else { -1.0 };

        const OFFSETS: [f32; 2] = [0.25, 0.75];
        for py in min_y..max_y {
            for px in min_x..max_x {
                let mut hits = 0u32;
                for &oy in &OFFSETS {
                    for &ox in &OFFSETS {
                        let pt = (px as f32 + ox, py as f32 + oy);
                        if edge(p0, p1, pt) * sign >= 0.0
                            && edge(p1, p2, pt) * sign >= 0.0
                            && edge(p2, p0, pt) * sign >= 0.0
                        {
                            hits += 1;
                        }
                    }
                }
                if hits > 0 {
                    self.blend_pixel(px, py, color, hits as f32 * 0.25);
                }
            }
        }
    }

    /// Draw crisp CAD vector stroke text at `(x, y)` (top of text baseline box) with arbitrary scale and rotation.
    #[allow(clippy::too_many_arguments)]
    pub fn draw_text(
        &mut self,
        text: &str,
        x: f32,
        y: f32,
        height: f32,
        stroke_w: f32,
        color: Color,
        align: TextAlign,
    ) {
        self.draw_text_rotated(text, x, y, height, stroke_w, color, align, 0.0);
    }

    /// Measure rendered width of text at a given height (pixels).
    pub fn measure_text(text: &str, height: f32) -> f32 {
        let count = text.chars().count();
        if count == 0 {
            return 0.0;
        }
        let adv = height * 0.68;
        (count as f32 - 1.0) * adv + height * 0.56
    }

    /// Draw crisp vector stroke text rotated counter-clockwise by `angle_deg` around `(x, y)`.
    #[allow(clippy::too_many_arguments)]
    pub fn draw_text_rotated(
        &mut self,
        text: &str,
        x: f32,
        y: f32,
        height: f32,
        stroke_w: f32,
        color: Color,
        align: TextAlign,
        angle_deg: f32,
    ) {
        let total_w = Self::measure_text(text, height);
        let start_x = match align {
            TextAlign::Left => 0.0,
            TextAlign::Center => -total_w * 0.5,
            TextAlign::Right => -total_w,
        };
        let rad = angle_deg.to_radians();
        let (sin_a, cos_a) = rad.sin_cos();

        let scale_x = height * 0.14; // Glyph coordinate grid is 0..=4 wide, 0..=6 tall
        let scale_y = height / 6.0;
        let advance = height * 0.68;

        for (ci, ch) in text.chars().enumerate() {
            let ox = start_x + ci as f32 * advance;
            let strokes = glyph_strokes(ch);
            for &(x0, y0, x1, y1) in strokes {
                let lx0 = ox + x0 * scale_x;
                let ly0 = y0 * scale_y;
                let lx1 = ox + x1 * scale_x;
                let ly1 = y1 * scale_y;

                let wx0 = x + lx0 * cos_a - ly0 * sin_a;
                let wy0 = y + lx0 * sin_a + ly0 * cos_a;
                let wx1 = x + lx1 * cos_a - ly1 * sin_a;
                let wy1 = y + lx1 * sin_a + ly1 * cos_a;

                self.draw_line(wx0, wy0, wx1, wy1, stroke_w, color);
            }
        }
    }

    pub fn to_png_bytes(&self) -> Result<Vec<u8>, String> {
        encode_rgba_png(self.width, self.height, &self.data)
    }

    pub fn save_png(&self, path: &Path) -> Result<(), String> {
        save_rgba_png(path, self.width, self.height, &self.data)
    }
}

/// Clean CAD single-line vector stroke glyph table on a 4x6 coordinate grid (y=0 top, y=6 baseline).
fn glyph_strokes(ch: char) -> &'static [(f32, f32, f32, f32)] {
    match ch {
        '0' => &[
            (1.0, 0.0, 3.0, 0.0), (3.0, 0.0, 4.0, 1.0), (4.0, 1.0, 4.0, 5.0),
            (4.0, 5.0, 3.0, 6.0), (3.0, 6.0, 1.0, 6.0), (1.0, 6.0, 0.0, 5.0),
            (0.0, 5.0, 0.0, 1.0), (0.0, 1.0, 1.0, 0.0), (0.6, 5.0, 3.4, 1.0),
        ],
        '1' => &[(1.0, 1.2, 2.2, 0.0), (2.2, 0.0, 2.2, 6.0), (0.8, 6.0, 3.6, 6.0)],
        '2' => &[
            (0.2, 1.2, 1.0, 0.0), (1.0, 0.0, 3.0, 0.0), (3.0, 0.0, 4.0, 1.0),
            (4.0, 1.0, 4.0, 2.2), (4.0, 2.2, 0.0, 6.0), (0.0, 6.0, 4.0, 6.0),
        ],
        '3' => &[
            (0.2, 0.8, 1.0, 0.0), (1.0, 0.0, 3.0, 0.0), (3.0, 0.0, 4.0, 1.0),
            (4.0, 1.0, 4.0, 2.0), (4.0, 2.0, 2.8, 3.0), (1.4, 3.0, 2.8, 3.0),
            (2.8, 3.0, 4.0, 4.0), (4.0, 4.0, 4.0, 5.0), (4.0, 5.0, 3.0, 6.0),
            (3.0, 6.0, 1.0, 6.0), (1.0, 6.0, 0.2, 5.2),
        ],
        '4' => &[(3.2, 6.0, 3.2, 0.0), (3.2, 0.0, 0.0, 4.0), (0.0, 4.0, 4.0, 4.0)],
        '5' => &[
            (3.8, 0.0, 0.2, 0.0), (0.2, 0.0, 0.2, 2.8), (0.2, 2.8, 3.0, 2.8),
            (3.0, 2.8, 4.0, 3.8), (4.0, 3.8, 4.0, 5.0), (4.0, 5.0, 3.0, 6.0),
            (3.0, 6.0, 1.0, 6.0), (1.0, 6.0, 0.2, 5.2),
        ],
        '6' => &[
            (3.6, 0.6, 2.8, 0.0), (2.8, 0.0, 1.2, 0.0), (1.2, 0.0, 0.0, 1.5),
            (0.0, 1.5, 0.0, 5.0), (0.0, 5.0, 1.0, 6.0), (1.0, 6.0, 3.0, 6.0),
            (3.0, 6.0, 4.0, 5.0), (4.0, 5.0, 4.0, 3.8), (4.0, 3.8, 3.0, 2.8),
            (3.0, 2.8, 0.0, 2.8),
        ],
        '7' => &[(0.0, 0.0, 4.0, 0.0), (4.0, 0.0, 1.4, 6.0)],
        '8' => &[
            (1.0, 0.0, 3.0, 0.0), (3.0, 0.0, 3.8, 0.8), (3.8, 0.8, 3.8, 2.2),
            (3.8, 2.2, 3.0, 3.0), (3.0, 3.0, 1.0, 3.0), (1.0, 3.0, 0.2, 2.2),
            (0.2, 2.2, 0.2, 0.8), (0.2, 0.8, 1.0, 0.0), (1.0, 3.0, 0.0, 4.0),
            (0.0, 4.0, 0.0, 5.0), (0.0, 5.0, 1.0, 6.0), (1.0, 6.0, 3.0, 6.0),
            (3.0, 6.0, 4.0, 5.0), (4.0, 5.0, 4.0, 4.0), (4.0, 4.0, 3.0, 3.0),
        ],
        '9' => &[
            (0.4, 5.4, 1.2, 6.0), (1.2, 6.0, 2.8, 6.0), (2.8, 6.0, 4.0, 4.5),
            (4.0, 4.5, 4.0, 1.0), (4.0, 1.0, 3.0, 0.0), (3.0, 0.0, 1.0, 0.0),
            (1.0, 0.0, 0.0, 1.0), (0.0, 1.0, 0.0, 2.2), (0.0, 2.2, 1.0, 3.2),
            (1.0, 3.2, 4.0, 3.2),
        ],
        'A' => &[(0.0, 6.0, 2.0, 0.0), (2.0, 0.0, 4.0, 6.0), (0.7, 4.0, 3.3, 4.0)],
        'B' => &[
            (0.0, 0.0, 0.0, 6.0), (0.0, 0.0, 2.8, 0.0), (2.8, 0.0, 3.8, 0.9),
            (3.8, 0.9, 3.8, 2.1), (3.8, 2.1, 2.8, 3.0), (0.0, 3.0, 2.8, 3.0),
            (2.8, 3.0, 4.0, 4.0), (4.0, 4.0, 4.0, 5.1), (4.0, 5.1, 3.0, 6.0),
            (3.0, 6.0, 0.0, 6.0),
        ],
        'C' => &[
            (3.8, 1.0, 2.8, 0.0), (2.8, 0.0, 1.2, 0.0), (1.2, 0.0, 0.0, 1.2),
            (0.0, 1.2, 0.0, 4.8), (0.0, 4.8, 1.2, 6.0), (1.2, 6.0, 2.8, 6.0),
            (2.8, 6.0, 3.8, 5.0),
        ],
        'D' => &[
            (0.0, 0.0, 0.0, 6.0), (0.0, 0.0, 2.4, 0.0), (2.4, 0.0, 4.0, 1.5),
            (4.0, 1.5, 4.0, 4.5), (4.0, 4.5, 2.4, 6.0), (2.4, 6.0, 0.0, 6.0),
        ],
        'E' => &[(0.0, 0.0, 0.0, 6.0), (0.0, 0.0, 3.8, 0.0), (0.0, 3.0, 3.0, 3.0), (0.0, 6.0, 3.8, 6.0)],
        'F' => &[(0.0, 0.0, 0.0, 6.0), (0.0, 0.0, 3.8, 0.0), (0.0, 3.0, 3.0, 3.0)],
        'G' => &[
            (3.8, 1.0, 2.8, 0.0), (2.8, 0.0, 1.2, 0.0), (1.2, 0.0, 0.0, 1.2),
            (0.0, 1.2, 0.0, 4.8), (0.0, 4.8, 1.2, 6.0), (1.2, 6.0, 3.0, 6.0),
            (3.0, 6.0, 4.0, 5.0), (4.0, 5.0, 4.0, 3.2), (4.0, 3.2, 2.2, 3.2),
        ],
        'H' => &[(0.0, 0.0, 0.0, 6.0), (4.0, 0.0, 4.0, 6.0), (0.0, 3.0, 4.0, 3.0)],
        'I' => &[(0.8, 0.0, 3.2, 0.0), (2.0, 0.0, 2.0, 6.0), (0.8, 6.0, 3.2, 6.0)],
        'J' => &[
            (1.2, 0.0, 3.8, 0.0), (3.2, 0.0, 3.2, 4.8), (3.2, 4.8, 2.2, 6.0),
            (2.2, 6.0, 1.0, 6.0), (1.0, 6.0, 0.0, 4.8),
        ],
        'K' => &[(0.0, 0.0, 0.0, 6.0), (3.8, 0.0, 0.0, 3.4), (1.2, 2.4, 4.0, 6.0)],
        'L' => &[(0.2, 0.0, 0.2, 6.0), (0.2, 6.0, 3.8, 6.0)],
        'M' => &[(0.0, 6.0, 0.0, 0.0), (0.0, 0.0, 2.0, 3.4), (2.0, 3.4, 4.0, 0.0), (4.0, 0.0, 4.0, 6.0)],
        'N' => &[(0.0, 6.0, 0.0, 0.0), (0.0, 0.0, 4.0, 6.0), (4.0, 6.0, 4.0, 0.0)],
        'O' => &[
            (1.0, 0.0, 3.0, 0.0), (3.0, 0.0, 4.0, 1.2), (4.0, 1.2, 4.0, 4.8),
            (4.0, 4.8, 3.0, 6.0), (3.0, 6.0, 1.0, 6.0), (1.0, 6.0, 0.0, 4.8),
            (0.0, 4.8, 0.0, 1.2), (0.0, 1.2, 1.0, 0.0),
        ],
        'P' => &[
            (0.0, 6.0, 0.0, 0.0), (0.0, 0.0, 3.0, 0.0), (3.0, 0.0, 4.0, 1.0),
            (4.0, 1.0, 4.0, 2.2), (4.0, 2.2, 3.0, 3.2), (3.0, 3.2, 0.0, 3.2),
        ],
        'Q' => &[
            (1.0, 0.0, 3.0, 0.0), (3.0, 0.0, 4.0, 1.2), (4.0, 1.2, 4.0, 4.8),
            (4.0, 4.8, 3.0, 6.0), (3.0, 6.0, 1.0, 6.0), (1.0, 6.0, 0.0, 4.8),
            (0.0, 4.8, 0.0, 1.2), (0.0, 1.2, 1.0, 0.0), (2.4, 4.4, 4.2, 6.2),
        ],
        'R' => &[
            (0.0, 6.0, 0.0, 0.0), (0.0, 0.0, 3.0, 0.0), (3.0, 0.0, 4.0, 1.0),
            (4.0, 1.0, 4.0, 2.2), (4.0, 2.2, 3.0, 3.2), (3.0, 3.2, 0.0, 3.2),
            (2.0, 3.2, 4.0, 6.0),
        ],
        'S' => &[
            (3.8, 0.8, 2.8, 0.0), (2.8, 0.0, 1.0, 0.0), (1.0, 0.0, 0.0, 1.0),
            (0.0, 1.0, 0.0, 2.0), (0.0, 2.0, 1.0, 2.8), (1.0, 2.8, 3.0, 3.2),
            (3.0, 3.2, 4.0, 4.0), (4.0, 4.0, 4.0, 5.0), (4.0, 5.0, 3.0, 6.0),
            (3.0, 6.0, 1.0, 6.0), (1.0, 6.0, 0.0, 5.2),
        ],
        'T' => &[(0.0, 0.0, 4.0, 0.0), (2.0, 0.0, 2.0, 6.0)],
        'U' => &[
            (0.0, 0.0, 0.0, 4.8), (0.0, 4.8, 1.2, 6.0), (1.2, 6.0, 2.8, 6.0),
            (2.8, 6.0, 4.0, 4.8), (4.0, 4.8, 4.0, 0.0),
        ],
        'V' => &[(0.0, 0.0, 2.0, 6.0), (2.0, 6.0, 4.0, 0.0)],
        'W' => &[(0.0, 0.0, 0.8, 6.0), (0.8, 6.0, 2.0, 2.6), (2.0, 2.6, 3.2, 6.0), (3.2, 6.0, 4.0, 0.0)],
        'X' => &[(0.0, 0.0, 4.0, 6.0), (4.0, 0.0, 0.0, 6.0)],
        'Y' => &[(0.0, 0.0, 2.0, 3.0), (4.0, 0.0, 2.0, 3.0), (2.0, 3.0, 2.0, 6.0)],
        'Z' => &[(0.0, 0.0, 4.0, 0.0), (4.0, 0.0, 0.0, 6.0), (0.0, 6.0, 4.0, 6.0)],
        'a' => &[
            (0.6, 2.4, 2.8, 2.4), (2.8, 2.4, 3.6, 3.2), (3.6, 3.2, 3.6, 6.0),
            (3.6, 4.0, 1.0, 4.0), (1.0, 4.0, 0.2, 4.8), (0.2, 4.8, 0.2, 5.2),
            (0.2, 5.2, 1.0, 6.0), (1.0, 6.0, 3.6, 6.0),
        ],
        'b' => &[
            (0.2, 0.0, 0.2, 6.0), (0.2, 3.0, 1.2, 2.2), (1.2, 2.2, 2.8, 2.2),
            (2.8, 2.2, 3.8, 3.2), (3.8, 3.2, 3.8, 5.0), (3.8, 5.0, 2.8, 6.0),
            (2.8, 6.0, 1.2, 6.0), (1.2, 6.0, 0.2, 5.2),
        ],
        'c' => &[
            (3.6, 3.0, 2.8, 2.2), (2.8, 2.2, 1.2, 2.2), (1.2, 2.2, 0.2, 3.2),
            (0.2, 3.2, 0.2, 5.0), (0.2, 5.0, 1.2, 6.0), (1.2, 6.0, 2.8, 6.0),
            (2.8, 6.0, 3.6, 5.2),
        ],
        'd' => &[
            (3.8, 0.0, 3.8, 6.0), (3.8, 3.0, 2.8, 2.2), (2.8, 2.2, 1.2, 2.2),
            (1.2, 2.2, 0.2, 3.2), (0.2, 3.2, 0.2, 5.0), (0.2, 5.0, 1.2, 6.0),
            (1.2, 6.0, 2.8, 6.0), (2.8, 6.0, 3.8, 5.2),
        ],
        'e' => &[
            (0.2, 4.0, 3.8, 4.0), (3.8, 4.0, 3.8, 3.2), (3.8, 3.2, 2.8, 2.2),
            (2.8, 2.2, 1.2, 2.2), (1.2, 2.2, 0.2, 3.2), (0.2, 3.2, 0.2, 5.0),
            (0.2, 5.0, 1.2, 6.0), (1.2, 6.0, 3.2, 6.0),
        ],
        'f' => &[(3.4, 0.4, 2.6, 0.0), (2.6, 0.0, 1.8, 0.8), (1.8, 0.8, 1.8, 6.0), (0.6, 2.6, 3.2, 2.6)],
        'g' => &[
            (3.8, 2.2, 3.8, 6.8), (3.8, 6.8, 2.8, 7.6), (2.8, 7.6, 1.0, 7.6),
            (3.8, 3.0, 2.8, 2.2), (2.8, 2.2, 1.2, 2.2), (1.2, 2.2, 0.2, 3.2),
            (0.2, 3.2, 0.2, 4.8), (0.2, 4.8, 1.2, 5.8), (1.2, 5.8, 2.8, 5.8),
            (2.8, 5.8, 3.8, 5.0),
        ],
        'h' => &[
            (0.2, 0.0, 0.2, 6.0), (0.2, 3.2, 1.2, 2.2), (1.2, 2.2, 2.8, 2.2),
            (2.8, 2.2, 3.8, 3.2), (3.8, 3.2, 3.8, 6.0),
        ],
        'i' => &[(2.0, 0.5, 2.0, 0.8), (2.0, 2.2, 2.0, 6.0)],
        'j' => &[(2.6, 0.5, 2.6, 0.8), (2.6, 2.2, 2.6, 6.8), (2.6, 6.8, 1.6, 7.5), (1.6, 7.5, 0.6, 7.0)],
        'k' => &[(0.2, 0.0, 0.2, 6.0), (3.6, 2.2, 0.2, 4.4), (1.4, 3.6, 3.8, 6.0)],
        'l' => &[(1.6, 0.0, 1.6, 5.4), (1.6, 5.4, 2.4, 6.0)],
        'm' => &[
            (0.0, 2.2, 0.0, 6.0), (0.0, 3.0, 0.8, 2.2), (0.8, 2.2, 1.6, 2.2),
            (1.6, 2.2, 2.0, 3.0), (2.0, 3.0, 2.0, 6.0), (2.0, 3.0, 2.6, 2.2),
            (2.6, 2.2, 3.4, 2.2), (3.4, 2.2, 4.0, 3.0), (4.0, 3.0, 4.0, 6.0),
        ],
        'n' => &[
            (0.2, 2.2, 0.2, 6.0), (0.2, 3.2, 1.2, 2.2), (1.2, 2.2, 2.8, 2.2),
            (2.8, 2.2, 3.8, 3.2), (3.8, 3.2, 3.8, 6.0),
        ],
        'o' => &[
            (1.2, 2.2, 2.8, 2.2), (2.8, 2.2, 3.8, 3.2), (3.8, 3.2, 3.8, 5.0),
            (3.8, 5.0, 2.8, 6.0), (2.8, 6.0, 1.2, 6.0), (1.2, 6.0, 0.2, 5.0),
            (0.2, 5.0, 0.2, 3.2), (0.2, 3.2, 1.2, 2.2),
        ],
        'p' => &[
            (0.2, 2.2, 0.2, 7.6), (0.2, 3.0, 1.2, 2.2), (1.2, 2.2, 2.8, 2.2),
            (2.8, 2.2, 3.8, 3.2), (3.8, 3.2, 3.8, 5.0), (3.8, 5.0, 2.8, 6.0),
            (2.8, 6.0, 1.2, 6.0), (1.2, 6.0, 0.2, 5.2),
        ],
        'q' => &[
            (3.8, 2.2, 3.8, 7.6), (3.8, 3.0, 2.8, 2.2), (2.8, 2.2, 1.2, 2.2),
            (1.2, 2.2, 0.2, 3.2), (0.2, 3.2, 0.2, 5.0), (0.2, 5.0, 1.2, 6.0),
            (1.2, 6.0, 2.8, 6.0), (2.8, 6.0, 3.8, 5.2),
        ],
        'r' => &[(0.4, 2.2, 0.4, 6.0), (0.4, 3.4, 1.6, 2.2), (1.6, 2.2, 3.4, 2.2)],
        's' => &[
            (3.6, 2.8, 2.8, 2.2), (2.8, 2.2, 1.0, 2.2), (1.0, 2.2, 0.2, 2.9),
            (0.2, 2.9, 0.2, 3.5), (0.2, 3.5, 1.0, 4.0), (1.0, 4.0, 3.0, 4.2),
            (3.0, 4.2, 3.8, 4.8), (3.8, 4.8, 3.8, 5.3), (3.8, 5.3, 3.0, 6.0),
            (3.0, 6.0, 1.0, 6.0), (1.0, 6.0, 0.2, 5.4),
        ],
        't' => &[(1.6, 0.4, 1.6, 5.2), (1.6, 5.2, 2.4, 6.0), (2.4, 6.0, 3.4, 6.0), (0.4, 2.2, 3.2, 2.2)],
        'u' => &[
            (0.2, 2.2, 0.2, 5.0), (0.2, 5.0, 1.2, 6.0), (1.2, 6.0, 2.6, 6.0),
            (2.6, 6.0, 3.8, 5.0), (3.8, 2.2, 3.8, 6.0),
        ],
        'v' => &[(0.2, 2.2, 2.0, 6.0), (2.0, 6.0, 3.8, 2.2)],
        'w' => &[(0.0, 2.2, 0.8, 6.0), (0.8, 6.0, 2.0, 3.4), (2.0, 3.4, 3.2, 6.0), (3.2, 6.0, 4.0, 2.2)],
        'x' => &[(0.2, 2.2, 3.8, 6.0), (3.8, 2.2, 0.2, 6.0)],
        'y' => &[(0.2, 2.2, 2.0, 6.0), (3.8, 2.2, 1.2, 7.6)],
        'z' => &[(0.2, 2.2, 3.8, 2.2), (3.8, 2.2, 0.2, 6.0), (0.2, 6.0, 3.8, 6.0)],
        '.' => &[(1.8, 5.6, 2.2, 6.0)],
        ',' => &[(2.2, 5.4, 1.4, 7.0)],
        ':' => &[(1.9, 1.8, 2.1, 2.1), (1.9, 4.9, 2.1, 5.2)],
        ';' => &[(1.9, 1.8, 2.1, 2.1), (2.1, 5.0, 1.4, 6.6)],
        '-' => &[(0.4, 3.2, 3.6, 3.2)],
        '+' => &[(0.4, 3.2, 3.6, 3.2), (2.0, 1.6, 2.0, 4.8)],
        '=' => &[(0.4, 2.3, 3.6, 2.3), (0.4, 4.1, 3.6, 4.1)],
        '_' => &[(0.0, 6.2, 4.0, 6.2)],
        '/' => &[(0.4, 6.0, 3.6, 0.0)],
        '\\' => &[(0.4, 0.0, 3.6, 6.0)],
        '|' => &[(2.0, 0.0, 2.0, 6.0)],
        '(' => &[(2.8, 0.0, 1.6, 1.4), (1.6, 1.4, 1.6, 4.6), (1.6, 4.6, 2.8, 6.0)],
        ')' => &[(1.2, 0.0, 2.4, 1.4), (2.4, 1.4, 2.4, 4.6), (2.4, 4.6, 1.2, 6.0)],
        '[' => &[(2.8, 0.0, 1.2, 0.0), (1.2, 0.0, 1.2, 6.0), (1.2, 6.0, 2.8, 6.0)],
        ']' => &[(1.2, 0.0, 2.8, 0.0), (2.8, 0.0, 2.8, 6.0), (2.8, 6.0, 1.2, 6.0)],
        '<' => &[(3.2, 1.2, 0.6, 3.0), (0.6, 3.0, 3.2, 4.8)],
        '>' => &[(0.8, 1.2, 3.4, 3.0), (3.4, 3.0, 0.8, 4.8)],
        '%' => &[
            (0.4, 5.8, 3.6, 0.2), (0.6, 0.6, 1.4, 0.6), (1.4, 0.6, 1.4, 1.4),
            (1.4, 1.4, 0.6, 1.4), (0.6, 1.4, 0.6, 0.6), (2.6, 4.6, 3.4, 4.6),
            (3.4, 4.6, 3.4, 5.4), (3.4, 5.4, 2.6, 5.4), (2.6, 5.4, 2.6, 4.6),
        ],
        '°' => &[(1.2, 0.2, 2.6, 0.2), (2.6, 0.2, 2.6, 1.6), (2.6, 1.6, 1.2, 1.6), (1.2, 1.6, 1.2, 0.2)],
        'µ' | 'μ' => &[
            (0.4, 2.2, 0.4, 7.6), (0.4, 5.0, 1.4, 6.0), (1.4, 6.0, 2.6, 6.0),
            (2.6, 6.0, 3.6, 5.0), (3.6, 2.2, 3.6, 6.0),
        ],
        'Ω' => &[
            (0.0, 6.0, 1.3, 6.0), (1.3, 6.0, 1.3, 5.0), (1.3, 5.0, 0.2, 3.6),
            (0.2, 3.6, 0.2, 1.4), (0.2, 1.4, 1.4, 0.0), (1.4, 0.0, 2.6, 0.0),
            (2.6, 0.0, 3.8, 1.4), (3.8, 1.4, 3.8, 3.6), (3.8, 3.6, 2.7, 5.0),
            (2.7, 5.0, 2.7, 6.0), (2.7, 6.0, 4.0, 6.0),
        ],
        '→' => &[(0.0, 3.0, 3.8, 3.0), (2.6, 1.8, 3.8, 3.0), (2.6, 4.2, 3.8, 3.0)],
        '!' => &[(2.0, 0.0, 2.0, 4.2), (2.0, 5.5, 2.0, 5.9)],
        '#' => &[(1.2, 0.4, 0.8, 5.6), (3.2, 0.4, 2.8, 5.6), (0.2, 2.0, 3.8, 2.0), (0.2, 4.2, 3.8, 4.2)],
        '@' => &[
            (3.4, 5.6, 2.6, 6.0), (2.6, 6.0, 1.2, 6.0), (1.2, 6.0, 0.2, 5.0),
            (0.2, 5.0, 0.2, 1.4), (0.2, 1.4, 1.2, 0.4), (1.2, 0.4, 2.8, 0.4),
            (2.8, 0.4, 3.8, 1.4), (3.8, 1.4, 3.8, 3.8), (3.8, 3.8, 3.2, 4.4),
            (3.2, 4.4, 2.6, 4.0), (2.6, 4.0, 2.6, 2.0), (2.6, 2.0, 1.6, 2.0),
            (1.6, 2.0, 1.1, 2.6), (1.1, 2.6, 1.1, 3.8), (1.1, 3.8, 1.6, 4.4),
            (1.6, 4.4, 2.6, 4.0),
        ],
        '~' => &[(0.2, 3.4, 1.1, 2.4), (1.1, 2.4, 2.0, 3.0), (2.0, 3.0, 2.9, 3.6), (2.9, 3.6, 3.8, 2.6)],
        '*' => &[(2.0, 1.0, 2.0, 4.6), (0.5, 1.9, 3.5, 3.7), (0.5, 3.7, 3.5, 1.9)],
        '?' => &[
            (0.6, 1.2, 1.4, 0.2), (1.4, 0.2, 2.8, 0.2), (2.8, 0.2, 3.6, 1.0),
            (3.6, 1.0, 3.6, 2.0), (3.6, 2.0, 2.0, 3.2), (2.0, 3.2, 2.0, 4.3),
            (2.0, 5.5, 2.0, 5.9),
        ],
        '&' => &[
            (3.8, 6.0, 1.0, 2.4), (1.0, 2.4, 1.0, 1.0), (1.0, 1.0, 1.8, 0.2),
            (1.8, 0.2, 2.6, 0.2), (2.6, 0.2, 3.2, 1.0), (3.2, 1.0, 3.2, 1.8),
            (3.2, 1.8, 0.4, 3.8), (0.4, 3.8, 0.4, 5.2), (0.4, 5.2, 1.4, 6.0),
            (1.4, 6.0, 2.6, 6.0), (2.6, 6.0, 3.8, 4.2),
        ],
        '\'' => &[(2.0, 0.2, 1.8, 1.6)],
        _ => &[],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_canvas_drawing_and_png_encoding() {
        let mut c = Canvas::new(200, 120, Color::rgb(12, 18, 26));
        c.fill_rounded_rect(10.0, 10.0, 180.0, 100.0, 8.0, Color::rgb(20, 90, 50));
        c.draw_line(20.0, 20.0, 180.0, 100.0, 3.0, Color::rgb(255, 210, 60));
        c.fill_circle(100.0, 60.0, 12.0, Color::rgb(212, 175, 55));
        c.draw_text("kirch 10kΩ 3.3V", 100.0, 50.0, 14.0, 1.5, Color::rgb(255, 255, 255), TextAlign::Center);
        let bytes = c.to_png_bytes().unwrap();
        assert!(bytes.len() > 100);
        assert_eq!(&bytes[0..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
    }
}
