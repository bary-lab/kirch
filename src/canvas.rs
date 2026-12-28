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
            for &[x0, y0, x1, y1] in strokes {
                let lx0 = ox + (x0 as f32) * 0.1 * scale_x;
                let ly0 = (y0 as f32) * 0.1 * scale_y;
                let lx1 = ox + (x1 as f32) * 0.1 * scale_x;
                let ly1 = (y1 as f32) * 0.1 * scale_y;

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
fn glyph_strokes(ch: char) -> &'static [[u8; 4]] {
    match ch {
        '0' => &[
            [10,0,30,0], [30,0,40,10], [40,10,40,50],
            [40,50,30,60], [30,60,10,60], [10,60,0,50],
            [0,50,0,10], [0,10,10,0], [6,50,34,10],
        ],
        '1' => &[[10,12,22,0], [22,0,22,60], [8,60,36,60]],
        '2' => &[
            [2,12,10,0], [10,0,30,0], [30,0,40,10],
            [40,10,40,22], [40,22,0,60], [0,60,40,60],
        ],
        '3' => &[
            [2,8,10,0], [10,0,30,0], [30,0,40,10],
            [40,10,40,20], [40,20,28,30], [14,30,28,30],
            [28,30,40,40], [40,40,40,50], [40,50,30,60],
            [30,60,10,60], [10,60,2,52],
        ],
        '4' => &[[32,60,32,0], [32,0,0,40], [0,40,40,40]],
        '5' => &[
            [38,0,2,0], [2,0,2,28], [2,28,30,28],
            [30,28,40,38], [40,38,40,50], [40,50,30,60],
            [30,60,10,60], [10,60,2,52],
        ],
        '6' => &[
            [36,6,28,0], [28,0,12,0], [12,0,0,15],
            [0,15,0,50], [0,50,10,60], [10,60,30,60],
            [30,60,40,50], [40,50,40,38], [40,38,30,28],
            [30,28,0,28],
        ],
        '7' => &[[0,0,40,0], [40,0,14,60]],
        '8' => &[
            [10,0,30,0], [30,0,38,8], [38,8,38,22],
            [38,22,30,30], [30,30,10,30], [10,30,2,22],
            [2,22,2,8], [2,8,10,0], [10,30,0,40],
            [0,40,0,50], [0,50,10,60], [10,60,30,60],
            [30,60,40,50], [40,50,40,40], [40,40,30,30],
        ],
        '9' => &[
            [4,54,12,60], [12,60,28,60], [28,60,40,45],
            [40,45,40,10], [40,10,30,0], [30,0,10,0],
            [10,0,0,10], [0,10,0,22], [0,22,10,32],
            [10,32,40,32],
        ],
        'A' => &[[0,60,20,0], [20,0,40,60], [7,40,33,40]],
        'B' => &[
            [0,0,0,60], [0,0,28,0], [28,0,38,9],
            [38,9,38,21], [38,21,28,30], [0,30,28,30],
            [28,30,40,40], [40,40,40,51], [40,51,30,60],
            [30,60,0,60],
        ],
        'C' => &[
            [38,10,28,0], [28,0,12,0], [12,0,0,12],
            [0,12,0,48], [0,48,12,60], [12,60,28,60],
            [28,60,38,50],
        ],
        'D' => &[
            [0,0,0,60], [0,0,24,0], [24,0,40,15],
            [40,15,40,45], [40,45,24,60], [24,60,0,60],
        ],
        'E' => &[[0,0,0,60], [0,0,38,0], [0,30,30,30], [0,60,38,60]],
        'F' => &[[0,0,0,60], [0,0,38,0], [0,30,30,30]],
        'G' => &[
            [38,10,28,0], [28,0,12,0], [12,0,0,12],
            [0,12,0,48], [0,48,12,60], [12,60,30,60],
            [30,60,40,50], [40,50,40,32], [40,32,22,32],
        ],
        'H' => &[[0,0,0,60], [40,0,40,60], [0,30,40,30]],
        'I' => &[[8,0,32,0], [20,0,20,60], [8,60,32,60]],
        'J' => &[
            [12,0,38,0], [32,0,32,48], [32,48,22,60],
            [22,60,10,60], [10,60,0,48],
        ],
        'K' => &[[0,0,0,60], [38,0,0,34], [12,24,40,60]],
        'L' => &[[2,0,2,60], [2,60,38,60]],
        'M' => &[[0,60,0,0], [0,0,20,34], [20,34,40,0], [40,0,40,60]],
        'N' => &[[0,60,0,0], [0,0,40,60], [40,60,40,0]],
        'O' => &[
            [10,0,30,0], [30,0,40,12], [40,12,40,48],
            [40,48,30,60], [30,60,10,60], [10,60,0,48],
            [0,48,0,12], [0,12,10,0],
        ],
        'P' => &[
            [0,60,0,0], [0,0,30,0], [30,0,40,10],
            [40,10,40,22], [40,22,30,32], [30,32,0,32],
        ],
        'Q' => &[
            [10,0,30,0], [30,0,40,12], [40,12,40,48],
            [40,48,30,60], [30,60,10,60], [10,60,0,48],
            [0,48,0,12], [0,12,10,0], [24,44,42,62],
        ],
        'R' => &[
            [0,60,0,0], [0,0,30,0], [30,0,40,10],
            [40,10,40,22], [40,22,30,32], [30,32,0,32],
            [20,32,40,60],
        ],
        'S' => &[
            [38,8,28,0], [28,0,10,0], [10,0,0,10],
            [0,10,0,20], [0,20,10,28], [10,28,30,32],
            [30,32,40,40], [40,40,40,50], [40,50,30,60],
            [30,60,10,60], [10,60,0,52],
        ],
        'T' => &[[0,0,40,0], [20,0,20,60]],
        'U' => &[
            [0,0,0,48], [0,48,12,60], [12,60,28,60],
            [28,60,40,48], [40,48,40,0],
        ],
        'V' => &[[0,0,20,60], [20,60,40,0]],
        'W' => &[[0,0,8,60], [8,60,20,26], [20,26,32,60], [32,60,40,0]],
        'X' => &[[0,0,40,60], [40,0,0,60]],
        'Y' => &[[0,0,20,30], [40,0,20,30], [20,30,20,60]],
        'Z' => &[[0,0,40,0], [40,0,0,60], [0,60,40,60]],
        'a' => &[
            [6,24,28,24], [28,24,36,32], [36,32,36,60],
            [36,40,10,40], [10,40,2,48], [2,48,2,52],
            [2,52,10,60], [10,60,36,60],
        ],
        'b' => &[
            [2,0,2,60], [2,30,12,22], [12,22,28,22],
            [28,22,38,32], [38,32,38,50], [38,50,28,60],
            [28,60,12,60], [12,60,2,52],
        ],
        'c' => &[
            [36,30,28,22], [28,22,12,22], [12,22,2,32],
            [2,32,2,50], [2,50,12,60], [12,60,28,60],
            [28,60,36,52],
        ],
        'd' => &[
            [38,0,38,60], [38,30,28,22], [28,22,12,22],
            [12,22,2,32], [2,32,2,50], [2,50,12,60],
            [12,60,28,60], [28,60,38,52],
        ],
        'e' => &[
            [2,40,38,40], [38,40,38,32], [38,32,28,22],
            [28,22,12,22], [12,22,2,32], [2,32,2,50],
            [2,50,12,60], [12,60,32,60],
        ],
        'f' => &[[34,4,26,0], [26,0,18,8], [18,8,18,60], [6,26,32,26]],
        'g' => &[
            [38,22,38,68], [38,68,28,76], [28,76,10,76],
            [38,30,28,22], [28,22,12,22], [12,22,2,32],
            [2,32,2,48], [2,48,12,58], [12,58,28,58],
            [28,58,38,50],
        ],
        'h' => &[
            [2,0,2,60], [2,32,12,22], [12,22,28,22],
            [28,22,38,32], [38,32,38,60],
        ],
        'i' => &[[20,5,20,8], [20,22,20,60]],
        'j' => &[[26,5,26,8], [26,22,26,68], [26,68,16,75], [16,75,6,70]],
        'k' => &[[2,0,2,60], [36,22,2,44], [14,36,38,60]],
        'l' => &[[16,0,16,54], [16,54,24,60]],
        'm' => &[
            [0,22,0,60], [0,30,8,22], [8,22,16,22],
            [16,22,20,30], [20,30,20,60], [20,30,26,22],
            [26,22,34,22], [34,22,40,30], [40,30,40,60],
        ],
        'n' => &[
            [2,22,2,60], [2,32,12,22], [12,22,28,22],
            [28,22,38,32], [38,32,38,60],
        ],
        'o' => &[
            [12,22,28,22], [28,22,38,32], [38,32,38,50],
            [38,50,28,60], [28,60,12,60], [12,60,2,50],
            [2,50,2,32], [2,32,12,22],
        ],
        'p' => &[
            [2,22,2,76], [2,30,12,22], [12,22,28,22],
            [28,22,38,32], [38,32,38,50], [38,50,28,60],
            [28,60,12,60], [12,60,2,52],
        ],
        'q' => &[
            [38,22,38,76], [38,30,28,22], [28,22,12,22],
            [12,22,2,32], [2,32,2,50], [2,50,12,60],
            [12,60,28,60], [28,60,38,52],
        ],
        'r' => &[[4,22,4,60], [4,34,16,22], [16,22,34,22]],
        's' => &[
            [36,28,28,22], [28,22,10,22], [10,22,2,29],
            [2,29,2,35], [2,35,10,40], [10,40,30,42],
            [30,42,38,48], [38,48,38,53], [38,53,30,60],
            [30,60,10,60], [10,60,2,54],
        ],
        't' => &[[16,4,16,52], [16,52,24,60], [24,60,34,60], [4,22,32,22]],
        'u' => &[
            [2,22,2,50], [2,50,12,60], [12,60,26,60],
            [26,60,38,50], [38,22,38,60],
        ],
        'v' => &[[2,22,20,60], [20,60,38,22]],
        'w' => &[[0,22,8,60], [8,60,20,34], [20,34,32,60], [32,60,40,22]],
        'x' => &[[2,22,38,60], [38,22,2,60]],
        'y' => &[[2,22,20,60], [38,22,12,76]],
        'z' => &[[2,22,38,22], [38,22,2,60], [2,60,38,60]],
        '.' => &[[18,56,22,60]],
        ',' => &[[22,54,14,70]],
        ':' => &[[19,18,21,21], [19,49,21,52]],
        ';' => &[[19,18,21,21], [21,50,14,66]],
        '-' => &[[4,32,36,32]],
        '+' => &[[4,32,36,32], [20,16,20,48]],
        '=' => &[[4,23,36,23], [4,41,36,41]],
        '_' => &[[0,62,40,62]],
        '/' => &[[4,60,36,0]],
        '\\' => &[[4,0,36,60]],
        '|' => &[[20,0,20,60]],
        '(' => &[[28,0,16,14], [16,14,16,46], [16,46,28,60]],
        ')' => &[[12,0,24,14], [24,14,24,46], [24,46,12,60]],
        '[' => &[[28,0,12,0], [12,0,12,60], [12,60,28,60]],
        ']' => &[[12,0,28,0], [28,0,28,60], [28,60,12,60]],
        '<' => &[[32,12,6,30], [6,30,32,48]],
        '>' => &[[8,12,34,30], [34,30,8,48]],
        '%' => &[
            [4,58,36,2], [6,6,14,6], [14,6,14,14],
            [14,14,6,14], [6,14,6,6], [26,46,34,46],
            [34,46,34,54], [34,54,26,54], [26,54,26,46],
        ],
        '°' => &[[12,2,26,2], [26,2,26,16], [26,16,12,16], [12,16,12,2]],
        'µ' | 'μ' => &[
            [4,22,4,76], [4,50,14,60], [14,60,26,60],
            [26,60,36,50], [36,22,36,60],
        ],
        'Ω' => &[
            [0,60,13,60], [13,60,13,50], [13,50,2,36],
            [2,36,2,14], [2,14,14,0], [14,0,26,0],
            [26,0,38,14], [38,14,38,36], [38,36,27,50],
            [27,50,27,60], [27,60,40,60],
        ],
        '→' => &[[0,30,38,30], [26,18,38,30], [26,42,38,30]],
        '!' => &[[20,0,20,42], [20,55,20,59]],
        '#' => &[[12,4,8,56], [32,4,28,56], [2,20,38,20], [2,42,38,42]],
        '@' => &[
            [34,56,26,60], [26,60,12,60], [12,60,2,50],
            [2,50,2,14], [2,14,12,4], [12,4,28,4],
            [28,4,38,14], [38,14,38,38], [38,38,32,44],
            [32,44,26,40], [26,40,26,20], [26,20,16,20],
            [16,20,11,26], [11,26,11,38], [11,38,16,44],
            [16,44,26,40],
        ],
        '~' => &[[2,34,11,24], [11,24,20,30], [20,30,29,36], [29,36,38,26]],
        '*' => &[[20,10,20,46], [5,19,35,37], [5,37,35,19]],
        '?' => &[
            [6,12,14,2], [14,2,28,2], [28,2,36,10],
            [36,10,36,20], [36,20,20,32], [20,32,20,43],
            [20,55,20,59],
        ],
        '&' => &[
            [38,60,10,24], [10,24,10,10], [10,10,18,2],
            [18,2,26,2], [26,2,32,10], [32,10,32,18],
            [32,18,4,38], [4,38,4,52], [4,52,14,60],
            [14,60,26,60], [26,60,38,42],
        ],
        '\'' => &[[20,2,18,16]],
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
