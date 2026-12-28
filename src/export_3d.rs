//! Pure-Rust binary glTF 2.0 (`.glb`) 3D PCB assembly exporter for interop with `bary`, `voigt`,
//! Blender, and web viewers. Generates PBR-shaded FR-4 board substrate, ENIG gold pads & vias,
//! copper traces, and extruded 3D component packages with zero external dependencies.

use std::fs;
use std::path::Path;

use crate::circuit::{Circuit, MaskColor};
use crate::json::Json;
use crate::library::PartKind;
use crate::pcb::{CopperLayer, PcbBoard};

/// Accumulator for a single PBR-material triangle mesh (`POSITION`, `NORMAL`, `INDICES`).
struct MeshBuilder {
    name: &'static str,
    base_color: [f64; 4],
    metallic: f64,
    roughness: f64,
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    indices: Vec<u32>,
}

impl MeshBuilder {
    fn new(name: &'static str, base_color: [f64; 4], metallic: f64, roughness: f64) -> Self {
        Self {
            name,
            base_color,
            metallic,
            roughness,
            positions: Vec::new(),
            normals: Vec::new(),
            indices: Vec::new(),
        }
    }

    fn is_empty(&self) -> bool {
        self.indices.is_empty()
    }

    #[inline(never)]
    fn push_quad(&mut self, verts: [[f32; 3]; 4], n: [f32; 3]) {
        let base = self.positions.len() as u32;
        for v in verts {
            self.positions.push(v);
            self.normals.push(n);
        }
        self.indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
    }

    /// Add an axis-aligned box in glTF meters centered at `(cx, cy, cz)` with full sizes `(sx, sy, sz)`.
    #[inline(never)]
    fn push_box(&mut self, cx: f32, cy: f32, cz: f32, sx: f32, sy: f32, sz: f32) {
        let hx = sx * 0.5;
        let hy = sy * 0.5;
        let hz = sz * 0.5;
        let x0 = cx - hx;
        let x1 = cx + hx;
        let y0 = cy - hy;
        let y1 = cy + hy;
        let z0 = cz - hz;
        let z1 = cz + hz;

        for (verts, n) in [
            ([[x0, y1, z1], [x1, y1, z1], [x1, y1, z0], [x0, y1, z0]], [0.0, 1.0, 0.0]),
            ([[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]], [0.0, -1.0, 0.0]),
            ([[x1, y0, z1], [x1, y0, z0], [x1, y1, z0], [x1, y1, z1]], [1.0, 0.0, 0.0]),
            ([[x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]], [-1.0, 0.0, 0.0]),
            ([[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], [0.0, 0.0, 1.0]),
            ([[x1, y0, z0], [x0, y0, z0], [x0, y1, z0], [x1, y1, z0]], [0.0, 0.0, -1.0]),
        ] {
            self.push_quad(verts, n);
        }
    }

    /// Add a rotated flat copper ribbon in the XZ plane between `(x0, z0)` and `(x1, z1)`.
    #[allow(clippy::too_many_arguments)]
    fn push_oriented_strip(
        &mut self,
        x0: f32,
        z0: f32,
        x1: f32,
        z1: f32,
        y_bot: f32,
        y_top: f32,
        width: f32,
    ) {
        let dx = x1 - x0;
        let dz = z1 - z0;
        let len = dx.hypot(dz);
        if len < 1e-7 {
            return;
        }
        let ux = dx / len;
        let uz = dz / len;
        let hw = width * 0.5;
        let nx = -uz * hw;
        let nz = ux * hw;
        // Extend ends slightly by hw/2 for clean miter coverage
        let ex = ux * hw * 0.35;
        let ez = uz * hw * 0.35;

        let p = [
            [x0 - ex + nx, z0 - ez + nz],
            [x1 + ex + nx, z1 + ez + nz],
            [x1 + ex - nx, z1 + ez - nz],
            [x0 - ex - nx, z0 - ez - nz],
        ];

        self.push_quad(
            [
                [p[0][0], y_top, p[0][1]],
                [p[1][0], y_top, p[1][1]],
                [p[2][0], y_top, p[2][1]],
                [p[3][0], y_top, p[3][1]],
            ],
            [0.0, 1.0, 0.0],
        );
        self.push_quad(
            [
                [p[3][0], y_bot, p[3][1]],
                [p[2][0], y_bot, p[2][1]],
                [p[1][0], y_bot, p[1][1]],
                [p[0][0], y_bot, p[0][1]],
            ],
            [0.0, -1.0, 0.0],
        );
        for e in 0..4 {
            let a = p[e];
            let b = p[(e + 1) % 4];
            let edx = b[0] - a[0];
            let edz = b[1] - a[1];
            let elen = edx.hypot(edz).max(1e-7);
            self.push_quad(
                [[a[0], y_bot, a[1]], [b[0], y_bot, b[1]], [b[0], y_top, b[1]], [a[0], y_top, a[1]]],
                [edz / elen, 0.0, -edx / elen],
            );
        }
    }

    /// Add an extruded rounded-rectangle prism along Y (for PCB substrate when `corner_radius > 0`).
    #[inline(never)]
    fn push_rounded_box(&mut self, half_w: f32, half_h: f32, thick: f32, radius: f32) {
        let r = radius.min(half_w * 0.9).min(half_h * 0.9);
        let segs = 4usize;
        let corners = [
            (half_w - r, half_h - r, 0.0_f32),
            (-(half_w - r), half_h - r, std::f32::consts::FRAC_PI_2),
            (-(half_w - r), -(half_h - r), std::f32::consts::PI),
            (half_w - r, -(half_h - r), 3.0 * std::f32::consts::FRAC_PI_2),
        ];
        let mut ring = Vec::with_capacity(4 * (segs + 1));
        for &(cx, cz, a0) in &corners {
            for i in 0..=segs {
                let ang = a0 + (i as f32) * std::f32::consts::FRAC_PI_2 / (segs as f32);
                ring.push((cx + r * ang.cos(), cz + r * ang.sin()));
            }
        }
        let n = ring.len();
        let y_top = thick * 0.5;
        let y_bot = -thick * 0.5;

        // Top & bottom caps
        for (y, ny, flip) in [(y_top, 1.0_f32, true), (y_bot, -1.0_f32, false)] {
            let center = self.positions.len() as u32;
            self.positions.push([0.0, y, 0.0]);
            self.normals.push([0.0, ny, 0.0]);
            for &(px, pz) in &ring {
                self.positions.push([px, y, pz]);
                self.normals.push([0.0, ny, 0.0]);
            }
            for i in 0..n {
                let a = center + 1 + i as u32;
                let b = center + 1 + ((i + 1) % n) as u32;
                if flip {
                    self.indices.extend_from_slice(&[center, b, a]);
                } else {
                    self.indices.extend_from_slice(&[center, a, b]);
                }
            }
        }

        for i in 0..n {
            let (x0, z0) = ring[i];
            let (x1, z1) = ring[(i + 1) % n];
            let dx = x1 - x0;
            let dz = z1 - z0;
            let len = dx.hypot(dz).max(1e-7);
            self.push_quad(
                [[x0, y_bot, z0], [x1, y_bot, z1], [x1, y_top, z1], [x0, y_top, z0]],
                [dz / len, 0.0, -dx / len],
            );
        }
    }

    /// Add an extruded regular octagonal prism along Y (for circular pads & vias).
    fn push_cylinder(&mut self, cx: f32, y_bot: f32, y_top: f32, cz: f32, radius: f32, sides: usize) {
        let s = sides.max(6);
        let mut ring = Vec::with_capacity(s);
        for i in 0..s {
            let ang = (i as f32) * std::f32::consts::TAU / (s as f32);
            ring.push((cx + radius * ang.cos(), cz + radius * ang.sin(), ang.cos(), ang.sin()));
        }

        // Top cap
        let tc = self.positions.len() as u32;
        self.positions.push([cx, y_top, cz]);
        self.normals.push([0.0, 1.0, 0.0]);
        for &(rx, rz, _, _) in &ring {
            self.positions.push([rx, y_top, rz]);
            self.normals.push([0.0, 1.0, 0.0]);
        }
        for i in 0..s {
            let a = tc + 1 + i as u32;
            let b = tc + 1 + ((i + 1) % s) as u32;
            self.indices.extend_from_slice(&[tc, b, a]);
        }

        // Bottom cap
        let bc = self.positions.len() as u32;
        self.positions.push([cx, y_bot, cz]);
        self.normals.push([0.0, -1.0, 0.0]);
        for &(rx, rz, _, _) in &ring {
            self.positions.push([rx, y_bot, rz]);
            self.normals.push([0.0, -1.0, 0.0]);
        }
        for i in 0..s {
            let a = bc + 1 + i as u32;
            let b = bc + 1 + ((i + 1) % s) as u32;
            self.indices.extend_from_slice(&[bc, a, b]);
        }

        // Side walls
        for i in 0..s {
            let (ax, az, anx, anz) = ring[i];
            let (bx, bz, bnx, bnz) = ring[(i + 1) % s];
            let base = self.positions.len() as u32;
            self.positions.push([ax, y_bot, az]);
            self.normals.push([anx, 0.0, anz]);
            self.positions.push([bx, y_bot, bz]);
            self.normals.push([bnx, 0.0, bnz]);
            self.positions.push([bx, y_top, bz]);
            self.normals.push([bnx, 0.0, bnz]);
            self.positions.push([ax, y_top, az]);
            self.normals.push([anx, 0.0, anz]);
            self.indices.extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
        }
    }
}

fn mask_rgb(mask: MaskColor) -> ([f64; 4], [f64; 4]) {
    match mask {
        MaskColor::Green => ([0.055, 0.28, 0.14, 1.0], [0.16, 0.56, 0.30, 1.0]),
        MaskColor::Black => ([0.075, 0.085, 0.10, 1.0], [0.22, 0.26, 0.31, 1.0]),
        MaskColor::Blue => ([0.06, 0.18, 0.38, 1.0], [0.18, 0.44, 0.74, 1.0]),
        MaskColor::Red => ([0.38, 0.07, 0.08, 1.0], [0.72, 0.20, 0.19, 1.0]),
        MaskColor::White => ([0.86, 0.88, 0.90, 1.0], [0.72, 0.75, 0.79, 1.0]),
    }
}

fn component_height_mm(kind: PartKind, footprint: &str) -> f64 {
    match kind {
        PartKind::Resistor | PartKind::Capacitor | PartKind::Fuse => {
            if footprint.contains("0402") {
                0.40
            } else if footprint.contains("0603") {
                0.55
            } else if footprint.contains("0805") {
                0.85
            } else if footprint.contains("Elec") || footprint.contains("CP_") {
                5.5
            } else {
                1.1
            }
        }
        PartKind::Inductor => 1.8,
        PartKind::Diode | PartKind::Schottky | PartKind::Zener => 1.1,
        PartKind::Led => 0.85,
        PartKind::Npn | PartKind::Pnp | PartKind::Nmos | PartKind::Pmos => {
            if footprint.contains("TO-252") { 2.3 } else { 1.1 }
        }
        PartKind::OpAmp | PartKind::Timer555 => 1.55,
        PartKind::Ldo => {
            if footprint.contains("SOT-223") { 1.7 } else { 1.1 }
        }
        PartKind::Mcu => 2.6,
        PartKind::Sensor => 1.0,
        PartKind::Crystal => 0.9,
        PartKind::Switch => 2.5,
        PartKind::VSwitch => 1.2,
        PartKind::TestPoint => 0.0,
        PartKind::Connector => {
            if footprint.contains("USB_C") {
                3.25
            } else if footprint.contains("Audio") {
                5.2
            } else {
                8.5
            }
        }
    }
}

/// Build the complete binary glTF 2.0 (`.glb`) buffer for a routed `PcbBoard`.
pub fn generate_pcb_glb_bytes(circuit: &Circuit, board: &PcbBoard) -> Vec<u8> {
    const MM_TO_M: f32 = 0.001;
    let half_w = (board.width_mm as f32) * 0.5 * MM_TO_M;
    let half_h = (board.height_mm as f32) * 0.5 * MM_TO_M;
    let thick = (circuit.board.thickness_mm as f32) * MM_TO_M;
    let cu_h = (circuit.board.copper_thickness_mm() as f32) * MM_TO_M;

    let to_x = |mm_x: f64| (mm_x as f32) * MM_TO_M - half_w;
    let to_z = |mm_y: f64| (mm_y as f32) * MM_TO_M - half_h;

    let (sub_col, tr_col) = mask_rgb(circuit.board.mask);

    let mut m_substrate = MeshBuilder::new("PCB_Substrate", sub_col, 0.08, 0.36);
    let mut m_copper = MeshBuilder::new("Copper_Traces", tr_col, 0.45, 0.28);
    let mut m_gold = MeshBuilder::new("ENIG_Pads_Vias", [0.88, 0.72, 0.25, 1.0], 0.92, 0.22);
    let mut m_ic_black = MeshBuilder::new("IC_Epoxy_Packages", [0.10, 0.11, 0.13, 1.0], 0.05, 0.62);
    let mut m_passive = MeshBuilder::new("SMD_Ceramic_Bodies", [0.48, 0.34, 0.20, 1.0], 0.08, 0.48);
    let mut m_metal = MeshBuilder::new("Metallic_Shields_Leads", [0.78, 0.80, 0.84, 1.0], 0.90, 0.25);
    let mut m_led = MeshBuilder::new("LED_Emitters", [0.18, 0.86, 0.36, 1.0], 0.05, 0.20);
    let mut m_mark = MeshBuilder::new("Polarity_Marks", [0.94, 0.95, 0.97, 1.0], 0.05, 0.42);

    // 1. FR-4 Board Substrate centered around Y = 0 (supports rounded board corners when corner_radius > 0)
    let cr_m = (circuit.board.corner_radius_mm as f32) * MM_TO_M;
    if cr_m > 0.00005 {
        m_substrate.push_rounded_box(half_w, half_h, thick, cr_m);
    } else {
        m_substrate.push_box(0.0, 0.0, 0.0, half_w * 2.0, thick, half_h * 2.0);
    }
    let y_top = thick * 0.5;
    let y_bot = -thick * 0.5;

    // 2. Routed Copper Traces (F.Cu & B.Cu)
    for tr in &board.traces {
        let (yb, yt) = match tr.layer {
            CopperLayer::FCu => (y_top, y_top + cu_h),
            CopperLayer::BCu => (y_bot - cu_h, y_bot),
            _ => continue,
        };
        m_copper.push_oriented_strip(
            to_x(tr.x0),
            to_z(tr.y0),
            to_x(tr.x1),
            to_z(tr.y1),
            yb,
            yt,
            (tr.width as f32) * MM_TO_M,
        );
    }

    // 3. ENIG Gold Pads & Vias
    let pad_h = (cu_h * 1.35).max(0.00004);
    for pad in &board.pads {
        let px = to_x(pad.x);
        let pz = to_z(pad.y);
        let pw = (pad.w as f32) * MM_TO_M;
        let ph = (pad.h as f32) * MM_TO_M;
        let is_circle = matches!(pad.shape, crate::library::PadShape::Circle);
        if pad.is_through_hole() {
            let r = pw.max(ph) * 0.5;
            if is_circle {
                m_gold.push_cylinder(px, y_bot - pad_h, y_top + pad_h, pz, r, 10);
            } else {
                m_gold.push_box(px, 0.0, pz, pw, thick + 2.0 * pad_h, ph);
            }
        } else if pad.on_bottom {
            if is_circle {
                m_gold.push_cylinder(px, y_bot - pad_h, y_bot, pz, pw.max(ph) * 0.5, 10);
            } else {
                m_gold.push_box(px, y_bot - pad_h * 0.5, pz, pw, pad_h, ph);
            }
        } else if is_circle {
            m_gold.push_cylinder(px, y_top, y_top + pad_h, pz, pw.max(ph) * 0.5, 10);
        } else {
            m_gold.push_box(px, y_top + pad_h * 0.5, pz, pw, pad_h, ph);
        }
    }

    for v in &board.vias {
        let vx = to_x(v.x);
        let vz = to_z(v.y);
        let r = (v.size as f32) * 0.5 * MM_TO_M;
        m_gold.push_cylinder(vx, y_bot - pad_h, y_top + pad_h, vz, r, 8);
    }
    for mh in &board.mounting_holes {
        if let Some(pad_d) = mh.pad_mm {
            let mx = to_x(mh.x_mm);
            let mz = to_z(mh.y_mm);
            let r = (pad_d as f32) * 0.5 * MM_TO_M;
            m_gold.push_cylinder(mx, y_bot - pad_h, y_top + pad_h, mz, r, 12);
        }
    }
    for co in &circuit.board.cutouts {
        let cx = to_x((co.rect.min_x + co.rect.max_x) * 0.5);
        let cz = to_z((co.rect.min_y + co.rect.max_y) * 0.5);
        let sx = (co.rect.width() as f32) * MM_TO_M;
        let sz = (co.rect.height() as f32) * MM_TO_M;
        m_ic_black.push_box(cx, 0.0, cz, sx, thick + 2.0 * pad_h, sz);
    }

    // 4. Extruded 3D Component Packages (supports both top `+Y` and `@bottom` `-Y` SMT placement)
    for pl in &board.placements {
        let part = &circuit.parts[pl.part_idx];
        let br = pl.body_rect(circuit);
        let cx = to_x((br.min_x + br.max_x) * 0.5);
        let cz = to_z((br.min_y + br.max_y) * 0.5);
        let sx = (br.width() as f32) * MM_TO_M;
        let sz = (br.height() as f32) * MM_TO_M;
        let h_m = (component_height_mm(part.spec.kind, &part.spec.footprint_name) as f32) * MM_TO_M;
        let dir: f32 = if pl.bottom { -1.0 } else { 1.0 };
        let y_base: f32 = if pl.bottom { y_bot - pad_h } else { y_top + pad_h };
        let cy = y_base + dir * h_m * 0.5;

        match part.spec.kind {
            PartKind::Resistor | PartKind::Capacitor | PartKind::Fuse | PartKind::Inductor => {
                // Center ceramic/ferrite body + two metallic solder end-caps
                if sx >= sz {
                    let cap_w = sx * 0.22;
                    let mid_w = (sx - 2.0 * cap_w).max(sx * 0.3);
                    let target = if part.spec.kind == PartKind::Capacitor {
                        &mut m_passive
                    } else {
                        &mut m_ic_black
                    };
                    target.push_box(cx, cy, cz, mid_w, h_m, sz * 0.92);
                    m_metal.push_box(cx - (mid_w + cap_w) * 0.5, cy, cz, cap_w, h_m * 1.02, sz * 0.96);
                    m_metal.push_box(cx + (mid_w + cap_w) * 0.5, cy, cz, cap_w, h_m * 1.02, sz * 0.96);
                } else {
                    let cap_h = sz * 0.22;
                    let mid_h = (sz - 2.0 * cap_h).max(sz * 0.3);
                    let target = if part.spec.kind == PartKind::Capacitor {
                        &mut m_passive
                    } else {
                        &mut m_ic_black
                    };
                    target.push_box(cx, cy, cz, sx * 0.92, h_m, mid_h);
                    m_metal.push_box(cx, cy, cz - (mid_h + cap_h) * 0.5, sx * 0.96, h_m * 1.02, cap_h);
                    m_metal.push_box(cx, cy, cz + (mid_h + cap_h) * 0.5, sx * 0.96, h_m * 1.02, cap_h);
                }
            }
            PartKind::Led => {
                m_passive.push_box(cx, y_base + dir * h_m * 0.22, cz, sx, h_m * 0.44, sz);
                m_led.push_box(cx, y_base + dir * h_m * 0.72, cz, sx * 0.65, h_m * 0.56, sz * 0.75);
            }
            PartKind::TestPoint => {
                // Exposed ENIG pad already emitted in step 3; no 3D plastic housing
            }
            PartKind::Connector => {
                if part.spec.footprint_name.contains("USB_C") {
                    m_metal.push_box(cx, cy, cz, sx, h_m, sz);
                } else if part.spec.footprint_name.contains("PinHeader") {
                    // Black plastic header base + gold pins
                    let base_h = 0.0025_f32;
                    m_ic_black.push_box(cx, y_base + dir * base_h * 0.5, cz, sx, base_h, sz);
                    for pin in &part.spec.pins {
                        let off = crate::math::Point::new(pin.pad_x, pin.pad_y).rotate_deg(pl.rot_deg);
                        let pin_x = to_x(pl.x + off.x);
                        let pin_z = to_z(pl.y + off.y);
                        m_gold.push_box(pin_x, y_base + dir * h_m * 0.5, pin_z, 0.00064, h_m, 0.00064);
                    }
                } else {
                    m_ic_black.push_box(cx, cy, cz, sx, h_m, sz);
                }
            }
            PartKind::Crystal => {
                m_metal.push_box(cx, cy, cz, sx, h_m, sz);
            }
            PartKind::Switch => {
                m_metal.push_box(cx, y_base + dir * h_m * 0.35, cz, sx, h_m * 0.7, sz);
                let y1 = y_base + dir * h_m * 0.7;
                let y2 = y_base + dir * h_m;
                m_ic_black.push_cylinder(cx, y1.min(y2), y1.max(y2), cz, sx.min(sz) * 0.28, 10);
            }
            PartKind::Mcu => {
                // PCB carrier + metallic RF shield / QFN die package
                let carrier_h = h_m * 0.35;
                m_ic_black.push_box(cx, y_base + dir * carrier_h * 0.5, cz, sx, carrier_h, sz);
                m_metal.push_box(
                    cx,
                    y_base + dir * (carrier_h + (h_m - carrier_h) * 0.5),
                    cz,
                    sx * 0.76,
                    h_m - carrier_h,
                    sz * 0.76,
                );
            }
            _ => {
                m_ic_black.push_box(cx, cy, cz, sx, h_m, sz);
            }
        }

        // Pin-1 polarity dot on ICs/active packages & cathode polarity band on diodes/LEDs (top & @bottom)
        let mark_h = 0.00008_f32;
        let ym0 = y_base + dir * h_m;
        let ym1 = ym0 + dir * mark_h;
        let (ym_lo, ym_hi) = (ym0.min(ym1), ym0.max(ym1));
        match part.spec.kind {
            PartKind::Diode | PartKind::Schottky | PartKind::Zener | PartKind::Led => {
                if let Some(k_pin) = part.spec.pins.get(1) {
                    let off = crate::math::Point::new(k_pin.pad_x, k_pin.pad_y).rotate_deg(pl.rot_deg);
                    let kx = to_x(pl.x + off.x);
                    let kz = to_z(pl.y + off.y);
                    let bx = cx + (kx - cx).clamp(-sx * 0.36, sx * 0.36);
                    let bz = cz + (kz - cz).clamp(-sz * 0.36, sz * 0.36);
                    let (bw, bd) = if sx >= sz { (sx * 0.16, sz * 0.94) } else { (sx * 0.94, sz * 0.16) };
                    m_mark.push_box(bx, (ym_lo + ym_hi) * 0.5, bz, bw, mark_h, bd);
                }
            }
            PartKind::OpAmp | PartKind::Timer555 | PartKind::Ldo | PartKind::Mcu | PartKind::Sensor
            | PartKind::VSwitch | PartKind::Npn | PartKind::Pnp | PartKind::Nmos | PartKind::Pmos => {
                if let Some(p1) = part.spec.pins.first() {
                    let off = crate::math::Point::new(p1.pad_x, p1.pad_y).rotate_deg(pl.rot_deg);
                    let px = cx + (to_x(pl.x + off.x) - cx).clamp(-sx * 0.35, sx * 0.35);
                    let pz = cz + (to_z(pl.y + off.y) - cz).clamp(-sz * 0.35, sz * 0.35);
                    let r = (sx.min(sz) * 0.11).clamp(0.00018, 0.0006);
                    m_mark.push_cylinder(px, ym_lo, ym_hi, pz, r, 8);
                }
            }
            _ => {}
        }
    }

    let builders: Vec<MeshBuilder> = [
        m_substrate,
        m_copper,
        m_gold,
        m_ic_black,
        m_passive,
        m_metal,
        m_led,
        m_mark,
    ]
    .into_iter()
    .filter(|m| !m.is_empty())
    .collect();

    encode_glb(&circuit.board.name, &builders)
}

fn encode_glb(scene_name: &str, meshes: &[MeshBuilder]) -> Vec<u8> {
    let mut bin: Vec<u8> = Vec::with_capacity(65536);
    let mut buffer_views: Vec<Json> = Vec::new();
    let mut accessors: Vec<Json> = Vec::new();
    let mut materials: Vec<Json> = Vec::new();
    let mut gltf_meshes: Vec<Json> = Vec::new();
    let mut nodes: Vec<Json> = Vec::new();
    let mut node_indices: Vec<Json> = Vec::new();

    for (mi, mb) in meshes.iter().enumerate() {
        // Material
        materials.push(Json::obj(vec![
            ("name", Json::str_val(mb.name)),
            (
                "pbrMetallicRoughness",
                Json::obj(vec![
                    (
                        "baseColorFactor",
                        Json::Array(mb.base_color.iter().map(|&v| Json::Number(v)).collect()),
                    ),
                    ("metallicFactor", Json::Number(mb.metallic)),
                    ("roughnessFactor", Json::Number(mb.roughness)),
                ]),
            ),
        ]));

        // 1. Positions bufferView & accessor
        while bin.len() % 4 != 0 {
            bin.push(0);
        }
        let pos_off = bin.len();
        let mut pmin = [f32::INFINITY; 3];
        let mut pmax = [f32::NEG_INFINITY; 3];
        for p in &mb.positions {
            for k in 0..3 {
                pmin[k] = pmin[k].min(p[k]);
                pmax[k] = pmax[k].max(p[k]);
                bin.extend_from_slice(&p[k].to_le_bytes());
            }
        }
        let pos_len = bin.len() - pos_off;
        let pos_bv = buffer_views.len();
        buffer_views.push(Json::obj(vec![
            ("buffer", Json::Number(0.0)),
            ("byteOffset", Json::Number(pos_off as f64)),
            ("byteLength", Json::Number(pos_len as f64)),
            ("target", Json::Number(34962.0)), // ARRAY_BUFFER
        ]));
        let pos_acc = accessors.len();
        accessors.push(Json::obj(vec![
            ("bufferView", Json::Number(pos_bv as f64)),
            ("componentType", Json::Number(5126.0)), // FLOAT
            ("count", Json::Number(mb.positions.len() as f64)),
            ("type", Json::str_val("VEC3")),
            ("min", Json::Array(pmin.iter().map(|&v| Json::Number(v as f64)).collect())),
            ("max", Json::Array(pmax.iter().map(|&v| Json::Number(v as f64)).collect())),
        ]));

        // 2. Normals bufferView & accessor
        let norm_off = bin.len();
        for n in &mb.normals {
            for c in n {
                bin.extend_from_slice(&c.to_le_bytes());
            }
        }
        let norm_len = bin.len() - norm_off;
        let norm_bv = buffer_views.len();
        buffer_views.push(Json::obj(vec![
            ("buffer", Json::Number(0.0)),
            ("byteOffset", Json::Number(norm_off as f64)),
            ("byteLength", Json::Number(norm_len as f64)),
            ("target", Json::Number(34962.0)),
        ]));
        let norm_acc = accessors.len();
        accessors.push(Json::obj(vec![
            ("bufferView", Json::Number(norm_bv as f64)),
            ("componentType", Json::Number(5126.0)),
            ("count", Json::Number(mb.normals.len() as f64)),
            ("type", Json::str_val("VEC3")),
        ]));

        // 3. Indices bufferView & accessor
        let idx_off = bin.len();
        for &idx in &mb.indices {
            bin.extend_from_slice(&idx.to_le_bytes());
        }
        let idx_len = bin.len() - idx_off;
        let idx_bv = buffer_views.len();
        buffer_views.push(Json::obj(vec![
            ("buffer", Json::Number(0.0)),
            ("byteOffset", Json::Number(idx_off as f64)),
            ("byteLength", Json::Number(idx_len as f64)),
            ("target", Json::Number(34963.0)), // ELEMENT_ARRAY_BUFFER
        ]));
        let idx_acc = accessors.len();
        accessors.push(Json::obj(vec![
            ("bufferView", Json::Number(idx_bv as f64)),
            ("componentType", Json::Number(5125.0)), // UNSIGNED_INT
            ("count", Json::Number(mb.indices.len() as f64)),
            ("type", Json::str_val("SCALAR")),
        ]));

        gltf_meshes.push(Json::obj(vec![
            ("name", Json::str_val(mb.name)),
            (
                "primitives",
                Json::Array(vec![Json::obj(vec![
                    (
                        "attributes",
                        Json::obj(vec![
                            ("POSITION", Json::Number(pos_acc as f64)),
                            ("NORMAL", Json::Number(norm_acc as f64)),
                        ]),
                    ),
                    ("indices", Json::Number(idx_acc as f64)),
                    ("material", Json::Number(mi as f64)),
                ])]),
            ),
        ]));

        nodes.push(Json::obj(vec![
            ("name", Json::str_val(mb.name)),
            ("mesh", Json::Number(mi as f64)),
        ]));
        node_indices.push(Json::Number(mi as f64));
    }

    while bin.len() % 4 != 0 {
        bin.push(0);
    }

    let root = Json::obj(vec![
        (
            "asset",
            Json::obj(vec![
                ("version", Json::str_val("2.0")),
                ("generator", Json::str_val(format!("kirch v{}", env!("CARGO_PKG_VERSION")))),
            ]),
        ),
        ("scene", Json::Number(0.0)),
        (
            "scenes",
            Json::Array(vec![Json::obj(vec![
                ("name", Json::str_val(scene_name)),
                ("nodes", Json::Array(node_indices)),
            ])]),
        ),
        ("nodes", Json::Array(nodes)),
        ("meshes", Json::Array(gltf_meshes)),
        ("materials", Json::Array(materials)),
        ("accessors", Json::Array(accessors)),
        ("bufferViews", Json::Array(buffer_views)),
        (
            "buffers",
            Json::Array(vec![Json::obj(vec![("byteLength", Json::Number(bin.len() as f64))])]),
        ),
    ]);

    let mut json_bytes = root.to_compact_string().into_bytes();
    while json_bytes.len() % 4 != 0 {
        json_bytes.push(b' ');
    }

    let total_len = 12 + 8 + json_bytes.len() + 8 + bin.len();
    let mut glb = Vec::with_capacity(total_len);
    // GLB header: magic "glTF", version 2, total length
    glb.extend_from_slice(&0x4654_6C67u32.to_le_bytes());
    glb.extend_from_slice(&2u32.to_le_bytes());
    glb.extend_from_slice(&(total_len as u32).to_le_bytes());
    // JSON chunk
    glb.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
    glb.extend_from_slice(&0x4E4F_534Au32.to_le_bytes());
    glb.extend_from_slice(&json_bytes);
    // BIN chunk
    glb.extend_from_slice(&(bin.len() as u32).to_le_bytes());
    glb.extend_from_slice(&0x004E_4942u32.to_le_bytes());
    glb.extend_from_slice(&bin);
    glb
}

/// Write a 3D PCB assembly `.glb` file to disk.
pub fn export_pcb_glb(circuit: &Circuit, board: &PcbBoard, path: &Path) -> Result<(), String> {
    let bytes = generate_pcb_glb_bytes(circuit, board);
    fs::write(path, bytes).map_err(|e| format!("write {}: {e}", path.display()))
}

/// Strict glTF 2.0 binary `.glb` structural validator.
pub fn validate_glb_syntax(bytes: &[u8]) -> Result<usize, String> {
    if bytes.len() < 28 {
        return Err("GLB too short (< 28 bytes)".to_string());
    }
    let magic = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
    let version = u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]);
    let total_len = u32::from_le_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]) as usize;
    if magic != 0x4654_6C67 {
        return Err("GLB invalid magic header".to_string());
    }
    if version != 2 {
        return Err(format!("GLB unsupported version {version}"));
    }
    if total_len != bytes.len() {
        return Err(format!("GLB length mismatch: header={total_len}, actual={}", bytes.len()));
    }

    let j_len = u32::from_le_bytes([bytes[12], bytes[13], bytes[14], bytes[15]]) as usize;
    let j_type = u32::from_le_bytes([bytes[16], bytes[17], bytes[18], bytes[19]]);
    if j_type != 0x4E4F_534A || 20 + j_len + 8 > bytes.len() {
        return Err("GLB invalid JSON chunk".to_string());
    }
    let j_str = std::str::from_utf8(&bytes[20..20 + j_len])
        .map_err(|e| format!("GLB JSON chunk invalid UTF-8: {e}"))?;
    let root = Json::parse(j_str)?;
    let Some(Json::Array(meshes)) = root.get("meshes") else {
        return Err("GLB missing meshes array".to_string());
    };
    let bin_hdr = 20 + j_len;
    let b_len = u32::from_le_bytes([bytes[bin_hdr], bytes[bin_hdr + 1], bytes[bin_hdr + 2], bytes[bin_hdr + 3]]) as usize;
    let b_type = u32::from_le_bytes([bytes[bin_hdr + 4], bytes[bin_hdr + 5], bytes[bin_hdr + 6], bytes[bin_hdr + 7]]);
    if b_type != 0x004E_4942 || bin_hdr + 8 + b_len != bytes.len() {
        return Err("GLB invalid BIN chunk".to_string());
    }
    Ok(meshes.len())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::parse_kirch;
    use crate::pcb::auto_place_pcb;
    use crate::router::route_pcb;

    #[test]
    fn test_glb_3d_pcb_export_valid_binary() {
        let dsl = r#"
            board "3D Test" { size: 42mm x 28mm; layers: 2; mask: blue; thickness: 1.6mm }
            parts {
                J1: usb_c_power @ (5.5mm, 14mm, 0deg)
                R1: res_0603 = 1k
                LED1: led_0603 = green
                C1: cap_0805 = 10uF
            }
            nets {
                VBUS { J1.VBUS, R1.1, C1.1 } @power(width=0.5mm)
                LEDA { R1.2, LED1.A }
                GND  { J1.GND, LED1.K, C1.2 } @pour
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let mut board = auto_place_pcb(&c, 0);
        route_pcb(&c, &mut board, 6);
        let bytes = generate_pcb_glb_bytes(&c, &board);
        let mesh_count = validate_glb_syntax(&bytes).unwrap();
        assert!(mesh_count >= 5, "expected substrate+traces+gold+components meshes, got {mesh_count}");
        assert!(bytes.len() > 2000);
    }
}
