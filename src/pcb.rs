//! PCB physical representation and simulated-annealing low-crossing auto-placement engine.

use crate::circuit::{Circuit, MountingHole};
use crate::library::{PadShape, PartKind};
use crate::math::{Point, Rect, segments_intersect};

/// Physical copper layers supporting 2-layer and 4-layer stackups.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum CopperLayer {
    FCu,   // Top copper (index 0)
    BCu,   // Bottom copper (index 1 on 2L, index 3 on 4L)
    In1Cu, // Inner layer 1 (4L GND plane)
    In2Cu, // Inner layer 2 (4L Power/Signal)
}

impl CopperLayer {
    pub fn stackup(num_layers: u8) -> Vec<CopperLayer> {
        if num_layers >= 4 {
            vec![
                CopperLayer::FCu,
                CopperLayer::In1Cu,
                CopperLayer::In2Cu,
                CopperLayer::BCu,
            ]
        } else {
            vec![CopperLayer::FCu, CopperLayer::BCu]
        }
    }

    pub fn kicad_name(self) -> &'static str {
        match self {
            Self::FCu => "F.Cu",
            Self::BCu => "B.Cu",
            Self::In1Cu => "In1.Cu",
            Self::In2Cu => "In2.Cu",
        }
    }

    pub fn gerber_ext(self) -> &'static str {
        match self {
            Self::FCu => "gtl",
            Self::BCu => "gbl",
            Self::In1Cu => "g1",
            Self::In2Cu => "g2",
        }
    }
}

/// A pad transformed into board coordinates (millimeters, origin top-left).
#[derive(Debug, Clone)]
pub struct PadWorld {
    pub part_idx: usize,
    pub pin_idx: usize,
    pub pin_number: String,
    pub pin_name: String,
    pub net_idx: Option<usize>,
    pub x: f64,
    pub y: f64,
    /// Axis-aligned pad width & height after component rotation.
    pub w: f64,
    pub h: f64,
    pub shape: PadShape,
    pub drill: Option<f64>,
    pub on_bottom: bool,
}

impl PadWorld {
    pub fn rect(&self) -> Rect {
        Rect::from_center(self.x, self.y, self.w, self.h)
    }

    pub fn is_through_hole(&self) -> bool {
        self.drill.is_some()
    }

    pub fn on_layer(&self, layer: CopperLayer) -> bool {
        self.is_through_hole()
            || (!self.on_bottom && layer == CopperLayer::FCu)
            || (self.on_bottom && layer == CopperLayer::BCu)
    }
}

#[derive(Debug, Clone)]
pub struct PlacedPart {
    pub part_idx: usize,
    pub x: f64,
    pub y: f64,
    /// Rotation in degrees (normalized to 0, 90, 180, 270).
    pub rot_deg: f64,
    pub fixed: bool,
    pub bottom: bool,
}

impl PlacedPart {
    pub fn courtyard(&self, circuit: &Circuit) -> Rect {
        circuit.parts[self.part_idx]
            .spec
            .courtyard_rect(self.x, self.y, self.rot_deg)
    }

    pub fn body_rect(&self, circuit: &Circuit) -> Rect {
        let spec = &circuit.parts[self.part_idx].spec;
        let rot_90 = ((self.rot_deg.round() as i32).rem_euclid(180)) == 90;
        let (bw, bh) = if rot_90 {
            (spec.body_h, spec.body_w)
        } else {
            (spec.body_w, spec.body_h)
        };
        Rect::from_center(self.x, self.y, bw, bh)
    }
}

/// Single routed copper segment on a specific layer.
#[derive(Debug, Clone)]
pub struct TraceSegment {
    pub net_idx: usize,
    pub layer: CopperLayer,
    pub x0: f64,
    pub y0: f64,
    pub x1: f64,
    pub y1: f64,
    pub width: f64,
}

impl TraceSegment {
    pub fn length(&self) -> f64 {
        (self.x1 - self.x0).hypot(self.y1 - self.y0)
    }
}

/// Through-hole via connecting copper layers for a single net.
#[derive(Debug, Clone)]
pub struct Via {
    pub net_idx: usize,
    pub x: f64,
    pub y: f64,
    pub size: f64,
    pub drill: f64,
}

/// Unrouted airwire (ratsnest) recorded if a connection could not be routed.
#[derive(Debug, Clone)]
pub struct Airwire {
    pub net_idx: usize,
    pub x0: f64,
    pub y0: f64,
    pub x1: f64,
    pub y1: f64,
}

/// Placed silkscreen reference label with pad-avoidance coordinates.
#[derive(Debug, Clone)]
pub struct SilkLabel {
    pub part_idx: usize,
    pub text: String,
    pub x: f64,
    pub y: f64,
    pub height_mm: f64,
    pub rot_deg: f64,
    pub bottom: bool,
}

impl SilkLabel {
    pub fn bbox(&self) -> Rect {
        let w = (self.text.chars().count() as f64) * self.height_mm * 0.68 + 0.3;
        let h = self.height_mm + 0.3;
        let rot_90 = ((self.rot_deg.round() as i32).rem_euclid(180)) == 90;
        if rot_90 {
            Rect::from_center(self.x, self.y, h, w)
        } else {
            Rect::from_center(self.x, self.y, w, h)
        }
    }
}

/// Rasterized copper pour mask (e.g. GND pour on F.Cu / B.Cu / In1.Cu) for rendering and Gerber export.
#[derive(Debug, Clone)]
pub struct CopperPour {
    pub net_idx: usize,
    pub layer: CopperLayer,
    pub resolution_mm: f64,
    pub cols: usize,
    pub rows: usize,
    /// `true` where copper pour is present.
    pub cells: Vec<bool>,
    /// Thermal relief spoke segments connecting GND pads to the pour.
    pub thermal_spokes: Vec<TraceSegment>,
    /// Number of floating/unconnected or sub-minimum dead copper islands pruned during pour generation.
    pub dead_islands_removed: usize,
}

/// Tapered copper teardrop fillet at a trace-to-pad or trace-to-via junction.
#[derive(Debug, Clone)]
pub struct Teardrop {
    pub net_idx: usize,
    pub layer: CopperLayer,
    /// 4 corners in board mm coordinates forming a convex trapezoid fillet.
    pub pts: [(f64, f64); 4],
}

/// Complete physical PCB board layout, routing, copper pours, teardrops, and silkscreen labels.
#[derive(Debug, Clone)]
pub struct PcbBoard {
    pub width_mm: f64,
    pub height_mm: f64,
    pub layers: u8,
    pub placements: Vec<PlacedPart>,
    pub pads: Vec<PadWorld>,
    pub traces: Vec<TraceSegment>,
    pub teardrops: Vec<Teardrop>,
    pub vias: Vec<Via>,
    pub airwires: Vec<Airwire>,
    pub pours: Vec<CopperPour>,
    pub silk_labels: Vec<SilkLabel>,
    pub mounting_holes: Vec<MountingHole>,
    pub route_iterations: usize,
}

impl PcbBoard {
    pub fn rebuild_pads(&mut self, circuit: &Circuit) {
        self.pads.clear();
        for pl in &self.placements {
            let part = &circuit.parts[pl.part_idx];
            let rot_90 = ((pl.rot_deg.round() as i32).rem_euclid(180)) == 90;
            for (pin_idx, pin) in part.spec.pins.iter().enumerate() {
                let offset = Point::new(pin.pad_x, pin.pad_y).rotate_deg(pl.rot_deg);
                let (pw, ph) = if rot_90 {
                    (pin.pad_h, pin.pad_w)
                } else {
                    (pin.pad_w, pin.pad_h)
                };
                self.pads.push(PadWorld {
                    part_idx: pl.part_idx,
                    pin_idx,
                    pin_number: pin.number.clone(),
                    pin_name: pin.name.clone(),
                    net_idx: circuit.pin_net(pl.part_idx, pin_idx),
                    x: pl.x + offset.x,
                    y: pl.y + offset.y,
                    w: pw,
                    h: ph,
                    shape: pin.pad_shape,
                    drill: pin.drill,
                    on_bottom: pl.bottom,
                });
            }
        }
    }

    pub fn total_trace_length_mm(&self) -> f64 {
        self.traces.iter().map(TraceSegment::length).sum()
    }

    pub fn routing_completion_pct(&self, circuit: &Circuit) -> f64 {
        let mut total_conns = 0usize;
        for net in &circuit.nets {
            if net.pins.len() >= 2 {
                total_conns += net.pins.len() - 1;
            }
        }
        if total_conns == 0 {
            return 100.0;
        }
        let unrouted = self.airwires.len();
        let routed = total_conns.saturating_sub(unrouted);
        (routed as f64 / total_conns as f64) * 100.0
    }
}

/// Deterministic Xorshift64 PRNG for reproducible simulated annealing placement.
struct Rng(u64);
impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed.max(1))
    }
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
    fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64)
    }
    fn range_usize(&mut self, n: usize) -> usize {
        (self.next_u64() as usize) % n
    }
}

fn snap_grid(v: f64, grid: f64) -> f64 {
    (v / grid).round() * grid
}

fn clamp_inside_board(
    circuit: &Circuit,
    pl: &mut PlacedPart,
    bw: f64,
    bh: f64,
    edge_margin: f64,
) {
    let rect = pl.courtyard(circuit);
    let hw = rect.width() * 0.5;
    let hh = rect.height() * 0.5;
    let min_x = (edge_margin + hw).min(bw * 0.5);
    let max_x = (bw - edge_margin - hw).max(bw * 0.5);
    let min_y = (edge_margin + hh).min(bh * 0.5);
    let max_y = (bh - edge_margin - hh).max(bh * 0.5);
    pl.x = snap_grid(pl.x.clamp(min_x, max_x), 0.5);
    pl.y = snap_grid(pl.y.clamp(min_y, max_y), 0.5);
}

/// Compute net edges for HPWL and crossing evaluation (excluding GND pour net from long-wire pull).
fn build_signal_edges(circuit: &Circuit) -> Vec<(usize, usize, f64)> {
    let mut edges = Vec::new();
    for net in &circuit.nets {
        if net.is_ground || net.pins.len() < 2 {
            continue;
        }
        let weight = match net.class {
            crate::circuit::NetClass::Power { .. } => 1.6,
            crate::circuit::NetClass::DiffPair { .. } => 2.5,
            crate::circuit::NetClass::Signal => 1.0,
        };
        // Connect sequentially or star around first non-passive pin
        let hub = net
            .pins
            .iter()
            .position(|pr| !circuit.parts[pr.part_idx].spec.kind.is_passive())
            .unwrap_or(0);
        let hub_part = net.pins[hub].part_idx;
        for (i, pr) in net.pins.iter().enumerate() {
            if i != hub && pr.part_idx != hub_part {
                edges.push((hub_part, pr.part_idx, weight));
            }
        }
    }
    edges
}

fn eval_placement_energy(
    circuit: &Circuit,
    placements: &[PlacedPart],
    edges: &[(usize, usize, f64)],
    bw: f64,
    bh: f64,
    channel_gap: f64,
) -> f64 {
    let n = placements.len();
    let rects: Vec<Rect> = placements.iter().map(|p| p.courtyard(circuit)).collect();

    // 1. Overlap & routing corridor clearance penalty
    let mut overlap_pen = 0.0;
    for i in 0..n {
        let ri = rects[i].expand(channel_gap * 0.5);
        for rj_raw in rects.iter().take(n).skip(i + 1) {
            let rj = rj_raw.expand(channel_gap * 0.5);
            if ri.intersects(rj) {
                let ox = ri.max_x.min(rj.max_x) - ri.min_x.max(rj.min_x);
                let oy = ri.max_y.min(rj.max_y) - ri.min_y.max(rj.min_y);
                overlap_pen += (ox * oy + ox + oy) * 800.0;
            }
        }
    }

    // 2. Board boundary margin & keepout zone penalty
    let edge_m = (circuit.board.rules.edge_clearance_mm + 1.0).max(1.5);
    let mut bound_pen = 0.0;
    for (i, r) in rects.iter().enumerate() {
        if placements[i].fixed {
            continue;
        }
        if r.min_x < edge_m {
            bound_pen += (edge_m - r.min_x) * 600.0;
        }
        if r.min_y < edge_m {
            bound_pen += (edge_m - r.min_y) * 600.0;
        }
        if r.max_x > bw - edge_m {
            bound_pen += (r.max_x - (bw - edge_m)) * 600.0;
        }
        if r.max_y > bh - edge_m {
            bound_pen += (r.max_y - (bh - edge_m)) * 600.0;
        }
        for ko in &circuit.board.keepouts {
            let ko_exp = ko.rect.expand(0.35);
            if r.intersects(ko_exp) {
                let ox = r.max_x.min(ko_exp.max_x) - r.min_x.max(ko_exp.min_x);
                let oy = r.max_y.min(ko_exp.max_y) - r.min_y.max(ko_exp.min_y);
                bound_pen += (ox * oy + ox + oy + 1.0) * 1800.0;
            }
        }
        for co in &circuit.board.cutouts {
            let co_exp = co.rect.expand(0.45);
            if r.intersects(co_exp) {
                let ox = r.max_x.min(co_exp.max_x) - r.min_x.max(co_exp.min_x);
                let oy = r.max_y.min(co_exp.max_y) - r.min_y.max(co_exp.min_y);
                bound_pen += (ox * oy + ox + oy + 1.0) * 2400.0;
            }
        }
        for mh in &circuit.board.mounting_holes {
            let mh_rect = mh.keepout_rect().expand(0.25);
            if r.intersects(mh_rect) {
                let ox = r.max_x.min(mh_rect.max_x) - r.min_x.max(mh_rect.min_x);
                let oy = r.max_y.min(mh_rect.max_y) - r.min_y.max(mh_rect.min_y);
                bound_pen += (ox * oy + ox + oy + 1.0) * 2200.0;
            }
        }
    }

    // 3. Weighted pin-to-pin wirelength (HPWL + Euclidean)
    let mut wire_cost = 0.0;
    for &(a, b, w) in edges {
        let pa = Point::new(placements[a].x, placements[a].y);
        let pb = Point::new(placements[b].x, placements[b].y);
        let manh = (pa.x - pb.x).abs() + (pa.y - pb.y).abs();
        wire_cost += w * manh;
    }

    // 4. Direct pad-to-pad orientation affinity (rewards rotations where connected pads face each other!)
    let mut pad_orient_cost = 0.0;
    for net in &circuit.nets {
        if net.is_ground || net.pins.len() < 2 || net.pins.len() > 6 {
            continue;
        }
        let mut pts = Vec::with_capacity(net.pins.len());
        for pr in &net.pins {
            let pl = &placements[pr.part_idx];
            let pdef = &circuit.parts[pr.part_idx].spec.pins[pr.pin_idx];
            let off = Point::new(pdef.pad_x, pdef.pad_y).rotate_deg(pl.rot_deg);
            pts.push(Point::new(pl.x + off.x, pl.y + off.y));
        }
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for pt in pts {
            min_x = min_x.min(pt.x);
            max_x = max_x.max(pt.x);
            min_y = min_y.min(pt.y);
            max_y = max_y.max(pt.y);
        }
        pad_orient_cost += (max_x - min_x) + (max_y - min_y);
    }

    // 5. Ratsnest crossing penalty (minimizes trace crossings -> fewer vias!)
    let mut crossing_pen = 0.0;
    let m = edges.len().min(40);
    for i in 0..m {
        let (a1, a2, _) = edges[i];
        let p1 = Point::new(placements[a1].x, placements[a1].y);
        let p2 = Point::new(placements[a2].x, placements[a2].y);
        for &(b1, b2, _) in edges.iter().take(m).skip(i + 1) {
            if a1 == b1 || a1 == b2 || a2 == b1 || a2 == b2 {
                continue;
            }
            let q1 = Point::new(placements[b1].x, placements[b1].y);
            let q2 = Point::new(placements[b2].x, placements[b2].y);
            if segments_intersect(p1, p2, q1, q2) {
                crossing_pen += 12.0;
            }
        }
    }

    overlap_pen + bound_pen + wire_cost * 0.8 + pad_orient_cost * 1.4 + crossing_pen
}

/// Run automatic low-crossing PCB placement using topological seeding + Simulated Annealing.
pub fn auto_place_pcb(circuit: &Circuit, seed_offset: u64) -> PcbBoard {
    let bw = circuit.board.width_mm;
    let bh = circuit.board.height_mm;
    let edge_m = (circuit.board.rules.edge_clearance_mm + 1.5).max(2.0);
    let n = circuit.parts.len();

    // Step 1: Initial structured placement respecting fixed constraints and signal flow
    let mut placements = Vec::with_capacity(n);
    let movable_count = circuit.parts.iter().filter(|p| p.fixed_placement.is_none()).count().max(1);
    let cols = ((movable_count as f64).sqrt().ceil() as usize).max(2);
    let rows = movable_count.div_ceil(cols).max(1);

    let mut m_idx = 0usize;
    for (p_idx, part) in circuit.parts.iter().enumerate() {
        if let Some((fx, fy, frot)) = part.fixed_placement {
            let norm_rot = ((frot / 90.0).round() * 90.0).rem_euclid(360.0);
            placements.push(PlacedPart {
                part_idx: p_idx,
                x: fx,
                y: fy,
                rot_deg: norm_rot,
                fixed: true,
                bottom: part.on_bottom,
            });
        } else {
            let col = m_idx % cols;
            let row = m_idx / cols;
            let usable_w = (bw - 2.0 * (edge_m + 5.0)).max(6.0);
            let usable_h = (bh - 2.0 * (edge_m + 3.0)).max(6.0);
            let x = if part.spec.kind.is_ic_or_module() && cols >= 2 {
                bw * 0.5
            } else {
                edge_m + 5.0 + ((col as f64 + 0.5) / cols as f64) * usable_w
            };
            let y = edge_m + 3.0 + ((row as f64 + 0.5) / rows as f64) * usable_h;
            let mut pl = PlacedPart {
                part_idx: p_idx,
                x: snap_grid(x, 0.5),
                y: snap_grid(y, 0.5),
                rot_deg: 0.0,
                fixed: false,
                bottom: part.on_bottom,
            };
            clamp_inside_board(circuit, &mut pl, bw, bh, edge_m);
            placements.push(pl);
            m_idx += 1;
        }
    }

    let movable_indices: Vec<usize> = placements
        .iter()
        .enumerate()
        .filter(|(_, p)| !p.fixed)
        .map(|(i, _)| i)
        .collect();

    if !movable_indices.is_empty() {
        let edges = build_signal_edges(circuit);
        let channel_gap = 1.6_f64; // Generous routing corridor between component courtyards
        let mut rng = Rng::new(0x00C0_FFEE_CAFE_1234 ^ seed_offset.wrapping_mul(0x9E37_79B9_7F4A_7C15));

        let mut cur_e = eval_placement_energy(circuit, &placements, &edges, bw, bh, channel_gap);
        let mut best_placements = placements.clone();
        let mut best_e = cur_e;

        let total_steps = 3200usize;
        let t_start = 180.0_f64;
        let t_end = 0.25_f64;

        for step in 0..total_steps {
            let prog = step as f64 / total_steps as f64;
            let temp = t_start * (t_end / t_start).powf(prog);
            let move_scale = (1.0 - 0.8 * prog) * bw.max(bh) * 0.28;

            let pick = movable_indices[rng.range_usize(movable_indices.len())];
            let saved = placements[pick].clone();

            let r = rng.next_f64();
            if r < 0.72 {
                // Translate within shrinking radius
                let dx = (rng.next_f64() * 2.0 - 1.0) * move_scale;
                let dy = (rng.next_f64() * 2.0 - 1.0) * move_scale;
                placements[pick].x = snap_grid(placements[pick].x + dx, 0.5);
                placements[pick].y = snap_grid(placements[pick].y + dy, 0.5);
                clamp_inside_board(circuit, &mut placements[pick], bw, bh, edge_m);
            } else if r < 0.90 {
                // Rotate to 0 / 90 / 180 / 270 deg (for passive / small SOT parts; keep big MCU upright)
                let is_large_mcu = matches!(circuit.parts[pick].spec.kind, PartKind::Mcu);
                if !is_large_mcu {
                    let rot_choices = [0.0, 90.0, 180.0, 270.0];
                    placements[pick].rot_deg = rot_choices[rng.range_usize(4)];
                    clamp_inside_board(circuit, &mut placements[pick], bw, bh, edge_m);
                }
            } else if movable_indices.len() >= 2 {
                // Swap two movable components
                let pick2 = movable_indices[rng.range_usize(movable_indices.len())];
                if pick2 != pick {
                    let saved2 = placements[pick2].clone();
                    let (x1, y1) = (placements[pick].x, placements[pick].y);
                    placements[pick].x = placements[pick2].x;
                    placements[pick].y = placements[pick2].y;
                    placements[pick2].x = x1;
                    placements[pick2].y = y1;
                    clamp_inside_board(circuit, &mut placements[pick], bw, bh, edge_m);
                    clamp_inside_board(circuit, &mut placements[pick2], bw, bh, edge_m);

                    let new_e = eval_placement_energy(circuit, &placements, &edges, bw, bh, channel_gap);
                    let delta = new_e - cur_e;
                    if delta < 0.0 || rng.next_f64() < (-delta / temp).exp() {
                        cur_e = new_e;
                        if new_e < best_e {
                            best_e = new_e;
                            best_placements = placements.clone();
                        }
                    } else {
                        placements[pick] = saved;
                        placements[pick2] = saved2;
                    }
                    continue;
                }
            }

            let new_e = eval_placement_energy(circuit, &placements, &edges, bw, bh, channel_gap);
            let delta = new_e - cur_e;
            if delta < 0.0 || rng.next_f64() < (-delta / temp).exp() {
                cur_e = new_e;
                if new_e < best_e {
                    best_e = new_e;
                    best_placements = placements.clone();
                }
            } else {
                placements[pick] = saved;
            }
        }
        placements = best_placements;
    }

    let mut board = PcbBoard {
        width_mm: bw,
        height_mm: bh,
        layers: circuit.board.layers,
        placements,
        pads: Vec::new(),
        traces: Vec::new(),
        teardrops: Vec::new(),
        vias: Vec::new(),
        airwires: Vec::new(),
        pours: Vec::new(),
        silk_labels: Vec::new(),
        mounting_holes: circuit.board.mounting_holes.clone(),
        route_iterations: 0,
    };
    board.rebuild_pads(circuit);
    board
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::parse_kirch;

    #[test]
    fn test_simulated_annealing_no_overlap_placement() {
        let dsl = r#"
            board "LDO Test" { size: 46mm x 30mm }
            parts {
                J1: usb_c_power @ (5.5mm, 15mm, 0deg)
                F1: fuse_0805 = 500mA
                D1: schottky_sod123 = 1N5819
                C1: cap_0805 = 10uF
                U1: ldo_sot223 = AMS1117-3.3
                C2: cap_0805 = 22uF
                R1: res_0603 = 1k
                LED1: led_0603 = green
                J2: header_1x4 @ (42mm, 15mm, 0deg)
            }
            nets {
                VRAW { J1.VBUS, F1.1 }
                VB   { F1.2, D1.A }
                VIN  { D1.K, C1.1, U1.IN } @power(width=0.55mm)
                V3V3 { U1.OUT, C2.1, R1.1, J2.1 } @power(width=0.55mm)
                LEDA { R1.2, LED1.A }
                GND  { J1.GND, C1.2, U1.GND, C2.2, LED1.K, J2.4 } @pour
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let board = auto_place_pcb(&c, 0);
        assert_eq!(board.placements.len(), 9);
        // Verify zero courtyard overlap among all placed parts
        for (i, pi) in board.placements.iter().enumerate() {
            let ri = pi.courtyard(&c);
            for (j, pj) in board.placements.iter().enumerate().skip(i + 1) {
                let rj = pj.courtyard(&c);
                assert!(
                    !ri.intersects(rj),
                    "overlap between {} and {}",
                    c.parts[i].designator,
                    c.parts[j].designator
                );
            }
        }
    }
}
