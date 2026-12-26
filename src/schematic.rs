//! Automatic left-to-right schematic layout, orthogonal obstacle-avoiding wire routing,
//! and publication-grade SVG + PNG schematic rendering.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};
use std::fmt::Write as FmtWrite;
use std::fs;
use std::path::Path;

use crate::canvas::{Canvas, Color, TextAlign};
use crate::circuit::Circuit;
use crate::library::{PartKind, SchSide, SymbolStyle};
use crate::math::Rect;

// Classic KiCad-inspired schematic drafting palette
const PAPER_BG: Color = Color::rgb(252, 251, 247);
const GRID_DOT: Color = Color::rgb(218, 222, 228);
const FRAME_COL: Color = Color::rgb(52, 64, 84);
const SYM_STROKE: Color = Color::rgb(138, 28, 28);
const SYM_FILL: Color = Color::rgb(255, 249, 226);
const WIRE_COL: Color = Color::rgb(16, 118, 52);
const PWR_COL: Color = Color::rgb(176, 36, 36);
const LABEL_COL: Color = Color::rgb(20, 88, 148);
const PIN_TEXT_COL: Color = Color::rgb(38, 58, 78);
const REF_COL: Color = Color::rgb(18, 66, 122);
const VAL_COL: Color = Color::rgb(56, 70, 88);

#[derive(Debug, Clone)]
pub struct SchPinPos {
    pub pin_idx: usize,
    pub x: f64,
    pub y: f64,
    /// Anchor on the symbol outline edge before the stub lead.
    pub body_x: f64,
    pub body_y: f64,
    pub side: SchSide,
}

#[derive(Debug, Clone)]
pub struct SchPartLayout {
    pub part_idx: usize,
    pub cx: f64,
    pub cy: f64,
    pub body_w: f64,
    pub body_h: f64,
    pub pins: Vec<SchPinPos>,
}

#[derive(Debug, Clone)]
pub struct SchWire {
    pub net_idx: usize,
    pub points: Vec<(f64, f64)>,
}

#[derive(Debug, Clone)]
pub struct SchPowerSymbol {
    pub x: f64,
    pub y: f64,
    pub label: String,
    pub is_gnd: bool,
    pub dir_down: bool,
}

#[derive(Debug, Clone)]
pub struct SchematicLayout {
    pub width: f64,
    pub height: f64,
    pub parts: Vec<SchPartLayout>,
    pub wires: Vec<SchWire>,
    pub junctions: Vec<(f64, f64)>,
    pub power_symbols: Vec<SchPowerSymbol>,
    pub net_labels: Vec<(f64, f64, String)>,
}

fn classify_column(circuit: &Circuit, part_idx: usize) -> usize {
    let p = &circuit.parts[part_idx];
    let des = p.designator.to_ascii_uppercase();
    match p.spec.kind {
        PartKind::Connector => {
            if p.spec.type_name.contains("usb")
                || des == "J1"
                || p.fixed_placement.is_some_and(|(x, _, _)| x < circuit.board.width_mm * 0.4)
            {
                0
            } else {
                4
            }
        }
        PartKind::Fuse | PartKind::Schottky | PartKind::Diode | PartKind::Zener => 1,
        PartKind::Ldo | PartKind::OpAmp | PartKind::Timer555 | PartKind::Mcu => 2,
        PartKind::Npn | PartKind::Pnp | PartKind::Nmos | PartKind::Pmos => 2,
        PartKind::Sensor | PartKind::Led => 4,
        PartKind::Crystal | PartKind::Switch => 1,
        PartKind::Resistor | PartKind::Capacitor | PartKind::Inductor => {
            // Inspect neighbors to decide whether this passive belongs to input(1), core(2), or output(3)
            let mut touches_left = false;
            let mut touches_core = false;
            let mut touches_right = false;
            for net in &circuit.nets {
                if net.is_ground {
                    continue;
                }
                if net.pins.iter().any(|pr| pr.part_idx == part_idx) {
                    for pr in &net.pins {
                        if pr.part_idx == part_idx {
                            continue;
                        }
                        let other = &circuit.parts[pr.part_idx];
                        match other.spec.kind {
                            PartKind::Connector => {
                                if other.designator.eq_ignore_ascii_case("J1")
                                    || other.spec.type_name.contains("usb")
                                {
                                    touches_left = true;
                                } else {
                                    touches_right = true;
                                }
                            }
                            PartKind::Fuse | PartKind::Schottky => touches_left = true,
                            PartKind::Led | PartKind::Sensor => touches_right = true,
                            PartKind::Ldo | PartKind::OpAmp | PartKind::Timer555 | PartKind::Mcu => {
                                touches_core = true;
                            }
                            _ => {}
                        }
                    }
                }
            }
            if touches_right && !touches_left {
                3
            } else if touches_left && !touches_right {
                1
            } else if touches_core {
                // Distinguish input-side vs output-side passives around OpAmp/LDO
                let connects_out = circuit.nets.iter().any(|net| {
                    !net.is_ground
                        && net.pins.iter().any(|pr| pr.part_idx == part_idx)
                        && (net.name.to_ascii_uppercase().contains("OUT")
                            || net.name.to_ascii_uppercase().contains("3V3")
                            || net.name.to_ascii_uppercase().contains("SDA")
                            || net.name.to_ascii_uppercase().contains("SCL"))
                });
                if connects_out { 3 } else { 1 }
            } else {
                2
            }
        }
    }
}

fn symbol_dimensions(part_idx: usize, circuit: &Circuit) -> (f64, f64) {
    let spec = &circuit.parts[part_idx].spec;
    match spec.symbol {
        SymbolStyle::Resistor
        | SymbolStyle::Capacitor
        | SymbolStyle::CapacitorPol
        | SymbolStyle::Inductor
        | SymbolStyle::Fuse
        | SymbolStyle::Diode
        | SymbolStyle::Schottky
        | SymbolStyle::Zener
        | SymbolStyle::Led
        | SymbolStyle::Switch => (72.0, 32.0),
        SymbolStyle::Crystal => (64.0, 44.0),
        SymbolStyle::Npn | SymbolStyle::Pnp | SymbolStyle::Nmos | SymbolStyle::Pmos => (58.0, 58.0),
        SymbolStyle::OpAmp => (76.0, 72.0),
        SymbolStyle::Connector => {
            let n = spec.pins.len().max(2);
            (84.0, (n as f64) * 28.0 + 24.0)
        }
        SymbolStyle::IcBox => {
            let left_n = spec
                .pins
                .iter()
                .filter(|p| matches!(p.sch_side, SchSide::Left))
                .count();
            let right_n = spec
                .pins
                .iter()
                .filter(|p| matches!(p.sch_side, SchSide::Right))
                .count();
            let side_max = left_n.max(right_n).max(2);
            let w = if spec.pins.len() >= 10 { 164.0 } else { 132.0 };
            let h = (side_max as f64) * 28.0 + 36.0;
            (w, h)
        }
    }
}

fn compute_pin_positions(part_idx: usize, circuit: &Circuit, cx: f64, cy: f64, bw: f64, bh: f64) -> Vec<SchPinPos> {
    let spec = &circuit.parts[part_idx].spec;
    let lead = 22.0;
    let mut out = Vec::with_capacity(spec.pins.len());

    match spec.symbol {
        SymbolStyle::Resistor
        | SymbolStyle::Capacitor
        | SymbolStyle::CapacitorPol
        | SymbolStyle::Inductor
        | SymbolStyle::Fuse
        | SymbolStyle::Diode
        | SymbolStyle::Schottky
        | SymbolStyle::Zener
        | SymbolStyle::Led
        | SymbolStyle::Switch => {
            for (i, p) in spec.pins.iter().enumerate() {
                if i == 0 {
                    out.push(SchPinPos {
                        pin_idx: i,
                        body_x: cx - bw * 0.5,
                        body_y: cy,
                        x: cx - bw * 0.5 - lead,
                        y: cy,
                        side: SchSide::Left,
                    });
                } else {
                    out.push(SchPinPos {
                        pin_idx: i,
                        body_x: cx + bw * 0.5,
                        body_y: cy,
                        x: cx + bw * 0.5 + lead,
                        y: cy,
                        side: p.sch_side,
                    });
                }
            }
        }
        SymbolStyle::Npn | SymbolStyle::Pnp | SymbolStyle::Nmos | SymbolStyle::Pmos => {
            for (i, p) in spec.pins.iter().enumerate() {
                let (bx, by, px, py) = match p.sch_side {
                    SchSide::Left => (cx - bw * 0.5, cy, cx - bw * 0.5 - lead, cy),
                    SchSide::Top => (cx + 10.0, cy - bh * 0.5, cx + 10.0, cy - bh * 0.5 - lead),
                    SchSide::Bottom => (cx + 10.0, cy + bh * 0.5, cx + 10.0, cy + bh * 0.5 + lead),
                    SchSide::Right => (cx + bw * 0.5, cy, cx + bw * 0.5 + lead, cy),
                };
                out.push(SchPinPos { pin_idx: i, body_x: bx, body_y: by, x: px, y: py, side: p.sch_side });
            }
        }
        SymbolStyle::OpAmp => {
            for (i, p) in spec.pins.iter().enumerate() {
                let name = p.name.to_ascii_uppercase();
                let (bx, by, px, py, side) = if name == "INP" {
                    (cx - bw * 0.5, cy - 16.0, cx - bw * 0.5 - lead, cy - 16.0, SchSide::Left)
                } else if name == "INM" {
                    (cx - bw * 0.5, cy + 16.0, cx - bw * 0.5 - lead, cy + 16.0, SchSide::Left)
                } else if name == "OUT" {
                    (cx + bw * 0.5, cy, cx + bw * 0.5 + lead, cy, SchSide::Right)
                } else if name == "VCC" {
                    (cx - 4.0, cy - bh * 0.28, cx - 4.0, cy - bh * 0.5 - lead, SchSide::Top)
                } else if name == "VEE" {
                    (cx - 4.0, cy + bh * 0.28, cx - 4.0, cy + bh * 0.5 + lead, SchSide::Bottom)
                } else {
                    // Unconnected offset-null / NC pins parked cleanly at body center (hidden if unused)
                    (cx, cy, cx, cy, p.sch_side)
                };
                out.push(SchPinPos { pin_idx: i, body_x: bx, body_y: by, x: px, y: py, side });
            }
        }
        SymbolStyle::Crystal => {
            for (i, p) in spec.pins.iter().enumerate() {
                let (bx, by, px, py) = match p.sch_side {
                    SchSide::Left => (cx - bw * 0.5, cy, cx - bw * 0.5 - lead, cy),
                    SchSide::Right => (cx + bw * 0.5, cy, cx + bw * 0.5 + lead, cy),
                    _ => (cx, cy + bh * 0.5, cx, cy + bh * 0.5 + lead),
                };
                out.push(SchPinPos { pin_idx: i, body_x: bx, body_y: by, x: px, y: py, side: p.sch_side });
            }
        }
        SymbolStyle::Connector => {
            let n = spec.pins.len();
            let is_left_side = spec.pins.first().is_some_and(|p| p.sch_side == SchSide::Right);
            let y0 = cy - ((n as f64 - 1.0) * 28.0 * 0.5);
            for (i, _p) in spec.pins.iter().enumerate() {
                let py = y0 + (i as f64) * 28.0;
                if is_left_side {
                    out.push(SchPinPos {
                        pin_idx: i,
                        body_x: cx + bw * 0.5,
                        body_y: py,
                        x: cx + bw * 0.5 + lead,
                        y: py,
                        side: SchSide::Right,
                    });
                } else {
                    out.push(SchPinPos {
                        pin_idx: i,
                        body_x: cx - bw * 0.5,
                        body_y: py,
                        x: cx - bw * 0.5 - lead,
                        y: py,
                        side: SchSide::Left,
                    });
                }
            }
        }
        SymbolStyle::IcBox => {
            let mut left_ids = Vec::new();
            let mut right_ids = Vec::new();
            let mut top_ids = Vec::new();
            let mut bot_ids = Vec::new();
            for (i, p) in spec.pins.iter().enumerate() {
                // Skip unconnected NC/TAB pins to keep IC schematic boxes crisp
                if circuit.pin_net(part_idx, i).is_none()
                    && matches!(p.elec_type, crate::library::PinElecType::NoConnect)
                {
                    continue;
                }
                match p.sch_side {
                    SchSide::Left => left_ids.push(i),
                    SchSide::Right => right_ids.push(i),
                    SchSide::Top => top_ids.push(i),
                    SchSide::Bottom => bot_ids.push(i),
                }
            }
            let mut map: HashMap<usize, SchPinPos> = HashMap::new();
            let place_vert = |ids: &[usize], x_body: f64, x_pin: f64, side: SchSide, m: &mut HashMap<usize, SchPinPos>| {
                let n = ids.len();
                if n == 0 {
                    return;
                }
                let y0 = cy - ((n as f64 - 1.0) * 28.0 * 0.5);
                for (k, &idx) in ids.iter().enumerate() {
                    let y = y0 + (k as f64) * 28.0;
                    m.insert(idx, SchPinPos { pin_idx: idx, body_x: x_body, body_y: y, x: x_pin, y, side });
                }
            };
            let place_horiz = |ids: &[usize], y_body: f64, y_pin: f64, side: SchSide, m: &mut HashMap<usize, SchPinPos>| {
                let n = ids.len();
                if n == 0 {
                    return;
                }
                let x0 = cx - ((n as f64 - 1.0) * 32.0 * 0.5);
                for (k, &idx) in ids.iter().enumerate() {
                    let x = x0 + (k as f64) * 32.0;
                    m.insert(idx, SchPinPos { pin_idx: idx, body_x: x, body_y: y_body, x, y: y_pin, side });
                }
            };

            place_vert(&left_ids, cx - bw * 0.5, cx - bw * 0.5 - lead, SchSide::Left, &mut map);
            place_vert(&right_ids, cx + bw * 0.5, cx + bw * 0.5 + lead, SchSide::Right, &mut map);
            place_horiz(&top_ids, cy - bh * 0.5, cy - bh * 0.5 - lead, SchSide::Top, &mut map);
            place_horiz(&bot_ids, cy + bh * 0.5, cy + bh * 0.5 + lead, SchSide::Bottom, &mut map);

            for i in 0..spec.pins.len() {
                if let Some(pos) = map.remove(&i) {
                    out.push(pos);
                } else {
                    out.push(SchPinPos {
                        pin_idx: i,
                        body_x: cx,
                        body_y: cy,
                        x: cx,
                        y: cy,
                        side: spec.pins[i].sch_side,
                    });
                }
            }
        }
    }

    out
}

/// Compute clean tiered schematic layout and obstacle-avoiding orthogonal wire routes.
pub fn layout_schematic(circuit: &Circuit) -> SchematicLayout {
    let mut columns: Vec<Vec<usize>> = vec![Vec::new(); 5];
    for p_idx in 0..circuit.parts.len() {
        let col = classify_column(circuit, p_idx).min(4);
        columns[col].push(p_idx);
    }
    // Remove empty columns while keeping left-to-right order
    let active_cols: Vec<Vec<usize>> = columns.into_iter().filter(|c| !c.is_empty()).collect();
    let num_cols = active_cols.len().max(1);

    let mut col_widths = vec![0.0_f64; num_cols];
    let mut col_heights = vec![0.0_f64; num_cols];
    let row_gap = 78.0_f64;
    let col_gap = 128.0_f64;

    for (ci, col) in active_cols.iter().enumerate() {
        let mut h_sum = 0.0;
        for (ri, &p_idx) in col.iter().enumerate() {
            let (bw, bh) = symbol_dimensions(p_idx, circuit);
            col_widths[ci] = col_widths[ci].max(bw + 60.0);
            h_sum += bh + 44.0;
            if ri > 0 {
                h_sum += row_gap;
            }
        }
        col_heights[ci] = h_sum;
    }

    let content_w: f64 = col_widths.iter().sum::<f64>() + (num_cols.saturating_sub(1) as f64) * col_gap;
    let content_h: f64 = col_heights.iter().copied().fold(280.0_f64, f64::max);

    let margin_x = 120.0;
    let margin_top = 96.0;
    let margin_bot = 120.0;
    let width = (content_w + margin_x * 2.0).max(1280.0);
    let height = (content_h + margin_top + margin_bot).max(780.0);

    // Center content horizontally inside drafting sheet
    let start_x = (width - content_w) * 0.5;
    let mut part_layouts: Vec<Option<SchPartLayout>> = vec![None; circuit.parts.len()];
    let mut placed_y: HashMap<usize, f64> = HashMap::new();

    let mut cur_x = start_x;
    for (ci, col) in active_cols.iter().enumerate() {
        // Barycenter sort by already-placed neighbors in previous columns
        let mut sorted = col.clone();
        if ci > 0 {
            sorted.sort_by(|&a, &b| {
                let score = |p_idx: usize| -> f64 {
                    let mut sum = 0.0;
                    let mut cnt = 0.0;
                    for net in &circuit.nets {
                        if net.is_ground {
                            continue;
                        }
                        if net.pins.iter().any(|pr| pr.part_idx == p_idx) {
                            for pr in &net.pins {
                                if let Some(&ny) = placed_y.get(&pr.part_idx) {
                                    sum += ny;
                                    cnt += 1.0;
                                }
                            }
                        }
                    }
                    if cnt > 0.0 { sum / cnt } else { height * 0.5 }
                };
                score(a).partial_cmp(&score(b)).unwrap_or(Ordering::Equal)
            });
        }

        let cx = cur_x + col_widths[ci] * 0.5;
        let start_y = margin_top + (height - margin_top - margin_bot - col_heights[ci]).max(0.0) * 0.5;
        let mut cur_y = start_y;

        for &p_idx in &sorted {
            let (bw, bh) = symbol_dimensions(p_idx, circuit);
            let cy = (cur_y + (bh + 44.0) * 0.5).round();
            let pins = compute_pin_positions(p_idx, circuit, cx.round(), cy, bw, bh);
            placed_y.insert(p_idx, cy);
            part_layouts[p_idx] = Some(SchPartLayout {
                part_idx: p_idx,
                cx: cx.round(),
                cy,
                body_w: bw,
                body_h: bh,
                pins,
            });
            cur_y += bh + 44.0 + row_gap;
        }
        cur_x += col_widths[ci] + col_gap;
    }

    let parts: Vec<SchPartLayout> = part_layouts.into_iter().map(|o| o.unwrap()).collect();

    // Build obstacle rectangles (symbol bodies) for orthogonal A* wire routing
    let obstacles: Vec<Rect> = parts
        .iter()
        .map(|p| Rect::from_center(p.cx, p.cy, p.body_w + 18.0, p.body_h + 24.0))
        .collect();

    let grid_step = 12.0_f64;
    let gw = ((width / grid_step).ceil() as usize).max(20);
    let gh = ((height / grid_step).ceil() as usize).max(20);
    let mut blocked = vec![false; gw * gh];
    for r in &obstacles {
        let x0 = ((r.min_x / grid_step).floor() as isize).clamp(0, (gw - 1) as isize) as usize;
        let x1 = ((r.max_x / grid_step).ceil() as isize).clamp(0, (gw - 1) as isize) as usize;
        let y0 = ((r.min_y / grid_step).floor() as isize).clamp(0, (gh - 1) as isize) as usize;
        let y1 = ((r.max_y / grid_step).ceil() as isize).clamp(0, (gh - 1) as isize) as usize;
        for gy in y0..=y1 {
            for gx in x0..=x1 {
                blocked[gy * gw + gx] = true;
            }
        }
    }

    let mut wires: Vec<SchWire> = Vec::new();
    let mut power_symbols: Vec<SchPowerSymbol> = Vec::new();
    let mut net_labels: Vec<(f64, f64, String)> = Vec::new();
    let mut used_cells = vec![0u16; gw * gh];

    for (net_idx, net) in circuit.nets.iter().enumerate() {
        if net.pins.is_empty() {
            continue;
        }

        // Collect all valid pin endpoints on this net
        let mut endpoints: Vec<(f64, f64, SchSide)> = Vec::new();
        for pr in &net.pins {
            let p_lay = &parts[pr.part_idx];
            let pin_pos = &p_lay.pins[pr.pin_idx];
            endpoints.push((pin_pos.x, pin_pos.y, pin_pos.side));
        }

        // 1. GND net: always render crisp local IEEE Ground symbol at each GND pin!
        if net.is_ground {
            for &(px, py, side) in &endpoints {
                let (gx, gy) = match side {
                    SchSide::Bottom => (px, py + 12.0),
                    SchSide::Left => (px - 10.0, py + 14.0),
                    SchSide::Right => (px + 10.0, py + 14.0),
                    SchSide::Top => (px + 14.0, py + 14.0),
                };
                wires.push(SchWire {
                    net_idx,
                    points: vec![(px, py), (gx, py), (gx, gy)],
                });
                power_symbols.push(SchPowerSymbol {
                    x: gx,
                    y: gy,
                    label: net.name.clone(),
                    is_gnd: true,
                    dir_down: true,
                });
            }
            continue;
        }

        // 2. High-fanout power rails (>= 4 pins): use clean local power bar symbols to avoid spaghetti
        let is_power_rail = matches!(net.class, crate::circuit::NetClass::Power { .. })
            || net.name.to_ascii_uppercase().starts_with("V3V3")
            || net.name.to_ascii_uppercase().starts_with("VCC")
            || net.name.to_ascii_uppercase().starts_with("VDD");

        if is_power_rail && endpoints.len() >= 4 {
            for &(px, py, side) in &endpoints {
                let (tx, ty) = match side {
                    SchSide::Top => (px, py - 14.0),
                    SchSide::Left => (px - 10.0, py - 16.0),
                    SchSide::Right => (px + 10.0, py - 16.0),
                    SchSide::Bottom => (px, py + 14.0),
                };
                wires.push(SchWire {
                    net_idx,
                    points: vec![(px, py), (tx, py), (tx, ty)],
                });
                power_symbols.push(SchPowerSymbol {
                    x: tx,
                    y: ty,
                    label: net.name.clone(),
                    is_gnd: false,
                    dir_down: matches!(side, SchSide::Bottom),
                });
            }
            continue;
        }

        // 3. Single-pin named port (e.g. external test/stimulus port): stub + net label
        if endpoints.len() == 1 {
            let (px, py, side) = endpoints[0];
            let dx = match side {
                SchSide::Left => -26.0,
                SchSide::Right => 26.0,
                _ => 0.0,
            };
            let dy = match side {
                SchSide::Top => -22.0,
                SchSide::Bottom => 22.0,
                _ => 0.0,
            };
            wires.push(SchWire {
                net_idx,
                points: vec![(px, py), (px + dx, py + dy)],
            });
            net_labels.push((px + dx, py + dy - 6.0, net.name.clone()));
            continue;
        }

        // 4. Multi-pin signal/local power net: MST + orthogonal A* obstacle-avoiding router
        let mut connected = vec![0usize];
        let mut remaining: Vec<usize> = (1..endpoints.len()).collect();

        while !remaining.is_empty() {
            let mut best_pair = (0usize, 0usize);
            let mut best_dist = f64::INFINITY;
            for &c_idx in &connected {
                for (ri, &r_idx) in remaining.iter().enumerate() {
                    let d = (endpoints[c_idx].0 - endpoints[r_idx].0).abs()
                        + (endpoints[c_idx].1 - endpoints[r_idx].1).abs();
                    if d < best_dist {
                        best_dist = d;
                        best_pair = (c_idx, ri);
                    }
                }
            }
            let src = endpoints[best_pair.0];
            let dst_idx = remaining.remove(best_pair.1);
            let dst = endpoints[dst_idx];
            connected.push(dst_idx);

            let path = route_sch_wire(
                (src.0, src.1),
                (dst.0, dst.1),
                grid_step,
                gw,
                gh,
                &blocked,
                &mut used_cells,
            );
            wires.push(SchWire { net_idx, points: path });
        }

        // Attach a concise net label near the first wire midpoint for readable signal identification
        if let Some(w) = wires.iter().rev().find(|w| w.net_idx == net_idx && w.points.len() >= 2) {
            let mid = w.points.len() / 2;
            let p0 = w.points[mid.saturating_sub(1)];
            let p1 = w.points[mid];
            let lx = 0.5 * (p0.0 + p1.0);
            let ly = 0.5 * (p0.1 + p1.1) - 6.0;
            net_labels.push((lx, ly, net.name.clone()));
        }
    }

    // Detect junction dots where >= 3 wire endpoints/vertices meet on the same net
    let mut pt_counts: HashMap<(usize, i32, i32), usize> = HashMap::new();
    for w in &wires {
        for &(x, y) in &w.points {
            let key = (w.net_idx, (x * 2.0).round() as i32, (y * 2.0).round() as i32);
            *pt_counts.entry(key).or_insert(0) += 1;
        }
    }
    let mut junctions = Vec::new();
    for ((_, kx, ky), cnt) in pt_counts {
        if cnt >= 3 {
            junctions.push((kx as f64 * 0.5, ky as f64 * 0.5));
        }
    }

    SchematicLayout {
        width,
        height,
        parts,
        wires,
        junctions,
        power_symbols,
        net_labels,
    }
}

#[derive(Clone, Copy, Eq, PartialEq)]
struct SchNode {
    f: u32,
    g: u32,
    gx: usize,
    gy: usize,
    dir: u8,
}

impl Ord for SchNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other.f.cmp(&self.f).then_with(|| other.g.cmp(&self.g))
    }
}

impl PartialOrd for SchNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn route_sch_wire(
    start: (f64, f64),
    goal: (f64, f64),
    step: f64,
    gw: usize,
    gh: usize,
    blocked: &[bool],
    used: &mut [u16],
) -> Vec<(f64, f64)> {
    let sx = ((start.0 / step).round() as isize).clamp(1, (gw - 2) as isize) as usize;
    let sy = ((start.1 / step).round() as isize).clamp(1, (gh - 2) as isize) as usize;
    let tx = ((goal.0 / step).round() as isize).clamp(1, (gw - 2) as isize) as usize;
    let ty = ((goal.1 / step).round() as isize).clamp(1, (gh - 2) as isize) as usize;

    let mut best_g = vec![u32::MAX; gw * gh];
    let mut parent = vec![usize::MAX; gw * gh];
    let mut heap = BinaryHeap::new();

    let s_idx = sy * gw + sx;
    let t_idx = ty * gw + tx;
    best_g[s_idx] = 0;
    heap.push(SchNode {
        f: (sx.abs_diff(tx) + sy.abs_diff(ty)) as u32 * 10,
        g: 0,
        gx: sx,
        gy: sy,
        dir: 4,
    });

    const DIRS: [(isize, isize); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];
    let mut found = false;

    while let Some(cur) = heap.pop() {
        let c_idx = cur.gy * gw + cur.gx;
        if cur.g > best_g[c_idx] {
            continue;
        }
        if c_idx == t_idx {
            found = true;
            break;
        }
        for (d_id, &(dx, dy)) in DIRS.iter().enumerate() {
            let nx = cur.gx as isize + dx;
            let ny = cur.gy as isize + dy;
            if nx < 1 || ny < 1 || nx >= (gw - 1) as isize || ny >= (gh - 1) as isize {
                continue;
            }
            let nux = nx as usize;
            let nuy = ny as usize;
            let n_idx = nuy * gw + nux;
            // Allow stepping out of start / into goal even if adjacent to body box
            let is_end = n_idx == t_idx || n_idx == s_idx;
            if !is_end && blocked[n_idx] {
                continue;
            }
            let bend_cost = if cur.dir < 4 && cur.dir != d_id as u8 { 16 } else { 0 };
            let overlap_cost = u32::from(used[n_idx]) * 35;
            let ng = cur.g + 10 + bend_cost + overlap_cost;
            if ng < best_g[n_idx] {
                best_g[n_idx] = ng;
                parent[n_idx] = c_idx;
                let h = (nux.abs_diff(tx) + nuy.abs_diff(ty)) as u32 * 10;
                heap.push(SchNode {
                    f: ng + h,
                    g: ng,
                    gx: nux,
                    gy: nuy,
                    dir: d_id as u8,
                });
            }
        }
    }

    if !found {
        // Clean orthogonal L-shape fallback
        let mid_x = 0.5 * (start.0 + goal.0);
        return vec![start, (mid_x, start.1), (mid_x, goal.1), goal];
    }

    let mut cells = Vec::new();
    let mut cur = t_idx;
    while cur != usize::MAX {
        cells.push((cur % gw, cur / gw));
        used[cur] = used[cur].saturating_add(1);
        if cur == s_idx {
            break;
        }
        cur = parent[cur];
    }
    cells.reverse();

    let mut pts = Vec::with_capacity(cells.len() + 2);
    pts.push(start);
    for &(gx, gy) in &cells {
        pts.push((gx as f64 * step, gy as f64 * step));
    }
    pts.push(goal);

    // Simplify collinear intermediate points while preserving exact orthogonal elbows
    simplify_orthogonal(&pts)
}

fn simplify_orthogonal(pts: &[(f64, f64)]) -> Vec<(f64, f64)> {
    if pts.len() <= 2 {
        return pts.to_vec();
    }
    let mut out = vec![pts[0]];
    for i in 1..(pts.len() - 1) {
        let prev = *out.last().unwrap();
        let cur = pts[i];
        let next = pts[i + 1];
        if (cur.0 - prev.0).abs() < 0.5 && (cur.1 - prev.1).abs() < 0.5 {
            continue;
        }
        let same_x = (prev.0 - cur.0).abs() < 0.5 && (cur.0 - next.0).abs() < 0.5;
        let same_y = (prev.1 - cur.1).abs() < 0.5 && (cur.1 - next.1).abs() < 0.5;
        if !same_x && !same_y {
            out.push(cur);
        }
    }
    out.push(*pts.last().unwrap());
    out
}

/// Render publication-grade schematic PNG image.
pub fn render_schematic_png(circuit: &Circuit, layout: &SchematicLayout, path: &Path) -> Result<(), String> {
    let w = layout.width.ceil() as u32;
    let h = layout.height.ceil() as u32;
    let mut c = Canvas::new(w, h, PAPER_BG);

    // Subtle engineering dot grid
    let mut gy = 24.0;
    while gy < layout.height - 20.0 {
        let mut gx = 24.0;
        while gx < layout.width - 20.0 {
            c.fill_circle(gx as f32, gy as f32, 0.9, GRID_DOT);
            gx += 24.0;
        }
        gy += 24.0;
    }

    // Double engineering drafting border
    c.stroke_rect(14.0, 14.0, (w - 28) as f32, (h - 28) as f32, 2.0, FRAME_COL);
    c.stroke_rect(20.0, 20.0, (w - 40) as f32, (h - 40) as f32, 1.0, FRAME_COL);

    // Wires first
    for wire in &layout.wires {
        for seg in wire.points.windows(2) {
            c.draw_line(
                seg[0].0 as f32,
                seg[0].1 as f32,
                seg[1].0 as f32,
                seg[1].1 as f32,
                2.1,
                WIRE_COL,
            );
        }
    }

    // Junction dots
    for &(jx, jy) in &layout.junctions {
        c.fill_circle(jx as f32, jy as f32, 4.2, WIRE_COL);
    }

    // Power & GND symbols
    for ps in &layout.power_symbols {
        let x = ps.x as f32;
        let y = ps.y as f32;
        if ps.is_gnd {
            c.draw_line(x - 12.0, y, x + 12.0, y, 2.2, PWR_COL);
            c.draw_line(x - 8.0, y + 5.0, x + 8.0, y + 5.0, 2.0, PWR_COL);
            c.draw_line(x - 4.0, y + 10.0, x + 4.0, y + 10.0, 1.8, PWR_COL);
            c.draw_text("GND", x, y + 15.0, 10.0, 1.1, PWR_COL, TextAlign::Center);
        } else if ps.dir_down {
            c.draw_line(x - 9.0, y, x + 9.0, y, 2.4, PWR_COL);
            c.draw_text(&ps.label, x, y + 5.0, 10.5, 1.2, PWR_COL, TextAlign::Center);
        } else {
            c.draw_line(x - 9.0, y, x + 9.0, y, 2.4, PWR_COL);
            c.draw_line(x, y, x - 4.0, y + 5.0, 1.8, PWR_COL);
            c.draw_line(x, y, x + 4.0, y + 5.0, 1.8, PWR_COL);
            c.draw_text(&ps.label, x, y - 15.0, 10.5, 1.2, PWR_COL, TextAlign::Center);
        }
    }

    // Components
    for pl in &layout.parts {
        draw_schematic_part(&mut c, circuit, pl);
    }

    // Net labels (with subtle white halo background for crystal readability)
    for (lx, ly, label) in &layout.net_labels {
        let tw = Canvas::measure_text(label, 10.5) + 8.0;
        c.fill_rounded_rect(*lx as f32 - tw * 0.5, *ly as f32 - 3.0, tw, 15.0, 3.0, PAPER_BG.with_alpha(230));
        c.draw_text(label, *lx as f32, *ly as f32, 10.5, 1.2, LABEL_COL, TextAlign::Center);
    }

    // Professional IEEE Title Block in bottom-right corner
    let tb_w = 380.0_f32;
    let tb_h = 74.0_f32;
    let tb_x = (w as f32) - 20.0 - tb_w;
    let tb_y = (h as f32) - 20.0 - tb_h;
    c.fill_rect(tb_x, tb_y, tb_w, tb_h, Color::rgb(246, 246, 241));
    c.stroke_rect(tb_x, tb_y, tb_w, tb_h, 1.5, FRAME_COL);
    c.draw_line(tb_x, tb_y + 30.0, tb_x + tb_w, tb_y + 30.0, 1.0, FRAME_COL);
    c.draw_line(tb_x, tb_y + 52.0, tb_x + tb_w, tb_y + 52.0, 1.0, FRAME_COL);
    c.draw_text(&circuit.board.name, tb_x + 12.0, tb_y + 9.0, 13.0, 1.5, FRAME_COL, TextAlign::Left);
    c.draw_text(
        &format!(
            "Board: {:.0}x{:.0}mm  |  {}L  |  {} Parts  |  {} Nets",
            circuit.board.width_mm,
            circuit.board.height_mm,
            circuit.board.layers,
            circuit.parts.len(),
            circuit.nets.len()
        ),
        tb_x + 12.0,
        tb_y + 36.0,
        10.5,
        1.1,
        VAL_COL,
        TextAlign::Left,
    );
    c.draw_text(
        &format!("Generated by kirch v{}  (Pure-Rust AI-Native EDA)", env!("CARGO_PKG_VERSION")),
        tb_x + 12.0,
        tb_y + 58.0,
        10.0,
        1.0,
        LABEL_COL,
        TextAlign::Left,
    );

    c.save_png(path)
}

fn draw_schematic_part(c: &mut Canvas, circuit: &Circuit, pl: &SchPartLayout) {
    let part = &circuit.parts[pl.part_idx];
    let cx = pl.cx as f32;
    let cy = pl.cy as f32;
    let bw = pl.body_w as f32;
    let bh = pl.body_h as f32;

    // Draw pin lead stubs
    for pin_pos in &pl.pins {
        if (pin_pos.x - pin_pos.body_x).abs() < 0.5 && (pin_pos.y - pin_pos.body_y).abs() < 0.5 {
            continue;
        }
        c.draw_line(
            pin_pos.body_x as f32,
            pin_pos.body_y as f32,
            pin_pos.x as f32,
            pin_pos.y as f32,
            2.0,
            SYM_STROKE,
        );
        // Pin terminal ring if unconnected
        if circuit.pin_net(pl.part_idx, pin_pos.pin_idx).is_none() {
            c.stroke_circle(pin_pos.x as f32, pin_pos.y as f32, 3.0, 1.2, SYM_STROKE);
        }
    }

    match part.spec.symbol {
        SymbolStyle::Resistor => {
            // IEEE zigzag resistor symbol
            let x0 = cx - bw * 0.5;
            let step = bw / 6.0;
            let amp = 9.0_f32;
            let pts = [
                (x0, cy),
                (x0 + step * 0.5, cy - amp),
                (x0 + step * 1.5, cy + amp),
                (x0 + step * 2.5, cy - amp),
                (x0 + step * 3.5, cy + amp),
                (x0 + step * 4.5, cy - amp),
                (x0 + step * 5.5, cy + amp),
                (x0 + bw, cy),
            ];
            for seg in pts.windows(2) {
                c.draw_line(seg[0].0, seg[0].1, seg[1].0, seg[1].1, 2.2, SYM_STROKE);
            }
        }
        SymbolStyle::Capacitor | SymbolStyle::CapacitorPol => {
            let gap = 5.5_f32;
            c.draw_line(cx - bw * 0.5, cy, cx - gap, cy, 2.0, SYM_STROKE);
            c.draw_line(cx + gap, cy, cx + bw * 0.5, cy, 2.0, SYM_STROKE);
            c.draw_line(cx - gap, cy - 15.0, cx - gap, cy + 15.0, 2.8, SYM_STROKE);
            c.draw_line(cx + gap, cy - 15.0, cx + gap, cy + 15.0, 2.8, SYM_STROKE);
            if part.spec.symbol == SymbolStyle::CapacitorPol {
                c.draw_text("+", cx - gap - 10.0, cy - 18.0, 10.0, 1.2, SYM_STROKE, TextAlign::Center);
            }
        }
        SymbolStyle::Inductor => {
            let coils = 4;
            let r = bw / (coils as f32 * 2.0);
            for k in 0..coils {
                let ax = cx - bw * 0.5 + r + (k as f32) * 2.0 * r;
                c.draw_arc(ax, cy, r, 180.0, 360.0, 2.2, SYM_STROKE);
            }
        }
        SymbolStyle::Fuse => {
            c.fill_rect(cx - 24.0, cy - 9.0, 48.0, 18.0, SYM_FILL);
            c.stroke_rect(cx - 24.0, cy - 9.0, 48.0, 18.0, 2.0, SYM_STROKE);
            c.draw_line(cx - bw * 0.5, cy, cx + bw * 0.5, cy, 1.8, SYM_STROKE);
        }
        SymbolStyle::Diode | SymbolStyle::Schottky | SymbolStyle::Zener | SymbolStyle::Led => {
            c.draw_line(cx - bw * 0.5, cy, cx - 10.0, cy, 2.0, SYM_STROKE);
            c.draw_line(cx + 10.0, cy, cx + bw * 0.5, cy, 2.0, SYM_STROKE);
            c.fill_triangle((cx - 10.0, cy - 12.0), (cx - 10.0, cy + 12.0), (cx + 10.0, cy), SYM_STROKE);
            c.draw_line(cx + 10.0, cy - 12.0, cx + 10.0, cy + 12.0, 2.5, SYM_STROKE);
            if part.spec.symbol == SymbolStyle::Schottky {
                c.draw_line(cx + 10.0, cy - 12.0, cx + 15.0, cy - 12.0, 2.0, SYM_STROKE);
                c.draw_line(cx + 10.0, cy + 12.0, cx + 5.0, cy + 12.0, 2.0, SYM_STROKE);
            } else if part.spec.symbol == SymbolStyle::Zener {
                c.draw_line(cx + 10.0, cy - 12.0, cx + 15.0, cy - 16.0, 2.0, SYM_STROKE);
                c.draw_line(cx + 10.0, cy + 12.0, cx + 5.0, cy + 16.0, 2.0, SYM_STROKE);
            } else if part.spec.symbol == SymbolStyle::Led {
                // Two emission arrows
                c.draw_line(cx - 2.0, cy - 15.0, cx + 8.0, cy - 25.0, 1.6, Color::rgb(40, 160, 60));
                c.draw_line(cx + 7.0, cy - 15.0, cx + 17.0, cy - 25.0, 1.6, Color::rgb(40, 160, 60));
            }
        }
        SymbolStyle::Npn | SymbolStyle::Pnp | SymbolStyle::Nmos | SymbolStyle::Pmos => {
            c.fill_circle(cx, cy, 26.0, SYM_FILL);
            c.stroke_circle(cx, cy, 26.0, 2.0, SYM_STROKE);
            c.draw_line(cx - 8.0, cy - 14.0, cx - 8.0, cy + 14.0, 2.8, SYM_STROKE);
            c.draw_line(cx - bw * 0.5, cy, cx - 8.0, cy, 2.0, SYM_STROKE);
            c.draw_line(cx - 8.0, cy - 7.0, cx + 10.0, cy - 18.0, 2.0, SYM_STROKE);
            c.draw_line(cx + 10.0, cy - 18.0, cx + 10.0, cy - bh * 0.5, 2.0, SYM_STROKE);
            c.draw_line(cx - 8.0, cy + 7.0, cx + 10.0, cy + 18.0, 2.0, SYM_STROKE);
            c.draw_line(cx + 10.0, cy + 18.0, cx + 10.0, cy + bh * 0.5, 2.0, SYM_STROKE);
        }
        SymbolStyle::OpAmp => {
            let p0 = (cx - bw * 0.5, cy - bh * 0.5);
            let p1 = (cx - bw * 0.5, cy + bh * 0.5);
            let p2 = (cx + bw * 0.5, cy);
            c.fill_triangle(p0, p1, p2, SYM_FILL);
            c.draw_line(p0.0, p0.1, p1.0, p1.1, 2.3, SYM_STROKE);
            c.draw_line(p1.0, p1.1, p2.0, p2.1, 2.3, SYM_STROKE);
            c.draw_line(p2.0, p2.1, p0.0, p0.1, 2.3, SYM_STROKE);
            c.draw_text("+", cx - bw * 0.5 + 10.0, cy - 21.0, 12.0, 1.5, SYM_STROKE, TextAlign::Center);
            c.draw_text("-", cx - bw * 0.5 + 10.0, cy + 11.0, 12.0, 1.5, SYM_STROKE, TextAlign::Center);
        }
        SymbolStyle::Crystal => {
            c.draw_line(cx - bw * 0.5, cy, cx - 14.0, cy, 2.0, SYM_STROKE);
            c.draw_line(cx + 14.0, cy, cx + bw * 0.5, cy, 2.0, SYM_STROKE);
            c.draw_line(cx - 14.0, cy - 14.0, cx - 14.0, cy + 14.0, 2.4, SYM_STROKE);
            c.draw_line(cx + 14.0, cy - 14.0, cx + 14.0, cy + 14.0, 2.4, SYM_STROKE);
            c.fill_rect(cx - 8.0, cy - 16.0, 16.0, 32.0, SYM_FILL);
            c.stroke_rect(cx - 8.0, cy - 16.0, 16.0, 32.0, 2.0, SYM_STROKE);
        }
        SymbolStyle::Switch => {
            c.draw_line(cx - bw * 0.5, cy, cx - 14.0, cy, 2.0, SYM_STROKE);
            c.draw_line(cx + 14.0, cy, cx + bw * 0.5, cy, 2.0, SYM_STROKE);
            c.stroke_circle(cx - 14.0, cy, 3.5, 1.8, SYM_STROKE);
            c.stroke_circle(cx + 14.0, cy, 3.5, 1.8, SYM_STROKE);
            c.draw_line(cx - 11.0, cy - 2.0, cx + 12.0, cy - 14.0, 2.2, SYM_STROKE);
        }
        SymbolStyle::IcBox | SymbolStyle::Connector => {
            c.fill_rounded_rect(cx - bw * 0.5, cy - bh * 0.5, bw, bh, 4.0, SYM_FILL);
            c.stroke_rounded_rect(cx - bw * 0.5, cy - bh * 0.5, bw, bh, 4.0, 2.2, SYM_STROKE);
            for pin_pos in &pl.pins {
                if (pin_pos.x - pin_pos.body_x).abs() < 0.5 && (pin_pos.y - pin_pos.body_y).abs() < 0.5 {
                    continue;
                }
                let pdef = &part.spec.pins[pin_pos.pin_idx];
                match pin_pos.side {
                    SchSide::Left => {
                        c.draw_text(&pdef.name, pin_pos.body_x as f32 + 6.0, pin_pos.body_y as f32 - 5.0, 9.5, 1.1, PIN_TEXT_COL, TextAlign::Left);
                    }
                    SchSide::Right => {
                        c.draw_text(&pdef.name, pin_pos.body_x as f32 - 6.0, pin_pos.body_y as f32 - 5.0, 9.5, 1.1, PIN_TEXT_COL, TextAlign::Right);
                    }
                    SchSide::Top => {
                        c.draw_text(&pdef.name, pin_pos.body_x as f32, pin_pos.body_y as f32 + 6.0, 9.0, 1.0, PIN_TEXT_COL, TextAlign::Center);
                    }
                    SchSide::Bottom => {
                        c.draw_text(&pdef.name, pin_pos.body_x as f32, pin_pos.body_y as f32 - 14.0, 9.0, 1.0, PIN_TEXT_COL, TextAlign::Center);
                    }
                }
            }
        }
    }

    // Reference designator (above) and Value (below)
    let top_y = cy - bh * 0.5 - 18.0;
    let bot_y = cy + bh * 0.5 + 8.0;
    let ref_y = if matches!(part.spec.symbol, SymbolStyle::IcBox | SymbolStyle::OpAmp) {
        top_y - 16.0
    } else {
        top_y
    };
    c.draw_text(&part.designator, cx, ref_y, 12.0, 1.4, REF_COL, TextAlign::Center);
    c.draw_text(&part.value_str, cx, bot_y + 12.0, 10.5, 1.1, VAL_COL, TextAlign::Center);
}

/// Export a clean standalone scalable SVG schematic file.
pub fn render_schematic_svg(circuit: &Circuit, layout: &SchematicLayout, path: &Path) -> Result<(), String> {
    let mut svg = String::with_capacity(8192);
    let _ = writeln!(
        svg,
        r##"<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="{:.0}" height="{:.0}" viewBox="0 0 {:.0} {:.0}">
<rect width="100%" height="100%" fill="#FCFBF7"/>
<rect x="14" y="14" width="{:.0}" height="{:.0}" fill="none" stroke="#344054" stroke-width="2"/>
<rect x="20" y="20" width="{:.0}" height="{:.0}" fill="none" stroke="#344054" stroke-width="1"/>"##,
        layout.width,
        layout.height,
        layout.width,
        layout.height,
        layout.width - 28.0,
        layout.height - 28.0,
        layout.width - 40.0,
        layout.height - 40.0
    );

    // Wires
    for w in &layout.wires {
        if w.points.len() < 2 {
            continue;
        }
        let pts: Vec<String> = w.points.iter().map(|(x, y)| format!("{x:.1},{y:.1}")).collect();
        let _ = writeln!(
            svg,
            r##"<polyline points="{}" fill="none" stroke="#107634" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"/>"##,
            pts.join(" ")
        );
    }

    // Junctions
    for &(jx, jy) in &layout.junctions {
        let _ = writeln!(svg, r##"<circle cx="{jx:.1}" cy="{jy:.1}" r="4" fill="#107634"/>"##);
    }

    // Power symbols
    for ps in &layout.power_symbols {
        if ps.is_gnd {
            let _ = writeln!(
                svg,
                r##"<g stroke="#B02424" stroke-width="2"><line x1="{:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}"/><line x1="{:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}"/><line x1="{:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}"/></g>"##,
                ps.x - 12.0, ps.y, ps.x + 12.0, ps.y,
                ps.x - 8.0, ps.y + 5.0, ps.x + 8.0, ps.y + 5.0,
                ps.x - 4.0, ps.y + 10.0, ps.x + 4.0, ps.y + 10.0,
            );
        } else {
            let _ = writeln!(
                svg,
                r##"<line x1="{:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="#B02424" stroke-width="2.4"/><text x="{:.1}" y="{:.1}" font-family="monospace" font-size="11" fill="#B02424" text-anchor="middle">{}</text>"##,
                ps.x - 9.0, ps.y, ps.x + 9.0, ps.y,
                ps.x, if ps.dir_down { ps.y + 14.0 } else { ps.y - 6.0 },
                xml_escape(&ps.label)
            );
        }
    }

    // Parts
    for pl in &layout.parts {
        let part = &circuit.parts[pl.part_idx];
        let x = pl.cx - pl.body_w * 0.5;
        let y = pl.cy - pl.body_h * 0.5;
        for pp in &pl.pins {
            if (pp.x - pp.body_x).abs() < 0.5 && (pp.y - pp.body_y).abs() < 0.5 {
                continue;
            }
            let _ = writeln!(
                svg,
                r##"<line x1="{:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="#8A1C1C" stroke-width="2"/>"##,
                pp.body_x, pp.body_y, pp.x, pp.y
            );
        }
        if part.spec.symbol == SymbolStyle::OpAmp {
            let _ = writeln!(
                svg,
                r##"<polygon points="{:.1},{:.1} {:.1},{:.1} {:.1},{:.1}" fill="#FFF9E2" stroke="#8A1C1C" stroke-width="2.2"/>"##,
                x, y, x, y + pl.body_h, x + pl.body_w, pl.cy
            );
        } else {
            let _ = writeln!(
                svg,
                r##"<rect x="{x:.1}" y="{y:.1}" width="{:.1}" height="{:.1}" rx="3" fill="#FFF9E2" stroke="#8A1C1C" stroke-width="2"/>"##,
                pl.body_w, pl.body_h
            );
        }
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-family="monospace" font-size="12" font-weight="bold" fill="#12427A" text-anchor="middle">{}</text>"##,
            pl.cx,
            y - 8.0,
            xml_escape(&part.designator)
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-family="monospace" font-size="11" fill="#384658" text-anchor="middle">{}</text>"##,
            pl.cx,
            y + pl.body_h + 15.0,
            xml_escape(&part.value_str)
        );
    }

    // Net labels
    for (lx, ly, label) in &layout.net_labels {
        let _ = writeln!(
            svg,
            r##"<text x="{lx:.1}" y="{ly:.1}" font-family="monospace" font-size="11" fill="#145894" text-anchor="middle">{}</text>"##,
            xml_escape(label)
        );
    }

    // Title block
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.1}" font-family="monospace" font-size="13" font-weight="bold" fill="#344054" text-anchor="end">{} — kirch v{}</text></svg>"##,
        layout.width - 32.0,
        layout.height - 32.0,
        xml_escape(&circuit.board.name),
        env!("CARGO_PKG_VERSION")
    );

    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create dir {}: {e}", parent.display()))?;
    }
    fs::write(path, svg).map_err(|e| format!("failed to write SVG {}: {e}", path.display()))
}

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::parse_kirch;

    #[test]
    fn test_schematic_layout_and_svg_png_export() {
        let dsl = r#"
            board "Test Amp" { size: 40mm x 30mm }
            parts {
                R1: res_0603 = 10k
                R2: res_0603 = 10k
                C1: cap_0603 = 22nF
                C2: cap_0603 = 11nF
                U1: opamp_soic8 = OPA134
            }
            nets {
                VIN  { R1.1 }
                N1   { R1.2, R2.1, C1.1 }
                N2   { R2.2, C2.1, U1.INP }
                VOUT { U1.OUT, U1.INM, C1.2 }
                GND  { C2.2 }
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let lay = layout_schematic(&c);
        assert_eq!(lay.parts.len(), 5);
        assert!(!lay.wires.is_empty());

        let tmp = std::env::temp_dir().join("kirch_sch_test");
        let svg_p = tmp.join("sch.svg");
        let png_p = tmp.join("sch.png");
        render_schematic_svg(&c, &lay, &svg_p).unwrap();
        render_schematic_png(&c, &lay, &png_p).unwrap();
        let svg_txt = std::fs::read_to_string(&svg_p).unwrap();
        assert!(svg_txt.contains("<svg") && svg_txt.contains("OPA134"));
        assert!(std::fs::metadata(&png_p).unwrap().len() > 2000);
        let _ = std::fs::remove_dir_all(&tmp);
    }
}
