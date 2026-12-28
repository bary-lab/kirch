//! GND copper pour (with thermal relief spokes and dead-copper island removal),
//! pad-avoiding silkscreen label placement, and realistic 2D ENIG soldermask PCB PNG renderer.

use std::collections::VecDeque;
use std::path::Path;

use crate::canvas::{Canvas, Color, TextAlign};
use crate::circuit::{Circuit, MaskColor};
use crate::library::{PadShape, PartKind};
use crate::math::{Point, Rect, point_to_segment_dist};
use crate::pcb::{CopperLayer, CopperPour, PcbBoard, SilkLabel, TraceSegment};

const POUR_RES_MM: f64 = 0.20;

/// Generate GND / `@pour` copper fills with clearance moats, thermal relief spokes, and dead-copper pruning.
pub fn generate_copper_pours(circuit: &Circuit, board: &mut PcbBoard) {
    board.pours.clear();

    let pour_nets: Vec<usize> = circuit
        .nets
        .iter()
        .enumerate()
        .filter(|(_, n)| n.is_pour || n.is_ground)
        .map(|(i, _)| i)
        .collect();
    if pour_nets.is_empty() {
        return;
    }

    let net_idx = pour_nets[0]; // Primary pour net (typically GND)
    let target_layers: Vec<CopperLayer> = if board.layers >= 4 {
        vec![CopperLayer::FCu, CopperLayer::In1Cu, CopperLayer::BCu]
    } else {
        vec![CopperLayer::FCu, CopperLayer::BCu]
    };

    let cols = ((board.width_mm / POUR_RES_MM).floor() as usize).max(10);
    let rows = ((board.height_mm / POUR_RES_MM).floor() as usize).max(10);
    let rules = &circuit.board.rules;
    let clearance = (rules.clearance_mm + 0.08).max(0.26);
    let edge_clr = (rules.edge_clearance_mm + 0.05).max(0.50);

    for layer in target_layers {
        let mut cells = vec![true; cols * rows];

        // 1. Edge pullback
        for y in 0..rows {
            let wy = (y as f64 + 0.5) * POUR_RES_MM;
            for x in 0..cols {
                let wx = (x as f64 + 0.5) * POUR_RES_MM;
                if wx < edge_clr
                    || wx > board.width_mm - edge_clr
                    || wy < edge_clr
                    || wy > board.height_mm - edge_clr
                {
                    cells[y * cols + x] = false;
                }
            }
        }

        // 2. Subtract foreign pads (clearance moat) and own-net pads (thermal relief moat)
        let mut thermal_spokes: Vec<TraceSegment> = Vec::new();
        for pad in &board.pads {
            if !pad.on_layer(layer) {
                continue;
            }
            let same_net = pad.net_idx == Some(net_idx);
            let moat = if same_net { 0.28 } else { clearance };
            let r = pad.rect().expand(moat);
            clear_rect(&mut cells, cols, rows, r);

            if same_net {
                // Add 4 thermal relief spokes connecting pad center out into the surrounding pour
                let spoke_w = 0.25;
                let reach_x = pad.w * 0.5 + moat + 0.22;
                let reach_y = pad.h * 0.5 + moat + 0.22;
                let candidates = [
                    (pad.x - reach_x, pad.y),
                    (pad.x + reach_x, pad.y),
                    (pad.x, pad.y - reach_y),
                    (pad.x, pad.y + reach_y),
                ];
                for &(tx, ty) in &candidates {
                    if tx > edge_clr
                        && tx < board.width_mm - edge_clr
                        && ty > edge_clr
                        && ty < board.height_mm - edge_clr
                    {
                        // Verify spoke tip doesn't intrude into any foreign pad/trace clearance
                        let tip = Point::new(tx, ty);
                        let safe = board.pads.iter().all(|other| {
                            other.net_idx == Some(net_idx)
                                || !other.on_layer(layer)
                                || other.rect().dist_to_point(tip) >= clearance
                        }) && board.traces.iter().all(|tr| {
                            tr.net_idx == net_idx
                                || tr.layer != layer
                                || point_to_segment_dist(tip, Point::new(tr.x0, tr.y0), Point::new(tr.x1, tr.y1))
                                    >= tr.width * 0.5 + clearance
                        });
                        if safe {
                            thermal_spokes.push(TraceSegment {
                                net_idx,
                                layer,
                                x0: pad.x,
                                y0: pad.y,
                                x1: tx,
                                y1: ty,
                                width: spoke_w,
                            });
                        }
                    }
                }
            }
        }

        // 3. Subtract foreign traces on this layer
        for tr in &board.traces {
            if tr.layer != layer || tr.net_idx == net_idx {
                continue;
            }
            let rad = tr.width * 0.5 + clearance;
            clear_segment(&mut cells, cols, rows, tr, rad);
        }

        // 4. Subtract foreign vias (all layers)
        for v in &board.vias {
            if v.net_idx == net_idx {
                continue;
            }
            let rad = v.size * 0.5 + clearance;
            clear_circle(&mut cells, cols, rows, v.x, v.y, rad);
        }

        // 4b. Subtract board keepout zones, internal cutouts & mechanical mounting holes from copper pour
        for ko in &circuit.board.keepouts {
            clear_rect(&mut cells, cols, rows, ko.rect.expand(clearance));
        }
        for co in &circuit.board.cutouts {
            clear_rect(&mut cells, cols, rows, co.rect.expand(clearance.max(0.25)));
        }
        let pour_net_name = &circuit.nets[net_idx].name;
        for mh in &circuit.board.mounting_holes {
            let same_net_pth = mh.pad_mm.is_some()
                && mh
                    .net_name
                    .as_deref()
                    .is_some_and(|n| n.eq_ignore_ascii_case(pour_net_name));
            if !same_net_pth {
                clear_circle(&mut cells, cols, rows, mh.x_mm, mh.y_mm, mh.keepout_radius_mm() + clearance);
            }
        }
        // Clip rounded board corners from copper pour when corner_radius > edge_clr
        let cr_pour = (circuit.board.corner_radius_mm - edge_clr).max(0.0);
        if cr_pour > 0.1 {
            let centers = [
                (edge_clr + cr_pour, edge_clr + cr_pour, true, true),
                (board.width_mm - edge_clr - cr_pour, edge_clr + cr_pour, false, true),
                (edge_clr + cr_pour, board.height_mm - edge_clr - cr_pour, true, false),
                (board.width_mm - edge_clr - cr_pour, board.height_mm - edge_clr - cr_pour, false, false),
            ];
            let r2 = cr_pour * cr_pour;
            for y in 0..rows {
                let wy = (y as f64 + 0.5) * POUR_RES_MM;
                for x in 0..cols {
                    if !cells[y * cols + x] {
                        continue;
                    }
                    let wx = (x as f64 + 0.5) * POUR_RES_MM;
                    for &(cx, cy, left, top) in &centers {
                        let in_quad = if left { wx < cx } else { wx > cx }
                            && if top { wy < cy } else { wy > cy };
                        if in_quad && (wx - cx).powi(2) + (wy - cy).powi(2) > r2 {
                            cells[y * cols + x] = false;
                        }
                    }
                }
            }
        }

        // 5. Remove floating/unconnected dead-copper islands (BFS connectivity to same-net pads/vias/spokes/traces) & tiny slivers (< 2.5 mm^2)
        let dead_islands_removed = prune_floating_copper_islands(
            board,
            net_idx,
            layer,
            &thermal_spokes,
            &mut cells,
            cols,
            rows,
            POUR_RES_MM,
            62,
        );

        board.pours.push(CopperPour {
            net_idx,
            layer,
            resolution_mm: POUR_RES_MM,
            cols,
            rows,
            cells,
            thermal_spokes,
            dead_islands_removed,
        });
    }
}

#[inline(never)]
fn paint_rect(cells: &mut [bool], cols: usize, rows: usize, res: f64, rect: Rect, val: bool) {
    let x0 = ((rect.min_x / res).floor() as isize).clamp(0, (cols - 1) as isize) as usize;
    let x1 = ((rect.max_x / res).ceil() as isize).clamp(0, (cols - 1) as isize) as usize;
    let y0 = ((rect.min_y / res).floor() as isize).clamp(0, (rows - 1) as isize) as usize;
    let y1 = ((rect.max_y / res).ceil() as isize).clamp(0, (rows - 1) as isize) as usize;
    for y in y0..=y1 {
        let wy = (y as f64 + 0.5) * res;
        for x in x0..=x1 {
            if rect.contains(Point::new((x as f64 + 0.5) * res, wy)) {
                cells[y * cols + x] = val;
            }
        }
    }
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn paint_circle(cells: &mut [bool], cols: usize, rows: usize, res: f64, cx: f64, cy: f64, rad: f64, val: bool) {
    let x0 = (((cx - rad) / res).floor() as isize).clamp(0, (cols - 1) as isize) as usize;
    let x1 = (((cx + rad) / res).ceil() as isize).clamp(0, (cols - 1) as isize) as usize;
    let y0 = (((cy - rad) / res).floor() as isize).clamp(0, (rows - 1) as isize) as usize;
    let y1 = (((cy + rad) / res).ceil() as isize).clamp(0, (rows - 1) as isize) as usize;
    let r2 = rad * rad;
    for y in y0..=y1 {
        let dy = (y as f64 + 0.5) * res - cy;
        for x in x0..=x1 {
            let dx = (x as f64 + 0.5) * res - cx;
            if dx * dx + dy * dy <= r2 {
                cells[y * cols + x] = val;
            }
        }
    }
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn paint_segment(cells: &mut [bool], cols: usize, rows: usize, res: f64, tr: &TraceSegment, rad: f64, val: bool) {
    let a = Point::new(tr.x0, tr.y0);
    let b = Point::new(tr.x1, tr.y1);
    let x0 = (((tr.x0.min(tr.x1) - rad) / res).floor() as isize).clamp(0, (cols - 1) as isize) as usize;
    let x1 = (((tr.x0.max(tr.x1) + rad) / res).ceil() as isize).clamp(0, (cols - 1) as isize) as usize;
    let y0 = (((tr.y0.min(tr.y1) - rad) / res).floor() as isize).clamp(0, (rows - 1) as isize) as usize;
    let y1 = (((tr.y0.max(tr.y1) + rad) / res).ceil() as isize).clamp(0, (rows - 1) as isize) as usize;
    for y in y0..=y1 {
        let wy = (y as f64 + 0.5) * res;
        for x in x0..=x1 {
            if point_to_segment_dist(Point::new((x as f64 + 0.5) * res, wy), a, b) <= rad {
                cells[y * cols + x] = val;
            }
        }
    }
}

fn clear_rect(cells: &mut [bool], cols: usize, rows: usize, rect: Rect) {
    paint_rect(cells, cols, rows, POUR_RES_MM, rect, false);
}

fn clear_circle(cells: &mut [bool], cols: usize, rows: usize, cx: f64, cy: f64, rad: f64) {
    paint_circle(cells, cols, rows, POUR_RES_MM, cx, cy, rad, false);
}

fn clear_segment(cells: &mut [bool], cols: usize, rows: usize, tr: &TraceSegment, rad: f64) {
    paint_segment(cells, cols, rows, POUR_RES_MM, tr, rad, false);
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn build_pour_anchors(
    board: &PcbBoard,
    net_idx: usize,
    layer: CopperLayer,
    thermal_spokes: &[TraceSegment],
    cols: usize,
    rows: usize,
    res: f64,
) -> Vec<bool> {
    let mut anchored = vec![false; cols * rows];
    for v in &board.vias {
        if v.net_idx == net_idx {
            paint_circle(&mut anchored, cols, rows, res, v.x, v.y, v.size * 0.5 + res * 1.2, true);
        }
    }
    for sp in thermal_spokes {
        paint_circle(&mut anchored, cols, rows, res, sp.x1, sp.y1, sp.width * 0.5 + res * 1.5, true);
    }
    for pad in &board.pads {
        if pad.net_idx == Some(net_idx) && pad.on_layer(layer) {
            paint_rect(&mut anchored, cols, rows, res, pad.rect().expand(res * 1.5), true);
        }
    }
    for tr in &board.traces {
        if tr.net_idx == net_idx && tr.layer == layer {
            paint_segment(&mut anchored, cols, rows, res, tr, tr.width * 0.5 + res * 1.2, true);
        }
    }
    anchored
}

/// Shared BFS flood-fill over copper pour grid: when `prune` is true, clears floating/tiny islands in-place.
/// Returns number of floating/pruned islands found.
#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn scan_floating_islands(
    board: &PcbBoard,
    net_idx: usize,
    layer: CopperLayer,
    thermal_spokes: &[TraceSegment],
    cells: &mut [bool],
    cols: usize,
    rows: usize,
    res: f64,
    min_cells: usize,
    prune: bool,
) -> usize {
    if cols == 0 || rows == 0 || cells.len() != cols * rows {
        return 0;
    }
    let anchored = build_pour_anchors(board, net_idx, layer, thermal_spokes, cols, rows, res);
    let any_anchor = anchored.iter().any(|&a| a);
    if !prune && !any_anchor {
        return 0;
    }
    let mut visited = vec![false; cols * rows];
    let mut queue = VecDeque::new();
    let mut comp = Vec::new();
    let mut count = 0usize;

    for start in 0..(cols * rows) {
        if !cells[start] || visited[start] {
            continue;
        }
        visited[start] = true;
        queue.push_back(start);
        comp.clear();
        let mut connected = false;

        while let Some(idx) = queue.pop_front() {
            comp.push(idx);
            if anchored[idx] {
                connected = true;
            }
            let x = idx % cols;
            let y = idx / cols;
            let nbrs = [
                (x > 0).then(|| idx - 1),
                (x + 1 < cols).then(|| idx + 1),
                (y > 0).then(|| idx - cols),
                (y + 1 < rows).then(|| idx + cols),
            ];
            for n in nbrs.into_iter().flatten() {
                if cells[n] && !visited[n] {
                    visited[n] = true;
                    queue.push_back(n);
                }
            }
        }

        let bad = if prune {
            comp.len() < min_cells || (any_anchor && !connected)
        } else {
            !connected
        };
        if bad {
            if prune {
                for &idx in &comp {
                    cells[idx] = false;
                }
            }
            count += 1;
        }
    }
    count
}

/// BFS flood-fill pruning of unconnected (floating EMI antenna) and sub-minimum copper pour islands.
#[allow(clippy::too_many_arguments)]
pub fn prune_floating_copper_islands(
    board: &PcbBoard,
    net_idx: usize,
    layer: CopperLayer,
    thermal_spokes: &[TraceSegment],
    cells: &mut [bool],
    cols: usize,
    rows: usize,
    res: f64,
    min_cells: usize,
) -> usize {
    scan_floating_islands(board, net_idx, layer, thermal_spokes, cells, cols, rows, res, min_cells, true)
}

/// Count unpruned floating (electrically isolated) copper islands remaining in a `CopperPour`.
pub fn count_floating_copper_islands(board: &PcbBoard, pour: &CopperPour) -> usize {
    let mut tmp = pour.cells.clone();
    scan_floating_islands(
        board,
        pour.net_idx,
        pour.layer,
        &pour.thermal_spokes,
        &mut tmp,
        pour.cols,
        pour.rows,
        pour.resolution_mm,
        0,
        false,
    )
}

/// Automatically place component silkscreen reference designators avoiding all pads, vias, board edges, and other labels.
pub fn place_silkscreen_labels(circuit: &Circuit, board: &mut PcbBoard) {
    board.silk_labels.clear();
    let pad_keepouts: Vec<Rect> = board
        .pads
        .iter()
        .map(|p| p.rect().expand(0.18))
        .collect();
    let via_keepouts: Vec<Rect> = board
        .vias
        .iter()
        .map(|v| Rect::from_center(v.x, v.y, v.size + 0.25, v.size + 0.25))
        .collect();
    let mut placed_boxes: Vec<Rect> = Vec::new();

    let board_inner = Rect::new(0.8, 0.8, board.width_mm - 0.8, board.height_mm - 0.8);

    for pl in &board.placements {
        let part = &circuit.parts[pl.part_idx];
        let text = part.designator.clone();
        let h_mm = if part.spec.body_w.max(part.spec.body_h) >= 8.0 {
            1.35
        } else {
            1.05
        };
        let cy_rect = pl.courtyard(circuit);
        let body = pl.body_rect(circuit);
        let half_h = h_mm * 0.6 + 0.45;
        let half_w = (text.chars().count() as f64) * h_mm * 0.34 + 0.45;

        // Candidate positions around courtyard (above, below, left, right, diagonals, inside large MCU body)
        let mut candidates = vec![
            (pl.x, cy_rect.min_y - half_h, 0.0),
            (pl.x, cy_rect.max_y + half_h, 0.0),
            (cy_rect.max_x + half_w, pl.y, 0.0),
            (cy_rect.min_x - half_w, pl.y, 0.0),
            (pl.x, cy_rect.min_y - half_h - 1.1, 0.0),
            (pl.x, cy_rect.max_y + half_h + 1.1, 0.0),
            (cy_rect.max_x + half_w + 0.8, cy_rect.min_y - 0.5, 0.0),
            (cy_rect.min_x - half_w - 0.8, cy_rect.max_y + 0.5, 0.0),
            (cy_rect.max_x + half_h, pl.y, 90.0),
            (cy_rect.min_x - half_h, pl.y, 90.0),
        ];
        // Large IC/MCU/Connector can cleanly host silkscreen text centered inside its body if no pad is there
        if body.width() >= 6.0 && body.height() >= 4.0 {
            candidates.insert(0, (pl.x, pl.y, 0.0));
        }

        let mut best_label = SilkLabel {
            part_idx: pl.part_idx,
            text: text.clone(),
            x: pl.x,
            y: cy_rect.min_y - half_h,
            height_mm: h_mm,
            rot_deg: 0.0,
            bottom: pl.bottom,
        };
        let mut best_score = f64::INFINITY;

        for (ci, &(cx, cy, rot)) in candidates.iter().enumerate() {
            let cand = SilkLabel {
                part_idx: pl.part_idx,
                text: text.clone(),
                x: cx,
                y: cy,
                height_mm: h_mm,
                rot_deg: rot,
                bottom: pl.bottom,
            };
            let bb = cand.bbox();
            let mut score = (ci as f64) * 1.5;

            // Huge penalty for touching any pad or via
            for pk in &pad_keepouts {
                if bb.intersects(*pk) {
                    score += 10_000.0;
                }
            }
            for vk in &via_keepouts {
                if bb.intersects(*vk) {
                    score += 4_000.0;
                }
            }
            // Penalty for leaving board outline or overlapping keepouts
            if bb.min_x < board_inner.min_x
                || bb.max_x > board_inner.max_x
                || bb.min_y < board_inner.min_y
                || bb.max_y > board_inner.max_y
            {
                score += 6_000.0;
            }
            for ko in &circuit.board.keepouts {
                if bb.intersects(ko.rect) {
                    score += 5_000.0;
                }
            }
            for co in &circuit.board.cutouts {
                if bb.intersects(co.rect.expand(0.2)) {
                    score += 6_000.0;
                }
            }
            // Penalty for overlapping other silkscreen labels
            for ob in &placed_boxes {
                if bb.intersects(*ob) {
                    score += 2_000.0;
                }
            }

            if score < best_score {
                best_score = score;
                best_label = cand;
                if score < 5.0 {
                    break;
                }
            }
        }

        placed_boxes.push(best_label.bbox());
        board.silk_labels.push(best_label);
    }
}

struct MaskPalette {
    substrate: Color,
    pour: Color,
    trace: Color,
    other_layer_trace: Color,
    silk: Color,
}

fn mask_palette(mask: MaskColor) -> MaskPalette {
    match mask {
        MaskColor::Green => MaskPalette {
            substrate: Color::rgb(13, 66, 36),
            pour: Color::rgb(23, 102, 56),
            trace: Color::rgb(46, 168, 92),
            other_layer_trace: Color::rgba(28, 120, 146, 80),
            silk: Color::rgb(244, 247, 250),
        },
        MaskColor::Black => MaskPalette {
            substrate: Color::rgb(20, 23, 28),
            pour: Color::rgb(34, 40, 48),
            trace: Color::rgb(64, 74, 88),
            other_layer_trace: Color::rgba(86, 98, 118, 70),
            silk: Color::rgb(245, 247, 250),
        },
        MaskColor::Blue => MaskPalette {
            substrate: Color::rgb(15, 42, 84),
            pour: Color::rgb(24, 68, 128),
            trace: Color::rgb(48, 118, 198),
            other_layer_trace: Color::rgba(72, 160, 210, 75),
            silk: Color::rgb(244, 247, 250),
        },
        MaskColor::Red => MaskPalette {
            substrate: Color::rgb(96, 20, 22),
            pour: Color::rgb(138, 30, 34),
            trace: Color::rgb(198, 56, 54),
            other_layer_trace: Color::rgba(220, 120, 90, 75),
            silk: Color::rgb(246, 247, 250),
        },
        MaskColor::White => MaskPalette {
            substrate: Color::rgb(225, 228, 232),
            pour: Color::rgb(208, 213, 219),
            trace: Color::rgb(184, 192, 202),
            other_layer_trace: Color::rgba(140, 152, 168, 80),
            silk: Color::rgb(28, 34, 42),
        },
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PcbViewSide {
    Top,
    Bottom,
}

/// Render a high-resolution realistic 2D soldermask + ENIG gold-pad PCB preview PNG.
pub fn render_pcb_png(
    circuit: &Circuit,
    board: &PcbBoard,
    side: PcbViewSide,
    path: &Path,
) -> Result<(), String> {
    let img_w = 1600u32;
    let img_h = 1080u32;
    let workbench_bg = Color::rgb(18, 22, 29);
    let mut c = Canvas::new(img_w, img_h, workbench_bg);

    // Header bar
    c.fill_rect(0.0, 0.0, img_w as f32, 66.0, Color::rgb(12, 16, 22));
    c.draw_line(0.0, 66.0, img_w as f32, 66.0, 1.5, Color::rgb(42, 54, 72));
    let side_badge = match side {
        PcbViewSide::Top => "TOP F.Cu",
        PcbViewSide::Bottom => "BOTTOM B.Cu",
    };
    let badge_col = match side {
        PcbViewSide::Top => Color::rgb(26, 114, 62),
        PcbViewSide::Bottom => Color::rgb(32, 86, 140),
    };
    c.fill_rounded_rect(24.0, 17.0, 156.0, 32.0, 6.0, badge_col);
    c.draw_text(side_badge, 102.0, 26.0, 13.5, 1.6, Color::rgb(245, 248, 252), TextAlign::Center);
    c.draw_text(
        &format!("{}  ({:.0}x{:.0}mm, {}L, {} mask, ENIG)", circuit.board.name, board.width_mm, board.height_mm, board.layers, circuit.board.mask.as_str()),
        198.0,
        24.0,
        16.0,
        1.5,
        Color::rgb(232, 238, 246),
        TextAlign::Left,
    );

    let pct = board.routing_completion_pct(circuit);
    let stats_txt = format!(
        "Routed {:.0}%  |  Trace {:.1}mm  |  Vias {}  |  Parts {}",
        pct,
        board.total_trace_length_mm(),
        board.vias.len(),
        board.placements.len()
    );
    c.draw_text(&stats_txt, (img_w - 28) as f32, 26.0, 13.0, 1.3, Color::rgb(212, 180, 74), TextAlign::Right);

    // Compute board scaling to fit nicely with margins
    let margin_x = 110.0_f64;
    let margin_top = 108.0_f64;
    let margin_bot = 88.0_f64;
    let avail_w = (img_w as f64) - margin_x * 2.0;
    let avail_h = (img_h as f64) - margin_top - margin_bot;
    let scale = (avail_w / board.width_mm).min(avail_h / board.height_mm);
    let draw_w = (board.width_mm * scale) as f32;
    let draw_h = (board.height_mm * scale) as f32;
    let ox = (((img_w as f64) - draw_w as f64) * 0.5) as f32;
    let oy = (margin_top + (avail_h - draw_h as f64) * 0.5) as f32;

    let to_px_x = |mm_x: f64| -> f32 {
        match side {
            PcbViewSide::Top => ox + (mm_x * scale) as f32,
            PcbViewSide::Bottom => ox + ((board.width_mm - mm_x) * scale) as f32,
        }
    };
    let to_px_y = |mm_y: f64| -> f32 { oy + (mm_y * scale) as f32 };
    let sc = scale as f32;

    let pal = mask_palette(circuit.board.mask);
    let active_layer = match side {
        PcbViewSide::Top => CopperLayer::FCu,
        PcbViewSide::Bottom => CopperLayer::BCu,
    };

    let cr_mm = circuit
        .board
        .corner_radius_mm
        .min(board.width_mm * 0.45)
        .min(board.height_mm * 0.45);
    let board_r_px = (cr_mm.max(1.0) as f32) * sc;
    let bevel_r_px = ((cr_mm.max(1.0) + 0.2) as f32) * sc;

    // Soft drop shadow under PCB
    c.fill_rounded_rect(ox + 10.0, oy + 12.0, draw_w, draw_h, bevel_r_px, Color::rgba(0, 0, 0, 120));
    // FR-4 edge bevel
    c.fill_rounded_rect(ox - 2.0, oy - 2.0, draw_w + 4.0, draw_h + 4.0, bevel_r_px, Color::rgb(138, 128, 86));
    // Main soldermask substrate
    c.fill_rounded_rect(ox, oy, draw_w, draw_h, board_r_px, pal.substrate);

    // 1. Copper Pour (GND plane on active layer) with laser-smooth SDF clearance moats & thermal reliefs
    if let Some(pour) = board.pours.iter().find(|p| p.layer == active_layer) {
        let edge_clr = (circuit.board.rules.edge_clearance_mm + 0.05).max(0.50);
        let moat = (circuit.board.rules.clearance_mm + 0.08).max(0.26);

        // Smooth continuous GND copper pour fill inside edge pullback
        let px0 = ox + (edge_clr * scale) as f32;
        let py0 = oy + (edge_clr * scale) as f32;
        let pw_pour = ((board.width_mm - 2.0 * edge_clr) * scale) as f32;
        let ph_pour = ((board.height_mm - 2.0 * edge_clr) * scale) as f32;
        let pour_r_px = ((cr_mm - edge_clr).max(0.7) as f32) * sc;
        c.fill_rounded_rect(px0, py0, pw_pour, ph_pour, pour_r_px, pal.pour);

        // Clear NPTH / foreign mounting holes from visual pour
        let pour_net_name = &circuit.nets[pour.net_idx].name;
        for mh in &board.mounting_holes {
            let same_net_pth = mh.pad_mm.is_some()
                && mh
                    .net_name
                    .as_deref()
                    .is_some_and(|n| n.eq_ignore_ascii_case(pour_net_name));
            if !same_net_pth {
                c.fill_circle(
                    to_px_x(mh.x_mm),
                    to_px_y(mh.y_mm),
                    ((mh.keepout_radius_mm() + moat) as f32) * sc,
                    pal.substrate,
                );
            }
        }

        // Carve laser-smooth SDF clearance moats around foreign traces on this layer
        for tr in &board.traces {
            if tr.layer != active_layer || tr.net_idx == pour.net_idx {
                continue;
            }
            c.draw_line(
                to_px_x(tr.x0),
                to_px_y(tr.y0),
                to_px_x(tr.x1),
                to_px_y(tr.y1),
                ((tr.width + 2.0 * moat) as f32) * sc,
                pal.substrate,
            );
        }

        // Carve smooth clearance moats around foreign vias
        for v in &board.vias {
            if v.net_idx == pour.net_idx {
                continue;
            }
            c.fill_circle(
                to_px_x(v.x),
                to_px_y(v.y),
                ((v.size * 0.5 + moat) as f32) * sc,
                pal.substrate,
            );
        }

        // Carve smooth clearance / thermal relief moats around pads
        for pad in &board.pads {
            if !pad.on_layer(active_layer) {
                continue;
            }
            let same_net = pad.net_idx == Some(pour.net_idx);
            let pad_moat = if same_net { 0.28 } else { moat };
            let px = to_px_x(pad.x);
            let py = to_px_y(pad.y);
            let mw = ((pad.w + 2.0 * pad_moat) as f32) * sc;
            let mh = ((pad.h + 2.0 * pad_moat) as f32) * sc;
            match pad.shape {
                PadShape::Circle => c.fill_circle(px, py, mw.max(mh) * 0.5, pal.substrate),
                _ => c.fill_rounded_rect(px - mw * 0.5, py - mh * 0.5, mw, mh, 0.25 * sc, pal.substrate),
            }
        }

        // Carve board keepout zones & internal mechanical cutouts from copper pour
        for rect in circuit
            .board
            .keepouts
            .iter()
            .map(|k| k.rect)
            .chain(circuit.board.cutouts.iter().map(|co| co.rect))
        {
            let kr = rect.expand(moat);
            let kx0 = to_px_x(kr.min_x).min(to_px_x(kr.max_x));
            let kx1 = to_px_x(kr.min_x).max(to_px_x(kr.max_x));
            let ky0 = to_px_y(kr.min_y);
            let ky1 = to_px_y(kr.max_y);
            c.fill_rect(kx0, ky0, (kx1 - kx0).max(1.0), (ky1 - ky0).max(1.0), pal.substrate);
        }

        // Draw crisp thermal relief spokes bridging GND pads to surrounding pour
        for sp in &pour.thermal_spokes {
            c.draw_line(
                to_px_x(sp.x0),
                to_px_y(sp.y0),
                to_px_x(sp.x1),
                to_px_y(sp.y1),
                (sp.width as f32) * sc,
                pal.pour,
            );
        }
    }

    // 2. Subtle X-ray hint of opposite-layer traces so 2-layer routing flow is immediately intelligible
    for tr in &board.traces {
        if tr.layer != active_layer {
            c.draw_line(
                to_px_x(tr.x0),
                to_px_y(tr.y0),
                to_px_x(tr.x1),
                to_px_y(tr.y1),
                ((tr.width as f32) * sc).max(1.5),
                pal.other_layer_trace,
            );
        }
    }

    // 3. Active-layer copper traces + teardrop transitions with subtle raised-copper highlight sheen
    let trace_sheen = Color::rgba(255, 255, 255, 36);
    for td in &board.teardrops {
        if td.layer == active_layer {
            let q = [
                (to_px_x(td.pts[0].0), to_px_y(td.pts[0].1)),
                (to_px_x(td.pts[1].0), to_px_y(td.pts[1].1)),
                (to_px_x(td.pts[2].0), to_px_y(td.pts[2].1)),
                (to_px_x(td.pts[3].0), to_px_y(td.pts[3].1)),
            ];
            c.fill_convex_quad(q, pal.trace);
        }
    }
    for tr in &board.traces {
        if tr.layer == active_layer {
            let tw_px = ((tr.width as f32) * sc).max(2.2);
            c.draw_line(
                to_px_x(tr.x0),
                to_px_y(tr.y0),
                to_px_x(tr.x1),
                to_px_y(tr.y1),
                tw_px,
                pal.trace,
            );
            c.draw_line(
                to_px_x(tr.x0),
                to_px_y(tr.y0),
                to_px_x(tr.x1),
                to_px_y(tr.y1),
                (tw_px * 0.38).max(1.0),
                trace_sheen,
            );
        }
    }

    // 4. Vias (ENIG gold annular ring + dark drilled hole)
    let gold_edge = Color::rgb(164, 126, 36);
    let gold_face = Color::rgb(228, 188, 68);
    let gold_hi = Color::rgb(248, 224, 134);
    let drill_col = Color::rgb(12, 15, 20);

    for v in &board.vias {
        let vx = to_px_x(v.x);
        let vy = to_px_y(v.y);
        let vr = (v.size * 0.5) as f32 * sc;
        let dr = (v.drill * 0.5) as f32 * sc;
        c.fill_circle(vx, vy, vr + 0.8, gold_edge);
        c.fill_circle(vx, vy, vr, gold_face);
        c.fill_circle(vx, vy, dr.max(1.5), drill_col);
    }

    // 4b. Mechanical mounting holes (PTH ENIG boss or NPTH bare drill bore)
    for mh in &board.mounting_holes {
        let mx = to_px_x(mh.x_mm);
        let my = to_px_y(mh.y_mm);
        if let Some(pad_d) = mh.pad_mm {
            let pr = (pad_d * 0.5) as f32 * sc;
            c.fill_circle(mx, my, pr + 0.8, gold_edge);
            c.fill_circle(mx, my, pr, gold_face);
        }
        c.fill_circle(mx, my, ((mh.drill_mm * 0.5) as f32 * sc).max(2.0), drill_col);
    }

    // 5. ENIG Gold Pads (Top SMD + Through-hole on both sides)
    for pad in &board.pads {
        if !pad.on_layer(active_layer) {
            continue;
        }
        let px = to_px_x(pad.x);
        let py = to_px_y(pad.y);
        let pw = (pad.w as f32) * sc;
        let ph = (pad.h as f32) * sc;

        match pad.shape {
            PadShape::Circle => {
                let r = pw.min(ph) * 0.5;
                c.fill_circle(px, py, r + 1.0, gold_edge);
                c.fill_circle(px, py, r, gold_face);
                c.stroke_circle(px, py, (r - 1.5).max(1.0), 1.2, gold_hi.with_alpha(150));
            }
            PadShape::Rect => {
                c.fill_rect(px - pw * 0.5 - 0.8, py - ph * 0.5 - 0.8, pw + 1.6, ph + 1.6, gold_edge);
                c.fill_rect(px - pw * 0.5, py - ph * 0.5, pw, ph, gold_face);
                c.stroke_rect(px - pw * 0.5 + 1.2, py - ph * 0.5 + 1.2, (pw - 2.4).max(1.0), (ph - 2.4).max(1.0), 1.0, gold_hi.with_alpha(140));
            }
            PadShape::RoundRect | PadShape::Oval => {
                let rad = pw.min(ph) * 0.22;
                c.fill_rounded_rect(px - pw * 0.5 - 0.8, py - ph * 0.5 - 0.8, pw + 1.6, ph + 1.6, rad + 0.6, gold_edge);
                c.fill_rounded_rect(px - pw * 0.5, py - ph * 0.5, pw, ph, rad, gold_face);
                c.stroke_rounded_rect(
                    px - pw * 0.5 + 1.4,
                    py - ph * 0.5 + 1.4,
                    (pw - 2.8).max(1.0),
                    (ph - 2.8).max(1.0),
                    (rad - 0.8).max(0.5),
                    1.0,
                    gold_hi.with_alpha(150),
                );
            }
        }

        if let Some(drill) = pad.drill {
            let dr = (drill * 0.5) as f32 * sc;
            c.fill_circle(px, py, dr.max(2.0), drill_col);
        }
    }

    // 6. Side-specific Silkscreen (Top F.SilkS on Top view, Bottom B.SilkS mirrored on Bottom view)
    {
        let view_bottom = side == PcbViewSide::Bottom;
        let silk_w = (0.14 * sc).clamp(1.2, 2.2);
        for pl in &board.placements {
            if pl.bottom != view_bottom {
                continue;
            }
            let part = &circuit.parts[pl.part_idx];
            let br = pl.body_rect(circuit);
            let x0 = to_px_x(br.min_x).min(to_px_x(br.max_x));
            let y0 = to_px_y(br.min_y);
            let bw = (br.width() as f32) * sc;
            let bh = (br.height() as f32) * sc;

            // On Bottom view, draw subtle dark SMD package body fill under silkscreen for clear visual feedback
            if view_bottom && part.spec.kind != PartKind::TestPoint {
                c.fill_rounded_rect(x0 + 0.8, y0 + 0.8, (bw - 1.6).max(1.0), (bh - 1.6).max(1.0), 1.5, Color::rgba(28, 32, 40, 175));
            }

            if part.spec.kind.is_ic_or_module() || matches!(part.spec.kind, PartKind::Connector | PartKind::Crystal | PartKind::Switch) {
                c.stroke_rounded_rect(x0, y0, bw, bh, 2.0, silk_w, pal.silk.with_alpha(230));
                if let Some(pin1) = part.spec.pins.first() {
                    let off = Point::new(pin1.pad_x, pin1.pad_y).rotate_deg(pl.rot_deg);
                    let dot_x = to_px_x(pl.x + off.x * 0.55);
                    let dot_y = to_px_y(pl.y + off.y * 0.55);
                    c.fill_circle(dot_x, dot_y, (0.32 * sc).clamp(2.5, 5.0), pal.silk);
                }
            } else {
                let rot_90 = ((pl.rot_deg.round() as i32).rem_euclid(180)) == 90;
                if rot_90 {
                    c.draw_line(x0, y0 + bh * 0.15, x0, y0 + bh * 0.85, silk_w, pal.silk);
                    c.draw_line(x0 + bw, y0 + bh * 0.15, x0 + bw, y0 + bh * 0.85, silk_w, pal.silk);
                } else {
                    c.draw_line(x0 + bw * 0.15, y0, x0 + bw * 0.85, y0, silk_w, pal.silk);
                    c.draw_line(x0 + bw * 0.15, y0 + bh, x0 + bw * 0.85, y0 + bh, silk_w, pal.silk);
                }
                if matches!(part.spec.kind, PartKind::Diode | PartKind::Schottky | PartKind::Zener | PartKind::Led) {
                    let k_off = Point::new(part.spec.body_w * 0.36, 0.0).rotate_deg(pl.rot_deg);
                    let kx = to_px_x(pl.x + k_off.x);
                    let ky = to_px_y(pl.y + k_off.y);
                    c.fill_circle(kx, ky, (0.20 * sc).clamp(2.0, 3.5), pal.silk);
                }
            }
        }

        // Pad-avoiding reference designators for the active side
        for lbl in &board.silk_labels {
            if lbl.bottom != view_bottom {
                continue;
            }
            let lx = to_px_x(lbl.x);
            let ly = to_px_y(lbl.y) - (lbl.height_mm as f32 * sc * 0.5);
            let h_px = ((lbl.height_mm as f32) * sc).clamp(10.0, 22.0);
            c.draw_text_rotated(
                &lbl.text,
                lx,
                ly,
                h_px,
                (h_px * 0.12).clamp(1.2, 2.2),
                pal.silk,
                TextAlign::Center,
                lbl.rot_deg as f32,
            );
        }
    }

    // 6b. Render board keepout zones with dashed amber warning border
    for ko in &circuit.board.keepouts {
        let kx0 = to_px_x(ko.rect.min_x).min(to_px_x(ko.rect.max_x));
        let kx1 = to_px_x(ko.rect.min_x).max(to_px_x(ko.rect.max_x));
        let ky0 = to_px_y(ko.rect.min_y);
        let ky1 = to_px_y(ko.rect.max_y);
        let kw = (kx1 - kx0).max(1.0);
        let kh = (ky1 - ky0).max(1.0);
        c.fill_rect(kx0, ky0, kw, kh, Color::rgba(230, 140, 40, 28));
        let ko_col = Color::rgba(245, 178, 66, 200);
        c.draw_dashed_line(kx0, ky0, kx1, ky0, 1.6, 6.0, 4.0, ko_col);
        c.draw_dashed_line(kx1, ky0, kx1, ky1, 1.6, 6.0, 4.0, ko_col);
        c.draw_dashed_line(kx1, ky1, kx0, ky1, 1.6, 6.0, 4.0, ko_col);
        c.draw_dashed_line(kx0, ky1, kx0, ky0, 1.6, 6.0, 4.0, ko_col);
        c.draw_text(
            &format!("KEEPOUT: {}", ko.name),
            (kx0 + kx1) * 0.5,
            (ky0 + ky1) * 0.5 - 5.0,
            10.5,
            1.2,
            ko_col,
            TextAlign::Center,
        );
    }

    // 6c. Render internal mechanical board cutouts / HV isolation slots
    for co in &circuit.board.cutouts {
        let cx0 = to_px_x(co.rect.min_x).min(to_px_x(co.rect.max_x));
        let cx1 = to_px_x(co.rect.min_x).max(to_px_x(co.rect.max_x));
        let cy0 = to_px_y(co.rect.min_y);
        let cy1 = to_px_y(co.rect.max_y);
        let cw = (cx1 - cx0).max(2.0);
        let ch = (cy1 - cy0).max(2.0);
        c.fill_rect(cx0, cy0, cw, ch, Color::rgb(13, 17, 23));
        c.stroke_rect(cx0, cy0, cw, ch, 1.6, Color::rgb(180, 172, 120));
    }

    // 7. Unrouted airwires in bright magenta (should be ZERO on clean boards!)
    for aw in &board.airwires {
        c.draw_dashed_line(
            to_px_x(aw.x0),
            to_px_y(aw.y0),
            to_px_x(aw.x1),
            to_px_y(aw.y1),
            2.0,
            6.0,
            4.0,
            Color::rgb(255, 64, 180),
        );
    }

    // Board outline crisp edge
    c.stroke_rounded_rect(ox, oy, draw_w, draw_h, 1.0 * sc, 2.0, Color::rgb(186, 178, 128));

    // Bottom ruler & scale bar (10 mm)
    let bar_len = 10.0 * sc;
    let bx = ox;
    let by = oy + draw_h + 34.0;
    c.draw_line(bx, by, bx + bar_len, by, 2.2, Color::rgb(200, 212, 228));
    c.draw_line(bx, by - 5.0, bx, by + 5.0, 2.0, Color::rgb(200, 212, 228));
    c.draw_line(bx + bar_len, by - 5.0, bx + bar_len, by + 5.0, 2.0, Color::rgb(200, 212, 228));
    c.draw_text("10 mm", bx + bar_len * 0.5, by + 10.0, 12.0, 1.3, Color::rgb(180, 194, 214), TextAlign::Center);

    // Dimensions callout
    c.draw_text(
        &format!("Outline: {:.1} mm x {:.1} mm  |  Grid: 0.20 mm  |  Clearance: {:.2} mm  |  kirch v{}", board.width_mm, board.height_mm, circuit.board.rules.clearance_mm, env!("CARGO_PKG_VERSION")),
        ox + draw_w,
        by - 4.0,
        12.0,
        1.2,
        Color::rgb(148, 166, 190),
        TextAlign::Right,
    );

    c.save_png(path)
}

/// 2D steady-state board thermal conduction PDE solution (`-k_eff*t*∇²T + 2*h*(T - T_amb) = q''`).
#[derive(Debug, Clone)]
pub struct ThermalMapResult {
    pub cols: usize,
    pub rows: usize,
    pub t_amb_c: f64,
    pub t_max_c: f64,
    pub t_avg_c: f64,
    pub hotspot_mm: (f64, f64),
    pub total_power_w: f64,
    /// Total copper trace Joule self-heating power (`I²R`) deposited onto the 2D thermal grid (W).
    pub trace_joule_w: f64,
    /// Board-level temperature grid in °C (row-major `rows * cols`).
    pub temp_grid_c: Vec<f64>,
}

/// Solve 2D steady-state PCB heat conduction with Neumann adiabatic edges and two-sided natural convection
/// (`h_conv = 12 W/(m²·K)` per side, FR-4 + copper effective in-plane conductivity) via SOR finite volumes.
pub fn solve_board_thermal_map(
    circuit: &Circuit,
    board: &PcbBoard,
    part_powers: &[crate::spice::PartPower],
) -> ThermalMapResult {
    solve_board_thermal_map_with_traces(circuit, board, part_powers, &[])
}

/// Solve 2D steady-state PCB heat conduction depositing both component dissipation AND copper trace
/// Joule self-heating (`I²R`) along actual routed segments onto the finite-volume thermal grid.
#[inline(never)]
pub fn solve_board_thermal_map_with_traces(
    circuit: &Circuit,
    board: &PcbBoard,
    part_powers: &[crate::spice::PartPower],
    ir_drops: &[crate::si::IrDropReport],
) -> ThermalMapResult {
    const T_AMB_C: f64 = 25.0;
    const H_CONV_PER_SIDE: f64 = 12.0; // W/(m^2*K) natural convection
    let h2 = 2.0 * H_CONV_PER_SIDE;

    let bw_m = (board.width_mm * 1e-3).max(5e-3);
    let bh_m = (board.height_mm * 1e-3).max(5e-3);
    let cols = ((board.width_mm / 1.25).round() as usize).clamp(20, 60);
    let rows = ((board.height_mm / 1.25).round() as usize).clamp(16, 48);
    let dx = bw_m / (cols as f64);
    let dy = bh_m / (rows as f64);
    let cell_area = dx * dy;

    // Effective in-plane conductance kappa = k_eff * t_board (W/K), enhanced locally by GND thermal vias
    // using symmetric harmonic face conductance so global energy balance remains 100% exact!
    let t_board = (circuit.board.thickness_mm * 1e-3).clamp(0.4e-3, 5.0e-3);
    let t_cu = circuit.board.copper_thickness_mm() * 1e-3;
    let cu_cov = if board.layers >= 4 { 0.55 } else { 0.35 };
    let kappa_base = 0.30 * t_board + 385.0 * t_cu * (board.layers as f64) * cu_cov;

    let mut kappa_cell = vec![kappa_base; rows * cols];
    let gnd_idx = circuit.ground_net_idx();
    let sigma_mm = 3.2_f64;
    let inv_2s2 = 1.0 / (2.0 * sigma_mm * sigma_mm);
    for v in &board.vias {
        if gnd_idx.is_some_and(|gi| gi != v.net_idx) {
            continue;
        }
        let c_lo = (((v.x - 8.0) / board.width_mm) * (cols as f64)).floor().clamp(0.0, (cols - 1) as f64) as usize;
        let c_hi = (((v.x + 8.0) / board.width_mm) * (cols as f64)).ceil().clamp(0.0, (cols - 1) as f64) as usize;
        let r_lo = (((v.y - 8.0) / board.height_mm) * (rows as f64)).floor().clamp(0.0, (rows - 1) as f64) as usize;
        let r_hi = (((v.y + 8.0) / board.height_mm) * (rows as f64)).ceil().clamp(0.0, (rows - 1) as f64) as usize;
        for r in r_lo..=r_hi {
            let cy = ((r as f64 + 0.5) / (rows as f64)) * board.height_mm;
            for c in c_lo..=c_hi {
                let cx = ((c as f64 + 0.5) / (cols as f64)) * board.width_mm;
                let d2 = (cx - v.x).powi(2) + (cy - v.y).powi(2);
                let boost = 1.65 * (-d2 * inv_2s2).exp();
                kappa_cell[r * cols + c] += kappa_base * boost;
            }
        }
    }
    let inv_dx2 = 1.0 / (dx * dx);
    let inv_dy2 = 1.0 / (dy * dy);

    // Deposit each component's SPICE dissipation onto its footprint body cells (exact energy conservation)
    let mut q = vec![0.0_f64; rows * cols];
    let mut total_power_w = 0.0_f64;
    for pp in part_powers {
        if pp.power_w <= 1e-9 {
            continue;
        }
        let Some(pl) = board
            .placements
            .iter()
            .find(|pl| circuit.parts[pl.part_idx].designator.eq_ignore_ascii_case(&pp.designator))
        else {
            continue;
        };
        total_power_w += pp.power_w;
        let br = pl.body_rect(circuit);
        let c0 = ((br.min_x / board.width_mm) * (cols as f64)).floor().clamp(0.0, (cols - 1) as f64) as usize;
        let c1 = ((br.max_x / board.width_mm) * (cols as f64)).floor().clamp(0.0, (cols - 1) as f64) as usize;
        let r0 = ((br.min_y / board.height_mm) * (rows as f64)).floor().clamp(0.0, (rows - 1) as f64) as usize;
        let r1 = ((br.max_y / board.height_mm) * (rows as f64)).floor().clamp(0.0, (rows - 1) as f64) as usize;
        let n_cells = ((c1 - c0 + 1) * (r1 - r0 + 1)).max(1) as f64;
        let q_flux = pp.power_w / (n_cells * cell_area);
        for r in r0..=r1 {
            for c in c0..=c1 {
                q[r * cols + c] += q_flux;
            }
        }
    }

    // Back-annotate high-current copper trace Joule self-heating (I²R) along routed segments
    let mut trace_joule_w = 0.0_f64;
    let cu_oz = circuit.board.copper_oz;
    let dx_mm = board.width_mm / (cols as f64);
    let dy_mm = board.height_mm / (rows as f64);
    let step_mm = (dx_mm.min(dy_mm) * 0.5).max(0.25);
    for ir in ir_drops {
        if ir.joule_loss_mw <= 1e-4 || ir.current_a <= 1e-4 {
            continue;
        }
        let Some((ni, _)) = circuit.find_net(&ir.net_name) else {
            continue;
        };
        let i2 = ir.current_a * ir.current_a;
        for tr in &board.traces {
            if tr.net_idx != ni {
                continue;
            }
            let len = tr.length();
            if len <= 1e-4 {
                continue;
            }
            let r_seg = crate::si::copper_trace_resistance_ohm(len, tr.width, cu_oz, 35.0);
            let p_seg = i2 * r_seg;
            if p_seg <= 1e-9 {
                continue;
            }
            trace_joule_w += p_seg;
            total_power_w += p_seg;
            let steps = ((len / step_mm).ceil() as usize).clamp(1, 200);
            let q_step = p_seg / ((steps as f64) * cell_area);
            for s in 0..steps {
                let f = (s as f64 + 0.5) / (steps as f64);
                let x = tr.x0 + f * (tr.x1 - tr.x0);
                let y = tr.y0 + f * (tr.y1 - tr.y0);
                let ci = ((x / board.width_mm) * (cols as f64)).floor().clamp(0.0, (cols - 1) as f64) as usize;
                let ri = ((y / board.height_mm) * (rows as f64)).floor().clamp(0.0, (rows - 1) as f64) as usize;
                q[ri * cols + ci] += q_step;
            }
        }
    }

    // Initialize uniform steady-state mean rise so SOR converges in ~100 iterations with < 0.05% energy error
    let mean_rise = total_power_w / (h2 * bw_m * bh_m);
    let mut theta = vec![mean_rise; rows * cols];
    let harm = |a: f64, b: f64| (2.0 * a * b) / (a + b).max(1e-18);
    if total_power_w > 1e-9 {
        let omega = 1.62_f64;
        for _iter in 0..1600 {
            let mut max_diff = 0.0_f64;
            for r in 0..rows {
                for c in 0..cols {
                    let idx = r * cols + c;
                    let kc = kappa_cell[idx];
                    let mut sum_nb = q[idx];
                    let mut diag = h2;
                    if c > 0 {
                        let g = harm(kc, kappa_cell[idx - 1]) * inv_dx2;
                        sum_nb += g * theta[idx - 1];
                        diag += g;
                    }
                    if c + 1 < cols {
                        let g = harm(kc, kappa_cell[idx + 1]) * inv_dx2;
                        sum_nb += g * theta[idx + 1];
                        diag += g;
                    }
                    if r > 0 {
                        let g = harm(kc, kappa_cell[idx - cols]) * inv_dy2;
                        sum_nb += g * theta[idx - cols];
                        diag += g;
                    }
                    if r + 1 < rows {
                        let g = harm(kc, kappa_cell[idx + cols]) * inv_dy2;
                        sum_nb += g * theta[idx + cols];
                        diag += g;
                    }
                    let target = sum_nb / diag;
                    let next = theta[idx] + omega * (target - theta[idx]);
                    let diff = (next - theta[idx]).abs();
                    if diff > max_diff {
                        max_diff = diff;
                    }
                    theta[idx] = next;
                }
            }
            if max_diff < 1e-5 {
                break;
            }
        }
    }

    let mut t_max_c = T_AMB_C;
    let mut t_sum = 0.0_f64;
    let mut hot_rc = (rows / 2, cols / 2);
    let mut temp_grid_c = Vec::with_capacity(rows * cols);
    for r in 0..rows {
        for c in 0..cols {
            let t = T_AMB_C + theta[r * cols + c];
            t_sum += t;
            if t > t_max_c {
                t_max_c = t;
                hot_rc = (r, c);
            }
            temp_grid_c.push(t);
        }
    }
    let t_avg_c = t_sum / ((rows * cols) as f64);
    let hotspot_mm = (
        ((hot_rc.1 as f64 + 0.5) / (cols as f64)) * board.width_mm,
        ((hot_rc.0 as f64 + 0.5) / (rows as f64)) * board.height_mm,
    );

    ThermalMapResult {
        cols,
        rows,
        t_amb_c: T_AMB_C,
        t_max_c,
        t_avg_c,
        hotspot_mm,
        total_power_w,
        trace_joule_w,
        temp_grid_c,
    }
}

impl ThermalMapResult {
    /// Sample average board temperature (°C) across the cells occupied by `part_idx`.
    pub fn sample_part_temp_c(&self, circuit: &Circuit, board: &PcbBoard, part_idx: usize) -> f64 {
        if self.cols == 0 || self.rows == 0 || self.temp_grid_c.is_empty() {
            return self.t_amb_c;
        }
        let Some(pl) = board.placements.iter().find(|p| p.part_idx == part_idx) else {
            return self.t_avg_c;
        };
        let br = pl.body_rect(circuit);
        let c0 = ((br.min_x / board.width_mm) * (self.cols as f64))
            .floor()
            .clamp(0.0, (self.cols - 1) as f64) as usize;
        let c1 = ((br.max_x / board.width_mm) * (self.cols as f64))
            .floor()
            .clamp(0.0, (self.cols - 1) as f64) as usize;
        let r0 = ((br.min_y / board.height_mm) * (self.rows as f64))
            .floor()
            .clamp(0.0, (self.rows - 1) as f64) as usize;
        let r1 = ((br.max_y / board.height_mm) * (self.rows as f64))
            .floor()
            .clamp(0.0, (self.rows - 1) as f64) as usize;
        let mut sum = 0.0_f64;
        let mut cnt = 0usize;
        for r in r0..=r1 {
            for c in c0..=c1 {
                if let Some(&t) = self.temp_grid_c.get(r * self.cols + c) {
                    sum += t;
                    cnt += 1;
                }
            }
        }
        if cnt > 0 { sum / (cnt as f64) } else { self.t_avg_c }
    }
}

fn inferno_color(t_norm: f64) -> Color {
    const STOPS: [(f64, [f64; 3]); 5] = [
        (0.00, [14.0, 12.0, 48.0]),
        (0.28, [110.0, 24.0, 120.0]),
        (0.55, [214.0, 66.0, 46.0]),
        (0.80, [248.0, 176.0, 24.0]),
        (1.00, [252.0, 252.0, 224.0]),
    ];
    let u = t_norm.clamp(0.0, 1.0);
    for w in STOPS.windows(2) {
        if u <= w[1].0 {
            let f = ((u - w[0].0) / (w[1].0 - w[0].0).max(1e-6)).clamp(0.0, 1.0);
            let ch = |i: usize| (w[0].1[i] + f * (w[1].1[i] - w[0].1[i])).round() as u8;
            return Color::rgb(ch(0), ch(1), ch(2));
        }
    }
    Color::rgb(252, 252, 224)
}

/// Render false-color IR thermal map PNG (`thermal_map.png`) with component overlays, hotspot crosshair & colorbar.
#[inline(never)]
pub fn render_thermal_map_png(
    circuit: &Circuit,
    board: &PcbBoard,
    tm: &ThermalMapResult,
    path: &Path,
) -> Result<(), String> {
    let sc = ((760.0 / board.width_mm).min(520.0 / board.height_mm)).clamp(6.0, 18.0) as f32;
    let draw_w = (board.width_mm as f32) * sc;
    let draw_h = (board.height_mm as f32) * sc;
    let ox = 48.0_f32;
    let oy = 64.0_f32;
    let cw = (ox + draw_w + 132.0).ceil() as usize;
    let ch = (oy + draw_h + 54.0).ceil() as usize;

    let mut c = Canvas::new(cw as u32, ch as u32, Color::rgb(13, 17, 23));
    c.draw_text(
        &format!(
            "{} — 2D Thermal Map (Tmax={:.1}C, Tavg={:.1}C, P={:.2}W)",
            circuit.board.name, tm.t_max_c, tm.t_avg_c, tm.total_power_w
        ),
        ox,
        24.0,
        14.0,
        1.4,
        Color::rgb(230, 237, 243),
        TextAlign::Left,
    );

    let t_lo = tm.t_amb_c;
    let t_hi = tm.t_max_c.max(t_lo + 1.0);
    let span = t_hi - t_lo;
    let sample_temp = |u_x: f64, u_y: f64| -> f64 {
        let gx = (u_x * (tm.cols as f64) - 0.5).clamp(0.0, (tm.cols - 1) as f64);
        let gy = (u_y * (tm.rows as f64) - 0.5).clamp(0.0, (tm.rows - 1) as f64);
        let x0 = gx.floor() as usize;
        let y0 = gy.floor() as usize;
        let x1 = (x0 + 1).min(tm.cols - 1);
        let y1 = (y0 + 1).min(tm.rows - 1);
        let fx = gx - (x0 as f64);
        let fy = gy - (y0 as f64);
        let a = tm.temp_grid_c[y0 * tm.cols + x0];
        let b = tm.temp_grid_c[y0 * tm.cols + x1];
        let d = tm.temp_grid_c[y1 * tm.cols + x0];
        let e = tm.temp_grid_c[y1 * tm.cols + x1];
        (a * (1.0 - fx) + b * fx) * (1.0 - fy) + (d * (1.0 - fx) + e * fx) * fy
    };

    // Bilinear false-color IR raster
    let px0 = ox.floor() as usize;
    let py0 = oy.floor() as usize;
    let px1 = (ox + draw_w).ceil().min((cw - 1) as f32) as usize;
    let py1 = (oy + draw_h).ceil().min((ch - 1) as f32) as usize;
    for py in py0..py1 {
        let u_y = (((py as f32) - oy) / draw_h).clamp(0.0, 1.0) as f64;
        for px in px0..px1 {
            let u_x = (((px as f32) - ox) / draw_w).clamp(0.0, 1.0) as f64;
            let col = inferno_color((sample_temp(u_x, u_y) - t_lo) / span);
            c.fill_rect(px as f32, py as f32, 1.0, 1.0, col);
        }
    }

    // Component outlines & designators
    for pl in &board.placements {
        let br = pl.body_rect(circuit);
        let rx = ox + (br.min_x as f32) * sc;
        let ry = oy + (br.min_y as f32) * sc;
        let rw = (br.width() as f32) * sc;
        let rh = (br.height() as f32) * sc;
        c.stroke_rect(rx, ry, rw, rh, 1.1, Color::rgba(255, 255, 255, 165));
        c.draw_text(
            &circuit.parts[pl.part_idx].designator,
            rx + rw * 0.5,
            ry + rh * 0.5 - 4.0,
            9.0,
            1.1,
            Color::rgba(255, 255, 255, 215),
            TextAlign::Center,
        );
    }

    // Hotspot crosshair marker
    let hx = ox + (tm.hotspot_mm.0 as f32) * sc;
    let hy = oy + (tm.hotspot_mm.1 as f32) * sc;
    let wh = Color::rgb(255, 255, 255);
    c.draw_line(hx - 8.0, hy, hx + 8.0, hy, 1.8, wh);
    c.draw_line(hx, hy - 8.0, hx, hy + 8.0, 1.8, wh);
    c.stroke_rect(ox, oy, draw_w, draw_h, 1.8, Color::rgb(200, 210, 224));

    // Vertical Inferno temperature colorbar on the right
    let cb_x = ox + draw_w + 26.0;
    let cb_w = 18.0_f32;
    let steps = 64usize;
    for s in 0..steps {
        let frac = 1.0 - (s as f64) / ((steps - 1) as f64);
        let sy = oy + (s as f32) * (draw_h / (steps as f32));
        c.fill_rect(cb_x, sy, cb_w, draw_h / (steps as f32) + 1.0, inferno_color(frac));
    }
    c.stroke_rect(cb_x, oy, cb_w, draw_h, 1.2, Color::rgb(180, 192, 208));
    for (frac, y_pos) in [(1.0, oy), (0.5, oy + draw_h * 0.5 - 4.0), (0.0, oy + draw_h - 10.0)] {
        let t_lbl = t_lo + frac * span;
        c.draw_text(
            &format!("{t_lbl:.1}C"),
            cb_x + cb_w + 8.0,
            y_pos,
            11.0,
            1.2,
            Color::rgb(210, 220, 232),
            TextAlign::Left,
        );
    }

    c.save_png(path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::parse_kirch;
    use crate::pcb::auto_place_pcb;
    use crate::router::route_pcb;

    #[test]
    fn test_pour_silkscreen_and_pcb_png_render() {
        let dsl = r#"
            board "Render Test" { size: 42mm x 26mm; layers: 2; mask: green }
            parts {
                J1: usb_c_power @ (5.5mm, 13mm, 0deg)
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
        route_pcb(&c, &mut board, 4);
        generate_copper_pours(&c, &mut board);
        place_silkscreen_labels(&c, &mut board);

        assert!(!board.pours.is_empty());
        assert_eq!(board.silk_labels.len(), 4);
        // Verify zero silkscreen-on-pad collisions
        for lbl in &board.silk_labels {
            let bb = lbl.bbox();
            for pad in &board.pads {
                assert!(!bb.intersects(pad.rect()), "silkscreen {} overlaps pad!", lbl.text);
            }
        }

        let tmp = std::env::temp_dir().join("kirch_pcb_render_test");
        let p_top = tmp.join("top.png");
        let p_bot = tmp.join("bot.png");
        render_pcb_png(&c, &board, PcbViewSide::Top, &p_top).unwrap();
        render_pcb_png(&c, &board, PcbViewSide::Bottom, &p_bot).unwrap();
        assert!(std::fs::metadata(&p_top).unwrap().len() > 5000);
        assert!(std::fs::metadata(&p_bot).unwrap().len() > 4000);
        let _ = std::fs::remove_dir_all(&tmp);
    }
}
