//! Multi-layer 8-direction (45-degree octilinear) A* PCB autorouter with
//! PathFinder rip-up & reroute, power trace widths, differential pair guidance, and strict no-acute-angle turns.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::circuit::{Circuit, NetClass};
use crate::math::{Point, Rect, point_to_segment_dist, segment_to_rect_dist, segment_to_segment_dist};
use crate::pcb::{Airwire, CopperLayer, PadWorld, PcbBoard, Teardrop, TraceSegment, Via};

const GRID_MM: f64 = 0.20;
const SAFETY_MM: f64 = 0.06;

// 8 octilinear directions ordered clockwise so angular diff is easy to compute:
// 0:E, 1:SE, 2:S, 3:SW, 4:W, 5:NW, 6:N, 7:NE
const DIRS: [(isize, isize); 8] = [
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
    (-1, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
];

#[derive(Clone, Copy, Eq, PartialEq)]
struct AStarState {
    f: u32,
    g: u32,
    layer: u8,
    gx: u16,
    gy: u16,
    dir: u8, // 0..8, 8 = start
}

impl Ord for AStarState {
    fn cmp(&self, other: &Self) -> Ordering {
        other.f.cmp(&self.f).then_with(|| other.g.cmp(&self.g))
    }
}

impl PartialOrd for AStarState {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[derive(Clone)]
struct Connection {
    net_idx: usize,
    pad_a: usize,
    pad_b: usize,
    width: f64,
    priority: i32,
    manhattan: f64,
    diff_pair: Option<String>,
}

#[derive(Clone)]
struct RoutedConn {
    traces: Vec<TraceSegment>,
    vias: Vec<Via>,
}

struct BgaFanout {
    map: Vec<Option<(f64, f64)>>,
    traces: Vec<TraceSegment>,
    vias: Vec<Via>,
}

/// Automatic 45-degree BGA dog-bone via fanout for interior balls on BGA packages.
fn generate_bga_dogbone_fanout(circuit: &Circuit, board: &PcbBoard) -> BgaFanout {
    let mut map = vec![None; board.pads.len()];
    let mut traces = Vec::new();
    let mut vias = Vec::new();
    let rules = &circuit.board.rules;
    let clr = rules.clearance_mm + 0.02;
    let via_r = rules.via_size_mm * 0.5;
    let tr_w = rules.trace_mm.min(0.22).max(rules.trace_mm.min(rules.diff_width_mm));

    for pl in &board.placements {
        let part = &circuit.parts[pl.part_idx];
        if !part.spec.footprint_name.to_ascii_uppercase().starts_with("BGA") {
            continue;
        }
        // Compute half-span of pads to distinguish interior balls from perimeter balls
        let mut max_dx = 0.0_f64;
        let mut max_dy = 0.0_f64;
        let part_pads: Vec<(usize, &PadWorld)> = board
            .pads
            .iter()
            .enumerate()
            .filter(|(_, p)| p.part_idx == pl.part_idx)
            .collect();
        for (_, p) in &part_pads {
            max_dx = max_dx.max((p.x - pl.x).abs());
            max_dy = max_dy.max((p.y - pl.y).abs());
        }
        if max_dx < 0.5 || max_dy < 0.5 {
            continue;
        }

        // Estimate ball pitch from nearest neighbor pad distance
        let mut pitch = 1.27_f64;
        if let Some((_, p0)) = part_pads.first() {
            let mut min_d = f64::INFINITY;
            for (_, p1) in part_pads.iter().skip(1) {
                let d = (p0.x - p1.x).hypot(p0.y - p1.y);
                if d > 0.2 && d < min_d {
                    min_d = d;
                }
            }
            if min_d.is_finite() {
                pitch = min_d;
            }
        }

        for &(pad_idx, pad) in &part_pads {
            let Some(net_idx) = pad.net_idx else {
                continue;
            };
            let dx = pad.x - pl.x;
            let dy = pad.y - pl.y;
            let is_interior = dx.abs() < max_dx * 0.75 && dy.abs() < max_dy * 0.75;
            if !is_interior {
                continue;
            }
            // Outward quadrant diagonal escape: snaps cleanly into diagonal BGA interstitial
            let sx = if dx >= 0.0 { 1.0 } else { -1.0 };
            let sy = if dy >= 0.0 { 1.0 } else { -1.0 };
            let vx = pad.x + sx * pitch * 0.5;
            let vy = pad.y + sy * pitch * 0.5;
            let vp = Point::new(vx, vy);
            let pp = Point::new(pad.x, pad.y);

            let edge_m = rules.edge_clearance_mm + via_r + 0.02;
            if vx < edge_m
                || vx > board.width_mm - edge_m
                || vy < edge_m
                || vy > board.height_mm - edge_m
            {
                continue;
            }

            let safe_pads = board.pads.iter().all(|other| {
                other.net_idx == Some(net_idx)
                    || (other.rect().dist_to_point(vp) >= via_r + clr
                        && segment_to_rect_dist(pp, vp, other.rect()) >= tr_w * 0.5 + clr)
            });
            let safe_vias = vias.iter().all(|v: &Via| {
                v.net_idx == net_idx || vp.dist(Point::new(v.x, v.y)) >= via_r + v.size * 0.5 + clr
            });
            let safe_ko = circuit.board.keepouts.iter().all(|ko| {
                ko.rect.dist_to_point(vp) >= via_r + clr
                    && segment_to_rect_dist(pp, vp, ko.rect) >= tr_w * 0.5 + clr
            }) && circuit.board.cutouts.iter().all(|co| {
                co.rect.dist_to_point(vp) >= via_r + clr
                    && segment_to_rect_dist(pp, vp, co.rect) >= tr_w * 0.5 + clr
            });

            if safe_pads && safe_vias && safe_ko {
                map[pad_idx] = Some((vx, vy));
                traces.push(TraceSegment {
                    net_idx,
                    layer: CopperLayer::FCu,
                    x0: pad.x,
                    y0: pad.y,
                    x1: vx,
                    y1: vy,
                    width: tr_w,
                });
                vias.push(Via {
                    net_idx,
                    x: vx,
                    y: vy,
                    size: rules.via_size_mm,
                    drill: rules.via_drill_mm,
                });
            }
        }
    }

    BgaFanout { map, traces, vias }
}

/// Route all nets on `board` across its configured copper stackup (2 or 4 layers).
pub fn route_pcb(circuit: &Circuit, board: &mut PcbBoard, max_ripup_rounds: usize) {
    let stackup = CopperLayer::stackup(board.layers);
    let n_layers = stackup.len();
    let cols = ((board.width_mm / GRID_MM).floor() as usize).max(10);
    let rows = ((board.height_mm / GRID_MM).floor() as usize).max(10);

    // Pre-generate DRC-safe 45-degree dog-bone escape vias for interior BGA balls
    let fanout = generate_bga_dogbone_fanout(circuit, board);
    let (bga_fanout_map, fanout_traces, fanout_vias) = (fanout.map, fanout.traces, fanout.vias);

    // Group pads by net (O(1) direct indexing)
    let mut net_pads: Vec<Vec<usize>> = vec![Vec::new(); circuit.nets.len()];
    for (idx, pad) in board.pads.iter().enumerate() {
        if let Some(nidx) = pad.net_idx
            && nidx < net_pads.len()
        {
            net_pads[nidx].push(idx);
        }
    }

    // Build MST connections for every multi-pad net
    let mut conns: Vec<Connection> = Vec::new();
    for (net_idx, net) in circuit.nets.iter().enumerate() {
        let p_indices = &net_pads[net_idx];
        if p_indices.len() < 2 {
            continue;
        }
        let width = net.trace_width(&circuit.board.rules);
        let (priority, diff_pair) = match &net.class {
            NetClass::DiffPair { pair, .. } => (0, Some(pair.clone())),
            NetClass::Power { .. } => (1, None),
            NetClass::Signal if !net.is_ground => (2, None),
            _ => (3, None), // GND routed last (also reinforced by GND copper pour)
        };

        // Prim MST over pad Euclidean distances
        let mut in_tree = vec![p_indices[0]];
        let mut rem: Vec<usize> = p_indices[1..].to_vec();
        while !rem.is_empty() {
            let mut best = (0usize, 0usize, f64::INFINITY);
            for &a in &in_tree {
                for (ri, &b) in rem.iter().enumerate() {
                    let pa = &board.pads[a];
                    let pb = &board.pads[b];
                    let d = (pa.x - pb.x).hypot(pa.y - pb.y);
                    if d < best.2 {
                        best = (a, ri, d);
                    }
                }
            }
            let b_idx = rem.remove(best.1);
            in_tree.push(b_idx);
            let pa = &board.pads[best.0];
            let pb = &board.pads[b_idx];
            conns.push(Connection {
                net_idx,
                pad_a: best.0,
                pad_b: b_idx,
                width,
                priority,
                manhattan: (pa.x - pb.x).abs() + (pa.y - pb.y).abs(),
                diff_pair: diff_pair.clone(),
            });
        }
    }

    // Initial ordering: diff pairs -> power -> short signals -> long signals -> GND
    crate::math::compact_sort_by(&mut conns, |a, b| {
        a.priority
            .cmp(&b.priority)
            .then_with(|| a.manhattan.partial_cmp(&b.manhattan).unwrap_or(Ordering::Equal))
    });

    let mut best_traces: Vec<TraceSegment> = Vec::new();
    let mut best_vias: Vec<Via> = Vec::new();
    let mut best_airwires: Vec<Airwire> = Vec::new();
    let mut best_unrouted = usize::MAX;

    let mut history_cost = vec![0u16; n_layers * cols * rows];
    let mut order: Vec<usize> = (0..conns.len()).collect();
    let rounds = max_ripup_rounds.max(1);

    for round in 0..rounds {
        let mut routed_per_conn: Vec<Option<RoutedConn>> = vec![None; conns.len()];
        let mut all_traces: Vec<TraceSegment> = fanout_traces.clone();
        let mut all_vias: Vec<Via> = fanout_vias.clone();
        let mut failed_indices: Vec<usize> = Vec::new();
        let mut airwires: Vec<Airwire> = Vec::new();

        // Keep track of routed diff-pair traces to guide sibling trace parallel
        let mut diff_guides: Vec<(String, Vec<TraceSegment>)> = Vec::new();

        for &ci in &order {
            let conn = &conns[ci];
            let guide = conn
                .diff_pair
                .as_ref()
                .and_then(|p| diff_guides.iter().find(|(k, _)| k == p).map(|(_, v)| v.as_slice()));
            let is_power = matches!(circuit.nets[conn.net_idx].class, NetClass::Power { .. });
            let is_gnd = circuit.nets[conn.net_idx].is_ground;

            if let Some(rc) = route_single_connection(
                circuit,
                board,
                &stackup,
                cols,
                rows,
                conn,
                &all_traces,
                &all_vias,
                &history_cost,
                guide,
                is_power,
                is_gnd,
                bga_fanout_map[conn.pad_a],
                bga_fanout_map[conn.pad_b],
            ) {
                if let Some(pair) = &conn.diff_pair {
                    if let Some((_, list)) = diff_guides.iter_mut().find(|(k, _)| k == pair) {
                        list.extend(rc.traces.clone());
                    } else {
                        diff_guides.push((pair.clone(), rc.traces.clone()));
                    }
                }
                all_traces.extend(rc.traces.clone());
                all_vias.extend(rc.vias.clone());
                routed_per_conn[ci] = Some(rc);
            } else {
                failed_indices.push(ci);
                let pa = &board.pads[conn.pad_a];
                let pb = &board.pads[conn.pad_b];
                airwires.push(Airwire {
                    net_idx: conn.net_idx,
                    x0: pa.x,
                    y0: pa.y,
                    x1: pb.x,
                    y1: pb.y,
                });
            }
        }

        board.route_iterations = round + 1;
        if airwires.len() < best_unrouted {
            best_unrouted = airwires.len();
            best_traces = all_traces.clone();
            best_vias = all_vias.clone();
            best_airwires = airwires.clone();
        }
        if airwires.is_empty() {
            break;
        }

        // Negotiated congestion update: penalize cells along existing traces near failed bounding boxes,
        // and bubble failed connections to the front of the next rip-up & reroute pass!
        for &fci in &failed_indices {
            let pa = &board.pads[conns[fci].pad_a];
            let pb = &board.pads[conns[fci].pad_b];
            let fbox = Rect::new(pa.x, pa.y, pb.x, pb.y).expand(2.5);
            for tr in &all_traces {
                if tr.net_idx == conns[fci].net_idx {
                    continue;
                }
                if segment_to_rect_dist(Point::new(tr.x0, tr.y0), Point::new(tr.x1, tr.y1), fbox) < 1.5 {
                    let l_idx = stackup.iter().position(|&l| l == tr.layer).unwrap_or(0);
                    mark_trace_history(&mut history_cost, l_idx, cols, rows, tr, 18);
                }
            }
        }

        // Reorder: failed nets first, then remaining preserving priority
        let mut next_order = Vec::with_capacity(order.len());
        for &fci in &failed_indices {
            next_order.push(fci);
        }
        for &ci in &order {
            if !failed_indices.contains(&ci) {
                next_order.push(ci);
            }
        }
        order = next_order;
    }

    board.traces = best_traces;
    board.vias = best_vias;
    board.airwires = best_airwires;

    // Post-route geometric polish: chamfer eligible 90-degree corners into smooth 45-degree miters
    chamfer_traces(circuit, board);

    // High-speed differential pair serpentine/trombone intra-pair length matching
    match_diff_pair_lengths(circuit, board);

    // Generate DRC-safe teardrop transitions at trace-to-pad and trace-to-via junctions
    generate_teardrops(circuit, board);

    // Optional automatic DRC-safe GND via stitching (perimeter shielding ring + interior grid)
    let _ = stitch_gnd_vias(circuit, board);

    // Optional automatic DRC-safe thermal via arrays around high-power components
    if circuit.board.thermal_vias {
        let _ = place_thermal_vias(circuit, board, None);
    }
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn is_gnd_via_spot_safe(
    circuit: &Circuit,
    board: &PcbBoard,
    gnd_idx: usize,
    vp: Point,
    vr: f64,
    clr: f64,
    gnd_via_min_sep: f64,
) -> bool {
    circuit
        .board
        .keepouts
        .iter()
        .all(|ko| ko.rect.dist_to_point(vp) >= vr + clr)
        && circuit
            .board
            .cutouts
            .iter()
            .all(|co| co.rect.dist_to_point(vp) >= vr + clr + 0.15)
        && circuit
            .board
            .mounting_holes
            .iter()
            .all(|mh| vp.dist(Point::new(mh.x_mm, mh.y_mm)) >= mh.keepout_radius_mm() + vr + clr)
        && board
            .pads
            .iter()
            .all(|p| p.rect().dist_to_point(vp) >= vr + clr)
        && board.traces.iter().all(|tr| {
            tr.net_idx == gnd_idx
                || point_to_segment_dist(vp, Point::new(tr.x0, tr.y0), Point::new(tr.x1, tr.y1))
                    >= vr + tr.width * 0.5 + clr
        })
        && board.vias.iter().all(|v| {
            let min_d = if v.net_idx == gnd_idx {
                gnd_via_min_sep
            } else {
                vr + v.size * 0.5 + clr
            };
            vp.dist(Point::new(v.x, v.y)) >= min_d
        })
}

/// Place DRC-safe GND thermal via arrays (`0.30 mm` drill / `0.60 mm` pad) under/around hot components.
/// Strictly checks board edges, keepouts, cutouts, mounting holes, all pads, foreign traces, and vias (0 DRC).
#[inline(never)]
pub fn place_thermal_vias(
    circuit: &Circuit,
    board: &mut PcbBoard,
    hot_parts: Option<&[String]>,
) -> usize {
    let Some(gnd_idx) = circuit.ground_net_idx() else {
        return 0;
    };
    let rules = &circuit.board.rules;
    let via_drill = rules.via_drill_mm.min(0.30);
    let via_size = rules.via_size_mm.max(via_drill + 0.28).min(0.62);
    let vr = via_size * 0.5;
    let clr = rules.clearance_mm + 0.06;
    let edge_m = (rules.edge_clearance_mm + vr + 0.15).max(1.0);
    let pitch = (via_size + clr + 0.30).max(1.10);

    let mut added = 0usize;
    for pl in &board.placements {
        let part = &circuit.parts[pl.part_idx];
        let is_hot = if let Some(list) = hot_parts {
            list.iter().any(|d| d.eq_ignore_ascii_case(&part.designator))
        } else {
            let fp = part.spec.footprint_name.to_ascii_uppercase();
            fp.contains("SOT-223")
                || fp.contains("TO-252")
                || fp.contains("QFN")
                || fp.contains("2512")
                || fp.contains("1206")
                || matches!(
                    part.spec.kind,
                    crate::library::PartKind::Ldo | crate::library::PartKind::Nmos | crate::library::PartKind::Pmos
                )
        };
        if !is_hot {
            continue;
        }

        let br = pl.body_rect(circuit).expand(2.2);
        let x0 = br.min_x.max(edge_m);
        let x1 = br.max_x.min(board.width_mm - edge_m);
        let y0 = br.min_y.max(edge_m);
        let y1 = br.max_y.min(board.height_mm - edge_m);
        let mut part_added = 0usize;
        let mut gy = y0;
        while gy <= y1 + 1e-6 && part_added < 16 {
            let mut gx = x0;
            while gx <= x1 + 1e-6 && part_added < 16 {
                let vp = Point::new(gx, gy);
                if is_gnd_via_spot_safe(circuit, board, gnd_idx, vp, vr, clr, via_size + clr) {
                    board.vias.push(Via {
                        net_idx: gnd_idx,
                        x: gx,
                        y: gy,
                        drill: via_drill,
                        size: via_size,
                    });
                    part_added += 1;
                    added += 1;
                }
                gx += pitch;
            }
            gy += pitch;
        }
    }
    added
}

/// Place DRC-safe accompanying GND return vias within `1.0..2.2 mm` of any high-speed signal via
/// that lacks a nearby GND return via (`> max_dist_mm`). Strictly checks `is_gnd_via_spot_safe` (0 DRC).
#[inline(never)]
pub fn place_return_gnd_vias(circuit: &Circuit, board: &mut PcbBoard, max_dist_mm: f64) -> usize {
    let Some(gnd_idx) = circuit.ground_net_idx() else {
        return 0;
    };
    let rules = &circuit.board.rules;
    let via_drill = rules.via_drill_mm.min(0.30);
    let via_size = rules.via_size_mm.max(via_drill + 0.28).min(0.62);
    let vr = via_size * 0.5;
    let clr = rules.clearance_mm + 0.06;
    let min_sep = via_size + clr;

    let targets: Vec<(f64, f64)> = crate::si::analyze_return_vias(circuit, board)
        .into_iter()
        .filter(|rv| rv.nearest_gnd_via_mm > max_dist_mm)
        .map(|rv| (rv.x_mm, rv.y_mm))
        .collect();

    let mut added = 0usize;
    for (sx, sy) in targets {
        // Re-check if an already-placed return via now covers this signal via
        let already = board.vias.iter().any(|v| {
            v.net_idx == gnd_idx && (v.x - sx).hypot(v.y - sy) <= max_dist_mm
        });
        if already {
            continue;
        }
        'search: for &r in &[1.15_f64, 1.45, 1.75, 2.05, 2.25] {
            for k in 0..12 {
                let ang = (k as f64) * (std::f64::consts::TAU / 12.0);
                let vp = Point::new(sx + r * ang.cos(), sy + r * ang.sin());
                if is_gnd_via_spot_safe(circuit, board, gnd_idx, vp, vr, clr, min_sep) {
                    board.vias.push(Via {
                        net_idx: gnd_idx,
                        x: vp.x,
                        y: vp.y,
                        drill: via_drill,
                        size: via_size,
                    });
                    added += 1;
                    break 'search;
                }
            }
        }
    }
    added
}

/// Place DRC-safe GND stitching vias on a perimeter + interior grid when `board.stitch_gnd_mm` is set.
/// Every candidate via is strictly checked against board edge clearance, keepouts, all pads,
/// foreign-net traces, and existing vias, guaranteeing 0 DRC violations.
pub fn stitch_gnd_vias(circuit: &Circuit, board: &mut PcbBoard) -> usize {
    let Some(pitch_raw) = circuit.board.stitch_gnd_mm else {
        return 0;
    };
    let Some(gnd_idx) = circuit.ground_net_idx() else {
        return 0;
    };

    let pitch = pitch_raw.clamp(1.2, 50.0);
    let rules = &circuit.board.rules;
    let via_size = rules.via_size_mm;
    let via_drill = rules.via_drill_mm;
    let vr = via_size * 0.5;
    let clr = rules.clearance_mm + 0.05; // extra 50um safety margin over DRC rule
    let edge_m = (rules.edge_clearance_mm + vr + 0.15).max(1.0);

    if board.width_mm <= 2.0 * edge_m + 0.5 || board.height_mm <= 2.0 * edge_m + 0.5 {
        return 0;
    }

    let mut candidates: Vec<(f64, f64)> = Vec::new();
    let x_lo = edge_m;
    let x_hi = board.width_mm - edge_m;
    let y_lo = edge_m;
    let y_hi = board.height_mm - edge_m;

    // 1. Perimeter shielding ring (top/bottom edges then left/right edges)
    let mut x = x_lo;
    while x <= x_hi + 1e-6 {
        let cx = x.min(x_hi);
        candidates.push((cx, y_lo));
        candidates.push((cx, y_hi));
        x += pitch;
    }
    let mut y = y_lo + pitch;
    while y < y_hi - 0.5 * pitch {
        candidates.push((x_lo, y));
        candidates.push((x_hi, y));
        y += pitch;
    }

    // 2. Interior uniform stitching grid
    let mut gy = y_lo + pitch;
    while gy <= y_hi - pitch * 0.5 {
        let mut gx = x_lo + pitch;
        while gx <= x_hi - pitch * 0.5 {
            candidates.push((gx, gy));
            gx += pitch;
        }
        gy += pitch;
    }

    let mut added = 0usize;
    let gnd_sep = (via_size + clr).max(pitch * 0.65);
    for (vx, vy) in candidates {
        if !is_gnd_via_spot_safe(circuit, board, gnd_idx, Point::new(vx, vy), vr, clr, gnd_sep) {
            continue;
        }

        board.vias.push(Via {
            net_idx: gnd_idx,
            x: vx,
            y: vy,
            size: via_size,
            drill: via_drill,
        });
        added += 1;
    }

    added
}

/// Replace sharp 90-degree elbows along traces with smooth 45-degree miters whenever DRC clearance is preserved.
fn chamfer_traces(circuit: &Circuit, board: &mut PcbBoard) {
    let clr = circuit.board.rules.clearance_mm + 0.03;
    let miter = 0.40_f64;

    let mut i = 0usize;
    while i + 1 < board.traces.len() {
        let a = board.traces[i].clone();
        let b = board.traces[i + 1].clone();
        // Must be consecutive segments of same net, layer, width meeting at (a.x1, a.y1) == (b.x0, b.y0)
        let same_joint = a.net_idx == b.net_idx
            && a.layer == b.layer
            && (a.width - b.width).abs() < 1e-6
            && (a.x1 - b.x0).hypot(a.y1 - b.y0) < 1e-4;
        if !same_joint {
            i += 1;
            continue;
        }
        let len_a = a.length();
        let len_b = b.length();
        if len_a < miter * 2.2 || len_b < miter * 2.2 {
            i += 1;
            continue;
        }
        let uax = (a.x1 - a.x0) / len_a;
        let uay = (a.y1 - a.y0) / len_a;
        let ubx = (b.x1 - b.x0) / len_b;
        let uby = (b.y1 - b.y0) / len_b;
        // Only chamfer pure 90-degree corners (dot product ~ 0)
        if (uax * ubx + uay * uby).abs() > 0.05 {
            i += 1;
            continue;
        }

        let p_cut_a = Point::new(a.x1 - uax * miter, a.y1 - uay * miter);
        let p_cut_b = Point::new(b.x0 + ubx * miter, b.y0 + uby * miter);
        let hw = a.width * 0.5;

        // Verify the diagonal miter segment clears all foreign pads, vias, and traces
        let pad_safe = board.pads.iter().all(|pad| {
            pad.net_idx == Some(a.net_idx)
                || !pad.on_layer(a.layer)
                || segment_to_rect_dist(p_cut_a, p_cut_b, pad.rect()) >= hw + clr
        });
        let via_safe = pad_safe
            && board.vias.iter().all(|v| {
                v.net_idx == a.net_idx
                    || point_to_segment_dist(Point::new(v.x, v.y), p_cut_a, p_cut_b)
                        >= hw + v.size * 0.5 + clr
            });
        let trace_safe = via_safe
            && circuit.board.keepouts.iter().all(|ko| {
                segment_to_rect_dist(p_cut_a, p_cut_b, ko.rect) >= hw + clr
            })
            && circuit.board.cutouts.iter().all(|co| {
                segment_to_rect_dist(p_cut_a, p_cut_b, co.rect) >= hw + clr
            })
            && board.traces.iter().all(|tr| {
                tr.net_idx == a.net_idx
                    || tr.layer != a.layer
                    || segment_to_segment_dist(
                        p_cut_a,
                        p_cut_b,
                        Point::new(tr.x0, tr.y0),
                        Point::new(tr.x1, tr.y1),
                    ) >= hw + tr.width * 0.5 + clr
            });

        if trace_safe {
            board.traces[i].x1 = p_cut_a.x;
            board.traces[i].y1 = p_cut_a.y;
            board.traces[i + 1].x0 = p_cut_b.x;
            board.traces[i + 1].y0 = p_cut_b.y;
            board.traces.insert(
                i + 1,
                TraceSegment {
                    net_idx: a.net_idx,
                    layer: a.layer,
                    x0: p_cut_a.x,
                    y0: p_cut_a.y,
                    x1: p_cut_b.x,
                    y1: p_cut_b.y,
                    width: a.width,
                },
            );
            i += 2;
        } else {
            i += 1;
        }
    }
}

/// Check if a candidate segment on `net_idx`/`layer` is completely DRC-safe against
/// board boundaries, keepouts, foreign pads/vias/traces, and non-adjacent same-net traces.
#[allow(clippy::too_many_arguments)]
fn is_meander_seg_safe(
    circuit: &Circuit,
    board: &PcbBoard,
    net_idx: usize,
    layer: CopperLayer,
    width: f64,
    p0: Point,
    p1: Point,
    ignore_trace_idx: usize,
) -> bool {
    let rules = &circuit.board.rules;
    let clr = rules.clearance_mm + 0.03;
    let hw = width * 0.5;
    let edge_m = rules.edge_clearance_mm + hw + 0.03;

    if p0.x.min(p1.x) < edge_m
        || p0.x.max(p1.x) > board.width_mm - edge_m
        || p0.y.min(p1.y) < edge_m
        || p0.y.max(p1.y) > board.height_mm - edge_m
    {
        return false;
    }

    for ko in &circuit.board.keepouts {
        if segment_to_rect_dist(p0, p1, ko.rect) < hw + clr {
            return false;
        }
    }
    for co in &circuit.board.cutouts {
        if segment_to_rect_dist(p0, p1, co.rect) < hw + clr {
            return false;
        }
    }

    for pad in &board.pads {
        if pad.net_idx == Some(net_idx) || !pad.on_layer(layer) {
            continue;
        }
        if segment_to_rect_dist(p0, p1, pad.rect()) < hw + clr {
            return false;
        }
    }

    for v in &board.vias {
        if v.net_idx == net_idx {
            continue;
        }
        if point_to_segment_dist(Point::new(v.x, v.y), p0, p1) < hw + v.size * 0.5 + clr {
            return false;
        }
    }

    for (ti, tr) in board.traces.iter().enumerate() {
        if ti == ignore_trace_idx || tr.layer != layer {
            continue;
        }
        let q0 = Point::new(tr.x0, tr.y0);
        let q1 = Point::new(tr.x1, tr.y1);
        if tr.net_idx == net_idx {
            // Allow touching at endpoints of adjacent segments, forbid intersecting/crowding elsewhere
            let shares_end = q0.dist(p0) < 0.05
                || q0.dist(p1) < 0.05
                || q1.dist(p0) < 0.05
                || q1.dist(p1) < 0.05;
            if !shares_end && segment_to_segment_dist(p0, p1, q0, q1) < hw + tr.width * 0.5 + clr {
                return false;
            }
        } else if segment_to_segment_dist(p0, p1, q0, q1) < hw + tr.width * 0.5 + clr {
            return false;
        }
    }

    true
}

/// Insert DRC-verified 45°-chamfered trombone meanders on `short_net` until within `tol_mm` of `target_len`.
fn meander_net_towards_target(
    circuit: &Circuit,
    board: &mut PcbBoard,
    short_net: usize,
    target_len: f64,
    tol_mm: f64,
) {
    let clr = circuit.board.rules.clearance_mm;
    for _pass in 0..8 {
        let cur_len: f64 = board
            .traces
            .iter()
            .filter(|t| t.net_idx == short_net)
            .map(TraceSegment::length)
            .sum();
        let skew = target_len - cur_len;
        if skew <= tol_mm {
            break;
        }
        let mut candidates: Vec<(usize, f64)> = board
            .traces
            .iter()
            .enumerate()
            .filter(|(_, t)| t.net_idx == short_net && t.length() >= 1.8)
            .map(|(idx, t)| (idx, t.length()))
            .collect();
        crate::math::compact_sort_by(&mut candidates, |a, b| {
            b.1.partial_cmp(&a.1).unwrap_or(Ordering::Equal)
        });

        let mut applied = false;
        for (seg_idx, seg_len) in candidates {
            let seg = board.traces[seg_idx].clone();
            let ux = (seg.x1 - seg.x0) / seg_len;
            let uy = (seg.y1 - seg.y0) / seg_len;
            if ux.abs() > 0.05 && uy.abs() > 0.05 {
                continue;
            }
            let nx = -uy;
            let ny = ux;
            let min_span = (seg.width + clr + 0.30).max(0.85);
            if seg_len < min_span + 0.9 {
                continue;
            }
            let span = (seg_len * 0.48).clamp(min_span, min_span.max(2.2));
            let margin_start = (seg_len - span) * 0.5;
            let max_amp = (skew * 0.5).clamp(0.35, 2.4);

            'try_meander: for &side in &[1.0_f64, -1.0_f64] {
                for &frac in &[1.0_f64, 0.75, 0.5, 0.35] {
                    let amp = max_amp * frac;
                    if amp < 0.25 {
                        continue;
                    }
                    let ch = (amp * 0.35).min(span * 0.25).min(0.35);
                    let p0 = Point::new(seg.x0, seg.y0);
                    let p1 = Point::new(seg.x1, seg.y1);
                    let a = Point::new(p0.x + ux * margin_start, p0.y + uy * margin_start);
                    let b = Point::new(a.x + ux * ch + nx * side * ch, a.y + uy * ch + ny * side * ch);
                    let c = Point::new(a.x + ux * ch + nx * side * amp, a.y + uy * ch + ny * side * amp);
                    let d = Point::new(a.x + ux * (span - ch) + nx * side * amp, a.y + uy * (span - ch) + ny * side * amp);
                    let e = Point::new(a.x + ux * (span - ch) + nx * side * ch, a.y + uy * (span - ch) + ny * side * ch);
                    let f = Point::new(a.x + ux * span, a.y + uy * span);

                    let pts = [p0, a, b, c, d, e, f, p1];
                    if (span - 2.0 * ch).abs() < seg.width + clr + 0.04 {
                        continue;
                    }
                    let all_safe = pts.windows(2).all(|w| {
                        w[0].dist(w[1]) < 1e-4
                            || is_meander_seg_safe(circuit, board, seg.net_idx, seg.layer, seg.width, w[0], w[1], seg_idx)
                    });
                    if all_safe {
                        let new_segs: Vec<TraceSegment> = pts
                            .windows(2)
                            .filter(|w| w[0].dist(w[1]) >= 1e-4)
                            .map(|w| TraceSegment {
                                net_idx: seg.net_idx,
                                layer: seg.layer,
                                x0: w[0].x,
                                y0: w[0].y,
                                x1: w[1].x,
                                y1: w[1].y,
                                width: seg.width,
                            })
                            .collect();
                        board.traces.splice(seg_idx..=seg_idx, new_segs);
                        applied = true;
                        break 'try_meander;
                    }
                }
            }
            if applied {
                break;
            }
        }
        if !applied {
            break;
        }
    }
}

/// True serpentine / trombone length-matching for `@diff_pair` nets and `length_match` bus groups:
/// inserts DRC-verified 45°-chamfered trombone meanders on shorter nets to reduce skew.
fn match_diff_pair_lengths(circuit: &Circuit, board: &mut PcbBoard) {
    let mut pairs: Vec<(String, Vec<usize>)> = Vec::new();
    for (ni, net) in circuit.nets.iter().enumerate() {
        if let NetClass::DiffPair { pair, .. } = &net.class {
            if let Some((_, list)) = pairs.iter_mut().find(|(k, _)| k == pair) {
                list.push(ni);
            } else {
                pairs.push((pair.clone(), vec![ni]));
            }
        }
    }
    for (_pair_name, members) in pairs {
        if members.len() < 2 {
            continue;
        }
        let (n0, n1) = (members[0], members[1]);
        let l0: f64 = board.traces.iter().filter(|t| t.net_idx == n0).map(TraceSegment::length).sum();
        let l1: f64 = board.traces.iter().filter(|t| t.net_idx == n1).map(TraceSegment::length).sum();
        if l0 < l1 {
            meander_net_towards_target(circuit, board, n0, l1, 0.25);
        } else {
            meander_net_towards_target(circuit, board, n1, l0, 0.25);
        }
    }

    // Multi-net bus length matching groups (`length_match SPI (CLK, MOSI, MISO) tol=1.5mm`)
    for grp in &circuit.board.length_match_groups {
        let idxs: Vec<usize> = grp
            .nets
            .iter()
            .filter_map(|name| circuit.find_net(name).map(|(ni, _)| ni))
            .collect();
        if idxs.len() < 2 {
            continue;
        }
        let max_len = idxs
            .iter()
            .map(|&ni| board.traces.iter().filter(|t| t.net_idx == ni).map(TraceSegment::length).sum::<f64>())
            .fold(0.0_f64, f64::max);
        for &ni in &idxs {
            meander_net_towards_target(circuit, board, ni, max_len, grp.tol_mm.min(0.4));
        }
    }
}

/// Generate DRC-verified copper teardrop fillets at trace-to-pad and trace-to-via junctions.
pub fn generate_teardrops(circuit: &Circuit, board: &mut PcbBoard) {
    board.teardrops.clear();
    let clr = circuit.board.rules.clearance_mm + 0.02;

    for tr in &board.traces {
        let len = tr.length();
        if len < 0.50 {
            continue;
        }
        let ux = (tr.x1 - tr.x0) / len;
        let uy = (tr.y1 - tr.y0) / len;
        let hw = tr.width * 0.5;

        // Check both ends of the trace segment
        for &(ex, ey, dir_x, dir_y) in &[(tr.x0, tr.y0, ux, uy), (tr.x1, tr.y1, -ux, -uy)] {
            let ep = Point::new(ex, ey);
            let mut target_r: Option<f64> = None;

            // Match pad center on same net & layer
            for pad in &board.pads {
                if pad.net_idx == Some(tr.net_idx)
                    && pad.on_layer(tr.layer)
                    && ep.dist(Point::new(pad.x, pad.y)) < 0.12
                {
                    let r = pad.w.min(pad.h) * 0.5;
                    if r > hw * 1.18 {
                        target_r = Some(r);
                    }
                    break;
                }
            }
            // Or match via center on same net
            if target_r.is_none() {
                for v in &board.vias {
                    if v.net_idx == tr.net_idx && ep.dist(Point::new(v.x, v.y)) < 0.12 {
                        let r = v.size * 0.5;
                        if r > hw * 1.15 {
                            target_r = Some(r);
                        }
                        break;
                    }
                }
            }

            let Some(pr) = target_r else {
                continue;
            };

            let nx = -dir_y;
            let ny = dir_x;
            let base_half = (pr * 0.78).min(hw * 1.85);
            let max_tip = (len * 0.42).min(0.75);
            if max_tip < 0.20 {
                continue;
            }
            let tip_dist = (pr * 1.15).clamp(0.20, max_tip);
            let base_dist = (pr * 0.25).min(tip_dist * 0.35);

            let p_b0 = Point::new(ex + dir_x * base_dist + nx * base_half, ey + dir_y * base_dist + ny * base_half);
            let p_b1 = Point::new(ex + dir_x * base_dist - nx * base_half, ey + dir_y * base_dist - ny * base_half);
            let p_t0 = Point::new(ex + dir_x * tip_dist + nx * hw, ey + dir_y * tip_dist + ny * hw);
            let p_t1 = Point::new(ex + dir_x * tip_dist - nx * hw, ey + dir_y * tip_dist - ny * hw);

            // Verify teardrop outer edges stay strictly clear of foreign pads & keepouts
            let safe = board.pads.iter().all(|pad| {
                pad.net_idx == Some(tr.net_idx)
                    || !pad.on_layer(tr.layer)
                    || (segment_to_rect_dist(p_b0, p_t0, pad.rect()) >= clr
                        && segment_to_rect_dist(p_b1, p_t1, pad.rect()) >= clr)
            }) && circuit.board.keepouts.iter().all(|ko| {
                segment_to_rect_dist(p_b0, p_t0, ko.rect) >= clr
                    && segment_to_rect_dist(p_b1, p_t1, ko.rect) >= clr
            }) && circuit.board.cutouts.iter().all(|co| {
                segment_to_rect_dist(p_b0, p_t0, co.rect) >= clr
                    && segment_to_rect_dist(p_b1, p_t1, co.rect) >= clr
            });

            if safe {
                board.teardrops.push(Teardrop {
                    net_idx: tr.net_idx,
                    layer: tr.layer,
                    pts: [(p_b0.x, p_b0.y), (p_t0.x, p_t0.y), (p_t1.x, p_t1.y), (p_b1.x, p_b1.y)],
                });
            }
        }
    }
}

fn mark_trace_history(
    hist: &mut [u16],
    l_idx: usize,
    cols: usize,
    rows: usize,
    tr: &TraceSegment,
    add: u16,
) {
    let steps = ((tr.length() / GRID_MM).ceil() as usize).max(1);
    let layer_off = l_idx * cols * rows;
    for s in 0..=steps {
        let t = s as f64 / steps as f64;
        let x = tr.x0 + (tr.x1 - tr.x0) * t;
        let y = tr.y0 + (tr.y1 - tr.y0) * t;
        let gx = ((x / GRID_MM).round() as isize).clamp(0, (cols - 1) as isize) as usize;
        let gy = ((y / GRID_MM).round() as isize).clamp(0, (rows - 1) as isize) as usize;
        let idx = layer_off + gy * cols + gx;
        hist[idx] = hist[idx].saturating_add(add).min(600);
    }
}

#[allow(clippy::too_many_arguments)]
fn route_single_connection(
    circuit: &Circuit,
    board: &PcbBoard,
    stackup: &[CopperLayer],
    cols: usize,
    rows: usize,
    conn: &Connection,
    existing_traces: &[TraceSegment],
    existing_vias: &[Via],
    history_cost: &[u16],
    diff_guide: Option<&[TraceSegment]>,
    is_power: bool,
    is_gnd: bool,
    fanout_a: Option<(f64, f64)>,
    fanout_b: Option<(f64, f64)>,
) -> Option<RoutedConn> {
    let n_layers = stackup.len();
    let plane_size = cols * rows;
    let rules = &circuit.board.rules;
    let clr = rules.clearance_mm;
    let half_w = conn.width * 0.5;
    let via_r = rules.via_size_mm * 0.5;

    let pad_a = &board.pads[conn.pad_a];
    let pad_b = &board.pads[conn.pad_b];

    // Hard obstacle maps: `blocked[layer][y][x]` for traces, `via_blocked[y][x]` for vias
    let mut blocked = vec![false; n_layers * plane_size];
    let mut via_blocked = vec![false; plane_size];
    let mut same_net_bonus = vec![false; n_layers * plane_size];

    // 1. Board edge keepout margin & explicit board keepout zones
    let edge_cells = ((rules.edge_clearance_mm + half_w + SAFETY_MM) / GRID_MM).ceil() as usize;
    let via_edge_cells = ((rules.edge_clearance_mm + via_r + SAFETY_MM) / GRID_MM).ceil() as usize;
    for y in 0..rows {
        for x in 0..cols {
            if x < edge_cells || x + edge_cells >= cols || y < edge_cells || y + edge_cells >= rows {
                for l in 0..n_layers {
                    blocked[l * plane_size + y * cols + x] = true;
                }
            }
            if x < via_edge_cells
                || x + via_edge_cells >= cols
                || y < via_edge_cells
                || y + via_edge_cells >= rows
            {
                via_blocked[y * cols + x] = true;
            }
        }
    }
    for rect in circuit
        .board
        .keepouts
        .iter()
        .map(|k| k.rect)
        .chain(circuit.board.cutouts.iter().map(|c| c.rect))
    {
        let ko_trace = rect.expand(clr + half_w + SAFETY_MM);
        let ko_via = rect.expand(clr + via_r + SAFETY_MM);
        for l_idx in 0..n_layers {
            mark_rect_blocked(
                &mut blocked[l_idx * plane_size..(l_idx + 1) * plane_size],
                cols,
                rows,
                ko_trace,
            );
        }
        mark_rect_blocked(&mut via_blocked, cols, rows, ko_via);
    }
    for mh in &circuit.board.mounting_holes {
        let r_tr = mh.keepout_radius_mm() + clr + half_w + SAFETY_MM;
        let r_vi = mh.keepout_radius_mm() + clr + via_r + SAFETY_MM;
        for l_idx in 0..n_layers {
            mark_circle_blocked(
                &mut blocked[l_idx * plane_size..(l_idx + 1) * plane_size],
                cols,
                rows,
                mh.x_mm,
                mh.y_mm,
                r_tr,
            );
        }
        mark_circle_blocked(&mut via_blocked, cols, rows, mh.x_mm, mh.y_mm, r_vi);
    }

    // 2. Mark foreign pads (and own-pad via keepout so vias don't drill into SMD pads)
    for (pidx, pad) in board.pads.iter().enumerate() {
        let same_net = pad.net_idx == Some(conn.net_idx);
        let prect = pad.rect();
        if !same_net {
            let trace_infl = clr + half_w + SAFETY_MM;
            let via_infl = clr + via_r + SAFETY_MM;
            for (l_idx, &layer) in stackup.iter().enumerate() {
                if pad.on_layer(layer) {
                    mark_rect_blocked(&mut blocked[l_idx * plane_size..(l_idx + 1) * plane_size], cols, rows, prect.expand(trace_infl));
                }
            }
            mark_rect_blocked(&mut via_blocked, cols, rows, prect.expand(via_infl));
        } else {
            // Avoid placing vias right on top of SMD pads (neat industrial practice)
            mark_rect_blocked(&mut via_blocked, cols, rows, prect.expand(via_r + 0.15));
            if pidx != conn.pad_a && pidx != conn.pad_b {
                // Allow connecting through other pads on the SAME net (free reuse!)
                for (l_idx, &layer) in stackup.iter().enumerate() {
                    if pad.on_layer(layer) {
                        mark_rect_blocked(&mut same_net_bonus[l_idx * plane_size..(l_idx + 1) * plane_size], cols, rows, prect);
                    }
                }
            }
        }
    }

    // 3. Mark foreign traces and reward same-net traces (T-junction sharing!)
    for tr in existing_traces {
        let Some(l_idx) = stackup.iter().position(|&l| l == tr.layer) else {
            continue;
        };
        if tr.net_idx != conn.net_idx {
            let rad_trace = tr.width * 0.5 + clr + half_w + SAFETY_MM;
            let rad_via = tr.width * 0.5 + clr + via_r + SAFETY_MM;
            mark_seg_blocked(&mut blocked[l_idx * plane_size..(l_idx + 1) * plane_size], cols, rows, tr, rad_trace);
            mark_seg_blocked(&mut via_blocked, cols, rows, tr, rad_via);
        } else {
            mark_seg_blocked(&mut same_net_bonus[l_idx * plane_size..(l_idx + 1) * plane_size], cols, rows, tr, tr.width * 0.4);
        }
    }

    // 4. Mark foreign vias across ALL layers
    for v in existing_vias {
        if v.net_idx != conn.net_idx {
            let rad_trace = v.size * 0.5 + clr + half_w + SAFETY_MM;
            let rad_via = v.size * 0.5 + clr + via_r + SAFETY_MM;
            for l_idx in 0..n_layers {
                mark_circle_blocked(&mut blocked[l_idx * plane_size..(l_idx + 1) * plane_size], cols, rows, v.x, v.y, rad_trace);
            }
            mark_circle_blocked(&mut via_blocked, cols, rows, v.x, v.y, rad_via);
        }
    }

    // 5. Find closest valid grid entry cells for start & goal (preferring BGA dog-bone escape via if present)
    let (start_x, start_y) = fanout_a.unwrap_or((pad_a.x, pad_a.y));
    let (goal_x, goal_y) = fanout_b.unwrap_or((pad_b.x, pad_b.y));
    let sx = ((start_x / GRID_MM).round() as isize).clamp(1, (cols - 2) as isize) as usize;
    let sy = ((start_y / GRID_MM).round() as isize).clamp(1, (rows - 2) as isize) as usize;
    let tx = ((goal_x / GRID_MM).round() as isize).clamp(1, (cols - 2) as isize) as usize;
    let ty = ((goal_y / GRID_MM).round() as isize).clamp(1, (rows - 2) as isize) as usize;

    // Unblock exact pad interior cells for start/goal pads (safely checked against foreign pads!)
    unblock_pad_entry(&mut blocked, stackup, cols, rows, pad_a, &board.pads, conn.net_idx, clr + half_w);
    unblock_pad_entry(&mut blocked, stackup, cols, rows, pad_b, &board.pads, conn.net_idx, clr + half_w);
    if fanout_a.is_some() {
        for l_idx in 0..n_layers {
            blocked[l_idx * plane_size + sy * cols + sx] = false;
        }
    }
    if fanout_b.is_some() {
        for l_idx in 0..n_layers {
            blocked[l_idx * plane_size + ty * cols + tx] = false;
        }
    }

    let total_cells = n_layers * plane_size;
    let mut best_g = vec![u32::MAX; total_cells];
    let mut parent = vec![u32::MAX; total_cells];
    let mut heap = BinaryHeap::new();

    // Seed start on every layer pad_a (or its dog-bone escape via) physically exists on
    for (l_idx, &layer) in stackup.iter().enumerate() {
        if fanout_a.is_some() || pad_a.on_layer(layer) {
            let idx = l_idx * plane_size + sy * cols + sx;
            best_g[idx] = 0;
            heap.push(AStarState {
                f: octile_h(sx, sy, tx, ty),
                g: 0,
                layer: l_idx as u8,
                gx: sx as u16,
                gy: sy as u16,
                dir: 8,
            });
        }
    }

    let mut goal_reached: Option<usize> = None;

    while let Some(cur) = heap.pop() {
        let l = cur.layer as usize;
        let gx = cur.gx as usize;
        let gy = cur.gy as usize;
        let c_idx = l * plane_size + gy * cols + gx;

        if cur.g > best_g[c_idx] {
            continue;
        }
        if gx == tx && gy == ty && (fanout_b.is_some() || pad_b.on_layer(stackup[l])) {
            goal_reached = Some(c_idx);
            break;
        }

        // Expand 8 octilinear neighbors on current layer
        for (d_id, &(dx, dy)) in DIRS.iter().enumerate() {
            // Strictly forbid acute turns (< 90 deg, i.e., angular step of 3 or 4 out of 8)
            if cur.dir < 8 {
                let diff = ((d_id as i32) - (cur.dir as i32)).rem_euclid(8);
                let ang = diff.min(8 - diff);
                if ang >= 3 {
                    continue;
                }
            }

            let nx = gx as isize + dx;
            let ny = gy as isize + dy;
            if nx < 1 || ny < 1 || nx >= (cols - 1) as isize || ny >= (rows - 1) as isize {
                continue;
            }
            let nux = nx as usize;
            let nuy = ny as usize;
            let n_idx = l * plane_size + nuy * cols + nux;

            let is_goal = nux == tx && nuy == ty && (fanout_b.is_some() || pad_b.on_layer(stackup[l]));
            if !is_goal && blocked[n_idx] {
                continue;
            }

            // Diagonal corner-cutting guard: disallow squeezing diagonally between two blocked orthogonal cells
            if dx != 0 && dy != 0 {
                let adj1 = l * plane_size + gy * cols + nux;
                let adj2 = l * plane_size + nuy * cols + gx;
                if blocked[adj1] && blocked[adj2] {
                    continue;
                }
            }

            let is_diag = dx != 0 && dy != 0;
            let mut step_cost: u32 = if is_diag { 14 } else { 10 };

            // Layer directional preference (reduces crossings neatly on 2L & 4L)
            let layer_enum = stackup[l];
            match layer_enum {
                CopperLayer::FCu => {
                    if dy != 0 && dx == 0 {
                        step_cost += 1;
                    }
                }
                CopperLayer::BCu => {
                    if dx != 0 && dy == 0 {
                        step_cost += 1;
                    }
                    // Prefer keeping short nets on F.Cu to minimize unnecessary vias
                    step_cost += 4;
                }
                CopperLayer::In1Cu => {
                    // Dedicated GND inner plane on 4-layer boards
                    if is_gnd {
                        step_cost = step_cost.saturating_sub(2);
                    } else {
                        step_cost += 8;
                    }
                }
                CopperLayer::In2Cu => {
                    // Dedicated Power inner plane on 4-layer boards
                    if is_power {
                        step_cost = step_cost.saturating_sub(2);
                    } else {
                        step_cost += 6;
                    }
                }
            }

            // Bend penalty: prefer 45 deg chamfer bends (+4) over sharp 90 deg (+10)
            if cur.dir < 8 && cur.dir != d_id as u8 {
                let diff = ((d_id as i32) - (cur.dir as i32)).rem_euclid(8);
                let ang = diff.min(8 - diff);
                step_cost += if ang == 1 { 4 } else { 10 };
            }

            // Reuse same-net copper cheaply (natural T-junction sharing)
            if same_net_bonus[n_idx] {
                step_cost = (step_cost / 2).max(2);
            }

            // Differential pair parallel guidance bonus
            if let Some(guides) = diff_guide {
                let wx = nux as f64 * GRID_MM;
                let wy = nuy as f64 * GRID_MM;
                let target_sep = conn.width + rules.diff_gap_mm;
                let mut min_d = f64::INFINITY;
                for gtr in guides {
                    if gtr.layer == layer_enum {
                        let d = point_to_segment_dist(
                            Point::new(wx, wy),
                            Point::new(gtr.x0, gtr.y0),
                            Point::new(gtr.x1, gtr.y1),
                        );
                        min_d = min_d.min(d);
                    }
                }
                if (min_d - target_sep).abs() < 0.35 {
                    step_cost = step_cost.saturating_sub(3).max(4);
                }
            }

            // Negotiated congestion history cost
            step_cost += u32::from(history_cost[n_idx]);

            let ng = cur.g + step_cost;
            if ng < best_g[n_idx] {
                best_g[n_idx] = ng;
                parent[n_idx] = c_idx as u32;
                let h = octile_h(nux, nuy, tx, ty);
                heap.push(AStarState {
                    f: ng + h,
                    g: ng,
                    layer: l as u8,
                    gx: nux as u16,
                    gy: nuy as u16,
                    dir: d_id as u8,
                });
            }
        }

        // Expand via transitions to other layers at `(gx, gy)`
        if !via_blocked[gy * cols + gx] {
            for nl in 0..n_layers {
                if nl == l {
                    continue;
                }
                let n_idx = nl * plane_size + gy * cols + gx;
                if blocked[n_idx] {
                    continue;
                }
                let via_cost = 165u32 + u32::from(history_cost[n_idx]);
                let ng = cur.g + via_cost;
                if ng < best_g[n_idx] {
                    best_g[n_idx] = ng;
                    parent[n_idx] = c_idx as u32;
                    let h = octile_h(gx, gy, tx, ty);
                    heap.push(AStarState {
                        f: ng + h,
                        g: ng,
                        layer: nl as u8,
                        gx: gx as u16,
                        gy: gy as u16,
                        dir: 8, // Reset direction cleanly at via
                    });
                }
            }
        }
    }

    let goal_idx = goal_reached?;

    // Reconstruct path `(layer_idx, gx, gy)`
    let mut raw_nodes: Vec<(usize, usize, usize)> = Vec::new();
    let mut cur = goal_idx;
    while cur != u32::MAX as usize {
        let l = cur / plane_size;
        let rem = cur % plane_size;
        let gy = rem / cols;
        let gx = rem % cols;
        raw_nodes.push((l, gx, gy));
        let p = parent[cur];
        if p == u32::MAX {
            break;
        }
        cur = p as usize;
    }
    raw_nodes.reverse();

    // Convert grid steps to crisp merged collinear segments + vias
    let mut traces: Vec<TraceSegment> = Vec::new();
    let mut vias: Vec<Via> = Vec::new();

    if raw_nodes.is_empty() {
        return None;
    }

    // Exact start center tie-in (pad or BGA dog-bone escape via)
    let first = raw_nodes[0];
    let fx = first.1 as f64 * GRID_MM;
    let fy = first.2 as f64 * GRID_MM;
    if (fx - start_x).hypot(fy - start_y) > 0.01 {
        traces.push(TraceSegment {
            net_idx: conn.net_idx,
            layer: stackup[first.0],
            x0: start_x,
            y0: start_y,
            x1: fx,
            y1: fy,
            width: conn.width,
        });
    }

    // Merge consecutive collinear grid moves on the same layer
    let mut run_start = raw_nodes[0];
    let mut run_dir: Option<(isize, isize)> = None;
    let mut prev = raw_nodes[0];

    for &node in raw_nodes.iter().skip(1) {
        if node.0 != prev.0 {
            // Flush current segment run before layer transition
            if prev.1 != run_start.1 || prev.2 != run_start.2 {
                traces.push(TraceSegment {
                    net_idx: conn.net_idx,
                    layer: stackup[run_start.0],
                    x0: run_start.1 as f64 * GRID_MM,
                    y0: run_start.2 as f64 * GRID_MM,
                    x1: prev.1 as f64 * GRID_MM,
                    y1: prev.2 as f64 * GRID_MM,
                    width: conn.width,
                });
            }
            vias.push(Via {
                net_idx: conn.net_idx,
                x: prev.1 as f64 * GRID_MM,
                y: prev.2 as f64 * GRID_MM,
                size: rules.via_size_mm,
                drill: rules.via_drill_mm,
            });
            run_start = node;
            run_dir = None;
            prev = node;
            continue;
        }

        let dir = (node.1 as isize - prev.1 as isize, node.2 as isize - prev.2 as isize);
        if let Some(rd) = run_dir
            && rd != dir
        {
            traces.push(TraceSegment {
                net_idx: conn.net_idx,
                layer: stackup[run_start.0],
                x0: run_start.1 as f64 * GRID_MM,
                y0: run_start.2 as f64 * GRID_MM,
                x1: prev.1 as f64 * GRID_MM,
                y1: prev.2 as f64 * GRID_MM,
                width: conn.width,
            });
            run_start = prev;
        }
        run_dir = Some(dir);
        prev = node;
    }

    if prev.1 != run_start.1 || prev.2 != run_start.2 {
        traces.push(TraceSegment {
            net_idx: conn.net_idx,
            layer: stackup[run_start.0],
            x0: run_start.1 as f64 * GRID_MM,
            y0: run_start.2 as f64 * GRID_MM,
            x1: prev.1 as f64 * GRID_MM,
            y1: prev.2 as f64 * GRID_MM,
            width: conn.width,
        });
    }

    // Exact goal center tie-in (pad or BGA dog-bone escape via)
    let &last = raw_nodes.last()?;
    let lx = last.1 as f64 * GRID_MM;
    let ly = last.2 as f64 * GRID_MM;
    if (lx - goal_x).hypot(ly - goal_y) > 0.01 {
        traces.push(TraceSegment {
            net_idx: conn.net_idx,
            layer: stackup[last.0],
            x0: lx,
            y0: ly,
            x1: goal_x,
            y1: goal_y,
            width: conn.width,
        });
    }

    Some(RoutedConn { traces, vias })
}

#[inline]
fn octile_h(x0: usize, y0: usize, x1: usize, y1: usize) -> u32 {
    let dx = x0.abs_diff(x1) as u32;
    let dy = y0.abs_diff(y1) as u32;
    let mn = dx.min(dy);
    let mx = dx.max(dy);
    mn * 14 + (mx - mn) * 10
}

fn mark_rect_blocked(grid: &mut [bool], cols: usize, rows: usize, rect: Rect) {
    let x0 = ((rect.min_x / GRID_MM).floor() as isize).clamp(0, (cols - 1) as isize) as usize;
    let x1 = ((rect.max_x / GRID_MM).ceil() as isize).clamp(0, (cols - 1) as isize) as usize;
    let y0 = ((rect.min_y / GRID_MM).floor() as isize).clamp(0, (rows - 1) as isize) as usize;
    let y1 = ((rect.max_y / GRID_MM).ceil() as isize).clamp(0, (rows - 1) as isize) as usize;
    for y in y0..=y1 {
        for x in x0..=x1 {
            let p = Point::new(x as f64 * GRID_MM, y as f64 * GRID_MM);
            if rect.contains(p) {
                grid[y * cols + x] = true;
            }
        }
    }
}

fn mark_circle_blocked(grid: &mut [bool], cols: usize, rows: usize, cx: f64, cy: f64, rad: f64) {
    let x0 = (((cx - rad) / GRID_MM).floor() as isize).clamp(0, (cols - 1) as isize) as usize;
    let x1 = (((cx + rad) / GRID_MM).ceil() as isize).clamp(0, (cols - 1) as isize) as usize;
    let y0 = (((cy - rad) / GRID_MM).floor() as isize).clamp(0, (rows - 1) as isize) as usize;
    let y1 = (((cy + rad) / GRID_MM).ceil() as isize).clamp(0, (rows - 1) as isize) as usize;
    let r2 = rad * rad;
    for y in y0..=y1 {
        let dy = y as f64 * GRID_MM - cy;
        for x in x0..=x1 {
            let dx = x as f64 * GRID_MM - cx;
            if dx * dx + dy * dy <= r2 {
                grid[y * cols + x] = true;
            }
        }
    }
}

fn mark_seg_blocked(grid: &mut [bool], cols: usize, rows: usize, tr: &TraceSegment, rad: f64) {
    let a = Point::new(tr.x0, tr.y0);
    let b = Point::new(tr.x1, tr.y1);
    let x0 = (((tr.x0.min(tr.x1) - rad) / GRID_MM).floor() as isize).clamp(0, (cols - 1) as isize) as usize;
    let x1 = (((tr.x0.max(tr.x1) + rad) / GRID_MM).ceil() as isize).clamp(0, (cols - 1) as isize) as usize;
    let y0 = (((tr.y0.min(tr.y1) - rad) / GRID_MM).floor() as isize).clamp(0, (rows - 1) as isize) as usize;
    let y1 = (((tr.y0.max(tr.y1) + rad) / GRID_MM).ceil() as isize).clamp(0, (rows - 1) as isize) as usize;
    for y in y0..=y1 {
        let wy = y as f64 * GRID_MM;
        for x in x0..=x1 {
            let wx = x as f64 * GRID_MM;
            if point_to_segment_dist(Point::new(wx, wy), a, b) <= rad {
                grid[y * cols + x] = true;
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn unblock_pad_entry(
    blocked: &mut [bool],
    stackup: &[CopperLayer],
    cols: usize,
    rows: usize,
    pad: &PadWorld,
    all_pads: &[PadWorld],
    net_idx: usize,
    min_foreign_dist: f64,
) {
    let plane_size = cols * rows;
    let rect = pad.rect().expand(0.12);
    let x0 = ((rect.min_x / GRID_MM).floor() as isize).clamp(1, (cols - 2) as isize) as usize;
    let x1 = ((rect.max_x / GRID_MM).ceil() as isize).clamp(1, (cols - 2) as isize) as usize;
    let y0 = ((rect.min_y / GRID_MM).floor() as isize).clamp(1, (rows - 2) as isize) as usize;
    let y1 = ((rect.max_y / GRID_MM).ceil() as isize).clamp(1, (rows - 2) as isize) as usize;

    for (l_idx, &layer) in stackup.iter().enumerate() {
        if !pad.on_layer(layer) {
            continue;
        }
        for y in y0..=y1 {
            for x in x0..=x1 {
                let p = Point::new(x as f64 * GRID_MM, y as f64 * GRID_MM);
                let safe = all_pads.iter().all(|other| {
                    other.net_idx == Some(net_idx)
                        || !other.on_layer(layer)
                        || other.rect().dist_to_point(p) >= min_foreign_dist
                });
                if safe {
                    blocked[l_idx * plane_size + y * cols + x] = false;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::parse_kirch;
    use crate::pcb::auto_place_pcb;

    #[test]
    fn test_autorouter_100pct_completion_2layer_and_4layer() {
        let dsl = r#"
            board "LDO Route Test" {
                size: 48mm x 30mm
                layers: 2
                rules { trace: 0.25mm; power_trace: 0.50mm; clearance: 0.20mm }
            }
            parts {
                J1: usb_c_power @ (6mm, 15mm, 0deg)
                F1: fuse_0805 = 500mA
                D1: schottky_sod123 = 1N5819
                C1: cap_0805 = 10uF
                U1: ldo_sot223 = AMS1117-3.3
                C2: cap_0805 = 22uF
                R1: res_0603 = 1k
                LED1: led_0603 = green
                J2: header_1x4 @ (43mm, 15mm, 0deg)
            }
            nets {
                VRAW { J1.VBUS, F1.1 } @power(width=0.50mm)
                VB   { F1.2, D1.A }    @power(width=0.50mm)
                VIN  { D1.K, C1.1, U1.IN } @power(width=0.50mm)
                V3V3 { U1.OUT, C2.1, R1.1, J2.1, J2.2 } @power(width=0.50mm)
                LEDA { R1.2, LED1.A }
                GND  { J1.GND, C1.2, U1.GND, C2.2, LED1.K, J2.3, J2.4 } @pour
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let mut board = auto_place_pcb(&c, 0);
        route_pcb(&c, &mut board, 6);
        assert_eq!(board.airwires.len(), 0, "expected 100% routing on 2L board");
        assert!(!board.traces.is_empty());

        // Also test 4-layer stackup
        let mut c4 = c.clone();
        c4.board.layers = 4;
        let mut b4 = auto_place_pcb(&c4, 0);
        route_pcb(&c4, &mut b4, 6);
        assert_eq!(b4.airwires.len(), 0, "expected 100% routing on 4L board");
    }
}
