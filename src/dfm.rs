//! DFM Manufacturing Complexity & BOM Assembly Cost Estimator (`kirch bom`).
//! Deterministic IPC-6012 / JLCPCB process tier detection, consolidated BOM grouping,
//! drill tool counting, solder-joint telemetry, and multi-quantity cost quotes (qty 5/10/100/1000).

use std::fmt::Write as FmtWrite;

use crate::circuit::Circuit;
use crate::json::Json;
use crate::library::{PadShape, PartKind};
use crate::pcb::PcbBoard;

#[derive(Debug, Clone)]
pub struct BomLineItem {
    pub item_no: usize,
    pub part_type: String,
    pub value: String,
    pub footprint: String,
    pub mount_type: String,
    pub designators: Vec<String>,
    pub qty_per_board: usize,
    pub total_qty: usize,
    pub unit_cost_usd: f64,
    pub extended_cost_usd: f64,
}

#[derive(Debug, Clone)]
pub struct QtyQuote {
    pub qty: usize,
    pub pcb_fab_usd: f64,
    pub pcba_setup_usd: f64,
    pub pcba_joints_usd: f64,
    pub bom_parts_usd: f64,
    pub total_usd: f64,
    pub unit_total_usd: f64,
}

#[derive(Debug, Clone)]
pub struct PhysicalMassReport {
    pub fr4_mass_g: f64,
    pub copper_mass_g: f64,
    pub components_mass_g: f64,
    pub total_mass_g: f64,
    pub cog_x_mm: f64,
    pub cog_y_mm: f64,
}

#[derive(Debug, Clone)]
pub struct IctCoverageReport {
    pub total_nets: usize,
    pub covered_nets: usize,
    pub testpoint_count: usize,
    pub tht_accessible_nets: usize,
    pub test_coverage_pct: f64,
    pub uncovered_nets: Vec<String>,
}

#[derive(Debug, Clone)]
pub struct StencilAuditReport {
    pub stencil_thickness_mm: f64,
    pub paste_shrink_pct: f64,
    pub smd_aperture_count: usize,
    pub min_area_ratio: f64,
    pub worst_pad_ref: String,
    pub below_ipc7525_count: usize,
}

/// Top vs Bottom copper area balance audit (`DFM-CU` — bow & twist warpage prevention).
#[derive(Debug, Clone)]
pub struct CopperBalanceAudit {
    pub top_copper_pct: f64,
    pub bottom_copper_pct: f64,
    pub imbalance_pct: f64,
    pub exceeds_limit: bool,
}

/// Onderdonk copper trace fusing & short-circuit `I²t` withstand entry (`DFM-FUSE`).
#[derive(Debug, Clone)]
pub struct TraceFusingEntry {
    pub net_name: String,
    pub min_width_mm: f64,
    pub area_cmil: f64,
    pub i2t_melt_a2s: f64,
    pub fuse_i_10ms_a: f64,
    pub fuse_i_100ms_a: f64,
}

#[derive(Debug, Clone)]
pub struct DfmSummary {
    pub board_area_cm2: f64,
    pub layers: u8,
    pub min_trace_mm: f64,
    pub min_clearance_mm: f64,
    pub min_via_drill_mm: f64,
    pub process_tier: String,
    pub ipc_class: String,
    pub total_parts: usize,
    pub unique_bom_lines: usize,
    pub smd_parts: usize,
    pub tht_parts: usize,
    pub total_solder_joints: usize,
    pub total_drills: usize,
    pub unique_drill_tools: usize,
    pub physical: PhysicalMassReport,
    pub ict: IctCoverageReport,
    pub stencil: StencilAuditReport,
    pub copper_balance: Option<CopperBalanceAudit>,
    pub min_annular_ring_mm: Option<f64>,
    pub min_mask_dam_mm: Option<f64>,
    pub dead_copper_islands_removed: usize,
    pub fusing: Vec<TraceFusingEntry>,
    pub bom: Vec<BomLineItem>,
    pub requested_quote: QtyQuote,
    pub price_breaks: Vec<QtyQuote>,
}

/// Onderdonk (1944) copper trace fusing integral `I²t_melt` (`A²s`) at ambient temperature `ambient_c` (°C).
pub fn onderdonk_i2t_melt(width_mm: f64, thickness_mm: f64, ambient_c: f64) -> f64 {
    let w_mil = width_mm.max(0.02) / 0.0254;
    let t_mil = thickness_mm.max(0.008) / 0.0254;
    let area_cmil = (4.0 / std::f64::consts::PI) * w_mil * t_mil;
    let ta = ambient_c.clamp(-55.0, 200.0);
    let log_term = (((1083.0 - ta) / (234.0 + ta)) + 1.0).log10() / 33.0;
    area_cmil * area_cmil * log_term
}

/// Onderdonk copper trace fusing current (`A`) for a short-circuit pulse of `duration_s` seconds.
pub fn onderdonk_fusing_current_a(width_mm: f64, thickness_mm: f64, duration_s: f64, ambient_c: f64) -> f64 {
    (onderdonk_i2t_melt(width_mm, thickness_mm, ambient_c) / duration_s.max(1e-6)).sqrt()
}

/// Compute Onderdonk trace fusing entries for all non-ground power and source-connected nets.
#[inline(never)]
pub fn compute_trace_fusing(circuit: &Circuit, board: Option<&PcbBoard>) -> Vec<TraceFusingEntry> {
    let t_mm = circuit.board.copper_thickness_mm();
    let mut out = Vec::new();
    for (ni, net) in circuit.nets.iter().enumerate() {
        if net.is_ground {
            continue;
        }
        let is_pwr = matches!(net.class, crate::circuit::NetClass::Power { .. })
            || circuit.sim.sources.iter().any(|s| s.pos_net.eq_ignore_ascii_case(&net.name));
        if !is_pwr {
            continue;
        }
        let min_w = board
            .and_then(|b| {
                b.traces
                    .iter()
                    .filter(|tr| tr.net_idx == ni)
                    .map(|tr| tr.width)
                    .reduce(f64::min)
            })
            .unwrap_or_else(|| net.trace_width(&circuit.board.rules));
        let area_cmil = (4.0 / std::f64::consts::PI) * (min_w / 0.0254) * (t_mm / 0.0254);
        let i2t = onderdonk_i2t_melt(min_w, t_mm, 25.0);
        out.push(TraceFusingEntry {
            net_name: net.name.clone(),
            min_width_mm: min_w,
            area_cmil,
            i2t_melt_a2s: i2t,
            fuse_i_10ms_a: (i2t / 0.01).sqrt(),
            fuse_i_100ms_a: (i2t / 0.10).sqrt(),
        });
    }
    out
}

fn component_mass_g(kind: PartKind, body_w: f64, body_h: f64, pin_count: usize, footprint: &str) -> f64 {
    let fp = footprint.to_ascii_lowercase();
    match kind {
        PartKind::Resistor | PartKind::Capacitor | PartKind::Fuse => {
            if fp.contains("cp_") || fp.contains("radial") {
                0.35
            } else if fp.contains("1206") {
                0.025
            } else if fp.contains("0805") {
                0.010
            } else if fp.contains("0402") {
                0.002
            } else {
                0.004
            }
        }
        PartKind::Inductor => {
            if fp.contains("1210") {
                0.12
            } else if fp.contains("0603") {
                0.006
            } else {
                0.020
            }
        }
        PartKind::Diode | PartKind::Schottky | PartKind::Zener | PartKind::Led => 0.015,
        PartKind::Npn | PartKind::Pnp | PartKind::Nmos | PartKind::Pmos => {
            if fp.contains("to-252") { 0.32 } else { 0.012 }
        }
        PartKind::OpAmp | PartKind::Timer555 | PartKind::VSwitch => 0.08,
        PartKind::Ldo => {
            if fp.contains("sot-223") { 0.12 } else { 0.018 }
        }
        PartKind::Crystal => 0.025,
        PartKind::Switch => 0.18,
        PartKind::Sensor => 0.05,
        PartKind::Mcu => (body_w * body_h * 0.006).clamp(0.15, 2.8),
        PartKind::TestPoint => 0.0,
        PartKind::Connector => {
            if fp.contains("usb_c") {
                0.85
            } else if fp.contains("jack") {
                1.40
            } else {
                0.08 * (pin_count.max(1) as f64)
            }
        }
    }
}

fn compute_physical_mass(circuit: &Circuit, board: Option<&PcbBoard>) -> PhysicalMassReport {
    const FR4_DENSITY_G_CM3: f64 = 1.85;
    const CU_DENSITY_G_CM3: f64 = 8.96;

    let w = circuit.board.width_mm;
    let h = circuit.board.height_mm;
    let area_mm2 = w * h;
    let fr4_vol_cm3 = (area_mm2 * circuit.board.thickness_mm) / 1000.0;
    let fr4_mass_g = fr4_vol_cm3 * FR4_DENSITY_G_CM3;

    // Effective copper thickness across outer + inner layers (weighted by typical pour fill factor)
    let outer_cu_mm = circuit.board.copper_thickness_mm();
    let eff_cu_mm = if circuit.board.layers >= 4 {
        2.0 * outer_cu_mm * 0.65 + 2.0 * 0.0175 * 0.85
    } else {
        2.0 * outer_cu_mm * 0.65
    };
    let copper_mass_g = ((area_mm2 * eff_cu_mm) / 1000.0) * CU_DENSITY_G_CM3;

    let bare_mass = fr4_mass_g + copper_mass_g;
    let mut sum_mx = bare_mass * (w * 0.5);
    let mut sum_my = bare_mass * (h * 0.5);
    let mut components_mass_g = 0.0;

    for (p_idx, part) in circuit.parts.iter().enumerate() {
        let m = component_mass_g(
            part.spec.kind,
            part.spec.body_w,
            part.spec.body_h,
            part.spec.pins.len(),
            &part.spec.footprint_name,
        );
        let (px, py) = if let Some(b) = board
            && let Some(pl) = b.placements.iter().find(|pl| pl.part_idx == p_idx)
        {
            (pl.x, pl.y)
        } else if let Some((fx, fy, _)) = part.fixed_placement {
            (fx, fy)
        } else {
            (w * 0.5, h * 0.5)
        };
        components_mass_g += m;
        sum_mx += m * px;
        sum_my += m * py;
    }

    let total_mass_g = bare_mass + components_mass_g;
    let (cog_x_mm, cog_y_mm) = if total_mass_g > 1e-9 {
        (sum_mx / total_mass_g, sum_my / total_mass_g)
    } else {
        (w * 0.5, h * 0.5)
    };

    PhysicalMassReport {
        fr4_mass_g,
        copper_mass_g,
        components_mass_g,
        total_mass_g,
        cog_x_mm,
        cog_y_mm,
    }
}

fn base_unit_cost_usd(kind: PartKind, footprint: &str) -> f64 {
    let fp = footprint.to_ascii_lowercase();
    match kind {
        PartKind::Resistor | PartKind::Capacitor | PartKind::Fuse => {
            if fp.contains("1206") || fp.contains("cp_") || fp.contains("radial") {
                0.04
            } else {
                0.012
            }
        }
        PartKind::Inductor => {
            if fp.contains("1210") { 0.14 } else { 0.08 }
        }
        PartKind::Diode | PartKind::Schottky | PartKind::Zener | PartKind::Led => 0.04,
        PartKind::Npn | PartKind::Pnp | PartKind::Nmos | PartKind::Pmos => {
            if fp.contains("to-252") { 0.25 } else { 0.06 }
        }
        PartKind::OpAmp | PartKind::Timer555 | PartKind::VSwitch => 0.45,
        PartKind::Ldo => 0.22,
        PartKind::Crystal => 0.18,
        PartKind::Switch => 0.12,
        PartKind::Sensor => 1.85,
        PartKind::Mcu => 2.40,
        PartKind::TestPoint => 0.0,
        PartKind::Connector => {
            if fp.contains("usb_c") { 0.55 } else { 0.30 }
        }
    }
}

fn volume_discount(qty: usize) -> f64 {
    if qty >= 1000 {
        0.48
    } else if qty >= 100 {
        0.65
    } else if qty >= 10 {
        0.85
    } else {
        1.0
    }
}

struct QuoteParams {
    area_cm2: f64,
    layers: u8,
    is_advanced: bool,
    unique_lines: usize,
    smd_joints: usize,
    tht_joints: usize,
    base_bom_per_board: f64,
}

fn compute_quote(qty: usize, p: &QuoteParams) -> QtyQuote {
    let q = qty.max(1);
    let qf = q as f64;
    let disc = volume_discount(q);

    // Bare PCB fabrication cost (JLCPCB-style transparent formula)
    let fab_setup = if p.layers >= 4 { 7.0 } else { 2.0 } + if p.is_advanced { 12.0 } else { 0.0 };
    let rate_per_cm2 = if p.layers >= 4 { 0.032 } else { 0.014 };
    let pcb_fab_usd = fab_setup + p.area_cm2 * rate_per_cm2 * qf * disc;

    // SMT/THT PCBA setup (stencil + reel loading + optional wave/hand THT setup)
    let extra_reels = p.unique_lines.saturating_sub(3) as f64;
    let tht_setup = if p.tht_joints > 0 { 3.50 } else { 0.0 };
    let pcba_setup_usd = 8.0 + extra_reels * 1.50 + tht_setup;

    // Per-joint placement & soldering cost
    let pcba_joints_usd = ((p.smd_joints as f64) * 0.0017 + (p.tht_joints as f64) * 0.015) * qf * disc;

    // Consolidated BOM component cost
    let bom_parts_usd = p.base_bom_per_board * qf * disc;

    let total_usd = pcb_fab_usd + pcba_setup_usd + pcba_joints_usd + bom_parts_usd;
    let unit_total_usd = total_usd / qf;

    QtyQuote {
        qty: q,
        pcb_fab_usd,
        pcba_setup_usd,
        pcba_joints_usd,
        bom_parts_usd,
        total_usd,
        unit_total_usd,
    }
}

/// Analyze DFM manufacturing complexity, consolidated BOM, and multi-quantity cost breakdown.
pub fn analyze_dfm(circuit: &Circuit, board: Option<&PcbBoard>, qty: usize) -> DfmSummary {
    let req_qty = qty.max(1);
    let area_cm2 = (circuit.board.width_mm * circuit.board.height_mm) / 100.0;
    let layers = circuit.board.layers;

    let mut min_trace_mm = circuit
        .board
        .rules
        .trace_mm
        .min(circuit.board.rules.diff_width_mm);
    if let Some(b) = board {
        for tr in &b.traces {
            min_trace_mm = min_trace_mm.min(tr.width);
        }
    }
    let min_clearance_mm = circuit.board.rules.clearance_mm;
    let mut min_via_drill_mm = circuit.board.rules.via_drill_mm;

    let mut smd_parts = 0usize;
    let mut tht_parts = 0usize;
    let mut smd_joints = 0usize;
    let mut tht_joints = 0usize;
    let mut total_drills = 0usize;
    let mut drill_tools_50um: Vec<i64> = Vec::new();
    let mut has_fine_pitch_pkg = false;

    // Group BOM lines by (part_type, value_str, footprint_name)
    type BomKey = (String, String, String);
    type BomGroup = (BomKey, (PartKind, bool, Vec<String>));
    let mut groups: Vec<BomGroup> = Vec::new();

    for p in &circuit.parts {
        let is_tht = p.spec.pins.iter().any(|pin| pin.drill.is_some());
        if is_tht {
            tht_parts += 1;
        } else {
            smd_parts += 1;
        }
        let fp_low = p.spec.footprint_name.to_ascii_lowercase();
        if fp_low.contains("bga") || fp_low.contains("qfn") || fp_low.contains("0402") {
            has_fine_pitch_pkg = true;
        }
        for pin in &p.spec.pins {
            if let Some(d) = pin.drill {
                tht_joints += 1;
                total_drills += 1;
                let k = (d * 20.0).round() as i64;
                if !drill_tools_50um.contains(&k) {
                    drill_tools_50um.push(k);
                }
            } else {
                smd_joints += 1;
            }
        }
        let key = (
            p.spec.type_name.clone(),
            p.value_str.clone(),
            p.spec.footprint_name.clone(),
        );
        if let Some((_, val)) = groups.iter_mut().find(|(k, _)| *k == key) {
            val.2.push(p.designator.clone());
        } else {
            groups.push((key, (p.spec.kind, is_tht, vec![p.designator.clone()])));
        }
    }
    crate::math::compact_sort_by(&mut groups, |a, b| a.0.cmp(&b.0));

    if let Some(b) = board {
        for v in &b.vias {
            total_drills += 1;
            min_via_drill_mm = min_via_drill_mm.min(v.drill);
            let k = (v.drill * 20.0).round() as i64;
            if !drill_tools_50um.contains(&k) {
                drill_tools_50um.push(k);
            }
        }
    }

    let is_advanced = layers >= 4
        || min_trace_mm < 0.15
        || min_clearance_mm < 0.15
        || min_via_drill_mm < 0.25
        || has_fine_pitch_pkg;

    let (process_tier, ipc_class) = if is_advanced {
        (
            "JLCPCB Advanced / Fine-Pitch (IPC-6012 Class 3)".to_string(),
            "Class 3".to_string(),
        )
    } else {
        (
            "JLCPCB Standard (IPC-6012 Class 2)".to_string(),
            "Class 2".to_string(),
        )
    };

    let disc_req = volume_discount(req_qty);
    let mut base_bom_per_board = 0.0_f64;
    let mut bom = Vec::with_capacity(groups.len());
    for (idx, ((ty, val, fp), (kind, is_tht, mut des_list))) in groups.into_iter().enumerate() {
        crate::math::compact_sort(&mut des_list);
        let q_per = des_list.len();
        let base_u = base_unit_cost_usd(kind, &fp);
        base_bom_per_board += base_u * (q_per as f64);
        let unit_cost_usd = base_u * disc_req;
        let total_qty = q_per * req_qty;
        bom.push(BomLineItem {
            item_no: idx + 1,
            part_type: ty,
            value: val,
            footprint: fp,
            mount_type: if is_tht { "THT" } else { "SMD" }.to_string(),
            designators: des_list,
            qty_per_board: q_per,
            total_qty,
            unit_cost_usd,
            extended_cost_usd: unit_cost_usd * (total_qty as f64),
        });
    }

    let unique_bom_lines = bom.len();
    let qp = QuoteParams {
        area_cm2,
        layers,
        is_advanced,
        unique_lines: unique_bom_lines,
        smd_joints,
        tht_joints,
        base_bom_per_board,
    };
    let requested_quote = compute_quote(req_qty, &qp);
    let price_breaks = [5usize, 10, 100, 1000]
        .iter()
        .map(|&q| compute_quote(q, &qp))
        .collect();

    let physical = compute_physical_mass(circuit, board);
    let ict = compute_ict_coverage(circuit);
    let stencil = compute_stencil_audit(circuit);

    let (min_annular_ring_mm, min_mask_dam_mm) = if let Some(b) = board {
        let mut min_ar = f64::INFINITY;
        for v in &b.vias {
            min_ar = min_ar.min((v.size - v.drill) * 0.5);
        }
        for p in &b.pads {
            if let Some(d) = p.drill {
                min_ar = min_ar.min((p.w.min(p.h) - d) * 0.5);
            }
        }
        let mut min_dam = f64::INFINITY;
        for i in 0..b.pads.len() {
            let pa = &b.pads[i];
            if pa.is_through_hole() {
                continue;
            }
            let ra = pa.rect();
            for pb in b.pads.iter().skip(i + 1) {
                if pb.is_through_hole() || pa.on_bottom != pb.on_bottom {
                    continue;
                }
                if pa.net_idx.is_some() && pa.net_idx == pb.net_idx {
                    continue;
                }
                let gap = ra.dist_to_rect(pb.rect());
                if gap < 0.50 {
                    min_dam = min_dam.min(gap - 0.10);
                }
            }
        }
        (
            min_ar.is_finite().then_some(min_ar),
            min_dam.is_finite().then_some(min_dam),
        )
    } else {
        (None, None)
    };

    DfmSummary {
        board_area_cm2: area_cm2,
        layers,
        min_trace_mm,
        min_clearance_mm,
        min_via_drill_mm,
        process_tier,
        ipc_class,
        total_parts: circuit.parts.len(),
        unique_bom_lines,
        smd_parts,
        tht_parts,
        total_solder_joints: smd_joints + tht_joints,
        total_drills,
        unique_drill_tools: drill_tools_50um.len(),
        physical,
        ict,
        stencil,
        copper_balance: board.map(compute_copper_balance),
        min_annular_ring_mm,
        min_mask_dam_mm,
        dead_copper_islands_removed: board
            .map(|b| b.pours.iter().map(|p| p.dead_islands_removed).sum())
            .unwrap_or(0),
        fusing: compute_trace_fusing(circuit, board),
        bom,
        requested_quote,
        price_breaks,
    }
}

/// IPC-7525 laser-cut stencil Area Ratio: `AR = (L*W) / (2*t*(L+W))` (or `D / (4*t)` for circular apertures)
/// after applying `shrink_pct` linear aperture reduction (default 5%).
pub fn ipc7525_area_ratio(w_mm: f64, h_mm: f64, is_circle: bool, stencil_t_mm: f64, shrink_pct: f64) -> f64 {
    let t = stencil_t_mm.max(0.05);
    let scale = (1.0 - shrink_pct * 0.01).clamp(0.5, 1.0);
    let l = (w_mm * scale).max(0.01);
    let w = (h_mm * scale).max(0.01);
    if is_circle {
        l.max(w) / (4.0 * t)
    } else {
        (l * w) / (2.0 * t * (l + w))
    }
}

/// Rasterized deduplicated copper coverage audit on `F.Cu` vs `B.Cu` (0.5 mm grid) for warpage (`DFM-CU`).
#[inline(never)]
pub fn compute_copper_balance(board: &PcbBoard) -> CopperBalanceAudit {
    use crate::pcb::CopperLayer;
    let res = 0.5_f64;
    let cols = ((board.width_mm / res).ceil() as usize).clamp(8, 240);
    let rows = ((board.height_mm / res).ceil() as usize).clamp(8, 240);
    let dx = board.width_mm / (cols as f64);
    let dy = board.height_mm / (rows as f64);
    let mut top = vec![false; rows * cols];
    let mut bot = vec![false; rows * cols];

    let mark_rect = |grid: &mut [bool], min_x: f64, min_y: f64, max_x: f64, max_y: f64| {
        let c0 = (min_x / dx).floor().clamp(0.0, (cols - 1) as f64) as usize;
        let c1 = (max_x / dx).floor().clamp(0.0, (cols - 1) as f64) as usize;
        let r0 = (min_y / dy).floor().clamp(0.0, (rows - 1) as f64) as usize;
        let r1 = (max_y / dy).floor().clamp(0.0, (rows - 1) as f64) as usize;
        for r in r0..=r1 {
            for c in c0..=c1 {
                grid[r * cols + c] = true;
            }
        }
    };

    for pour in &board.pours {
        let target = match pour.layer {
            CopperLayer::FCu => &mut top,
            CopperLayer::BCu => &mut bot,
            _ => continue,
        };
        for r in 0..rows {
            let py = (r as f64 + 0.5) * dy;
            let pr = ((py / pour.resolution_mm).floor() as usize).min(pour.rows.saturating_sub(1));
            for c in 0..cols {
                let px = (c as f64 + 0.5) * dx;
                let pc = ((px / pour.resolution_mm).floor() as usize).min(pour.cols.saturating_sub(1));
                if pour.cells.get(pr * pour.cols + pc).copied().unwrap_or(false) {
                    target[r * cols + c] = true;
                }
            }
        }
    }

    for tr in &board.traces {
        let target = match tr.layer {
            CopperLayer::FCu => &mut top,
            CopperLayer::BCu => &mut bot,
            _ => continue,
        };
        let hw = tr.width * 0.5;
        let steps = ((tr.length() / (res * 0.6)).ceil() as usize).max(1);
        for s in 0..=steps {
            let t = (s as f64) / (steps as f64);
            let x = tr.x0 + (tr.x1 - tr.x0) * t;
            let y = tr.y0 + (tr.y1 - tr.y0) * t;
            mark_rect(target, x - hw, y - hw, x + hw, y + hw);
        }
    }

    for pad in &board.pads {
        let r = pad.rect();
        if pad.is_through_hole() || !pad.on_bottom {
            mark_rect(&mut top, r.min_x, r.min_y, r.max_x, r.max_y);
        }
        if pad.is_through_hole() || pad.on_bottom {
            mark_rect(&mut bot, r.min_x, r.min_y, r.max_x, r.max_y);
        }
    }
    for v in &board.vias {
        let hr = v.size * 0.5;
        mark_rect(&mut top, v.x - hr, v.y - hr, v.x + hr, v.y + hr);
        mark_rect(&mut bot, v.x - hr, v.y - hr, v.x + hr, v.y + hr);
    }

    let total = (rows * cols) as f64;
    let top_pct = (top.iter().filter(|&&b| b).count() as f64 / total) * 100.0;
    let bot_pct = (bot.iter().filter(|&&b| b).count() as f64 / total) * 100.0;
    let imb = (top_pct - bot_pct).abs();
    CopperBalanceAudit {
        top_copper_pct: top_pct,
        bottom_copper_pct: bot_pct,
        imbalance_pct: imb,
        exceeds_limit: imb > 20.0,
    }
}

/// Audit all SMD solder-paste stencil apertures against IPC-7525 (`AR >= 0.66` at `0.12 mm` stencil & 5% shrink).
pub fn compute_stencil_audit(circuit: &Circuit) -> StencilAuditReport {
    const STENCIL_T_MM: f64 = 0.12;
    const SHRINK_PCT: f64 = 5.0;
    let mut count = 0usize;
    let mut below = 0usize;
    let mut min_ar = f64::INFINITY;
    let mut worst_ref = String::new();

    for part in &circuit.parts {
        if part.spec.kind == PartKind::TestPoint {
            continue;
        }
        for pin in &part.spec.pins {
            if pin.drill.is_some() {
                continue;
            }
            let is_circ = matches!(pin.pad_shape, PadShape::Circle);
            let ar = ipc7525_area_ratio(pin.pad_w, pin.pad_h, is_circ, STENCIL_T_MM, SHRINK_PCT);
            count += 1;
            if ar < 0.66 {
                below += 1;
            }
            if ar < min_ar {
                min_ar = ar;
                worst_ref = format!("{}.{}", part.designator, pin.name);
            }
        }
    }

    StencilAuditReport {
        stencil_thickness_mm: STENCIL_T_MM,
        paste_shrink_pct: SHRINK_PCT,
        smd_aperture_count: count,
        min_area_ratio: if min_ar.is_finite() { min_ar } else { 1.0 },
        worst_pad_ref: worst_ref,
        below_ipc7525_count: below,
    }
}

fn compute_ict_coverage(circuit: &Circuit) -> IctCoverageReport {
    let testpoint_count = circuit
        .parts
        .iter()
        .filter(|p| {
            p.spec.kind == PartKind::TestPoint
                || p.spec.type_name.to_ascii_lowercase().starts_with("tp_")
                || p.spec.footprint_name.to_ascii_lowercase().contains("testpoint")
        })
        .count();

    let mut total_nets = 0usize;
    let mut covered_nets = 0usize;
    let mut tht_accessible_nets = 0usize;
    let mut uncovered_nets = Vec::new();

    for net in &circuit.nets {
        if net.pins.is_empty() {
            continue;
        }
        total_nets += 1;
        let mut has_tp = false;
        let mut has_tht = false;
        for pr in &net.pins {
            if let Some(part) = circuit.parts.get(pr.part_idx) {
                if part.spec.kind == PartKind::TestPoint
                    || part.spec.type_name.to_ascii_lowercase().starts_with("tp_")
                    || part.spec.footprint_name.to_ascii_lowercase().contains("testpoint")
                {
                    has_tp = true;
                }
                if let Some(pin) = part.spec.pins.get(pr.pin_idx)
                    && pin.drill.is_some()
                {
                    has_tht = true;
                }
            }
        }
        if has_tht {
            tht_accessible_nets += 1;
        }
        if has_tp || has_tht {
            covered_nets += 1;
        } else {
            uncovered_nets.push(net.name.clone());
        }
    }

    let test_coverage_pct = if total_nets == 0 {
        100.0
    } else {
        (covered_nets as f64 / total_nets as f64) * 100.0
    };

    IctCoverageReport {
        total_nets,
        covered_nets,
        testpoint_count,
        tht_accessible_nets,
        test_coverage_pct,
        uncovered_nets,
    }
}

fn quote_to_json(q: &QtyQuote) -> Json {
    let r2 = |v: f64| (v * 100.0).round() / 100.0;
    Json::obj(vec![
        ("qty", Json::Number(q.qty as f64)),
        ("pcb_fab_usd", Json::Number(r2(q.pcb_fab_usd))),
        ("pcba_setup_usd", Json::Number(r2(q.pcba_setup_usd))),
        ("pcba_joints_usd", Json::Number(r2(q.pcba_joints_usd))),
        ("bom_parts_usd", Json::Number(r2(q.bom_parts_usd))),
        ("total_usd", Json::Number(r2(q.total_usd))),
        ("unit_total_usd", Json::Number(r2(q.unit_total_usd))),
    ])
}

/// Serialize `DfmSummary` to structured JSON.
pub fn dfm_to_json(dfm: &DfmSummary) -> Json {
    let r2 = |v: f64| (v * 100.0).round() / 100.0;
    let r3 = |v: f64| (v * 1000.0).round() / 1000.0;

    let bom_j: Vec<Json> = dfm
        .bom
        .iter()
        .map(|b| {
            Json::obj(vec![
                ("item", Json::Number(b.item_no as f64)),
                ("type", Json::str_val(&b.part_type)),
                ("value", Json::str_val(&b.value)),
                ("footprint", Json::str_val(&b.footprint)),
                ("mount", Json::str_val(&b.mount_type)),
                ("designators", Json::Array(b.designators.iter().map(Json::str_val).collect())),
                ("qty_per_board", Json::Number(b.qty_per_board as f64)),
                ("total_qty", Json::Number(b.total_qty as f64)),
                ("unit_cost_usd", Json::Number(r3(b.unit_cost_usd))),
                ("extended_cost_usd", Json::Number(r2(b.extended_cost_usd))),
            ])
        })
        .collect();

    Json::obj(vec![
        ("board_area_cm2", Json::Number(r2(dfm.board_area_cm2))),
        ("layers", Json::Number(dfm.layers as f64)),
        ("min_trace_mm", Json::Number(r3(dfm.min_trace_mm))),
        ("min_clearance_mm", Json::Number(r3(dfm.min_clearance_mm))),
        ("min_via_drill_mm", Json::Number(r3(dfm.min_via_drill_mm))),
        (
            "min_annular_ring_mm",
            dfm.min_annular_ring_mm
                .map(|v| Json::Number(r3(v)))
                .unwrap_or(Json::Null),
        ),
        (
            "min_mask_dam_mm",
            dfm.min_mask_dam_mm
                .map(|v| Json::Number(r3(v)))
                .unwrap_or(Json::Null),
        ),
        (
            "dead_copper_islands_removed",
            Json::Number(dfm.dead_copper_islands_removed as f64),
        ),
        ("process_tier", Json::str_val(&dfm.process_tier)),
        ("ipc_class", Json::str_val(&dfm.ipc_class)),
        ("total_parts", Json::Number(dfm.total_parts as f64)),
        ("unique_bom_lines", Json::Number(dfm.unique_bom_lines as f64)),
        ("smd_parts", Json::Number(dfm.smd_parts as f64)),
        ("tht_parts", Json::Number(dfm.tht_parts as f64)),
        ("total_solder_joints", Json::Number(dfm.total_solder_joints as f64)),
        ("total_drills", Json::Number(dfm.total_drills as f64)),
        ("unique_drill_tools", Json::Number(dfm.unique_drill_tools as f64)),
        (
            "physical",
            Json::obj(vec![
                ("fr4_mass_g", Json::Number(r3(dfm.physical.fr4_mass_g))),
                ("copper_mass_g", Json::Number(r3(dfm.physical.copper_mass_g))),
                ("components_mass_g", Json::Number(r3(dfm.physical.components_mass_g))),
                ("total_mass_g", Json::Number(r3(dfm.physical.total_mass_g))),
                ("cog_x_mm", Json::Number(r2(dfm.physical.cog_x_mm))),
                ("cog_y_mm", Json::Number(r2(dfm.physical.cog_y_mm))),
            ]),
        ),
        ("test_coverage_pct", Json::Number(r2(dfm.ict.test_coverage_pct))),
        (
            "ict",
            Json::obj(vec![
                ("total_nets", Json::Number(dfm.ict.total_nets as f64)),
                ("covered_nets", Json::Number(dfm.ict.covered_nets as f64)),
                ("testpoint_count", Json::Number(dfm.ict.testpoint_count as f64)),
                ("tht_accessible_nets", Json::Number(dfm.ict.tht_accessible_nets as f64)),
                ("test_coverage_pct", Json::Number(r2(dfm.ict.test_coverage_pct))),
                (
                    "uncovered_nets",
                    Json::Array(dfm.ict.uncovered_nets.iter().map(Json::str_val).collect()),
                ),
            ]),
        ),
        (
            "stencil",
            Json::obj(vec![
                ("thickness_mm", Json::Number(dfm.stencil.stencil_thickness_mm)),
                ("shrink_pct", Json::Number(dfm.stencil.paste_shrink_pct)),
                ("smd_apertures", Json::Number(dfm.stencil.smd_aperture_count as f64)),
                ("min_area_ratio", Json::Number(r3(dfm.stencil.min_area_ratio))),
                ("worst_pad", Json::str_val(&dfm.stencil.worst_pad_ref)),
                ("below_ipc7525_count", Json::Number(dfm.stencil.below_ipc7525_count as f64)),
            ]),
        ),
        (
            "copper_balance",
            dfm.copper_balance
                .as_ref()
                .map(|cb| {
                    Json::obj(vec![
                        ("top_copper_pct", Json::Number(r2(cb.top_copper_pct))),
                        ("bottom_copper_pct", Json::Number(r2(cb.bottom_copper_pct))),
                        ("imbalance_pct", Json::Number(r2(cb.imbalance_pct))),
                        ("exceeds_limit", Json::Bool(cb.exceeds_limit)),
                    ])
                })
                .unwrap_or(Json::Null),
        ),
        (
            "fusing",
            Json::Array(
                dfm.fusing
                    .iter()
                    .map(|f| {
                        Json::obj(vec![
                            ("net", Json::str_val(&f.net_name)),
                            ("min_width_mm", Json::Number(r3(f.min_width_mm))),
                            ("area_cmil", Json::Number(r2(f.area_cmil))),
                            ("i2t_melt_a2s", Json::Number(r3(f.i2t_melt_a2s))),
                            ("fuse_i_10ms_a", Json::Number(r2(f.fuse_i_10ms_a))),
                            ("fuse_i_100ms_a", Json::Number(r2(f.fuse_i_100ms_a))),
                        ])
                    })
                    .collect(),
            ),
        ),
        ("requested_quote", quote_to_json(&dfm.requested_quote)),
        ("price_breaks", Json::Array(dfm.price_breaks.iter().map(quote_to_json).collect())),
        ("bom", Json::Array(bom_j)),
    ])
}

/// Format a crisp terminal BOM & DFM manufacturing cost table.
pub fn format_bom_table(board_name: &str, dfm: &DfmSummary) -> String {
    let mut s = String::with_capacity(2048);
    let _ = writeln!(s, "=== kirch bom & DFM: {} (qty={}) ===", board_name, dfm.requested_quote.qty);
    let _ = writeln!(
        s,
        "DFM Tier: {} | Area: {:.2} cm^2 | {}L | Min trace/clr/drill: {:.2}/{:.2}/{:.2}mm",
        dfm.process_tier,
        dfm.board_area_cm2,
        dfm.layers,
        dfm.min_trace_mm,
        dfm.min_clearance_mm,
        dfm.min_via_drill_mm
    );
    let _ = writeln!(
        s,
        "Assembly: {} parts ({} SMD, {} THT) | {} unique reels | {} solder joints | {} drills ({} tool sizes)",
        dfm.total_parts,
        dfm.smd_parts,
        dfm.tht_parts,
        dfm.unique_bom_lines,
        dfm.total_solder_joints,
        dfm.total_drills,
        dfm.unique_drill_tools
    );
    let _ = writeln!(
        s,
        "Physical: total={:.2}g (FR4={:.2}g, Cu={:.2}g, Parts={:.2}g) | CoG=({:.2}, {:.2})mm",
        dfm.physical.total_mass_g,
        dfm.physical.fr4_mass_g,
        dfm.physical.copper_mass_g,
        dfm.physical.components_mass_g,
        dfm.physical.cog_x_mm,
        dfm.physical.cog_y_mm
    );
    let _ = writeln!(
        s,
        "ICT Test: {}/{} nets ({:.1}%) | TPs={} | Uncovered: {}",
        dfm.ict.covered_nets,
        dfm.ict.total_nets,
        dfm.ict.test_coverage_pct,
        dfm.ict.testpoint_count,
        if dfm.ict.uncovered_nets.is_empty() {
            "none".to_string()
        } else {
            dfm.ict.uncovered_nets.join(", ")
        }
    );
    let _ = writeln!(
        s,
        "{:<4} {:<16} {:<24} {:<5} {:>4} {:>6} {:>9}  DESIGNATORS",
        "#", "VALUE", "FOOTPRINT", "MNT", "PER", "TOTAL", "EXT(USD)"
    );
    for b in &dfm.bom {
        let fp_short: String = b.footprint.chars().take(24).collect();
        let val_short: String = b.value.chars().take(16).collect();
        let _ = writeln!(
            s,
            "{:<4} {:<16} {:<24} {:<5} {:>4} {:>6} {:>9.2}  {}",
            b.item_no,
            val_short,
            fp_short,
            b.mount_type,
            b.qty_per_board,
            b.total_qty,
            b.extended_cost_usd,
            b.designators.join(", ")
        );
    }
    let rq = &dfm.requested_quote;
    let _ = writeln!(
        s,
        "Quote (qty={}): PCB=${:.2} + Setup=${:.2} + Joints=${:.2} + BOM=${:.2} => Total=${:.2} (${:.2}/ea)",
        rq.qty, rq.pcb_fab_usd, rq.pcba_setup_usd, rq.pcba_joints_usd, rq.bom_parts_usd, rq.total_usd, rq.unit_total_usd
    );
    s
}
