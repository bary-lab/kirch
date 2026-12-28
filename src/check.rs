//! Hardware health evaluation engine: ERC, exact Euclidean DRC, SPICE power/thermal audit, and `--autofix` loop.

use std::collections::BTreeMap;

use crate::circuit::{Circuit, NetClass, SourceKind};
use crate::library::{PartKind, PinElecType};
use crate::math::{Point, Rect, point_to_segment_dist, segment_to_rect_dist, segment_to_segment_dist};
use crate::pcb::{CopperLayer, PcbBoard, auto_place_pcb};
use crate::pcb_render::{
    ThermalMapResult, count_floating_copper_islands, generate_copper_pours,
    place_silkscreen_labels, solve_board_thermal_map_with_traces,
};
use crate::router::route_pcb;
use crate::si::{
    IrDropReport, SignalIntegrityReport, TraceAmpacityReport, analyze_signal_integrity,
    copper_trace_resistance_ohm, ipc2221_ampacity_a, ipc2221_min_width_mm, ipc2221_temp_rise_c,
    ipc2221b_min_clearance_mm, via_resistance_ohm,
};
use crate::spice::{OpResult, PartPower, SimReport, TransientResult, run_dc_op};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Severity {
    Error,
    Warning,
}

impl Severity {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Error => "error",
            Self::Warning => "warning",
        }
    }
}

#[derive(Debug, Clone)]
pub struct Diagnostic {
    pub code: String,
    pub severity: Severity,
    pub message: String,
}

#[inline(never)]
fn push_diag(out: &mut Vec<Diagnostic>, code: &str, severity: Severity, message: String) {
    out.push(Diagnostic {
        code: code.to_string(),
        severity,
        message,
    });
}

/// Electrical stress & IPC/NASA derating audit record for a single component.
#[derive(Debug, Clone)]
pub struct ComponentDerating {
    pub designator: String,
    pub metric: String,
    pub actual: f64,
    pub rated: f64,
    pub stress_pct: f64,
    pub status: String,
}

/// Aggregated component electrical stress derating summary (`DERATE-001`).
#[derive(Debug, Clone, Default)]
pub struct DeratingSummary {
    pub items: Vec<ComponentDerating>,
    pub worst_designator: Option<String>,
    pub worst_stress_pct: f64,
    pub compliant: bool,
}

#[derive(Debug, Clone)]
pub struct EvalReport {
    pub erc: Vec<Diagnostic>,
    pub drc: Vec<Diagnostic>,
    pub thermal: Vec<Diagnostic>,
    pub si_diags: Vec<Diagnostic>,
    pub si: SignalIntegrityReport,
    pub derating: DeratingSummary,
    pub thermal_map: ThermalMapResult,
    pub part_powers: Vec<PartPower>,
    pub total_power_w: f64,
    pub autofix_attempts: usize,
    pub autofix_applied: Vec<String>,
}

impl EvalReport {
    pub fn erc_errors(&self) -> usize {
        self.erc.iter().filter(|d| d.severity == Severity::Error).count()
    }

    pub fn drc_errors(&self) -> usize {
        self.drc.iter().filter(|d| d.severity == Severity::Error).count()
    }

    pub fn drc_warnings(&self) -> usize {
        self.drc.iter().filter(|d| d.severity == Severity::Warning).count()
    }
}

/// Run Electrical Rule Check (ERC) on a compiled `Circuit`.
pub fn run_erc(circuit: &Circuit) -> Vec<Diagnostic> {
    let mut diags = Vec::new();

    // 1. Floating critical pins on components
    for (p_idx, part) in circuit.parts.iter().enumerate() {
        for (pin_idx, pin) in part.spec.pins.iter().enumerate() {
            if circuit.pin_net(p_idx, pin_idx).is_some() {
                continue;
            }
            match pin.elec_type {
                PinElecType::PowerIn | PinElecType::Ground => {
                    // Allow optional OpAmp power pins if user intentionally runs ideal supply macro
                    if part.spec.kind == PartKind::OpAmp {
                        continue;
                    }
                    push_diag(&mut diags, "ERC-001", Severity::Error, format!(
                            "Unconnected power/ground pin {}.{} ({})",
                            part.designator, pin.name, part.spec.type_name
                        ));
                }
                PinElecType::Passive if part.spec.pins.len() == 2 => {
                    push_diag(&mut diags, "ERC-002", Severity::Error, format!(
                            "Floating passive pin {}.{} — component has an open terminal",
                            part.designator, pin.name
                        ));
                }
                _ => {}
            }
        }
    }

    // 2. Net-level checks: power-to-ground shorts, undriven inputs, single-pin dangling nets
    for net in &circuit.nets {
        let has_sim_source = circuit
            .sim
            .sources
            .iter()
            .any(|s| s.pos_net.eq_ignore_ascii_case(&net.name) || s.neg_net.eq_ignore_ascii_case(&net.name));

        let mut power_out_pins: Vec<String> = Vec::new();
        let mut has_ground = net.is_ground;
        let mut has_driver = has_sim_source;
        let mut input_count = 0usize;

        for pr in &net.pins {
            let part = &circuit.parts[pr.part_idx];
            let pin = &part.spec.pins[pr.pin_idx];
            let et = pin.elec_type;
            match et {
                PinElecType::PowerOut => {
                    power_out_pins.push(format!("{}.{}", part.designator, pin.name));
                    has_driver = true;
                }
                PinElecType::Ground => {
                    has_ground = true;
                    has_driver = true;
                }
                PinElecType::Output | PinElecType::BiDir | PinElecType::Passive => {
                    has_driver = true;
                }
                PinElecType::Input | PinElecType::PowerIn => {
                    input_count += 1;
                }
                PinElecType::NoConnect => {}
            }
        }

        if !power_out_pins.is_empty() && has_ground {
            push_diag(&mut diags, "ERC-003", Severity::Error, format!(
                    "Power-to-ground short detected on net '{}': PowerOut pin shorted to Ground",
                    net.name
                ));
        }

        // Conflicting power rail outputs driving the same net
        if power_out_pins.len() >= 2 {
            push_diag(&mut diags, "ERC-006", Severity::Error, format!(
                    "Conflicting power outputs shorted on net '{}': {}",
                    net.name,
                    power_out_pins.join(", ")
                ));
        }

        if input_count > 0 && !has_driver {
            push_diag(&mut diags, "ERC-004", Severity::Warning, format!(
                    "Net '{}' connects {} input/power-in pin(s) with no active driver or source",
                    net.name, input_count
                ));
        }

        if net.pins.len() == 1 && !has_sim_source && !net.is_ground {
            let pr = net.pins[0];
            let p = &circuit.parts[pr.part_idx];
            let pin = &p.spec.pins[pr.pin_idx];
            push_diag(&mut diags, "ERC-005", Severity::Warning, format!(
                    "Single-pin net '{}' only attaches to {}.{}",
                    net.name, p.designator, pin.name
                ));
        }
    }

    // 3. LED without current-limiting resistor check
    for (p_idx, part) in circuit.parts.iter().enumerate() {
        if part.spec.kind != PartKind::Led {
            continue;
        }
        let na = circuit.pin_net(p_idx, 0);
        let nk = circuit.pin_net(p_idx, 1);
        if let (Some(ia), Some(ik)) = (na, nk) {
            let anode_is_rail = matches!(circuit.nets[ia].class, crate::circuit::NetClass::Power { .. })
                || circuit.sim.sources.iter().any(|s| s.pos_net.eq_ignore_ascii_case(&circuit.nets[ia].name));
            let cathode_is_gnd = circuit.nets[ik].is_ground;
            if anode_is_rail && cathode_is_gnd {
                push_diag(&mut diags, "ERC-006", Severity::Error, format!(
                        "LED {} is wired directly between power rail '{}' and '{}' without a series current-limiting resistor",
                        part.designator, circuit.nets[ia].name, circuit.nets[ik].name
                    ));
            }
        }
    }

    // 4. Shorted independent voltage sources across the same net pair (ERC-006)
    let mut vsrc_pairs: Vec<((String, String), Vec<String>)> = Vec::new();
    for src in &circuit.sim.sources {
        if src.kind != SourceKind::Voltage {
            continue;
        }
        let a = src.pos_net.to_ascii_uppercase();
        let b = src.neg_net.to_ascii_uppercase();
        let pair = if a <= b { (a, b) } else { (b, a) };
        if let Some((_, names)) = vsrc_pairs.iter_mut().find(|(k, _)| *k == pair) {
            names.push(src.name.clone());
        } else {
            vsrc_pairs.push((pair, vec![src.name.clone()]));
        }
    }
    for ((n1, n2), names) in vsrc_pairs {
        if names.len() >= 2 {
            push_diag(&mut diags, "ERC-006", Severity::Error, format!(
                    "Shorted independent voltage sources ({}) driving the same net pair ({}, {})",
                    names.join(", "),
                    n1,
                    n2
                ));
        }
    }

    // 5. Missing local decoupling capacitor on active IC power pins (ERC-007 Warning)
    for (p_idx, part) in circuit.parts.iter().enumerate() {
        if !matches!(
            part.spec.kind,
            PartKind::OpAmp | PartKind::Ldo | PartKind::Mcu | PartKind::Sensor | PartKind::Timer555
        ) {
            continue;
        }
        for (pin_idx, pin) in part.spec.pins.iter().enumerate() {
            if pin.elec_type != PinElecType::PowerIn {
                continue;
            }
            let Some(net_idx) = circuit.pin_net(p_idx, pin_idx) else {
                continue;
            };
            let net = &circuit.nets[net_idx];
            if net.is_ground {
                continue;
            }
            let has_decoupling_cap = net
                .pins
                .iter()
                .any(|pr| circuit.parts[pr.part_idx].spec.kind == PartKind::Capacitor);
            if !has_decoupling_cap {
                push_diag(&mut diags, "ERC-007", Severity::Warning, format!(
                        "Missing decoupling capacitor on active IC {} power pin {}.{} (net '{}')",
                        part.designator, part.designator, pin.name, net.name
                    ));
            }
        }
    }

    diags
}

/// Run exact Euclidean Design Rule Check (DRC) on a routed `PcbBoard`.
pub fn run_drc(circuit: &Circuit, board: &PcbBoard) -> Vec<Diagnostic> {
    let mut diags = Vec::new();
    let rules = &circuit.board.rules;
    let clr = rules.clearance_mm;
    let tol = 0.015; // 15 micron numerical tolerance for exact grid tie-ins

    // 1. Unrouted airwires
    for aw in &board.airwires {
        let net_name = circuit
            .nets
            .get(aw.net_idx)
            .map(|n| n.name.as_str())
            .unwrap_or("?");
        push_diag(&mut diags, "DRC-001", Severity::Error, format!(
                "Unrouted airwire on net '{net_name}' between ({:.2},{:.2}) and ({:.2},{:.2})",
                aw.x0, aw.y0, aw.x1, aw.y1
            ));
    }

    // 2. Minimum trace width & board edge clearance
    let min_allowed_w = rules.trace_mm.min(rules.diff_width_mm);
    for (ti, tr) in board.traces.iter().enumerate() {
        if tr.width < min_allowed_w - 1e-4 {
            push_diag(&mut diags, "DRC-002", Severity::Error, format!(
                    "Trace #{ti} width {:.3}mm is below minimum {:.3}mm",
                    tr.width, min_allowed_w
                ));
        }
        let hw = tr.width * 0.5;
        let min_edge = rules.edge_clearance_mm - tol;
        let ex0 = tr.x0.min(tr.x1) - hw;
        let ey0 = tr.y0.min(tr.y1) - hw;
        let ex1 = board.width_mm - (tr.x0.max(tr.x1) + hw);
        let ey1 = board.height_mm - (tr.y0.max(tr.y1) + hw);
        if ex0 < min_edge || ey0 < min_edge || ex1 < min_edge || ey1 < min_edge {
            // Skip tiny pad-entry tie-in stubs inside fixed edge connectors (e.g. USB-C at edge)
            if tr.length() > 0.35 {
                push_diag(&mut diags, "DRC-007", Severity::Error, format!(
                        "Trace #{ti} on {} violates board edge clearance ({:.2}mm)",
                        tr.layer.kicad_name(),
                        rules.edge_clearance_mm
                    ));
            }
        }
    }

    // 3. Trace-to-trace clearance (different nets on same layer)
    for i in 0..board.traces.len() {
        let a = &board.traces[i];
        let a0 = Point::new(a.x0, a.y0);
        let a1 = Point::new(a.x1, a.y1);
        for b in board.traces.iter().skip(i + 1) {
            if a.layer != b.layer || a.net_idx == b.net_idx {
                continue;
            }
            let dist = segment_to_segment_dist(a0, a1, Point::new(b.x0, b.y0), Point::new(b.x1, b.y1));
            let gap = dist - 0.5 * (a.width + b.width);
            if gap < clr - tol {
                push_diag(&mut diags, "DRC-003", Severity::Error, format!(
                        "Trace-to-trace clearance {:.3}mm < {:.3}mm on {} between '{}' and '{}'",
                        gap.max(0.0),
                        clr,
                        a.layer.kicad_name(),
                        circuit.nets[a.net_idx].name,
                        circuit.nets[b.net_idx].name
                    ));
            }
        }
    }

    // 4. Trace-to-pad clearance (different nets on same layer)
    for tr in &board.traces {
        let a = Point::new(tr.x0, tr.y0);
        let b = Point::new(tr.x1, tr.y1);
        for pad in &board.pads {
            if pad.net_idx == Some(tr.net_idx) || !pad.on_layer(tr.layer) {
                continue;
            }
            let dist = segment_to_rect_dist(a, b, pad.rect());
            let gap = dist - tr.width * 0.5;
            if gap < clr - tol {
                push_diag(&mut diags, "DRC-004", Severity::Error, format!(
                        "Trace '{}' to pad {}.{} clearance {:.3}mm < {:.3}mm on {}",
                        circuit.nets[tr.net_idx].name,
                        circuit.parts[pad.part_idx].designator,
                        pad.pin_name,
                        gap.max(0.0),
                        clr,
                        tr.layer.kicad_name()
                    ));
            }
        }
    }

    // 5. Pad-to-pad clearance across different parts/nets
    for i in 0..board.pads.len() {
        let pa = &board.pads[i];
        let ra = pa.rect();
        for pb in board.pads.iter().skip(i + 1) {
            if pa.net_idx.is_some() && pa.net_idx == pb.net_idx {
                continue;
            }
            // Check if they share at least one copper layer (F.Cu or through-hole)
            let shared = pa.on_layer(CopperLayer::FCu) && pb.on_layer(CopperLayer::FCu)
                || (pa.is_through_hole() && pb.is_through_hole());
            if !shared {
                continue;
            }
            let gap = ra.dist_to_rect(pb.rect());
            if gap < clr - tol {
                push_diag(&mut diags, "DRC-005", Severity::Error, format!(
                        "Pad-to-pad clearance {:.3}mm < {:.3}mm between {}.{} and {}.{}",
                        gap,
                        clr,
                        circuit.parts[pa.part_idx].designator,
                        pa.pin_name,
                        circuit.parts[pb.part_idx].designator,
                        pb.pin_name
                    ));
            }
        }
    }

    // 6. Via clearance against foreign pads, traces, and vias
    for (vi, v) in board.vias.iter().enumerate() {
        let vp = Point::new(v.x, v.y);
        let vr = v.size * 0.5;
        for pad in &board.pads {
            if pad.net_idx == Some(v.net_idx) {
                continue;
            }
            let gap = pad.rect().dist_to_point(vp) - vr;
            if gap < clr - tol {
                push_diag(&mut diags, "DRC-006", Severity::Error, format!(
                        "Via #{vi} ('{}') to pad {}.{} clearance {:.3}mm < {:.3}mm",
                        circuit.nets[v.net_idx].name,
                        circuit.parts[pad.part_idx].designator,
                        pad.pin_name,
                        gap.max(0.0),
                        clr
                    ));
            }
        }
        for tr in &board.traces {
            if tr.net_idx == v.net_idx {
                continue;
            }
            let gap = point_to_segment_dist(vp, Point::new(tr.x0, tr.y0), Point::new(tr.x1, tr.y1))
                - vr
                - tr.width * 0.5;
            if gap < clr - tol {
                push_diag(&mut diags, "DRC-006", Severity::Error, format!(
                        "Via #{vi} ('{}') to trace '{}' clearance {:.3}mm < {:.3}mm",
                        circuit.nets[v.net_idx].name,
                        circuit.nets[tr.net_idx].name,
                        gap.max(0.0),
                        clr
                    ));
            }
        }
        for v2 in board.vias.iter().skip(vi + 1) {
            if v2.net_idx == v.net_idx {
                continue;
            }
            let gap = vp.dist(Point::new(v2.x, v2.y)) - vr - v2.size * 0.5;
            if gap < clr - tol {
                push_diag(&mut diags, "DRC-006", Severity::Error, format!(
                        "Via-to-via clearance {:.3}mm < {:.3}mm between '{}' and '{}'",
                        gap.max(0.0),
                        clr,
                        circuit.nets[v.net_idx].name,
                        circuit.nets[v2.net_idx].name
                    ));
            }
        }
    }

    // 7. Silkscreen overlapping exposed pads
    for lbl in &board.silk_labels {
        let bb = lbl.bbox();
        for pad in &board.pads {
            if pad.on_layer(CopperLayer::FCu) && bb.intersects(pad.rect()) {
                push_diag(&mut diags, "DRC-008", Severity::Error, format!(
                        "Silkscreen label '{}' overlaps pad {}.{}",
                        lbl.text,
                        circuit.parts[pad.part_idx].designator,
                        pad.pin_name
                    ));
            }
        }
    }

    // 8. Board keepout zone & internal mechanical cutout violations (traces, vias, and non-fixed part courtyards)
    for (label, rect, is_cutout) in circuit
        .board
        .keepouts
        .iter()
        .map(|k| (k.name.as_str(), k.rect, false))
        .chain(circuit.board.cutouts.iter().map(|c| (c.name.as_str(), c.rect, true)))
    {
        let kind_lbl = if is_cutout { "board cutout" } else { "keepout zone" };
        for (ti, tr) in board.traces.iter().enumerate() {
            let d = segment_to_rect_dist(Point::new(tr.x0, tr.y0), Point::new(tr.x1, tr.y1), rect);
            if d < tr.width * 0.5 + clr - tol {
                push_diag(&mut diags, "DRC-009", Severity::Error, format!(
                        "Trace #{ti} ('{}') on {} violates {kind_lbl} '{label}'",
                        circuit.nets[tr.net_idx].name,
                        tr.layer.kicad_name()
                    ));
            }
        }
        for (vi, v) in board.vias.iter().enumerate() {
            let d = rect.dist_to_point(Point::new(v.x, v.y));
            if d < v.size * 0.5 + clr - tol {
                push_diag(&mut diags, "DRC-009", Severity::Error, format!(
                        "Via #{vi} ('{}') violates {kind_lbl} '{label}'",
                        circuit.nets[v.net_idx].name
                    ));
            }
        }
        for pl in &board.placements {
            if pl.fixed {
                continue;
            }
            if pl.courtyard(circuit).intersects(rect) {
                push_diag(&mut diags, "DRC-009", Severity::Error, format!(
                        "Component {} courtyard intrudes into {kind_lbl} '{label}'",
                        circuit.parts[pl.part_idx].designator
                    ));
            }
        }
    }

    // 8b. Mechanical mounting hole keepout clearance
    for (mi, mh) in circuit.board.mounting_holes.iter().enumerate() {
        let mp = Point::new(mh.x_mm, mh.y_mm);
        let r_ko = mh.keepout_radius_mm();
        for (ti, tr) in board.traces.iter().enumerate() {
            let same_net_pth = mh.pad_mm.is_some()
                && mh
                    .net_name
                    .as_deref()
                    .is_some_and(|n| n.eq_ignore_ascii_case(&circuit.nets[tr.net_idx].name));
            if same_net_pth {
                continue;
            }
            let d = point_to_segment_dist(mp, Point::new(tr.x0, tr.y0), Point::new(tr.x1, tr.y1));
            if d < r_ko + tr.width * 0.5 + clr - tol {
                push_diag(&mut diags, "DRC-009", Severity::Error, format!(
                    "Trace #{ti} ('{}') intrudes into mounting hole #{mi} keepout at ({:.2},{:.2})mm",
                    circuit.nets[tr.net_idx].name, mh.x_mm, mh.y_mm
                ));
            }
        }
        for (vi, v) in board.vias.iter().enumerate() {
            if mp.dist(Point::new(v.x, v.y)) < r_ko + v.size * 0.5 + clr - tol {
                push_diag(&mut diags, "DRC-009", Severity::Error, format!(
                    "Via #{vi} ('{}') intrudes into mounting hole #{mi} keepout at ({:.2},{:.2})mm",
                    circuit.nets[v.net_idx].name, mh.x_mm, mh.y_mm
                ));
            }
        }
    }

    // 9. Component courtyard-to-courtyard overlap (same side only; prevents SMT pick-and-place nozzle collisions)
    for i in 0..board.placements.len() {
        let ra = board.placements[i].courtyard(circuit);
        for j in (i + 1)..board.placements.len() {
            if board.placements[i].bottom != board.placements[j].bottom {
                continue;
            }
            let rb = board.placements[j].courtyard(circuit);
            let ox = ra.max_x.min(rb.max_x) - ra.min_x.max(rb.min_x);
            let oy = ra.max_y.min(rb.max_y) - ra.min_y.max(rb.min_y);
            if ox > 0.02 && oy > 0.02 {
                push_diag(&mut diags, "DRC-010", Severity::Error, format!(
                        "Component courtyard overlap ({ox:.2}x{oy:.2}mm) between {} and {}",
                        circuit.parts[board.placements[i].part_idx].designator,
                        circuit.parts[board.placements[j].part_idx].designator
                    ));
            }
        }
    }

    // 10. Fab CAM DRC-011: Minimum Annular Ring (>= 0.10mm) on all vias and through-hole pads
    const MIN_ANNULAR_RING_MM: f64 = 0.10;
    for (vi, v) in board.vias.iter().enumerate() {
        let ar = (v.size - v.drill) * 0.5;
        if ar < MIN_ANNULAR_RING_MM - 1e-4 {
            push_diag(&mut diags, "DRC-011", Severity::Error, format!(
                    "Via #{vi} at ({:.2},{:.2})mm annular ring {ar:.3}mm < {MIN_ANNULAR_RING_MM:.2}mm",
                    v.x, v.y
                ));
        }
    }
    for pad in &board.pads {
        if let Some(drill) = pad.drill {
            let ar = (pad.w.min(pad.h) - drill) * 0.5;
            if ar < MIN_ANNULAR_RING_MM - 1e-4 {
                let pdes = &circuit.parts[pad.part_idx].designator;
                push_diag(&mut diags, "DRC-011", Severity::Error, format!(
                        "TH pad {pdes}.{} at ({:.2},{:.2})mm annular ring {ar:.3}mm < {MIN_ANNULAR_RING_MM:.2}mm",
                        pad.pin_name, pad.x, pad.y
                    ));
            }
        }
    }

    // 11. Fab CAM DRC-012: Solder Mask Dam / Bridge Sliver audit (< 0.08mm residual mask between adjacent SMD pads)
    const MASK_EXP_MM: f64 = 0.05;
    const MIN_MASK_DAM_MM: f64 = 0.08;
    for i in 0..board.pads.len() {
        let pa = &board.pads[i];
        if pa.is_through_hole() {
            continue;
        }
        let ra = pa.rect();
        for pb in board.pads.iter().skip(i + 1) {
            if pb.is_through_hole() || pa.on_bottom != pb.on_bottom {
                continue;
            }
            if pa.net_idx.is_some() && pa.net_idx == pb.net_idx {
                continue;
            }
            let gap = ra.dist_to_rect(pb.rect());
            if gap >= 0.35 {
                continue;
            }
            let dam = gap - 2.0 * MASK_EXP_MM;
            if dam < MIN_MASK_DAM_MM - 1e-4 {
                let da = &circuit.parts[pa.part_idx].designator;
                let db = &circuit.parts[pb.part_idx].designator;
                let kind = if dam <= 0.0 { "no mask bridge (solder-bridge risk)" } else { "mask sliver" };
                push_diag(&mut diags, "DRC-012", Severity::Warning, format!(
                        "Solder mask dam {kind} between {da}.{} and {db}.{}: gap={gap:.3}mm, dam={dam:.3}mm < {MIN_MASK_DAM_MM:.2}mm",
                        pa.pin_name, pb.pin_name
                    ));
            }
        }
    }

    // 12. Fab CAM DRC-013: Acid Trap / Acute Angle copper junction audit (< 60 deg between same-net trace segments)
    const MIN_TRACE_ANGLE_DEG: f64 = 60.0;
    for i in 0..board.traces.len() {
        let a = &board.traces[i];
        let la = a.length();
        if la < 0.05 {
            continue;
        }
        let a_pts = [(a.x0, a.y0, a.x1 - a.x0, a.y1 - a.y0), (a.x1, a.y1, a.x0 - a.x1, a.y0 - a.y1)];
        for b in board.traces.iter().skip(i + 1) {
            if a.layer != b.layer || a.net_idx != b.net_idx {
                continue;
            }
            let lb = b.length();
            if lb < 0.05 {
                continue;
            }
            let b_pts = [(b.x0, b.y0, b.x1 - b.x0, b.y1 - b.y0), (b.x1, b.y1, b.x0 - b.x1, b.y0 - b.y1)];
            'pair: for &(ax, ay, adx, ady) in &a_pts {
                for &(bx, by, bdx, bdy) in &b_pts {
                    if (ax - bx).hypot(ay - by) < 0.02 {
                        let cos_ang = ((adx * bdx + ady * bdy) / (la * lb)).clamp(-1.0, 1.0);
                        let deg = cos_ang.acos().to_degrees();
                        if deg > 1.0 && deg < MIN_TRACE_ANGLE_DEG - 0.1 {
                            let pt = Point::new(ax, ay);
                            let in_copper = board.pads.iter().any(|p| {
                                p.on_layer(a.layer) && p.rect().dist_to_point(pt) <= 0.02
                            }) || board
                                .vias
                                .iter()
                                .any(|v| (ax - v.x).hypot(ay - v.y) <= v.size * 0.5 + 0.02);
                            if !in_copper {
                                push_diag(&mut diags, "DRC-013", Severity::Warning, format!(
                                        "Acute copper acid trap on '{}' ({}) at ({ax:.2},{ay:.2})mm: angle={deg:.1}° < {MIN_TRACE_ANGLE_DEG:.0}°",
                                        circuit.nets[a.net_idx].name,
                                        a.layer.kicad_name()
                                    ));
                            }
                            break 'pair;
                        }
                    }
                }
            }
        }
    }

    // 13. Fab CAM DRC-014: Silk-over-Pad (same-side silkscreen overlapping SMD soldermask opening +0.05mm)
    for lbl in &board.silk_labels {
        let bb = lbl.bbox();
        let side = if lbl.bottom { "B.SilkS" } else { "F.SilkS" };
        for pad in &board.pads {
            if pad.is_through_hole() || pad.on_bottom != lbl.bottom {
                continue;
            }
            if bb.intersects(pad.rect().expand(0.05)) {
                push_diag(&mut diags, "DRC-014", Severity::Warning, format!(
                        "Silk-over-pad: '{}' ({side}) overlaps SMD soldermask opening {}.{} (+0.05mm)",
                        lbl.text,
                        circuit.parts[pad.part_idx].designator,
                        pad.pin_name
                    ));
            }
        }
    }

    // 14. Fab CAM DRC-015: Floating / unconnected dead copper pour islands (EMI antenna risk)
    for pour in &board.pours {
        let floating = count_floating_copper_islands(board, pour);
        if floating > 0 {
            push_diag(&mut diags, "DRC-015", Severity::Warning, format!(
                    "Floating dead copper pour on {} ({}): {floating} unconnected island(s) — prune or stitch via",
                    pour.layer.kicad_name(),
                    circuit.nets[pour.net_idx].name
                ));
        }
    }

    diags
}

/// Separate any overlapping component courtyards (`DRC-010`) within board bounds, returning number of nudges applied.
fn separate_overlapping_courtyards(circuit: &Circuit, board: &mut PcbBoard) -> usize {
    let em = circuit.board.rules.edge_clearance_mm + 0.2;
    let mut moved = 0usize;

    for _iter in 0..16 {
        let mut any = false;
        let n = board.placements.len();
        for i in 0..n {
            for j in (i + 1)..n {
                if board.placements[i].bottom != board.placements[j].bottom {
                    continue;
                }
                let ra = board.placements[i].courtyard(circuit);
                let rb = board.placements[j].courtyard(circuit);
                let ox = ra.max_x.min(rb.max_x) - ra.min_x.max(rb.min_x);
                let oy = ra.max_y.min(rb.max_y) - ra.min_y.max(rb.min_y);
                if ox <= 0.02 || oy <= 0.02 {
                    continue;
                }
                any = true;
                let a_fix = board.placements[i].fixed;
                let b_fix = board.placements[j].fixed;
                let push_x = ox <= oy;
                let sep = (if push_x { ox } else { oy }) + 0.35;
                let dx = if board.placements[j].x >= board.placements[i].x { 1.0 } else { -1.0 };
                let dy = if board.placements[j].y >= board.placements[i].y { 1.0 } else { -1.0 };

                if a_fix && !b_fix {
                    if push_x { board.placements[j].x += dx * sep; } else { board.placements[j].y += dy * sep; }
                } else if !a_fix && b_fix {
                    if push_x { board.placements[i].x -= dx * sep; } else { board.placements[i].y -= dy * sep; }
                } else {
                    // Both movable OR both fixed colliding -> separate symmetrically (releasing lock if forced)
                    let half = sep * 0.55;
                    if push_x {
                        board.placements[i].x -= dx * half;
                        board.placements[j].x += dx * half;
                    } else {
                        board.placements[i].y -= dy * half;
                        board.placements[j].y += dy * half;
                    }
                }

                // Clamp both placements cleanly within board bounds
                for idx in [i, j] {
                    let c_rect = board.placements[idx].courtyard(circuit);
                    let hw = c_rect.width() * 0.5;
                    let hh = c_rect.height() * 0.5;
                    let lo_x = em + hw;
                    let hi_x = (board.width_mm - em - hw).max(lo_x);
                    let lo_y = em + hh;
                    let hi_y = (board.height_mm - em - hh).max(lo_y);
                    board.placements[idx].x = board.placements[idx].x.clamp(lo_x, hi_x);
                    board.placements[idx].y = board.placements[idx].y.clamp(lo_y, hi_y);
                }
                moved += 1;
            }
        }
        if !any {
            break;
        }
    }

    if moved > 0 {
        board.rebuild_pads(circuit);
    }
    moved
}

/// Estimate worst-case branch current (A) carried on each non-ground net from SPICE DC OP results.
pub fn estimate_net_currents(circuit: &Circuit, op: &OpResult) -> Vec<f64> {
    let mut net_curr = vec![0.0_f64; circuit.nets.len()];

    for pp in &op.part_powers {
        if pp.current_a <= 1e-6 {
            continue;
        }
        let Some((p_idx, part)) = circuit
            .parts
            .iter()
            .enumerate()
            .find(|(_, p)| p.designator.eq_ignore_ascii_case(&pp.designator))
        else {
            continue;
        };
        for pin_idx in 0..part.spec.pins.len() {
            if let Some(net_idx) = circuit.pin_net(p_idx, pin_idx)
                && !circuit.nets[net_idx].is_ground
            {
                net_curr[net_idx] = net_curr[net_idx].max(pp.current_a);
            }
        }
    }

    for src in &circuit.sim.sources {
        let Some(&i_val) = op.source_currents.get(&src.name) else {
            continue;
        };
        let i_abs = i_val.abs();
        if i_abs <= 1e-6 {
            continue;
        }
        for net_name in [&src.pos_net, &src.neg_net] {
            if let Some((net_idx, net)) = circuit.find_net(net_name)
                && !net.is_ground
            {
                net_curr[net_idx] = net_curr[net_idx].max(i_abs);
            }
        }
    }

    net_curr
}

/// Automatically widen under-spec high-current net classes before PCB routing based on IPC-2221 (`ΔT <= 10°C`).
pub fn autofix_high_current_net_widths(circuit: &mut Circuit) -> Vec<String> {
    let mut notes = Vec::new();
    if circuit.sim.sources.is_empty() {
        return notes;
    }
    let Ok(op) = run_dc_op(circuit) else {
        return notes;
    };
    let net_currents = estimate_net_currents(circuit, &op);
    let cu_oz = circuit.board.copper_oz;
    let rules = circuit.board.rules.clone();

    for (net_idx, i_a) in net_currents.into_iter().enumerate() {
        if i_a < 0.05 {
            continue;
        }
        let cur_w = circuit.nets[net_idx].trace_width(&rules);
        let req_w = ipc2221_min_width_mm(i_a, cu_oz, 10.0, false);
        if req_w > cur_w + 0.02 {
            // Round up to next 0.05 mm increment and clamp to routable maximum
            let widened = ((req_w * 20.0).ceil() / 20.0).clamp(cur_w, 3.0);
            let name = circuit.nets[net_idx].name.clone();
            circuit.nets[net_idx].class = NetClass::Power { width_mm: widened };
            notes.push(format!(
                "IPC-2221 autofix: widened net '{name}' from {cur_w:.2}mm -> {widened:.2}mm for {i_a:.2}A (ΔT <= 10°C)"
            ));
        }
    }
    notes
}

/// Evaluate complete hardware health (ERC + DRC + SPICE thermal/power audit), optionally autofixing PCB issues.
pub fn evaluate_hardware(
    circuit: &Circuit,
    board: &mut PcbBoard,
    autofix: bool,
) -> EvalReport {
    let erc = run_erc(circuit);
    let mut drc = run_drc(circuit, board);
    let mut autofix_attempts = 0usize;
    let mut autofix_applied = Vec::new();

    if autofix && drc.iter().any(|d| d.severity == Severity::Error) {
        // 0. If component courtyards overlap (DRC-010), separate them & re-route first
        if drc.iter().any(|d| d.code == "DRC-010") {
            let nudges = separate_overlapping_courtyards(circuit, board);
            if nudges > 0 {
                route_pcb(circuit, board, 10);
                generate_copper_pours(circuit, board);
                place_silkscreen_labels(circuit, board);
                autofix_attempts += 1;
                autofix_applied.push(format!(
                    "Separated overlapping component courtyards ({nudges} nudge(s)) and re-routed"
                ));
                drc = run_drc(circuit, board);
            }
        }

        // First try silkscreen-only fix if only silkscreen overlap exists
        let only_silk = drc.iter().all(|d| d.code == "DRC-008" || d.code == "DRC-014");
        if only_silk {
            place_silkscreen_labels(circuit, board);
            autofix_attempts += 1;
            autofix_applied.push("Re-placed silkscreen labels away from exposed pads".to_string());
            drc = run_drc(circuit, board);
        }

        // Otherwise run multi-seed placement + aggressive rip-up & reroute loop until 0 DRC errors
        for attempt in 1..=6 {
            if drc.iter().all(|d| d.severity != Severity::Error) {
                break;
            }
            autofix_attempts += 1;
            let mut candidate = auto_place_pcb(circuit, attempt as u64 * 17 + 3);
            route_pcb(circuit, &mut candidate, 8 + attempt * 2);
            generate_copper_pours(circuit, &mut candidate);
            place_silkscreen_labels(circuit, &mut candidate);
            let cand_drc = run_drc(circuit, &candidate);

            let prev_errs = drc.iter().filter(|d| d.severity == Severity::Error).count();
            let cand_errs = cand_drc.iter().filter(|d| d.severity == Severity::Error).count();
            if cand_errs < prev_errs
                || (cand_errs == prev_errs && candidate.total_trace_length_mm() < board.total_trace_length_mm())
            {
                *board = candidate;
                drc = cand_drc;
                autofix_applied.push(format!(
                    "Autofix pass #{attempt}: reduced DRC errors from {prev_errs} -> {cand_errs}"
                ));
            }
        }
    }

    // Power & temperature rise audit from real SPICE DC OP + IPC-2221 trace ampacity, IR-Drop & HV clearance
    let mut thermal = Vec::new();
    let mut part_powers = Vec::new();
    let mut total_power_w = 0.0;
    let mut net_currents: Vec<f64> = Vec::new();
    let mut op_voltages: BTreeMap<String, f64> = BTreeMap::new();
    let mut derating = DeratingSummary {
        compliant: true,
        ..DeratingSummary::default()
    };
    if !circuit.sim.sources.is_empty()
        && let Ok(op) = run_dc_op(circuit)
    {
        net_currents = estimate_net_currents(circuit, &op);
        op_voltages = op.node_voltages.clone();
        total_power_w = op.total_power_w;
        for pp in &op.part_powers {
            if pp.power_w > pp.max_power_w * 0.85 {
                push_diag(&mut thermal, "THM-001", Severity::Error, format!(
                        "Part {} dissipates {:.3}W exceeding 85% of rated {:.3}W (ΔT ≈ {:.1}°C)",
                        pp.designator, pp.power_w, pp.max_power_w, pp.temp_rise_c
                    ));
            } else if pp.temp_rise_c > 65.0 {
                push_diag(&mut thermal, "THM-002", Severity::Warning, format!(
                        "Part {} estimated temperature rise ΔT ≈ {:.1}°C ({:.3}W) — consider thermal vias or larger copper pour",
                        pp.designator, pp.temp_rise_c, pp.power_w
                    ));
            }
        }
        let (der_sum, der_diags) = audit_component_derating(circuit, Some(&op), &[]);
        derating = der_sum;
        thermal.extend(der_diags);
        part_powers = op.part_powers;
    }

    // IPC-2221B Voltage-Aware High-Voltage Clearance DRC (`DRC-HV`)
    if !op_voltages.is_empty() {
        drc.extend(run_hv_clearance_drc(circuit, board, &op_voltages));
    }

    // Signal Integrity impedance, differential skew, IPC-2221 ampacity, and DC IR-Drop audit
    let mut si = analyze_signal_integrity(circuit, board);
    let mut si_diags = Vec::new();

    for (net_idx, current_a) in net_currents.into_iter().enumerate() {
        if current_a < 0.01 {
            continue;
        }
        let net = &circuit.nets[net_idx];
        let mut min_w = f64::INFINITY;
        let mut has_inner = false;
        let mut total_len_mm = 0.0_f64;
        for tr in &board.traces {
            if tr.net_idx == net_idx {
                min_w = min_w.min(tr.width);
                total_len_mm += tr.length();
                if matches!(tr.layer, CopperLayer::In1Cu | CopperLayer::In2Cu) {
                    has_inner = true;
                }
            }
        }
        let width_mm = if min_w.is_finite() {
            min_w
        } else {
            net.trace_width(&circuit.board.rules)
        };
        let cu_oz = circuit.board.copper_oz;
        let dt_c = ipc2221_temp_rise_c(current_a, width_mm, cu_oz, has_inner);
        let amp_10c = ipc2221_ampacity_a(width_mm, cu_oz, 10.0, has_inner);
        let rec_10c = ipc2221_min_width_mm(current_a, cu_oz, 10.0, has_inner);
        let rec_20c = ipc2221_min_width_mm(current_a, cu_oz, 20.0, has_inner);

        si.ampacity.push(TraceAmpacityReport {
            net_name: net.name.clone(),
            current_a,
            trace_width_mm: width_mm,
            is_inner: has_inner,
            delta_t_c: dt_c,
            ampacity_10c_a: amp_10c,
            recommended_width_10c_mm: rec_10c,
            recommended_width_20c_mm: rec_20c,
        });

        // Copper trace + via DC IR-Drop & Joule loss computation
        if !net.is_ground && total_len_mm > 0.0 {
            let trace_temp_c = 25.0 + dt_c;
            let mut r_net = 0.0_f64;
            for tr in &board.traces {
                if tr.net_idx == net_idx {
                    r_net += copper_trace_resistance_ohm(tr.length(), tr.width, cu_oz, trace_temp_c);
                }
            }
            let mut via_cnt = 0usize;
            for v in &board.vias {
                if v.net_idx == net_idx {
                    via_cnt += 1;
                    r_net += via_resistance_ohm(v.drill, circuit.board.thickness_mm, trace_temp_c);
                }
            }
            let v_drop = current_a * r_net;
            let v_drop_mv = v_drop * 1000.0;
            let rail_v = op_voltages.get(&net.name).copied().unwrap_or(0.0).abs();
            let drop_pct = if rail_v > 0.1 { (v_drop / rail_v) * 100.0 } else { 0.0 };
            let joule_loss_mw = current_a * current_a * r_net * 1000.0;
            let exceeds = (rail_v > 0.1 && drop_pct > 2.0) || v_drop_mv > 50.0;

            si.ir_drop.push(IrDropReport {
                net_name: net.name.clone(),
                rail_voltage_v: rail_v,
                current_a,
                trace_length_mm: total_len_mm,
                via_count: via_cnt,
                resistance_ohm: r_net,
                voltage_drop_mv: v_drop_mv,
                drop_pct,
                joule_loss_mw,
                exceeds_limit: exceeds,
            });
            if exceeds {
                push_diag(&mut si_diags, "SI-IRDROP", Severity::Warning, format!(
                        "DC IR-Drop on '{}' ({current_a:.2}A, L={total_len_mm:.1}mm, R={:.3}Ω): ΔV={v_drop_mv:.1}mV ({drop_pct:.2}% of {rail_v:.2}V, Ploss={joule_loss_mw:.1}mW)",
                        net.name, r_net
                    ));
            }
        }

        let layer_lbl = if has_inner { "inner" } else { "outer" };
        if dt_c > 20.0 {
            push_diag(&mut thermal, "THERM-002", Severity::Warning, format!(
                    "IPC-2221 trace thermal rise on net '{}' ({current_a:.2}A, w={width_mm:.2}mm, {layer_lbl}, {cu_oz:.1}oz): ΔT={dt_c:.1}°C > 20°C (recommend w >= {rec_10c:.2}mm for 10°C, {rec_20c:.2}mm for 20°C)",
                    net.name
                ));
        } else if dt_c > 10.0 {
            push_diag(&mut si_diags, "SI-003", Severity::Warning, format!(
                    "IPC-2221 trace ampacity notice on net '{}' ({current_a:.2}A, w={width_mm:.2}mm, {layer_lbl}, {cu_oz:.1}oz): ΔT={dt_c:.1}°C > 10°C (recommend w >= {rec_10c:.2}mm)",
                    net.name
                ));
        }
    }
    for nr in &si.nets {
        if let (Some(target), Some(dev)) = (nr.target_z_ohm, nr.deviation_pct)
            && dev.abs() > 15.0
        {
            let rec_str = nr
                .recommended_width_mm
                .map(|w| format!("; recommended trace width ≈ {w:.3}mm"))
                .unwrap_or_default();
            push_diag(&mut si_diags, "SI-001", Severity::Warning, format!(
                    "Net '{}' ({}) computed {:.1}Ω vs target {:.1}Ω ({:+.1}%){rec_str}",
                    nr.net_name, nr.topology, nr.computed_z_ohm, target, dev
                ));
        }
    }
    for dp in &si.diff_pairs {
        if dp.skew_mm > 3.5 {
            push_diag(&mut si_diags, "SI-002", Severity::Warning, format!(
                    "Diff pair '{}' ({}/{}) intra-pair skew {:.2}mm ({:.1}ps)",
                    dp.pair_name, dp.net_p, dp.net_n, dp.skew_mm, dp.skew_ps
                ));
        }
    }
    for ct in &si.crosstalk {
        if ct.violates_3w && ct.parallel_length_mm >= 4.0 && ct.crosstalk_pct >= 2.0 {
            push_diag(&mut si_diags, "SI-004", Severity::Warning, format!(
                    "3W Rule / Crosstalk ({}/{} on {}): {:.2}mm parallel run at {:.2}mm spacing (< 3W={:.2}mm), NEXT ≈ {:.1}% (Kb={:.2})",
                    ct.net_a,
                    ct.net_b,
                    ct.layer,
                    ct.parallel_length_mm,
                    ct.spacing_mm,
                    ct.min_3w_spacing_mm,
                    ct.crosstalk_pct,
                    ct.kb_ratio
                ));
        }
    }
    for pr in &si.post_route_si {
        if pr.exceeds_limit {
            push_diag(&mut si_diags, "SI-RING", Severity::Warning, format!(
                "Post-route SI ringing on '{}' (L={:.2}mm, Z0={:.1}Ω, Td={:.1}ps): overshoot {:.1}% > {:.1}% — add ~{:.0}Ω series source termination",
                pr.net_name, pr.length_mm, pr.z0_ohm, pr.td_ps, pr.overshoot_pct, pr.max_overshoot_pct, pr.recommended_series_r_ohm
            ));
        }
    }
    for bs in &si.bus_skew {
        if bs.exceeds_tol {
            let worst = bs
                .members
                .iter()
                .max_by(|a, b| a.add_length_mm.partial_cmp(&b.add_length_mm).unwrap_or(std::cmp::Ordering::Equal));
            let hint = worst
                .map(|m| format!("; shortest '{}' needs +{:.2}mm", m.net_name, m.add_length_mm))
                .unwrap_or_default();
            push_diag(&mut si_diags, "SI-SKEW", Severity::Warning, format!(
                "Bus length-match skew in '{}' ({:.2}mm / {:.1}ps > tol {:.2}mm){hint}",
                bs.group_name, bs.skew_mm, bs.skew_ps, bs.tol_mm
            ));
        }
    }
    for st in &si.stubs {
        if st.exceeds_limit {
            let fix = if st.kind == "via_stub" {
                "use backdrill or route on outer layers"
            } else {
                "trim stub or use daisy-chain routing"
            };
            push_diag(&mut si_diags, "SI-STUB", Severity::Warning, format!(
                "High-speed {} on '{}' ({}, L={:.2}mm, f_null={:.2}GHz at ({:.1},{:.1})mm) — {fix}",
                st.kind, st.net_name, st.layer, st.length_mm, st.f_null_ghz, st.x_mm, st.y_mm
            ));
        }
    }
    for rp in &si.return_path {
        if rp.exceeds_limit {
            push_diag(&mut si_diags, "SI-RET", Severity::Warning, format!(
                "Return-path split ({}) under '{}' on {} (cross={:.2}mm, detour={:.2}mm, ΔL≈{:.2}nH at ({:.1},{:.1})mm) — reroute around void or add stitching cap",
                rp.cause, rp.net_name, rp.layer, rp.cross_mm, rp.detour_mm, rp.delta_l_nh, rp.x_mm, rp.y_mm
            ));
        }
    }
    for dc in &si.diff_coupling {
        if dc.exceeds_limit {
            push_diag(&mut si_diags, "SI-DIFF", Severity::Warning, format!(
                "Diff pair '{}' ({}/{}) tight-coupling {:.1}% (<70%) or uncoupled run {:.2}mm (>5.0mm, target gap {:.2}mm) — keep traces closely coupled",
                dc.pair_name, dc.net_p, dc.net_n, dc.coupled_pct, dc.max_uncoupled_mm, dc.target_gap_mm
            ));
        }
    }
    for vi in &si.via_impedance {
        if vi.exceeds_limit {
            push_diag(&mut si_diags, "SI-VIA", Severity::Warning, format!(
                "High-speed via impedance mismatch on '{}' at ({:.1},{:.1})mm: Z_via={:.1}Ω vs {:.1}Ω ({:.1}% > 35%, |Γ|={:.2}, L={:.2}nH, C={:.2}pF) — optimize pad/antipad dimensions",
                vi.net_name, vi.x_mm, vi.y_mm, vi.z_via_ohm, vi.target_z0_ohm, vi.mismatch_pct, vi.gamma_mag, vi.l_via_nh, vi.c_via_pf
            ));
        }
    }

    // IPC-7525 solder-paste stencil aperture Area Ratio DFM audit (0.12mm stencil, 5% shrink, AR >= 0.66)
    let st_audit = crate::dfm::compute_stencil_audit(circuit);
    if st_audit.below_ipc7525_count > 0 {
        push_diag(&mut drc, "DFM-PASTE", Severity::Warning, format!(
                "IPC-7525 stencil area ratio < 0.66 on {} SMD pad(s) (worst {}: AR={:.3} at {:.2}mm stencil) — consider 0.10mm laser stencil",
                st_audit.below_ipc7525_count,
                st_audit.worst_pad_ref,
                st_audit.min_area_ratio,
                st_audit.stencil_thickness_mm
            ));
    }

    // Top vs Bottom copper balance warpage audit (`DFM-CU` when |F.Cu% - B.Cu%| > 20%)
    let cu_bal = crate::dfm::compute_copper_balance(board);
    if cu_bal.exceeds_limit {
        push_diag(&mut drc, "DFM-CU", Severity::Warning, format!(
            "Copper balance asymmetry |F.Cu {:.1}% - B.Cu {:.1}%| = {:.1}% > 20% — balance copper pours to prevent reflow warpage",
            cu_bal.top_copper_pct, cu_bal.bottom_copper_pct, cu_bal.imbalance_pct
        ));
    }

    // 2D steady-state board thermal conduction PDE solver (component + trace Joule I²R) & hotspot coupling audit (`THERM-003`)
    let mut thermal_map = solve_board_thermal_map_with_traces(circuit, board, &part_powers, &si.ir_drop);
    if autofix {
        let hot_des: Vec<String> = part_powers
            .iter()
            .filter(|pp| pp.power_w >= 0.25)
            .map(|pp| pp.designator.clone())
            .collect();
        if !hot_des.is_empty() || thermal_map.t_max_c > 85.0 {
            let prev_t = thermal_map.t_max_c;
            let added = crate::router::place_thermal_vias(
                circuit,
                board,
                if hot_des.is_empty() { None } else { Some(&hot_des) },
            );
            if added > 0 {
                generate_copper_pours(circuit, board);
                thermal_map = solve_board_thermal_map_with_traces(circuit, board, &part_powers, &si.ir_drop);
                autofix_attempts += 1;
                autofix_applied.push(format!(
                    "Thermal autofix: placed {added} GND thermal vias (Tmax {:.1}°C -> {:.1}°C)",
                    prev_t, thermal_map.t_max_c
                ));
            }
        }
    }
    if thermal_map.t_max_c > 85.0 {
        push_diag(&mut thermal, "THERM-003", Severity::Warning, format!(
            "Board-level coupled hotspot temperature {:.1}°C > 85.0°C at ({:.1},{:.1})mm (avg {:.1}°C, P={:.2}W) — spread hot parts or add thermal vias",
            thermal_map.t_max_c, thermal_map.hotspot_mm.0, thermal_map.hotspot_mm.1, thermal_map.t_avg_c, thermal_map.total_power_w
        ));
    }

    EvalReport {
        erc,
        drc,
        thermal,
        si_diags,
        si,
        derating,
        thermal_map,
        part_powers,
        total_power_w,
        autofix_attempts,
        autofix_applied,
    }
}

/// Standard IPC/EIA resistor rated power (Watts) by package footprint.
pub fn default_resistor_power_w(footprint: &str, is_tht: bool) -> f64 {
    let fp = footprint.to_ascii_lowercase();
    if fp.contains("0402") {
        0.0625
    } else if fp.contains("0603") {
        0.100
    } else if fp.contains("0805") {
        0.125
    } else if fp.contains("1206") {
        0.250
    } else if fp.contains("2512") {
        1.000
    } else if is_tht {
        0.250
    } else {
        0.125
    }
}

/// Standard MLCC / electrolytic capacitor default rated voltage (Volts) by package & value.
pub fn default_capacitor_voltage_v(footprint: &str, cap_f: Option<f64>) -> f64 {
    let fp = footprint.to_ascii_lowercase();
    let small = cap_f.is_some_and(|c| c <= 220e-9);
    if fp.contains("0402") {
        if small { 25.0 } else { 16.0 }
    } else if fp.contains("0603") {
        if small { 50.0 } else { 25.0 }
    } else if small {
        50.0
    } else {
        25.0
    }
}

/// Return `(v_peak, v_rms)` across pins 0 and 1 of `part_idx` from DC OP and any transient waveforms.
fn pin_pair_voltage_peak_and_rms(
    circuit: &Circuit,
    part_idx: usize,
    op: Option<&OpResult>,
    transients: &[TransientResult],
) -> Option<(f64, f64)> {
    let na = circuit.pin_net(part_idx, 0)?;
    let nb = circuit.pin_net(part_idx, 1)?;
    let name_a = &circuit.nets[na].name;
    let name_b = &circuit.nets[nb].name;
    let gnd_a = circuit.nets[na].is_ground;
    let gnd_b = circuit.nets[nb].is_ground;

    let mut v_peak = 0.0_f64;
    let mut v_rms = 0.0_f64;
    let mut found = false;
    if let Some(op_r) = op {
        let va = if gnd_a {
            0.0
        } else {
            op_r.node_voltages.get(name_a).copied().unwrap_or(0.0)
        };
        let vb = if gnd_b {
            0.0
        } else {
            op_r.node_voltages.get(name_b).copied().unwrap_or(0.0)
        };
        let dv = (va - vb).abs();
        v_peak = v_peak.max(dv);
        v_rms = v_rms.max(dv);
        found = true;
    }

    for tr in transients {
        let ta = if gnd_a { None } else { tr.traces.get(name_a) };
        let tb = if gnd_b { None } else { tr.traces.get(name_b) };
        let mut sum_sq = 0.0_f64;
        let mut n = 0usize;
        match (ta, tb, gnd_a, gnd_b) {
            (Some(va), Some(vb), _, _) => {
                for (&a, &b) in va.iter().zip(vb.iter()) {
                    let dv = (a - b).abs();
                    v_peak = v_peak.max(dv);
                    sum_sq += dv * dv;
                    n += 1;
                }
            }
            (Some(va), None, _, true) => {
                for &a in va {
                    let dv = a.abs();
                    v_peak = v_peak.max(dv);
                    sum_sq += dv * dv;
                    n += 1;
                }
            }
            (None, Some(vb), true, _) => {
                for &b in vb {
                    let dv = b.abs();
                    v_peak = v_peak.max(dv);
                    sum_sq += dv * dv;
                    n += 1;
                }
            }
            _ => {}
        }
        if n > 0 {
            v_rms = v_rms.max((sum_sq / (n as f64)).sqrt());
            found = true;
        }
    }
    found.then_some((v_peak, v_rms))
}

/// Audit component electrical stress derating (`DERATE-001`) across DC OP and transient peak envelopes:
/// - Resistors: package rated power (or explicit `p_rated`), Warning > 70%, Error > 100%
/// - Capacitors: package default voltage (or explicit `v_rated`), Warning > 80%, Error > 100%
/// - Explicit `i_rated` current check: Warning > 80%, Error > 100%
#[inline(never)]
pub fn audit_component_derating(
    circuit: &Circuit,
    op: Option<&OpResult>,
    transients: &[TransientResult],
) -> (DeratingSummary, Vec<Diagnostic>) {
    let mut items = Vec::new();
    let mut diags = Vec::new();
    let mut worst_des: Option<String> = None;
    let mut worst_pct = 0.0_f64;
    let mut compliant = true;

    for (pi, part) in circuit.parts.iter().enumerate() {
        let is_tht = part.spec.pins.iter().any(|p| p.drill.is_some());
        match part.spec.kind {
            PartKind::Resistor => {
                let r = part.numeric_value.unwrap_or(1000.0).max(1e-6);
                let mut p_actual = op
                    .and_then(|o| o.part_powers.iter().find(|pp| pp.designator == part.designator))
                    .map(|pp| pp.power_w)
                    .unwrap_or(0.0);
                if let Some((_, v_rms)) = pin_pair_voltage_peak_and_rms(circuit, pi, op, transients) {
                    p_actual = p_actual.max((v_rms * v_rms) / r);
                }
                let p_rated = part
                    .param("p_rated")
                    .unwrap_or_else(|| default_resistor_power_w(&part.spec.footprint_name, is_tht))
                    .max(1e-6);
                let pct = (p_actual / p_rated) * 100.0;
                let status = if pct > 100.0 {
                    compliant = false;
                    push_diag(&mut diags, "DERATE-001", Severity::Error, format!(
                        "Resistor {} ({}) power overload: {:.1}mW > 100% of rated {:.1}mW ({pct:.1}%)",
                        part.designator, part.spec.footprint_name, p_actual * 1000.0, p_rated * 1000.0
                    ));
                    "error"
                } else if pct > 70.0 {
                    compliant = false;
                    push_diag(&mut diags, "DERATE-001", Severity::Warning, format!(
                        "Resistor {} ({}) exceeds 70% power derating: {:.1}mW / {:.1}mW ({pct:.1}%)",
                        part.designator, part.spec.footprint_name, p_actual * 1000.0, p_rated * 1000.0
                    ));
                    "warning"
                } else {
                    "pass"
                };
                if pct > worst_pct {
                    worst_pct = pct;
                    worst_des = Some(part.designator.clone());
                }
                items.push(ComponentDerating {
                    designator: part.designator.clone(),
                    metric: "power_w".to_string(),
                    actual: p_actual,
                    rated: p_rated,
                    stress_pct: pct,
                    status: status.to_string(),
                });
            }
            PartKind::Capacitor => {
                let Some((vp, _)) = pin_pair_voltage_peak_and_rms(circuit, pi, op, transients) else {
                    continue;
                };
                let v_rated = part
                    .param("v_rated")
                    .unwrap_or_else(|| {
                        default_capacitor_voltage_v(&part.spec.footprint_name, part.numeric_value)
                    })
                    .max(0.1);
                let pct = (vp / v_rated) * 100.0;
                let status = if pct > 100.0 {
                    compliant = false;
                    push_diag(&mut diags, "DERATE-001", Severity::Error, format!(
                        "Capacitor {} ({}) overvoltage: {vp:.2}V > rated {v_rated:.1}V ({pct:.1}%)",
                        part.designator, part.spec.footprint_name
                    ));
                    "error"
                } else if pct > 80.0 {
                    compliant = false;
                    push_diag(&mut diags, "DERATE-001", Severity::Warning, format!(
                        "Capacitor {} ({}) exceeds 80% voltage derating: {vp:.2}V / {v_rated:.1}V ({pct:.1}%)",
                        part.designator, part.spec.footprint_name
                    ));
                    "warning"
                } else {
                    "pass"
                };
                if pct > worst_pct {
                    worst_pct = pct;
                    worst_des = Some(part.designator.clone());
                }
                items.push(ComponentDerating {
                    designator: part.designator.clone(),
                    metric: "voltage_v".to_string(),
                    actual: vp,
                    rated: v_rated,
                    stress_pct: pct,
                    status: status.to_string(),
                });
            }
            _ => {
                if let Some(i_rated) = part.param("i_rated")
                    && i_rated > 1e-6
                    && let Some(op_r) = op
                {
                    let mut i_peak = 0.0_f64;
                    if let Some(pp) = op_r.part_powers.iter().find(|p| p.designator == part.designator) {
                        i_peak = i_peak.max(pp.current_a.abs());
                    }
                    let ikey = format!("I({})", part.designator);
                    for tr in transients {
                        if let Some(vals) = tr.traces.get(&ikey) {
                            for &v in vals {
                                i_peak = i_peak.max(v.abs());
                            }
                        }
                    }
                    let pct = (i_peak / i_rated) * 100.0;
                    let status = if pct > 100.0 {
                        compliant = false;
                        push_diag(&mut diags, "DERATE-001", Severity::Error, format!(
                            "Part {} current overload: {i_peak:.3}A > rated {i_rated:.3}A ({pct:.1}%)",
                            part.designator
                        ));
                        "error"
                    } else if pct > 80.0 {
                        compliant = false;
                        push_diag(&mut diags, "DERATE-001", Severity::Warning, format!(
                            "Part {} exceeds 80% current derating: {i_peak:.3}A / {i_rated:.3}A ({pct:.1}%)",
                            part.designator
                        ));
                        "warning"
                    } else {
                        "pass"
                    };
                    if pct > worst_pct {
                        worst_pct = pct;
                        worst_des = Some(part.designator.clone());
                    }
                    items.push(ComponentDerating {
                        designator: part.designator.clone(),
                        metric: "current_a".to_string(),
                        actual: i_peak,
                        rated: i_rated,
                        stress_pct: pct,
                        status: status.to_string(),
                    });
                }
            }
        }
    }

    (
        DeratingSummary {
            items,
            worst_designator: worst_des,
            worst_stress_pct: worst_pct,
            compliant,
        },
        diags,
    )
}

/// Re-run component derating audit incorporating transient waveform peak envelopes from `sim`.
pub fn refresh_derating_with_sim(circuit: &Circuit, sim: &SimReport, eval: &mut EvalReport) {
    if sim.op.is_none() && sim.transients.is_empty() {
        return;
    }
    eval.thermal.retain(|d| d.code != "DERATE-001");
    let (der, diags) = audit_component_derating(circuit, sim.op.as_ref(), &sim.transients);
    eval.derating = der;
    eval.thermal.extend(diags);
}

/// Audit AC loop-stability margins (`SIM-STAB` when Phase Margin < 45°, Gain Margin < 6 dB,
/// or resonant peaking exceeds threshold). Honors explicit `stability` directives in `sim { ... }`.
pub fn audit_ac_stability(circuit: &Circuit, sim: &crate::spice::SimReport) -> Vec<Diagnostic> {
    let mut diags = Vec::new();
    let cfg = circuit.sim.analyses.iter().find_map(|a| {
        if let crate::circuit::AnalysisSpec::Stability {
            min_pm_deg,
            min_gm_db,
            max_peaking_db,
            output_net,
        } = a
        {
            Some((*min_pm_deg, *min_gm_db, *max_peaking_db, output_net.clone()))
        } else {
            None
        }
    });
    let (min_pm, min_gm, max_peak, target_net) =
        cfg.unwrap_or((45.0, 6.0, 6.0, None));

    for ac in &sim.ac {
        if let Some(ref tn) = target_net
            && !ac.output_net.eq_ignore_ascii_case(tn)
        {
            continue;
        }
        let st = &ac.stability;
        if let (Some(ugf), Some(pm)) = (st.unity_gain_hz, st.phase_margin_deg)
            && pm < min_pm
        {
            push_diag(&mut diags, "SIM-STAB", Severity::Warning, format!(
                    "Low phase margin on '{}': PM={pm:.1}° < {min_pm:.1}° at UGF={}",
                    ac.output_net,
                    crate::math::format_eng(ugf, "Hz")
                ));
        }
        if let (Some(f180), Some(gm)) = (st.phase_180_hz, st.gain_margin_db)
            && gm < min_gm
        {
            push_diag(&mut diags, "SIM-STAB", Severity::Warning, format!(
                    "Low gain margin on '{}': GM={gm:.1}dB < {min_gm:.1}dB at f180={}",
                    ac.output_net,
                    crate::math::format_eng(f180, "Hz")
                ));
        }
        if st.resonant_peaking_db > max_peak {
            push_diag(&mut diags, "SIM-STAB", Severity::Warning, format!(
                    "Excessive resonant peaking on '{}': +{:.2}dB > +{max_peak:.1}dB (underdamped response)",
                    ac.output_net, st.resonant_peaking_db
                ));
        }
        let peak_lim = ac.max_peak_db.unwrap_or(3.0);
        let is_lowpass_like = ac.passband_db > -20.0;
        if ac.peaking_db > peak_lim && (ac.max_peak_db.is_some() || is_lowpass_like) {
            let q_s = ac.q_factor.map(|q| format!(", Q={q:.2}")).unwrap_or_default();
            push_diag(&mut diags, "SIM-PEAK", Severity::Warning, format!(
                "Underdamped AC resonance peak on '{}': +{:.2}dB > +{peak_lim:.1}dB at f0={}{q_s} — add series/parallel damping resistor",
                ac.output_net,
                ac.peaking_db,
                crate::math::format_eng(ac.peak_freq_hz, "Hz")
            ));
        }
    }
    diags
}

/// Audit PDN power-rail target impedance spectrum (`SI-PDN` when `Z_max > Z_target` or anti-resonance peaks exceed target).
pub fn audit_pdn_impedance(sim: &crate::spice::SimReport) -> Vec<Diagnostic> {
    let mut diags = Vec::new();
    for pdn in &sim.pdn {
        if pdn.exceeds_target {
            let ar_note = pdn
                .anti_resonances
                .first()
                .map(|(fa, za)| {
                    format!(
                        "; anti-resonance peak {:.3}Ω @ {}",
                        za,
                        crate::math::format_eng(*fa, "Hz")
                    )
                })
                .unwrap_or_default();
            push_diag(&mut diags, "SI-PDN", Severity::Warning, format!(
                    "PDN impedance on '{}' exceeds target: Z_max={:.3}Ω > {:.3}Ω @ {}{ar_note}",
                    pdn.rail_net,
                    pdn.z_max_ohm,
                    pdn.z_target_ohm,
                    crate::math::format_eng(pdn.f_max_hz, "Hz")
                ));
        }
    }
    for p in &sim.psrr {
        if !p.meets_spec {
            push_diag(&mut diags, "SIM-PSRR", Severity::Warning, format!(
                "PSRR({} -> {}) below spec: min={:.2}dB < {:.1}dB @ {}",
                p.supply_net,
                p.output_net,
                p.min_psrr_db,
                p.min_db_spec,
                crate::math::format_eng(p.f_min_psrr_hz, "Hz")
            ));
        }
    }
    for sp in &sim.sparams {
        if !sp.unconditionally_stable {
            push_diag(&mut diags, "SIM-RFSTAB", Severity::Warning, format!(
                "RF 2-port ({} -> {}) potentially unstable: min Rollett K={:.3}, max |Δ|={:.3} (requires K > 1 and |Δ| < 1)",
                sp.port1_net, sp.port2_net, sp.min_rollett_k, sp.max_delta_mag
            ));
        }
    }
    for eff in &sim.efficiency {
        if !eff.meets_spec {
            push_diag(&mut diags, "SIM-EFF", Severity::Warning, format!(
                "Power conversion efficiency ({} -> {}) = {:.2}% < spec {:.1}% (Pin={:.3}W, Pout={:.3}W, Ploss={:.3}W)",
                eff.input_source, eff.load_part, eff.efficiency_pct, eff.min_eff_pct, eff.p_in_w, eff.p_out_w, eff.p_loss_w
            ));
        }
    }
    for eye in &sim.eye {
        if !eye.meets_spec {
            push_diag(&mut diags, "SI-EYE", Severity::Warning, format!(
                "Eye diagram margin failure on '{}' @ {}bps: height {:.1}% ({:.3}V) < min {:.1}% (width={:.2}UI, jitter={:.0}ps)",
                eye.output_net,
                crate::math::format_eng(eye.bitrate_bps, ""),
                eye.eye_height_pct,
                eye.eye_height_v,
                eye.min_eye_pct,
                eye.eye_width_ui,
                eye.jitter_pp_ps
            ));
        }
    }
    for inr in &sim.inrush {
        if !inr.meets_spec {
            push_diag(&mut diags, "SIM-INRUSH", Severity::Warning, format!(
                "Power-up inrush on '{}' exceeded limit: I_peak={:.3}A (max {:.2}A) @ {}, I²t={:.5}A²s, Q={:.3}mC — add soft-start ramp or NTC limiter",
                inr.source_name,
                inr.i_peak_a,
                inr.max_i_a,
                crate::math::format_eng(inr.t_peak_s, "s"),
                inr.i2t_a2s,
                inr.charge_c * 1e3
            ));
        }
    }
    for pq in &sim.power_quality {
        if !pq.meets_spec {
            push_diag(&mut diags, "SIM-PF", Severity::Warning, format!(
                "AC power quality on '{}' @ {:.1}Hz out of spec: PF={:.3} (min {:.2}), THD_I={:.1}% (max {:.1}%), P={:.2}W, S={:.2}VA — add PFC or reactive compensation",
                pq.source_name, pq.freq_hz, pq.power_factor, pq.min_pf, pq.thd_i_pct, pq.max_thd_pct, pq.real_power_w, pq.apparent_power_va
            ));
        }
    }
    diags.extend(audit_mc_yield(sim));
    diags
}

/// Cross-audit Onderdonk copper trace fusing `I²t_melt` against simulated `inrush` energy (`DFM-FUSE`).
#[inline(never)]
pub fn audit_trace_fusing(
    circuit: &Circuit,
    board: &PcbBoard,
    sim: &crate::spice::SimReport,
) -> Vec<Diagnostic> {
    let mut diags = Vec::new();
    if sim.inrush.is_empty() {
        return diags;
    }
    let t_mm = circuit.board.copper_thickness_mm();
    for inr in &sim.inrush {
        let Some(src) = circuit.sim.sources.iter().find(|s| {
            s.name.eq_ignore_ascii_case(&inr.source_name)
                || format!("V_{}", s.pos_net).eq_ignore_ascii_case(&inr.source_name)
        }) else {
            continue;
        };
        let Some((ni, net)) = circuit.find_net(&src.pos_net) else {
            continue;
        };
        if net.is_ground {
            continue;
        }
        let min_w = board
            .traces
            .iter()
            .filter(|tr| tr.net_idx == ni)
            .map(|tr| tr.width)
            .reduce(f64::min)
            .unwrap_or_else(|| net.trace_width(&circuit.board.rules));
        let i2t_melt = crate::dfm::onderdonk_i2t_melt(min_w, t_mm, 25.0);
        if i2t_melt < 2.0 * inr.i2t_a2s {
            push_diag(&mut diags, "DFM-FUSE", Severity::Error, format!(
                "Copper trace fusing risk on '{}' (w={min_w:.2}mm): Onderdonk I²t_melt={i2t_melt:.4}A²s < 2×inrush {:.4}A²s (10ms fuse={:.1}A) — widen power trace or add soft-start",
                net.name,
                inr.i2t_a2s,
                (i2t_melt / 0.01).sqrt()
            ));
        }
    }
    diags
}

/// Audit bidirectional electro-thermal co-simulation for thermal runaway (`THERM-RUNAWAY`).
pub fn audit_electro_thermal(sim: &crate::spice::SimReport) -> Vec<Diagnostic> {
    let mut diags = Vec::new();
    if let Some(et) = &sim.electro_thermal
        && et.runaway
    {
        push_diag(&mut diags, "THERM-RUNAWAY", Severity::Error, format!(
            "Electro-thermal runaway detected after {} iter(s): peak T {:.1}°C -> {:.1}°C (limit {:.1}°C, P {:.3}W -> {:.3}W) — add thermal derating or current limiting",
            et.iterations, et.initial_t_max_c, et.final_t_max_c, et.runaway_limit_c, et.initial_total_power_w, et.final_total_power_w
        ));
    }
    diags
}

/// Run coupled SPICE <-> 2D thermal PDE co-simulation on the routed board when `electro_thermal` is configured,
/// refreshing `sim.electro_thermal`, `eval.thermal_map`, and `THERM-RUNAWAY` diagnostics.
pub fn run_coupled_electro_thermal(
    circuit: &Circuit,
    board: &PcbBoard,
    sim: &mut crate::spice::SimReport,
    eval: &mut EvalReport,
) {
    if let Some(crate::circuit::AnalysisSpec::ElectroThermal {
        max_iter,
        tol_c,
        runaway_c,
    }) = circuit
        .sim
        .analyses
        .iter()
        .find(|a| matches!(a, crate::circuit::AnalysisSpec::ElectroThermal { .. }))
        && let Ok((et, tm, op)) = crate::spice::run_electro_thermal_cosim(
            circuit,
            board,
            &eval.si.ir_drop,
            *max_iter,
            *tol_c,
            *runaway_c,
        )
    {
        eval.thermal_map = tm;
        eval.total_power_w = op.total_power_w;
        sim.electro_thermal = Some(et);
        eval.thermal.extend(audit_electro_thermal(sim));
    }
}

/// Audit Monte Carlo manufacturing yield and Six-Sigma process capability (`SIM-YIELD` when Yield < 99% or Cpk < 1.33).
pub fn audit_mc_yield(sim: &crate::spice::SimReport) -> Vec<Diagnostic> {
    let mut diags = Vec::new();
    for mc in &sim.monte_carlo {
        for ys in &mc.yields {
            let low_cpk = ys.cpk.is_some_and(|c| c < 1.33);
            if ys.yield_pct < 99.0 || low_cpk {
                let cpk_s = ys.cpk.map(|c| format!("{c:.2}")).unwrap_or_else(|| "N/A".to_string());
                push_diag(&mut diags, "SIM-YIELD", Severity::Warning, format!(
                    "Monte Carlo yield/Cpk below Six-Sigma target on '{}': yield={:.1}% (<99%) or Cpk={cpk_s} (<1.33), mean={:.4}, sigma={:.4}",
                    ys.metric, ys.yield_pct, ys.mean, ys.std_dev
                ));
            }
        }
    }
    diags
}

fn segment_enters_rect_interior(a: Point, b: Point, r: Rect) -> bool {
    let eps = 1e-4;
    if r.width() <= 2.0 * eps || r.height() <= 2.0 * eps {
        return false;
    }
    let min_x = r.min_x + eps;
    let max_x = r.max_x - eps;
    let min_y = r.min_y + eps;
    let max_y = r.max_y - eps;
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let mut t0 = 0.0_f64;
    let mut t1 = 1.0_f64;
    for (p, q) in [
        (-dx, a.x - min_x),
        (dx, max_x - a.x),
        (-dy, a.y - min_y),
        (dy, max_y - a.y),
    ] {
        if p.abs() < 1e-12 {
            if q <= 0.0 {
                return false;
            }
        } else {
            let t = q / p;
            if p < 0.0 {
                if t > t1 {
                    return false;
                }
                if t > t0 {
                    t0 = t;
                }
            } else {
                if t < t0 {
                    return false;
                }
                if t < t1 {
                    t1 = t;
                }
            }
        }
    }
    t1 > t0 + 1e-6
}

/// Shortest surface creepage distance between `pa` and `pb` routing around a physical board cutout slot.
pub fn compute_hv_creepage_mm(pa: Point, pb: Point, cutouts: &[crate::circuit::BoardCutout]) -> f64 {
    let direct = pa.dist(pb);
    let mut best = direct;
    for co in cutouts {
        let r = co.rect;
        if r.width().min(r.height()) < 0.3 || !segment_enters_rect_interior(pa, pb, r) {
            continue;
        }
        let pts = [
            pa,
            Point::new(r.min_x, r.min_y),
            Point::new(r.max_x, r.min_y),
            Point::new(r.max_x, r.max_y),
            Point::new(r.min_x, r.max_y),
            pb,
        ];
        let mut d = [[f64::INFINITY; 6]; 6];
        for i in 0..6 {
            d[i][i] = 0.0;
            for j in (i + 1)..6 {
                if !segment_enters_rect_interior(pts[i], pts[j], r) {
                    let w = pts[i].dist(pts[j]);
                    d[i][j] = w;
                    d[j][i] = w;
                }
            }
        }
        for k in 0..6 {
            for i in 0..6 {
                for j in 0..6 {
                    let cand = d[i][k] + d[k][j];
                    if cand < d[i][j] {
                        d[i][j] = cand;
                    }
                }
            }
        }
        if d[0][5].is_finite() {
            best = best.max(d[0][5]);
        }
    }
    best
}

fn closest_pt_on_seg(p: Point, a: Point, b: Point) -> Point {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let l2 = dx * dx + dy * dy;
    if l2 < 1e-12 {
        return a;
    }
    let t = (((p.x - a.x) * dx + (p.y - a.y) * dy) / l2).clamp(0.0, 1.0);
    Point::new(a.x + t * dx, a.y + t * dy)
}

fn closest_pts_segments(a0: Point, a1: Point, b0: Point, b1: Point) -> (Point, Point) {
    let cands = [
        (a0, closest_pt_on_seg(a0, b0, b1)),
        (a1, closest_pt_on_seg(a1, b0, b1)),
        (closest_pt_on_seg(b0, a0, a1), b0),
        (closest_pt_on_seg(b1, a0, a1), b1),
    ];
    let mut best = cands[0];
    let mut best_d = best.0.dist(best.1);
    for cand in cands.iter().skip(1) {
        let d = cand.0.dist(cand.1);
        if d < best_d {
            best_d = d;
            best = *cand;
        }
    }
    best
}

fn closest_pt_on_rect(p: Point, r: Rect) -> Point {
    Point::new(p.x.clamp(r.min_x, r.max_x), p.y.clamp(r.min_y, r.max_y))
}

fn effective_hv_gap_mm(
    pa: Point,
    pb: Point,
    air_gap: f64,
    margin_sub: f64,
    req: f64,
    cutouts: &[crate::circuit::BoardCutout],
) -> f64 {
    if cutouts.is_empty() || air_gap >= req - 1e-3 || air_gap < 0.50 * req {
        return air_gap;
    }
    (compute_hv_creepage_mm(pa, pb, cutouts) - margin_sub).max(air_gap)
}

/// IPC-2221B Voltage-Aware High-Voltage Clearance & Cutout-Aware Creepage DRC (`DRC-HV`):
/// Checks all same-layer copper pairs whose DC voltage difference requires wider clearance than nominal rules.
pub fn run_hv_clearance_drc(
    circuit: &Circuit,
    board: &PcbBoard,
    op_voltages: &BTreeMap<String, f64>,
) -> Vec<Diagnostic> {
    let base_clr = circuit.board.rules.clearance_mm;
    let net_v: Vec<f64> = circuit
        .nets
        .iter()
        .map(|n| {
            if n.is_ground {
                0.0
            } else {
                op_voltages.get(&n.name).copied().unwrap_or(0.0)
            }
        })
        .collect();

    // Fast path: if max pairwise voltage difference requires <= base_clr, skip geometry scan
    let mut v_min = 0.0_f64;
    let mut v_max = 0.0_f64;
    for &v in &net_v {
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }
    if ipc2221b_min_clearance_mm(v_max - v_min) <= base_clr + 1e-4 {
        return Vec::new();
    }

    let cutouts = &circuit.board.cutouts;
    // Track worst clearance violation per ordered net pair `(min_ni, max_ni) -> (dv, actual_mm, req_mm)`
    type HvPairEntry = ((usize, usize), (f64, f64, f64));
    let mut worst: Vec<HvPairEntry> = Vec::new();
    let mut record = |na: usize, nb: usize, pa: Point, pb: Point, air_mm: f64, margin_sub: f64| {
        if na == nb || na >= net_v.len() || nb >= net_v.len() {
            return;
        }
        let dv = (net_v[na] - net_v[nb]).abs();
        let req = ipc2221b_min_clearance_mm(dv);
        if req <= base_clr + 1e-4 {
            return;
        }
        let eff_mm = effective_hv_gap_mm(pa, pb, air_mm, margin_sub, req, cutouts);
        if eff_mm >= req - 1e-3 {
            return;
        }
        let key = if na < nb { (na, nb) } else { (nb, na) };
        if let Some((_, entry)) = worst.iter_mut().find(|(k, _)| *k == key) {
            if eff_mm < entry.1 {
                *entry = (dv, eff_mm, req);
            }
        } else {
            worst.push((key, (dv, eff_mm, req)));
        }
    };

    // 1. Same-layer trace-to-trace pairs
    for i in 0..board.traces.len() {
        let a = &board.traces[i];
        let a0 = Point::new(a.x0, a.y0);
        let a1 = Point::new(a.x1, a.y1);
        for b in board.traces.iter().skip(i + 1) {
            if a.layer != b.layer || a.net_idx == b.net_idx {
                continue;
            }
            let b0 = Point::new(b.x0, b.y0);
            let b1 = Point::new(b.x1, b.y1);
            let m = 0.5 * (a.width + b.width);
            let d = (segment_to_segment_dist(a0, a1, b0, b1) - m).max(0.0);
            let (pa, pb) = closest_pts_segments(a0, a1, b0, b1);
            record(a.net_idx, b.net_idx, pa, pb, d, m);
        }
    }

    // 2. Same-layer pad-to-pad pairs
    for i in 0..board.pads.len() {
        let pa = &board.pads[i];
        let Some(na) = pa.net_idx else { continue };
        let ra = pa.rect();
        for pb in board.pads.iter().skip(i + 1) {
            let Some(nb) = pb.net_idx else { continue };
            if na == nb {
                continue;
            }
            let share_layer = pa.is_through_hole()
                || pb.is_through_hole()
                || pa.on_bottom == pb.on_bottom;
            if share_layer {
                let rb = pb.rect();
                let qa = closest_pt_on_rect(Point::new(pb.x, pb.y), ra);
                let qb = closest_pt_on_rect(qa, rb);
                record(na, nb, qa, qb, ra.dist_to_rect(rb), 0.0);
            }
        }
    }

    // 3. Same-layer trace-to-pad pairs
    for tr in &board.traces {
        let p0 = Point::new(tr.x0, tr.y0);
        let p1 = Point::new(tr.x1, tr.y1);
        let m = 0.5 * tr.width;
        for pad in &board.pads {
            let Some(pn) = pad.net_idx else { continue };
            if pn == tr.net_idx || !pad.on_layer(tr.layer) {
                continue;
            }
            let r = pad.rect();
            let d = (segment_to_rect_dist(p0, p1, r) - m).max(0.0);
            let pt = closest_pt_on_seg(Point::new(pad.x, pad.y), p0, p1);
            let pr = closest_pt_on_rect(pt, r);
            record(tr.net_idx, pn, pt, pr, d, m);
        }
    }

    worst
        .into_iter()
        .map(|((na, nb), (dv, actual, req))| Diagnostic {
            code: "DRC-HV".to_string(),
            severity: Severity::Error,
            message: format!(
                "IPC-2221B high-voltage clearance violation ({}/{} ΔV={dv:.1}V): copper gap {actual:.3}mm < required {req:.2}mm",
                circuit.nets[na].name, circuit.nets[nb].name
            ),
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::parse_kirch;

    #[test]
    fn test_erc_catches_short_and_missing_led_resistor() {
        let bad = r#"
            parts {
                U1: ldo_sot223 = AMS1117-3.3
                LED1: led_0603 = red
            }
            nets {
                VIN { U1.IN }
                GND { U1.GND, U1.OUT, LED1.K }
                V5  { LED1.A }
            }
            sim { supply V5 = dc(5V) }
        "#;
        let c = parse_kirch(bad).unwrap();
        let erc = run_erc(&c);
        assert!(erc.iter().any(|d| d.code == "ERC-003"), "expected power-to-ground short error");
        assert!(erc.iter().any(|d| d.code == "ERC-006"), "expected LED missing current resistor error");
    }

    #[test]
    fn test_drc_zero_violations_on_clean_board() {
        let dsl = r#"
            board "Clean DRC" { size: 46mm x 30mm; layers: 2 }
            parts {
                J1: usb_c_power @ (5.5mm, 15mm, 0deg)
                R1: res_0603 = 1k
                LED1: led_0603 = green
                C1: cap_0805 = 10uF
            }
            nets {
                VBUS { J1.VBUS, R1.1, C1.1 } @power(width=0.5mm)
                LEDA { R1.2, LED1.A }
                GND  { J1.GND, LED1.K, C1.2 } @pour
            }
            sim { supply VBUS = dc(5V); op }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let mut board = auto_place_pcb(&c, 0);
        route_pcb(&c, &mut board, 6);
        generate_copper_pours(&c, &mut board);
        place_silkscreen_labels(&c, &mut board);
        let eval = evaluate_hardware(&c, &mut board, true);
        assert_eq!(eval.erc_errors(), 0, "unexpected ERC errors: {:?}", eval.erc);
        assert_eq!(eval.drc_errors(), 0, "unexpected DRC errors: {:?}", eval.drc);
        assert!(eval.total_power_w > 0.005);
    }
}
