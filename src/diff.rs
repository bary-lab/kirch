//! Semantic Hardware Revision Diff engine (`kirch diff <old.kirch> <new.kirch> [--json]`).
//! Compares board stackup/rules, BOM parts, netlist pin topology, and SPICE DC OP / AC simulation deltas.

use std::collections::BTreeMap;
use std::fmt::Write as FmtWrite;

use crate::circuit::{Circuit, NetClass};
use crate::json::Json;
use crate::math::format_eng;
use crate::spice::run_all_simulations;

#[derive(Debug, Clone)]
pub struct BoardDiff {
    pub field: String,
    pub old_val: String,
    pub new_val: String,
}

#[derive(Debug, Clone)]
pub struct PartChange {
    pub designator: String,
    pub old_type: String,
    pub new_type: String,
    pub old_value: String,
    pub new_value: String,
    pub old_footprint: String,
    pub new_footprint: String,
    pub old_pos: Option<(f64, f64, f64)>,
    pub new_pos: Option<(f64, f64, f64)>,
}

#[derive(Debug, Clone)]
pub struct NetChange {
    pub name: String,
    pub pins_added: Vec<String>,
    pub pins_removed: Vec<String>,
    pub class_changed: Option<(String, String)>,
}

#[derive(Debug, Clone)]
pub struct SimDelta {
    /// `(net_name, old_v, new_v, delta_v)`
    pub node_deltas_v: Vec<(String, f64, f64, f64)>,
    pub power_old_mw: f64,
    pub power_new_mw: f64,
    pub power_delta_mw: f64,
    /// `(output_net, old_fc_hz, new_fc_hz, delta_fc_hz)`
    pub ac_cutoff_deltas_hz: Vec<(String, f64, f64, f64)>,
}

#[derive(Debug, Clone)]
pub struct HardwareDiff {
    pub old_board: String,
    pub new_board: String,
    pub board_changes: Vec<BoardDiff>,
    pub parts_added: Vec<String>,
    pub parts_removed: Vec<String>,
    pub parts_changed: Vec<PartChange>,
    pub nets_added: Vec<String>,
    pub nets_removed: Vec<String>,
    pub nets_changed: Vec<NetChange>,
    pub sim_delta: Option<SimDelta>,
}

impl HardwareDiff {
    pub fn has_changes(&self) -> bool {
        !self.board_changes.is_empty()
            || !self.parts_added.is_empty()
            || !self.parts_removed.is_empty()
            || !self.parts_changed.is_empty()
            || !self.nets_added.is_empty()
            || !self.nets_removed.is_empty()
            || !self.nets_changed.is_empty()
            || self.sim_delta.as_ref().is_some_and(|s| {
                !s.node_deltas_v.is_empty()
                    || s.power_delta_mw.abs() > 0.01
                    || !s.ac_cutoff_deltas_hz.is_empty()
            })
    }
}

fn net_class_desc(cls: &NetClass, z: Option<f64>) -> String {
    let base = match cls {
        NetClass::Signal => "signal".to_string(),
        NetClass::Power { width_mm } => format!("power({width_mm:.2}mm)"),
        NetClass::DiffPair { pair, width_mm, gap_mm } => {
            format!("diff({pair}, w={width_mm:.2}mm, g={gap_mm:.2}mm)")
        }
    };
    if let Some(z0) = z {
        format!("{base}@{z0:.0}ohm")
    } else {
        base
    }
}

fn pos_changed(a: Option<(f64, f64, f64)>, b: Option<(f64, f64, f64)>) -> bool {
    match (a, b) {
        (None, None) => false,
        (Some((ax, ay, ar)), Some((bx, by, br))) => {
            (ax - bx).abs() > 1e-3 || (ay - by).abs() > 1e-3 || (ar - br).abs() > 1e-2
        }
        _ => true,
    }
}

/// Compute a semantic revision diff between two compiled `Circuit` IRs (board, parts, nets, and SPICE deltas).
pub fn diff_circuits(old: &Circuit, new: &Circuit) -> HardwareDiff {
    // 1. Board stackup & design rule diff
    let mut board_changes = Vec::new();
    let mut push_f = |field: &str, ov: String, nv: String| {
        if ov != nv {
            board_changes.push(BoardDiff {
                field: field.to_string(),
                old_val: ov,
                new_val: nv,
            });
        }
    };
    push_f(
        "size",
        format!("{:.1}x{:.1}mm", old.board.width_mm, old.board.height_mm),
        format!("{:.1}x{:.1}mm", new.board.width_mm, new.board.height_mm),
    );
    push_f("layers", format!("{}L", old.board.layers), format!("{}L", new.board.layers));
    push_f("mask", old.board.mask.as_str().to_string(), new.board.mask.as_str().to_string());
    push_f(
        "thickness",
        format!("{:.2}mm", old.board.thickness_mm),
        format!("{:.2}mm", new.board.thickness_mm),
    );
    push_f(
        "substrate_er",
        format!("{:.2}", old.board.substrate_er),
        format!("{:.2}", new.board.substrate_er),
    );
    push_f(
        "copper_oz",
        format!("{:.2}oz", old.board.copper_oz),
        format!("{:.2}oz", new.board.copper_oz),
    );
    push_f(
        "rules.trace",
        format!("{:.2}mm", old.board.rules.trace_mm),
        format!("{:.2}mm", new.board.rules.trace_mm),
    );
    push_f(
        "rules.clearance",
        format!("{:.2}mm", old.board.rules.clearance_mm),
        format!("{:.2}mm", new.board.rules.clearance_mm),
    );
    push_f(
        "keepouts",
        old.board.keepouts.len().to_string(),
        new.board.keepouts.len().to_string(),
    );

    // 2. Parts diff keyed by uppercase designator
    let old_parts: BTreeMap<String, usize> = old
        .parts
        .iter()
        .enumerate()
        .map(|(i, p)| (p.designator.to_ascii_uppercase(), i))
        .collect();
    let new_parts: BTreeMap<String, usize> = new
        .parts
        .iter()
        .enumerate()
        .map(|(i, p)| (p.designator.to_ascii_uppercase(), i))
        .collect();

    let mut parts_added = Vec::new();
    let mut parts_removed = Vec::new();
    let mut parts_changed = Vec::new();

    for (k, &ni) in &new_parts {
        let np = &new.parts[ni];
        if let Some(&oi) = old_parts.get(k) {
            let op = &old.parts[oi];
            let changed = op.spec.type_name != np.spec.type_name
                || op.value_str != np.value_str
                || op.spec.footprint_name != np.spec.footprint_name
                || pos_changed(op.fixed_placement, np.fixed_placement)
                || op.params != np.params;
            if changed {
                parts_changed.push(PartChange {
                    designator: np.designator.clone(),
                    old_type: op.spec.type_name.clone(),
                    new_type: np.spec.type_name.clone(),
                    old_value: op.value_str.clone(),
                    new_value: np.value_str.clone(),
                    old_footprint: op.spec.footprint_name.clone(),
                    new_footprint: np.spec.footprint_name.clone(),
                    old_pos: op.fixed_placement,
                    new_pos: np.fixed_placement,
                });
            }
        } else {
            parts_added.push(format!("{} ({} = {})", np.designator, np.spec.type_name, np.value_str));
        }
    }
    for (k, &oi) in &old_parts {
        if !new_parts.contains_key(k) {
            let op = &old.parts[oi];
            parts_removed.push(format!("{} ({} = {})", op.designator, op.spec.type_name, op.value_str));
        }
    }

    // 3. Nets topology diff
    let net_pins_list = |c: &Circuit| -> Vec<(String, String, Vec<String>, String)> {
        let mut out = Vec::with_capacity(c.nets.len());
        for net in &c.nets {
            let mut pins = Vec::new();
            for pr in &net.pins {
                let p = &c.parts[pr.part_idx];
                let pin_name = &p.spec.pins[pr.pin_idx].name;
                let s = format!("{}.{}", p.designator, pin_name);
                if !pins.contains(&s) {
                    pins.push(s);
                }
            }
            crate::math::compact_sort(&mut pins);
            out.push((
                net.name.to_ascii_uppercase(),
                net.name.clone(),
                pins,
                net_class_desc(&net.class, net.target_impedance_ohm),
            ));
        }
        crate::math::compact_sort_by(&mut out, |a, b| a.0.cmp(&b.0));
        out
    };

    let old_nets = net_pins_list(old);
    let new_nets = net_pins_list(new);

    let mut nets_added = Vec::new();
    let mut nets_removed = Vec::new();
    let mut nets_changed = Vec::new();

    for (k, nname, npins, ncls) in &new_nets {
        if let Some((_, _, opins, ocls)) = old_nets.iter().find(|(ok, _, _, _)| ok == k) {
            let pins_added: Vec<String> = npins.iter().filter(|p| !opins.contains(p)).cloned().collect();
            let pins_removed: Vec<String> = opins.iter().filter(|p| !npins.contains(p)).cloned().collect();
            let class_changed = if ocls != ncls {
                Some((ocls.clone(), ncls.clone()))
            } else {
                None
            };
            if !pins_added.is_empty() || !pins_removed.is_empty() || class_changed.is_some() {
                nets_changed.push(NetChange {
                    name: nname.clone(),
                    pins_added,
                    pins_removed,
                    class_changed,
                });
            }
        } else {
            nets_added.push(nname.clone());
        }
    }
    for (k, oname, _, _) in &old_nets {
        if !new_nets.iter().any(|(nk, _, _, _)| nk == k) {
            nets_removed.push(oname.clone());
        }
    }

    // 4. SPICE electrical simulation delta (DC OP voltages, total power, AC -3dB cutoff)
    let sim_delta = if let (Ok(s_old), Ok(s_new)) = (run_all_simulations(old), run_all_simulations(new)) {
        let mut node_deltas_v = Vec::new();
        let mut power_old_mw = 0.0;
        let mut power_new_mw = 0.0;

        if let (Some(op_o), Some(op_n)) = (&s_old.op, &s_new.op) {
            power_old_mw = op_o.total_power_w * 1000.0;
            power_new_mw = op_n.total_power_w * 1000.0;
            for (net, &vn) in &op_n.node_voltages {
                if net.eq_ignore_ascii_case("GND") {
                    continue;
                }
                if let Some((_, &vo)) = op_o
                    .node_voltages
                    .iter()
                    .find(|(k, _)| k.eq_ignore_ascii_case(net))
                {
                    let dv = vn - vo;
                    if dv.abs() > 1e-4 {
                        node_deltas_v.push((net.clone(), vo, vn, dv));
                    }
                }
            }
        }

        let mut ac_cutoff_deltas_hz = Vec::new();
        for ac_n in &s_new.ac {
            if let Some(fc_n) = ac_n.cutoff_3db_hz
                && let Some(ac_o) = s_old
                    .ac
                    .iter()
                    .find(|a| a.output_net.eq_ignore_ascii_case(&ac_n.output_net))
                && let Some(fc_o) = ac_o.cutoff_3db_hz
                && (fc_n - fc_o).abs() > 0.05
            {
                ac_cutoff_deltas_hz.push((ac_n.output_net.clone(), fc_o, fc_n, fc_n - fc_o));
            }
        }

        if s_old.op.is_some() || s_new.op.is_some() || !ac_cutoff_deltas_hz.is_empty() {
            Some(SimDelta {
                node_deltas_v,
                power_old_mw,
                power_new_mw,
                power_delta_mw: power_new_mw - power_old_mw,
                ac_cutoff_deltas_hz,
            })
        } else {
            None
        }
    } else {
        None
    };

    HardwareDiff {
        old_board: old.board.name.clone(),
        new_board: new.board.name.clone(),
        board_changes,
        parts_added,
        parts_removed,
        parts_changed,
        nets_added,
        nets_removed,
        nets_changed,
        sim_delta,
    }
}

/// Format a human-readable terminal diff report for PR reviews and CLI output.
pub fn format_diff_text(d: &HardwareDiff) -> String {
    let mut s = String::new();
    let _ = writeln!(s, "=== kirch diff: '{}' -> '{}' ===", d.old_board, d.new_board);
    if !d.has_changes() {
        let _ = writeln!(s, "No hardware or electrical differences detected.");
        return s;
    }

    if !d.board_changes.is_empty() {
        let _ = writeln!(s, "Board / Stackup Changes:");
        for b in &d.board_changes {
            let _ = writeln!(s, "  ~ {}: {} -> {}", b.field, b.old_val, b.new_val);
        }
    }
    if !d.parts_added.is_empty() || !d.parts_removed.is_empty() || !d.parts_changed.is_empty() {
        let _ = writeln!(s, "Part Changes:");
        for p in &d.parts_added {
            let _ = writeln!(s, "  + {p}");
        }
        for p in &d.parts_removed {
            let _ = writeln!(s, "  - {p}");
        }
        for p in &d.parts_changed {
            let _ = writeln!(
                s,
                "  ~ {}: {} ({}) -> {} ({})",
                p.designator, p.old_value, p.old_footprint, p.new_value, p.new_footprint
            );
        }
    }
    if !d.nets_added.is_empty() || !d.nets_removed.is_empty() || !d.nets_changed.is_empty() {
        let _ = writeln!(s, "Netlist Changes:");
        for n in &d.nets_added {
            let _ = writeln!(s, "  + net {n}");
        }
        for n in &d.nets_removed {
            let _ = writeln!(s, "  - net {n}");
        }
        for n in &d.nets_changed {
            let mut details = Vec::new();
            if !n.pins_added.is_empty() {
                details.push(format!("+pins [{}]", n.pins_added.join(", ")));
            }
            if !n.pins_removed.is_empty() {
                details.push(format!("-pins [{}]", n.pins_removed.join(", ")));
            }
            if let Some((oc, nc)) = &n.class_changed {
                details.push(format!("class {oc} -> {nc}"));
            }
            let _ = writeln!(s, "  ~ net {}: {}", n.name, details.join("; "));
        }
    }
    if let Some(sd) = &d.sim_delta {
        let _ = writeln!(
            s,
            "SPICE Electrical Delta (power {:.2}mW -> {:.2}mW, {:+.2}mW):",
            sd.power_old_mw, sd.power_new_mw, sd.power_delta_mw
        );
        for (net, vo, vn, dv) in &sd.node_deltas_v {
            let _ = writeln!(s, "  Δ V({net:<10}): {vo:+.4}V -> {vn:+.4}V ({dv:+.4}V)");
        }
        for (net, fo, fn_, df) in &sd.ac_cutoff_deltas_hz {
            let _ = writeln!(
                s,
                "  Δ fc({net}): {} -> {} ({:+.2} Hz)",
                format_eng(*fo, "Hz"),
                format_eng(*fn_, "Hz"),
                df
            );
        }
    }
    s
}

/// Serialize `HardwareDiff` to structured JSON for CI/CD PR bots and automation.
pub fn diff_to_json(d: &HardwareDiff) -> Json {
    let r4 = |v: f64| (v * 1e4).round() / 1e4;
    let r2 = |v: f64| (v * 100.0).round() / 100.0;

    let board_j: Vec<Json> = d
        .board_changes
        .iter()
        .map(|b| {
            Json::obj(vec![
                ("field", Json::str_val(&b.field)),
                ("old", Json::str_val(&b.old_val)),
                ("new", Json::str_val(&b.new_val)),
            ])
        })
        .collect();

    let parts_changed_j: Vec<Json> = d
        .parts_changed
        .iter()
        .map(|p| {
            Json::obj(vec![
                ("designator", Json::str_val(&p.designator)),
                ("old_type", Json::str_val(&p.old_type)),
                ("new_type", Json::str_val(&p.new_type)),
                ("old_value", Json::str_val(&p.old_value)),
                ("new_value", Json::str_val(&p.new_value)),
                ("old_footprint", Json::str_val(&p.old_footprint)),
                ("new_footprint", Json::str_val(&p.new_footprint)),
            ])
        })
        .collect();

    let nets_changed_j: Vec<Json> = d
        .nets_changed
        .iter()
        .map(|n| {
            Json::obj(vec![
                ("net", Json::str_val(&n.name)),
                ("pins_added", Json::Array(n.pins_added.iter().map(Json::str_val).collect())),
                ("pins_removed", Json::Array(n.pins_removed.iter().map(Json::str_val).collect())),
                (
                    "class_changed",
                    n.class_changed
                        .as_ref()
                        .map(|(o, nw)| Json::obj(vec![("old", Json::str_val(o)), ("new", Json::str_val(nw))]))
                        .unwrap_or(Json::Null),
                ),
            ])
        })
        .collect();

    let sim_j = match &d.sim_delta {
        Some(sd) => {
            let nodes: Vec<Json> = sd
                .node_deltas_v
                .iter()
                .map(|(net, vo, vn, dv)| {
                    Json::obj(vec![
                        ("net", Json::str_val(net)),
                        ("old_v", Json::Number(r4(*vo))),
                        ("new_v", Json::Number(r4(*vn))),
                        ("delta_v", Json::Number(r4(*dv))),
                    ])
                })
                .collect();
            let ac_d: Vec<Json> = sd
                .ac_cutoff_deltas_hz
                .iter()
                .map(|(net, fo, fn_, df)| {
                    Json::obj(vec![
                        ("net", Json::str_val(net)),
                        ("old_hz", Json::Number(r2(*fo))),
                        ("new_hz", Json::Number(r2(*fn_))),
                        ("delta_hz", Json::Number(r2(*df))),
                    ])
                })
                .collect();
            Json::obj(vec![
                ("power_old_mw", Json::Number(r2(sd.power_old_mw))),
                ("power_new_mw", Json::Number(r2(sd.power_new_mw))),
                ("power_delta_mw", Json::Number(r2(sd.power_delta_mw))),
                ("node_deltas_v", Json::Array(nodes)),
                ("ac_cutoff_deltas_hz", Json::Array(ac_d)),
            ])
        }
        None => Json::Null,
    };

    Json::obj(vec![
        ("old_board", Json::str_val(&d.old_board)),
        ("new_board", Json::str_val(&d.new_board)),
        ("has_changes", Json::Bool(d.has_changes())),
        ("board_changes", Json::Array(board_j)),
        ("parts_added", Json::Array(d.parts_added.iter().map(Json::str_val).collect())),
        ("parts_removed", Json::Array(d.parts_removed.iter().map(Json::str_val).collect())),
        ("parts_changed", Json::Array(parts_changed_j)),
        ("nets_added", Json::Array(d.nets_added.iter().map(Json::str_val).collect())),
        ("nets_removed", Json::Array(d.nets_removed.iter().map(Json::str_val).collect())),
        ("nets_changed", Json::Array(nets_changed_j)),
        ("sim_delta", sim_j),
    ])
}
