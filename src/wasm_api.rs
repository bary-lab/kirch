//! Browser WASM & in-memory public API (zero external dependencies, zero filesystem I/O).
//! Compiles cleanly on both native targets and `wasm32-unknown-unknown`.

use crate::check::{
    audit_ac_stability, audit_pdn_impedance, autofix_high_current_net_widths, evaluate_hardware,
    refresh_derating_with_sim, run_coupled_electro_thermal, run_erc,
};
use crate::circuit::{AnalysisSpec, NetClass};
use crate::dfm::{analyze_dfm, dfm_to_json};
use crate::diff::{diff_circuits, diff_to_json};
use crate::dsl::parse_kirch;
use crate::export::{
    generate_assembly_svg, generate_board_dxf, generate_ipc_d356, generate_spice_netlist,
    generate_touchstone_s2p,
};
use crate::json::Json;
use crate::kicad_sch::import_kicad_sch_to_dsl;
use crate::library::PartKind;
use crate::pcb::auto_place_pcb;
use crate::pcb_render::{generate_copper_pours, place_silkscreen_labels};
use crate::pipeline::{
    derating_to_json, diag_to_json, si_to_json, sim_to_json, thermal_map_to_json,
};
use crate::router::route_pcb;
use crate::schematic::{layout_schematic, render_schematic_svg_string};
use crate::si::compute_stackup_summary;
use crate::spice::run_all_simulations;

/// Compile a `.kirch` DSL string and run all configured SPICE simulations, returning JSON.
pub fn compile_and_simulate_json(dsl: &str) -> Result<String, String> {
    let circuit = parse_kirch(dsl)?;
    let sim = run_all_simulations(&circuit)?;

    let out = Json::kv("board|width_mm|height_mm|layers|parts|nets|simulation", vec![Json::str_val(&circuit.board.name), Json::Number(circuit.board.width_mm), Json::Number(circuit.board.height_mm), Json::Number(circuit.board.layers as f64), Json::Number(circuit.parts.len() as f64), Json::Number(circuit.nets.len() as f64), sim_to_json(&sim)]);
    Ok(out.to_pretty_string())
}

/// Compile a `.kirch` DSL string and render a standalone scalable SVG schematic in memory.
pub fn compile_and_render_svg(dsl: &str) -> Result<String, String> {
    let circuit = parse_kirch(dsl)?;
    let layout = layout_schematic(&circuit);
    Ok(format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n{}",
        render_schematic_svg_string(&circuit, &layout)
    ))
}

/// Run full in-memory closed-loop hardware evaluation (compile -> SPICE -> place -> route -> pour -> ERC/DRC/SI),
/// returning a comprehensive JSON report with zero filesystem I/O.
pub fn evaluate_dsl_json(dsl: &str, autofix: bool) -> Result<String, String> {
    let mut circuit = parse_kirch(dsl)?;
    let mut sim = run_all_simulations(&circuit)?;
    if autofix {
        let _ = autofix_high_current_net_widths(&mut circuit);
    }
    let mut board = auto_place_pcb(&circuit, 0);
    route_pcb(&circuit, &mut board, 8);
    generate_copper_pours(&circuit, &mut board);
    place_silkscreen_labels(&circuit, &mut board);
    let mut eval = evaluate_hardware(&circuit, &mut board, autofix);
    refresh_derating_with_sim(&circuit, &sim, &mut eval);
    run_coupled_electro_thermal(&circuit, &board, &mut sim, &mut eval);
    eval.si_diags.extend(audit_ac_stability(&circuit, &sim));
    eval.si_diags.extend(audit_pdn_impedance(&sim));

    let r2 = |v: f64| (v * 100.0).round() / 100.0;
    let passed = eval.drc_errors() == 0
        && eval.erc_errors() == 0
        && sim.assertions.iter().all(|a| a.passed);

    let out = Json::kv("board|passed|width_mm|height_mm|layers|parts|nets|routing|simulation|signal_integrity|erc_errors|drc_errors|erc|drc|thermal|thermal_map|derating|si_diagnostics|dfm_summary", vec![Json::str_val(&circuit.board.name), Json::Bool(passed), Json::Number(board.width_mm), Json::Number(board.height_mm), Json::Number(board.layers as f64), Json::Number(circuit.parts.len() as f64), Json::Number(circuit.nets.len() as f64), Json::kv("completion_pct|total_trace_mm|vias|teardrops|airwires", vec![Json::Number(r2(board.routing_completion_pct(&circuit))), Json::Number(r2(board.total_trace_length_mm())), Json::Number(board.vias.len() as f64), Json::Number(board.teardrops.len() as f64), Json::Number(board.airwires.len() as f64)]), sim_to_json(&sim), si_to_json(&eval.si), Json::Number(eval.erc_errors() as f64), Json::Number(eval.drc_errors() as f64), Json::Array(eval.erc.iter().map(diag_to_json).collect()), Json::Array(eval.drc.iter().map(diag_to_json).collect()), Json::Array(eval.thermal.iter().map(diag_to_json).collect()), thermal_map_to_json(&eval.thermal_map), derating_to_json(&eval.derating), Json::Array(eval.si_diags.iter().map(diag_to_json).collect()), dfm_to_json(&analyze_dfm(&circuit, Some(&board), 10))]);
    Ok(out.to_pretty_string())
}

/// Export ECAD-MCAD AutoCAD R12 2D mechanical outline DXF (`board_outline.dxf`) in memory (WASM-safe).
pub fn export_board_dxf(dsl: &str) -> Result<String, String> {
    let circuit = parse_kirch(dsl)?;
    let board = auto_place_pcb(&circuit, 0);
    Ok(generate_board_dxf(&circuit, &board))
}

/// Convert a native KiCad `.kicad_sch` string into compilable `.kirch` DSL in memory (WASM-safe).
pub fn import_kicad_sch_dsl(kicad_sch_src: &str) -> Result<String, String> {
    let (_, dsl) = import_kicad_sch_to_dsl(kicad_sch_src)?;
    Ok(dsl)
}

/// Export a `.kirch` DSL circuit directly to a standard SPICE3 / ngspice `.cir` netlist (WASM-safe).
pub fn export_spice_cir(dsl: &str) -> Result<String, String> {
    let circuit = parse_kirch(dsl)?;
    Ok(generate_spice_netlist(&circuit))
}

/// Export a `.kirch` DSL circuit's first 2-port `sparam` analysis to Touchstone 1.1 `.s2p` (WASM-safe).
pub fn export_touchstone_s2p(dsl: &str) -> Result<String, String> {
    let circuit = parse_kirch(dsl)?;
    let sim = run_all_simulations(&circuit)?;
    let sp = sim
        .sparams
        .first()
        .ok_or_else(|| "circuit defines no 'sparam' analysis".to_string())?;
    Ok(generate_touchstone_s2p(&circuit.board.name, sp))
}

/// Compute a semantic hardware revision diff between two `.kirch` DSL strings as JSON (WASM-safe).
pub fn diff_dsl_json(old_dsl: &str, new_dsl: &str) -> Result<String, String> {
    let old_c = parse_kirch(old_dsl)?;
    let new_c = parse_kirch(new_dsl)?;
    let d = diff_circuits(&old_c, &new_c);
    Ok(diff_to_json(&d).to_pretty_string())
}

/// Export an IPC-D-356 bare-board electrical test netlist after auto-placement & routing (WASM-safe).
pub fn export_ipc_d356(dsl: &str) -> Result<String, String> {
    let circuit = parse_kirch(dsl)?;
    let mut board = auto_place_pcb(&circuit, 0);
    route_pcb(&circuit, &mut board, 8);
    Ok(generate_ipc_d356(&circuit, &board))
}

/// Instant zero-simulation, zero-routing hardware diagnostics & static ERC summary as JSON (WASM-safe).
pub fn inspect_dsl_json(dsl: &str) -> Result<String, String> {
    let circuit = parse_kirch(dsl)?;
    Ok(inspect_circuit_to_json(&circuit, dsl).to_pretty_string())
}

/// Build structured zero-simulation inspection JSON for a compiled `Circuit`.
pub fn inspect_circuit_to_json(circuit: &crate::circuit::Circuit, src: &str) -> Json {
    let erc = run_erc(circuit);
    let erc_errors = erc
        .iter()
        .filter(|d| d.severity == crate::check::Severity::Error)
        .count();
    let erc_warnings = erc.len().saturating_sub(erc_errors);
    let st = compute_stackup_summary(&circuit.board);
    let r2 = |v: f64| (v * 100.0).round() / 100.0;
    let r3 = |v: f64| (v * 1000.0).round() / 1000.0;

    let mut n_res = 0usize;
    let mut n_cap = 0usize;
    let mut n_ind = 0usize;
    let mut n_diode = 0usize;
    let mut n_active = 0usize;
    let mut n_conn = 0usize;
    let mut n_other = 0usize;
    let mut expanded_subckt_parts = 0usize;
    for p in &circuit.parts {
        if p.designator.contains('_') {
            expanded_subckt_parts += 1;
        }
        match p.spec.kind {
            PartKind::Resistor => n_res += 1,
            PartKind::Capacitor => n_cap += 1,
            PartKind::Inductor => n_ind += 1,
            PartKind::Diode | PartKind::Schottky | PartKind::Zener | PartKind::Led => n_diode += 1,
            PartKind::Npn
            | PartKind::Pnp
            | PartKind::Nmos
            | PartKind::Pmos
            | PartKind::OpAmp
            | PartKind::Timer555
            | PartKind::Ldo
            | PartKind::Mcu
            | PartKind::Sensor
            | PartKind::VSwitch => n_active += 1,
            PartKind::Connector => n_conn += 1,
            PartKind::Fuse | PartKind::Crystal | PartKind::Switch | PartKind::TestPoint => n_other += 1,
        }
    }

    let mut nets_signal = 0usize;
    let mut nets_power = 0usize;
    let mut nets_diff = 0usize;
    let mut nets_pour = 0usize;
    let mut nets_impedance = 0usize;
    for n in &circuit.nets {
        match n.class {
            NetClass::Signal => nets_signal += 1,
            NetClass::Power { .. } => nets_power += 1,
            NetClass::DiffPair { .. } => nets_diff += 1,
        }
        if n.is_pour {
            nets_pour += 1;
        }
        if n.target_impedance_ohm.is_some() {
            nets_impedance += 1;
        }
    }

    let analyses: Vec<Json> = circuit
        .sim
        .analyses
        .iter()
        .map(|a| {
            let tag = match a {
                AnalysisSpec::Op => "op",
                AnalysisSpec::DcSweep { .. } => "dc_sweep",
                AnalysisSpec::Ac { .. } => "ac",
                AnalysisSpec::Transient { .. } => "transient",
                AnalysisSpec::TempSweep { .. } => "temp_sweep",
                AnalysisSpec::MonteCarlo { .. } => "monte_carlo",
                AnalysisSpec::Noise { .. } => "noise",
                AnalysisSpec::Fft { .. } => "fft",
                AnalysisSpec::ParamSweep { .. } => "param_sweep",
                AnalysisSpec::SParam { .. } => "sparam",
                AnalysisSpec::WorstCaseCorner { .. } => "corner",
                AnalysisSpec::Stability { .. } => "stability",
                AnalysisSpec::Pdn { .. } => "pdn",
                AnalysisSpec::Impedance { is_input, .. } => if *is_input { "zin" } else { "zout" },
                AnalysisSpec::Psrr { .. } => "psrr",
                AnalysisSpec::Sensitivity { .. } => "sensitivity",
                AnalysisSpec::TransferFunction { .. } => "tf",
                AnalysisSpec::Efficiency { .. } => "efficiency",
                AnalysisSpec::Eye { .. } => "eye",
                AnalysisSpec::Inrush { .. } => "inrush",
                AnalysisSpec::PowerQuality { .. } => "power_quality",
                AnalysisSpec::ElectroThermal { .. } => "electro_thermal",
            };
            Json::str_val(tag)
        })
        .collect();

    let est_tokens = (src.len() / 4).max(1);

    Json::kv("board|width_mm|height_mm|layers|mask|thickness_mm|substrate_er|copper_oz|stitch_gnd_mm|keepouts|cutouts|stackup_si|part_count|hierarchical_parts|bom_categories|net_count|net_classes|sim|source|erc_errors|erc_warnings|erc|dfm_summary", vec![Json::str_val(&circuit.board.name), Json::Number(circuit.board.width_mm), Json::Number(circuit.board.height_mm), Json::Number(circuit.board.layers as f64), Json::str_val(circuit.board.mask.as_str()), Json::Number(circuit.board.thickness_mm), Json::Number(circuit.board.substrate_er), Json::Number(circuit.board.copper_oz), circuit.board.stitch_gnd_mm.map(Json::Number).unwrap_or(Json::Null), Json::Number(circuit.board.keepouts.len() as f64), Json::Number(circuit.board.cutouts.len() as f64), Json::kv("default_microstrip_z0_ohm|default_diff_z_ohm|recommended_50ohm_width_mm", vec![Json::Number(r2(st.default_microstrip_z0_ohm)), Json::Number(r2(st.default_diff_z_ohm)), Json::Number(r3(st.recommended_50ohm_width_mm))]), Json::Number(circuit.parts.len() as f64), Json::Number(expanded_subckt_parts as f64), Json::kv("resistors|capacitors|inductors|diodes_leds|active_ics|connectors|other", vec![Json::Number(n_res as f64), Json::Number(n_cap as f64), Json::Number(n_ind as f64), Json::Number(n_diode as f64), Json::Number(n_active as f64), Json::Number(n_conn as f64), Json::Number(n_other as f64)]), Json::Number(circuit.nets.len() as f64), Json::kv("signal|power|diff_pair|pour|impedance_controlled", vec![Json::Number(nets_signal as f64), Json::Number(nets_power as f64), Json::Number(nets_diff as f64), Json::Number(nets_pour as f64), Json::Number(nets_impedance as f64)]), Json::kv("sources|couplings|analyses|assertions", vec![Json::Number(circuit.sim.sources.len() as f64), Json::Number(circuit.sim.couplings.len() as f64), Json::Array(analyses), Json::Number(circuit.sim.assertions.len() as f64)]), Json::kv("lines|bytes|estimated_tokens", vec![Json::Number(src.lines().count() as f64), Json::Number(src.len() as f64), Json::Number(est_tokens as f64)]), Json::Number(erc_errors as f64), Json::Number(erc_warnings as f64), Json::Array(erc.iter().map(diag_to_json).collect()), dfm_to_json(&analyze_dfm(circuit, None, 10))])
}

/// Compute consolidated BOM & DFM manufacturing cost summary as JSON for quantity `qty` (WASM-safe).
pub fn bom_dsl_json(dsl: &str, qty: usize) -> Result<String, String> {
    let circuit = parse_kirch(dsl)?;
    let dfm = analyze_dfm(&circuit, None, qty);
    Ok(dfm_to_json(&dfm).to_pretty_string())
}

/// Generate a factory-ready SMT Assembly Drawing SVG (`bottom_side=false` for top, `true` for bottom, WASM-safe).
pub fn export_assembly_svg(dsl: &str, bottom_side: bool) -> Result<String, String> {
    let circuit = parse_kirch(dsl)?;
    let board = auto_place_pcb(&circuit, 0);
    Ok(generate_assembly_svg(&circuit, &board, bottom_side))
}
