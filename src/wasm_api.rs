//! Browser WASM & in-memory public API (zero external dependencies, zero filesystem I/O).
//! Compiles cleanly on both native targets and `wasm32-unknown-unknown`.

use crate::check::{autofix_high_current_net_widths, evaluate_hardware};
use crate::diff::{diff_circuits, diff_to_json};
use crate::dsl::parse_kirch;
use crate::export::{generate_spice_netlist, generate_touchstone_s2p};
use crate::json::Json;
use crate::kicad_sch::import_kicad_sch_to_dsl;
use crate::pcb::auto_place_pcb;
use crate::pcb_render::{generate_copper_pours, place_silkscreen_labels};
use crate::pipeline::{diag_to_json, si_to_json, sim_to_json};
use crate::router::route_pcb;
use crate::schematic::{layout_schematic, render_schematic_svg_string};
use crate::spice::run_all_simulations;

/// Compile a `.kirch` DSL string and run all configured SPICE simulations, returning JSON.
pub fn compile_and_simulate_json(dsl: &str) -> Result<String, String> {
    let circuit = parse_kirch(dsl)?;
    let sim = run_all_simulations(&circuit)?;

    let out = Json::obj(vec![
        ("board", Json::str_val(&circuit.board.name)),
        ("width_mm", Json::Number(circuit.board.width_mm)),
        ("height_mm", Json::Number(circuit.board.height_mm)),
        ("layers", Json::Number(circuit.board.layers as f64)),
        ("parts", Json::Number(circuit.parts.len() as f64)),
        ("nets", Json::Number(circuit.nets.len() as f64)),
        ("simulation", sim_to_json(&sim)),
    ]);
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
    let sim = run_all_simulations(&circuit)?;
    if autofix {
        let _ = autofix_high_current_net_widths(&mut circuit);
    }
    let mut board = auto_place_pcb(&circuit, 0);
    route_pcb(&circuit, &mut board, 8);
    generate_copper_pours(&circuit, &mut board);
    place_silkscreen_labels(&circuit, &mut board);
    let eval = evaluate_hardware(&circuit, &mut board, autofix);

    let r2 = |v: f64| (v * 100.0).round() / 100.0;
    let passed = eval.drc_errors() == 0
        && eval.erc_errors() == 0
        && sim.assertions.iter().all(|a| a.passed);

    let out = Json::obj(vec![
        ("board", Json::str_val(&circuit.board.name)),
        ("passed", Json::Bool(passed)),
        ("width_mm", Json::Number(board.width_mm)),
        ("height_mm", Json::Number(board.height_mm)),
        ("layers", Json::Number(board.layers as f64)),
        ("parts", Json::Number(circuit.parts.len() as f64)),
        ("nets", Json::Number(circuit.nets.len() as f64)),
        (
            "routing",
            Json::obj(vec![
                ("completion_pct", Json::Number(r2(board.routing_completion_pct(&circuit)))),
                ("total_trace_mm", Json::Number(r2(board.total_trace_length_mm()))),
                ("vias", Json::Number(board.vias.len() as f64)),
                ("teardrops", Json::Number(board.teardrops.len() as f64)),
                ("airwires", Json::Number(board.airwires.len() as f64)),
            ]),
        ),
        ("simulation", sim_to_json(&sim)),
        ("signal_integrity", si_to_json(&eval.si)),
        ("erc_errors", Json::Number(eval.erc_errors() as f64)),
        ("drc_errors", Json::Number(eval.drc_errors() as f64)),
        ("erc", Json::Array(eval.erc.iter().map(diag_to_json).collect())),
        ("drc", Json::Array(eval.drc.iter().map(diag_to_json).collect())),
        ("thermal", Json::Array(eval.thermal.iter().map(diag_to_json).collect())),
        ("si_diagnostics", Json::Array(eval.si_diags.iter().map(diag_to_json).collect())),
    ]);
    Ok(out.to_pretty_string())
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
