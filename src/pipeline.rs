//! End-to-end closed-loop EDA pipeline orchestration and JSON report serialization.

use std::path::{Path, PathBuf};
use std::time::Instant;

use crate::check::{Diagnostic, EvalReport, evaluate_hardware};
use crate::circuit::Circuit;
use crate::dsl::parse_kirch;
use crate::export::{ExportManifest, export_all_manufacturing};
use crate::json::Json;
use crate::pcb::{PcbBoard, auto_place_pcb};
use crate::pcb_render::{PcbViewSide, generate_copper_pours, place_silkscreen_labels, render_pcb_png};
use crate::plot::{render_bode_png, render_dc_sweep_png, render_transient_png};
use crate::router::route_pcb;
use crate::schematic::{SchematicLayout, layout_schematic, render_schematic_png, render_schematic_svg};
use crate::spice::{SimReport, run_all_simulations};

#[derive(Debug, Clone)]
pub struct PipelineTimings {
    pub compile_ms: f64,
    pub sim_ms: f64,
    pub layout_route_ms: f64,
    pub render_ms: f64,
    pub export_ms: f64,
    pub total_ms: f64,
}

#[derive(Debug, Clone)]
pub struct BuildArtifacts {
    pub schematic_svg: PathBuf,
    pub schematic_png: PathBuf,
    pub transient_pngs: Vec<PathBuf>,
    pub bode_pngs: Vec<PathBuf>,
    pub dc_pngs: Vec<PathBuf>,
    pub pcb_top_png: PathBuf,
    pub pcb_bottom_png: PathBuf,
    pub export: ExportManifest,
}

#[derive(Debug, Clone)]
pub struct BuildOutcome {
    pub circuit: Circuit,
    pub schematic: SchematicLayout,
    pub sim: SimReport,
    pub board: PcbBoard,
    pub eval: EvalReport,
    pub artifacts: BuildArtifacts,
    pub timings: PipelineTimings,
}

/// Run the full closed-loop EDA pipeline from `.kirch` DSL text to verified manufacturing artifacts.
pub fn run_full_build(src: &str, out_dir: &Path, autofix: bool) -> Result<BuildOutcome, String> {
    let t_total = Instant::now();
    std::fs::create_dir_all(out_dir)
        .map_err(|e| format!("failed to create output directory {}: {e}", out_dir.display()))?;

    // 1. Compile DSL & Schematic layout
    let t0 = Instant::now();
    let circuit = parse_kirch(src)?;
    let schematic = layout_schematic(&circuit);
    let compile_ms = t0.elapsed().as_secs_f64() * 1000.0;

    // 2. SPICE Simulation (DC OP / DC Sweep / AC Bode / Transient)
    let t1 = Instant::now();
    let sim = run_all_simulations(&circuit)?;
    let sim_ms = t1.elapsed().as_secs_f64() * 1000.0;

    // 3. Auto PCB Placement, Multi-layer Routing, Copper Pour, Silkscreen & Eval/Autofix
    let t2 = Instant::now();
    let mut board = auto_place_pcb(&circuit, 0);
    route_pcb(&circuit, &mut board, 8);
    generate_copper_pours(&circuit, &mut board);
    place_silkscreen_labels(&circuit, &mut board);
    let eval = evaluate_hardware(&circuit, &mut board, autofix);
    let layout_route_ms = t2.elapsed().as_secs_f64() * 1000.0;

    // 4. Visual Renderings (Schematic SVG/PNG, Waveforms/Bode PNG, PCB Top/Bottom PNG)
    let t3 = Instant::now();
    let schematic_svg = out_dir.join("schematic.svg");
    let schematic_png = out_dir.join("schematic.png");
    render_schematic_svg(&circuit, &schematic, &schematic_svg)?;
    render_schematic_png(&circuit, &schematic, &schematic_png)?;

    let mut transient_pngs = Vec::new();
    for (i, tr) in sim.transients.iter().enumerate() {
        let name = if i == 0 {
            "waveform_transient.png".to_string()
        } else {
            format!("waveform_transient_{}.png", i + 1)
        };
        let p = out_dir.join(name);
        render_transient_png(&circuit.board.name, tr, &p)?;
        transient_pngs.push(p);
    }

    let mut bode_pngs = Vec::new();
    for (i, ac) in sim.ac.iter().enumerate() {
        let name = if i == 0 {
            "bode_ac.png".to_string()
        } else {
            format!("bode_ac_{}.png", i + 1)
        };
        let p = out_dir.join(name);
        render_bode_png(&circuit.board.name, ac, &p)?;
        bode_pngs.push(p);
    }

    let mut dc_pngs = Vec::new();
    for (i, dc) in sim.dc_sweeps.iter().enumerate() {
        let name = if i == 0 {
            "dc_sweep.png".to_string()
        } else {
            format!("dc_sweep_{}.png", i + 1)
        };
        let p = out_dir.join(name);
        render_dc_sweep_png(&circuit.board.name, dc, &p)?;
        dc_pngs.push(p);
    }

    let pcb_top_png = out_dir.join("pcb_top.png");
    let pcb_bottom_png = out_dir.join("pcb_bottom.png");
    render_pcb_png(&circuit, &board, PcbViewSide::Top, &pcb_top_png)?;
    render_pcb_png(&circuit, &board, PcbViewSide::Bottom, &pcb_bottom_png)?;
    let render_ms = t3.elapsed().as_secs_f64() * 1000.0;

    // 5. Industrial Manufacturing & Native KiCad Export
    let t4 = Instant::now();
    let export = export_all_manufacturing(&circuit, &schematic, &board, out_dir)?;
    let export_ms = t4.elapsed().as_secs_f64() * 1000.0;

    let total_ms = t_total.elapsed().as_secs_f64() * 1000.0;

    Ok(BuildOutcome {
        circuit,
        schematic,
        sim,
        board,
        eval,
        artifacts: BuildArtifacts {
            schematic_svg,
            schematic_png,
            transient_pngs,
            bode_pngs,
            dc_pngs,
            pcb_top_png,
            pcb_bottom_png,
            export,
        },
        timings: PipelineTimings {
            compile_ms,
            sim_ms,
            layout_route_ms,
            render_ms,
            export_ms,
            total_ms,
        },
    })
}

pub fn diag_to_json(d: &Diagnostic) -> Json {
    Json::obj(vec![
        ("code", Json::str_val(&d.code)),
        ("severity", Json::str_val(d.severity.as_str())),
        ("message", Json::str_val(&d.message)),
    ])
}

pub fn sim_to_json(sim: &SimReport) -> Json {
    let op_json = match &sim.op {
        Some(op) => {
            let nodes: Vec<(String, Json)> = op
                .node_voltages
                .iter()
                .map(|(k, &v)| (k.clone(), Json::Number((v * 1e6).round() / 1e6)))
                .collect();
            let powers: Vec<Json> = op
                .part_powers
                .iter()
                .map(|pp| {
                    Json::obj(vec![
                        ("designator", Json::str_val(&pp.designator)),
                        ("power_mw", Json::Number((pp.power_w * 1000.0 * 1000.0).round() / 1000.0)),
                        ("current_ma", Json::Number((pp.current_a * 1000.0 * 1000.0).round() / 1000.0)),
                        ("temp_rise_c", Json::Number((pp.temp_rise_c * 100.0).round() / 100.0)),
                    ])
                })
                .collect();
            Json::obj(vec![
                ("iterations", Json::Number(op.iterations as f64)),
                ("total_power_mw", Json::Number((op.total_power_w * 1000.0 * 1000.0).round() / 1000.0)),
                ("node_voltages_v", Json::Object(nodes)),
                ("part_powers", Json::Array(powers)),
            ])
        }
        None => Json::Null,
    };

    let ac_json: Vec<Json> = sim
        .ac
        .iter()
        .map(|a| {
            Json::obj(vec![
                ("output_net", Json::str_val(&a.output_net)),
                ("passband_db", Json::Number((a.passband_db * 100.0).round() / 100.0)),
                (
                    "cutoff_3db_hz",
                    a.cutoff_3db_hz
                        .map(|f| Json::Number((f * 100.0).round() / 100.0))
                        .unwrap_or(Json::Null),
                ),
                (
                    "phase_at_cutoff_deg",
                    a.phase_at_cutoff_deg
                        .map(|p| Json::Number((p * 100.0).round() / 100.0))
                        .unwrap_or(Json::Null),
                ),
            ])
        })
        .collect();

    let tran_json: Vec<Json> = sim
        .transients
        .iter()
        .map(|t| {
            let stats: Vec<(String, Json)> = t
                .stats
                .iter()
                .map(|(ch, st)| {
                    (
                        ch.clone(),
                        Json::obj(vec![
                            ("min_v", Json::Number((st.min * 1e4).round() / 1e4)),
                            ("max_v", Json::Number((st.max * 1e4).round() / 1e4)),
                            ("avg_v", Json::Number((st.avg * 1e4).round() / 1e4)),
                            ("vpp_v", Json::Number((st.vpp * 1e4).round() / 1e4)),
                            ("rms_v", Json::Number((st.rms * 1e4).round() / 1e4)),
                            ("ripple_vpp_v", Json::Number((st.ripple_vpp * 1e4).round() / 1e4)),
                        ]),
                    )
                })
                .collect();
            Json::obj(vec![
                ("samples", Json::Number(t.time_s.len() as f64)),
                ("channels", Json::Object(stats)),
            ])
        })
        .collect();

    let assertions: Vec<Json> = sim
        .assertions
        .iter()
        .map(|a| {
            Json::obj(vec![
                ("description", Json::str_val(&a.description)),
                ("passed", Json::Bool(a.passed)),
                ("actual", Json::Number(a.actual)),
            ])
        })
        .collect();

    Json::obj(vec![
        ("op", op_json),
        ("ac", Json::Array(ac_json)),
        ("transient", Json::Array(tran_json)),
        ("assertions", Json::Array(assertions)),
    ])
}

pub fn outcome_to_json(out: &BuildOutcome) -> Json {
    Json::obj(vec![
        ("board", Json::str_val(&out.circuit.board.name)),
        (
            "dimensions_mm",
            Json::Array(vec![
                Json::Number(out.board.width_mm),
                Json::Number(out.board.height_mm),
            ]),
        ),
        ("layers", Json::Number(out.board.layers as f64)),
        ("parts", Json::Number(out.circuit.parts.len() as f64)),
        ("nets", Json::Number(out.circuit.nets.len() as f64)),
        ("routing_pct", Json::Number((out.board.routing_completion_pct(&out.circuit) * 100.0).round() / 100.0)),
        ("trace_length_mm", Json::Number((out.board.total_trace_length_mm() * 100.0).round() / 100.0)),
        ("vias", Json::Number(out.board.vias.len() as f64)),
        ("airwires", Json::Number(out.board.airwires.len() as f64)),
        ("erc_errors", Json::Number(out.eval.erc_errors() as f64)),
        ("drc_errors", Json::Number(out.eval.drc_errors() as f64)),
        ("erc", Json::Array(out.eval.erc.iter().map(diag_to_json).collect())),
        ("drc", Json::Array(out.eval.drc.iter().map(diag_to_json).collect())),
        ("thermal", Json::Array(out.eval.thermal.iter().map(diag_to_json).collect())),
        ("simulation", sim_to_json(&out.sim)),
        (
            "timings_ms",
            Json::obj(vec![
                ("compile", Json::Number((out.timings.compile_ms * 100.0).round() / 100.0)),
                ("sim", Json::Number((out.timings.sim_ms * 100.0).round() / 100.0)),
                ("layout_route", Json::Number((out.timings.layout_route_ms * 100.0).round() / 100.0)),
                ("render", Json::Number((out.timings.render_ms * 100.0).round() / 100.0)),
                ("export", Json::Number((out.timings.export_ms * 100.0).round() / 100.0)),
                ("total", Json::Number((out.timings.total_ms * 100.0).round() / 100.0)),
            ]),
        ),
        (
            "artifacts",
            Json::obj(vec![
                ("schematic_svg", Json::str_val(out.artifacts.schematic_svg.display().to_string())),
                ("schematic_png", Json::str_val(out.artifacts.schematic_png.display().to_string())),
                ("pcb_top_png", Json::str_val(out.artifacts.pcb_top_png.display().to_string())),
                ("pcb_bottom_png", Json::str_val(out.artifacts.pcb_bottom_png.display().to_string())),
                ("drill_file", Json::str_val(out.artifacts.export.drill_file.display().to_string())),
                ("bom_csv", Json::str_val(out.artifacts.export.bom_file.display().to_string())),
                ("cpl_csv", Json::str_val(out.artifacts.export.cpl_file.display().to_string())),
                ("kicad_sch", Json::str_val(out.artifacts.export.kicad_sch.display().to_string())),
                ("kicad_pcb", Json::str_val(out.artifacts.export.kicad_pcb.display().to_string())),
                (
                    "gerbers",
                    Json::Array(
                        out.artifacts
                            .export
                            .gerber_files
                            .iter()
                            .map(|p| Json::str_val(p.display().to_string()))
                            .collect(),
                    ),
                ),
            ]),
        ),
    ])
}
