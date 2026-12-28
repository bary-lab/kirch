//! End-to-end closed-loop EDA pipeline orchestration and JSON report serialization.

use std::path::{Path, PathBuf};

/// Cross-platform monotonic timer safe on both native targets and `wasm32-unknown-unknown`.
struct Timer {
    #[cfg(not(target_arch = "wasm32"))]
    start: std::time::Instant,
}

impl Timer {
    fn now() -> Self {
        Self {
            #[cfg(not(target_arch = "wasm32"))]
            start: std::time::Instant::now(),
        }
    }

    fn elapsed_ms(&self) -> f64 {
        #[cfg(not(target_arch = "wasm32"))]
        {
            self.start.elapsed().as_secs_f64() * 1000.0
        }
        #[cfg(target_arch = "wasm32")]
        {
            0.0
        }
    }
}

use crate::check::{
    DeratingSummary, Diagnostic, EvalReport, audit_ac_stability, audit_pdn_impedance,
    audit_trace_fusing, autofix_high_current_net_widths, evaluate_hardware,
    refresh_derating_with_sim,
};
use crate::circuit::Circuit;
use crate::dfm::{analyze_dfm, dfm_to_json};
use crate::dsl::parse_kirch_with_base_dir;
use crate::export::{
    ExportManifest, export_all_manufacturing, export_fab_gerber_zip, generate_touchstone_s2p,
};
use crate::html_viewer::export_html_viewer;
use crate::json::Json;
use crate::pcb::{PcbBoard, auto_place_pcb};
use crate::pcb_render::{
    PcbViewSide, ThermalMapResult, generate_copper_pours, place_silkscreen_labels, render_pcb_png,
    render_thermal_map_png,
};
use crate::plot::{
    render_bode_png, render_dc_sweep_png, render_eye_diagram_png, render_fft_png,
    render_mc_hist_png, render_noise_png, render_pdn_png, render_smith_chart_png,
    render_transient_png,
};
use crate::router::route_pcb;
use crate::schematic::{SchematicLayout, layout_schematic, render_schematic_png, render_schematic_svg};
use crate::si::SignalIntegrityReport;
use crate::spice::{McChannelStats, SimReport, run_all_simulations};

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
    pub noise_pngs: Vec<PathBuf>,
    pub fft_pngs: Vec<PathBuf>,
    pub pdn_pngs: Vec<PathBuf>,
    pub mc_pngs: Vec<PathBuf>,
    pub smith_pngs: Vec<PathBuf>,
    pub eye_pngs: Vec<PathBuf>,
    pub pcb_top_png: PathBuf,
    pub pcb_bottom_png: PathBuf,
    pub thermal_map_png: PathBuf,
    pub html_viewer: Option<PathBuf>,
    pub fab_gerber_zip: Option<PathBuf>,
    pub s2p_files: Vec<PathBuf>,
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

#[derive(Debug, Default)]
pub struct SimPlotPaths {
    pub transient_pngs: Vec<PathBuf>,
    pub bode_pngs: Vec<PathBuf>,
    pub dc_pngs: Vec<PathBuf>,
    pub noise_pngs: Vec<PathBuf>,
    pub fft_pngs: Vec<PathBuf>,
    pub pdn_pngs: Vec<PathBuf>,
    pub mc_pngs: Vec<PathBuf>,
    pub smith_pngs: Vec<PathBuf>,
    pub eye_pngs: Vec<PathBuf>,
}

/// Render all SPICE simulation plots (Transient, Bode, DC, Noise, FFT, PDN, MC Histogram) into `out_dir`.
#[inline(never)]
pub fn render_all_sim_plots(
    board_name: &str,
    sim: &SimReport,
    out_dir: &Path,
) -> Result<SimPlotPaths, String> {
    let mut out = SimPlotPaths::default();
    for (i, tr) in sim.transients.iter().enumerate() {
        let p = indexed_png_path(out_dir, "waveform_transient", i);
        render_transient_png(board_name, tr, &p)?;
        out.transient_pngs.push(p);
    }
    for (i, ac) in sim.ac.iter().enumerate() {
        let p = indexed_png_path(out_dir, "bode_ac", i);
        render_bode_png(board_name, ac, &p)?;
        out.bode_pngs.push(p);
    }
    for (i, dc) in sim.dc_sweeps.iter().enumerate() {
        let p = indexed_png_path(out_dir, "dc_sweep", i);
        render_dc_sweep_png(board_name, dc, &p)?;
        out.dc_pngs.push(p);
    }
    for (i, ns) in sim.noise.iter().enumerate() {
        let p = indexed_png_path(out_dir, "noise_psd", i);
        render_noise_png(board_name, ns, &p)?;
        out.noise_pngs.push(p);
    }
    for (i, ff) in sim.fft.iter().enumerate() {
        let p = indexed_png_path(out_dir, "fft_spectrum", i);
        render_fft_png(board_name, ff, &p)?;
        out.fft_pngs.push(p);
    }
    for (i, pdn) in sim.pdn.iter().enumerate() {
        let p = indexed_png_path(out_dir, "pdn_impedance", i);
        render_pdn_png(board_name, pdn, &p)?;
        out.pdn_pngs.push(p);
    }
    for (i, mc) in sim.monte_carlo.iter().enumerate() {
        let p = indexed_png_path(out_dir, "mc_hist", i);
        render_mc_hist_png(board_name, mc, &p)?;
        out.mc_pngs.push(p);
    }
    for (i, sp) in sim.sparams.iter().enumerate() {
        let p = indexed_png_path(out_dir, "smith_chart", i);
        render_smith_chart_png(board_name, sp, &p)?;
        out.smith_pngs.push(p);
    }
    for (i, eye) in sim.eye.iter().enumerate() {
        let p = indexed_png_path(out_dir, "eye_diagram", i);
        render_eye_diagram_png(board_name, eye, &p)?;
        out.eye_pngs.push(p);
    }
    Ok(out)
}

#[inline(never)]
fn indexed_png_path(out_dir: &Path, stem: &str, i: usize) -> PathBuf {
    out_dir.join(if i == 0 {
        format!("{stem}.png")
    } else {
        format!("{stem}_{}.png", i + 1)
    })
}

#[inline(never)]
fn j_rn(x: f64, scale: f64) -> Json {
    Json::Number((x * scale).round() / scale)
}

#[inline(never)]
fn j_opt_rn(v: Option<f64>, scale: f64) -> Json {
    v.map(|x| j_rn(x, scale)).unwrap_or(Json::Null)
}

fn j_r2(x: f64) -> Json {
    j_rn(x, 100.0)
}

fn j_r3(x: f64) -> Json {
    j_rn(x, 1000.0)
}

fn j_r4(x: f64) -> Json {
    j_rn(x, 1e4)
}

fn j_opt_r2(v: Option<f64>) -> Json {
    j_opt_rn(v, 100.0)
}

fn j_opt_r3(v: Option<f64>) -> Json {
    j_opt_rn(v, 1000.0)
}

#[inline(never)]
fn j_path(p: &Path) -> Json {
    Json::str_val(p.display().to_string())
}

#[inline(never)]
fn j_opt_path(p: Option<&PathBuf>) -> Json {
    p.map(|x| j_path(x)).unwrap_or(Json::Null)
}

/// Run the full closed-loop EDA pipeline from `.kirch` DSL text to verified manufacturing artifacts.
pub fn run_full_build(src: &str, out_dir: &Path, autofix: bool) -> Result<BuildOutcome, String> {
    run_full_build_ex(src, None, out_dir, autofix, false)
}

/// Extended full-build entrypoint supporting relative `.kicad_mod` resolution and optional `--html` viewer generation.
pub fn run_full_build_ex(
    src: &str,
    base_dir: Option<&Path>,
    out_dir: &Path,
    autofix: bool,
    emit_html: bool,
) -> Result<BuildOutcome, String> {
    run_full_build_opts(src, base_dir, out_dir, autofix, emit_html, false)
}

/// Full-build entrypoint with all export options (`emit_html`, `emit_fab_zip`).
pub fn run_full_build_opts(
    src: &str,
    base_dir: Option<&Path>,
    out_dir: &Path,
    autofix: bool,
    emit_html: bool,
    emit_fab_zip: bool,
) -> Result<BuildOutcome, String> {
    let t_total = Timer::now();
    std::fs::create_dir_all(out_dir)
        .map_err(|e| format!("failed to create output directory {}: {e}", out_dir.display()))?;

    // 1. Compile DSL & Schematic layout
    let t0 = Timer::now();
    let mut circuit = parse_kirch_with_base_dir(src, base_dir)?;
    let schematic = layout_schematic(&circuit);
    let compile_ms = t0.elapsed_ms();

    // 2. SPICE Simulation (DC OP / DC Sweep / AC Bode / Transient / Temp / MC / Noise / FFT / ParamSweep)
    let t1 = Timer::now();
    let sim = run_all_simulations(&circuit)?;
    let sim_ms = t1.elapsed_ms();

    // 3. Auto PCB Placement, IPC-2221 Ampacity Autofix, Multi-layer Routing, Copper Pour, Silkscreen & Eval/Autofix
    let t2 = Timer::now();
    let ampacity_notes = if autofix {
        autofix_high_current_net_widths(&mut circuit)
    } else {
        Vec::new()
    };
    let mut board = auto_place_pcb(&circuit, 0);
    route_pcb(&circuit, &mut board, 8);
    generate_copper_pours(&circuit, &mut board);
    place_silkscreen_labels(&circuit, &mut board);
    let mut eval = evaluate_hardware(&circuit, &mut board, autofix);
    refresh_derating_with_sim(&circuit, &sim, &mut eval);
    eval.si_diags.extend(audit_ac_stability(&circuit, &sim));
    eval.si_diags.extend(audit_pdn_impedance(&sim));
    eval.drc.extend(audit_trace_fusing(&circuit, &board, &sim));
    if !ampacity_notes.is_empty() {
        eval.autofix_attempts += ampacity_notes.len();
        eval.autofix_applied.extend(ampacity_notes);
    }
    let layout_route_ms = t2.elapsed_ms();

    // 4. Visual Renderings (Schematic SVG/PNG, Waveforms/Bode/Noise/FFT PNG, PCB Top/Bottom PNG)
    let t3 = Timer::now();
    let schematic_svg = out_dir.join("schematic.svg");
    let schematic_png = out_dir.join("schematic.png");
    render_schematic_svg(&circuit, &schematic, &schematic_svg)?;
    render_schematic_png(&circuit, &schematic, &schematic_png)?;

    let sim_plots = render_all_sim_plots(&circuit.board.name, &sim, out_dir)?;
    let pcb_top_png = out_dir.join("pcb_top.png");
    let pcb_bottom_png = out_dir.join("pcb_bottom.png");
    let thermal_map_png = out_dir.join("thermal_map.png");
    render_pcb_png(&circuit, &board, PcbViewSide::Top, &pcb_top_png)?;
    render_pcb_png(&circuit, &board, PcbViewSide::Bottom, &pcb_bottom_png)?;
    render_thermal_map_png(&circuit, &board, &eval.thermal_map, &thermal_map_png)?;
    let render_ms = t3.elapsed_ms();

    // 5. Industrial Manufacturing, Native KiCad, 3D GLB, Optional Fab ZIP & HTML5 Viewer
    let t4 = Timer::now();
    let export = export_all_manufacturing(&circuit, &schematic, &board, out_dir)?;
    let fab_gerber_zip = if emit_fab_zip {
        Some(export_fab_gerber_zip(&export)?)
    } else {
        None
    };
    let html_viewer = if emit_html {
        let hp = out_dir.join("board_viewer.html");
        export_html_viewer(&circuit, &schematic, &board, &sim, &eval, &hp)?;
        Some(hp)
    } else {
        None
    };
    let mut s2p_files = Vec::new();
    for (i, sp) in sim.sparams.iter().enumerate() {
        let name = if i == 0 {
            "sparams.s2p".to_string()
        } else {
            format!("sparams_{}.s2p", i + 1)
        };
        let p = out_dir.join(name);
        std::fs::write(&p, generate_touchstone_s2p(&circuit.board.name, sp))
            .map_err(|e| format!("write {}: {e}", p.display()))?;
        s2p_files.push(p);
    }
    let export_ms = t4.elapsed_ms();

    let total_ms = t_total.elapsed_ms();

    Ok(BuildOutcome {
        circuit,
        schematic,
        sim,
        board,
        eval,
        artifacts: BuildArtifacts {
            schematic_svg,
            schematic_png,
            transient_pngs: sim_plots.transient_pngs,
            bode_pngs: sim_plots.bode_pngs,
            dc_pngs: sim_plots.dc_pngs,
            noise_pngs: sim_plots.noise_pngs,
            fft_pngs: sim_plots.fft_pngs,
            pdn_pngs: sim_plots.pdn_pngs,
            mc_pngs: sim_plots.mc_pngs,
            smith_pngs: sim_plots.smith_pngs,
            eye_pngs: sim_plots.eye_pngs,
            pcb_top_png,
            pcb_bottom_png,
            thermal_map_png,
            html_viewer,
            fab_gerber_zip,
            s2p_files,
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

pub fn si_to_json(si: &SignalIntegrityReport) -> Json {
    let st = &si.stackup;
    let stackup = Json::obj(vec![
        ("layers", Json::Number(st.layers as f64)),
        ("thickness_mm", j_r2(st.thickness_mm)),
        ("substrate_er", j_r2(st.substrate_er)),
        ("copper_oz", j_r2(st.copper_oz)),
        ("outer_h_mm", j_r3(st.outer_h_mm)),
        ("default_microstrip_z0_ohm", j_r2(st.default_microstrip_z0_ohm)),
        ("default_diff_z_ohm", j_r2(st.default_diff_z_ohm)),
        ("inner_stripline_z0_ohm", j_opt_r2(st.inner_stripline_z0_ohm)),
        ("recommended_50ohm_width_mm", j_r3(st.recommended_50ohm_width_mm)),
        ("recommended_90ohm_diff_width_mm", j_r3(st.recommended_90ohm_diff_width_mm)),
    ]);

    let nets: Vec<Json> = si
        .nets
        .iter()
        .map(|n| {
            Json::obj(vec![
                ("net", Json::str_val(&n.net_name)),
                ("topology", Json::str_val(&n.topology)),
                ("width_mm", j_r3(n.trace_width_mm)),
                ("gap_mm", j_opt_r3(n.diff_gap_mm)),
                ("computed_z_ohm", j_r2(n.computed_z_ohm)),
                ("target_z_ohm", j_opt_r2(n.target_z_ohm)),
                ("deviation_pct", j_opt_r2(n.deviation_pct)),
                ("recommended_width_mm", j_opt_r3(n.recommended_width_mm)),
                ("routed_length_mm", j_r2(n.routed_length_mm)),
                ("prop_delay_ps", j_r2(n.prop_delay_ps)),
            ])
        })
        .collect();

    let diff_pairs: Vec<Json> = si
        .diff_pairs
        .iter()
        .map(|dp| {
            Json::obj(vec![
                ("pair", Json::str_val(&dp.pair_name)),
                ("net_p", Json::str_val(&dp.net_p)),
                ("net_n", Json::str_val(&dp.net_n)),
                ("length_p_mm", j_r2(dp.length_p_mm)),
                ("length_n_mm", j_r2(dp.length_n_mm)),
                ("skew_mm", j_r2(dp.skew_mm)),
                ("skew_ps", j_r2(dp.skew_ps)),
                ("z_diff_ohm", j_r2(dp.z_diff_ohm)),
            ])
        })
        .collect();

    let ampacity: Vec<Json> = si
        .ampacity
        .iter()
        .map(|a| {
            Json::obj(vec![
                ("net", Json::str_val(&a.net_name)),
                ("current_a", j_r3(a.current_a)),
                ("trace_width_mm", j_r3(a.trace_width_mm)),
                ("is_inner", Json::Bool(a.is_inner)),
                ("delta_t_c", j_r2(a.delta_t_c)),
                ("ampacity_10c_a", j_r3(a.ampacity_10c_a)),
                ("recommended_width_10c_mm", j_r3(a.recommended_width_10c_mm)),
                ("recommended_width_20c_mm", j_r3(a.recommended_width_20c_mm)),
            ])
        })
        .collect();

    let crosstalk: Vec<Json> = si
        .crosstalk
        .iter()
        .map(|ct| {
            Json::obj(vec![
                ("net_a", Json::str_val(&ct.net_a)),
                ("net_b", Json::str_val(&ct.net_b)),
                ("layer", Json::str_val(&ct.layer)),
                ("parallel_length_mm", j_r2(ct.parallel_length_mm)),
                ("spacing_mm", j_r3(ct.spacing_mm)),
                ("min_3w_spacing_mm", j_r3(ct.min_3w_spacing_mm)),
                ("kb_ratio", j_r3(ct.kb_ratio)),
                ("crosstalk_pct", j_r2(ct.crosstalk_pct)),
                ("violates_3w", Json::Bool(ct.violates_3w)),
            ])
        })
        .collect();

    let ir_drop: Vec<Json> = si
        .ir_drop
        .iter()
        .map(|ir| {
            Json::obj(vec![
                ("net", Json::str_val(&ir.net_name)),
                ("rail_voltage_v", j_r3(ir.rail_voltage_v)),
                ("current_a", j_r3(ir.current_a)),
                ("trace_length_mm", j_r2(ir.trace_length_mm)),
                ("via_count", Json::Number(ir.via_count as f64)),
                ("resistance_ohm", j_r4(ir.resistance_ohm)),
                ("voltage_drop_mv", j_r2(ir.voltage_drop_mv)),
                ("drop_pct", j_r2(ir.drop_pct)),
                ("joule_loss_mw", j_r2(ir.joule_loss_mw)),
                ("exceeds_limit", Json::Bool(ir.exceeds_limit)),
            ])
        })
        .collect();

    let post_route_si: Vec<Json> = si
        .post_route_si
        .iter()
        .map(|pr| {
            Json::obj(vec![
                ("net", Json::str_val(&pr.net_name)),
                ("length_mm", j_r2(pr.length_mm)),
                ("z0_ohm", j_r2(pr.z0_ohm)),
                ("td_ps", j_r2(pr.td_ps)),
                ("r_source_ohm", j_r2(pr.r_source_ohm)),
                ("overshoot_pct", j_r2(pr.overshoot_pct)),
                ("max_overshoot_pct", j_r2(pr.max_overshoot_pct)),
                ("recommended_series_r_ohm", j_r2(pr.recommended_series_r_ohm)),
                ("exceeds_limit", Json::Bool(pr.exceeds_limit)),
            ])
        })
        .collect();

    let bus_skew: Vec<Json> = si
        .bus_skew
        .iter()
        .map(|bs| {
            let mems: Vec<Json> = bs
                .members
                .iter()
                .map(|m| {
                    Json::obj(vec![
                        ("net", Json::str_val(&m.net_name)),
                        ("length_mm", j_r2(m.length_mm)),
                        ("add_length_mm", j_r2(m.add_length_mm)),
                    ])
                })
                .collect();
            Json::obj(vec![
                ("group", Json::str_val(&bs.group_name)),
                ("tol_mm", j_r2(bs.tol_mm)),
                ("min_length_mm", j_r2(bs.min_length_mm)),
                ("max_length_mm", j_r2(bs.max_length_mm)),
                ("skew_mm", j_r2(bs.skew_mm)),
                ("skew_ps", j_r2(bs.skew_ps)),
                ("exceeds_tol", Json::Bool(bs.exceeds_tol)),
                ("members", Json::Array(mems)),
            ])
        })
        .collect();

    let stubs: Vec<Json> = si
        .stubs
        .iter()
        .map(|s| {
            Json::obj(vec![
                ("net", Json::str_val(&s.net_name)),
                ("kind", Json::str_val(&s.kind)),
                ("layer", Json::str_val(&s.layer)),
                ("length_mm", j_r3(s.length_mm)),
                ("eps_eff", j_r3(s.eps_eff)),
                ("f_null_ghz", j_r3(s.f_null_ghz)),
                ("x_mm", j_r2(s.x_mm)),
                ("y_mm", j_r2(s.y_mm)),
                ("exceeds_limit", Json::Bool(s.exceeds_limit)),
            ])
        })
        .collect();

    let return_path: Vec<Json> = si
        .return_path
        .iter()
        .map(|r| {
            Json::obj(vec![
                ("net", Json::str_val(&r.net_name)),
                ("layer", Json::str_val(&r.layer)),
                ("cause", Json::str_val(&r.cause)),
                ("cross_mm", j_r3(r.cross_mm)),
                ("detour_mm", j_r3(r.detour_mm)),
                ("delta_l_nh", j_r3(r.delta_l_nh)),
                ("x_mm", j_r2(r.x_mm)),
                ("y_mm", j_r2(r.y_mm)),
                ("exceeds_limit", Json::Bool(r.exceeds_limit)),
            ])
        })
        .collect();

    let diff_coupling: Vec<Json> = si
        .diff_coupling
        .iter()
        .map(|d| {
            Json::obj(vec![
                ("pair", Json::str_val(&d.pair_name)),
                ("net_p", Json::str_val(&d.net_p)),
                ("net_n", Json::str_val(&d.net_n)),
                ("target_gap_mm", j_r3(d.target_gap_mm)),
                ("coupled_length_mm", j_r2(d.coupled_length_mm)),
                ("total_length_mm", j_r2(d.total_length_mm)),
                ("coupled_pct", j_r2(d.coupled_pct)),
                ("max_uncoupled_mm", j_r2(d.max_uncoupled_mm)),
                ("avg_gap_mm", j_r3(d.avg_gap_mm)),
                ("exceeds_limit", Json::Bool(d.exceeds_limit)),
            ])
        })
        .collect();

    let insertion_loss: Vec<Json> = si
        .insertion_loss
        .iter()
        .map(|il| {
            Json::obj(vec![
                ("net", Json::str_val(&il.net_name)),
                ("topology", Json::str_val(&il.topology)),
                ("length_mm", j_r2(il.length_mm)),
                ("z0_ohm", j_r2(il.z0_ohm)),
                ("alpha_1ghz_db_cm", j_r4(il.alpha_1ghz_db_cm)),
                ("il_1ghz_db", j_r3(il.il_1ghz_db)),
                ("il_5ghz_db", j_r3(il.il_5ghz_db)),
                ("il_10ghz_db", j_r3(il.il_10ghz_db)),
            ])
        })
        .collect();

    Json::obj(vec![
        ("stackup", stackup),
        ("controlled_nets", Json::Array(nets)),
        ("diff_pairs", Json::Array(diff_pairs)),
        ("ampacity", Json::Array(ampacity)),
        ("crosstalk", Json::Array(crosstalk)),
        ("ir_drop", Json::Array(ir_drop)),
        ("post_route_si", Json::Array(post_route_si)),
        ("bus_skew", Json::Array(bus_skew)),
        ("stubs", Json::Array(stubs)),
        ("return_path", Json::Array(return_path)),
        ("diff_coupling", Json::Array(diff_coupling)),
        ("insertion_loss", Json::Array(insertion_loss)),
    ])
}

fn mc_stats_to_json(st: &McChannelStats) -> Json {
    Json::obj(vec![
        ("nominal", j_r4(st.nominal)),
        ("min", j_r4(st.min)),
        ("max", j_r4(st.max)),
        ("mean", j_r4(st.mean)),
        ("std_dev", j_r4(st.std_dev)),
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
                ("passband_db", j_r2(a.passband_db)),
                ("cutoff_3db_hz", j_opt_r2(a.cutoff_3db_hz)),
                ("phase_at_cutoff_deg", j_opt_r2(a.phase_at_cutoff_deg)),
                (
                    "stability",
                    Json::obj(vec![
                        ("unity_gain_hz", j_opt_r2(a.stability.unity_gain_hz)),
                        ("phase_margin_deg", j_opt_r2(a.stability.phase_margin_deg)),
                        ("phase_180_hz", j_opt_r2(a.stability.phase_180_hz)),
                        ("gain_margin_db", j_opt_r2(a.stability.gain_margin_db)),
                        ("resonant_peaking_db", j_r2(a.stability.resonant_peaking_db)),
                    ]),
                ),
                ("group_delay_low_s", Json::Number(a.group_delay_low_s)),
                ("group_delay_max_s", Json::Number(a.group_delay_max_s)),
                (
                    "group_delay_at_cutoff_s",
                    a.group_delay_at_cutoff_s.map(Json::Number).unwrap_or(Json::Null),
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
                            ("min_v", j_r4(st.min)),
                            ("max_v", j_r4(st.max)),
                            ("avg_v", j_r4(st.avg)),
                            ("vpp_v", j_r4(st.vpp)),
                            ("rms_v", j_r4(st.rms)),
                            ("ripple_vpp_v", j_r4(st.ripple_vpp)),
                            ("rise_time_s", st.rise_time_s.map(Json::Number).unwrap_or(Json::Null)),
                            ("overshoot_pct", j_opt_r2(st.overshoot_pct)),
                            ("settling_time_s", st.settling_time_s.map(Json::Number).unwrap_or(Json::Null)),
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

    let temp_sweeps: Vec<Json> = sim
        .temp_sweeps
        .iter()
        .map(|ts| {
            let traces: Vec<(String, Json)> = ts
                .traces
                .iter()
                .map(|(k, vals)| {
                    (
                        k.clone(),
                        Json::Array(vals.iter().map(|&v| Json::Number((v * 1e4).round() / 1e4)).collect()),
                    )
                })
                .collect();
            Json::obj(vec![
                (
                    "temps_c",
                    Json::Array(ts.temps_c.iter().map(|&t| Json::Number((t * 100.0).round() / 100.0)).collect()),
                ),
                ("traces_v", Json::Object(traces)),
            ])
        })
        .collect();

    let monte_carlo: Vec<Json> = sim
        .monte_carlo
        .iter()
        .map(|mc| {
            let channels: Vec<(String, Json)> = mc
                .channels
                .iter()
                .map(|(k, st)| (k.clone(), mc_stats_to_json(st)))
                .collect();
            let yields_j: Vec<Json> = mc
                .yields
                .iter()
                .map(|ys| {
                    Json::obj(vec![
                        ("metric", Json::str_val(&ys.metric)),
                        ("lsl", j_opt_r3(ys.lsl)),
                        ("usl", j_opt_r3(ys.usl)),
                        ("mean", j_r4(ys.mean)),
                        ("std_dev", j_r4(ys.std_dev)),
                        ("yield_pct", j_r2(ys.yield_pct)),
                        ("cpk", j_opt_r2(ys.cpk)),
                    ])
                })
                .collect();
            Json::obj(vec![
                ("runs", Json::Number(mc.runs as f64)),
                ("seed", Json::Number(mc.seed as f64)),
                ("tol_pct", j_r2(mc.tol_pct)),
                ("overall_yield_pct", j_r2(mc.overall_yield_pct)),
                ("channels", Json::Object(channels)),
                (
                    "ac_cutoff_hz",
                    mc.ac_cutoff_hz
                        .as_ref()
                        .map(mc_stats_to_json)
                        .unwrap_or(Json::Null),
                ),
                ("yields", Json::Array(yields_j)),
                ("assertions_passed", Json::Number(mc.assertions_passed as f64)),
                ("assertions_total", Json::Number(mc.assertions_total as f64)),
            ])
        })
        .collect();

    let noise_json: Vec<Json> = sim
        .noise
        .iter()
        .map(|n| {
            let contribs: Vec<Json> = n
                .top_contributors
                .iter()
                .map(|(name, pct)| {
                    Json::obj(vec![
                        ("part", Json::str_val(name)),
                        ("pct", Json::Number((pct * 100.0).round() / 100.0)),
                    ])
                })
                .collect();
            Json::obj(vec![
                ("output_net", Json::str_val(&n.output_net)),
                ("total_rms_uv", Json::Number((n.total_rms_uv * 1000.0).round() / 1000.0)),
                ("snr_db", Json::Number((n.snr_db * 100.0).round() / 100.0)),
                ("peak_spot_nv_rt_hz", Json::Number((n.peak_spot_nv_rt_hz * 1000.0).round() / 1000.0)),
                ("top_contributors", Json::Array(contribs)),
            ])
        })
        .collect();

    let fft_json: Vec<Json> = sim
        .fft
        .iter()
        .map(|f| {
            Json::obj(vec![
                ("net", Json::str_val(&f.net_name)),
                ("fft_points", Json::Number(f.fft_points as f64)),
                ("fundamental_hz", j_r2(f.fundamental_hz)),
                ("fundamental_v_peak", j_r4(f.fundamental_v_peak)),
                ("thd_pct", j_r4(f.thd_pct)),
                ("thd_db", j_r2(f.thd_db)),
                ("sfdr_db", j_r2(f.sfdr_db)),
                ("sinad_db", j_r2(f.sinad_db)),
                ("enob_bits", j_r2(f.enob_bits)),
            ])
        })
        .collect();

    let param_sweeps: Vec<Json> = sim
        .param_sweeps
        .iter()
        .map(|ps| {
            let pts: Vec<Json> = ps
                .points
                .iter()
                .map(|pt| {
                    let op_v: Vec<(String, Json)> = pt
                        .op_voltages
                        .iter()
                        .map(|(k, &v)| (k.clone(), Json::Number((v * 1e5).round() / 1e5)))
                        .collect();
                    let tran_s: Vec<(String, Json)> = pt
                        .tran_summary
                        .iter()
                        .map(|(k, &v)| (k.clone(), Json::Number((v * 1e5).round() / 1e5)))
                        .collect();
                    Json::obj(vec![
                        ("value", Json::Number(pt.param_value)),
                        ("op_voltages_v", Json::Object(op_v)),
                        (
                            "ac_cutoff_hz",
                            pt.ac_cutoff_hz
                                .map(|f| Json::Number((f * 100.0).round() / 100.0))
                                .unwrap_or(Json::Null),
                        ),
                        (
                            "ac_passband_db",
                            pt.ac_passband_db
                                .map(|d| Json::Number((d * 100.0).round() / 100.0))
                                .unwrap_or(Json::Null),
                        ),
                        ("tran_avg", Json::Object(tran_s)),
                    ])
                })
                .collect();
            Json::obj(vec![
                ("target", Json::str_val(&ps.target)),
                ("log_scale", Json::Bool(ps.log_scale)),
                ("points", Json::Array(pts)),
            ])
        })
        .collect();

    let sparams_json: Vec<Json> = sim
        .sparams
        .iter()
        .map(|sp| {
            Json::obj(vec![
                ("port1", Json::str_val(&sp.port1_net)),
                ("port2", Json::str_val(&sp.port2_net)),
                ("z0_ohm", j_r2(sp.z0_ohm)),
                ("points", Json::Number(sp.points.len() as f64)),
                ("cutoff_3db_hz", j_opt_r2(sp.cutoff_3db_hz)),
                ("min_return_loss_db", j_r2(sp.min_return_loss_db)),
                ("max_return_loss_db", j_r2(sp.max_return_loss_db)),
                ("min_insertion_loss_db", j_r3(sp.min_insertion_loss_db)),
                ("max_vswr", j_r3(sp.max_vswr)),
                ("min_rollett_k", j_r4(sp.min_rollett_k)),
                ("max_delta_mag", j_r4(sp.max_delta_mag)),
                ("unconditionally_stable", Json::Bool(sp.unconditionally_stable)),
                ("group_delay_low_s", Json::Number(sp.group_delay_low_s)),
                ("group_delay_max_s", Json::Number(sp.group_delay_max_s)),
            ])
        })
        .collect();

    let corners_json: Vec<Json> = sim
        .worst_case_corners
        .iter()
        .map(|wc| {
            let r5 = |v: f64| (v * 1e5).round() / 1e5;
            let ch_to_j = |c: &crate::spice::CornerChannelStats| {
                Json::obj(vec![
                    ("nominal", Json::Number(r5(c.nominal))),
                    ("wc_min", Json::Number(r5(c.wc_min))),
                    ("wc_max", Json::Number(r5(c.wc_max))),
                    ("rss_delta", Json::Number(r5(c.rss_delta))),
                    ("min_corner", Json::str_val(&c.min_corner_desc)),
                    ("max_corner", Json::str_val(&c.max_corner_desc)),
                ])
            };
            let chs: Vec<(String, Json)> = wc
                .channels
                .iter()
                .map(|(k, st)| (k.clone(), ch_to_j(st)))
                .collect();
            Json::obj(vec![
                ("t_min_c", Json::Number(wc.t_min_c)),
                ("t_max_c", Json::Number(wc.t_max_c)),
                ("tol_pct", Json::Number((wc.tol_pct * 100.0).round() / 100.0)),
                ("param_count", Json::Number(wc.param_count as f64)),
                ("solves_count", Json::Number(wc.solves_count as f64)),
                ("channels", Json::Object(chs)),
                (
                    "ac_cutoff_hz",
                    wc.ac_cutoff_hz.as_ref().map(ch_to_j).unwrap_or(Json::Null),
                ),
            ])
        })
        .collect();

    let pdn_json: Vec<Json> = sim
        .pdn
        .iter()
        .map(|p| {
            let ars: Vec<Json> = p
                .anti_resonances
                .iter()
                .map(|&(fa, za)| Json::obj(vec![("freq_hz", j_r2(fa)), ("z_ohm", j_r4(za))]))
                .collect();
            Json::obj(vec![
                ("rail_net", Json::str_val(&p.rail_net)),
                ("z_target_ohm", j_r4(p.z_target_ohm)),
                ("z_min_ohm", j_r4(p.z_min_ohm)),
                ("f_min_hz", j_r2(p.f_min_hz)),
                ("z_max_ohm", j_r4(p.z_max_ohm)),
                ("f_max_hz", j_r2(p.f_max_hz)),
                ("anti_resonances", Json::Array(ars)),
                ("exceeds_target", Json::Bool(p.exceeds_target)),
            ])
        })
        .collect();

    let imp_json: Vec<Json> = sim
        .impedances
        .iter()
        .map(|z| {
            Json::obj(vec![
                ("kind", Json::str_val(if z.is_input { "zin" } else { "zout" })),
                ("node", Json::str_val(&z.node_net)),
                ("z_low_ohm", j_r4(z.z_low_ohm)),
                ("z_high_ohm", j_r4(z.z_high_ohm)),
                ("z_min_ohm", j_r4(z.z_min_ohm)),
                ("z_max_ohm", j_r4(z.z_max_ohm)),
            ])
        })
        .collect();

    let psrr_json: Vec<Json> = sim
        .psrr
        .iter()
        .map(|p| {
            Json::obj(vec![
                ("supply", Json::str_val(&p.supply_net)),
                ("output", Json::str_val(&p.output_net)),
                ("min_db_spec", j_r2(p.min_db_spec)),
                ("min_psrr_db", j_r2(p.min_psrr_db)),
                ("f_min_psrr_hz", j_r2(p.f_min_psrr_hz)),
                ("max_psrr_db", j_r2(p.max_psrr_db)),
                ("meets_spec", Json::Bool(p.meets_spec)),
            ])
        })
        .collect();

    let sens_json: Vec<Json> = sim
        .sensitivity
        .iter()
        .map(|s| {
            let entries: Vec<Json> = s
                .entries
                .iter()
                .map(|e| {
                    Json::obj(vec![
                        ("element", Json::str_val(&e.element)),
                        ("param", Json::str_val(&e.param)),
                        ("value", Json::Number(e.value)),
                        ("abs_sens", Json::Number(e.abs_sens)),
                        ("rel_sens", j_r4(e.rel_sens)),
                    ])
                })
                .collect();
            Json::obj(vec![
                ("output_net", Json::str_val(&s.output_net)),
                ("output_voltage_v", j_r4(s.output_voltage_v)),
                ("entries", Json::Array(entries)),
            ])
        })
        .collect();

    let tf_json: Vec<Json> = sim
        .transfer_functions
        .iter()
        .map(|t| {
            Json::obj(vec![
                ("output_net", Json::str_val(&t.output_net)),
                ("input_source", Json::str_val(&t.input_source)),
                ("gain", Json::Number(t.gain)),
                ("r_in_ohm", Json::Number(t.r_in_ohm)),
                ("r_out_ohm", Json::Number(t.r_out_ohm)),
            ])
        })
        .collect();

    let eff_json: Vec<Json> = sim
        .efficiency
        .iter()
        .map(|e| {
            let losses: Vec<Json> = e
                .losses
                .iter()
                .map(|l| {
                    Json::obj(vec![
                        ("designator", Json::str_val(&l.designator)),
                        ("power_w", j_r4(l.power_w)),
                        ("loss_share_pct", j_r2(l.loss_share_pct)),
                    ])
                })
                .collect();
            Json::obj(vec![
                ("input_source", Json::str_val(&e.input_source)),
                ("load_part", Json::str_val(&e.load_part)),
                ("p_in_w", j_r4(e.p_in_w)),
                ("p_out_w", j_r4(e.p_out_w)),
                ("p_loss_w", j_r4(e.p_loss_w)),
                ("efficiency_pct", j_r2(e.efficiency_pct)),
                ("min_eff_pct", j_r2(e.min_eff_pct)),
                ("output_v_avg", j_r4(e.output_v_avg)),
                ("output_ripple_pct", j_r3(e.output_ripple_pct)),
                ("meets_spec", Json::Bool(e.meets_spec)),
                ("losses", Json::Array(losses)),
            ])
        })
        .collect();

    let eye_json: Vec<Json> = sim
        .eye
        .iter()
        .map(|e| {
            Json::obj(vec![
                ("input_source", Json::str_val(&e.input_source)),
                ("output_net", Json::str_val(&e.output_net)),
                ("bitrate_bps", Json::Number(e.bitrate_bps)),
                ("bits", Json::Number(e.bits as f64)),
                ("eye_height_v", j_r4(e.eye_height_v)),
                ("eye_height_pct", j_r2(e.eye_height_pct)),
                ("eye_width_ui", j_r3(e.eye_width_ui)),
                ("jitter_pp_ps", j_r2(e.jitter_pp_ps)),
                ("min_eye_pct", j_r2(e.min_eye_pct)),
                ("meets_spec", Json::Bool(e.meets_spec)),
            ])
        })
        .collect();

    let inrush_json: Vec<Json> = sim
        .inrush
        .iter()
        .map(|r| {
            Json::obj(vec![
                ("source", Json::str_val(&r.source_name)),
                ("i_peak_a", j_r4(r.i_peak_a)),
                ("t_peak_s", Json::Number(r.t_peak_s)),
                ("i_steady_a", j_r4(r.i_steady_a)),
                ("surge_ratio", j_r2(r.surge_ratio)),
                ("i2t_a2s", Json::Number((r.i2t_a2s * 1e6).round() / 1e6)),
                ("charge_mc", j_r4(r.charge_c * 1e3)),
                ("max_i_a", j_r3(r.max_i_a)),
                ("max_i2t", r.max_i2t.map(Json::Number).unwrap_or(Json::Null)),
                ("meets_spec", Json::Bool(r.meets_spec)),
            ])
        })
        .collect();

    let pq_json: Vec<Json> = sim
        .power_quality
        .iter()
        .map(|q| {
            Json::obj(vec![
                ("source", Json::str_val(&q.source_name)),
                ("freq_hz", j_r2(q.freq_hz)),
                ("v_rms", j_r4(q.v_rms)),
                ("i_rms", j_r4(q.i_rms)),
                ("real_power_w", j_r4(q.real_power_w)),
                ("apparent_power_va", j_r4(q.apparent_power_va)),
                ("reactive_power_var", j_r4(q.reactive_power_var)),
                ("power_factor", j_r4(q.power_factor)),
                ("displacement_pf", j_r4(q.displacement_pf)),
                ("thd_i_pct", j_r2(q.thd_i_pct)),
                ("min_pf", j_r3(q.min_pf)),
                ("max_thd_pct", j_r2(q.max_thd_pct)),
                ("meets_spec", Json::Bool(q.meets_spec)),
            ])
        })
        .collect();

    Json::obj(vec![
        ("op", op_json),
        ("ac", Json::Array(ac_json)),
        ("transient", Json::Array(tran_json)),
        ("temp_sweeps", Json::Array(temp_sweeps)),
        ("monte_carlo", Json::Array(monte_carlo)),
        ("noise", Json::Array(noise_json)),
        ("fft", Json::Array(fft_json)),
        ("param_sweeps", Json::Array(param_sweeps)),
        ("sparams", Json::Array(sparams_json)),
        ("worst_case_corners", Json::Array(corners_json)),
        ("pdn_audit", Json::Array(pdn_json)),
        ("impedances", Json::Array(imp_json)),
        ("psrr", Json::Array(psrr_json)),
        ("sensitivity", Json::Array(sens_json)),
        ("transfer_function", Json::Array(tf_json)),
        ("efficiency", Json::Array(eff_json)),
        ("eye", Json::Array(eye_json)),
        ("inrush", Json::Array(inrush_json)),
        ("power_quality", Json::Array(pq_json)),
        ("assertions", Json::Array(assertions)),
    ])
}

#[inline(never)]
pub fn derating_to_json(der: &DeratingSummary) -> Json {
    let items: Vec<Json> = der
        .items
        .iter()
        .map(|it| {
            Json::obj(vec![
                ("designator", Json::str_val(&it.designator)),
                ("metric", Json::str_val(&it.metric)),
                ("actual", j_r4(it.actual)),
                ("rated", j_r4(it.rated)),
                ("stress_pct", j_r2(it.stress_pct)),
                ("status", Json::str_val(&it.status)),
            ])
        })
        .collect();
    Json::obj(vec![
        ("compliant", Json::Bool(der.compliant)),
        (
            "worst_designator",
            der.worst_designator
                .as_ref()
                .map(Json::str_val)
                .unwrap_or(Json::Null),
        ),
        ("worst_stress_pct", j_r2(der.worst_stress_pct)),
        ("items", Json::Array(items)),
    ])
}

#[inline(never)]
pub fn thermal_map_to_json(tm: &ThermalMapResult) -> Json {
    Json::obj(vec![
        ("t_amb_c", j_r2(tm.t_amb_c)),
        ("t_max_c", j_r2(tm.t_max_c)),
        ("t_avg_c", j_r2(tm.t_avg_c)),
        (
            "hotspot_mm",
            Json::Array(vec![j_r2(tm.hotspot_mm.0), j_r2(tm.hotspot_mm.1)]),
        ),
        ("total_power_w", j_r4(tm.total_power_w)),
    ])
}

#[inline(never)]
pub fn eval_summary_json(circuit: &Circuit, board: &PcbBoard, ev: &EvalReport) -> Json {
    Json::obj(vec![
        ("erc_errors", Json::Number(ev.erc_errors() as f64)),
        ("drc_errors", Json::Number(ev.drc_errors() as f64)),
        ("total_power_mw", j_r3(ev.total_power_w * 1000.0)),
        ("autofix_attempts", Json::Number(ev.autofix_attempts as f64)),
        ("autofix_applied", Json::Array(ev.autofix_applied.iter().map(Json::str_val).collect())),
        ("erc", Json::Array(ev.erc.iter().map(diag_to_json).collect())),
        ("drc", Json::Array(ev.drc.iter().map(diag_to_json).collect())),
        ("thermal", Json::Array(ev.thermal.iter().map(diag_to_json).collect())),
        ("thermal_map", thermal_map_to_json(&ev.thermal_map)),
        ("derating", derating_to_json(&ev.derating)),
        ("si_diagnostics", Json::Array(ev.si_diags.iter().map(diag_to_json).collect())),
        ("signal_integrity", si_to_json(&ev.si)),
        ("dfm_summary", dfm_to_json(&analyze_dfm(circuit, Some(board), 10))),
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
        ("teardrops", Json::Number(out.board.teardrops.len() as f64)),
        ("airwires", Json::Number(out.board.airwires.len() as f64)),
        ("erc_errors", Json::Number(out.eval.erc_errors() as f64)),
        ("drc_errors", Json::Number(out.eval.drc_errors() as f64)),
        ("erc", Json::Array(out.eval.erc.iter().map(diag_to_json).collect())),
        ("drc", Json::Array(out.eval.drc.iter().map(diag_to_json).collect())),
        ("thermal", Json::Array(out.eval.thermal.iter().map(diag_to_json).collect())),
        ("thermal_map", thermal_map_to_json(&out.eval.thermal_map)),
        ("derating", derating_to_json(&out.eval.derating)),
        ("dfm_summary", dfm_to_json(&analyze_dfm(&out.circuit, Some(&out.board), 10))),
        ("si_diagnostics", Json::Array(out.eval.si_diags.iter().map(diag_to_json).collect())),
        ("signal_integrity", si_to_json(&out.eval.si)),
        ("simulation", sim_to_json(&out.sim)),
        (
            "timings_ms",
            Json::obj(vec![
                ("compile", j_r2(out.timings.compile_ms)),
                ("sim", j_r2(out.timings.sim_ms)),
                ("layout_route", j_r2(out.timings.layout_route_ms)),
                ("render", j_r2(out.timings.render_ms)),
                ("export", j_r2(out.timings.export_ms)),
                ("total", j_r2(out.timings.total_ms)),
            ]),
        ),
        (
            "artifacts",
            Json::obj(vec![
                ("schematic_svg", j_path(&out.artifacts.schematic_svg)),
                ("schematic_png", j_path(&out.artifacts.schematic_png)),
                ("pcb_top_png", j_path(&out.artifacts.pcb_top_png)),
                ("pcb_bottom_png", j_path(&out.artifacts.pcb_bottom_png)),
                ("thermal_map_png", j_path(&out.artifacts.thermal_map_png)),
                ("drill_file", j_path(&out.artifacts.export.drill_file)),
                ("bom_csv", j_path(&out.artifacts.export.bom_file)),
                ("cpl_csv", j_path(&out.artifacts.export.cpl_file)),
                ("kicad_sch", j_path(&out.artifacts.export.kicad_sch)),
                ("kicad_pcb", j_path(&out.artifacts.export.kicad_pcb)),
                ("model_3d_glb", j_path(&out.artifacts.export.model_3d_glb)),
                ("board_dxf", j_path(&out.artifacts.export.board_dxf)),
                ("assembly_top_svg", j_path(&out.artifacts.export.assembly_top_svg)),
                ("assembly_bot_svg", j_opt_path(out.artifacts.export.assembly_bot_svg.as_ref())),
                ("html_viewer", j_opt_path(out.artifacts.html_viewer.as_ref())),
                ("fab_gerber_zip", j_opt_path(out.artifacts.fab_gerber_zip.as_ref())),
                (
                    "gerbers",
                    Json::Array(out.artifacts.export.gerber_files.iter().map(|p| j_path(p)).collect()),
                ),
            ]),
        ),
    ])
}
