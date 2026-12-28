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
    refresh_derating_with_sim, run_coupled_electro_thermal,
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
    let mut sim = run_all_simulations(&circuit)?;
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
    run_coupled_electro_thermal(&circuit, &board, &mut sim, &mut eval);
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
    Json::kv("code|severity|message", vec![Json::str_val(&d.code), Json::str_val(d.severity.as_str()), Json::str_val(&d.message)])
}

pub fn si_to_json(si: &SignalIntegrityReport) -> Json {
    let st = &si.stackup;
    let stackup = Json::kv("layers|thickness_mm|substrate_er|copper_oz|outer_h_mm|default_microstrip_z0_ohm|default_diff_z_ohm|inner_stripline_z0_ohm|recommended_50ohm_width_mm|recommended_90ohm_diff_width_mm", vec![Json::Number(st.layers as f64), j_r2(st.thickness_mm), j_r2(st.substrate_er), j_r2(st.copper_oz), j_r3(st.outer_h_mm), j_r2(st.default_microstrip_z0_ohm), j_r2(st.default_diff_z_ohm), j_opt_r2(st.inner_stripline_z0_ohm), j_r3(st.recommended_50ohm_width_mm), j_r3(st.recommended_90ohm_diff_width_mm)]);

    let nets: Vec<Json> = si
        .nets
        .iter()
        .map(|n| {
            Json::kv("net|topology|width_mm|gap_mm|computed_z_ohm|target_z_ohm|deviation_pct|recommended_width_mm|routed_length_mm|prop_delay_ps", vec![Json::str_val(&n.net_name), Json::str_val(&n.topology), j_r3(n.trace_width_mm), j_opt_r3(n.diff_gap_mm), j_r2(n.computed_z_ohm), j_opt_r2(n.target_z_ohm), j_opt_r2(n.deviation_pct), j_opt_r3(n.recommended_width_mm), j_r2(n.routed_length_mm), j_r2(n.prop_delay_ps)])
        })
        .collect();

    let diff_pairs: Vec<Json> = si
        .diff_pairs
        .iter()
        .map(|dp| {
            Json::kv("pair|net_p|net_n|length_p_mm|length_n_mm|skew_mm|skew_ps|z_diff_ohm", vec![Json::str_val(&dp.pair_name), Json::str_val(&dp.net_p), Json::str_val(&dp.net_n), j_r2(dp.length_p_mm), j_r2(dp.length_n_mm), j_r2(dp.skew_mm), j_r2(dp.skew_ps), j_r2(dp.z_diff_ohm)])
        })
        .collect();

    let ampacity: Vec<Json> = si
        .ampacity
        .iter()
        .map(|a| {
            Json::kv("net|current_a|trace_width_mm|is_inner|delta_t_c|ampacity_10c_a|recommended_width_10c_mm|recommended_width_20c_mm", vec![Json::str_val(&a.net_name), j_r3(a.current_a), j_r3(a.trace_width_mm), Json::Bool(a.is_inner), j_r2(a.delta_t_c), j_r3(a.ampacity_10c_a), j_r3(a.recommended_width_10c_mm), j_r3(a.recommended_width_20c_mm)])
        })
        .collect();

    let crosstalk: Vec<Json> = si
        .crosstalk
        .iter()
        .map(|ct| {
            Json::kv("net_a|net_b|layer|parallel_length_mm|spacing_mm|min_3w_spacing_mm|kb_ratio|crosstalk_pct|violates_3w", vec![Json::str_val(&ct.net_a), Json::str_val(&ct.net_b), Json::str_val(&ct.layer), j_r2(ct.parallel_length_mm), j_r3(ct.spacing_mm), j_r3(ct.min_3w_spacing_mm), j_r3(ct.kb_ratio), j_r2(ct.crosstalk_pct), Json::Bool(ct.violates_3w)])
        })
        .collect();

    let ir_drop: Vec<Json> = si
        .ir_drop
        .iter()
        .map(|ir| {
            Json::kv("net|rail_voltage_v|current_a|trace_length_mm|via_count|resistance_ohm|voltage_drop_mv|drop_pct|joule_loss_mw|exceeds_limit", vec![Json::str_val(&ir.net_name), j_r3(ir.rail_voltage_v), j_r3(ir.current_a), j_r2(ir.trace_length_mm), Json::Number(ir.via_count as f64), j_r4(ir.resistance_ohm), j_r2(ir.voltage_drop_mv), j_r2(ir.drop_pct), j_r2(ir.joule_loss_mw), Json::Bool(ir.exceeds_limit)])
        })
        .collect();

    let post_route_si: Vec<Json> = si
        .post_route_si
        .iter()
        .map(|pr| {
            Json::kv("net|length_mm|z0_ohm|td_ps|r_source_ohm|overshoot_pct|max_overshoot_pct|recommended_series_r_ohm|exceeds_limit", vec![Json::str_val(&pr.net_name), j_r2(pr.length_mm), j_r2(pr.z0_ohm), j_r2(pr.td_ps), j_r2(pr.r_source_ohm), j_r2(pr.overshoot_pct), j_r2(pr.max_overshoot_pct), j_r2(pr.recommended_series_r_ohm), Json::Bool(pr.exceeds_limit)])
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
                    Json::kv("net|length_mm|add_length_mm", vec![Json::str_val(&m.net_name), j_r2(m.length_mm), j_r2(m.add_length_mm)])
                })
                .collect();
            Json::kv("group|tol_mm|min_length_mm|max_length_mm|skew_mm|skew_ps|exceeds_tol|members", vec![Json::str_val(&bs.group_name), j_r2(bs.tol_mm), j_r2(bs.min_length_mm), j_r2(bs.max_length_mm), j_r2(bs.skew_mm), j_r2(bs.skew_ps), Json::Bool(bs.exceeds_tol), Json::Array(mems)])
        })
        .collect();

    let stubs: Vec<Json> = si
        .stubs
        .iter()
        .map(|s| {
            Json::kv("net|kind|layer|length_mm|eps_eff|f_null_ghz|x_mm|y_mm|exceeds_limit", vec![Json::str_val(&s.net_name), Json::str_val(&s.kind), Json::str_val(&s.layer), j_r3(s.length_mm), j_r3(s.eps_eff), j_r3(s.f_null_ghz), j_r2(s.x_mm), j_r2(s.y_mm), Json::Bool(s.exceeds_limit)])
        })
        .collect();

    let return_path: Vec<Json> = si
        .return_path
        .iter()
        .map(|r| {
            Json::kv("net|layer|cause|cross_mm|detour_mm|delta_l_nh|x_mm|y_mm|exceeds_limit", vec![Json::str_val(&r.net_name), Json::str_val(&r.layer), Json::str_val(&r.cause), j_r3(r.cross_mm), j_r3(r.detour_mm), j_r3(r.delta_l_nh), j_r2(r.x_mm), j_r2(r.y_mm), Json::Bool(r.exceeds_limit)])
        })
        .collect();

    let diff_coupling: Vec<Json> = si
        .diff_coupling
        .iter()
        .map(|d| {
            Json::kv("pair|net_p|net_n|target_gap_mm|coupled_length_mm|total_length_mm|coupled_pct|max_uncoupled_mm|avg_gap_mm|exceeds_limit", vec![Json::str_val(&d.pair_name), Json::str_val(&d.net_p), Json::str_val(&d.net_n), j_r3(d.target_gap_mm), j_r2(d.coupled_length_mm), j_r2(d.total_length_mm), j_r2(d.coupled_pct), j_r2(d.max_uncoupled_mm), j_r3(d.avg_gap_mm), Json::Bool(d.exceeds_limit)])
        })
        .collect();

    let insertion_loss: Vec<Json> = si
        .insertion_loss
        .iter()
        .map(|il| {
            Json::kv("net|topology|length_mm|z0_ohm|alpha_1ghz_db_cm|il_1ghz_db|il_5ghz_db|il_10ghz_db", vec![Json::str_val(&il.net_name), Json::str_val(&il.topology), j_r2(il.length_mm), j_r2(il.z0_ohm), j_r4(il.alpha_1ghz_db_cm), j_r3(il.il_1ghz_db), j_r3(il.il_5ghz_db), j_r3(il.il_10ghz_db)])
        })
        .collect();

    let via_impedance: Vec<Json> = si
        .via_impedance
        .iter()
        .map(|v| {
            Json::kv("net|x_mm|y_mm|drill_mm|pad_mm|antipad_mm|l_via_nh|c_via_pf|z_via_ohm|target_z0_ohm|mismatch_pct|gamma_mag|exceeds_limit", vec![Json::str_val(&v.net_name), j_r2(v.x_mm), j_r2(v.y_mm), j_r3(v.drill_mm), j_r3(v.pad_mm), j_r3(v.antipad_mm), j_r3(v.l_via_nh), j_r3(v.c_via_pf), j_r2(v.z_via_ohm), j_r2(v.target_z0_ohm), j_r2(v.mismatch_pct), j_r4(v.gamma_mag), Json::Bool(v.exceeds_limit)])
        })
        .collect();

    Json::kv("stackup|controlled_nets|diff_pairs|ampacity|crosstalk|ir_drop|post_route_si|bus_skew|stubs|return_path|diff_coupling|insertion_loss|via_impedance", vec![stackup, Json::Array(nets), Json::Array(diff_pairs), Json::Array(ampacity), Json::Array(crosstalk), Json::Array(ir_drop), Json::Array(post_route_si), Json::Array(bus_skew), Json::Array(stubs), Json::Array(return_path), Json::Array(diff_coupling), Json::Array(insertion_loss), Json::Array(via_impedance)])
}

fn mc_stats_to_json(st: &McChannelStats) -> Json {
    Json::kv("nominal|min|max|mean|std_dev", vec![j_r4(st.nominal), j_r4(st.min), j_r4(st.max), j_r4(st.mean), j_r4(st.std_dev)])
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
                    Json::kv("designator|power_mw|current_ma|temp_rise_c", vec![Json::str_val(&pp.designator), Json::Number((pp.power_w * 1000.0 * 1000.0).round() / 1000.0), Json::Number((pp.current_a * 1000.0 * 1000.0).round() / 1000.0), Json::Number((pp.temp_rise_c * 100.0).round() / 100.0)])
                })
                .collect();
            Json::kv("iterations|total_power_mw|node_voltages_v|part_powers", vec![Json::Number(op.iterations as f64), Json::Number((op.total_power_w * 1000.0 * 1000.0).round() / 1000.0), Json::Object(nodes), Json::Array(powers)])
        }
        None => Json::Null,
    };

    let ac_json: Vec<Json> = sim
        .ac
        .iter()
        .map(|a| {
            Json::kv("output_net|passband_db|cutoff_3db_hz|phase_at_cutoff_deg|stability|group_delay_low_s|group_delay_max_s|group_delay_at_cutoff_s|peak_freq_hz|peak_db|peaking_db|bw_3db_hz|q_factor", vec![Json::str_val(&a.output_net), j_r2(a.passband_db), j_opt_r2(a.cutoff_3db_hz), j_opt_r2(a.phase_at_cutoff_deg), Json::kv("unity_gain_hz|phase_margin_deg|phase_180_hz|gain_margin_db|resonant_peaking_db", vec![j_opt_r2(a.stability.unity_gain_hz), j_opt_r2(a.stability.phase_margin_deg), j_opt_r2(a.stability.phase_180_hz), j_opt_r2(a.stability.gain_margin_db), j_r2(a.stability.resonant_peaking_db)]), Json::Number(a.group_delay_low_s), Json::Number(a.group_delay_max_s), a.group_delay_at_cutoff_s.map(Json::Number).unwrap_or(Json::Null), j_r2(a.peak_freq_hz), j_r2(a.peak_db), j_r2(a.peaking_db), j_opt_r2(a.bw_3db_hz), j_opt_r2(a.q_factor)])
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
                        Json::kv("min_v|max_v|avg_v|vpp_v|rms_v|ripple_vpp_v|rise_time_s|overshoot_pct|settling_time_s", vec![j_r4(st.min), j_r4(st.max), j_r4(st.avg), j_r4(st.vpp), j_r4(st.rms), j_r4(st.ripple_vpp), st.rise_time_s.map(Json::Number).unwrap_or(Json::Null), j_opt_r2(st.overshoot_pct), st.settling_time_s.map(Json::Number).unwrap_or(Json::Null)]),
                    )
                })
                .collect();
            Json::kv("samples|channels", vec![Json::Number(t.time_s.len() as f64), Json::Object(stats)])
        })
        .collect();

    let assertions: Vec<Json> = sim
        .assertions
        .iter()
        .map(|a| {
            Json::kv("description|passed|actual", vec![Json::str_val(&a.description), Json::Bool(a.passed), Json::Number(a.actual)])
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
            Json::kv("temps_c|traces_v", vec![Json::Array(ts.temps_c.iter().map(|&t| Json::Number((t * 100.0).round() / 100.0)).collect()), Json::Object(traces)])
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
                    Json::kv("metric|lsl|usl|mean|std_dev|yield_pct|cpk", vec![Json::str_val(&ys.metric), j_opt_r3(ys.lsl), j_opt_r3(ys.usl), j_r4(ys.mean), j_r4(ys.std_dev), j_r2(ys.yield_pct), j_opt_r2(ys.cpk)])
                })
                .collect();
            Json::kv("runs|seed|tol_pct|overall_yield_pct|channels|ac_cutoff_hz|yields|assertions_passed|assertions_total", vec![Json::Number(mc.runs as f64), Json::Number(mc.seed as f64), j_r2(mc.tol_pct), j_r2(mc.overall_yield_pct), Json::Object(channels), mc.ac_cutoff_hz
                        .as_ref()
                        .map(mc_stats_to_json)
                        .unwrap_or(Json::Null), Json::Array(yields_j), Json::Number(mc.assertions_passed as f64), Json::Number(mc.assertions_total as f64)])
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
                    Json::kv("part|pct", vec![Json::str_val(name), Json::Number((pct * 100.0).round() / 100.0)])
                })
                .collect();
            Json::kv("output_net|total_rms_uv|snr_db|peak_spot_nv_rt_hz|top_contributors", vec![Json::str_val(&n.output_net), Json::Number((n.total_rms_uv * 1000.0).round() / 1000.0), Json::Number((n.snr_db * 100.0).round() / 100.0), Json::Number((n.peak_spot_nv_rt_hz * 1000.0).round() / 1000.0), Json::Array(contribs)])
        })
        .collect();

    let fft_json: Vec<Json> = sim
        .fft
        .iter()
        .map(|f| {
            Json::kv("net|fft_points|fundamental_hz|fundamental_v_peak|thd_pct|thd_db|sfdr_db|sinad_db|enob_bits", vec![Json::str_val(&f.net_name), Json::Number(f.fft_points as f64), j_r2(f.fundamental_hz), j_r4(f.fundamental_v_peak), j_r4(f.thd_pct), j_r2(f.thd_db), j_r2(f.sfdr_db), j_r2(f.sinad_db), j_r2(f.enob_bits)])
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
                    Json::kv("value|op_voltages_v|ac_cutoff_hz|ac_passband_db|tran_avg", vec![Json::Number(pt.param_value), Json::Object(op_v), pt.ac_cutoff_hz
                                .map(|f| Json::Number((f * 100.0).round() / 100.0))
                                .unwrap_or(Json::Null), pt.ac_passband_db
                                .map(|d| Json::Number((d * 100.0).round() / 100.0))
                                .unwrap_or(Json::Null), Json::Object(tran_s)])
                })
                .collect();
            Json::kv("target|log_scale|points", vec![Json::str_val(&ps.target), Json::Bool(ps.log_scale), Json::Array(pts)])
        })
        .collect();

    let sparams_json: Vec<Json> = sim
        .sparams
        .iter()
        .map(|sp| {
            Json::kv("port1|port2|z0_ohm|points|cutoff_3db_hz|min_return_loss_db|max_return_loss_db|min_insertion_loss_db|max_vswr|min_rollett_k|max_delta_mag|unconditionally_stable|group_delay_low_s|group_delay_max_s", vec![Json::str_val(&sp.port1_net), Json::str_val(&sp.port2_net), j_r2(sp.z0_ohm), Json::Number(sp.points.len() as f64), j_opt_r2(sp.cutoff_3db_hz), j_r2(sp.min_return_loss_db), j_r2(sp.max_return_loss_db), j_r3(sp.min_insertion_loss_db), j_r3(sp.max_vswr), j_r4(sp.min_rollett_k), j_r4(sp.max_delta_mag), Json::Bool(sp.unconditionally_stable), Json::Number(sp.group_delay_low_s), Json::Number(sp.group_delay_max_s)])
        })
        .collect();

    let corners_json: Vec<Json> = sim
        .worst_case_corners
        .iter()
        .map(|wc| {
            let r5 = |v: f64| (v * 1e5).round() / 1e5;
            let ch_to_j = |c: &crate::spice::CornerChannelStats| {
                Json::kv("nominal|wc_min|wc_max|rss_delta|min_corner|max_corner", vec![Json::Number(r5(c.nominal)), Json::Number(r5(c.wc_min)), Json::Number(r5(c.wc_max)), Json::Number(r5(c.rss_delta)), Json::str_val(&c.min_corner_desc), Json::str_val(&c.max_corner_desc)])
            };
            let chs: Vec<(String, Json)> = wc
                .channels
                .iter()
                .map(|(k, st)| (k.clone(), ch_to_j(st)))
                .collect();
            Json::kv("t_min_c|t_max_c|tol_pct|param_count|solves_count|channels|ac_cutoff_hz", vec![Json::Number(wc.t_min_c), Json::Number(wc.t_max_c), Json::Number((wc.tol_pct * 100.0).round() / 100.0), Json::Number(wc.param_count as f64), Json::Number(wc.solves_count as f64), Json::Object(chs), wc.ac_cutoff_hz.as_ref().map(ch_to_j).unwrap_or(Json::Null),])
        })
        .collect();

    let pdn_json: Vec<Json> = sim
        .pdn
        .iter()
        .map(|p| {
            let ars: Vec<Json> = p
                .anti_resonances
                .iter()
                .map(|&(fa, za)| Json::kv("freq_hz|z_ohm", vec![j_r2(fa), j_r4(za)]))
                .collect();
            Json::kv("rail_net|z_target_ohm|z_min_ohm|f_min_hz|z_max_ohm|f_max_hz|anti_resonances|exceeds_target", vec![Json::str_val(&p.rail_net), j_r4(p.z_target_ohm), j_r4(p.z_min_ohm), j_r2(p.f_min_hz), j_r4(p.z_max_ohm), j_r2(p.f_max_hz), Json::Array(ars), Json::Bool(p.exceeds_target)])
        })
        .collect();

    let imp_json: Vec<Json> = sim
        .impedances
        .iter()
        .map(|z| {
            Json::kv("kind|node|z_low_ohm|z_high_ohm|z_min_ohm|z_max_ohm", vec![Json::str_val(if z.is_input { "zin" } else { "zout" }), Json::str_val(&z.node_net), j_r4(z.z_low_ohm), j_r4(z.z_high_ohm), j_r4(z.z_min_ohm), j_r4(z.z_max_ohm)])
        })
        .collect();

    let psrr_json: Vec<Json> = sim
        .psrr
        .iter()
        .map(|p| {
            Json::kv("supply|output|min_db_spec|min_psrr_db|f_min_psrr_hz|max_psrr_db|meets_spec", vec![Json::str_val(&p.supply_net), Json::str_val(&p.output_net), j_r2(p.min_db_spec), j_r2(p.min_psrr_db), j_r2(p.f_min_psrr_hz), j_r2(p.max_psrr_db), Json::Bool(p.meets_spec)])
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
                    Json::kv("element|param|value|abs_sens|rel_sens", vec![Json::str_val(&e.element), Json::str_val(&e.param), Json::Number(e.value), Json::Number(e.abs_sens), j_r4(e.rel_sens)])
                })
                .collect();
            Json::kv("output_net|output_voltage_v|entries", vec![Json::str_val(&s.output_net), j_r4(s.output_voltage_v), Json::Array(entries)])
        })
        .collect();

    let tf_json: Vec<Json> = sim
        .transfer_functions
        .iter()
        .map(|t| {
            Json::kv("output_net|input_source|gain|r_in_ohm|r_out_ohm", vec![Json::str_val(&t.output_net), Json::str_val(&t.input_source), Json::Number(t.gain), Json::Number(t.r_in_ohm), Json::Number(t.r_out_ohm)])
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
                    Json::kv("designator|power_w|loss_share_pct", vec![Json::str_val(&l.designator), j_r4(l.power_w), j_r2(l.loss_share_pct)])
                })
                .collect();
            Json::kv("input_source|load_part|p_in_w|p_out_w|p_loss_w|efficiency_pct|min_eff_pct|output_v_avg|output_ripple_pct|meets_spec|losses", vec![Json::str_val(&e.input_source), Json::str_val(&e.load_part), j_r4(e.p_in_w), j_r4(e.p_out_w), j_r4(e.p_loss_w), j_r2(e.efficiency_pct), j_r2(e.min_eff_pct), j_r4(e.output_v_avg), j_r3(e.output_ripple_pct), Json::Bool(e.meets_spec), Json::Array(losses)])
        })
        .collect();

    let eye_json: Vec<Json> = sim
        .eye
        .iter()
        .map(|e| {
            Json::kv("input_source|output_net|bitrate_bps|bits|eye_height_v|eye_height_pct|eye_width_ui|jitter_pp_ps|min_eye_pct|meets_spec", vec![Json::str_val(&e.input_source), Json::str_val(&e.output_net), Json::Number(e.bitrate_bps), Json::Number(e.bits as f64), j_r4(e.eye_height_v), j_r2(e.eye_height_pct), j_r3(e.eye_width_ui), j_r2(e.jitter_pp_ps), j_r2(e.min_eye_pct), Json::Bool(e.meets_spec)])
        })
        .collect();

    let inrush_json: Vec<Json> = sim
        .inrush
        .iter()
        .map(|r| {
            Json::kv("source|i_peak_a|t_peak_s|i_steady_a|surge_ratio|i2t_a2s|charge_mc|max_i_a|max_i2t|meets_spec", vec![Json::str_val(&r.source_name), j_r4(r.i_peak_a), Json::Number(r.t_peak_s), j_r4(r.i_steady_a), j_r2(r.surge_ratio), Json::Number((r.i2t_a2s * 1e6).round() / 1e6), j_r4(r.charge_c * 1e3), j_r3(r.max_i_a), r.max_i2t.map(Json::Number).unwrap_or(Json::Null), Json::Bool(r.meets_spec)])
        })
        .collect();

    let pq_json: Vec<Json> = sim
        .power_quality
        .iter()
        .map(|q| {
            Json::kv("source|freq_hz|v_rms|i_rms|real_power_w|apparent_power_va|reactive_power_var|power_factor|displacement_pf|thd_i_pct|min_pf|max_thd_pct|meets_spec", vec![Json::str_val(&q.source_name), j_r2(q.freq_hz), j_r4(q.v_rms), j_r4(q.i_rms), j_r4(q.real_power_w), j_r4(q.apparent_power_va), j_r4(q.reactive_power_var), j_r4(q.power_factor), j_r4(q.displacement_pf), j_r2(q.thd_i_pct), j_r3(q.min_pf), j_r2(q.max_thd_pct), Json::Bool(q.meets_spec)])
        })
        .collect();

    let et_json = match &sim.electro_thermal {
        Some(et) => {
            let pts: Vec<Json> = et
                .part_temps_c
                .iter()
                .map(|(d, t)| Json::kv("designator|temp_c", vec![Json::str_val(d), j_r2(*t)]))
                .collect();
            let hist: Vec<Json> = et.t_history_c.iter().map(|&t| j_r2(t)).collect();
            Json::kv("iterations|converged|runaway|runaway_limit_c|initial_t_max_c|final_t_max_c|initial_total_power_w|final_total_power_w|max_delta_t_c|t_history_c|part_temps_c", vec![Json::Number(et.iterations as f64), Json::Bool(et.converged), Json::Bool(et.runaway), j_r2(et.runaway_limit_c), j_r2(et.initial_t_max_c), j_r2(et.final_t_max_c), j_r4(et.initial_total_power_w), j_r4(et.final_total_power_w), j_r3(et.max_delta_t_c), Json::Array(hist), Json::Array(pts)])
        }
        None => Json::Null,
    };

    Json::kv("op|ac|transient|temp_sweeps|monte_carlo|noise|fft|param_sweeps|sparams|worst_case_corners|pdn_audit|impedances|psrr|sensitivity|transfer_function|efficiency|eye|inrush|power_quality|electro_thermal|assertions", vec![op_json, Json::Array(ac_json), Json::Array(tran_json), Json::Array(temp_sweeps), Json::Array(monte_carlo), Json::Array(noise_json), Json::Array(fft_json), Json::Array(param_sweeps), Json::Array(sparams_json), Json::Array(corners_json), Json::Array(pdn_json), Json::Array(imp_json), Json::Array(psrr_json), Json::Array(sens_json), Json::Array(tf_json), Json::Array(eff_json), Json::Array(eye_json), Json::Array(inrush_json), Json::Array(pq_json), et_json, Json::Array(assertions)])
}

#[inline(never)]
pub fn derating_to_json(der: &DeratingSummary) -> Json {
    let items: Vec<Json> = der
        .items
        .iter()
        .map(|it| {
            Json::kv("designator|metric|actual|rated|stress_pct|status", vec![Json::str_val(&it.designator), Json::str_val(&it.metric), j_r4(it.actual), j_r4(it.rated), j_r2(it.stress_pct), Json::str_val(&it.status)])
        })
        .collect();
    Json::kv("compliant|worst_designator|worst_stress_pct|items", vec![Json::Bool(der.compliant), der.worst_designator
                .as_ref()
                .map(Json::str_val)
                .unwrap_or(Json::Null), j_r2(der.worst_stress_pct), Json::Array(items)])
}

#[inline(never)]
pub fn thermal_map_to_json(tm: &ThermalMapResult) -> Json {
    Json::kv("t_amb_c|t_max_c|t_avg_c|hotspot_mm|total_power_w|trace_joule_w", vec![j_r2(tm.t_amb_c), j_r2(tm.t_max_c), j_r2(tm.t_avg_c), Json::Array(vec![j_r2(tm.hotspot_mm.0), j_r2(tm.hotspot_mm.1)]), j_r4(tm.total_power_w), j_r4(tm.trace_joule_w)])
}

#[inline(never)]
pub fn eval_summary_json(circuit: &Circuit, board: &PcbBoard, ev: &EvalReport) -> Json {
    Json::kv("erc_errors|drc_errors|total_power_mw|autofix_attempts|autofix_applied|erc|drc|thermal|thermal_map|derating|si_diagnostics|signal_integrity|dfm_summary", vec![Json::Number(ev.erc_errors() as f64), Json::Number(ev.drc_errors() as f64), j_r3(ev.total_power_w * 1000.0), Json::Number(ev.autofix_attempts as f64), Json::Array(ev.autofix_applied.iter().map(Json::str_val).collect()), Json::Array(ev.erc.iter().map(diag_to_json).collect()), Json::Array(ev.drc.iter().map(diag_to_json).collect()), Json::Array(ev.thermal.iter().map(diag_to_json).collect()), thermal_map_to_json(&ev.thermal_map), derating_to_json(&ev.derating), Json::Array(ev.si_diags.iter().map(diag_to_json).collect()), si_to_json(&ev.si), dfm_to_json(&analyze_dfm(circuit, Some(board), 10))])
}

pub fn outcome_to_json(out: &BuildOutcome) -> Json {
    Json::kv("board|dimensions_mm|layers|parts|nets|routing_pct|trace_length_mm|vias|teardrops|airwires|erc_errors|drc_errors|erc|drc|thermal|thermal_map|derating|dfm_summary|si_diagnostics|signal_integrity|simulation|timings_ms|artifacts", vec![Json::str_val(&out.circuit.board.name), Json::Array(vec![
                Json::Number(out.board.width_mm),
                Json::Number(out.board.height_mm),
            ]), Json::Number(out.board.layers as f64), Json::Number(out.circuit.parts.len() as f64), Json::Number(out.circuit.nets.len() as f64), Json::Number((out.board.routing_completion_pct(&out.circuit) * 100.0).round() / 100.0), Json::Number((out.board.total_trace_length_mm() * 100.0).round() / 100.0), Json::Number(out.board.vias.len() as f64), Json::Number(out.board.teardrops.len() as f64), Json::Number(out.board.airwires.len() as f64), Json::Number(out.eval.erc_errors() as f64), Json::Number(out.eval.drc_errors() as f64), Json::Array(out.eval.erc.iter().map(diag_to_json).collect()), Json::Array(out.eval.drc.iter().map(diag_to_json).collect()), Json::Array(out.eval.thermal.iter().map(diag_to_json).collect()), thermal_map_to_json(&out.eval.thermal_map), derating_to_json(&out.eval.derating), dfm_to_json(&analyze_dfm(&out.circuit, Some(&out.board), 10)), Json::Array(out.eval.si_diags.iter().map(diag_to_json).collect()), si_to_json(&out.eval.si), sim_to_json(&out.sim), Json::kv("compile|sim|layout_route|render|export|total", vec![j_r2(out.timings.compile_ms), j_r2(out.timings.sim_ms), j_r2(out.timings.layout_route_ms), j_r2(out.timings.render_ms), j_r2(out.timings.export_ms), j_r2(out.timings.total_ms)]), Json::kv("schematic_svg|schematic_png|pcb_top_png|pcb_bottom_png|thermal_map_png|drill_file|bom_csv|cpl_csv|kicad_sch|kicad_pcb|model_3d_glb|board_dxf|assembly_top_svg|assembly_bot_svg|html_viewer|fab_gerber_zip|gerbers", vec![j_path(&out.artifacts.schematic_svg), j_path(&out.artifacts.schematic_png), j_path(&out.artifacts.pcb_top_png), j_path(&out.artifacts.pcb_bottom_png), j_path(&out.artifacts.thermal_map_png), j_path(&out.artifacts.export.drill_file), j_path(&out.artifacts.export.bom_file), j_path(&out.artifacts.export.cpl_file), j_path(&out.artifacts.export.kicad_sch), j_path(&out.artifacts.export.kicad_pcb), j_path(&out.artifacts.export.model_3d_glb), j_path(&out.artifacts.export.board_dxf), j_path(&out.artifacts.export.assembly_top_svg), j_opt_path(out.artifacts.export.assembly_bot_svg.as_ref()), j_opt_path(out.artifacts.html_viewer.as_ref()), j_opt_path(out.artifacts.fab_gerber_zip.as_ref()), Json::Array(out.artifacts.export.gerber_files.iter().map(|p| j_path(p)).collect()),]),])
}
