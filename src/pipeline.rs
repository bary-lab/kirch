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
    autofix_high_current_net_widths, evaluate_hardware, refresh_derating_with_sim,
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
use crate::pcb_render::{PcbViewSide, generate_copper_pours, place_silkscreen_labels, render_pcb_png};
use crate::plot::{
    render_bode_png, render_dc_sweep_png, render_fft_png, render_noise_png, render_pdn_png,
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
    pub pcb_top_png: PathBuf,
    pub pcb_bottom_png: PathBuf,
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

#[inline(never)]
fn indexed_png_path(out_dir: &Path, stem: &str, i: usize) -> PathBuf {
    out_dir.join(if i == 0 {
        format!("{stem}.png")
    } else {
        format!("{stem}_{}.png", i + 1)
    })
}

#[inline(never)]
fn j_opt_r2(v: Option<f64>) -> Json {
    v.map(|x| Json::Number((x * 100.0).round() / 100.0))
        .unwrap_or(Json::Null)
}

#[inline(never)]
fn j_r2(x: f64) -> Json {
    Json::Number((x * 100.0).round() / 100.0)
}

#[inline(never)]
fn j_r4(x: f64) -> Json {
    Json::Number((x * 1e4).round() / 1e4)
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

    let mut transient_pngs = Vec::new();
    for (i, tr) in sim.transients.iter().enumerate() {
        let p = indexed_png_path(out_dir, "waveform_transient", i);
        render_transient_png(&circuit.board.name, tr, &p)?;
        transient_pngs.push(p);
    }

    let mut bode_pngs = Vec::new();
    for (i, ac) in sim.ac.iter().enumerate() {
        let p = indexed_png_path(out_dir, "bode_ac", i);
        render_bode_png(&circuit.board.name, ac, &p)?;
        bode_pngs.push(p);
    }

    let mut dc_pngs = Vec::new();
    for (i, dc) in sim.dc_sweeps.iter().enumerate() {
        let p = indexed_png_path(out_dir, "dc_sweep", i);
        render_dc_sweep_png(&circuit.board.name, dc, &p)?;
        dc_pngs.push(p);
    }

    let mut noise_pngs = Vec::new();
    for (i, ns) in sim.noise.iter().enumerate() {
        let p = indexed_png_path(out_dir, "noise_psd", i);
        render_noise_png(&circuit.board.name, ns, &p)?;
        noise_pngs.push(p);
    }

    let mut fft_pngs = Vec::new();
    for (i, ff) in sim.fft.iter().enumerate() {
        let p = indexed_png_path(out_dir, "fft_spectrum", i);
        render_fft_png(&circuit.board.name, ff, &p)?;
        fft_pngs.push(p);
    }

    let mut pdn_pngs = Vec::new();
    for (i, pdn) in sim.pdn.iter().enumerate() {
        let p = indexed_png_path(out_dir, "pdn_impedance", i);
        render_pdn_png(&circuit.board.name, pdn, &p)?;
        pdn_pngs.push(p);
    }

    let pcb_top_png = out_dir.join("pcb_top.png");
    let pcb_bottom_png = out_dir.join("pcb_bottom.png");
    render_pcb_png(&circuit, &board, PcbViewSide::Top, &pcb_top_png)?;
    render_pcb_png(&circuit, &board, PcbViewSide::Bottom, &pcb_bottom_png)?;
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
            transient_pngs,
            bode_pngs,
            dc_pngs,
            noise_pngs,
            fft_pngs,
            pdn_pngs,
            pcb_top_png,
            pcb_bottom_png,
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
    let r2 = |v: f64| (v * 100.0).round() / 100.0;
    let r3 = |v: f64| (v * 1000.0).round() / 1000.0;
    let st = &si.stackup;
    let stackup = Json::obj(vec![
        ("layers", Json::Number(st.layers as f64)),
        ("thickness_mm", Json::Number(r2(st.thickness_mm))),
        ("substrate_er", Json::Number(r2(st.substrate_er))),
        ("copper_oz", Json::Number(r2(st.copper_oz))),
        ("outer_h_mm", Json::Number(r3(st.outer_h_mm))),
        ("default_microstrip_z0_ohm", Json::Number(r2(st.default_microstrip_z0_ohm))),
        ("default_diff_z_ohm", Json::Number(r2(st.default_diff_z_ohm))),
        (
            "inner_stripline_z0_ohm",
            st.inner_stripline_z0_ohm
                .map(|z| Json::Number(r2(z)))
                .unwrap_or(Json::Null),
        ),
        ("recommended_50ohm_width_mm", Json::Number(r3(st.recommended_50ohm_width_mm))),
        ("recommended_90ohm_diff_width_mm", Json::Number(r3(st.recommended_90ohm_diff_width_mm))),
    ]);

    let nets: Vec<Json> = si
        .nets
        .iter()
        .map(|n| {
            Json::obj(vec![
                ("net", Json::str_val(&n.net_name)),
                ("topology", Json::str_val(&n.topology)),
                ("width_mm", Json::Number(r3(n.trace_width_mm))),
                ("gap_mm", n.diff_gap_mm.map(|g| Json::Number(r3(g))).unwrap_or(Json::Null)),
                ("computed_z_ohm", Json::Number(r2(n.computed_z_ohm))),
                ("target_z_ohm", n.target_z_ohm.map(|z| Json::Number(r2(z))).unwrap_or(Json::Null)),
                ("deviation_pct", n.deviation_pct.map(|d| Json::Number(r2(d))).unwrap_or(Json::Null)),
                (
                    "recommended_width_mm",
                    n.recommended_width_mm
                        .map(|w| Json::Number(r3(w)))
                        .unwrap_or(Json::Null),
                ),
                ("routed_length_mm", Json::Number(r2(n.routed_length_mm))),
                ("prop_delay_ps", Json::Number(r2(n.prop_delay_ps))),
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
                ("length_p_mm", Json::Number(r2(dp.length_p_mm))),
                ("length_n_mm", Json::Number(r2(dp.length_n_mm))),
                ("skew_mm", Json::Number(r2(dp.skew_mm))),
                ("skew_ps", Json::Number(r2(dp.skew_ps))),
                ("z_diff_ohm", Json::Number(r2(dp.z_diff_ohm))),
            ])
        })
        .collect();

    let ampacity: Vec<Json> = si
        .ampacity
        .iter()
        .map(|a| {
            Json::obj(vec![
                ("net", Json::str_val(&a.net_name)),
                ("current_a", Json::Number(r3(a.current_a))),
                ("trace_width_mm", Json::Number(r3(a.trace_width_mm))),
                ("is_inner", Json::Bool(a.is_inner)),
                ("delta_t_c", Json::Number(r2(a.delta_t_c))),
                ("ampacity_10c_a", Json::Number(r3(a.ampacity_10c_a))),
                ("recommended_width_10c_mm", Json::Number(r3(a.recommended_width_10c_mm))),
                ("recommended_width_20c_mm", Json::Number(r3(a.recommended_width_20c_mm))),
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
                ("parallel_length_mm", Json::Number(r2(ct.parallel_length_mm))),
                ("spacing_mm", Json::Number(r3(ct.spacing_mm))),
                ("min_3w_spacing_mm", Json::Number(r3(ct.min_3w_spacing_mm))),
                ("kb_ratio", Json::Number(r3(ct.kb_ratio))),
                ("crosstalk_pct", Json::Number(r2(ct.crosstalk_pct))),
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
                ("rail_voltage_v", Json::Number(r3(ir.rail_voltage_v))),
                ("current_a", Json::Number(r3(ir.current_a))),
                ("trace_length_mm", Json::Number(r2(ir.trace_length_mm))),
                ("via_count", Json::Number(ir.via_count as f64)),
                ("resistance_ohm", Json::Number((ir.resistance_ohm * 1e4).round() / 1e4)),
                ("voltage_drop_mv", Json::Number(r2(ir.voltage_drop_mv))),
                ("drop_pct", Json::Number(r2(ir.drop_pct))),
                ("joule_loss_mw", Json::Number(r2(ir.joule_loss_mw))),
                ("exceeds_limit", Json::Bool(ir.exceeds_limit)),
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
    ])
}

fn mc_stats_to_json(st: &McChannelStats) -> Json {
    let r4 = |v: f64| (v * 1e4).round() / 1e4;
    Json::obj(vec![
        ("nominal", Json::Number(r4(st.nominal))),
        ("min", Json::Number(r4(st.min))),
        ("max", Json::Number(r4(st.max))),
        ("mean", Json::Number(r4(st.mean))),
        ("std_dev", Json::Number(r4(st.std_dev))),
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
            Json::obj(vec![
                ("runs", Json::Number(mc.runs as f64)),
                ("seed", Json::Number(mc.seed as f64)),
                ("tol_pct", Json::Number((mc.tol_pct * 100.0).round() / 100.0)),
                ("channels", Json::Object(channels)),
                (
                    "ac_cutoff_hz",
                    mc.ac_cutoff_hz
                        .as_ref()
                        .map(mc_stats_to_json)
                        .unwrap_or(Json::Null),
                ),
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
            let r2 = |v: f64| (v * 100.0).round() / 100.0;
            let r4 = |v: f64| (v * 1e4).round() / 1e4;
            Json::obj(vec![
                ("net", Json::str_val(&f.net_name)),
                ("fft_points", Json::Number(f.fft_points as f64)),
                ("fundamental_hz", Json::Number(r2(f.fundamental_hz))),
                ("fundamental_v_peak", Json::Number(r4(f.fundamental_v_peak))),
                ("thd_pct", Json::Number(r4(f.thd_pct))),
                ("thd_db", Json::Number(r2(f.thd_db))),
                ("sfdr_db", Json::Number(r2(f.sfdr_db))),
                ("sinad_db", Json::Number(r2(f.sinad_db))),
                ("enob_bits", Json::Number(r2(f.enob_bits))),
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
            let r2 = |v: f64| (v * 100.0).round() / 100.0;
            let r3 = |v: f64| (v * 1000.0).round() / 1000.0;
            Json::obj(vec![
                ("port1", Json::str_val(&sp.port1_net)),
                ("port2", Json::str_val(&sp.port2_net)),
                ("z0_ohm", Json::Number(r2(sp.z0_ohm))),
                ("points", Json::Number(sp.points.len() as f64)),
                (
                    "cutoff_3db_hz",
                    sp.cutoff_3db_hz
                        .map(|f| Json::Number(r2(f)))
                        .unwrap_or(Json::Null),
                ),
                ("min_return_loss_db", Json::Number(r2(sp.min_return_loss_db))),
                ("max_return_loss_db", Json::Number(r2(sp.max_return_loss_db))),
                ("min_insertion_loss_db", Json::Number(r3(sp.min_insertion_loss_db))),
                ("max_vswr", Json::Number(r3(sp.max_vswr))),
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
            let r4 = |v: f64| (v * 1e4).round() / 1e4;
            let ars: Vec<Json> = p
                .anti_resonances
                .iter()
                .map(|&(fa, za)| {
                    Json::obj(vec![
                        ("freq_hz", Json::Number((fa * 100.0).round() / 100.0)),
                        ("z_ohm", Json::Number(r4(za))),
                    ])
                })
                .collect();
            Json::obj(vec![
                ("rail_net", Json::str_val(&p.rail_net)),
                ("z_target_ohm", Json::Number(r4(p.z_target_ohm))),
                ("z_min_ohm", Json::Number(r4(p.z_min_ohm))),
                ("f_min_hz", Json::Number((p.f_min_hz * 100.0).round() / 100.0)),
                ("z_max_ohm", Json::Number(r4(p.z_max_ohm))),
                ("f_max_hz", Json::Number((p.f_max_hz * 100.0).round() / 100.0)),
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
        ("derating", derating_to_json(&out.eval.derating)),
        ("dfm_summary", dfm_to_json(&analyze_dfm(&out.circuit, Some(&out.board), 10))),
        ("si_diagnostics", Json::Array(out.eval.si_diags.iter().map(diag_to_json).collect())),
        ("signal_integrity", si_to_json(&out.eval.si)),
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
                ("model_3d_glb", Json::str_val(out.artifacts.export.model_3d_glb.display().to_string())),
                ("board_dxf", Json::str_val(out.artifacts.export.board_dxf.display().to_string())),
                ("assembly_top_svg", Json::str_val(out.artifacts.export.assembly_top_svg.display().to_string())),
                (
                    "assembly_bot_svg",
                    out.artifacts
                        .export
                        .assembly_bot_svg
                        .as_ref()
                        .map(|p| Json::str_val(p.display().to_string()))
                        .unwrap_or(Json::Null),
                ),
                (
                    "html_viewer",
                    out.artifacts
                        .html_viewer
                        .as_ref()
                        .map(|p| Json::str_val(p.display().to_string()))
                        .unwrap_or(Json::Null),
                ),
                (
                    "fab_gerber_zip",
                    out.artifacts
                        .fab_gerber_zip
                        .as_ref()
                        .map(|p| Json::str_val(p.display().to_string()))
                        .unwrap_or(Json::Null),
                ),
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
