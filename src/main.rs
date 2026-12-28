#![forbid(unsafe_code)]
//! `kirch` CLI entrypoint: build, sim, route, eval (--autofix), export (--fab-zip), panel, diff, inspect, bom, import-*, parts, and mcp.

use std::env;
use std::fmt::Write;
use std::fs;
use std::path::{Path, PathBuf};
use std::process;

use kirch::check::{
    audit_ac_stability, audit_pdn_impedance, audit_trace_fusing, autofix_high_current_net_widths,
    evaluate_hardware, run_erc,
};
use kirch::dfm::{analyze_dfm, dfm_to_json, format_bom_table};
use kirch::diff::{diff_circuits, diff_to_json, format_diff_text};
use kirch::dsl::parse_kirch_with_base_dir;
use kirch::export::{
    export_all_manufacturing, export_fab_gerber_zip, generate_touchstone_s2p,
    validate_excellon_syntax, validate_gerber_syntax, validate_ipc_d356_syntax,
    validate_sexpr_balanced,
};
use kirch::export_3d::validate_glb_syntax;
use kirch::json::Json;
use kirch::kicad_mod::load_kicad_mod;
use kirch::kicad_sch::load_kicad_sch_file;
use kirch::library::{all_canonical_types, lookup_component};
use kirch::math::{format_eng, parse_eng_value};
use kirch::mcp::run_mcp_stdio;
use kirch::panel::{PanelConfig, export_panel_manufacturing};
use kirch::pcb::auto_place_pcb;
use kirch::pcb_render::{PcbViewSide, generate_copper_pours, place_silkscreen_labels, render_pcb_png};
use kirch::pipeline::{
    diag_to_json, eval_summary_json, outcome_to_json, render_all_sim_plots, run_full_build,
    run_full_build_opts, sim_to_json,
};
use kirch::router::route_pcb;
use kirch::schematic::layout_schematic;
use kirch::si::compute_stackup_summary;
use kirch::spice::run_all_simulations;
use kirch::wasm_api::inspect_circuit_to_json;

struct CliOpts {
    file: PathBuf,
    out_dir: PathBuf,
    autofix: bool,
    html: bool,
    fab_zip: bool,
    json: bool,
    stitch_gnd_mm: Option<f64>,
}

#[inline(never)]
fn read_text(p: &Path) -> Result<String, String> {
    fs::read_to_string(p).map_err(|e| format!("failed to read {}: {e}", p.display()))
}

#[inline(never)]
fn print_json(j: &Json) {
    println!("{}", j.to_pretty_string());
}

#[inline(never)]
fn load_circuit(path: &Path, stitch: Option<f64>) -> Result<kirch::circuit::Circuit, String> {
    let src = read_text(path)?;
    let mut c = parse_kirch_with_base_dir(&src, path.parent())?;
    if let Some(p) = stitch {
        c.board.stitch_gnd_mm = Some(p);
    }
    Ok(c)
}

#[inline(never)]
fn build_routed_board(circuit: &kirch::circuit::Circuit) -> kirch::pcb::PcbBoard {
    let mut board = auto_place_pcb(circuit, 0);
    route_pcb(circuit, &mut board, 8);
    generate_copper_pours(circuit, &mut board);
    place_silkscreen_labels(circuit, &mut board);
    board
}

#[inline(never)]
fn append_diags<'a>(buf: &mut String, it: impl Iterator<Item = &'a kirch::check::Diagnostic>) {
    for d in it {
        let _ = writeln!(buf, "  [{} {}] {}", d.severity.as_str().to_ascii_uppercase(), d.code, d.message);
    }
}

#[inline(never)]
fn append_sim_summary(s: &mut String, rep: &kirch::spice::SimReport) {
    if let Some(op) = &rep.op {
        let _ = writeln!(s, "SPICE DC OP ({} iters, {:.2} mW):", op.iterations, op.total_power_w * 1e3);
        for (k, v) in &op.node_voltages {
            if k != "GND" {
                let _ = writeln!(s, "  V({k:<10}) = {v:+.4} V");
            }
        }
    }
    for ac in &rep.ac {
        let fc = ac.cutoff_3db_hz.map(|f| format_eng(f, "Hz")).unwrap_or_else(|| "N/A".to_string());
        let ph = ac.phase_at_cutoff_deg.map(|p| format!("{p:.1}°")).unwrap_or_else(|| "N/A".to_string());
        let _ = writeln!(s, "SPICE AC ({}): {:+.2} dB | fc={fc} | phase={ph}", ac.output_net, ac.passband_db);
        if let Some(pm) = ac.stability.phase_margin_deg {
            let ugf = ac.stability.unity_gain_hz.map(|f| format_eng(f, "Hz")).unwrap_or_default();
            let gm = ac.stability.gain_margin_db.map(|g| format!("{g:.1}dB")).unwrap_or_else(|| "inf".to_string());
            let _ = writeln!(s, "SPICE Stability ({}): UGF={ugf} PM={pm:.1}° GM={gm} Peak=+{:.2}dB", ac.output_net, ac.stability.resonant_peaking_db);
        }
    }
    for tr in &rep.transients {
        let _ = writeln!(s, "SPICE Transient ({} samples):", tr.time_s.len());
        for (ch, st) in &tr.stats {
            let u = if ch.starts_with("I(") || ch.starts_with("i(") { "A" } else { "V" };
            let _ = writeln!(s, "  {ch:<10}: min={:+.3}{u} max={:+.3}{u} avg={:+.3}{u} vpp={:.3}{u} rip={:.3}{u}", st.min, st.max, st.avg, st.vpp, st.ripple_vpp);
        }
    }
    for ns in &rep.noise {
        let _ = writeln!(s, "SPICE Noise ({}): {:.3} uVrms | SNR={:.1}dB | peak={:.2} nV/rtHz", ns.output_net, ns.total_rms_uv, ns.snr_db, ns.peak_spot_nv_rt_hz);
    }
    for ff in &rep.fft {
        let _ = writeln!(s, "SPICE FFT ({}): f0={} THD={:.3}% ({:.1}dB) SFDR={:.1}dB ENOB={:.1}bit", ff.net_name, format_eng(ff.fundamental_hz, "Hz"), ff.thd_pct, ff.thd_db, ff.sfdr_db, ff.enob_bits);
    }
    for ps in &rep.param_sweeps {
        let _ = writeln!(s, "SPICE ParamSweep ({}, {} pts):", ps.target, ps.points.len());
        for pt in &ps.points {
            let _ = write!(s, "  {}={:<10}", ps.target, format_eng(pt.param_value, ""));
            for (k, v) in pt.op_voltages.iter().take(3) {
                let _ = write!(s, " {k}={v:+.3}V");
            }
            if let Some(f) = pt.ac_cutoff_hz {
                let _ = write!(s, " fc={}", format_eng(f, "Hz"));
            }
            s.push('\n');
        }
    }
    for wc in &rep.worst_case_corners {
        let _ = writeln!(s, "SPICE WC ({:.0}..{:.0}°C ±{:.1}% {}p):", wc.t_min_c, wc.t_max_c, wc.tol_pct, wc.param_count);
        for (ch, st) in &wc.channels {
            let _ = writeln!(s, "  {ch}: nom={:.4}V WC=[{:.4}..{:.4}V] RSS=±{:.4}V", st.nominal, st.wc_min, st.wc_max, st.rss_delta);
        }
        if let Some(fc) = &wc.ac_cutoff_hz {
            let _ = writeln!(s, "  AC fc: nom={} WC=[{}..{}]", format_eng(fc.nominal, "Hz"), format_eng(fc.wc_min, "Hz"), format_eng(fc.wc_max, "Hz"));
        }
    }
    for pdn in &rep.pdn {
        let _ = writeln!(s, "SPICE PDN ({}): Zmin={:.4}Ω Zmax={:.4}Ω target={:.3}Ω [{}]", pdn.rail_net, pdn.z_min_ohm, pdn.z_max_ohm, pdn.z_target_ohm, if pdn.exceeds_target { "OVER" } else { "PASS" });
    }
    for sn in &rep.sensitivity {
        let _ = writeln!(s, "SPICE Sens ({}, V={:+.4}V):", sn.output_net, sn.output_voltage_v);
        for e in sn.entries.iter().take(6) {
            let _ = writeln!(s, "  {}.{:<4} dV/dp={:+.4e} rel={:+.4}", e.element, e.param, e.abs_sens, e.rel_sens);
        }
    }
    for t in &rep.transfer_functions {
        let _ = writeln!(s, "SPICE TF ({}/{}): Av={:+.4} Rin={} Rout={}", t.output_net, t.input_source, t.gain, format_eng(t.r_in_ohm, "Ω"), format_eng(t.r_out_ohm, "Ω"));
    }
    for e in &rep.efficiency {
        let _ = writeln!(s, "SPICE Eff ({}->{}): {:.2}% Pin={:.3}W Pout={:.3}W Rip={:.2}% [{}]", e.input_source, e.load_part, e.efficiency_pct, e.p_in_w, e.p_out_w, e.output_ripple_pct, if e.meets_spec { "PASS" } else { "LOW" });
    }
    for e in &rep.eye {
        let _ = writeln!(s, "SPICE Eye ({} @ {}bps): H={:.1}% W={:.2}UI Jpp={:.0}ps [{}]", e.output_net, format_eng(e.bitrate_bps, ""), e.eye_height_pct, e.eye_width_ui, e.jitter_pp_ps, if e.meets_spec { "PASS" } else { "FAIL" });
    }
    for r in &rep.inrush {
        let _ = writeln!(s, "SPICE Inrush ({}): Ipk={:.3}A Iss={:.3}A I2t={:.5}A2s Q={:.3}mC [{}]", r.source_name, r.i_peak_a, r.i_steady_a, r.i2t_a2s, r.charge_c * 1e3, if r.meets_spec { "PASS" } else { "OVER" });
    }
    for q in &rep.power_quality {
        let _ = writeln!(s, "SPICE PQ ({} @ {:.0}Hz): PF={:.3} THD_I={:.1}% P={:.2}W S={:.2}VA [{}]", q.source_name, q.freq_hz, q.power_factor, q.thd_i_pct, q.real_power_w, q.apparent_power_va, if q.meets_spec { "PASS" } else { "FAIL" });
    }
    for a in &rep.assertions {
        let _ = writeln!(s, "Assert [{}]: {} (actual={:.4})", if a.passed { "PASS" } else { "FAIL" }, a.description, a.actual);
    }
}

#[inline(never)]
fn next_arg<'a>(args: &'a [String], i: &mut usize, flag: &str) -> Result<&'a str, String> {
    *i += 1;
    args.get(*i).map(String::as_str).ok_or_else(|| format!("missing value after {flag}"))
}

#[inline(never)]
fn parse_opts(args: &[String], default_autofix: bool) -> Result<CliOpts, String> {
    let mut file: Option<PathBuf> = None;
    let mut out_dir: Option<PathBuf> = None;
    let mut autofix = default_autofix;
    let (mut html, mut fab_zip, mut json) = (false, false, false);
    let mut stitch_gnd_mm = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-o" | "--out" | "--out-dir" => out_dir = Some(PathBuf::from(next_arg(args, &mut i, "-o")?)),
            "--stitch-gnd" => {
                let v = parse_eng_value(next_arg(args, &mut i, "--stitch-gnd")?)?;
                if !(1.0..=50.0).contains(&v) {
                    return Err(format!("--stitch-gnd {v}mm out of range (1.0..50.0mm)"));
                }
                stitch_gnd_mm = Some(v);
            }
            "--autofix" => autofix = true,
            "--no-autofix" => autofix = false,
            "--html" => html = true,
            "--fab-zip" => fab_zip = true,
            "--json" => json = true,
            other if !other.starts_with('-') => file = Some(PathBuf::from(other)),
            other => return Err(format!("unknown flag '{other}'")),
        }
        i += 1;
    }
    let file = file.ok_or_else(|| "missing input file".to_string())?;
    let out_dir = out_dir.unwrap_or_else(|| {
        PathBuf::from("out").join(file.file_stem().and_then(|s| s.to_str()).unwrap_or("board"))
    });
    Ok(CliOpts { file, out_dir, autofix, html, fab_zip, json, stitch_gnd_mm })
}

#[inline(never)]
fn cmd_bench(rest: &[String]) -> Result<(), String> {
    let defaults = [
        "examples/01_usbc_ldo.kirch",
        "examples/02_sallen_key_lpf.kirch",
        "examples/03_rp2040_i2c_devboard.kirch",
        "examples/04_esp32_4layer_iot.kirch",
        "examples/05_buck_dcdc_converter.kirch",
    ];
    let files: Vec<&str> = if rest.is_empty() {
        defaults.to_vec()
    } else {
        rest.iter().map(String::as_str).collect()
    };
    let sz = env::current_exe().ok().and_then(|p| fs::metadata(p).ok()).map(|m| m.len()).unwrap_or(0);
    let mut buf = format!("kirch v{} benchmark | binary = {sz} bytes ({:.1} KB)\n", env!("CARGO_PKG_VERSION"), sz as f64 / 1024.0);
    for f in files {
        let src = read_text(Path::new(f))?;
        let stem = Path::new(f).file_stem().and_then(|s| s.to_str()).unwrap_or("bench");
        let out_dir = env::temp_dir().join(format!("kirch_bench_{stem}"));
        let out = run_full_build(&src, &out_dir, true)?;
        for gf in &out.artifacts.export.gerber_files {
            validate_gerber_syntax(&read_text(gf)?)?;
        }
        validate_excellon_syntax(&read_text(&out.artifacts.export.drill_file)?)?;
        validate_sexpr_balanced(&read_text(&out.artifacts.export.kicad_pcb)?)?;
        validate_sexpr_balanced(&read_text(&out.artifacts.export.kicad_sch)?)?;
        validate_glb_syntax(&fs::read(&out.artifacts.export.model_3d_glb).map_err(|e| e.to_string())?)?;
        let _ = validate_ipc_d356_syntax(&read_text(&out.artifacts.export.ipc_d356)?)?;
        let _ = writeln!(
            buf,
            "{:<28} {}L {:>3}p sim={:.1}ms route={:.1}ms tot={:.1}ms {:.1}% {}v drc={} gerb={} OK",
            out.circuit.board.name, out.board.layers, out.circuit.parts.len(),
            out.timings.sim_ms, out.timings.layout_route_ms, out.timings.total_ms,
            out.board.routing_completion_pct(&out.circuit), out.board.vias.len(),
            out.eval.drc_errors(), out.artifacts.export.gerber_files.len(),
        );
        let _ = fs::remove_dir_all(&out_dir);
    }
    print!("{buf}");
    Ok(())
}

#[inline(never)]
fn cmd_panel(args: &[String]) -> Result<(), String> {
    let (mut file, mut out_dir) = (None, None);
    let mut cfg = PanelConfig::default();
    let (mut fab_zip, mut json, mut autofix) = (false, false, true);
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-o" | "--out" | "--out-dir" => out_dir = Some(PathBuf::from(next_arg(args, &mut i, "-o")?)),
            "--cols" => { let s = next_arg(args, &mut i, "--cols")?; cfg.cols = s.parse().map_err(|_| format!("invalid --cols '{s}'"))?; }
            "--rows" => { let s = next_arg(args, &mut i, "--rows")?; cfg.rows = s.parse().map_err(|_| format!("invalid --rows '{s}'"))?; }
            "--rail" => cfg.rail_mm = parse_eng_value(next_arg(args, &mut i, "--rail")?)?,
            "--gap" => cfg.gap_mm = parse_eng_value(next_arg(args, &mut i, "--gap")?)?,
            "--vscore" => cfg.vscore = true,
            "--no-vscore" => cfg.vscore = false,
            "--fab-zip" => fab_zip = true,
            "--no-autofix" => autofix = false,
            "--json" => json = true,
            other if !other.starts_with('-') => file = Some(PathBuf::from(other)),
            other => return Err(format!("unknown panel flag '{other}'")),
        }
        i += 1;
    }
    let file = file.ok_or_else(|| "missing input .kirch file for panel".to_string())?;
    let out_dir = out_dir.unwrap_or_else(|| {
        PathBuf::from("out").join(format!("{}_panel", file.file_stem().and_then(|s| s.to_str()).unwrap_or("panel")))
    });
    let circuit = load_circuit(&file, None)?;
    let mut board = build_routed_board(&circuit);
    let _ = evaluate_hardware(&circuit, &mut board, autofix);
    let m = export_panel_manufacturing(&circuit, &board, &cfg, &out_dir, fab_zip)?;
    let g = &m.geometry;
    if json {
        print_json(&Json::obj(vec![
            ("cols", Json::Number(g.cols as f64)),
            ("rows", Json::Number(g.rows as f64)),
            ("panel_w_mm", Json::Number(g.panel_w_mm)),
            ("panel_h_mm", Json::Number(g.panel_h_mm)),
            ("rail_mm", Json::Number(g.rail_mm)),
            ("tooling_holes", Json::Number(g.tooling_holes.len() as f64)),
            ("fiducials", Json::Number(g.fiducials.len() as f64)),
            ("vscore_lines", Json::Number(g.vscore_lines.len() as f64)),
            ("gerbers", Json::Number(m.gerber_files.len() as f64)),
            ("bom_csv", Json::str_val(m.bom_file.display().to_string())),
            ("cpl_csv", Json::str_val(m.cpl_file.display().to_string())),
            ("preview_png", Json::str_val(m.preview_png.display().to_string())),
            ("fab_zip", m.fab_zip.as_ref().map(|p| Json::str_val(p.display().to_string())).unwrap_or(Json::Null)),
        ]));
    } else {
        println!(
            "Panelized {}x{} ({:.1}x{:.1}mm, rail {:.1}mm, {} tooling, {} fiducials, {} V-score) -> {}",
            g.cols, g.rows, g.panel_w_mm, g.panel_h_mm, g.rail_mm, g.tooling_holes.len(), g.fiducials.len(), g.vscore_lines.len(), out_dir.display()
        );
    }
    Ok(())
}

#[inline(never)]
fn cmd_inspect(args: &[String]) -> Result<(), String> {
    let opts = parse_opts(args, false)?;
    let src = read_text(&opts.file)?;
    let circuit = parse_kirch_with_base_dir(&src, opts.file.parent())?;
    if opts.json {
        print_json(&inspect_circuit_to_json(&circuit, &src));
        return Ok(());
    }
    let erc = run_erc(&circuit);
    let errs = erc.iter().filter(|d| d.severity == kirch::check::Severity::Error).count();
    let st = compute_stackup_summary(&circuit.board);
    let dfm = analyze_dfm(&circuit, None, 10);
    let mut buf = String::new();
    let _ = writeln!(buf, "=== kirch inspect: {} ===", circuit.board.name);
    let _ = writeln!(buf, "Board: {:.1}x{:.1}mm | {}L {} | Z0={:.1}Ω Zdiff={:.1}Ω w50={:.3}mm", circuit.board.width_mm, circuit.board.height_mm, circuit.board.layers, circuit.board.mask.as_str(), st.default_microstrip_z0_ohm, st.default_diff_z_ohm, st.recommended_50ohm_width_mm);
    let uncov = if dfm.ict.uncovered_nets.is_empty() {
        "none".to_string()
    } else {
        dfm.ict.uncovered_nets.join(", ")
    };
    let _ = writeln!(buf, "Design: {} parts | {} nets | {}", circuit.parts.len(), circuit.nets.len(), dfm.process_tier);
    let _ = writeln!(buf, "Physical: mass={:.2}g CoG=({:.2},{:.2})mm", dfm.physical.total_mass_g, dfm.physical.cog_x_mm, dfm.physical.cog_y_mm);
    let _ = writeln!(buf, "ICT Testability: {}/{} nets ({:.1}%) | TPs={} | Uncovered: {uncov} | Static ERC: {} errors, {} warnings", dfm.ict.covered_nets, dfm.ict.total_nets, dfm.ict.test_coverage_pct, dfm.ict.testpoint_count, errs, erc.len().saturating_sub(errs));
    append_diags(&mut buf, erc.iter());
    print!("{buf}");
    Ok(())
}

#[inline(never)]
fn cmd_import_sch(args: &[String]) -> Result<(), String> {
    let (mut file, mut out_file, mut json) = (None, None, false);
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-o" | "--out" => out_file = Some(PathBuf::from(next_arg(args, &mut i, "-o")?)),
            "--json" => json = true,
            other if !other.starts_with('-') => file = Some(PathBuf::from(other)),
            other => return Err(format!("unknown flag '{other}'")),
        }
        i += 1;
    }
    let file = file.ok_or_else(|| "missing input .kicad_sch file".to_string())?;
    let (sch, dsl) = load_kicad_sch_file(&file)?;
    if let Some(ref out_p) = out_file {
        if let Some(p) = out_p.parent() && !p.as_os_str().is_empty() {
            fs::create_dir_all(p).map_err(|e| format!("mkdir: {e}"))?;
        }
        fs::write(out_p, &dsl).map_err(|e| format!("write {}: {e}", out_p.display()))?;
    }
    if json {
        let parts_j = sch.parts.iter().map(|p| Json::obj(vec![
            ("designator", Json::str_val(&p.designator)), ("type", Json::str_val(&p.kirch_type)),
            ("value", Json::str_val(&p.value)), ("lib_id", Json::str_val(&p.lib_id)), ("footprint", Json::str_val(&p.footprint)),
        ])).collect();
        let nets_j = sch.nets.iter().map(|n| Json::obj(vec![
            ("name", Json::str_val(&n.name)),
            ("pins", Json::Array(n.connections.iter().map(|(d, p)| Json::str_val(format!("{d}.{p}"))).collect())),
        ])).collect();
        print_json(&Json::obj(vec![
            ("title", Json::str_val(&sch.title)), ("part_count", Json::Number(sch.parts.len() as f64)),
            ("net_count", Json::Number(sch.nets.len() as f64)), ("parts", Json::Array(parts_j)),
            ("nets", Json::Array(nets_j)), ("dsl", Json::str_val(&dsl)),
        ]));
    } else if let Some(out_p) = out_file {
        println!("Imported '{}' ({} parts, {} nets) -> {}", sch.title, sch.parts.len(), sch.nets.len(), out_p.display());
    } else {
        print!("{dsl}");
    }
    Ok(())
}

#[inline(never)]
fn cmd_build(args: &[String]) -> Result<(), String> {
    let opts = parse_opts(args, true)?;
    let mut src = read_text(&opts.file)?;
    if let Some(pitch) = opts.stitch_gnd_mm
        && let Some(b_pos) = src.find("board")
        && let Some(rel) = src[b_pos..].find('{')
    {
        src.insert_str(b_pos + rel + 1, &format!("\n  stitch_gnd: {pitch:.2}mm\n"));
    }
    let out = run_full_build_opts(&src, opts.file.parent(), &opts.out_dir, opts.autofix, opts.html, opts.fab_zip)?;
    if opts.json {
        print_json(&outcome_to_json(&out));
    } else {
        let st = &out.eval.si.stackup;
        let mut buf = String::new();
        let _ = writeln!(buf, "=== kirch build: {} ===\nBoard: {:.1}x{:.1}mm | {}L | {} parts | {} nets", out.circuit.board.name, out.board.width_mm, out.board.height_mm, out.board.layers, out.circuit.parts.len(), out.circuit.nets.len());
        append_sim_summary(&mut buf, &out.sim);
        let _ = writeln!(buf, "Route: {:.1}% | {:.1}mm | {} vias | Z0={:.1}Ω Zdiff={:.1}Ω | ERC={} DRC={} | {:.1}ms -> {}", out.board.routing_completion_pct(&out.circuit), out.board.total_trace_length_mm(), out.board.vias.len(), st.default_microstrip_z0_ohm, st.default_diff_z_ohm, out.eval.erc_errors(), out.eval.drc_errors(), out.timings.total_ms, opts.out_dir.display());
        append_diags(&mut buf, out.eval.erc.iter().chain(out.eval.drc.iter()).chain(out.eval.thermal.iter()).chain(out.eval.si_diags.iter()));
        print!("{buf}");
    }
    if out.eval.drc_errors() > 0 || out.sim.assertions.iter().any(|a| !a.passed) {
        return Err("build completed with DRC or assertion failures".to_string());
    }
    Ok(())
}

#[inline(never)]
fn cmd_eval(args: &[String]) -> Result<(), String> {
    let opts = parse_opts(args, false)?;
    let mut circuit = load_circuit(&opts.file, opts.stitch_gnd_mm)?;
    let notes = if opts.autofix { autofix_high_current_net_widths(&mut circuit) } else { Vec::new() };
    let mut board = build_routed_board(&circuit);
    let mut ev = evaluate_hardware(&circuit, &mut board, opts.autofix);
    if circuit.sim.analyses.iter().any(|a| {
        matches!(
            a,
            kirch::circuit::AnalysisSpec::Ac { .. }
                | kirch::circuit::AnalysisSpec::Pdn { .. }
                | kirch::circuit::AnalysisSpec::Psrr { .. }
                | kirch::circuit::AnalysisSpec::MonteCarlo { .. }
                | kirch::circuit::AnalysisSpec::SParam { .. }
                | kirch::circuit::AnalysisSpec::Efficiency { .. }
                | kirch::circuit::AnalysisSpec::Eye { .. }
                | kirch::circuit::AnalysisSpec::Inrush { .. }
                | kirch::circuit::AnalysisSpec::PowerQuality { .. }
        )
    }) && let Ok(sim_r) = run_all_simulations(&circuit)
    {
        ev.si_diags.extend(audit_ac_stability(&circuit, &sim_r));
        ev.si_diags.extend(audit_pdn_impedance(&sim_r));
        ev.drc.extend(audit_trace_fusing(&circuit, &board, &sim_r));
    }
    ev.autofix_attempts += notes.len();
    ev.autofix_applied.extend(notes);
    if opts.json {
        print_json(&eval_summary_json(&circuit, &board, &ev));
    } else {
        let mut buf = format!(
            "Eval ({}): ERC={} DRC={} Power={:.2}mW Z0={:.1}Ω Autofix={}\n",
            circuit.board.name, ev.erc_errors(), ev.drc_errors(), ev.total_power_w * 1e3, ev.si.stackup.default_microstrip_z0_ohm, ev.autofix_attempts
        );
        append_diags(&mut buf, ev.erc.iter().chain(ev.drc.iter()).chain(ev.thermal.iter()).chain(ev.si_diags.iter()));
        print!("{buf}");
    }
    if ev.erc_errors() > 0 || ev.drc_errors() > 0 {
        return Err("hardware evaluation found errors".to_string());
    }
    Ok(())
}

fn run() -> Result<(), String> {
    let args: Vec<String> = env::args().collect();
    if args.len() <= 1 || matches!(args[1].as_str(), "-h" | "--help") {
        eprintln!(
            "kirch v{} — Pure-Rust AI-Native Closed-Loop EDA Engine\nUSAGE: kirch <build|sim|route|eval|export|panel|diff|inspect|bom|import-footprint|import-kicad-sch|mcp|bench|parts> [options]",
            env!("CARGO_PKG_VERSION")
        );
        return Ok(());
    }
    if matches!(args[1].as_str(), "-V" | "--version") {
        println!("kirch {}", env!("CARGO_PKG_VERSION"));
        return Ok(());
    }
    let rest = &args[2..];
    match args[1].as_str() {
        "mcp" => run_mcp_stdio(),
        "bench" => cmd_bench(rest),
        "panel" => cmd_panel(rest),
        "inspect" => cmd_inspect(rest),
        "import-kicad-sch" => cmd_import_sch(rest),
        "build" => cmd_build(rest),
        "eval" => cmd_eval(rest),
        "parts" => {
            let mut buf = String::from("TYPE               FOOTPRINT                            PINS   RthetaJA\n");
            for ty in all_canonical_types() {
                if let Some(s) = lookup_component(ty) {
                    let _ = writeln!(buf, "{:<18} {:<36} {:<6} {:.0} C/W", s.type_name, s.footprint_name, s.pins.len(), s.rtheta_ja);
                }
            }
            print!("{buf}");
            Ok(())
        }
        "bom" => {
            let (mut file, mut qty, mut json) = (None, 10usize, false);
            let mut i = 0;
            while i < rest.len() {
                match rest[i].as_str() {
                    "--qty" | "-q" => { let s = next_arg(rest, &mut i, "--qty")?; qty = s.parse::<usize>().map_err(|_| format!("invalid --qty '{s}'"))?.max(1); }
                    "--json" => json = true,
                    other if !other.starts_with('-') => file = Some(PathBuf::from(other)),
                    other => return Err(format!("unknown bom flag '{other}'")),
                }
                i += 1;
            }
            let c = load_circuit(&file.ok_or_else(|| "missing input .kirch file for bom".to_string())?, None)?;
            let dfm = analyze_dfm(&c, None, qty);
            if json { print_json(&dfm_to_json(&dfm)); } else { print!("{}", format_bom_table(&c.board.name, &dfm)); }
            Ok(())
        }
        "diff" => {
            let (mut files, mut json) = (Vec::new(), false);
            for a in rest {
                match a.as_str() {
                    "--json" => json = true,
                    other if !other.starts_with('-') => files.push(PathBuf::from(other)),
                    other => return Err(format!("unknown diff flag '{other}'")),
                }
            }
            if files.len() != 2 { return Err("usage: kirch diff <old.kirch> <new.kirch> [--json]".to_string()); }
            let d = diff_circuits(&load_circuit(&files[0], None)?, &load_circuit(&files[1], None)?);
            if json { print_json(&diff_to_json(&d)); } else { print!("{}", format_diff_text(&d)); }
            Ok(())
        }
        "import-footprint" => {
            let opts = parse_opts(rest, false)?;
            let s = load_kicad_mod(&opts.file)?;
            if opts.json {
                let pins = s.pins.iter().map(|p| Json::obj(vec![
                    ("number", Json::str_val(&p.number)), ("x_mm", Json::Number(p.pad_x)), ("y_mm", Json::Number(p.pad_y)),
                    ("w_mm", Json::Number(p.pad_w)), ("h_mm", Json::Number(p.pad_h)), ("drill_mm", p.drill.map(Json::Number).unwrap_or(Json::Null)),
                ])).collect();
                print_json(&Json::obj(vec![
                    ("footprint", Json::str_val(&s.footprint_name)),
                    ("body_mm", Json::Array(vec![Json::Number(s.body_w), Json::Number(s.body_h)])),
                    ("courtyard_mm", Json::Array(vec![Json::Number(s.courtyard_w), Json::Number(s.courtyard_h)])),
                    ("pin_count", Json::Number(s.pins.len() as f64)), ("pins", Json::Array(pins)),
                ]));
            } else {
                println!("Imported '{}' | body {:.2}x{:.2}mm | {} pads", s.footprint_name, s.body_w, s.body_h, s.pins.len());
            }
            Ok(())
        }
        "sim" => {
            let opts = parse_opts(rest, false)?;
            let c = load_circuit(&opts.file, None)?;
            let rep = run_all_simulations(&c)?;
            fs::create_dir_all(&opts.out_dir).map_err(|e| format!("mkdir: {e}"))?;
            let _ = render_all_sim_plots(&c.board.name, &rep, &opts.out_dir)?;
            for (i, sp) in rep.sparams.iter().enumerate() {
                let name = if i == 0 { "sparams.s2p".to_string() } else { format!("sparams_{}.s2p", i + 1) };
                let p = opts.out_dir.join(name);
                fs::write(&p, generate_touchstone_s2p(&c.board.name, sp)).map_err(|e| format!("write {}: {e}", p.display()))?;
            }
            let mut diags = audit_ac_stability(&c, &rep);
            diags.extend(audit_pdn_impedance(&rep));
            if opts.json {
                let mut j = sim_to_json(&rep);
                if let Json::Object(ref mut kvs) = j {
                    kvs.push(("stability_diagnostics".to_string(), Json::Array(diags.iter().map(diag_to_json).collect())));
                }
                print_json(&j);
            } else {
                let mut buf = format!("Simulated {} -> {}\n", c.board.name, opts.out_dir.display());
                append_diags(&mut buf, diags.iter());
                append_sim_summary(&mut buf, &rep);
                print!("{buf}");
            }
            Ok(())
        }
        "route" => {
            let opts = parse_opts(rest, false)?;
            let c = load_circuit(&opts.file, opts.stitch_gnd_mm)?;
            fs::create_dir_all(&opts.out_dir).map_err(|e| format!("mkdir: {e}"))?;
            let b = build_routed_board(&c);
            render_pcb_png(&c, &b, PcbViewSide::Top, &opts.out_dir.join("pcb_top.png"))?;
            render_pcb_png(&c, &b, PcbViewSide::Bottom, &opts.out_dir.join("pcb_bottom.png"))?;
            println!("Routed {:.1}% | {:.1}mm | {} vias -> {}", b.routing_completion_pct(&c), b.total_trace_length_mm(), b.vias.len(), opts.out_dir.display());
            Ok(())
        }
        "export" => {
            let opts = parse_opts(rest, true)?;
            let c = load_circuit(&opts.file, opts.stitch_gnd_mm)?;
            let sch = layout_schematic(&c);
            let mut b = build_routed_board(&c);
            let ev = evaluate_hardware(&c, &mut b, opts.autofix);
            let m = export_all_manufacturing(&c, &sch, &b, &opts.out_dir)?;
            if opts.fab_zip { let _ = export_fab_gerber_zip(&m)?; }
            println!("Exported {} Gerbers + Excellon + BOM/CPL + KiCad + 3D GLB (DRC={}) -> {}", m.gerber_files.len(), ev.drc_errors(), opts.out_dir.display());
            Ok(())
        }
        other => Err(format!("unknown subcommand '{other}' (run `kirch --help`)")),
    }
}

fn main() {
    if let Err(err) = run() {
        eprintln!("kirch error: {err}");
        process::exit(1);
    }
}
