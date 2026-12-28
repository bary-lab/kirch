#![forbid(unsafe_code)]
//! `kirch` CLI entrypoint: build, sim, route, eval (--autofix), export (--fab-zip), import-footprint, parts, and mcp.

use std::env;
use std::fs;
use std::path::PathBuf;
use std::process;

use kirch::check::{audit_ac_stability, autofix_high_current_net_widths, evaluate_hardware, run_erc};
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
use kirch::pipeline::{diag_to_json, outcome_to_json, run_full_build, run_full_build_opts, si_to_json, sim_to_json};
use kirch::plot::{render_bode_png, render_dc_sweep_png, render_fft_png, render_noise_png, render_transient_png};
use kirch::router::route_pcb;
use kirch::schematic::layout_schematic;
use kirch::si::compute_stackup_summary;
use kirch::spice::run_all_simulations;
use kirch::wasm_api::inspect_circuit_to_json;

fn print_usage() {
    eprintln!(
        "kirch v{} — Pure-Rust AI-Native Closed-Loop Hardware EDA Engine

USAGE:
  kirch build  <file.kirch> [-o <dir>] [--autofix] [--html] [--fab-zip] [--json]  Full closed-loop build
  kirch sim    <file.kirch> [-o <dir>] [--json]                                   MNA SPICE (DC/AC/Tran/Temp/MC/Noise/FFT)
  kirch route  <file.kirch> [-o <dir>] [--json]                                   Auto-place, route, BGA fanout, pour & render PCB
  kirch eval   <file.kirch> [-o <dir>] [--autofix] [--json]                       ERC + DRC + Thermal + SI audit
  kirch export <file.kirch> [-o <dir>] [--autofix] [--fab-zip]                    Export Gerber/Excellon/BOM/CPL/KiCad/GLB (+ZIP)
  kirch panel  <file.kirch> [--cols 2] [--rows 2] [--rail 5mm] [--vscore] [-o <dir>] [--fab-zip] [--json]  Multi-board PCB panelizer
  kirch diff   <old.kirch> <new.kirch> [--json]                                   Semantic hardware & SPICE revision diff
  kirch inspect <file.kirch> [--json]                                             Instant zero-sim BOM, netlist, stackup & ERC diagnostics
  kirch bom    <file.kirch> [--qty 10] [--json]                                   Consolidated BOM & IPC/JLCPCB DFM cost estimator
  kirch import-footprint <file.kicad_mod> [--json]                                Parse native KiCad v6-v9 .kicad_mod footprint
  kirch import-kicad-sch <file.kicad_sch> [-o <out.kirch>] [--json]               Import native KiCad v7-v9 .kicad_sch to .kirch DSL
  kirch mcp                                                                       Start Slim 5-tool MCP JSON-RPC 2.0 server
  kirch bench  <file1.kirch> [file2.kirch ...]                                    Benchmark sim, routing, Gerber/GLB & binary size
  kirch parts                                                                     List all 43 built-in IPC-7351 components
  kirch --version                                                                 Print version",
        env!("CARGO_PKG_VERSION")
    );
}

struct CliOpts {
    file: PathBuf,
    out_dir: PathBuf,
    autofix: bool,
    html: bool,
    fab_zip: bool,
    json: bool,
    stitch_gnd_mm: Option<f64>,
}

fn parse_opts(args: &[String], default_autofix: bool) -> Result<CliOpts, String> {
    let mut file: Option<PathBuf> = None;
    let mut out_dir: Option<PathBuf> = None;
    let mut autofix = default_autofix;
    let mut html = false;
    let mut fab_zip = false;
    let mut json = false;
    let mut stitch_gnd_mm = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-o" | "--out" | "--out-dir" => {
                i += 1;
                if i >= args.len() {
                    return Err("missing value after -o".to_string());
                }
                out_dir = Some(PathBuf::from(&args[i]));
            }
            "--stitch-gnd" => {
                i += 1;
                let s = args.get(i).ok_or_else(|| "missing pitch after --stitch-gnd".to_string())?;
                let v = parse_eng_value(s)?;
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
            other if !other.starts_with('-') => {
                file = Some(PathBuf::from(other));
            }
            other => return Err(format!("unknown flag '{other}'")),
        }
        i += 1;
    }

    let file = file.ok_or_else(|| "missing input file".to_string())?;
    let out_dir = out_dir.unwrap_or_else(|| {
        let stem = file
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("board");
        PathBuf::from("out").join(stem)
    });
    Ok(CliOpts {
        file,
        out_dir,
        autofix,
        html,
        fab_zip,
        json,
        stitch_gnd_mm,
    })
}

fn run() -> Result<(), String> {
    let args: Vec<String> = env::args().collect();
    if args.len() <= 1 || matches!(args[1].as_str(), "-h" | "--help") {
        print_usage();
        return Ok(());
    }
    if matches!(args[1].as_str(), "-V" | "--version") {
        println!("kirch {}", env!("CARGO_PKG_VERSION"));
        return Ok(());
    }

    match args[1].as_str() {
        "mcp" => run_mcp_stdio(),
        "bench" => {
            let files: Vec<String> = if args.len() > 2 {
                args[2..].to_vec()
            } else {
                vec![
                    "examples/01_usbc_ldo.kirch".to_string(),
                    "examples/02_sallen_key_lpf.kirch".to_string(),
                    "examples/03_rp2040_i2c_devboard.kirch".to_string(),
                    "examples/04_esp32_4layer_iot.kirch".to_string(),
                    "examples/05_buck_dcdc_converter.kirch".to_string(),
                ]
            };
            let exe_size = env::current_exe()
                .ok()
                .and_then(|p| fs::metadata(p).ok())
                .map(|m| m.len())
                .unwrap_or(0);
            println!(
                "kirch v{} benchmark | binary = {} bytes ({:.1} KB)",
                env!("CARGO_PKG_VERSION"),
                exe_size,
                exe_size as f64 / 1024.0
            );
            println!(
                "{:<30} {:>4} {:>5} {:>7} {:>8} {:>8} {:>8} {:>6} {:>5} {:>4} {:>7}",
                "PROJECT", "LYR", "PARTS", "SIM_MS", "ROUTE_MS", "REND_MS", "TOTAL_MS", "ROUTE%", "VIAS", "DRC", "GERBER"
            );
            for f in &files {
                let src = fs::read_to_string(f).map_err(|e| format!("read {f}: {e}"))?;
                let stem = PathBuf::from(f)
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .unwrap_or("bench")
                    .to_string();
                let out_dir = env::temp_dir().join(format!("kirch_bench_{stem}"));
                let out = run_full_build(&src, &out_dir, true)?;
                let mut g_ok = 0usize;
                for gf in &out.artifacts.export.gerber_files {
                    let txt = fs::read_to_string(gf).map_err(|e| e.to_string())?;
                    validate_gerber_syntax(&txt)?;
                    g_ok += 1;
                }
                let drl = fs::read_to_string(&out.artifacts.export.drill_file).map_err(|e| e.to_string())?;
                validate_excellon_syntax(&drl)?;
                let kpcb = fs::read_to_string(&out.artifacts.export.kicad_pcb).map_err(|e| e.to_string())?;
                validate_sexpr_balanced(&kpcb)?;
                let ksch = fs::read_to_string(&out.artifacts.export.kicad_sch).map_err(|e| e.to_string())?;
                validate_sexpr_balanced(&ksch)?;
                let glb = fs::read(&out.artifacts.export.model_3d_glb).map_err(|e| e.to_string())?;
                validate_glb_syntax(&glb)?;
                let ipc = fs::read_to_string(&out.artifacts.export.ipc_d356).map_err(|e| e.to_string())?;
                let _ = validate_ipc_d356_syntax(&ipc)?;
                println!(
                    "{:<30} {:>3}L {:>5} {:>7.2} {:>8.2} {:>8.2} {:>8.2} {:>5.1}% {:>5} {:>4} {:>2}/{} OK",
                    out.circuit.board.name,
                    out.board.layers,
                    out.circuit.parts.len(),
                    out.timings.sim_ms,
                    out.timings.layout_route_ms,
                    out.timings.render_ms,
                    out.timings.total_ms,
                    out.board.routing_completion_pct(&out.circuit),
                    out.board.vias.len(),
                    out.eval.drc_errors(),
                    g_ok,
                    out.artifacts.export.gerber_files.len(),
                );
                let _ = fs::remove_dir_all(&out_dir);
            }
            Ok(())
        }
        "parts" => {
            println!("{:<18} {:<36} {:<6} {:<10}", "TYPE", "FOOTPRINT", "PINS", "RthetaJA");
            for &ty in all_canonical_types() {
                if let Some(s) = lookup_component(ty) {
                    println!(
                        "{:<18} {:<36} {:<6} {:.0} C/W",
                        s.type_name,
                        s.footprint_name,
                        s.pins.len(),
                        s.rtheta_ja
                    );
                }
            }
            Ok(())
        }
        "panel" => {
            let mut file: Option<PathBuf> = None;
            let mut out_dir: Option<PathBuf> = None;
            let mut cfg = PanelConfig::default();
            let mut fab_zip = false;
            let mut json = false;
            let mut autofix = true;

            let mut i = 2usize;
            while i < args.len() {
                match args[i].as_str() {
                    "-o" | "--out" | "--out-dir" => {
                        i += 1;
                        if i >= args.len() {
                            return Err("missing value after -o".to_string());
                        }
                        out_dir = Some(PathBuf::from(&args[i]));
                    }
                    "--cols" => {
                        i += 1;
                        let s = args.get(i).ok_or_else(|| "missing value after --cols".to_string())?;
                        cfg.cols = s.parse().map_err(|_| format!("invalid --cols '{s}'"))?;
                    }
                    "--rows" => {
                        i += 1;
                        let s = args.get(i).ok_or_else(|| "missing value after --rows".to_string())?;
                        cfg.rows = s.parse().map_err(|_| format!("invalid --rows '{s}'"))?;
                    }
                    "--rail" => {
                        i += 1;
                        let s = args.get(i).ok_or_else(|| "missing value after --rail".to_string())?;
                        cfg.rail_mm = parse_eng_value(s)?;
                    }
                    "--gap" => {
                        i += 1;
                        let s = args.get(i).ok_or_else(|| "missing value after --gap".to_string())?;
                        cfg.gap_mm = parse_eng_value(s)?;
                    }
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
                let stem = file.file_stem().and_then(|s| s.to_str()).unwrap_or("panel");
                PathBuf::from("out").join(format!("{stem}_panel"))
            });
            let src = fs::read_to_string(&file)
                .map_err(|e| format!("failed to read {}: {e}", file.display()))?;
            let circuit = parse_kirch_with_base_dir(&src, file.parent())?;
            let mut board = auto_place_pcb(&circuit, 0);
            route_pcb(&circuit, &mut board, 8);
            generate_copper_pours(&circuit, &mut board);
            place_silkscreen_labels(&circuit, &mut board);
            let _ = evaluate_hardware(&circuit, &mut board, autofix);

            let manifest = export_panel_manufacturing(&circuit, &board, &cfg, &out_dir, fab_zip)?;
            let g = &manifest.geometry;
            if json {
                let j = Json::obj(vec![
                    ("cols", Json::Number(g.cols as f64)),
                    ("rows", Json::Number(g.rows as f64)),
                    ("panel_w_mm", Json::Number(g.panel_w_mm)),
                    ("panel_h_mm", Json::Number(g.panel_h_mm)),
                    ("rail_mm", Json::Number(g.rail_mm)),
                    ("tooling_holes", Json::Number(g.tooling_holes.len() as f64)),
                    ("fiducials", Json::Number(g.fiducials.len() as f64)),
                    ("vscore_lines", Json::Number(g.vscore_lines.len() as f64)),
                    ("gerbers", Json::Number(manifest.gerber_files.len() as f64)),
                    ("bom_csv", Json::str_val(manifest.bom_file.display().to_string())),
                    ("cpl_csv", Json::str_val(manifest.cpl_file.display().to_string())),
                    ("preview_png", Json::str_val(manifest.preview_png.display().to_string())),
                    (
                        "fab_zip",
                        manifest
                            .fab_zip
                            .as_ref()
                            .map(|p| Json::str_val(p.display().to_string()))
                            .unwrap_or(Json::Null),
                    ),
                ]);
                println!("{}", j.to_pretty_string());
            } else {
                println!(
                    "Panelized {}x{} ({:.1}x{:.1}mm, rail {:.1}mm, {} tooling holes, {} fiducials, {} V-score lines) -> {}",
                    g.cols,
                    g.rows,
                    g.panel_w_mm,
                    g.panel_h_mm,
                    g.rail_mm,
                    g.tooling_holes.len(),
                    g.fiducials.len(),
                    g.vscore_lines.len(),
                    out_dir.display()
                );
            }
            Ok(())
        }
        "bom" => {
            let mut file: Option<PathBuf> = None;
            let mut qty = 10usize;
            let mut json = false;
            let mut i = 2usize;
            while i < args.len() {
                match args[i].as_str() {
                    "--qty" | "-q" => {
                        i += 1;
                        let s = args.get(i).ok_or_else(|| "missing value after --qty".to_string())?;
                        qty = s.parse::<usize>().map_err(|_| format!("invalid --qty '{s}'"))?.max(1);
                    }
                    "--json" => json = true,
                    other if !other.starts_with('-') => file = Some(PathBuf::from(other)),
                    other => return Err(format!("unknown bom flag '{other}'")),
                }
                i += 1;
            }
            let file = file.ok_or_else(|| "missing input .kirch file for bom".to_string())?;
            let src = fs::read_to_string(&file)
                .map_err(|e| format!("failed to read {}: {e}", file.display()))?;
            let circuit = parse_kirch_with_base_dir(&src, file.parent())?;
            let dfm = analyze_dfm(&circuit, None, qty);
            if json {
                println!("{}", dfm_to_json(&dfm).to_pretty_string());
            } else {
                print!("{}", format_bom_table(&circuit.board.name, &dfm));
            }
            Ok(())
        }
        "inspect" => {
            let opts = parse_opts(&args[2..], false)?;
            let src = fs::read_to_string(&opts.file)
                .map_err(|e| format!("failed to read {}: {e}", opts.file.display()))?;
            let circuit = parse_kirch_with_base_dir(&src, opts.file.parent())?;
            if opts.json {
                println!("{}", inspect_circuit_to_json(&circuit, &src).to_pretty_string());
            } else {
                let erc = run_erc(&circuit);
                let errs = erc
                    .iter()
                    .filter(|d| d.severity == kirch::check::Severity::Error)
                    .count();
                let warns = erc.len().saturating_sub(errs);
                let st = compute_stackup_summary(&circuit.board);
                let pwr_nets = circuit
                    .nets
                    .iter()
                    .filter(|n| matches!(n.class, kirch::circuit::NetClass::Power { .. }))
                    .count();
                let diff_nets = circuit
                    .nets
                    .iter()
                    .filter(|n| matches!(n.class, kirch::circuit::NetClass::DiffPair { .. }))
                    .count();
                let pour_nets = circuit.nets.iter().filter(|n| n.is_pour).count();
                println!("=== kirch inspect: {} ===", circuit.board.name);
                println!(
                    "Board: {:.1}x{:.1}mm | {}L {} | {:.2}mm εr={:.1} {:.1}oz | keepouts={}",
                    circuit.board.width_mm,
                    circuit.board.height_mm,
                    circuit.board.layers,
                    circuit.board.mask.as_str(),
                    circuit.board.thickness_mm,
                    circuit.board.substrate_er,
                    circuit.board.copper_oz,
                    circuit.board.keepouts.len()
                );
                println!(
                    "Stackup SI: Z0(ms)={:.1}Ω | Zdiff={:.1}Ω | w50={:.3}mm",
                    st.default_microstrip_z0_ohm, st.default_diff_z_ohm, st.recommended_50ohm_width_mm
                );
                println!(
                    "Design: {} parts | {} nets (power={}, diff={}, pour={}) | sim: {} sources, {} analyses, {} asserts",
                    circuit.parts.len(),
                    circuit.nets.len(),
                    pwr_nets,
                    diff_nets,
                    pour_nets,
                    circuit.sim.sources.len(),
                    circuit.sim.analyses.len(),
                    circuit.sim.assertions.len()
                );
                let dfm = analyze_dfm(&circuit, None, 10);
                println!(
                    "Physical: mass={:.2}g (FR4={:.2}g, Cu={:.2}g, Parts={:.2}g) | CoG=({:.2}, {:.2})mm | {}",
                    dfm.physical.total_mass_g,
                    dfm.physical.fr4_mass_g,
                    dfm.physical.copper_mass_g,
                    dfm.physical.components_mass_g,
                    dfm.physical.cog_x_mm,
                    dfm.physical.cog_y_mm,
                    dfm.process_tier
                );
                println!(
                    "ICT Testability: {}/{} nets ({:.1}%) | TPs={} | Uncovered: {}",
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
                println!(
                    "Source: {} lines, {} bytes (~{} tokens) | Static ERC: {} errors, {} warnings",
                    src.lines().count(),
                    src.len(),
                    (src.len() / 4).max(1),
                    errs,
                    warns
                );
                for d in &erc {
                    println!("  [{} {}] {}", d.severity.as_str().to_uppercase(), d.code, d.message);
                }
            }
            Ok(())
        }
        "diff" => {
            let mut files: Vec<PathBuf> = Vec::new();
            let mut json = false;
            for arg in args.iter().skip(2) {
                match arg.as_str() {
                    "--json" => json = true,
                    other if !other.starts_with('-') => files.push(PathBuf::from(other)),
                    other => return Err(format!("unknown diff flag '{other}'")),
                }
            }
            if files.len() != 2 {
                return Err("usage: kirch diff <old.kirch> <new.kirch> [--json]".to_string());
            }
            let old_src = fs::read_to_string(&files[0])
                .map_err(|e| format!("failed to read {}: {e}", files[0].display()))?;
            let new_src = fs::read_to_string(&files[1])
                .map_err(|e| format!("failed to read {}: {e}", files[1].display()))?;
            let old_c = parse_kirch_with_base_dir(&old_src, files[0].parent())?;
            let new_c = parse_kirch_with_base_dir(&new_src, files[1].parent())?;
            let d = diff_circuits(&old_c, &new_c);
            if json {
                println!("{}", diff_to_json(&d).to_pretty_string());
            } else {
                print!("{}", format_diff_text(&d));
            }
            Ok(())
        }
        "import-kicad-sch" => {
            let mut file: Option<PathBuf> = None;
            let mut out_file: Option<PathBuf> = None;
            let mut json = false;
            let mut i = 2usize;
            while i < args.len() {
                match args[i].as_str() {
                    "-o" | "--out" => {
                        i += 1;
                        if i >= args.len() {
                            return Err("missing path after -o".to_string());
                        }
                        out_file = Some(PathBuf::from(&args[i]));
                    }
                    "--json" => json = true,
                    other if !other.starts_with('-') => file = Some(PathBuf::from(other)),
                    other => return Err(format!("unknown flag '{other}'")),
                }
                i += 1;
            }
            let file = file.ok_or_else(|| "missing input .kicad_sch file".to_string())?;
            let (sch, dsl) = load_kicad_sch_file(&file)?;
            if let Some(ref out_p) = out_file {
                if let Some(parent) = out_p.parent()
                    && !parent.as_os_str().is_empty()
                {
                    fs::create_dir_all(parent).map_err(|e| format!("mkdir: {e}"))?;
                }
                fs::write(out_p, &dsl).map_err(|e| format!("write {}: {e}", out_p.display()))?;
            }
            if json {
                let parts_j: Vec<Json> = sch
                    .parts
                    .iter()
                    .map(|p| {
                        Json::obj(vec![
                            ("designator", Json::str_val(&p.designator)),
                            ("type", Json::str_val(&p.kirch_type)),
                            ("value", Json::str_val(&p.value)),
                            ("lib_id", Json::str_val(&p.lib_id)),
                            ("footprint", Json::str_val(&p.footprint)),
                        ])
                    })
                    .collect();
                let nets_j: Vec<Json> = sch
                    .nets
                    .iter()
                    .map(|n| {
                        let conns = n
                            .connections
                            .iter()
                            .map(|(d, p)| Json::str_val(format!("{d}.{p}")))
                            .collect();
                        Json::obj(vec![
                            ("name", Json::str_val(&n.name)),
                            ("pins", Json::Array(conns)),
                        ])
                    })
                    .collect();
                let j = Json::obj(vec![
                    ("title", Json::str_val(&sch.title)),
                    ("part_count", Json::Number(sch.parts.len() as f64)),
                    ("net_count", Json::Number(sch.nets.len() as f64)),
                    ("parts", Json::Array(parts_j)),
                    ("nets", Json::Array(nets_j)),
                    ("dsl", Json::str_val(&dsl)),
                ]);
                println!("{}", j.to_pretty_string());
            } else if let Some(out_p) = out_file {
                println!(
                    "Imported KiCad schematic '{}' ({} parts, {} nets) -> {}",
                    sch.title,
                    sch.parts.len(),
                    sch.nets.len(),
                    out_p.display()
                );
            } else {
                print!("{dsl}");
            }
            Ok(())
        }
        "import-footprint" => {
            let opts = parse_opts(&args[2..], false)?;
            let spec = load_kicad_mod(&opts.file)?;
            if opts.json {
                let pins: Vec<Json> = spec
                    .pins
                    .iter()
                    .map(|p| {
                        Json::obj(vec![
                            ("number", Json::str_val(&p.number)),
                            ("x_mm", Json::Number(p.pad_x)),
                            ("y_mm", Json::Number(p.pad_y)),
                            ("w_mm", Json::Number(p.pad_w)),
                            ("h_mm", Json::Number(p.pad_h)),
                            ("drill_mm", p.drill.map(Json::Number).unwrap_or(Json::Null)),
                        ])
                    })
                    .collect();
                let j = Json::obj(vec![
                    ("footprint", Json::str_val(&spec.footprint_name)),
                    ("body_mm", Json::Array(vec![Json::Number(spec.body_w), Json::Number(spec.body_h)])),
                    (
                        "courtyard_mm",
                        Json::Array(vec![Json::Number(spec.courtyard_w), Json::Number(spec.courtyard_h)]),
                    ),
                    ("pin_count", Json::Number(spec.pins.len() as f64)),
                    ("pins", Json::Array(pins)),
                ]);
                println!("{}", j.to_pretty_string());
            } else {
                println!(
                    "Imported KiCad footprint '{}' | body {:.2}x{:.2}mm | courtyard {:.2}x{:.2}mm | {} pads",
                    spec.footprint_name,
                    spec.body_w,
                    spec.body_h,
                    spec.courtyard_w,
                    spec.courtyard_h,
                    spec.pins.len()
                );
            }
            Ok(())
        }
        "build" => {
            let opts = parse_opts(&args[2..], true)?;
            let mut src = fs::read_to_string(&opts.file)
                .map_err(|e| format!("failed to read {}: {e}", opts.file.display()))?;
            if let Some(pitch) = opts.stitch_gnd_mm
                && let Some(b_pos) = src.find("board")
                && let Some(rel) = src[b_pos..].find('{')
            {
                src.insert_str(b_pos + rel + 1, &format!("\n  stitch_gnd: {pitch:.2}mm\n"));
            }
            let out = run_full_build_opts(
                &src,
                opts.file.parent(),
                &opts.out_dir,
                opts.autofix,
                opts.html,
                opts.fab_zip,
            )?;
            if opts.json {
                println!("{}", outcome_to_json(&out).to_pretty_string());
            } else {
                println!("=== kirch build: {} ===", out.circuit.board.name);
                println!(
                    "Board: {:.1}x{:.1}mm | {}L | {} parts | {} nets",
                    out.board.width_mm,
                    out.board.height_mm,
                    out.board.layers,
                    out.circuit.parts.len(),
                    out.circuit.nets.len()
                );
                if let Some(op) = &out.sim.op {
                    println!(
                        "SPICE DC OP ({} iters, total power {:.2} mW):",
                        op.iterations,
                        op.total_power_w * 1000.0
                    );
                    for (k, v) in &op.node_voltages {
                        if k != "GND" {
                            println!("  V({k:<10}) = {v:+.4} V");
                        }
                    }
                }
                for ac in &out.sim.ac {
                    println!(
                        "SPICE AC ({}): passband {:+.2} dB | fc(-3dB) = {} | phase = {}",
                        ac.output_net,
                        ac.passband_db,
                        ac.cutoff_3db_hz
                            .map(|f| format_eng(f, "Hz"))
                            .unwrap_or_else(|| "N/A".to_string()),
                        ac.phase_at_cutoff_deg
                            .map(|p| format!("{p:.1}°"))
                            .unwrap_or_else(|| "N/A".to_string()),
                    );
                }
                for tr in &out.sim.transients {
                    println!("SPICE Transient ({} samples):", tr.time_s.len());
                    for (ch, st) in &tr.stats {
                        let unit = if ch.starts_with("I(") || ch.starts_with("i(") { "A" } else { "V" };
                        println!(
                            "  {ch:<10}: min={:+.3}{unit}  max={:+.3}{unit}  avg={:+.3}{unit}  vpp={:.3}{unit}  ripple={:.3}{unit}",
                            st.min, st.max, st.avg, st.vpp, st.ripple_vpp
                        );
                    }
                }
                for ns in &out.sim.noise {
                    println!(
                        "SPICE Noise ({}): total = {:.3} uVrms | SNR = {:.1} dB | peak = {:.2} nV/rtHz",
                        ns.output_net, ns.total_rms_uv, ns.snr_db, ns.peak_spot_nv_rt_hz
                    );
                }
                for ff in &out.sim.fft {
                    println!(
                        "SPICE FFT ({}): f0={} | THD={:.3}% ({:.1}dB) | SFDR={:.1}dB | ENOB={:.1}bit",
                        ff.net_name,
                        format_eng(ff.fundamental_hz, "Hz"),
                        ff.thd_pct,
                        ff.thd_db,
                        ff.sfdr_db,
                        ff.enob_bits
                    );
                }
                for ps in &out.sim.param_sweeps {
                    println!(
                        "SPICE ParamSweep ({}, {} pts, {}):",
                        ps.target,
                        ps.points.len(),
                        if ps.log_scale { "log" } else { "lin" }
                    );
                    for pt in &ps.points {
                        let fc_s = pt
                            .ac_cutoff_hz
                            .map(|f| format!(" fc={}", format_eng(f, "Hz")))
                            .unwrap_or_default();
                        let ops: Vec<String> = pt
                            .op_voltages
                            .iter()
                            .take(3)
                            .map(|(k, v)| format!("{k}={v:+.3}V"))
                            .collect();
                        println!("  {}={:<10} | {}{}", ps.target, format_eng(pt.param_value, ""), ops.join(" "), fc_s);
                    }
                }
                for wc in &out.sim.worst_case_corners {
                    println!(
                        "SPICE Worst-Case Corner ({:.0}..{:.0}°C, ±{:.1}%, {} params, {} solves):",
                        wc.t_min_c, wc.t_max_c, wc.tol_pct, wc.param_count, wc.solves_count
                    );
                    for (ch, st) in &wc.channels {
                        println!(
                            "  {ch}: nom={:.4}V | WC=[{:.4}V .. {:.4}V] | RSS=±{:.4}V",
                            st.nominal, st.wc_min, st.wc_max, st.rss_delta
                        );
                    }
                    if let Some(fc) = &wc.ac_cutoff_hz {
                        println!(
                            "  AC -3dB fc: nom={} | WC=[{} .. {}]",
                            format_eng(fc.nominal, "Hz"),
                            format_eng(fc.wc_min, "Hz"),
                            format_eng(fc.wc_max, "Hz")
                        );
                    }
                }
                for ac in &out.sim.ac {
                    let st = &ac.stability;
                    if let Some(pm) = st.phase_margin_deg {
                        let ugf = st.unity_gain_hz.map(|f| format_eng(f, "Hz")).unwrap_or_default();
                        let gm = st.gain_margin_db.map(|g| format!("{g:.1}dB")).unwrap_or_else(|| "inf".to_string());
                        println!(
                            "SPICE Stability ({}): UGF={ugf} | PM={pm:.1}° | GM={gm} | Peak=+{:.2}dB",
                            ac.output_net, st.resonant_peaking_db
                        );
                    }
                }
                for a in &out.sim.assertions {
                    println!(
                        "Assert [{}]: {} (actual={:.4})",
                        if a.passed { "PASS" } else { "FAIL" },
                        a.description,
                        a.actual
                    );
                }
                println!(
                    "PCB Route: {:.1}% routed | {:.1}mm total trace | {} vias | {} teardrops | {} airwires",
                    out.board.routing_completion_pct(&out.circuit),
                    out.board.total_trace_length_mm(),
                    out.board.vias.len(),
                    out.board.teardrops.len(),
                    out.board.airwires.len()
                );
                let st = &out.eval.si.stackup;
                println!(
                    "Stackup SI: {}L {:.1}mm εr={:.1} {:.1}oz | Z0(ms)={:.1}Ω | Zdiff={:.1}Ω | w50={:.3}mm",
                    st.layers,
                    st.thickness_mm,
                    st.substrate_er,
                    st.copper_oz,
                    st.default_microstrip_z0_ohm,
                    st.default_diff_z_ohm,
                    st.recommended_50ohm_width_mm
                );
                for dp in &out.eval.si.diff_pairs {
                    println!(
                        "  DiffPair {}: {}/{} = {:.2}/{:.2}mm (skew {:.2}mm / {:.1}ps, Zdiff={:.1}Ω)",
                        dp.pair_name, dp.net_p, dp.net_n, dp.length_p_mm, dp.length_n_mm, dp.skew_mm, dp.skew_ps, dp.z_diff_ohm
                    );
                }
                println!(
                    "Health: ERC errors={} | DRC errors={} | Thermal alerts={} | SI notices={}",
                    out.eval.erc_errors(),
                    out.eval.drc_errors(),
                    out.eval.thermal.len(),
                    out.eval.si_diags.len()
                );
                for d in out
                    .eval
                    .erc
                    .iter()
                    .chain(out.eval.drc.iter())
                    .chain(out.eval.thermal.iter())
                    .chain(out.eval.si_diags.iter())
                {
                    println!("  [{} {}] {}", d.severity.as_str().to_uppercase(), d.code, d.message);
                }
                println!(
                    "Timings: compile={:.1}ms  sim={:.1}ms  layout/route={:.1}ms  render={:.1}ms  export={:.1}ms  total={:.1}ms",
                    out.timings.compile_ms,
                    out.timings.sim_ms,
                    out.timings.layout_route_ms,
                    out.timings.render_ms,
                    out.timings.export_ms,
                    out.timings.total_ms
                );
                println!("Output directory: {}", opts.out_dir.display());
            }
            if out.eval.drc_errors() > 0 || out.sim.assertions.iter().any(|a| !a.passed) {
                return Err("build completed with DRC or assertion failures".to_string());
            }
            Ok(())
        }
        "sim" => {
            let opts = parse_opts(&args[2..], false)?;
            let src = fs::read_to_string(&opts.file)
                .map_err(|e| format!("failed to read {}: {e}", opts.file.display()))?;
            let circuit = parse_kirch_with_base_dir(&src, opts.file.parent())?;
            let rep = run_all_simulations(&circuit)?;
            fs::create_dir_all(&opts.out_dir).map_err(|e| format!("mkdir: {e}"))?;
            for (i, tr) in rep.transients.iter().enumerate() {
                let p = opts.out_dir.join(if i == 0 {
                    "waveform_transient.png".to_string()
                } else {
                    format!("waveform_transient_{}.png", i + 1)
                });
                render_transient_png(&circuit.board.name, tr, &p)?;
            }
            for (i, ac) in rep.ac.iter().enumerate() {
                let p = opts.out_dir.join(if i == 0 {
                    "bode_ac.png".to_string()
                } else {
                    format!("bode_ac_{}.png", i + 1)
                });
                render_bode_png(&circuit.board.name, ac, &p)?;
            }
            for (i, dc) in rep.dc_sweeps.iter().enumerate() {
                let p = opts.out_dir.join(if i == 0 {
                    "dc_sweep.png".to_string()
                } else {
                    format!("dc_sweep_{}.png", i + 1)
                });
                render_dc_sweep_png(&circuit.board.name, dc, &p)?;
            }
            for (i, ns) in rep.noise.iter().enumerate() {
                let p = opts.out_dir.join(if i == 0 {
                    "noise_psd.png".to_string()
                } else {
                    format!("noise_psd_{}.png", i + 1)
                });
                render_noise_png(&circuit.board.name, ns, &p)?;
            }
            for (i, ff) in rep.fft.iter().enumerate() {
                let p = opts.out_dir.join(if i == 0 {
                    "fft_spectrum.png".to_string()
                } else {
                    format!("fft_spectrum_{}.png", i + 1)
                });
                render_fft_png(&circuit.board.name, ff, &p)?;
            }
            for (i, sp) in rep.sparams.iter().enumerate() {
                let p = opts.out_dir.join(if i == 0 {
                    "sparams.s2p".to_string()
                } else {
                    format!("sparams_{}.s2p", i + 1)
                });
                fs::write(&p, generate_touchstone_s2p(&circuit.board.name, sp))
                    .map_err(|e| format!("write {}: {e}", p.display()))?;
            }
            let stab_diags = audit_ac_stability(&circuit, &rep);
            if opts.json {
                let mut sim_j = sim_to_json(&rep);
                if let Json::Object(ref mut kvs) = sim_j {
                    kvs.push((
                        "stability_diagnostics".to_string(),
                        Json::Array(stab_diags.iter().map(diag_to_json).collect()),
                    ));
                }
                println!("{}", sim_j.to_pretty_string());
            } else {
                println!("Simulated {} successfully -> {}", circuit.board.name, opts.out_dir.display());
                for d in &stab_diags {
                    println!("  [{} {}] {}", d.severity.as_str().to_uppercase(), d.code, d.message);
                }
                for ps in &rep.param_sweeps {
                    println!("SPICE ParamSweep ({}, {} pts):", ps.target, ps.points.len());
                    for pt in &ps.points {
                        let fc_s = pt
                            .ac_cutoff_hz
                            .map(|f| format!(" fc={}", format_eng(f, "Hz")))
                            .unwrap_or_default();
                        println!("  {}={:<10}{}", ps.target, format_eng(pt.param_value, ""), fc_s);
                    }
                }
                for wc in &rep.worst_case_corners {
                    println!(
                        "SPICE Worst-Case Corner ({:.0}..{:.0}°C, ±{:.1}%, {} solves):",
                        wc.t_min_c, wc.t_max_c, wc.tol_pct, wc.solves_count
                    );
                    for (ch, st) in &wc.channels {
                        println!(
                            "  {ch}: nom={:.4}V | WC=[{:.4}V .. {:.4}V] | RSS=±{:.4}V",
                            st.nominal, st.wc_min, st.wc_max, st.rss_delta
                        );
                    }
                }
            }
            Ok(())
        }
        "route" => {
            let opts = parse_opts(&args[2..], false)?;
            let src = fs::read_to_string(&opts.file)
                .map_err(|e| format!("failed to read {}: {e}", opts.file.display()))?;
            let mut circuit = parse_kirch_with_base_dir(&src, opts.file.parent())?;
            if let Some(pitch) = opts.stitch_gnd_mm {
                circuit.board.stitch_gnd_mm = Some(pitch);
            }
            fs::create_dir_all(&opts.out_dir).map_err(|e| format!("mkdir: {e}"))?;
            let mut board = auto_place_pcb(&circuit, 0);
            route_pcb(&circuit, &mut board, 8);
            generate_copper_pours(&circuit, &mut board);
            place_silkscreen_labels(&circuit, &mut board);
            render_pcb_png(&circuit, &board, PcbViewSide::Top, &opts.out_dir.join("pcb_top.png"))?;
            render_pcb_png(&circuit, &board, PcbViewSide::Bottom, &opts.out_dir.join("pcb_bottom.png"))?;
            println!(
                "Routed {:.1}% | {:.1}mm | {} vias | {} airwires -> {}",
                board.routing_completion_pct(&circuit),
                board.total_trace_length_mm(),
                board.vias.len(),
                board.airwires.len(),
                opts.out_dir.display()
            );
            Ok(())
        }
        "eval" => {
            let opts = parse_opts(&args[2..], false)?;
            let src = fs::read_to_string(&opts.file)
                .map_err(|e| format!("failed to read {}: {e}", opts.file.display()))?;
            let mut circuit = parse_kirch_with_base_dir(&src, opts.file.parent())?;
            if let Some(pitch) = opts.stitch_gnd_mm {
                circuit.board.stitch_gnd_mm = Some(pitch);
            }
            let ampacity_notes = if opts.autofix {
                autofix_high_current_net_widths(&mut circuit)
            } else {
                Vec::new()
            };
            let mut board = auto_place_pcb(&circuit, 0);
            route_pcb(&circuit, &mut board, 8);
            generate_copper_pours(&circuit, &mut board);
            place_silkscreen_labels(&circuit, &mut board);
            let mut ev = evaluate_hardware(&circuit, &mut board, opts.autofix);
            if circuit
                .sim
                .analyses
                .iter()
                .any(|a| matches!(a, kirch::circuit::AnalysisSpec::Ac { .. }))
                && let Ok(sim_r) = run_all_simulations(&circuit)
            {
                ev.si_diags.extend(audit_ac_stability(&circuit, &sim_r));
            }
            if !ampacity_notes.is_empty() {
                ev.autofix_attempts += ampacity_notes.len();
                ev.autofix_applied.extend(ampacity_notes);
            }
            if opts.json {
                let j = Json::obj(vec![
                    ("erc_errors", Json::Number(ev.erc_errors() as f64)),
                    ("drc_errors", Json::Number(ev.drc_errors() as f64)),
                    ("total_power_mw", Json::Number(ev.total_power_w * 1000.0)),
                    ("erc", Json::Array(ev.erc.iter().map(diag_to_json).collect())),
                    ("drc", Json::Array(ev.drc.iter().map(diag_to_json).collect())),
                    ("thermal", Json::Array(ev.thermal.iter().map(diag_to_json).collect())),
                    ("si_diagnostics", Json::Array(ev.si_diags.iter().map(diag_to_json).collect())),
                    ("signal_integrity", si_to_json(&ev.si)),
                    ("dfm_summary", dfm_to_json(&analyze_dfm(&circuit, Some(&board), 10))),
                ]);
                println!("{}", j.to_pretty_string());
            } else {
                println!(
                    "Eval ({}): ERC errors={} | DRC errors={} | Power={:.2}mW | Z0(ms)={:.1}Ω | Autofix passes={}",
                    circuit.board.name,
                    ev.erc_errors(),
                    ev.drc_errors(),
                    ev.total_power_w * 1000.0,
                    ev.si.stackup.default_microstrip_z0_ohm,
                    ev.autofix_attempts
                );
                for d in ev
                    .erc
                    .iter()
                    .chain(ev.drc.iter())
                    .chain(ev.thermal.iter())
                    .chain(ev.si_diags.iter())
                {
                    println!("  [{} {}] {}", d.severity.as_str().to_uppercase(), d.code, d.message);
                }
            }
            if ev.erc_errors() > 0 || ev.drc_errors() > 0 {
                return Err("hardware evaluation found errors".to_string());
            }
            Ok(())
        }
        "export" => {
            let opts = parse_opts(&args[2..], true)?;
            let src = fs::read_to_string(&opts.file)
                .map_err(|e| format!("failed to read {}: {e}", opts.file.display()))?;
            let mut circuit = parse_kirch_with_base_dir(&src, opts.file.parent())?;
            if let Some(pitch) = opts.stitch_gnd_mm {
                circuit.board.stitch_gnd_mm = Some(pitch);
            }
            let sch = layout_schematic(&circuit);
            let mut board = auto_place_pcb(&circuit, 0);
            route_pcb(&circuit, &mut board, 8);
            generate_copper_pours(&circuit, &mut board);
            place_silkscreen_labels(&circuit, &mut board);
            let ev = evaluate_hardware(&circuit, &mut board, opts.autofix);
            let manifest = export_all_manufacturing(&circuit, &sch, &board, &opts.out_dir)?;
            let zip_note = if opts.fab_zip {
                let zp = export_fab_gerber_zip(&manifest)?;
                format!(" + {}", zp.display())
            } else {
                String::new()
            };
            let bot_note = if manifest.assembly_bot_svg.is_some() {
                " + assembly_top/bot.svg"
            } else {
                " + assembly_top.svg"
            };
            println!(
                "Exported {} Gerbers + Excellon + BOM/CPL + KiCad + 3D GLB{bot_note}{zip_note} (DRC errors={}) -> {}",
                manifest.gerber_files.len(),
                ev.drc_errors(),
                opts.out_dir.display()
            );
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
