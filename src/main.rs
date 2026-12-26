//! `kirch` CLI entrypoint: build, sim, route, eval (--autofix), export, parts, and mcp.

use std::env;
use std::fs;
use std::path::PathBuf;
use std::process;

use kirch::check::evaluate_hardware;
use kirch::dsl::parse_kirch;
use kirch::export::export_all_manufacturing;
use kirch::json::Json;
use kirch::library::{all_canonical_types, lookup_component};
use kirch::math::format_eng;
use kirch::mcp::run_mcp_stdio;
use kirch::pcb::auto_place_pcb;
use kirch::pcb_render::{PcbViewSide, generate_copper_pours, place_silkscreen_labels, render_pcb_png};
use kirch::pipeline::{diag_to_json, outcome_to_json, run_full_build, sim_to_json};
use kirch::plot::{render_bode_png, render_dc_sweep_png, render_transient_png};
use kirch::router::route_pcb;
use kirch::schematic::layout_schematic;
use kirch::spice::run_all_simulations;

fn print_usage() {
    eprintln!(
        "kirch v{} — Pure-Rust AI-Native Closed-Loop Hardware EDA Engine

USAGE:
  kirch build  <file.kirch> [-o <dir>] [--autofix] [--json]   Full closed-loop build (Sch + SPICE + PCB + Eval + Gerber/KiCad)
  kirch sim    <file.kirch> [-o <dir>] [--json]               Run MNA SPICE simulation (DC/AC/Transient) & render plots
  kirch route  <file.kirch> [-o <dir>] [--json]               Auto-place, route, pour GND, silkscreen & render PCB PNGs
  kirch eval   <file.kirch> [-o <dir>] [--autofix] [--json]   Run ERC + DRC + Thermal power audit (optional --autofix)
  kirch export <file.kirch> [-o <dir>] [--autofix]            Export RS-274X Gerber, Excellon .drl, BOM/CPL, KiCad files
  kirch mcp                                                   Start Slim 5-tool MCP JSON-RPC 2.0 stdio server
  kirch parts                                                 List built-in standard components and IPC-7351 footprints
  kirch --version                                             Print version",
        env!("CARGO_PKG_VERSION")
    );
}

struct CliOpts {
    file: PathBuf,
    out_dir: PathBuf,
    autofix: bool,
    json: bool,
}

fn parse_opts(args: &[String], default_autofix: bool) -> Result<CliOpts, String> {
    let mut file: Option<PathBuf> = None;
    let mut out_dir: Option<PathBuf> = None;
    let mut autofix = default_autofix;
    let mut json = false;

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
            "--autofix" => autofix = true,
            "--no-autofix" => autofix = false,
            "--json" => json = true,
            other if !other.starts_with('-') => {
                file = Some(PathBuf::from(other));
            }
            other => return Err(format!("unknown flag '{other}'")),
        }
        i += 1;
    }

    let file = file.ok_or_else(|| "missing input .kirch file".to_string())?;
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
        json,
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
        "build" => {
            let opts = parse_opts(&args[2..], true)?;
            let src = fs::read_to_string(&opts.file)
                .map_err(|e| format!("failed to read {}: {e}", opts.file.display()))?;
            let out = run_full_build(&src, &opts.out_dir, opts.autofix)?;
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
                        println!(
                            "  {ch:<10}: min={:+.3}V  max={:+.3}V  avg={:+.3}V  vpp={:.3}V  ripple={:.3}V",
                            st.min, st.max, st.avg, st.vpp, st.ripple_vpp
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
                    "PCB Route: {:.1}% routed | {:.1}mm total trace | {} vias | {} airwires",
                    out.board.routing_completion_pct(&out.circuit),
                    out.board.total_trace_length_mm(),
                    out.board.vias.len(),
                    out.board.airwires.len()
                );
                println!(
                    "Health: ERC errors={} | DRC errors={} | Thermal alerts={}",
                    out.eval.erc_errors(),
                    out.eval.drc_errors(),
                    out.eval.thermal.len()
                );
                for d in out.eval.erc.iter().chain(out.eval.drc.iter()).chain(out.eval.thermal.iter()) {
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
            let circuit = parse_kirch(&src)?;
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
            if opts.json {
                println!("{}", sim_to_json(&rep).to_pretty_string());
            } else {
                println!("Simulated {} successfully -> {}", circuit.board.name, opts.out_dir.display());
            }
            Ok(())
        }
        "route" => {
            let opts = parse_opts(&args[2..], false)?;
            let src = fs::read_to_string(&opts.file)
                .map_err(|e| format!("failed to read {}: {e}", opts.file.display()))?;
            let circuit = parse_kirch(&src)?;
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
            let circuit = parse_kirch(&src)?;
            let mut board = auto_place_pcb(&circuit, 0);
            route_pcb(&circuit, &mut board, 8);
            generate_copper_pours(&circuit, &mut board);
            place_silkscreen_labels(&circuit, &mut board);
            let ev = evaluate_hardware(&circuit, &mut board, opts.autofix);
            if opts.json {
                let j = Json::obj(vec![
                    ("erc_errors", Json::Number(ev.erc_errors() as f64)),
                    ("drc_errors", Json::Number(ev.drc_errors() as f64)),
                    ("total_power_mw", Json::Number(ev.total_power_w * 1000.0)),
                    ("erc", Json::Array(ev.erc.iter().map(diag_to_json).collect())),
                    ("drc", Json::Array(ev.drc.iter().map(diag_to_json).collect())),
                    ("thermal", Json::Array(ev.thermal.iter().map(diag_to_json).collect())),
                ]);
                println!("{}", j.to_pretty_string());
            } else {
                println!(
                    "Eval ({}): ERC errors={} | DRC errors={} | Power={:.2}mW | Autofix passes={}",
                    circuit.board.name,
                    ev.erc_errors(),
                    ev.drc_errors(),
                    ev.total_power_w * 1000.0,
                    ev.autofix_attempts
                );
                for d in ev.erc.iter().chain(ev.drc.iter()).chain(ev.thermal.iter()) {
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
            let circuit = parse_kirch(&src)?;
            let sch = layout_schematic(&circuit);
            let mut board = auto_place_pcb(&circuit, 0);
            route_pcb(&circuit, &mut board, 8);
            generate_copper_pours(&circuit, &mut board);
            place_silkscreen_labels(&circuit, &mut board);
            let ev = evaluate_hardware(&circuit, &mut board, opts.autofix);
            let manifest = export_all_manufacturing(&circuit, &sch, &board, &opts.out_dir)?;
            println!(
                "Exported {} Gerbers + Excellon + BOM/CPL + KiCad (DRC errors={}) -> {}",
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
