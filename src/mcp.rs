//! Slim 5-tool MCP (Model Context Protocol) JSON-RPC 2.0 server over stdio.
//! Exposes: `kirch_compile`, `kirch_simulate`, `kirch_layout_route`, `kirch_eval`, `kirch_export`.

use std::io::{self, BufRead, Write};
use std::path::PathBuf;

use crate::check::{evaluate_hardware, run_erc};
use crate::dsl::parse_kirch;
use crate::export::{export_all_manufacturing, generate_bom_csv};
use crate::json::Json;
use crate::pcb::auto_place_pcb;
use crate::pcb_render::{PcbViewSide, generate_copper_pours, place_silkscreen_labels, render_pcb_png};
use crate::pipeline::{diag_to_json, outcome_to_json, run_full_build_opts, si_to_json, sim_to_json};
use crate::plot::{render_bode_png, render_dc_sweep_png, render_fft_png, render_noise_png, render_transient_png};
use crate::router::route_pcb;
use crate::schematic::{layout_schematic, render_schematic_png, render_schematic_svg};
use crate::spice::run_all_simulations;

/// Run the stdio JSON-RPC 2.0 MCP server loop until EOF.
pub fn run_mcp_stdio() -> Result<(), String> {
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut reader = stdin.lock();
    let mut writer = stdout.lock();
    let mut line = String::new();

    loop {
        line.clear();
        let n = reader.read_line(&mut line).map_err(|e| format!("stdin read: {e}"))?;
        if n == 0 {
            break;
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        // Support optional Content-Length header framing as well as newline-delimited JSON-RPC
        let payload = if trimmed.to_ascii_lowercase().starts_with("content-length:") {
            let len: usize = trimmed
                .split(':')
                .nth(1)
                .and_then(|s| s.trim().parse().ok())
                .unwrap_or(0);
            if len > 16 * 1024 * 1024 {
                return Err(format!("Content-Length {len} exceeds 16 MiB safety limit"));
            }
            // Consume empty header line(s)
            loop {
                let mut hdr = String::new();
                let hn = reader.read_line(&mut hdr).map_err(|e| format!("stdin hdr: {e}"))?;
                if hn == 0 || hdr.trim().is_empty() {
                    break;
                }
            }
            let mut buf = vec![0u8; len];
            use std::io::Read;
            reader.read_exact(&mut buf).map_err(|e| format!("stdin body: {e}"))?;
            String::from_utf8(buf).map_err(|e| format!("utf8 body: {e}"))?
        } else {
            trimmed.to_string()
        };

        if let Some(resp) = handle_jsonrpc_message(&payload) {
            let out_str = resp.to_compact_string();
            writeln!(writer, "{out_str}").map_err(|e| format!("stdout write: {e}"))?;
            writer.flush().map_err(|e| format!("stdout flush: {e}"))?;
        }
    }
    Ok(())
}

/// Handle a single MCP JSON-RPC 2.0 request string (pure function for easy unit testing).
pub fn handle_jsonrpc_message(raw: &str) -> Option<Json> {
    let req = match Json::parse(raw) {
        Ok(v) => v,
        Err(e) => {
            return Some(jsonrpc_error(Json::Null, -32700, &format!("Parse error: {e}")));
        }
    };

    let id = req.get("id").cloned();
    let method = req.get("method").and_then(Json::as_str).unwrap_or("");
    let params = req.get("params");

    // Notifications (no id) require no response
    let req_id = id?;

    match method {
        "initialize" => Some(jsonrpc_ok(
            req_id,
            Json::obj(vec![
                ("protocolVersion", Json::str_val("2024-11-05")),
                (
                    "capabilities",
                    Json::obj(vec![("tools", Json::obj(vec![]))]),
                ),
                (
                    "serverInfo",
                    Json::obj(vec![
                        ("name", Json::str_val("kirch")),
                        ("version", Json::str_val(env!("CARGO_PKG_VERSION"))),
                    ]),
                ),
            ]),
        )),
        "ping" => Some(jsonrpc_ok(req_id, Json::obj(vec![]))),
        "tools/list" => Some(jsonrpc_ok(req_id, Json::obj(vec![("tools", slim_tool_defs())]))),
        "tools/call" => {
            let Some(p) = params else {
                return Some(jsonrpc_error(req_id, -32602, "Missing params"));
            };
            let tool_name = p.get("name").and_then(Json::as_str).unwrap_or("");
            let args = p.get("arguments");
            match execute_tool(tool_name, args) {
                Ok(result_json) => Some(jsonrpc_ok(
                    req_id,
                    Json::obj(vec![
                        (
                            "content",
                            Json::Array(vec![Json::obj(vec![
                                ("type", Json::str_val("text")),
                                ("text", Json::str_val(result_json.to_pretty_string())),
                            ])]),
                        ),
                        ("isError", Json::Bool(false)),
                    ]),
                )),
                Err(err_msg) => Some(jsonrpc_ok(
                    req_id,
                    Json::obj(vec![
                        (
                            "content",
                            Json::Array(vec![Json::obj(vec![
                                ("type", Json::str_val("text")),
                                ("text", Json::str_val(err_msg)),
                            ])]),
                        ),
                        ("isError", Json::Bool(true)),
                    ]),
                )),
            }
        }
        other => Some(jsonrpc_error(
            req_id,
            -32601,
            &format!("Method not found: {other}"),
        )),
    }
}

fn slim_tool_defs() -> Json {
    let common_props = |extra: Vec<(&str, Json)>| {
        let mut props = vec![
            (
                "source",
                Json::obj(vec![
                    ("type", Json::str_val("string")),
                    ("description", Json::str_val("Inline .kirch circuit DSL source code")),
                ]),
            ),
            (
                "file",
                Json::obj(vec![
                    ("type", Json::str_val("string")),
                    ("description", Json::str_val("Path to a .kirch file (alternative to source)")),
                ]),
            ),
            (
                "out_dir",
                Json::obj(vec![
                    ("type", Json::str_val("string")),
                    ("description", Json::str_val("Output directory for generated PNG/SVG/Gerber/KiCad files")),
                ]),
            ),
        ];
        props.extend(extra);
        Json::obj(vec![
            ("type", Json::str_val("object")),
            ("properties", Json::obj(props)),
        ])
    };

    Json::Array(vec![
        Json::obj(vec![
            ("name", Json::str_val("kirch_compile")),
            ("description", Json::str_val("Compile .kirch DSL into strongly-typed netlist, BOM, ERC report, and schematic SVG/PNG.")),
            ("inputSchema", common_props(vec![])),
        ]),
        Json::obj(vec![
            ("name", Json::str_val("kirch_simulate")),
            ("description", Json::str_val("Run pure-Rust MNA SPICE simulation (DC OP, DC Sweep, AC Bode, Transient, Temp, Monte Carlo, Noise, FFT, ParamSweep) and render oscilloscope/Bode PNG plots.")),
            ("inputSchema", common_props(vec![])),
        ]),
        Json::obj(vec![
            ("name", Json::str_val("kirch_layout_route")),
            ("description", Json::str_val("Auto-place components, route 2L/4L 45-deg traces, pour GND copper with thermal reliefs, avoid silkscreen collisions, and render top/bottom ENIG PCB PNGs.")),
            ("inputSchema", common_props(vec![])),
        ]),
        Json::obj(vec![
            ("name", Json::str_val("kirch_eval")),
            ("description", Json::str_val("Run full hardware health audit (ERC, exact Euclidean DRC, SPICE power & temperature rise) with optional autofix loop.")),
            (
                "inputSchema",
                common_props(vec![(
                    "autofix",
                    Json::obj(vec![
                        ("type", Json::str_val("boolean")),
                        ("description", Json::str_val("Automatically re-layout/re-route/adjust silkscreen to achieve 0 DRC violations")),
                    ]),
                )]),
            ),
        ]),
        Json::obj(vec![
            ("name", Json::str_val("kirch_export")),
            ("description", Json::str_val("Run complete closed-loop build and export fab-ready RS-274X Gerbers, Excellon drill (.drl), BOM/CPL CSV, and native KiCad (.kicad_sch/.kicad_pcb).")),
            (
                "inputSchema",
                common_props(vec![(
                    "autofix",
                    Json::obj(vec![
                        ("type", Json::str_val("boolean")),
                        ("description", Json::str_val("Run DRC autofix before exporting manufacturing files (default true)")),
                    ]),
                )]),
            ),
        ]),
    ])
}

fn load_source_and_outdir(args: Option<&Json>) -> Result<(String, PathBuf), String> {
    let args = args.ok_or_else(|| "missing tool arguments".to_string())?;
    let src = if let Some(inline) = args.get("source").and_then(Json::as_str) {
        inline.to_string()
    } else if let Some(path) = args.get("file").and_then(Json::as_str) {
        std::fs::read_to_string(path).map_err(|e| format!("failed to read '{path}': {e}"))?
    } else {
        return Err("provide either 'source' (inline .kirch DSL) or 'file' (path)".to_string());
    };
    let out_dir = args
        .get("out_dir")
        .and_then(Json::as_str)
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("out/mcp"));
    Ok((src, out_dir))
}

fn execute_tool(name: &str, args: Option<&Json>) -> Result<Json, String> {
    let (src, out_dir) = load_source_and_outdir(args)?;
    std::fs::create_dir_all(&out_dir)
        .map_err(|e| format!("create out_dir {}: {e}", out_dir.display()))?;

    match name {
        "kirch_compile" => {
            let circuit = parse_kirch(&src)?;
            let erc = run_erc(&circuit);
            let sch = layout_schematic(&circuit);
            let svg_p = out_dir.join("schematic.svg");
            let png_p = out_dir.join("schematic.png");
            render_schematic_svg(&circuit, &sch, &svg_p)?;
            render_schematic_png(&circuit, &sch, &png_p)?;
            let bom = generate_bom_csv(&circuit);
            Ok(Json::obj(vec![
                ("board", Json::str_val(&circuit.board.name)),
                ("parts", Json::Number(circuit.parts.len() as f64)),
                ("nets", Json::Number(circuit.nets.len() as f64)),
                ("erc", Json::Array(erc.iter().map(diag_to_json).collect())),
                ("bom_csv", Json::str_val(bom)),
                ("schematic_svg", Json::str_val(svg_p.display().to_string())),
                ("schematic_png", Json::str_val(png_p.display().to_string())),
            ]))
        }
        "kirch_simulate" => {
            let circuit = parse_kirch(&src)?;
            let rep = run_all_simulations(&circuit)?;
            let mut plots = Vec::new();
            for (i, tr) in rep.transients.iter().enumerate() {
                let p = out_dir.join(format!("waveform_transient_{}.png", i + 1));
                render_transient_png(&circuit.board.name, tr, &p)?;
                plots.push(Json::str_val(p.display().to_string()));
            }
            for (i, ac) in rep.ac.iter().enumerate() {
                let p = out_dir.join(format!("bode_ac_{}.png", i + 1));
                render_bode_png(&circuit.board.name, ac, &p)?;
                plots.push(Json::str_val(p.display().to_string()));
            }
            for (i, dc) in rep.dc_sweeps.iter().enumerate() {
                let p = out_dir.join(format!("dc_sweep_{}.png", i + 1));
                render_dc_sweep_png(&circuit.board.name, dc, &p)?;
                plots.push(Json::str_val(p.display().to_string()));
            }
            for (i, ns) in rep.noise.iter().enumerate() {
                let p = out_dir.join(format!("noise_psd_{}.png", i + 1));
                render_noise_png(&circuit.board.name, ns, &p)?;
                plots.push(Json::str_val(p.display().to_string()));
            }
            for (i, ff) in rep.fft.iter().enumerate() {
                let p = out_dir.join(format!("fft_spectrum_{}.png", i + 1));
                render_fft_png(&circuit.board.name, ff, &p)?;
                plots.push(Json::str_val(p.display().to_string()));
            }
            Ok(Json::obj(vec![
                ("simulation", sim_to_json(&rep)),
                ("plots", Json::Array(plots)),
            ]))
        }
        "kirch_layout_route" => {
            let circuit = parse_kirch(&src)?;
            let mut board = auto_place_pcb(&circuit, 0);
            route_pcb(&circuit, &mut board, 8);
            generate_copper_pours(&circuit, &mut board);
            place_silkscreen_labels(&circuit, &mut board);
            let top_p = out_dir.join("pcb_top.png");
            let bot_p = out_dir.join("pcb_bottom.png");
            render_pcb_png(&circuit, &board, PcbViewSide::Top, &top_p)?;
            render_pcb_png(&circuit, &board, PcbViewSide::Bottom, &bot_p)?;
            Ok(Json::obj(vec![
                ("routing_pct", Json::Number(board.routing_completion_pct(&circuit))),
                ("trace_length_mm", Json::Number((board.total_trace_length_mm() * 100.0).round() / 100.0)),
                ("vias", Json::Number(board.vias.len() as f64)),
                ("airwires", Json::Number(board.airwires.len() as f64)),
                ("pcb_top_png", Json::str_val(top_p.display().to_string())),
                ("pcb_bottom_png", Json::str_val(bot_p.display().to_string())),
            ]))
        }
        "kirch_eval" => {
            let autofix = args.and_then(|a| a.get("autofix")).and_then(Json::as_bool).unwrap_or(false);
            let circuit = parse_kirch(&src)?;
            let mut board = auto_place_pcb(&circuit, 0);
            route_pcb(&circuit, &mut board, 8);
            generate_copper_pours(&circuit, &mut board);
            place_silkscreen_labels(&circuit, &mut board);
            let ev = evaluate_hardware(&circuit, &mut board, autofix);
            Ok(Json::obj(vec![
                ("erc_errors", Json::Number(ev.erc_errors() as f64)),
                ("drc_errors", Json::Number(ev.drc_errors() as f64)),
                ("total_power_mw", Json::Number((ev.total_power_w * 1000.0 * 1000.0).round() / 1000.0)),
                ("autofix_attempts", Json::Number(ev.autofix_attempts as f64)),
                ("autofix_applied", Json::Array(ev.autofix_applied.iter().map(|s| Json::str_val(s.clone())).collect())),
                ("erc", Json::Array(ev.erc.iter().map(diag_to_json).collect())),
                ("drc", Json::Array(ev.drc.iter().map(diag_to_json).collect())),
                ("thermal", Json::Array(ev.thermal.iter().map(diag_to_json).collect())),
                ("si_diagnostics", Json::Array(ev.si_diags.iter().map(diag_to_json).collect())),
                ("signal_integrity", si_to_json(&ev.si)),
            ]))
        }
        "kirch_export" => {
            let autofix = args.and_then(|a| a.get("autofix")).and_then(Json::as_bool).unwrap_or(true);
            let html = args.and_then(|a| a.get("html")).and_then(Json::as_bool).unwrap_or(false);
            let fab_zip = args.and_then(|a| a.get("fab_zip")).and_then(Json::as_bool).unwrap_or(false);
            let outcome = run_full_build_opts(&src, None, &out_dir, autofix, html, fab_zip)?;
            let _ = export_all_manufacturing(&outcome.circuit, &outcome.schematic, &outcome.board, &out_dir)?;
            Ok(outcome_to_json(&outcome))
        }
        other => Err(format!("unknown kirch MCP tool '{other}'")),
    }
}

fn jsonrpc_ok(id: Json, result: Json) -> Json {
    Json::obj(vec![
        ("jsonrpc", Json::str_val("2.0")),
        ("id", id),
        ("result", result),
    ])
}

fn jsonrpc_error(id: Json, code: i32, msg: &str) -> Json {
    Json::obj(vec![
        ("jsonrpc", Json::str_val("2.0")),
        ("id", id),
        (
            "error",
            Json::obj(vec![
                ("code", Json::Number(code as f64)),
                ("message", Json::str_val(msg)),
            ]),
        ),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_mcp_slim_5_tools_protocol() {
        let init = handle_jsonrpc_message(r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}"#).unwrap();
        assert_eq!(init.get("result").unwrap().get("serverInfo").unwrap().get("name").unwrap().as_str(), Some("kirch"));

        let list = handle_jsonrpc_message(r#"{"jsonrpc":"2.0","id":2,"method":"tools/list"}"#).unwrap();
        let Json::Array(tools) = list.get("result").unwrap().get("tools").unwrap() else {
            panic!("expected tools array");
        };
        assert_eq!(tools.len(), 5, "Slim MCP must expose exactly 5 tools");

        let tmp = std::env::temp_dir().join("kirch_mcp_test");
        let call_req = Json::obj(vec![
            ("jsonrpc", Json::str_val("2.0")),
            ("id", Json::Number(3.0)),
            ("method", Json::str_val("tools/call")),
            (
                "params",
                Json::obj(vec![
                    ("name", Json::str_val("kirch_simulate")),
                    (
                        "arguments",
                        Json::obj(vec![
                            (
                                "source",
                                Json::str_val(
                                    "parts { R1: res_0603 = 1k; C1: cap_0603 = 100nF } nets { VIN { R1.1 } VOUT { R1.2, C1.1 } GND { C1.2 } } sim { supply VIN = ac(1V); ac 10Hz..100kHz pts 60 input(V_VIN) output(VOUT) }",
                                ),
                            ),
                            ("out_dir", Json::str_val(tmp.display().to_string())),
                        ]),
                    ),
                ]),
            ),
        ]);
        let resp = handle_jsonrpc_message(&call_req.to_compact_string()).unwrap();
        assert_eq!(resp.get("result").unwrap().get("isError").unwrap().as_bool(), Some(false));
        let _ = std::fs::remove_dir_all(&tmp);
    }
}
