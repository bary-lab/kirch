//! Real-subprocess end-to-end test driving `kirch mcp` over stdio JSON-RPC 2.0 across all 5 Slim tools.

use std::io::Write;
use std::path::PathBuf;
use std::process::{Command, Stdio};

use kirch::json::Json;

#[test]
fn test_mcp_stdio_all_five_tools_closed_loop() {
    let bin = env!("CARGO_BIN_EXE_kirch");
    let out_dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("mcp_stdio_e2e");
    let _ = std::fs::remove_dir_all(&out_dir);

    let dir_s = |sub: &str| out_dir.join(sub).display().to_string();
    let requests = vec![
        r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}"#.to_string(),
        r#"{"jsonrpc":"2.0","id":2,"method":"tools/list"}"#.to_string(),
        Json::obj(vec![
            ("jsonrpc", Json::str_val("2.0")),
            ("id", Json::Number(3.0)),
            ("method", Json::str_val("tools/call")),
            (
                "params",
                Json::obj(vec![
                    ("name", Json::str_val("kirch_compile")),
                    (
                        "arguments",
                        Json::obj(vec![
                            ("file", Json::str_val("examples/02_sallen_key_lpf.kirch")),
                            ("out_dir", Json::str_val(dir_s("compile"))),
                        ]),
                    ),
                ]),
            ),
        ])
        .to_compact_string(),
        Json::obj(vec![
            ("jsonrpc", Json::str_val("2.0")),
            ("id", Json::Number(4.0)),
            ("method", Json::str_val("tools/call")),
            (
                "params",
                Json::obj(vec![
                    ("name", Json::str_val("kirch_simulate")),
                    (
                        "arguments",
                        Json::obj(vec![
                            ("file", Json::str_val("examples/02_sallen_key_lpf.kirch")),
                            ("out_dir", Json::str_val(dir_s("sim"))),
                        ]),
                    ),
                ]),
            ),
        ])
        .to_compact_string(),
        Json::obj(vec![
            ("jsonrpc", Json::str_val("2.0")),
            ("id", Json::Number(5.0)),
            ("method", Json::str_val("tools/call")),
            (
                "params",
                Json::obj(vec![
                    ("name", Json::str_val("kirch_layout_route")),
                    (
                        "arguments",
                        Json::obj(vec![
                            ("file", Json::str_val("examples/01_usbc_ldo.kirch")),
                            ("out_dir", Json::str_val(dir_s("route"))),
                        ]),
                    ),
                ]),
            ),
        ])
        .to_compact_string(),
        Json::obj(vec![
            ("jsonrpc", Json::str_val("2.0")),
            ("id", Json::Number(6.0)),
            ("method", Json::str_val("tools/call")),
            (
                "params",
                Json::obj(vec![
                    ("name", Json::str_val("kirch_eval")),
                    (
                        "arguments",
                        Json::obj(vec![
                            ("file", Json::str_val("examples/01_usbc_ldo.kirch")),
                            ("out_dir", Json::str_val(dir_s("eval"))),
                            ("autofix", Json::Bool(true)),
                        ]),
                    ),
                ]),
            ),
        ])
        .to_compact_string(),
        Json::obj(vec![
            ("jsonrpc", Json::str_val("2.0")),
            ("id", Json::Number(7.0)),
            ("method", Json::str_val("tools/call")),
            (
                "params",
                Json::obj(vec![
                    ("name", Json::str_val("kirch_export")),
                    (
                        "arguments",
                        Json::obj(vec![
                            ("file", Json::str_val("examples/01_usbc_ldo.kirch")),
                            ("out_dir", Json::str_val(dir_s("export"))),
                            ("autofix", Json::Bool(true)),
                        ]),
                    ),
                ]),
            ),
        ])
        .to_compact_string(),
    ];

    let mut child = Command::new(bin)
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("failed to spawn kirch mcp");

    {
        let stdin = child.stdin.as_mut().unwrap();
        for req in &requests {
            writeln!(stdin, "{req}").unwrap();
        }
    }

    let output = child.wait_with_output().expect("failed waiting on kirch mcp");
    assert!(
        output.status.success(),
        "kirch mcp exited with error: {}",
        String::from_utf8_lossy(&output.stderr)
    );

    let stdout_str = String::from_utf8(output.stdout).unwrap();
    let lines: Vec<&str> = stdout_str.lines().filter(|l| !l.trim().is_empty()).collect();
    assert_eq!(lines.len(), 7, "expected 7 JSON-RPC responses, got {}", lines.len());

    // Validate initialize + 5 tools + all 5 tool calls succeeded without isError
    let r2 = Json::parse(lines[1]).unwrap();
    let Json::Array(tools) = r2.get("result").unwrap().get("tools").unwrap() else {
        panic!("missing tools array");
    };
    assert_eq!(tools.len(), 5);

    for (idx, line) in lines.iter().enumerate().skip(2) {
        let resp = Json::parse(line).unwrap();
        assert_eq!(
            resp.get("result").unwrap().get("isError").unwrap().as_bool(),
            Some(false),
            "MCP tool call #{} failed: {line}",
            idx + 1
        );
    }

    // Confirm export produced real Gerber & KiCad artifacts on disk (Windows-safe Path joins)
    assert!(out_dir.join("export").join("schematic.png").exists());
    assert!(out_dir.join("export").join("pcb_top.png").exists());
    assert!(out_dir.join("export").join("gerber").exists());
    assert!(out_dir.join("export").join("kicad").exists());
}
