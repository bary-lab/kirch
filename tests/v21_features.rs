//! Comprehensive v2.1.0 feature & hardening test suite:
//! 1. High-speed SI (IPC-2141 / Hammerstad-Jensen Z0/Zdiff + stackup + DSL impedance constraints)
//! 2. True serpentine/trombone diff-pair length matching with 0 DRC errors
//! 3. Board keepout zones across placement, router, pour, DRC-009, and KiCad export
//! 4. Teardrop transitions in PCB, Gerber, and KiCad export
//! 5. SPICE Temperature Sweep (-40C..85C) silicon thermal physics & Monte Carlo tolerance analysis
//! 6. Pure-Rust 3D glTF 2.0 (.glb) PCB assembly export & validation
//! 7. Fuzz / malformed-DSL / adversarial JSON / MCP hardening (zero panics)

use std::fs;
use std::path::PathBuf;

use kirch::check::{evaluate_hardware, run_drc};
use kirch::dsl::parse_kirch;
use kirch::export::{
    export_all_manufacturing, validate_excellon_syntax, validate_gerber_syntax, validate_sexpr_balanced,
};
use kirch::export_3d::validate_glb_syntax;
use kirch::json::Json;
use kirch::mcp::handle_jsonrpc_message;
use kirch::pcb::auto_place_pcb;
use kirch::pcb_render::{generate_copper_pours, place_silkscreen_labels};
use kirch::pipeline::{outcome_to_json, run_full_build};
use kirch::router::route_pcb;
use kirch::schematic::layout_schematic;
use kirch::spice::run_all_simulations;

#[test]
fn test_v21_high_speed_si_keepout_teardrops_and_3d_glb() {
    let dsl = r#"
        board "High-Speed USB RF Node" {
            size: 62mm x 38mm
            layers: 4
            mask: blue
            thickness: 1.6mm
            substrate_er: 4.4
            copper_oz: 1oz
            prepreg: 0.20mm
            keepout "ANTENNA_CLR" rect(50mm, 3mm, 59mm, 14mm)
            rules {
                trace: 0.25mm
                power_trace: 0.50mm
                diff_width: 0.22mm
                diff_gap: 0.20mm
                clearance: 0.20mm
                via_drill: 0.30mm
                via_size: 0.60mm
                edge_clearance: 0.50mm
            }
        }
        parts {
            J1: usb_c_power = USB-C @ (5.5mm, 19mm, 0deg)
            U1: ldo_sot223 = AMS1117-3.3 (vout=3.3V, vdrop=1.1V)
            C1: cap_0805 = 10uF
            C2: cap_0805 = 10uF
            U2: esp32_mod = ESP32-C3 @ (32mm, 19mm, 0deg)
            R1: res_0603 = 5.1k
            R2: res_0603 = 5.1k
            R3: res_0603 = 470
            LED1: led_0603 = green
        }
        nets {
            VBUS  { J1.VBUS, C1.1, U1.IN } @power(width=0.50mm)
            CC1   { J1.CC1, R1.1 }
            CC2   { J1.CC2, R2.1 }
            DP    { J1.DP, U2.USB_DP } @diff_pair(pair=USB, width=0.22mm, gap=0.20mm, impedance=90ohm)
            DN    { J1.DN, U2.USB_DN } @diff_pair(pair=USB, width=0.22mm, gap=0.20mm, impedance=90ohm)
            V3V3  { U1.OUT, C2.1, U2.VDD } @power(width=0.50mm)
            STAT  { U2.LED_IO, R3.1 } @impedance(50ohm)
            LED_A { R3.2, LED1.A }
            GND   { J1.GND, R1.2, R2.2, C1.2, U1.GND, C2.2, U2.GND, LED1.K } @pour
        }
        sim {
            supply VBUS = dc(5.0V)
            op
            assert op V(V3V3) in 3.20V..3.38V
        }
    "#;

    let out_dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("v21_hs_si_keepout");
    let out = run_full_build(dsl, &out_dir, true).expect("full build should succeed");

    // 1. Zero DRC & ERC violations (including DRC-009 keepout compliance)
    assert_eq!(out.eval.erc_errors(), 0, "ERC: {:?}", out.eval.erc);
    assert_eq!(out.eval.drc_errors(), 0, "DRC: {:?}", out.eval.drc);
    assert_eq!(out.board.airwires.len(), 0);

    // 2. Keepout zone honored in copper pour cells
    let ko = &out.circuit.board.keepouts[0];
    for pour in &out.board.pours {
        let cx = ((ko.rect.center().x / pour.resolution_mm).floor() as usize).min(pour.cols - 1);
        let cy = ((ko.rect.center().y / pour.resolution_mm).floor() as usize).min(pour.rows - 1);
        assert!(
            !pour.cells[cy * pour.cols + cx],
            "copper pour intruded into keepout zone center!"
        );
    }

    // 3. Teardrops generated & exported cleanly to Gerber & KiCad
    assert!(!out.board.teardrops.is_empty(), "expected teardrops at pad/via junctions");
    for gf in &out.artifacts.export.gerber_files {
        let txt = fs::read_to_string(gf).unwrap();
        validate_gerber_syntax(&txt).unwrap();
    }
    let drl = fs::read_to_string(&out.artifacts.export.drill_file).unwrap();
    validate_excellon_syntax(&drl).unwrap();
    let kpcb = fs::read_to_string(&out.artifacts.export.kicad_pcb).unwrap();
    validate_sexpr_balanced(&kpcb).unwrap();
    assert!(kpcb.contains("(keepout (tracks not_allowed)"), "KiCad keepout missing");
    assert!(kpcb.contains("(teardrops "), "KiCad teardrops missing");

    // 4. Signal Integrity impedance report populated & accurate
    let si = &out.eval.si;
    assert_eq!(si.stackup.layers, 4);
    assert!(si.stackup.inner_stripline_z0_ohm.is_some());
    let usb_dp = si
        .nets
        .iter()
        .find(|n| n.net_name == "DP")
        .expect("DP net missing in SI report");
    assert_eq!(usb_dp.target_z_ohm, Some(90.0));
    assert!(
        usb_dp.computed_z_ohm > 75.0 && usb_dp.computed_z_ohm < 110.0,
        "unexpected 4L USB Zdiff={}",
        usb_dp.computed_z_ohm
    );
    assert_eq!(si.diff_pairs.len(), 1);
    assert!(
        si.diff_pairs[0].skew_mm < 2.0,
        "trombone matching should keep diff skew small, got {:.2}mm",
        si.diff_pairs[0].skew_mm
    );

    // 5. Pure-Rust 3D GLB model exported and structurally valid
    let glb_bytes = fs::read(&out.artifacts.export.model_3d_glb).expect("GLB file missing");
    let mesh_count = validate_glb_syntax(&glb_bytes).expect("invalid GLB binary");
    assert!(mesh_count >= 5);

    // 6. JSON report exposes signal_integrity & model_3d_glb cleanly
    let json = outcome_to_json(&out);
    assert!(json.get("signal_integrity").is_some());
    assert!(json.get("artifacts").and_then(|a| a.get("model_3d_glb")).is_some());
}

#[test]
fn test_v21_trombone_meander_reduces_asymmetric_diff_pair_skew() {
    // Deliberately create an asymmetric pair where DP is much shorter than DN so trombone meanders MUST activate
    let dsl = r#"
        board "Trombone Skew Test" {
            size: 56mm x 34mm
            layers: 2
            rules { trace: 0.25mm; diff_width: 0.25mm; diff_gap: 0.20mm; clearance: 0.20mm }
        }
        parts {
            J1: header_1x4 @ (8mm, 17mm, 0deg)
            J2: header_1x4 @ (46mm, 17mm, 0deg)
            R1: res_0603 = 100 @ (27mm, 8mm, 0deg)
        }
        nets {
            DP  { J1.1, J2.1 } @diff_pair(pair=HS, width=0.25mm, gap=0.20mm)
            DN  { J1.2, R1.1 } @diff_pair(pair=HS, width=0.25mm, gap=0.20mm)
            DN2 { R1.2, J2.2 }
            GND { J1.4, J2.4 } @pour
        }
    "#;
    let c = parse_kirch(dsl).unwrap();
    let mut board = auto_place_pcb(&c, 0);
    route_pcb(&c, &mut board, 6);
    generate_copper_pours(&c, &mut board);
    place_silkscreen_labels(&c, &mut board);
    let drc = run_drc(&c, &board);
    let drc_errs: Vec<_> = drc
        .iter()
        .filter(|d| d.severity == kirch::check::Severity::Error)
        .collect();
    assert!(drc_errs.is_empty(), "trombone meanders must preserve 0 DRC errors: {drc_errs:?}");

    // DN is shorter (~22mm direct vs ~38mm for DP), so trombone meanders should increase DN segment count
    let dn_idx = c.find_net("DN").unwrap().0;
    let dn_segs = board.traces.iter().filter(|t| t.net_idx == dn_idx).count();
    assert!(
        dn_segs >= 5,
        "expected serpentine/trombone meander segments added to shorter diff leg, got {dn_segs}"
    );
}

#[test]
fn test_v21_spice_temp_sweep_and_monte_carlo_physics() {
    let dsl = r#"
        parts {
            R1: res_0603 = 1k (tol=1%)
            R2: res_0603 = 1k (tol=1%)
            C1: cap_0603 = 100nF (tol=5%)
            D1: diode_sod123 = 1N4148 (is=2.52e-9, n=1.75)
        }
        nets {
            VIN  { R1.1, R2.1 }
            VD   { R1.2, D1.A }
            VFIL { R2.2, C1.1 }
            GND  { D1.K, C1.2 }
        }
        sim {
            supply VIN = ac(dc=5.0V, mag=1.0V)
            op
            ac 10Hz..100kHz pts 80 input(V_VIN) output(VFIL)
            temp -40C..85C step 25C probe(VD)
            mc runs=40 tol=5% seed=123 probe(VD, VFIL)
            assert op V(VD) in 0.45V..0.85V
        }
    "#;
    let c = parse_kirch(dsl).unwrap();
    let rep = run_all_simulations(&c).unwrap();

    // 1. Temperature sweep: silicon diode Vf MUST decrease with temperature (~ -1.5 to -2.6 mV/°C)
    assert_eq!(rep.temp_sweeps.len(), 1);
    let ts = &rep.temp_sweeps[0];
    assert_eq!(ts.temps_c.len(), 6); // -40, -15, 10, 35, 60, 85
    let vd_vals = &ts.traces["VD"];
    let vf_cold = vd_vals[0];
    let vf_hot = *vd_vals.last().unwrap();
    let dv_per_c_mv = ((vf_hot - vf_cold) / (85.0 - (-40.0))) * 1000.0;
    assert!(
        vf_cold > vf_hot,
        "silicon diode Vf must drop with rising temperature: cold={vf_cold}V hot={vf_hot}V"
    );
    assert!(
        dv_per_c_mv < -1.0 && dv_per_c_mv > -3.5,
        "unexpected silicon diode tempco {dv_per_c_mv:.2} mV/°C"
    );

    // 2. Monte Carlo tolerance analysis: 40 runs, non-zero spread on AC cutoff frequency, 100% op pass
    assert_eq!(rep.monte_carlo.len(), 1);
    let mc = &rep.monte_carlo[0];
    assert_eq!(mc.runs, 40);
    assert_eq!(mc.assertions_passed, mc.assertions_total);
    let fc_stats = mc.ac_cutoff_hz.as_ref().expect("MC should track AC cutoff spread");
    assert!(
        (fc_stats.nominal - 1591.55).abs() < 15.0,
        "unexpected nominal RC fc={}",
        fc_stats.nominal
    );
    assert!(
        fc_stats.std_dev > 5.0 && fc_stats.max > fc_stats.min,
        "MC should exhibit realistic tolerance spread on fc: {fc_stats:?}"
    );
}

#[test]
fn test_v21_keepout_drc_detects_forced_violation() {
    let dsl = r#"
        board "Forced Keepout Violation" {
            size: 40mm x 30mm
            keepout "NO_GO" rect(10mm, 10mm, 20mm, 20mm)
        }
        parts {
            R1: res_0603 = 1k @ (5mm, 15mm, 0deg)
            R2: res_0603 = 1k @ (35mm, 15mm, 0deg)
        }
        nets {
            SIG { R1.1, R2.1 }
            GND { R1.2, R2.2 } @pour
        }
    "#;
    let c = parse_kirch(dsl).unwrap();
    let mut board = auto_place_pcb(&c, 0);
    route_pcb(&c, &mut board, 6);
    generate_copper_pours(&c, &mut board);
    place_silkscreen_labels(&c, &mut board);
    let eval = evaluate_hardware(&c, &mut board, true);
    assert_eq!(eval.drc_errors(), 0, "router should detour cleanly around keepout");

    // Inject a rogue trace straight through keepout and confirm DRC-009 catches it
    board.traces.push(kirch::pcb::TraceSegment {
        net_idx: 0,
        layer: kirch::pcb::CopperLayer::FCu,
        x0: 12.0,
        y0: 15.0,
        x1: 18.0,
        y1: 15.0,
        width: 0.25,
    });
    let drc = run_drc(&c, &board);
    assert!(
        drc.iter().any(|d| d.code == "DRC-009"),
        "expected DRC-009 keepout violation diagnostic"
    );
}

#[test]
fn test_v21_fuzz_malformed_dsl_json_and_mcp_never_panic() {
    let bad_dsl_cases = [
        "",
        "   \n\t// only comment",
        "/* unterminated comment",
        "board \"unterminated",
        "board { size: 0mm x 0mm }",
        "board { size: NaN x 10mm }",
        "board { layers: 99 }",
        "board { thickness: -5mm }",
        "board { substrate_er: 0 }",
        "board { copper_oz: 99oz }",
        "board { keepout rect(10mm, 10mm, 10mm, 10mm) }",
        "board { keepout circle(1,2,3) }",
        "parts {}",
        "parts { R1: unknown_ic = 10k }",
        "parts { R1: res_0603 = 1k; R1: res_0603 = 2k }",
        "parts { R1: res_0603 = 1k } nets { A { R1.99 } }",
        "parts { R1: res_0603 = 1k } nets { A { R1.1 } B { R1.1 } }",
        "parts { R1: res_0603 = 1k } nets { A { R1.1 } @bogus(1) }",
        "parts { R1: res_0603 = 1k } nets { A { R1.1 } } sim { supply NONEXIST = dc(5V) }",
        "parts { R1: res_0603 = 1k } nets { A { R1.1 } } sim { temp 1..2..3 }",
        "parts { R1: res_0603 = 1k } nets { A { R1.1 } } sim { mc runs=notanumber }",
        "{{{))):::...\"\\",
        "parts { R1: res_0603 @ (1mm, ) }",
    ];

    for (idx, case) in bad_dsl_cases.iter().enumerate() {
        let res = parse_kirch(case);
        assert!(res.is_err(), "malformed DSL case #{idx} unexpectedly parsed: {case:?}");
    }

    // Adversarial JSON cases (including deep nesting stack-overflow guard)
    let deep_arr = "[".repeat(500) + &"]".repeat(500);
    let deep_obj = "{\"a\":".repeat(500) + "1" + &"}".repeat(500);
    let bad_json_cases = [
        "",
        "{",
        "[1, 2,",
        "\"unterminated",
        "\"\\u12\"",
        "\"\\x\"",
        "{\"a\": 1} trailing",
        deep_arr.as_str(),
        deep_obj.as_str(),
    ];
    for case in bad_json_cases {
        assert!(Json::parse(case).is_err(), "expected JSON parse error for len={}", case.len());
    }

    // Malformed MCP JSON-RPC inputs must return structured JSON-RPC errors without panicking
    let mcp_cases = [
        "{invalid json",
        r#"{"jsonrpc":"2.0","id":1,"method":"unknown_method"}"#,
        r#"{"jsonrpc":"2.0","id":2,"method":"tools/call"}"#,
        r#"{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"kirch_compile","arguments":{"source":"broken dsl {"}}}"#,
        r#"{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"nope","arguments":{"source":"parts {}"}}}"#,
    ];
    for msg in mcp_cases {
        let resp = handle_jsonrpc_message(msg);
        assert!(resp.is_some(), "expected JSON-RPC response for {msg}");
    }

    // Verify export_all_manufacturing handles empty board cleanly without panicking
    let minimal = "parts { R1: res_0603 = 1k } nets { A { R1.1 } GND { R1.2 } }";
    let c = parse_kirch(minimal).unwrap();
    let sch = layout_schematic(&c);
    let mut b = auto_place_pcb(&c, 0);
    route_pcb(&c, &mut b, 2);
    let tmp = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("v21_minimal_export");
    let manifest = export_all_manufacturing(&c, &sch, &b, &tmp).unwrap();
    assert!(manifest.model_3d_glb.exists());
    let _ = fs::remove_dir_all(&tmp);
}
