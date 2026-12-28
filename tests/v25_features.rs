//! v2.5.0 integration tests:
//! 1. Smooth Voltage-Controlled Switch (`sw`) + 12V->5V Buck DC-DC converter analytical verification
//! 2. Native KiCad `.kicad_sch` roundtrip & external KiCad v8 import + CLI `kirch import-kicad-sch`
//! 3. Browser WASM in-memory public API (`compile_and_simulate_json`, `compile_and_render_svg`, `evaluate_dsl_json`)

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::process::Command;

use kirch::check::{
    Severity, audit_ac_stability, audit_pdn_impedance, autofix_high_current_net_widths,
    evaluate_hardware, refresh_derating_with_sim, run_drc, run_erc,
};
use kirch::dfm::{analyze_dfm, compute_stencil_audit, ipc7525_area_ratio};
use kirch::diff::{diff_circuits, format_diff_text};
use kirch::dsl::parse_kirch;
use kirch::export::{
    generate_spice_netlist, generate_touchstone_s2p, validate_excellon_syntax,
    validate_gerber_syntax, validate_ipc_d356_syntax, validate_sexpr_balanced,
};
use kirch::export_3d::{generate_pcb_glb_bytes, validate_glb_syntax};
use kirch::json::Json;
use kirch::kicad_sch::{import_kicad_sch_to_dsl, parse_kicad_sch};
use kirch::pcb::{CopperLayer, CopperPour, SilkLabel, TraceSegment, Via, auto_place_pcb};
use kirch::pcb_render::{
    count_floating_copper_islands, generate_copper_pours, place_silkscreen_labels,
};
use kirch::pipeline::{run_full_build, run_full_build_opts, sim_to_json};
use kirch::router::route_pcb;
use kirch::si::{
    copper_trace_resistance_ohm, ipc2221_ampacity_a, ipc2221_min_width_mm, ipc2221_temp_rise_c,
    ipc2221b_min_clearance_mm, microstrip_crosstalk_kb,
};
use kirch::spice::run_all_simulations;
use kirch::spice_ac::compute_bode_stability;
use kirch::wasm_api::{
    bom_dsl_json, compile_and_render_svg, compile_and_simulate_json, diff_dsl_json,
    evaluate_dsl_json, export_assembly_svg, export_board_dxf, export_ipc_d356, export_spice_cir,
    export_touchstone_s2p, import_kicad_sch_dsl, inspect_dsl_json,
};

#[test]
fn test_v25_buck_dcdc_converter_exact_voltage_and_inductor_ripple() {
    let src = fs::read_to_string("examples/05_buck_dcdc_converter.kirch")
        .expect("read examples/05_buck_dcdc_converter.kirch");
    let circuit = parse_kirch(&src).expect("parse buck converter");
    let sim = run_all_simulations(&circuit).expect("simulate buck converter");
    let tr = sim.transients.first().expect("transient result");

    let vout = tr.traces.get("VOUT").expect("VOUT trace");
    let il = tr.traces.get("I(L1)").expect("I(L1) trace");
    assert_eq!(tr.time_s.len(), vout.len());
    assert_eq!(tr.time_s.len(), il.len());

    // Measure steady-state window over the final 10 switching cycles (t >= 2.8 ms, T_sw = 20 us)
    let mut v_sum = 0.0;
    let mut i_sum = 0.0;
    let mut i_min = f64::INFINITY;
    let mut i_max = f64::NEG_INFINITY;
    let mut dt_total = 0.0;

    for k in 1..tr.time_s.len() {
        let t0 = tr.time_s[k - 1];
        let t1 = tr.time_s[k];
        if t1 < 2.8e-3 {
            continue;
        }
        let dt = t1 - t0;
        v_sum += 0.5 * (vout[k - 1] + vout[k]) * dt;
        i_sum += 0.5 * (il[k - 1] + il[k]) * dt;
        dt_total += dt;
        i_min = i_min.min(il[k]);
        i_max = i_max.max(il[k]);
    }
    assert!(dt_total > 1.5e-4, "expected steady-state window > 150us");

    let vout_ss = v_sum / dt_total;
    let il_avg_ss = i_sum / dt_total;
    let delta_il = i_max - i_min;

    // Buck converter analytical equations:
    // Vin = 12 V, D = 8.6us / 20us = 0.43, f_sw = 50 kHz, L = 220 uH, R_load = 10 Ohm
    let vin = 12.0_f64;
    let d = 8.6 / 20.0;
    let f_sw = 50_000.0_f64;
    let l_h = 220e-6_f64;
    let v_ideal = d * vin; // 5.16 V
    let v_err_ideal_pct = ((vout_ss - v_ideal) / v_ideal).abs() * 100.0;
    let v_err_5v_pct = ((vout_ss - 5.0) / 5.0).abs() * 100.0;
    assert!(
        v_err_ideal_pct < 5.0,
        "buck Vout_ss={vout_ss:.4}V vs D*Vin={v_ideal:.4}V (err={v_err_ideal_pct:.2}% >= 5%)"
    );
    assert!(
        v_err_5v_pct < 3.0,
        "buck Vout_ss={vout_ss:.4}V vs 5.0V target (err={v_err_5v_pct:.2}%)"
    );

    // Continuous conduction mode (CCM) inductor current average & ripple
    let i_expected = vout_ss / 10.0;
    let i_err_pct = ((il_avg_ss - i_expected) / i_expected).abs() * 100.0;
    assert!(
        i_err_pct < 3.0,
        "buck I_L_avg={il_avg_ss:.4}A vs Vout/R={i_expected:.4}A (err={i_err_pct:.2}%)"
    );
    assert!(i_min > 0.2, "buck should operate in CCM (i_min={i_min:.4}A)");

    let delta_il_theory = ((vin - vout_ss) * d) / (f_sw * l_h);
    let ripple_err_pct = ((delta_il - delta_il_theory) / delta_il_theory).abs() * 100.0;
    assert!(
        ripple_err_pct < 8.0,
        "buck delta_IL={delta_il:.4}A vs theory={delta_il_theory:.4}A (err={ripple_err_pct:.2}%)"
    );

    // Verify full end-to-end PCB build (100% routed, 0 DRC, 0 ERC)
    let tmp = std::env::temp_dir().join("kirch_v25_buck_build");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build(&src, &tmp, true).expect("full buck build");
    assert!((out.board.routing_completion_pct(&out.circuit) - 100.0).abs() < 1e-6);
    assert_eq!(out.eval.drc_errors(), 0);
    assert_eq!(out.eval.erc_errors(), 0);
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v25_kicad_sch_roundtrip_and_external_v8_import() {
    // 1. Roundtrip: kirch -> export .kicad_sch -> import_kicad_sch_to_dsl -> parse_kirch
    let src = fs::read_to_string("examples/01_usbc_ldo.kirch").expect("read 01_usbc_ldo");
    let orig = parse_kirch(&src).expect("parse original");
    let tmp = std::env::temp_dir().join("kirch_v25_kicad_sch_rt");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build(&src, &tmp, true).expect("build 01_usbc_ldo");

    let kicad_sch_txt = fs::read_to_string(&out.artifacts.export.kicad_sch)
        .expect("read exported .kicad_sch");
    let (imported, imported_dsl) =
        import_kicad_sch_to_dsl(&kicad_sch_txt).expect("import exported .kicad_sch");
    let reparsed = parse_kirch(&imported_dsl).expect("re-parse imported .kirch DSL");

    // Every original part designator must roundtrip identically
    let orig_parts: BTreeSet<String> = orig.parts.iter().map(|p| p.designator.clone()).collect();
    let rt_parts: BTreeSet<String> = reparsed.parts.iter().map(|p| p.designator.clone()).collect();
    assert_eq!(orig_parts, rt_parts, "roundtrip part designators mismatch");
    assert_eq!(imported.parts.len(), orig.parts.len());

    // Every original net's exact pin membership must roundtrip identically
    let net_pin_map = |c: &kirch::circuit::Circuit| -> BTreeMap<String, BTreeSet<(String, String)>> {
        let mut m = BTreeMap::new();
        for net in &c.nets {
            let mut s = BTreeSet::new();
            for pr in &net.pins {
                let p = &c.parts[pr.part_idx];
                let pin_num = p.spec.pins[pr.pin_idx].number.clone();
                s.insert((p.designator.clone(), pin_num));
            }
            m.insert(net.name.to_ascii_uppercase(), s);
        }
        m
    };
    let orig_nets = net_pin_map(&orig);
    let rt_nets = net_pin_map(&reparsed);
    assert_eq!(orig_nets, rt_nets, "roundtrip net connectivity mismatch");

    // 2. External KiCad v8 schematic fixture with standard Device:R, Device:C, power:GND, global_label & CLI
    let ext_sch = r##"(kicad_sch
  (version 20231120)
  (generator "eeschema")
  (title_block (title "KiCad v8 RC Filter"))
  (lib_symbols
    (symbol "Device:R" (in_bom yes) (on_board yes)
      (symbol "R_1_1"
        (pin passive line (at 0 3.81 270) (length 1.27) (name "~") (number "1"))
        (pin passive line (at 0 -3.81 90) (length 1.27) (name "~") (number "2"))
      )
    )
    (symbol "Device:C" (in_bom yes) (on_board yes)
      (symbol "C_1_1"
        (pin passive line (at 0 3.81 270) (length 1.27) (name "~") (number "1"))
        (pin passive line (at 0 -3.81 90) (length 1.27) (name "~") (number "2"))
      )
    )
    (symbol "power:GND" (power) (in_bom yes) (on_board yes)
      (symbol "GND_0_1"
        (pin power_in line (at 0 0 90) (length 0) (name "GND") (number "1"))
      )
    )
  )
  (symbol (lib_id "Device:R") (at 100 50 90) (unit 1)
    (property "Reference" "R1" (at 100 45 0))
    (property "Value" "10k" (at 100 55 0))
    (property "Footprint" "Resistor_SMD:R_0603_1608Metric" (at 100 50 0))
  )
  (symbol (lib_id "Device:C") (at 120 60 0) (unit 1)
    (property "Reference" "C1" (at 123 58 0))
    (property "Value" "100nF" (at 123 62 0))
    (property "Footprint" "Capacitor_SMD:C_0603_1608Metric" (at 120 60 0))
  )
  (symbol (lib_id "power:GND") (at 120 70 0) (unit 1)
    (property "Reference" "#PWR01" (at 120 73 0))
    (property "Value" "GND" (at 120 75 0))
  )
  (wire (pts (xy 80 50) (xy 96.19 50)))
  (wire (pts (xy 103.81 50) (xy 120 50)))
  (wire (pts (xy 120 50) (xy 120 56.19)))
  (wire (pts (xy 120 63.81) (xy 120 70)))
  (global_label "VIN" (shape input) (at 80 50 0))
  (label "VOUT" (at 115 50 0))
)"##;

    let ext_path = tmp.join("rc_v8.kicad_sch");
    let out_kirch = tmp.join("rc_v8.kirch");
    fs::write(&ext_path, ext_sch).expect("write fixture");

    let exe = env!("CARGO_BIN_EXE_kirch");
    let output = Command::new(exe)
        .args([
            "import-kicad-sch",
            ext_path.to_str().expect("utf8 path"),
            "-o",
            out_kirch.to_str().expect("utf8 out path"),
            "--json",
        ])
        .output()
        .expect("run kirch import-kicad-sch");
    assert!(
        output.status.success(),
        "kirch import-kicad-sch failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8_lossy(&output.stdout);
    let parsed_json = Json::parse(&stdout).expect("valid JSON output");
    assert_eq!(parsed_json.get("part_count").and_then(Json::as_f64), Some(2.0));
    assert_eq!(parsed_json.get("net_count").and_then(Json::as_f64), Some(3.0));

    let ext_dsl = fs::read_to_string(&out_kirch).expect("read generated .kirch");
    let ext_circuit = parse_kirch(&ext_dsl).expect("generated .kirch compiles cleanly");
    assert_eq!(ext_circuit.parts.len(), 2);
    assert_eq!(ext_circuit.nets.len(), 3);
    assert!(ext_circuit.nets.iter().any(|n| n.name == "VIN"));
    assert!(ext_circuit.nets.iter().any(|n| n.name == "VOUT" && n.pins.len() == 2));
    assert!(ext_circuit.nets.iter().any(|n| n.name == "GND" && n.is_ground));

    let parsed_struct = parse_kicad_sch(ext_sch).expect("direct parse_kicad_sch");
    assert_eq!(parsed_struct.title, "KiCad v8 RC Filter");

    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v25_browser_wasm_public_api_in_memory() {
    let dsl = r#"
        board "WASM In-Memory RC" {
            size: 36mm x 26mm
            layers: 2
        }
        parts {
            R1: res_0603 = 1k
            C1: cap_0603 = 100nF
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, C1.1 }
            GND  { C1.2 } @pour
        }
        sim {
            supply VIN = ac(mag=1, dc=3.3V)
            op
            ac 10Hz..100kHz pts 60 input(V_VIN) output(VOUT)
        }
    "#;

    // 1. compile_and_simulate_json
    let sim_str = compile_and_simulate_json(dsl).expect("compile_and_simulate_json");
    let sim_j = Json::parse(&sim_str).expect("valid sim JSON");
    assert_eq!(sim_j.get("board").and_then(Json::as_str), Some("WASM In-Memory RC"));
    let vout_op = sim_j
        .get("simulation")
        .and_then(|s| s.get("op"))
        .and_then(|o| o.get("node_voltages_v"))
        .and_then(|n| n.get("VOUT"))
        .and_then(Json::as_f64)
        .expect("VOUT OP");
    assert!((vout_op - 3.3).abs() < 1e-3, "expected VOUT=3.3V, got {vout_op}");

    // 2. compile_and_render_svg
    let svg = compile_and_render_svg(dsl).expect("compile_and_render_svg");
    assert!(svg.starts_with("<?xml"));
    assert!(svg.contains("<svg") && svg.contains("</svg>"));
    assert!(svg.contains("R1") && svg.contains("100nF"));

    // 3. evaluate_dsl_json (full in-memory place + route + pour + ERC/DRC/SI)
    let eval_str = evaluate_dsl_json(dsl, true).expect("evaluate_dsl_json");
    let eval_j = Json::parse(&eval_str).expect("valid eval JSON");
    assert_eq!(eval_j.get("passed").and_then(Json::as_bool), Some(true));
    assert_eq!(eval_j.get("drc_errors").and_then(Json::as_f64), Some(0.0));
    assert_eq!(eval_j.get("erc_errors").and_then(Json::as_f64), Some(0.0));
    let comp = eval_j
        .get("routing")
        .and_then(|r| r.get("completion_pct"))
        .and_then(Json::as_f64)
        .unwrap_or(0.0);
    assert!((comp - 100.0).abs() < 1e-6, "expected 100% routing, got {comp}");

    // 4. import_kicad_sch_dsl in-memory error handling (never panics on malformed input)
    assert!(import_kicad_sch_dsl("(not_a_sch)").is_err());
    assert!(compile_and_simulate_json("broken dsl {{{").is_err());
}

#[test]
fn test_v251_parameterized_subckt_multistage_ac_and_errors() {
    let dsl = r#"
        board "Parameterized Subckt Dual LPF" {
            size: 46mm x 30mm
            layers: 2
        }
        subckt rc_lpf(IN, OUT, GND; r=10k, c=10nF, esr=0.01) {
            parts {
                R1: res_0603 = $r
                C1: cap_0603 = $c (esr=$esr)
            }
            nets {
                IN  { R1.1 }
                OUT { R1.2, C1.1 }
                GND { C1.2 }
            }
        }
        parts {
            use S1: rc_lpf(IN=VIN, OUT=VOUT1, GND=GND)
            use S2: rc_lpf(IN=VIN, OUT=VOUT2, GND=GND, r=4.7k, c=4.7nF, esr=0.02)
        }
        nets {
            GND {} @pour
        }
        sim {
            supply VIN = ac(1V)
            ac 10Hz..1MHz pts 160 input(V_VIN) output(VOUT1)
            ac 10Hz..1MHz pts 160 input(V_VIN) output(VOUT2)
        }
    "#;
    let c = parse_kirch(dsl).expect("parse parameterized subckt");
    assert_eq!(c.parts.len(), 4);
    let s1_r1 = c.parts.iter().find(|p| p.designator == "S1_R1").expect("S1_R1");
    let s2_r1 = c.parts.iter().find(|p| p.designator == "S2_R1").expect("S2_R1");
    let s2_c1 = c.parts.iter().find(|p| p.designator == "S2_C1").expect("S2_C1");
    assert!((s1_r1.numeric_value.expect("S1_R1 val") - 10_000.0).abs() < 1e-6);
    assert!((s2_r1.numeric_value.expect("S2_R1 val") - 4_700.0).abs() < 1e-6);
    assert!((s2_c1.numeric_value.expect("S2_C1 val") - 4.7e-9).abs() < 1e-15);
    assert!((s2_c1.param("esr").expect("S2_C1 esr") - 0.02).abs() < 1e-9);

    let sim = run_all_simulations(&c).expect("simulate parameterized subckts");
    assert_eq!(sim.ac.len(), 2);
    let fc1_exact = 1.0 / (2.0 * std::f64::consts::PI * 10_000.0 * 10e-9); // 1591.55 Hz
    let fc2_exact = 1.0 / (2.0 * std::f64::consts::PI * 4_700.0 * 4.7e-9); // 7204.93 Hz
    let fc1_sim = sim.ac[0].cutoff_3db_hz.expect("fc1");
    let fc2_sim = sim.ac[1].cutoff_3db_hz.expect("fc2");
    let err1 = ((fc1_sim - fc1_exact) / fc1_exact).abs();
    let err2 = ((fc2_sim - fc2_exact) / fc2_exact).abs();
    assert!(err1 < 0.005, "S1 fc mismatch: sim={fc1_sim:.2}Hz vs exact={fc1_exact:.2}Hz");
    assert!(err2 < 0.005, "S2 fc mismatch: sim={fc2_sim:.2}Hz vs exact={fc2_exact:.2}Hz");

    // Undefined $param inside subckt produces clean error
    let bad_undef = r#"
        subckt bad(IN, OUT; r=10k) {
            parts { R1: res_0603 = $missing }
            nets { IN { R1.1 }; OUT { R1.2 } }
        }
        parts { use S1: bad(IN=A, OUT=B) }
    "#;
    let err_undef = parse_kirch(bad_undef).expect_err("undefined $missing must fail");
    assert!(err_undef.contains("undefined parameter '$missing'"), "got: {err_undef}");

    // Unknown override name in `use` produces clean error
    let bad_override = r#"
        subckt ok_rc(IN, OUT; r=10k) {
            parts { R1: res_0603 = $r }
            nets { IN { R1.1 }; OUT { R1.2 } }
        }
        parts { use S1: ok_rc(IN=A, OUT=B, bogus=5k) }
    "#;
    let err_ov = parse_kirch(bad_override).expect_err("unknown override must fail");
    assert!(err_ov.contains("unknown port or parameter 'bogus'"), "got: {err_ov}");

    // Top-level `$param` outside subckt produces clean error
    let bad_top = r#"
        parts { R1: res_0603 = $r }
        nets { A { R1.1 }; B { R1.2 } }
    "#;
    assert!(parse_kirch(bad_top).is_err());
}

#[test]
fn test_v251_erc_006_shorted_supplies_and_erc_007_missing_decoupling() {
    // 1. ERC-006: Two independent voltage sources shorted across the same net pair (VCC, GND)
    let shorted_vsrc = r#"
        parts { R1: res_0603 = 1k }
        nets {
            VCC { R1.1 }
            GND { R1.2 }
        }
        sim {
            vsource V1(VCC, GND) = dc(5V)
            vsource V2(VCC, GND) = dc(3.3V)
        }
    "#;
    let c1 = parse_kirch(shorted_vsrc).expect("parse shorted vsrc");
    let erc1 = run_erc(&c1);
    assert!(
        erc1.iter().any(|d| d.code == "ERC-006" && d.severity == Severity::Error),
        "expected ERC-006 error for shorted independent voltage sources, got: {erc1:?}"
    );

    // 2. ERC-006: Two LDO PowerOut pins shorted on the same net
    let shorted_rails = r#"
        parts {
            U1: ldo_sot223 = AMS1117-3.3
            U2: ldo_sot223 = AMS1117-5.0
            C1: cap_0805 = 10uF
            R1: res_0603 = 1k
        }
        nets {
            VIN  { U1.IN, U2.IN, C1.1 }
            VOUT { U1.OUT, U2.OUT, R1.1 }
            GND  { U1.GND, U2.GND, C1.2, R1.2 }
        }
        sim { supply VIN = dc(6V) }
    "#;
    let c2 = parse_kirch(shorted_rails).expect("parse shorted rails");
    let erc2 = run_erc(&c2);
    assert!(
        erc2.iter().any(|d| d.code == "ERC-006" && d.severity == Severity::Error),
        "expected ERC-006 error for conflicting PowerOut pins, got: {erc2:?}"
    );

    // 3. ERC-007 (Warning): Missing decoupling capacitor on active IC power pin
    let no_decap = r#"
        parts {
            U1: ldo_sot223 = AMS1117-3.3
            U2: i2c_sensor_lga8 = BME280
            R1: res_0603 = 10k
        }
        nets {
            VIN  { U1.IN }
            V3V3 { U1.OUT, U2.VDD, R1.1 }
            SDA  { U2.SDA, R1.2 }
            GND  { U1.GND, U2.GND }
        }
        sim { supply VIN = dc(5V) }
    "#;
    let c3 = parse_kirch(no_decap).expect("parse no_decap");
    let erc3 = run_erc(&c3);
    assert!(
        erc3.iter().any(|d| d.code == "ERC-007" && d.severity == Severity::Warning && d.message.contains("U2")),
        "expected ERC-007 warning on U2.VDD, got: {erc3:?}"
    );

    // Adding bypass capacitors on VIN and V3V3 clears ERC-007
    let with_decap = r#"
        parts {
            U1: ldo_sot223 = AMS1117-3.3
            U2: i2c_sensor_lga8 = BME280
            C1: cap_0603 = 100nF
            C2: cap_0603 = 100nF
            R1: res_0603 = 10k
        }
        nets {
            VIN  { U1.IN, C1.1 }
            V3V3 { U1.OUT, U2.VDD, C2.1, R1.1 }
            SDA  { U2.SDA, R1.2 }
            GND  { U1.GND, U2.GND, C1.2, C2.2 }
        }
        sim { supply VIN = dc(5V) }
    "#;
    let c4 = parse_kirch(with_decap).expect("parse with_decap");
    let erc4 = run_erc(&c4);
    assert!(
        !erc4.iter().any(|d| d.code == "ERC-007"),
        "expected no ERC-007 after adding decoupling caps, got: {erc4:?}"
    );

    // 4. All 5 built-in showcase boards must still have 0 ERC errors
    for path in [
        "examples/01_usbc_ldo.kirch",
        "examples/02_sallen_key_lpf.kirch",
        "examples/03_rp2040_i2c_devboard.kirch",
        "examples/04_esp32_4layer_iot.kirch",
        "examples/05_buck_dcdc_converter.kirch",
    ] {
        let src = fs::read_to_string(path).expect("read example");
        let c = parse_kirch(&src).expect("parse example");
        let erc = run_erc(&c);
        let err_cnt = erc.iter().filter(|d| d.severity == Severity::Error).count();
        assert_eq!(err_cnt, 0, "{path} had ERC errors: {erc:?}");
    }
}

#[test]
fn test_v252_ipc2221_ampacity_analytical_audit_and_autofix() {
    // 1. Analytical IPC-2221 verification: 1 oz outer layer carrying 2.0 A at ΔT = 10°C -> ~0.77 mm (< 5% error)
    let w_10c = ipc2221_min_width_mm(2.0, 1.0, 10.0, false);
    let err_pct = ((w_10c - 0.77) / 0.77).abs() * 100.0;
    assert!(
        err_pct < 5.0,
        "IPC-2221 1oz outer 2A @ 10C width={w_10c:.4}mm vs ~0.77mm (err={err_pct:.2}%)"
    );

    // Self-consistency of inverse formulas
    let dt_back = ipc2221_temp_rise_c(2.0, w_10c, 1.0, false);
    assert!((dt_back - 10.0).abs() < 1e-6, "expected 10.0C, got {dt_back}");
    let amp_back = ipc2221_ampacity_a(w_10c, 1.0, 10.0, false);
    assert!((amp_back - 2.0).abs() < 1e-6, "expected 2.0A, got {amp_back}");

    // Inner layer k = 0.024 = 0.5 * k_outer => required area ratio = 2^(1/0.725) ≈ 2.601
    let w_inner = ipc2221_min_width_mm(2.0, 1.0, 10.0, true);
    let ratio = w_inner / w_10c;
    assert!((ratio - 2.0_f64.powf(1.0 / 0.725)).abs() < 1e-4);

    // 2. End-to-end audit + autofix on a 2.0 A high-current board (12V across 6 Ohm)
    let dsl = r#"
        board "High Current 2A Load" {
            size: 46mm x 30mm
            layers: 2
            copper_oz: 1oz
            rules { trace: 0.25mm; power_trace: 0.25mm; clearance: 0.20mm }
        }
        parts {
            J1: header_1x2 = PWR_IN @ (6mm, 15mm, 0)
            R1: res_1206   = 6
            J2: header_1x2 = LOAD   @ (40mm, 15mm, 0)
        }
        nets {
            V12 { J1.1, R1.1, J2.1 }
            GND { J1.2, R1.2, J2.2 } @pour
        }
        sim {
            supply V12 = dc(12V)
            op
        }
    "#;

    // Without autofix: 0.25 mm trace carrying 2 A exceeds ΔT > 20°C -> triggers THERM-002
    let c_thin = parse_kirch(dsl).expect("parse 2A board");
    let mut b_thin = auto_place_pcb(&c_thin, 0);
    route_pcb(&c_thin, &mut b_thin, 8);
    generate_copper_pours(&c_thin, &mut b_thin);
    place_silkscreen_labels(&c_thin, &mut b_thin);
    let ev_thin = evaluate_hardware(&c_thin, &mut b_thin, false);
    assert!(
        ev_thin.thermal.iter().any(|d| d.code == "THERM-002"),
        "expected THERM-002 on undersized 0.25mm 2A trace, got thermal={:?} si={:?}",
        ev_thin.thermal,
        ev_thin.si_diags
    );
    let amp_rep = ev_thin.si.ampacity.iter().find(|a| a.net_name == "V12").expect("V12 ampacity");
    assert!((amp_rep.current_a - 2.0).abs() < 0.05);
    assert!(amp_rep.delta_t_c > 20.0);

    // With autofix: net class automatically widened to >= 0.80 mm so ΔT <= 10°C and THERM-002/SI-003 vanish
    let mut c_fix = parse_kirch(dsl).expect("parse 2A board");
    let notes = autofix_high_current_net_widths(&mut c_fix);
    assert!(!notes.is_empty(), "expected IPC-2221 autofix widening note");
    let mut b_fix = auto_place_pcb(&c_fix, 0);
    route_pcb(&c_fix, &mut b_fix, 8);
    generate_copper_pours(&c_fix, &mut b_fix);
    place_silkscreen_labels(&c_fix, &mut b_fix);
    let ev_fix = evaluate_hardware(&c_fix, &mut b_fix, true);
    let amp_fix = ev_fix.si.ampacity.iter().find(|a| a.net_name == "V12").expect("V12 fixed ampacity");
    assert!(amp_fix.trace_width_mm >= 0.78, "widened width={}", amp_fix.trace_width_mm);
    assert!(amp_fix.delta_t_c <= 10.0, "expected ΔT <= 10°C after autofix, got {:.2}°C", amp_fix.delta_t_c);
    assert!(!ev_fix.thermal.iter().any(|d| d.code == "THERM-002"));
    assert!(!ev_fix.si_diags.iter().any(|d| d.code == "SI-003"));
}

#[test]
fn test_v252_spice_param_sweep_rc_filter_cutoff_and_json() {
    let dsl = r#"
        board "Param Sweep RC Filter" {
            size: 40mm x 26mm
            layers: 2
        }
        parts {
            R1: res_0603 = 1k
            C1: cap_0603 = 100nF
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, C1.1 }
            GND  { C1.2 } @pour
        }
        sim {
            supply VIN = ac(mag=1, dc=1V)
            op
            ac 10Hz..1MHz pts 160 input(V_VIN) output(VOUT)
            sweep R1 1k..10k pts 5 probe(VOUT)
        }
    "#;

    let c = parse_kirch(dsl).expect("parse param sweep");
    let sim = run_all_simulations(&c).expect("run param sweep");
    assert_eq!(sim.param_sweeps.len(), 1);
    let ps = &sim.param_sweeps[0];
    assert_eq!(ps.target, "R1");
    assert_eq!(ps.points.len(), 5);

    let mut prev_fc = f64::INFINITY;
    for pt in &ps.points {
        let fc_sim = pt.ac_cutoff_hz.expect("cutoff_3db_hz at sweep point");
        let fc_exact = 1.0 / (2.0 * std::f64::consts::PI * pt.param_value * 100e-9);
        let rel_err = ((fc_sim - fc_exact) / fc_exact).abs();
        assert!(
            rel_err < 0.01,
            "R1={:.0}Ω: sim fc={fc_sim:.2}Hz vs exact={fc_exact:.2}Hz (err={:.2}%)",
            pt.param_value,
            rel_err * 100.0
        );
        assert!(fc_sim < prev_fc, "fc must decrease monotonically with increasing R1");
        prev_fc = fc_sim;
    }

    // Verify JSON & WASM API serialization include structured param_sweeps
    let sim_j = sim_to_json(&sim);
    let ps_len = match sim_j.get("param_sweeps") {
        Some(Json::Array(arr)) => arr.len(),
        other => panic!("expected param_sweeps array, got {other:?}"),
    };
    assert_eq!(ps_len, 1);
    let wasm_str = compile_and_simulate_json(dsl).expect("wasm compile_and_simulate_json");
    let wasm_j = Json::parse(&wasm_str).expect("valid JSON");
    let wasm_ps_len = match wasm_j.get("simulation").and_then(|s| s.get("param_sweeps")) {
        Some(Json::Array(arr)) => arr.len(),
        other => panic!("expected wasm param_sweeps array, got {other:?}"),
    };
    assert_eq!(wasm_ps_len, 1);
}

#[test]
fn test_v253_spice3_cir_netlist_export_across_topologies() {
    // 1. Buck DC-DC converter -> verify S switch, SW .model, Schottky D .model, L, ESR+C, PULSE, .op, .tran, .end
    let buck_src = fs::read_to_string("examples/05_buck_dcdc_converter.kirch").expect("read buck");
    let buck_cir = export_spice_cir(&buck_src).expect("export buck .cir");
    assert!(buck_cir.starts_with("* 12V-to-5V Buck DC-DC"));
    assert!(buck_cir.contains("S1 VIN SW PWM 0 SWMOD_S1"), "missing switch card:\n{buck_cir}");
    assert!(buck_cir.contains(".model SWMOD_S1 SW(RON=0.08"), "missing SW .model:\n{buck_cir}");
    assert!(buck_cir.contains("D1 0 SW DSCH_D1"), "missing Schottky diode card:\n{buck_cir}");
    assert!(buck_cir.contains(".model DSCH_D1 D("), "missing Schottky .model:\n{buck_cir}");
    assert!(buck_cir.contains("L1 SW VOUT 2.200000e-4"), "missing L1 card:\n{buck_cir}");
    assert!(buck_cir.contains("RC2_ESR VOUT __esr_C2 0.05"), "missing ESR card:\n{buck_cir}");
    assert!(buck_cir.contains("PULSE("), "missing PULSE card:\n{buck_cir}");
    assert!(buck_cir.contains(".op\n") && buck_cir.contains(".tran ") && buck_cir.trim_end().ends_with(".end"));

    // 2. Coupled-inductor transformer + BJT + MOSFET + Zener + PWL + AC + Noise + Temp
    let mixed = r#"
        board "SPICE3 Full Coverage" { size: 50mm x 35mm }
        parts {
            L1: ind_0805 = 1mH
            L2: ind_0805 = 4mH
            R1: res_0603 = 1k
            D1: zener_sod123 = 5.1V (vz=5.1)
            Q1: npn_sot23 = 2N3904 (beta=120)
            M1: nmos_sot23 = 2N7002 (vth=1.8, kp=0.1)
        }
        nets {
            VIN  { L1.1 }
            SEC  { L2.1, R1.1, D1.K, Q1.C, M1.D }
            CTRL { Q1.B, M1.G }
            GND  { L1.2, L2.2, R1.2, D1.A, Q1.E, M1.S } @pour
        }
        sim {
            couple K1 L1 L2 k=0.98
            vsource V1(VIN, GND) = pwl((0s, 0V), (1ms, 5V))
            vsource V2(CTRL, GND) = ac(mag=1, dc=2V)
            ac 10Hz..100kHz pts 80 input(V2) output(SEC)
            noise 10Hz..10kHz pts 60 output(SEC)
            temp -40C..85C step 25C probe(SEC)
        }
    "#;
    let c_mix = parse_kirch(mixed).expect("parse mixed");
    let cir = generate_spice_netlist(&c_mix);
    assert!(cir.contains("K1 L1 L2 0.98"), "missing K coupling:\n{cir}");
    assert!(cir.contains(".model DZNR_D1 D(") && cir.contains("BV=5.1"), "missing Zener model:\n{cir}");
    assert!(cir.contains(".model QMOD_Q1 NPN(") && cir.contains("BF=120"), "missing NPN model:\n{cir}");
    assert!(cir.contains(".model MMOD_M1 NMOS(") && cir.contains("VTO=1.8"), "missing NMOS model:\n{cir}");
    assert!(cir.contains("PWL(0 0 0.001 5)"), "missing PWL card:\n{cir}");
    assert!(cir.contains(".ac dec ") && cir.contains(".noise V(SEC) ") && cir.contains(".dc temp -40 85 25"));
    assert!(cir.trim_end().ends_with(".end"));

    // 3. Full manufacturing export writes `{slug}.cir` on disk
    let ldo_src = fs::read_to_string("examples/01_usbc_ldo.kirch").expect("read ldo");
    let tmp = std::env::temp_dir().join("kirch_v253_cir_export");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build(&ldo_src, &tmp, true).expect("build ldo");
    assert!(out.artifacts.export.spice_cir.exists(), ".cir file must be written");
    let disk_cir = fs::read_to_string(&out.artifacts.export.spice_cir).expect("read .cir");
    assert!(disk_cir.contains("D1 VBUS_F VIN DSCH_D1") && disk_cir.trim_end().ends_with(".end"));
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v253_semantic_hardware_diff_cli_and_wasm() {
    let rev1 = r#"
        board "Filter Rev1" {
            size: 40mm x 26mm
            layers: 2
            mask: green
        }
        parts {
            R1: res_0603 = 1k
            C1: cap_0603 = 100nF
            R_OLD: res_0603 = 10k
        }
        nets {
            VIN     { R1.1 }
            VOUT    { R1.2, C1.1 }
            OLD_NET { R_OLD.1 }
            GND     { C1.2, R_OLD.2 } @pour
        }
        sim {
            supply VIN = ac(mag=1, dc=5V)
            op
            ac 10Hz..1MHz pts 160 input(V_VIN) output(VOUT)
        }
    "#;

    let rev2 = r#"
        board "Filter Rev2" {
            size: 40mm x 26mm
            layers: 4
            mask: black
        }
        parts {
            R1: res_0603 = 2k
            C1: cap_0603 = 100nF
            R2: res_0603 = 6k
        }
        nets {
            VIN     { R1.1 }
            VOUT    { R1.2, C1.1, R2.1 }
            GND     { C1.2, R2.2 } @pour
        }
        sim {
            supply VIN = ac(mag=1, dc=5V)
            op
            ac 10Hz..1MHz pts 160 input(V_VIN) output(VOUT)
        }
    "#;

    let c1 = parse_kirch(rev1).expect("parse rev1");
    let c2 = parse_kirch(rev2).expect("parse rev2");

    // Identical revision has no changes
    let same = diff_circuits(&c1, &c1);
    assert!(!same.has_changes(), "identical circuits must report no changes");

    // Semantic diff across board, parts, nets, and SPICE electrical behavior
    let d = diff_circuits(&c1, &c2);
    assert!(d.has_changes());
    assert!(d.board_changes.iter().any(|b| b.field == "layers" && b.old_val == "2L" && b.new_val == "4L"));
    assert!(d.board_changes.iter().any(|b| b.field == "mask" && b.old_val == "green" && b.new_val == "black"));
    assert!(d.parts_added.iter().any(|s| s.starts_with("R2 ")));
    assert!(d.parts_removed.iter().any(|s| s.starts_with("R_OLD ")));
    assert!(d.parts_changed.iter().any(|p| p.designator == "R1" && p.old_value == "1k" && p.new_value == "2k"));
    assert!(d.nets_removed.iter().any(|n| n == "OLD_NET"));
    assert!(d.nets_changed.iter().any(|n| n.name == "VOUT" && n.pins_added.iter().any(|p| p == "R2.1")));

    let sd = d.sim_delta.as_ref().expect("sim_delta present");
    // VOUT shifts from 5.0V (unloaded) to 3.75V (2k/6k divider) => delta ≈ -1.25V
    let (_, vo, vn, dv) = sd.node_deltas_v.iter().find(|x| x.0 == "VOUT").expect("VOUT delta");
    assert!((*vo - 5.0).abs() < 0.01 && (*vn - 3.75).abs() < 0.01 && (*dv + 1.25).abs() < 0.01);
    assert!(sd.power_delta_mw > 2.0, "expected higher DC power with 6k load, got {}", sd.power_delta_mw);
    // AC -3dB cutoff shifts from 1/(2pi*1k*100n)=1591.5Hz -> 1/(2pi*(2k||6k)*100n)=1061.0Hz (delta ≈ -530.5Hz)
    let (_, fo, fn_, df) = sd
        .ac_cutoff_deltas_hz
        .iter()
        .find(|x| x.0 == "VOUT")
        .expect("VOUT AC cutoff delta");
    assert!((*fo - 1591.5).abs() < 20.0 && (*fn_ - 1061.0).abs() < 20.0 && *df < -450.0);
    let txt = format_diff_text(&d);
    assert!(txt.contains("Filter Rev1") && txt.contains("R1: 1k") && txt.contains("VOUT"));

    let wasm_diff = diff_dsl_json(rev1, rev2).expect("wasm diff_dsl_json");
    let wj = Json::parse(&wasm_diff).expect("valid wasm diff JSON");
    assert_eq!(wj.get("has_changes").and_then(Json::as_bool), Some(true));

    // CLI `kirch diff <old> <new> --json`
    let tmp = std::env::temp_dir().join("kirch_v253_diff_cli");
    let _ = fs::remove_dir_all(&tmp);
    fs::create_dir_all(&tmp).expect("mkdir");
    let p1 = tmp.join("rev1.kirch");
    let p2 = tmp.join("rev2.kirch");
    fs::write(&p1, rev1).expect("write rev1");
    fs::write(&p2, rev2).expect("write rev2");

    let exe = env!("CARGO_BIN_EXE_kirch");
    let cli_out = Command::new(exe)
        .args(["diff", p1.to_str().expect("p1"), p2.to_str().expect("p2"), "--json"])
        .output()
        .expect("run kirch diff");
    assert!(cli_out.status.success(), "kirch diff failed: {}", String::from_utf8_lossy(&cli_out.stderr));
    let cli_j = Json::parse(&String::from_utf8_lossy(&cli_out.stdout)).expect("valid CLI diff JSON");
    assert_eq!(cli_j.get("has_changes").and_then(Json::as_bool), Some(true));
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v254_sparam_matched_thru_and_butterworth_lc_passivity_and_s2p() {
    // 1. Matched 50 Ohm through-line: |S11| < 1e-6, |S21| = 1.0000
    let thru_dsl = r#"
        board "50 Ohm Thru" { size: 30mm x 20mm }
        parts {
            R1: res_0603 = 1e-6
        }
        nets {
            P1  { R1.1 }
            P2  { R1.2 }
            GND {}
        }
        sim {
            sparam 1kHz..100MHz pts 40 z0=50ohm port1(P1) port2(P2)
        }
    "#;
    let c_thru = parse_kirch(thru_dsl).expect("parse thru");
    let sim_thru = run_all_simulations(&c_thru).expect("sim thru");
    assert_eq!(sim_thru.sparams.len(), 1);
    let sp_t = &sim_thru.sparams[0];
    assert_eq!(sp_t.points.len(), 40);
    for pt in &sp_t.points {
        let m11 = pt.s11.0.hypot(pt.s11.1);
        let m21 = pt.s21.0.hypot(pt.s21.1);
        let m12 = pt.s12.0.hypot(pt.s12.1);
        let m22 = pt.s22.0.hypot(pt.s22.1);
        assert!(m11 < 1e-6, "thru |S11|={m11:e}");
        assert!(m22 < 1e-6, "thru |S22|={m22:e}");
        assert!((m21 - 1.0).abs() < 1e-6, "thru |S21|={m21}");
        assert!((m12 - 1.0).abs() < 1e-6, "thru |S12|={m12}");
        assert!((pt.vswr - 1.0).abs() < 1e-5);
    }

    // 2. Lossless 2nd-order 10 MHz Butterworth LC low-pass filter (Z0 = 50 Ohm):
    // L = sqrt(2)*50 / (2*pi*10e6) = 1.125395395 uH, C = sqrt(2) / (2*pi*10e6*50) = 450.158158 pF
    let lc_dsl = r#"
        board "10MHz Butterworth LC LPF" { size: 40mm x 26mm }
        parts {
            L1: ind_0805 = 1.125395uH
            C1: cap_0603 = 450.158pF
        }
        nets {
            VIN  { L1.1 }
            VOUT { L1.2, C1.1 }
            GND  { C1.2 } @pour
        }
        sim {
            sparam 100kHz..100MHz pts 120 z0=50ohm port1(VIN) port2(VOUT)
        }
    "#;
    let c_lc = parse_kirch(lc_dsl).expect("parse LC");
    let sim_lc = run_all_simulations(&c_lc).expect("sim LC");
    let sp_lc = &sim_lc.sparams[0];
    assert_eq!(sp_lc.points.len(), 120);

    for pt in &sp_lc.points {
        let p11 = pt.s11.0 * pt.s11.0 + pt.s11.1 * pt.s11.1;
        let p21 = pt.s21.0 * pt.s21.0 + pt.s21.1 * pt.s21.1;
        let p_sum = p11 + p21;
        assert!(
            (p_sum - 1.0).abs() < 1e-4,
            "passivity violation at f={:.2e}Hz: |S11|^2+|S21|^2 = {p_sum:.8}",
            pt.freq_hz
        );
        // Reciprocity: S21 == S12
        let rec_err = (pt.s21.0 - pt.s12.0).hypot(pt.s21.1 - pt.s12.1);
        assert!(rec_err < 1e-6, "reciprocity violation {rec_err:e}");
    }

    // Exact -3.01 dB cutoff at 10.0 MHz (< 0.5% error)
    let fc = sp_lc.cutoff_3db_hz.expect("LC -3dB cutoff");
    let fc_err_pct = ((fc - 10.0e6) / 10.0e6).abs() * 100.0;
    assert!(fc_err_pct < 0.5, "Butterworth LC fc={fc:.1}Hz vs 10MHz (err={fc_err_pct:.3}%)");

    // Touchstone 1.1 .s2p syntax & WASM export
    let s2p = generate_touchstone_s2p(&c_lc.board.name, sp_lc);
    assert!(s2p.contains("# HZ S RI R 50"), "missing Touchstone header:\n{s2p}");
    let data_lines: Vec<&str> = s2p
        .lines()
        .filter(|l| !l.trim().is_empty() && !l.starts_with('!') && !l.starts_with('#'))
        .collect();
    assert_eq!(data_lines.len(), 120);
    assert_eq!(data_lines[0].split_whitespace().count(), 9);
    let wasm_s2p = export_touchstone_s2p(lc_dsl).expect("wasm export_touchstone_s2p");
    assert_eq!(wasm_s2p, s2p);

    // Build writes sparams.s2p to disk
    let tmp = std::env::temp_dir().join("kirch_v254_s2p_build");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build(lc_dsl, &tmp, true).expect("build LC board");
    assert_eq!(out.artifacts.s2p_files.len(), 1);
    assert!(out.artifacts.s2p_files[0].exists());
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v254_drc_safe_gnd_via_stitching_and_manufacturing() {
    let base_src = fs::read_to_string("examples/04_esp32_4layer_iot.kirch").expect("read esp32");
    let c_base = parse_kirch(&base_src).expect("parse base");
    let mut b_base = auto_place_pcb(&c_base, 0);
    route_pcb(&c_base, &mut b_base, 8);
    let base_vias = b_base.vias.len();

    // Enable automatic GND via stitching at 5.0mm pitch on 4-layer ESP32 board (with RF_ANTENNA keepout)
    let stitched_src = base_src.replacen("layers: 4", "layers: 4\n  stitch_gnd: 5.0mm", 1);
    let tmp = std::env::temp_dir().join("kirch_v254_gnd_stitch");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build(&stitched_src, &tmp, true).expect("build stitched esp32");

    assert!(
        out.board.vias.len() >= base_vias + 20,
        "expected >= 20 added GND stitching vias (base={base_vias}, stitched={})",
        out.board.vias.len()
    );
    assert_eq!(out.eval.drc_errors(), 0, "stitched board DRC errors: {:?}", out.eval.drc);
    assert_eq!(out.eval.erc_errors(), 0, "stitched board ERC errors: {:?}", out.eval.erc);
    assert!((out.board.routing_completion_pct(&out.circuit) - 100.0).abs() < 1e-6);

    // Validate Gerber, Excellon drill, and 3D GLB include stitched vias cleanly
    for gf in &out.artifacts.export.gerber_files {
        let txt = fs::read_to_string(gf).expect("read gerber");
        validate_gerber_syntax(&txt).expect("valid gerber");
    }
    let drl = fs::read_to_string(&out.artifacts.export.drill_file).expect("read drl");
    validate_excellon_syntax(&drl).expect("valid drl");
    let glb = fs::read(&out.artifacts.export.model_3d_glb).expect("read glb");
    validate_glb_syntax(&glb).expect("valid glb");

    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v255_ipc_d356_netlist_export_coverage_and_coordinates() {
    let src = fs::read_to_string("examples/01_usbc_ldo.kirch").expect("read 01_usbc_ldo");
    let tmp = std::env::temp_dir().join("kirch_v255_ipc_d356");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build(&src, &tmp, true).expect("build 01_usbc_ldo");

    assert!(out.artifacts.export.ipc_d356.exists(), ".ipc file must exist");
    let ipc = fs::read_to_string(&out.artifacts.export.ipc_d356).expect("read .ipc");
    let rec_cnt = validate_ipc_d356_syntax(&ipc).expect("valid IPC-D-356 syntax");

    // Exact 1-to-1 coverage of every component pad and every via
    assert_eq!(
        rec_cnt,
        out.board.pads.len() + out.board.vias.len(),
        "IPC-D-356 test-point count mismatch"
    );
    assert!(ipc.contains("P  JOB usb_c_5v_to_33v_low_noise_ldo"));
    assert!(ipc.contains("P  UNITS CUST 1"));
    assert!(ipc.trim_end().ends_with("999"));

    // Must contain both 317 (THT header / vias) and 327 (SMD pads) records
    let n_317 = ipc.lines().filter(|l| l.starts_with("317")).count();
    let n_327 = ipc.lines().filter(|l| l.starts_with("327")).count();
    assert!(n_317 >= 4 + out.board.vias.len(), "expected THT + via 317 records, got {n_317}");
    assert!(n_327 >= 20, "expected SMD 327 records, got {n_327}");

    // Every net in the circuit must appear in the flying-probe test list
    for net in &out.circuit.nets {
        let short_name: String = net.name.chars().take(14).collect();
        assert!(ipc.contains(&short_name), "IPC-D-356 missing net '{}'", net.name);
    }

    // Coordinate accuracy check on first pad (Gerber Y-up in 0.001 mm units)
    let p0 = &out.board.pads[0];
    let exp_x = format!("X{:+07}", (p0.x * 1000.0).round() as i64);
    let exp_y = format!("Y{:+07}", ((out.board.height_mm - p0.y) * 1000.0).round() as i64);
    assert!(
        ipc.contains(&format!("{exp_x}{exp_y}")),
        "missing exact pad0 coords {exp_x}{exp_y} in IPC-D-356"
    );

    // WASM in-memory IPC-D-356 export matches valid syntax
    let wasm_ipc = export_ipc_d356(&src).expect("wasm export_ipc_d356");
    let wasm_cnt = validate_ipc_d356_syntax(&wasm_ipc).expect("valid wasm IPC-D-356");
    assert!(wasm_cnt >= out.board.pads.len());

    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v255_kirch_inspect_zero_sim_cli_and_wasm() {
    let exe = env!("CARGO_BIN_EXE_kirch");
    let cli_json = Command::new(exe)
        .args(["inspect", "examples/04_esp32_4layer_iot.kirch", "--json"])
        .output()
        .expect("run kirch inspect --json");
    assert!(
        cli_json.status.success(),
        "kirch inspect --json failed: {}",
        String::from_utf8_lossy(&cli_json.stderr)
    );
    let j = Json::parse(&String::from_utf8_lossy(&cli_json.stdout)).expect("valid inspect JSON");
    assert_eq!(j.get("layers").and_then(Json::as_f64), Some(4.0));
    assert_eq!(j.get("part_count").and_then(Json::as_f64), Some(17.0));
    assert_eq!(j.get("keepouts").and_then(Json::as_f64), Some(1.0));
    assert_eq!(j.get("erc_errors").and_then(Json::as_f64), Some(0.0));
    assert_eq!(
        j.get("net_classes")
            .and_then(|nc| nc.get("diff_pair"))
            .and_then(Json::as_f64),
        Some(2.0)
    );
    assert!(
        j.get("source")
            .and_then(|s| s.get("estimated_tokens"))
            .and_then(Json::as_f64)
            .unwrap_or(0.0)
            > 100.0
    );

    // Human-readable terminal mode
    let cli_txt = Command::new(exe)
        .args(["inspect", "examples/05_buck_dcdc_converter.kirch"])
        .output()
        .expect("run kirch inspect text");
    assert!(cli_txt.status.success());
    let txt = String::from_utf8_lossy(&cli_txt.stdout);
    assert!(txt.contains("kirch inspect: 12V-to-5V Buck DC-DC") && txt.contains("Static ERC: 0 errors"));

    // WASM in-memory inspect catches static ERC errors immediately with zero simulation
    let bad_dsl = r#"
        parts { R1: res_0603 = 1k }
        nets { A { R1.1 } }
    "#;
    let wasm_str = inspect_dsl_json(bad_dsl).expect("wasm inspect_dsl_json");
    let wj = Json::parse(&wasm_str).expect("valid wasm inspect JSON");
    assert!(wj.get("erc_errors").and_then(Json::as_f64).unwrap_or(0.0) >= 1.0);
}

#[test]
fn test_v256_dfm_bom_cost_estimator_tiers_and_cli() {
    let exe = env!("CARGO_BIN_EXE_kirch");
    let cli_out = Command::new(exe)
        .args(["bom", "examples/01_usbc_ldo.kirch", "--qty", "100", "--json"])
        .output()
        .expect("run kirch bom --qty 100 --json");
    assert!(
        cli_out.status.success(),
        "kirch bom failed: {}",
        String::from_utf8_lossy(&cli_out.stderr)
    );
    let j = Json::parse(&String::from_utf8_lossy(&cli_out.stdout)).expect("valid bom JSON");
    assert_eq!(j.get("ipc_class").and_then(Json::as_str), Some("Class 2"));
    assert_eq!(j.get("total_parts").and_then(Json::as_f64), Some(14.0));
    let uniq = j.get("unique_bom_lines").and_then(Json::as_f64).unwrap_or(99.0);
    assert!(uniq < 14.0, "expected consolidated BOM lines < 14, got {uniq}");
    assert_eq!(
        j.get("requested_quote").and_then(|q| q.get("qty")).and_then(Json::as_f64),
        Some(100.0)
    );

    // Price breaks (qty 5, 10, 100, 1000) must have strictly decreasing unit cost
    let breaks = match j.get("price_breaks") {
        Some(Json::Array(arr)) => arr,
        other => panic!("expected price_breaks array, got {other:?}"),
    };
    assert_eq!(breaks.len(), 4);
    let mut prev_unit = f64::INFINITY;
    for b in breaks {
        let u = b.get("unit_total_usd").and_then(Json::as_f64).expect("unit_total_usd");
        assert!(u > 0.0 && u < prev_unit, "unit cost must strictly decrease with volume");
        prev_unit = u;
    }

    // 4-layer ESP32 board must classify as IPC-6012 Class 3 / JLCPCB Advanced
    let esp_src = fs::read_to_string("examples/04_esp32_4layer_iot.kirch").expect("read esp32");
    let c_esp = parse_kirch(&esp_src).expect("parse esp32");
    let dfm_esp = analyze_dfm(&c_esp, None, 10);
    assert_eq!(dfm_esp.ipc_class, "Class 3");
    assert!(dfm_esp.process_tier.contains("Advanced"));

    // WASM bom_dsl_json & inspect_dsl_json both expose dfm_summary
    let w_bom = bom_dsl_json(&esp_src, 50).expect("wasm bom_dsl_json");
    let wj = Json::parse(&w_bom).expect("valid wasm bom JSON");
    assert_eq!(wj.get("ipc_class").and_then(Json::as_str), Some("Class 3"));
    let w_ins = inspect_dsl_json(&esp_src).expect("wasm inspect_dsl_json");
    let ij = Json::parse(&w_ins).expect("valid wasm inspect JSON");
    assert!(ij.get("dfm_summary").is_some());
}

#[test]
fn test_v256_drc_010_courtyard_overlap_detection_and_autofix_separation() {
    let overlap_dsl = r#"
        board "Forced Courtyard Overlap" {
            size: 40mm x 30mm
            layers: 2
        }
        parts {
            R1: res_0805 = 1k @ (20mm, 15mm, 0deg)
            R2: res_0805 = 1k @ (20.4mm, 15mm, 0deg)
        }
        nets {
            VIN  { R1.1 }
            MID  { R1.2, R2.1 }
            GND  { R2.2 } @pour
        }
        sim { supply VIN = dc(3.3V); op }
    "#;
    let c = parse_kirch(overlap_dsl).expect("parse overlap");
    let mut board = auto_place_pcb(&c, 0);
    route_pcb(&c, &mut board, 6);
    generate_copper_pours(&c, &mut board);
    place_silkscreen_labels(&c, &mut board);

    let drc_before = run_drc(&c, &board);
    assert!(
        drc_before.iter().any(|d| d.code == "DRC-010" && d.severity == Severity::Error),
        "expected DRC-010 courtyard overlap error, got: {drc_before:?}"
    );

    // Autofix must separate overlapping courtyards and eliminate DRC-010
    let eval = evaluate_hardware(&c, &mut board, true);
    assert!(
        !eval.drc.iter().any(|d| d.code == "DRC-010"),
        "DRC-010 must be resolved after autofix, got: {:?}",
        eval.drc
    );
    assert_eq!(eval.drc_errors(), 0, "expected 0 DRC errors after autofix: {:?}", eval.drc);
    assert!(
        eval.autofix_applied.iter().any(|m| m.contains("courtyards")),
        "expected courtyard separation autofix note, got: {:?}",
        eval.autofix_applied
    );

    // Verify all 5 built-in showcase boards have 0 DRC-010 courtyard overlap errors
    for path in [
        "examples/01_usbc_ldo.kirch",
        "examples/02_sallen_key_lpf.kirch",
        "examples/03_rp2040_i2c_devboard.kirch",
        "examples/04_esp32_4layer_iot.kirch",
        "examples/05_buck_dcdc_converter.kirch",
    ] {
        let src = fs::read_to_string(path).expect("read example");
        let ec = parse_kirch(&src).expect("parse example");
        let mut eb = auto_place_pcb(&ec, 0);
        route_pcb(&ec, &mut eb, 8);
        let drc = run_drc(&ec, &eb);
        assert!(
            !drc.iter().any(|d| d.code == "DRC-010"),
            "{path} had DRC-010 courtyard overlap: {drc:?}"
        );
    }
}

#[test]
fn test_v257_parallel_run_crosstalk_3w_rule_and_si004() {
    // 1. Analytical verification of microstrip crosstalk coupling ratio Kb = 1 / (1 + (s/h)^2)
    let h = 0.21;
    let kb_eq = microstrip_crosstalk_kb(h, h);
    assert!(
        (kb_eq - 0.5).abs() < 1e-9,
        "expected Kb(s=h) == 0.5, got {kb_eq}"
    );
    let kb_far = microstrip_crosstalk_kb(20.0 * h, h);
    assert!(
        kb_far < 0.003 && (kb_far - 1.0 / 401.0).abs() < 1e-9,
        "expected Kb(20h) == 1/401, got {kb_far}"
    );
    assert!(microstrip_crosstalk_kb(0.5 * h, h) > kb_eq);
    assert!(kb_eq > microstrip_crosstalk_kb(3.0 * h, h));

    // 2. Inject closely coupled parallel same-layer traces violating the 3W rule
    let dsl = r#"
        board "Parallel Crosstalk Test" {
            size: 50mm x 30mm
            layers: 4
            thickness: 1.6mm
            rules {
                trace: 0.25mm
                clearance: 0.15mm
            }
        }
        parts {
            R1: res_0603 = 1k @ (8mm, 10mm, 0deg)
            R2: res_0603 = 1k @ (42mm, 10mm, 0deg)
            R3: res_0603 = 1k @ (8mm, 20mm, 0deg)
            R4: res_0603 = 1k @ (42mm, 20mm, 0deg)
        }
        nets {
            CLK_A { R1.2, R2.1 }
            SIG_B { R3.2, R4.1 }
            GND   { R1.1, R2.2, R3.1, R4.2 } @pour
        }
        sim { supply CLK_A = dc(3.3V); op }
    "#;
    let c = parse_kirch(dsl).expect("parse crosstalk board");
    let mut board = auto_place_pcb(&c, 0);
    let idx_a = c.nets.iter().position(|n| n.name == "CLK_A").expect("CLK_A");
    let idx_b = c.nets.iter().position(|n| n.name == "SIG_B").expect("SIG_B");

    // Two 16 mm horizontal parallel F.Cu traces (w=0.25mm, center-to-center spacing=0.45mm < 3W=0.75mm)
    board.traces.push(TraceSegment {
        net_idx: idx_a,
        layer: CopperLayer::FCu,
        x0: 15.0,
        y0: 15.0,
        x1: 31.0,
        y1: 15.0,
        width: 0.25,
    });
    board.traces.push(TraceSegment {
        net_idx: idx_b,
        layer: CopperLayer::FCu,
        x0: 15.0,
        y0: 15.45,
        x1: 31.0,
        y1: 15.45,
        width: 0.25,
    });

    let eval = evaluate_hardware(&c, &mut board, false);
    assert!(
        !eval.si.crosstalk.is_empty(),
        "expected crosstalk pair report for closely spaced parallel traces"
    );
    let ct = &eval.si.crosstalk[0];
    assert!(
        (ct.net_a == "CLK_A" && ct.net_b == "SIG_B")
            || (ct.net_a == "SIG_B" && ct.net_b == "CLK_A"),
        "unexpected pair: {ct:?}"
    );
    assert!(ct.violates_3w, "expected 3W rule violation: {ct:?}");
    assert!((ct.parallel_length_mm - 16.0).abs() < 0.1, "got par_len={}", ct.parallel_length_mm);
    assert!((ct.spacing_mm - 0.45).abs() < 0.01, "got spacing={}", ct.spacing_mm);
    assert!(ct.crosstalk_pct > 2.0, "expected crosstalk_pct > 2%, got {}", ct.crosstalk_pct);
    assert!(
        eval.si_diags
            .iter()
            .any(|d| d.code == "SI-004" && d.severity == Severity::Warning),
        "expected SI-004 warning in si_diags, got: {:?}",
        eval.si_diags
    );

    // Increasing spacing to 1.5mm (>= 3W = 0.75mm) must clear the 3W violation and SI-004 warning
    board.traces[1].y0 = 16.5;
    board.traces[1].y1 = 16.5;
    let eval_wide = evaluate_hardware(&c, &mut board, false);
    assert!(
        !eval_wide.si_diags.iter().any(|d| d.code == "SI-004"),
        "wide 1.5mm spacing must not trigger SI-004: {:?}",
        eval_wide.si_diags
    );

    // Confirm all 5 built-in showcase boards retain 0 ERC & 0 DRC errors
    for path in [
        "examples/01_usbc_ldo.kirch",
        "examples/02_sallen_key_lpf.kirch",
        "examples/03_rp2040_i2c_devboard.kirch",
        "examples/04_esp32_4layer_iot.kirch",
        "examples/05_buck_dcdc_converter.kirch",
    ] {
        let src = fs::read_to_string(path).expect("read example");
        let ec = parse_kirch(&src).expect("parse example");
        let mut eb = auto_place_pcb(&ec, 0);
        route_pcb(&ec, &mut eb, 8);
        generate_copper_pours(&ec, &mut eb);
        place_silkscreen_labels(&ec, &mut eb);
        let ev = evaluate_hardware(&ec, &mut eb, false);
        assert_eq!(ev.erc_errors(), 0, "{path} ERC errors: {:?}", ev.erc);
        assert_eq!(ev.drc_errors(), 0, "{path} DRC errors: {:?}", ev.drc);
    }
}

#[test]
fn test_v257_physical_board_mass_and_symmetric_cog_telemetry() {
    // 1. Symmetric layout: 60mm x 40mm x 1.6mm 2L FR-4 board with two identical resistors mirrored about (30, 20)
    let sym_dsl = r#"
        board "Symmetric Mass CoG" {
            size: 60mm x 40mm
            layers: 2
            thickness: 1.6mm
            copper_oz: 1.0
        }
        parts {
            R1: res_0805 = 1k @ (15mm, 10mm, 0deg)
            R2: res_0805 = 1k @ (45mm, 30mm, 0deg)
        }
        nets {
            VIN { R1.1 }
            MID { R1.2, R2.1 }
            GND { R2.2 } @pour
        }
        sim { supply VIN = dc(5V); op }
    "#;
    let c_sym = parse_kirch(sym_dsl).expect("parse sym");
    let b_sym = auto_place_pcb(&c_sym, 0);
    let dfm_sym = analyze_dfm(&c_sym, Some(&b_sym), 10);
    let ph = &dfm_sym.physical;

    // Exact FR-4 mass: (60 * 40 * 1.6 / 1000) * 1.85 = 3.84 * 1.85 = 7.104 g
    let expected_fr4 = (60.0 * 40.0 * 1.6 / 1000.0) * 1.85;
    assert!(
        (ph.fr4_mass_g - expected_fr4).abs() < 1e-6,
        "FR4 mass mismatch: got {}, expected {expected_fr4}",
        ph.fr4_mass_g
    );
    assert!(ph.copper_mass_g > 0.5 && ph.copper_mass_g < 2.0, "unexpected copper_mass_g={}", ph.copper_mass_g);
    assert!((ph.components_mass_g - 0.020).abs() < 1e-6, "two 0805 resistors should weigh 0.020g");
    assert!(
        (ph.total_mass_g - (ph.fr4_mass_g + ph.copper_mass_g + ph.components_mass_g)).abs() < 1e-9
    );
    // Exact geometric center-of-gravity (30.0, 20.0)
    assert!(
        (ph.cog_x_mm - 30.0).abs() < 1e-4 && (ph.cog_y_mm - 20.0).abs() < 1e-4,
        "expected symmetric CoG=(30.0, 20.0), got ({}, {})",
        ph.cog_x_mm,
        ph.cog_y_mm
    );

    // 2. Asymmetric heavy USB-C connector on the left edge shifts CoG left (cog_x < 30.0)
    let asym_dsl = r#"
        board "Asymmetric Mass CoG" {
            size: 60mm x 40mm
            layers: 2
            thickness: 1.6mm
        }
        parts {
            J1: usb_c @ (5mm, 20mm, 0deg)
            R1: res_0805 = 1k @ (30mm, 20mm, 0deg)
        }
        nets {
            VBUS { J1.VBUS, R1.1 }
            GND  { J1.GND, R1.2 } @pour
        }
        sim { supply VBUS = dc(5V); op }
    "#;
    let c_asym = parse_kirch(asym_dsl).expect("parse asym");
    let b_asym = auto_place_pcb(&c_asym, 0);
    let dfm_asym = analyze_dfm(&c_asym, Some(&b_asym), 10);
    assert!(
        dfm_asym.physical.cog_x_mm < 28.5 && (dfm_asym.physical.cog_y_mm - 20.0).abs() < 1e-4,
        "expected left-shifted CoG, got ({}, {})",
        dfm_asym.physical.cog_x_mm,
        dfm_asym.physical.cog_y_mm
    );

    // 3. Verify `kirch inspect` (terminal & --json) and `kirch bom --json` expose physical mass & CoG
    let exe = env!("CARGO_BIN_EXE_kirch");
    let ins_json = Command::new(exe)
        .args(["inspect", "examples/01_usbc_ldo.kirch", "--json"])
        .output()
        .expect("run kirch inspect --json");
    assert!(ins_json.status.success());
    let ij = Json::parse(&String::from_utf8_lossy(&ins_json.stdout)).expect("valid inspect JSON");
    let iph = ij
        .get("dfm_summary")
        .and_then(|d| d.get("physical"))
        .expect("dfm_summary.physical present");
    assert!(iph.get("total_mass_g").and_then(Json::as_f64).unwrap_or(0.0) > 2.0);
    assert!(iph.get("cog_x_mm").and_then(Json::as_f64).unwrap_or(0.0) > 5.0);

    let ins_txt = Command::new(exe)
        .args(["inspect", "examples/01_usbc_ldo.kirch"])
        .output()
        .expect("run kirch inspect text");
    assert!(ins_txt.status.success());
    let txt = String::from_utf8_lossy(&ins_txt.stdout);
    assert!(txt.contains("Physical: mass=") && txt.contains("CoG=("), "inspect output:\n{txt}");

    let bom_json = Command::new(exe)
        .args(["bom", "examples/01_usbc_ldo.kirch", "--json"])
        .output()
        .expect("run kirch bom --json");
    assert!(bom_json.status.success());
    let bj = Json::parse(&String::from_utf8_lossy(&bom_json.stdout)).expect("valid bom JSON");
    assert!(bj.get("physical").and_then(|p| p.get("fr4_mass_g")).and_then(Json::as_f64).unwrap_or(0.0) > 1.0);
}

#[test]
fn test_v258_deterministic_worst_case_corner_divider_and_rc_ac_exact() {
    // 1. Voltage divider R1=10k ±5%, R2=10k ±5%, VIN=10V
    // Exact analytical WC bounds:
    //   V_min = 10 * (9.5 / (10.5 + 9.5)) = 4.7500 V
    //   V_max = 10 * (10.5 / (9.5 + 10.5)) = 5.2500 V
    let div_dsl = r#"
        board "WC Divider" { size: 35mm x 25mm }
        parts {
            R1: res_0603 = 10k
            R2: res_0603 = 10k
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, R2.1 }
            GND  { R2.2 } @pour
        }
        sim {
            supply VIN = dc(10V)
            op
            corner temp=-40C..85C tol=5% probe(VOUT)
        }
    "#;
    let c_div = parse_kirch(div_dsl).expect("parse wc divider");
    let rep = run_all_simulations(&c_div).expect("sim wc divider");
    assert_eq!(rep.worst_case_corners.len(), 1);
    let wc = &rep.worst_case_corners[0];
    assert_eq!(wc.t_min_c, -40.0);
    assert_eq!(wc.t_max_c, 85.0);
    assert!((wc.tol_pct - 5.0).abs() < 1e-6);
    assert!(wc.solves_count <= 10, "expected O(K+2) solves, got {}", wc.solves_count);

    let vout = wc.channels.get("VOUT").expect("VOUT corner stats");
    let min_err_pct = ((vout.wc_min - 4.75) / 4.75).abs() * 100.0;
    let max_err_pct = ((vout.wc_max - 5.25) / 5.25).abs() * 100.0;
    assert!((vout.nominal - 5.0).abs() < 1e-6);
    assert!(min_err_pct < 0.1, "wc_min={:.6} vs 4.75 (err={min_err_pct:.4}%)", vout.wc_min);
    assert!(max_err_pct < 0.1, "wc_max={:.6} vs 5.25 (err={max_err_pct:.4}%)", vout.wc_max);
    assert!(vout.rss_delta > 0.10 && vout.rss_delta < 0.25, "unexpected rss={}", vout.rss_delta);
    assert!(
        vout.min_corner_desc.contains("R1:+5.0%") && vout.min_corner_desc.contains("R2:-5.0%"),
        "unexpected min_corner_desc: {}",
        vout.min_corner_desc
    );
    assert!(
        vout.max_corner_desc.contains("R1:-5.0%") && vout.max_corner_desc.contains("R2:+5.0%"),
        "unexpected max_corner_desc: {}",
        vout.max_corner_desc
    );

    // 2. RC LPF worst-case AC -3dB cutoff bounds (R=1k ±5%, C=100nF ±5%)
    // fc_nom = 1/(2*pi*1k*100nF) = 1591.5494 Hz
    // fc_min = fc_nom / (1.05 * 1.05) = 1443.5822 Hz
    // fc_max = fc_nom / (0.95 * 0.95) = 1763.4897 Hz
    let rc_dsl = r#"
        board "WC RC Filter" { size: 35mm x 25mm }
        parts {
            R1: res_0603 = 1k
            C1: cap_0603 = 100nF
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, C1.1 }
            GND  { C1.2 } @pour
        }
        sim {
            supply VIN = ac(mag=1, dc=0V)
            ac 100Hz..100kHz pts 120 input(V_VIN) output(VOUT)
            corner temp=27C tol=5% probe(VOUT)
        }
    "#;
    let c_rc = parse_kirch(rc_dsl).expect("parse wc rc");
    let rep_rc = run_all_simulations(&c_rc).expect("sim wc rc");
    let fc = rep_rc.worst_case_corners[0]
        .ac_cutoff_hz
        .as_ref()
        .expect("AC cutoff corner stats");
    let fc_nom_th = 1.0 / (std::f64::consts::TAU * 1000.0 * 100e-9);
    let fc_min_th = fc_nom_th / (1.05 * 1.05);
    let fc_max_th = fc_nom_th / (0.95 * 0.95);
    assert!(((fc.wc_min - fc_min_th) / fc_min_th).abs() * 100.0 < 0.5, "got fc_min={} vs {fc_min_th}", fc.wc_min);
    assert!(((fc.wc_max - fc_max_th) / fc_max_th).abs() * 100.0 < 0.5, "got fc_max={} vs {fc_max_th}", fc.wc_max);

    // 3. JSON & WASM serialization expose `worst_case_corners`
    let wasm_str = compile_and_simulate_json(div_dsl).expect("wasm compile_and_simulate_json");
    let wj = Json::parse(&wasm_str).expect("valid wasm sim JSON");
    let arr = match wj.get("simulation").and_then(|s| s.get("worst_case_corners")) {
        Some(Json::Array(a)) => a,
        other => panic!("expected worst_case_corners array, got {other:?}"),
    };
    assert_eq!(arr.len(), 1);
    let j_min = arr[0]
        .get("channels")
        .and_then(|c| c.get("VOUT"))
        .and_then(|v| v.get("wc_min"))
        .and_then(Json::as_f64)
        .expect("wc_min in JSON");
    assert!((j_min - 4.75).abs() < 1e-3);
}

#[test]
fn test_v258_tp_1mm_testpoint_and_ict_test_coverage_audit() {
    // 1. Verify `tp_1mm` is the 44th built-in footprint
    assert_eq!(kirch::library::all_canonical_types().len(), 44);
    let tp_spec = kirch::library::lookup_component("tp_1mm").expect("tp_1mm exists");
    assert_eq!(tp_spec.footprint_name, "TestPoint_Pad_D1.0mm");
    assert_eq!(tp_spec.pins.len(), 1);

    // 2. All-SMD board with 0 testpoints -> 0% ICT coverage, all 3 nets uncovered
    let smd_only = r#"
        board "SMD No Testpoints" { size: 35mm x 25mm }
        parts {
            R1: res_0603 = 10k
            R2: res_0603 = 10k
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, R2.1 }
            GND  { R2.2 } @pour
        }
        sim { supply VIN = dc(5V); op }
    "#;
    let c0 = parse_kirch(smd_only).expect("parse smd_only");
    let dfm0 = analyze_dfm(&c0, None, 10);
    assert_eq!(dfm0.ict.total_nets, 3);
    assert_eq!(dfm0.ict.covered_nets, 0);
    assert!((dfm0.ict.test_coverage_pct - 0.0).abs() < 1e-6);
    assert_eq!(dfm0.ict.uncovered_nets.len(), 3);

    // 3. Add 2 dedicated `tp_1mm` pads (VIN, VOUT) -> 66.67% coverage, GND uncovered
    let partial_tp = r#"
        board "Partial TP Board" { size: 40mm x 26mm }
        parts {
            R1: res_0603 = 10k
            R2: res_0603 = 10k
            TP1: tp_1mm
            TP2: tp_1mm
        }
        nets {
            VIN  { R1.1, TP1.1 }
            VOUT { R1.2, R2.1, TP2.1 }
            GND  { R2.2 } @pour
        }
        sim { supply VIN = dc(5V); op }
    "#;
    let c2 = parse_kirch(partial_tp).expect("parse partial_tp");
    let dfm2 = analyze_dfm(&c2, None, 10);
    assert_eq!(dfm2.ict.testpoint_count, 2);
    assert_eq!(dfm2.ict.covered_nets, 2);
    assert!((dfm2.ict.test_coverage_pct - (200.0 / 3.0)).abs() < 0.05);
    assert_eq!(dfm2.ict.uncovered_nets, vec!["GND".to_string()]);

    // 4. Add TP3 on GND -> 100% ICT coverage, full build + Gerber + IPC-D-356 + GLB with 0 ERC/DRC
    let full_tp = r#"
        board "Full 100pct ICT Board" { size: 40mm x 26mm }
        parts {
            R1: res_0603 = 10k
            R2: res_0603 = 10k
            TP1: tp_1mm
            TP2: tp_1mm
            TP3: tp_1mm
        }
        nets {
            VIN  { R1.1, TP1.1 }
            VOUT { R1.2, R2.1, TP2.1 }
            GND  { R2.2, TP3.1 } @pour
        }
        sim { supply VIN = dc(5V); op }
    "#;
    let tmp = std::env::temp_dir().join("kirch_v258_tp_full");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build(full_tp, &tmp, true).expect("build full_tp");
    assert_eq!(out.eval.erc_errors(), 0, "ERC errors: {:?}", out.eval.erc);
    assert_eq!(out.eval.drc_errors(), 0, "DRC errors: {:?}", out.eval.drc);
    let dfm_full = analyze_dfm(&out.circuit, Some(&out.board), 10);
    assert!((dfm_full.ict.test_coverage_pct - 100.0).abs() < 1e-6);
    assert!(dfm_full.ict.uncovered_nets.is_empty());
    let glb = fs::read(&out.artifacts.export.model_3d_glb).expect("read glb");
    validate_glb_syntax(&glb).expect("valid glb with tp_1mm");

    // 5. Verify WASM `inspect_dsl_json` and CLI `kirch inspect` surface `test_coverage_pct` & `uncovered_nets`
    let ins_str = inspect_dsl_json(partial_tp).expect("wasm inspect");
    let ij = Json::parse(&ins_str).expect("valid inspect JSON");
    let cov = ij
        .get("dfm_summary")
        .and_then(|d| d.get("test_coverage_pct"))
        .and_then(Json::as_f64)
        .expect("test_coverage_pct");
    assert!((cov - 66.67).abs() < 0.1, "expected 66.67%, got {cov}");

    let p_file = tmp.join("partial.kirch");
    fs::write(&p_file, partial_tp).expect("write partial.kirch");
    let exe = env!("CARGO_BIN_EXE_kirch");
    let cli_txt = Command::new(exe)
        .args(["inspect", p_file.to_str().expect("p_file")])
        .output()
        .expect("run kirch inspect");
    assert!(cli_txt.status.success());
    let txt = String::from_utf8_lossy(&cli_txt.stdout);
    assert!(
        txt.contains("ICT Testability: 2/3 nets (66.7%)") && txt.contains("Uncovered: GND"),
        "unexpected inspect output:\n{txt}"
    );
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v259_bode_loop_stability_margins_exact_analytical_and_sim_stab() {
    // 1. Exact analytical 3-pole loop gain: T(s) = A0 / ((1 + s/w1)(1 + s/w2)(1 + s/w3))
    //    A0 = 100 (40 dB), f1 = 100 Hz, f2 = 2 kHz, f3 = 20 kHz
    //    Exact -180° crossover: f180 = sqrt(f1*f2 + f2*f3 + f3*f1) = sqrt(42_200_000) = 6496.1527 Hz
    let a0 = 100.0_f64;
    let (f1, f2, f3) = (100.0_f64, 2000.0_f64, 20_000.0_f64);
    let eval_mag = |f: f64| -> f64 {
        a0 / ((1.0 + (f / f1).powi(2)).sqrt()
            * (1.0 + (f / f2).powi(2)).sqrt()
            * (1.0 + (f / f3).powi(2)).sqrt())
    };
    let eval_ph = |f: f64| -> f64 {
        -((f / f1).atan() + (f / f2).atan() + (f / f3).atan()).to_degrees()
    };

    let f180_exact = (f1 * f2 + f2 * f3 + f3 * f1).sqrt();
    let gm_exact_db = -20.0 * eval_mag(f180_exact).log10();
    // Exact UGF via bisection on |T(jf)| = 1
    let (mut lo, mut hi) = (100.0_f64, 100_000.0_f64);
    for _ in 0..80 {
        let mid = (lo * hi).sqrt();
        if eval_mag(mid) > 1.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let ugf_exact = (lo * hi).sqrt();
    let pm_exact_deg = 180.0 + eval_ph(ugf_exact);

    let pts = 300usize;
    let mut freqs = Vec::with_capacity(pts);
    let mut mags = Vec::with_capacity(pts);
    let mut phases = Vec::with_capacity(pts);
    for k in 0..pts {
        let f = 10.0_f64.powf(1.0 + (k as f64 / (pts - 1) as f64) * 5.0);
        freqs.push(f);
        mags.push(20.0 * eval_mag(f).log10());
        phases.push(eval_ph(f));
    }
    let st = compute_bode_stability(&freqs, &mags, &phases, mags[0]);
    let ugf = st.unity_gain_hz.expect("ugf");
    let pm = st.phase_margin_deg.expect("pm");
    let f180 = st.phase_180_hz.expect("f180");
    let gm = st.gain_margin_db.expect("gm");

    assert!(
        ((ugf - ugf_exact) / ugf_exact).abs() * 100.0 < 0.5,
        "UGF={ugf:.2}Hz vs exact {ugf_exact:.2}Hz"
    );
    assert!(
        (pm - pm_exact_deg).abs() < 0.5,
        "PM={pm:.2}° vs exact {pm_exact_deg:.2}°"
    );
    assert!(
        ((f180 - f180_exact) / f180_exact).abs() * 100.0 < 0.5,
        "f180={f180:.2}Hz vs exact {f180_exact:.2}Hz"
    );
    assert!(
        (gm - gm_exact_db).abs() < 0.2,
        "GM={gm:.3}dB vs exact {gm_exact_db:.3}dB"
    );

    // 2. Real SPICE AC simulation on underdamped RLC resonator (Q = 10 => ~20 dB peaking)
    //    AND 3-pole high-gain amplifier (PM < 45°, GM < 6 dB) must trigger `SIM-STAB`
    let unstable_dsl = r#"
        board "Underdamped Resonator & 3-Pole Loop" { size: 40mm x 30mm }
        parts {
            R1: res_0603 = 10
            L1: ind_0805 = 10mH
            C1: cap_0603 = 1uF
            U1: opamp_soic8 = OPA_LOW_PM (aol=1000, gbw=100kHz)
            RA: res_0603 = 1k
            RB: res_0603 = 10k
            RF1: res_0603 = 10k
            CF1: cap_0603 = 10nF
            RF2: res_0603 = 10k
            CF2: cap_0603 = 10nF
        }
        nets {
            VIN   { R1.1, U1.INP }
            N_RL  { R1.2, L1.1 }
            VRES  { L1.2, C1.1 }
            VCC   { U1.VCC }
            VEE   { U1.VEE }
            VFB   { U1.INM, RA.1, RB.1 }
            VAMP  { U1.OUT, RB.2, RF1.1 }
            VP1   { RF1.2, CF1.1, RF2.1 }
            VLOOP { RF2.2, CF2.1 }
            GND   { C1.2, RA.2, CF1.2, CF2.2 } @pour
        }
        sim {
            supply VCC = dc(12V)
            supply VEE = dc(-12V)
            supply VIN = ac(mag=1, dc=0V)
            ac 10Hz..500kHz pts 240 input(V_VIN) output(VRES)
            ac 10Hz..500kHz pts 240 input(V_VIN) output(VLOOP)
            stability min_pm=45 min_gm=6 max_peak=6
        }
    "#;
    let c_un = parse_kirch(unstable_dsl).expect("parse unstable");
    let sim_un = run_all_simulations(&c_un).expect("sim unstable");
    assert_eq!(sim_un.ac.len(), 2);
    assert!(
        sim_un.ac[0].stability.resonant_peaking_db > 12.0,
        "expected >12dB RLC resonant peaking, got {:.2}dB",
        sim_un.ac[0].stability.resonant_peaking_db
    );
    let stab_loop = &sim_un.ac[1].stability;
    assert!(
        stab_loop.phase_margin_deg.is_some_and(|p| p < 45.0),
        "expected low PM < 45° on 3-pole loop, got {stab_loop:?}"
    );
    let diags = audit_ac_stability(&c_un, &sim_un);
    assert!(
        diags.iter().filter(|d| d.code == "SIM-STAB").count() >= 2,
        "expected >=2 SIM-STAB warnings (resonant peaking + low PM/GM), got: {diags:?}"
    );

    // 3. Clean Butterworth Sallen-Key example must have 0 SIM-STAB warnings (backward compatibility)
    let sk_src = fs::read_to_string("examples/02_sallen_key_lpf.kirch").expect("read sk");
    let c_sk = parse_kirch(&sk_src).expect("parse sk");
    let sim_sk = run_all_simulations(&c_sk).expect("sim sk");
    let sk_diags = audit_ac_stability(&c_sk, &sim_sk);
    assert!(sk_diags.is_empty(), "Butterworth LPF should have 0 SIM-STAB warnings, got: {sk_diags:?}");

    // 4. JSON serialization exposes `stability` fields
    let j = sim_to_json(&sim_un);
    let ac_arr = match j.get("ac") {
        Some(Json::Array(a)) => a,
        other => panic!("expected ac array, got {other:?}"),
    };
    let st_j = ac_arr[1].get("stability").expect("stability object in ac JSON");
    assert!(st_j.get("unity_gain_hz").and_then(Json::as_f64).is_some());
    assert!(st_j.get("phase_margin_deg").and_then(Json::as_f64).is_some());
}

#[test]
fn test_v259_smt_assembly_svg_pin1_refdes_and_double_sided_export() {
    // 1. Single-sided board exports `assembly_top.svg` only (`assembly_bot_svg` is None)
    let ldo_src = fs::read_to_string("examples/01_usbc_ldo.kirch").expect("read ldo");
    let tmp1 = std::env::temp_dir().join("kirch_v259_asm_single");
    let _ = fs::remove_dir_all(&tmp1);
    let out1 = run_full_build(&ldo_src, &tmp1, true).expect("build ldo");
    assert!(out1.artifacts.export.assembly_top_svg.exists());
    assert!(out1.artifacts.export.assembly_bot_svg.is_none());
    let top_svg1 = fs::read_to_string(&out1.artifacts.export.assembly_top_svg).expect("read top svg");
    assert!(top_svg1.starts_with("<svg ") && top_svg1.trim_end().ends_with("</svg>"));
    assert!(top_svg1.contains("TOP SIDE (F.Fab)"));
    assert!(top_svg1.contains(r#"class="pin1-dot""#));
    assert!(top_svg1.contains(r#"class="fiducial""#));
    assert!(top_svg1.contains(r#"class="title-block""#));
    assert!(top_svg1.contains(">U1</text>") && top_svg1.contains(">J1</text>"));
    let _ = fs::remove_dir_all(&tmp1);

    // 2. Double-sided SMT board exports BOTH `assembly_top.svg` and `assembly_bot.svg` cleanly separated
    let ds_dsl = r#"
        board "Double-Sided SMT Node" {
            size: 46mm x 30mm
            layers: 2
        }
        parts {
            U1: ldo_sot223 = AMS1117-3.3 @ (22mm, 15mm, 0deg)
            R1: res_0805 = 1k @ (34mm, 15mm, 90deg)
            C1: cap_0805 = 10uF @ (12mm, 15mm, 0deg, bottom)
            R2: res_0603 = 10k @ (30mm, 22mm, 0deg) @bottom
        }
        nets {
            VIN  { U1.IN, C1.1 } @power(width=0.5mm)
            V3V3 { U1.OUT, R1.1, R2.1 } @power(width=0.4mm)
            GND  { U1.GND, C1.2, R1.2, R2.2 } @pour
        }
        sim { supply VIN = dc(5V); op }
    "#;
    let tmp2 = std::env::temp_dir().join("kirch_v259_asm_double");
    let _ = fs::remove_dir_all(&tmp2);
    let out2 = run_full_build(ds_dsl, &tmp2, true).expect("build double-sided");
    assert_eq!(out2.eval.erc_errors(), 0, "ERC errors: {:?}", out2.eval.erc);
    assert_eq!(out2.eval.drc_errors(), 0, "DRC errors: {:?}", out2.eval.drc);

    let top_p = &out2.artifacts.export.assembly_top_svg;
    let bot_p = out2
        .artifacts
        .export
        .assembly_bot_svg
        .as_ref()
        .expect("assembly_bot.svg must be emitted when bottom parts exist");
    assert!(top_p.exists() && bot_p.exists());

    let top_svg = fs::read_to_string(top_p).expect("read top svg");
    let bot_svg = fs::read_to_string(bot_p).expect("read bot svg");

    assert!(top_svg.contains("TOP SIDE (F.Fab)") && top_svg.contains("Top: 2 | Bot: 2 | Total: 4"));
    assert!(top_svg.contains(">U1</text>") && top_svg.contains(">R1</text>"));
    assert!(!top_svg.contains(">C1</text>") && !top_svg.contains(">R2</text>"));
    // Vertical 90deg R1 gets rotated RefDes
    assert!(top_svg.contains("rotate(-90"), "expected rotated RefDes for vertical R1");

    assert!(bot_svg.contains("BOTTOM SIDE (B.Fab, MIRRORED)") && bot_svg.contains("Top: 2 | Bot: 2 | Total: 4"));
    assert!(bot_svg.contains(">C1</text>") && bot_svg.contains(">R2</text>"));
    assert!(!bot_svg.contains(">U1</text>") && !bot_svg.contains(">R1</text>"));
    assert!(bot_svg.contains(r#"class="pin1-dot""#) && bot_svg.contains(r#"class="fiducial""#));

    // CPL CSV marks top & bottom sides accurately
    let cpl = fs::read_to_string(&out2.artifacts.export.cpl_file).expect("read CPL");
    assert!(cpl.contains("U1,") && cpl.contains(",top"));
    assert!(cpl.contains("C1,") && cpl.contains(",bottom"));

    // WASM in-memory assembly SVG export matches
    let wasm_bot = export_assembly_svg(ds_dsl, true).expect("wasm export_assembly_svg");
    assert!(wasm_bot.contains("BOTTOM SIDE (B.Fab, MIRRORED)") && wasm_bot.contains(">C1</text>"));

    let _ = fs::remove_dir_all(&tmp2);
}

#[test]
fn test_v2510_smt_paste_gerbers_fab_zip_and_ipc7525_dfm_paste_audit() {
    // 1. Exact IPC-7525 stencil Area Ratio formula verification (0.12mm stencil, 5% linear shrink)
    let ar_rect = ipc7525_area_ratio(0.25, 0.45, false, 0.12, 5.0);
    let expected_rect = (0.2375 * 0.4275) / (2.0 * 0.12 * (0.2375 + 0.4275));
    assert!((ar_rect - expected_rect).abs() < 1e-6 && ar_rect < 0.66);
    let ar_circ = ipc7525_area_ratio(0.30, 0.30, true, 0.12, 5.0);
    assert!((ar_circ - (0.285 / 0.48)).abs() < 1e-6 && ar_circ < 0.66);
    assert!(ipc7525_area_ratio(0.80, 0.90, false, 0.12, 5.0) > 1.5); // Standard 0603 well above 0.66

    // 2. Double-sided SMT + THT header + TestPoint board: F.Paste.gtp & B.Paste.gbp exclude THT & TP
    let dsl = r#"
        board "Double-Sided Paste Test" {
            size: 48mm x 32mm
            layers: 2
        }
        parts {
            J1: header_1x2 @ (6mm, 16mm, 0deg)
            U1: ldo_sot223 = AMS1117-3.3 @ (22mm, 15mm, 0deg)
            R1: res_0805 = 1k @ (34mm, 12mm, 0deg)
            TP1: tp_1mm @ (40mm, 12mm, 0deg)
            C1: cap_0603 = 10uF @ (16mm, 22mm, 0deg, bottom)
            R2: res_0603 = 10k @ (30mm, 22mm, 0deg) @bottom
        }
        nets {
            VIN  { J1.1, U1.IN, C1.1 } @power(width=0.5mm)
            V3V3 { U1.OUT, R1.1, R2.1, TP1.1 } @power(width=0.4mm)
            GND  { J1.2, U1.GND, C1.2, R1.2, R2.2 } @pour
        }
        sim { supply VIN = dc(5V); op }
    "#;
    let tmp = std::env::temp_dir().join("kirch_v2510_paste_zip");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build_opts(dsl, None, &tmp, true, false, true).expect("build double-sided paste");
    assert_eq!(out.eval.erc_errors(), 0, "ERC errors: {:?}", out.eval.erc);
    assert_eq!(out.eval.drc_errors(), 0, "DRC errors: {:?}", out.eval.drc);
    // Standard 0805/0603/SOT-223 board must have 0 DFM-PASTE warnings
    assert!(
        !out.eval.drc.iter().any(|d| d.code == "DFM-PASTE"),
        "unexpected DFM-PASTE on standard parts: {:?}",
        out.eval.drc
    );

    // Check F.Paste.gtp, B.Paste.gbp, B.SilkS.gbo exist and pass Gerber syntax check
    let f_paste = out
        .artifacts
        .export
        .gerber_files
        .iter()
        .find(|p| p.to_string_lossy().ends_with("F.Paste.gtp"))
        .expect("F.Paste.gtp present");
    let b_paste = out
        .artifacts
        .export
        .gerber_files
        .iter()
        .find(|p| p.to_string_lossy().ends_with("B.Paste.gbp"))
        .expect("B.Paste.gbp present");
    let b_silk = out
        .artifacts
        .export
        .gerber_files
        .iter()
        .find(|p| p.to_string_lossy().ends_with("B.SilkS.gbo"))
        .expect("B.SilkS.gbo present");

    let fp_txt = fs::read_to_string(f_paste).expect("read F.Paste.gtp");
    let bp_txt = fs::read_to_string(b_paste).expect("read B.Paste.gbp");
    let bs_txt = fs::read_to_string(b_silk).expect("read B.SilkS.gbo");
    validate_gerber_syntax(&fp_txt).expect("valid F.Paste.gtp");
    validate_gerber_syntax(&bp_txt).expect("valid B.Paste.gbp");
    validate_gerber_syntax(&bs_txt).expect("valid B.SilkS.gbo");

    // Top SMD non-TP pads: U1 (4 pads in SOT-223) + R1 (2 pads) = 6 flashes (strictly excluding J1 2 THT + TP1 1 pad)
    let top_flashes = fp_txt.lines().filter(|l| l.ends_with("D03*")).count();
    let bot_flashes = bp_txt.lines().filter(|l| l.ends_with("D03*")).count();
    assert_eq!(top_flashes, 6, "F.Paste.gtp must exclude THT J1 and TestPoint TP1:\n{fp_txt}");
    assert_eq!(bot_flashes, 4, "B.Paste.gbp must flash exactly C1(2)+R2(2)=4 bottom SMD pads:\n{bp_txt}");

    // Verify fab_gerber.zip bundles both F.Paste.gtp and B.Paste.gbp
    let zip_path = out.artifacts.fab_gerber_zip.as_ref().expect("fab_gerber.zip written");
    let zip_bytes = fs::read(zip_path).expect("read zip");
    let zip_entries = kirch::zip::validate_zip_archive(&zip_bytes).expect("valid zip");
    assert!(zip_entries.iter().any(|(n, _)| n.ends_with("F.Paste.gtp")));
    assert!(zip_entries.iter().any(|(n, _)| n.ends_with("B.Paste.gbp")));
    assert!(zip_entries.iter().any(|(n, _)| n.ends_with("B.SilkS.gbo")));

    // 3. Fine-pitch footprint (0.25 x 0.45 mm SMD pads -> AR = 0.636 < 0.66) triggers DFM-PASTE
    let fp_mod = r#"(footprint "FinePitch_04mm" (version 20240108)
      (pad "1" smd roundrect (at -0.6 0) (size 0.25 0.45) (layers "F.Cu" "F.Paste" "F.Mask"))
      (pad "2" smd roundrect (at 0.6 0) (size 0.25 0.45) (layers "F.Cu" "F.Paste" "F.Mask"))
    )"#;
    let mod_file = tmp.join("fine_pitch.kicad_mod");
    fs::write(&mod_file, fp_mod).expect("write fine_pitch.kicad_mod");
    let fp_dsl = format!(
        r#"
        board "Fine Pitch Stencil Audit" {{ size: 35mm x 25mm }}
        parts {{
            U1: footprint("{}")
            R1: res_0603 = 1k
        }}
        nets {{
            VIN {{ U1.1, R1.1 }}
            GND {{ U1.2, R1.2 }} @pour
        }}
        sim {{ supply VIN = dc(3.3V); op }}
    "#,
        mod_file.to_string_lossy().replace('\\', "/")
    );
    let c_fp = parse_kirch(&fp_dsl).expect("parse fine pitch");
    let st_fp = compute_stencil_audit(&c_fp);
    assert_eq!(st_fp.below_ipc7525_count, 2);
    assert!(st_fp.min_area_ratio < 0.66);
    let mut b_fp = auto_place_pcb(&c_fp, 0);
    let ev_fp = evaluate_hardware(&c_fp, &mut b_fp, false);
    assert!(
        ev_fp.drc.iter().any(|d| d.code == "DFM-PASTE" && d.message.contains("0.10mm")),
        "expected DFM-PASTE warning recommending 0.10mm stencil, got: {:?}",
        ev_fp.drc
    );

    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v2510_double_sided_3d_glb_top_and_bottom_vertices() {
    let parse_glb_y_extents = |glb: &[u8]| -> (f64, f64) {
        validate_glb_syntax(glb).expect("valid glb");
        let json_len = u32::from_le_bytes([glb[12], glb[13], glb[14], glb[15]]) as usize;
        let json_str = std::str::from_utf8(&glb[20..20 + json_len]).expect("utf8 glb json");
        let j = Json::parse(json_str).expect("parse glb json");
        let accessors = match j.get("accessors") {
            Some(Json::Array(a)) => a,
            other => panic!("expected accessors array, got {other:?}"),
        };
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for acc in accessors {
            if acc.get("type").and_then(Json::as_str) != Some("VEC3") {
                continue;
            }
            if let Some(Json::Array(mn)) = acc.get("min")
                && let Some(y) = mn.get(1).and_then(Json::as_f64)
            {
                min_y = min_y.min(y);
            }
            if let Some(Json::Array(mx)) = acc.get("max")
                && let Some(y) = mx.get(1).and_then(Json::as_f64)
            {
                max_y = max_y.max(y);
            }
        }
        (min_y, max_y)
    };

    // 1. Top-only board (1.6mm thick -> substrate spans [-0.0008m, +0.0008m])
    let top_only_dsl = r#"
        board "Top Only 3D" { size: 40mm x 26mm; thickness: 1.6mm }
        parts {
            U1: ldo_sot223 = AMS1117-3.3 @ (20mm, 13mm, 0deg)
            R1: res_0805 = 1k @ (30mm, 13mm, 0deg)
        }
        nets {
            VIN { U1.IN }
            VOUT { U1.OUT, R1.1 }
            GND { U1.GND, R1.2 } @pour
        }
        sim { supply VIN = dc(5V); op }
    "#;
    let c_top = parse_kirch(top_only_dsl).expect("parse top only");
    let b_top = auto_place_pcb(&c_top, 0);
    let glb_top = generate_pcb_glb_bytes(&c_top, &b_top);
    let (top_min_y, top_max_y) = parse_glb_y_extents(&glb_top);
    // Top LDO extrudes +1.7mm above +0.8mm => max_y > +0.0020m, no bottom components => min_y >= -0.00095m
    assert!(top_max_y > 0.0020, "expected top 3D package max_y > 2.0mm, got {top_max_y}");
    assert!(top_min_y > -0.0010, "top-only board should not extrude below -1.0mm, got {top_min_y}");

    // 2. Double-sided board with `@bottom` LDO + resistor extrudes cleanly into BOTH +Y and -Y!
    let ds_dsl = r#"
        board "Double Sided 3D" { size: 40mm x 26mm; thickness: 1.6mm }
        parts {
            U1: ldo_sot223 = AMS1117-3.3 @ (15mm, 13mm, 0deg)
            U2: ldo_sot223 = AMS1117-3.3 @ (25mm, 13mm, 0deg, bottom)
            R1: res_0805 = 1k @ (33mm, 13mm, 0deg) @bottom
        }
        nets {
            VIN { U1.IN, U2.IN }
            VOUT { U1.OUT, U2.OUT, R1.1 }
            GND { U1.GND, U2.GND, R1.2 } @pour
        }
        sim { supply VIN = dc(5V); op }
    "#;
    let c_ds = parse_kirch(ds_dsl).expect("parse double sided");
    let b_ds = auto_place_pcb(&c_ds, 0);
    let glb_ds = generate_pcb_glb_bytes(&c_ds, &b_ds);
    let (ds_min_y, ds_max_y) = parse_glb_y_extents(&glb_ds);
    // Both top (+Y > +2.0mm) AND bottom (-Y < -2.0mm) 3D component vertices present!
    assert!(ds_max_y > 0.0020, "expected top component vertices y > +2.0mm, got {ds_max_y}");
    assert!(ds_min_y < -0.0020, "expected @bottom component vertices y < -2.0mm, got {ds_min_y}");
}

#[test]
fn test_v2511_pdn_single_cap_srf_and_parallel_anti_resonance_si_pdn() {
    // 1. Single capacitor exact SRF valley: C = 100nF, ESR = 0.05 Ohm, ESL = 1.0 nH
    //    Exact f_SRF = 1 / (2*pi*sqrt(1e-7 * 1e-9)) = 15.915494 MHz, |Z(f_SRF)| = 0.0500 Ohm
    let single_cap = r#"
        board "Single Cap PDN SRF" { size: 35mm x 25mm }
        parts {
            C1: cap_0603 = 100nF (esr=0.05, esl=1nH)
        }
        nets {
            V3V3 { C1.1 }
            GND  { C1.2 } @pour
        }
        sim {
            supply V3V3 = dc(3.3V)
            pdn rail(V3V3) z_target=0.25 f_start=100kHz f_stop=100MHz points=80
        }
    "#;
    let c1 = parse_kirch(single_cap).expect("parse single cap pdn");
    let sim1 = run_all_simulations(&c1).expect("sim single cap pdn");
    assert_eq!(sim1.pdn.len(), 1);
    let p1 = &sim1.pdn[0];
    let exact_srf = 1.0 / (std::f64::consts::TAU * (100e-9_f64 * 1.0e-9_f64).sqrt());
    let srf_err_pct = ((p1.f_min_hz - exact_srf) / exact_srf).abs() * 100.0;
    let esr_err_pct = ((p1.z_min_ohm - 0.05) / 0.05).abs() * 100.0;
    assert!(
        srf_err_pct < 1.0,
        "SRF={:.1}Hz vs exact {:.1}Hz (err={srf_err_pct:.3}%)",
        p1.f_min_hz,
        exact_srf
    );
    assert!(
        esr_err_pct < 1.0,
        "Z_min(SRF)={:.6}Ohm vs ESR=0.05Ohm (err={esr_err_pct:.3}%)",
        p1.z_min_ohm
    );

    // 2. Dual parallel 10uF + 100nF low-ESR capacitors produce exact mid-band anti-resonance peak
    //    Loop inductance L_loop = L1 + L2 = 1.8 nH, C_eq = (C1*C2)/(C1+C2) = 99.01 nF
    //    Exact f_anti = 1 / (2*pi*sqrt(L_loop * C_eq)) = 11.922 MHz, exact Z_anti = |Z1 || Z2| ≈ 0.2704 Ohm
    let dual_cap = r#"
        board "Dual Cap Anti-Resonance PDN" { size: 40mm x 28mm }
        parts {
            C1: cap_0805 = 10uF (esr=0.015, esl=1.2nH)
            C2: cap_0603 = 100nF (esr=0.015, esl=0.6nH)
        }
        nets {
            V3V3 { C1.1, C2.1 }
            GND  { C1.2, C2.2 } @pour
        }
        sim {
            supply V3V3 = dc(3.3V)
            pdn rail(V3V3) z_target=0.25 f_start=100kHz f_stop=30MHz points=120
        }
    "#;
    let c2 = parse_kirch(dual_cap).expect("parse dual cap");
    let sim2 = run_all_simulations(&c2).expect("sim dual cap");
    let p2 = &sim2.pdn[0];
    assert!(
        !p2.anti_resonances.is_empty(),
        "expected anti-resonance peak between 10uF and 100nF caps"
    );
    let (f_anti, z_anti) = p2.anti_resonances[0];
    let c_eq = (10e-6_f64 * 100e-9_f64) / (10e-6_f64 + 100e-9_f64);
    let f_anti_exact = 1.0 / (std::f64::consts::TAU * (1.8e-9_f64 * c_eq).sqrt());
    assert!(
        ((f_anti - f_anti_exact) / f_anti_exact).abs() * 100.0 < 2.0 && (z_anti - 0.2704).abs() < 0.01,
        "expected anti-resonance ~{f_anti_exact:.1}Hz & ~0.2704Ohm, got ({f_anti:.1}Hz, {z_anti:.4}Ohm)"
    );
    assert!(p2.exceeds_target, "0.2704Ohm anti-resonance must exceed 0.25Ohm target");
    let diags_over = audit_pdn_impedance(&sim2);
    assert!(
        diags_over.iter().any(|d| d.code == "SI-PDN" && d.message.contains("anti-resonance")),
        "expected SI-PDN diagnostic with anti-resonance detail, got: {diags_over:?}"
    );

    // Relaxing target via v_ripple/i_step (500mV / 0.1A = 5.0 Ohm) clears SI-PDN
    let pass_dsl = dual_cap.replace("z_target=0.25", "v_ripple=500mV i_step=0.1A");
    let c_pass = parse_kirch(&pass_dsl).expect("parse pass pdn");
    let sim_pass = run_all_simulations(&c_pass).expect("sim pass pdn");
    assert!(!sim_pass.pdn[0].exceeds_target);
    assert!(audit_pdn_impedance(&sim_pass).is_empty());

    // WASM JSON serialization exposes `pdn_audit`
    let wasm_j = compile_and_simulate_json(dual_cap).expect("wasm pdn sim");
    let j = Json::parse(&wasm_j).expect("valid pdn JSON");
    let pdn_arr = match j.get("simulation").and_then(|s| s.get("pdn_audit")) {
        Some(Json::Array(a)) => a,
        other => panic!("expected pdn_audit array, got {other:?}"),
    };
    assert_eq!(pdn_arr.len(), 1);
    assert_eq!(pdn_arr[0].get("exceeds_target").and_then(Json::as_bool), Some(true));
}

#[test]
fn test_v2511_double_sided_pcb_bottom_png_and_panel_paste_gerbers() {
    let ds_dsl = r#"
        board "Double-Sided Panel & Bottom PNG" {
            size: 46mm x 30mm
            layers: 2
        }
        parts {
            U1: ldo_sot223 = AMS1117-3.3 @ (22mm, 15mm, 0deg)
            R1: res_0805 = 1k @ (34mm, 15mm, 0deg)
            C1: cap_0603 = 10uF @ (12mm, 15mm, 0deg, bottom)
            R2: res_0603 = 10k @ (30mm, 22mm, 0deg) @bottom
        }
        nets {
            VIN  { U1.IN, C1.1 } @power(width=0.5mm)
            V3V3 { U1.OUT, R1.1, R2.1 } @power(width=0.4mm)
            GND  { U1.GND, C1.2, R1.2, R2.2 } @pour
        }
        sim { supply VIN = dc(5V); op }
    "#;
    let tmp = std::env::temp_dir().join("kirch_v2511_ds_panel");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build(ds_dsl, &tmp, true).expect("build double-sided board");
    assert_eq!(out.eval.erc_errors(), 0);
    assert_eq!(out.eval.drc_errors(), 0);

    // 1. Verify silkscreen labels track `bottom` side and `pcb_bottom.png` exists with non-trivial size
    assert!(out.board.silk_labels.iter().any(|l| l.text == "C1" && l.bottom));
    assert!(out.board.silk_labels.iter().any(|l| l.text == "R2" && l.bottom));
    assert!(out.board.silk_labels.iter().any(|l| l.text == "U1" && !l.bottom));
    let bot_png = fs::read(&out.artifacts.pcb_bottom_png).expect("read pcb_bottom.png");
    assert!(bot_png.len() > 20_000 && &bot_png[0..8] == b"\x89PNG\r\n\x1a\n");

    // 2. Panelize 2x2 and verify F.Paste.gtp, B.Paste.gbp, B.SilkS.gbo & panel CPL top/bottom
    let panel_dir = tmp.join("panel_2x2");
    let cfg = kirch::panel::PanelConfig {
        cols: 2,
        rows: 2,
        rail_mm: 5.0,
        gap_mm: 0.0,
        vscore: true,
    };
    let pm = kirch::panel::export_panel_manufacturing(
        &out.circuit,
        &out.board,
        &cfg,
        &panel_dir,
        true,
    )
    .expect("export 2x2 double-sided panel");

    let fp = pm
        .gerber_files
        .iter()
        .find(|p| p.to_string_lossy().ends_with("F.Paste.gtp"))
        .expect("panel F.Paste.gtp");
    let bp = pm
        .gerber_files
        .iter()
        .find(|p| p.to_string_lossy().ends_with("B.Paste.gbp"))
        .expect("panel B.Paste.gbp");
    let bs = pm
        .gerber_files
        .iter()
        .find(|p| p.to_string_lossy().ends_with("B.SilkS.gbo"))
        .expect("panel B.SilkS.gbo");
    let fp_txt = fs::read_to_string(fp).expect("read panel F.Paste");
    let bp_txt = fs::read_to_string(bp).expect("read panel B.Paste");
    let bs_txt = fs::read_to_string(bs).expect("read panel B.SilkS");
    validate_gerber_syntax(&fp_txt).expect("valid panel F.Paste");
    validate_gerber_syntax(&bp_txt).expect("valid panel B.Paste");
    validate_gerber_syntax(&bs_txt).expect("valid panel B.SilkS");

    // 4 tiles * (4 U1 pads + 2 R1 pads) = 24 top paste flashes; 4 tiles * (2 C1 + 2 R2) = 16 bottom paste flashes
    assert_eq!(fp_txt.lines().filter(|l| l.ends_with("D03*")).count(), 24);
    assert_eq!(bp_txt.lines().filter(|l| l.ends_with("D03*")).count(), 16);

    let zip_bytes = fs::read(pm.fab_zip.as_ref().expect("panel zip")).expect("read panel zip");
    let entries = kirch::zip::validate_zip_archive(&zip_bytes).expect("valid panel zip");
    assert!(entries.iter().any(|(n, _)| n.ends_with("F.Paste.gtp")));
    assert!(entries.iter().any(|(n, _)| n.ends_with("B.Paste.gbp")));
    assert!(entries.iter().any(|(n, _)| n.ends_with("B.SilkS.gbo")));

    let cpl = fs::read_to_string(&pm.cpl_file).expect("read panel CPL");
    assert!(cpl.contains("_U1,") && cpl.contains(",top"));
    assert!(cpl.contains("_C1,") && cpl.contains(",bottom"));

    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v2512_ir_drop_exact_copper_resistance_si_irdrop_and_pdn_png() {
    // 1. Exact closed-form 1oz copper trace resistance: L=100mm, w=0.20mm, t=35um at 20°C
    let r_exact = 1.724e-8_f64 * 0.100 / (0.00020 * 0.000035);
    let r_calc = copper_trace_resistance_ohm(100.0, 0.20, 1.0, 20.0);
    assert!(
        ((r_calc - r_exact) / r_exact).abs() * 100.0 < 1e-6,
        "R_trace={r_calc:.6} vs exact {r_exact:.6}"
    );

    // 2. Real board with 5V / 1A load and thin 0.20mm x 100mm power trace -> triggers SI-IRDROP
    let dsl = r#"
        board "IR-Drop Test" {
            size: 120mm x 30mm
            layers: 2
            copper_oz: 1.0
        }
        parts {
            R1: res_1206 = 5 @ (10mm, 15mm, 0deg)
        }
        nets {
            VIN { R1.1 } @power(width=0.20mm)
            GND { R1.2 } @pour
        }
        sim {
            supply VIN = dc(5V)
            op
        }
    "#;
    let c = parse_kirch(dsl).expect("parse ir-drop board");
    let mut board = auto_place_pcb(&c, 0);
    let vin_idx = c.nets.iter().position(|n| n.name == "VIN").expect("VIN");
    board.traces.push(TraceSegment {
        net_idx: vin_idx,
        layer: CopperLayer::FCu,
        x0: 10.0,
        y0: 15.0,
        x1: 110.0,
        y1: 15.0,
        width: 0.20,
    });

    let ev_thin = evaluate_hardware(&c, &mut board, false);
    let ir = ev_thin
        .si
        .ir_drop
        .iter()
        .find(|r| r.net_name == "VIN")
        .expect("VIN IR-Drop report");
    let dt_c = ipc2221_temp_rise_c(1.0, 0.20, 1.0, false);
    let expected_r = copper_trace_resistance_ohm(100.0, 0.20, 1.0, 25.0 + dt_c);
    let expected_dv_mv = 1.0 * expected_r * 1000.0;
    let expected_ploss_mw = 1.0 * 1.0 * expected_r * 1000.0;
    assert!(((ir.resistance_ohm - expected_r) / expected_r).abs() * 100.0 < 0.5);
    assert!(((ir.voltage_drop_mv - expected_dv_mv) / expected_dv_mv).abs() * 100.0 < 0.5);
    assert!(((ir.joule_loss_mw - expected_ploss_mw) / expected_ploss_mw).abs() * 100.0 < 0.5);
    assert!(ir.exceeds_limit && ir.drop_pct > 2.0);
    assert!(
        ev_thin
            .si_diags
            .iter()
            .any(|d| d.code == "SI-IRDROP" && d.severity == Severity::Warning),
        "expected SI-IRDROP warning on thin 0.20mm power trace, got: {:?}",
        ev_thin.si_diags
    );

    // Widening trace to 3.0mm reduces IR drop well below 2% and clears SI-IRDROP
    board.traces[0].width = 3.0;
    let ev_wide = evaluate_hardware(&c, &mut board, false);
    let ir_w = ev_wide
        .si
        .ir_drop
        .iter()
        .find(|r| r.net_name == "VIN")
        .expect("VIN wide IR-Drop report");
    assert!(!ir_w.exceeds_limit && ir_w.drop_pct < 1.0);
    assert!(
        !ev_wide.si_diags.iter().any(|d| d.code == "SI-IRDROP"),
        "wide 3.0mm trace must clear SI-IRDROP: {:?}",
        ev_wide.si_diags
    );

    // 3. `pdn_impedance.png` generated cleanly during full build + `ir_drop` present in WASM JSON
    let pdn_dsl = r#"
        board "PDN Plot Board" { size: 40mm x 28mm }
        parts {
            C1: cap_0805 = 10uF (esr=0.015, esl=1.2nH)
            C2: cap_0603 = 100nF (esr=0.015, esl=0.6nH)
            R1: res_0805 = 100
        }
        nets {
            V3V3 { C1.1, C2.1, R1.1 } @power(width=0.5mm)
            GND  { C1.2, C2.2, R1.2 } @pour
        }
        sim {
            supply V3V3 = dc(3.3V)
            op
            pdn rail(V3V3) z_target=0.25 f_start=100kHz f_stop=30MHz points=80
        }
    "#;
    let tmp = std::env::temp_dir().join("kirch_v2512_pdn_png");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build(pdn_dsl, &tmp, true).expect("build pdn plot board");
    assert_eq!(out.artifacts.pdn_pngs.len(), 1);
    let png = fs::read(&out.artifacts.pdn_pngs[0]).expect("read pdn_impedance.png");
    assert!(png.len() > 10_000 && &png[0..8] == b"\x89PNG\r\n\x1a\n");

    let wasm_ev = evaluate_dsl_json(pdn_dsl, false).expect("wasm evaluate_dsl_json");
    let wj = Json::parse(&wasm_ev).expect("valid eval JSON");
    assert!(
        wj.get("signal_integrity")
            .and_then(|s| s.get("ir_drop"))
            .is_some(),
        "expected signal_integrity.ir_drop in WASM JSON"
    );
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v2512_ipc2221b_hv_clearance_drc_hv_and_low_voltage_zero_false_alarms() {
    // 1. Exact IPC-2221B Table 6-1 verification
    assert!((ipc2221b_min_clearance_mm(12.0) - 0.10).abs() < 1e-9);
    assert!((ipc2221b_min_clearance_mm(50.0) - 0.13).abs() < 1e-9);
    assert!((ipc2221b_min_clearance_mm(150.0) - 0.40).abs() < 1e-9);
    assert!((ipc2221b_min_clearance_mm(200.0) - 0.80).abs() < 1e-9);
    assert!((ipc2221b_min_clearance_mm(400.0) - 1.50).abs() < 1e-9);
    assert!((ipc2221b_min_clearance_mm(600.0) - 1.805).abs() < 1e-6);

    // 2. 200V HV net vs GND trace at 0.25mm gap: passes normal 0.15mm DRC, triggers DRC-HV (requires 0.80mm)!
    let hv_dsl = r#"
        board "200V HV Clearance Test" {
            size: 50mm x 30mm
            layers: 2
            rules {
                trace: 0.25mm
                clearance: 0.15mm
            }
        }
        parts {
            R1: res_1206 = 100k @ (10mm, 15mm, 0deg)
            R2: res_1206 = 100k @ (40mm, 15mm, 0deg)
        }
        nets {
            HV  { R1.1, R2.1 }
            GND { R1.2, R2.2 }
        }
        sim {
            supply HV = dc(200V)
            op
        }
    "#;
    let c = parse_kirch(hv_dsl).expect("parse hv board");
    let mut board = auto_place_pcb(&c, 0);
    let hv_idx = c.nets.iter().position(|n| n.name == "HV").expect("HV");
    let gnd_idx = c.nets.iter().position(|n| n.name == "GND").expect("GND");

    // Two parallel F.Cu traces (w=0.25mm, center spacing=0.50mm => edge-to-edge gap = 0.25mm > 0.15mm, < 0.80mm)
    board.traces.push(TraceSegment {
        net_idx: hv_idx,
        layer: CopperLayer::FCu,
        x0: 16.0,
        y0: 10.0,
        x1: 34.0,
        y1: 10.0,
        width: 0.25,
    });
    board.traces.push(TraceSegment {
        net_idx: gnd_idx,
        layer: CopperLayer::FCu,
        x0: 16.0,
        y0: 10.50,
        x1: 34.0,
        y1: 10.50,
        width: 0.25,
    });

    // Normal geometric DRC passes 0.25mm gap (since base clearance rule is 0.15mm)
    let geom_drc = run_drc(&c, &board);
    assert!(
        !geom_drc.iter().any(|d| d.code == "DRC-001"),
        "0.25mm gap should pass nominal 0.15mm DRC-001: {geom_drc:?}"
    );

    // Voltage-aware evaluate_hardware MUST flag DRC-HV requiring 0.80mm!
    let ev_bad = evaluate_hardware(&c, &mut board, false);
    assert!(
        ev_bad.drc.iter().any(|d| {
            d.code == "DRC-HV"
                && d.severity == Severity::Error
                && d.message.contains("0.80mm")
        }),
        "expected DRC-HV error requiring 0.80mm for 200V, got: {:?}",
        ev_bad.drc
    );

    // Increase edge-to-edge gap to 1.00mm (center spacing = 1.25mm) -> DRC-HV clears cleanly!
    board.traces[1].y0 = 11.25;
    board.traces[1].y1 = 11.25;
    let ev_ok = evaluate_hardware(&c, &mut board, false);
    assert!(
        !ev_ok.drc.iter().any(|d| d.code == "DRC-HV"),
        "1.00mm gap must clear DRC-HV: {:?}",
        ev_ok.drc
    );

    // 3. All 5 built-in low-voltage example boards must produce 0 DRC-HV false alarms
    for path in [
        "examples/01_usbc_ldo.kirch",
        "examples/02_sallen_key_lpf.kirch",
        "examples/03_rp2040_i2c_devboard.kirch",
        "examples/04_esp32_4layer_iot.kirch",
        "examples/05_buck_dcdc_converter.kirch",
    ] {
        let src = fs::read_to_string(path).expect("read example");
        let ec = parse_kirch(&src).expect("parse example");
        let mut eb = auto_place_pcb(&ec, 0);
        route_pcb(&ec, &mut eb, 8);
        let ev = evaluate_hardware(&ec, &mut eb, false);
        assert!(
            !ev.drc.iter().any(|d| d.code == "DRC-HV"),
            "low-voltage {path} had false DRC-HV: {:?}",
            ev.drc
        );
    }
}

#[test]
fn test_v2513_cam_drc_011_annular_ring_012_mask_dam_and_013_acid_trap() {
    // 1. DRC-011 (Annular Ring) & DRC-013 (Acid Trap < 60 deg)
    let base_dsl = r#"
        board "CAM DRC Audit" {
            size: 40mm x 30mm
            layers: 2
        }
        parts {
            R1: res_0805 = 1k @ (10mm, 15mm, 0deg)
            R2: res_0805 = 1k @ (30mm, 15mm, 0deg)
        }
        nets {
            SIG { R1.1, R2.1 }
            GND { R1.2, R2.2 }
        }
    "#;
    let c = parse_kirch(base_dsl).expect("parse CAM board");
    let mut board = auto_place_pcb(&c, 0);
    let sig_idx = c.nets.iter().position(|n| n.name == "SIG").expect("SIG net");

    // Inject under-spec via: size=0.44mm, drill=0.30mm => annular ring = 0.07mm (< 0.10mm)
    board.vias.push(Via {
        net_idx: sig_idx,
        x: 20.0,
        y: 8.0,
        drill: 0.30,
        size: 0.44,
    });

    // Inject 35-degree acute acid-trap corner on SIG (F.Cu)
    let ang = 35.0_f64.to_radians();
    board.traces.push(TraceSegment {
        net_idx: sig_idx,
        layer: CopperLayer::FCu,
        x0: 15.0,
        y0: 22.0,
        x1: 25.0,
        y1: 22.0,
        width: 0.25,
    });
    board.traces.push(TraceSegment {
        net_idx: sig_idx,
        layer: CopperLayer::FCu,
        x0: 15.0,
        y0: 22.0,
        x1: 15.0 + 10.0 * ang.cos(),
        y1: 22.0 + 10.0 * ang.sin(),
        width: 0.25,
    });

    let diags = run_drc(&c, &board);
    assert!(
        diags.iter().any(|d| d.code == "DRC-011" && d.severity == Severity::Error && d.message.contains("0.070mm")),
        "expected DRC-011 annular ring error, got: {diags:?}"
    );
    assert!(
        diags.iter().any(|d| d.code == "DRC-013" && d.severity == Severity::Warning && d.message.contains("35.0")),
        "expected DRC-013 35.0 deg acid-trap warning, got: {diags:?}"
    );

    // Fix via annular ring (0.60mm => 0.15mm) and open trace angle to 135 deg -> both clear!
    board.vias[0].size = 0.60;
    let ok_ang = 135.0_f64.to_radians();
    board.traces[1].x1 = 15.0 + 10.0 * ok_ang.cos();
    board.traces[1].y1 = 22.0 + 10.0 * ok_ang.sin();

    let fixed = run_drc(&c, &board);
    assert!(
        !fixed.iter().any(|d| d.code == "DRC-011" || d.code == "DRC-013"),
        "expected DRC-011 & DRC-013 cleared after fix, got: {fixed:?}"
    );

    // Verify DFM summary reports exact min_annular_ring_mm = 0.150mm
    let dfm = analyze_dfm(&c, Some(&board), 10);
    let ar = dfm.min_annular_ring_mm.expect("min_annular_ring_mm");
    assert!((ar - 0.15).abs() < 1e-6, "expected 0.15mm annular ring, got {ar}");

    // 2. DRC-012 (Solder Mask Dam / Sliver) via fine-pitch .kicad_mod SMD pads
    let tmp = std::env::temp_dir().join("kirch_v2513_mask_dam");
    let _ = fs::remove_dir_all(&tmp);
    fs::create_dir_all(&tmp).expect("mkdir");

    // Case A: pitch=0.34mm, pad width=0.20mm => pad_gap=0.14mm => dam = 0.14 - 0.10 = 0.04mm (sliver < 0.08mm)
    let sliver_mod = r#"(footprint "FINE_SLIVER"
      (pad "1" smd rect (at -0.17 0) (size 0.20 0.80) (layers "F.Cu" "F.Paste" "F.Mask"))
      (pad "2" smd rect (at 0.17 0) (size 0.20 0.80) (layers "F.Cu" "F.Paste" "F.Mask"))
    )"#;
    let sliver_path = tmp.join("sliver.kicad_mod");
    fs::write(&sliver_path, sliver_mod).expect("write sliver mod");

    let sliver_dsl = format!(
        r#"
        board "Mask Sliver Test" {{ size: 30mm x 20mm }}
        parts {{
            U1: footprint("{}") = FINE @ (15mm, 10mm, 0deg)
        }}
        nets {{
            N1 {{ U1.1 }}
            N2 {{ U1.2 }}
        }}
        "#,
        sliver_path.display().to_string().replace('\\', "/")
    );
    let c_sliv = parse_kirch(&sliver_dsl).expect("parse sliver dsl");
    let b_sliv = auto_place_pcb(&c_sliv, 0);
    let d_sliv = run_drc(&c_sliv, &b_sliv);
    assert!(
        d_sliv.iter().any(|d| d.code == "DRC-012" && d.severity == Severity::Warning && d.message.contains("0.040mm")),
        "expected DRC-012 mask sliver warning (0.040mm), got: {d_sliv:?}"
    );
    let dfm_sliv = analyze_dfm(&c_sliv, Some(&b_sliv), 10);
    assert!((dfm_sliv.min_mask_dam_mm.expect("min_mask_dam_mm") - 0.04).abs() < 1e-4);

    // Case B: widen pitch to 0.44mm => pad_gap=0.24mm => dam = 0.14mm (>= 0.08mm) -> clears DRC-012!
    let wide_mod = r#"(footprint "WIDE_DAM"
      (pad "1" smd rect (at -0.22 0) (size 0.20 0.80) (layers "F.Cu" "F.Paste" "F.Mask"))
      (pad "2" smd rect (at 0.22 0) (size 0.20 0.80) (layers "F.Cu" "F.Paste" "F.Mask"))
    )"#;
    let wide_path = tmp.join("wide.kicad_mod");
    fs::write(&wide_path, wide_mod).expect("write wide mod");
    let wide_dsl = format!(
        r#"
        board "Mask OK Test" {{ size: 30mm x 20mm }}
        parts {{
            U1: footprint("{}") = WIDE @ (15mm, 10mm, 0deg)
        }}
        nets {{
            N1 {{ U1.1 }}
            N2 {{ U1.2 }}
        }}
        "#,
        wide_path.display().to_string().replace('\\', "/")
    );
    let c_wide = parse_kirch(&wide_dsl).expect("parse wide dsl");
    let b_wide = auto_place_pcb(&c_wide, 0);
    let d_wide = run_drc(&c_wide, &b_wide);
    assert!(
        !d_wide.iter().any(|d| d.code == "DRC-012"),
        "0.14mm mask dam must clear DRC-012, got: {d_wide:?}"
    );
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v2513_cam_drc_zero_false_alarms_and_dfm_json_fields() {
    // All 5 built-in showcase boards must report ZERO DRC-011 / DRC-012 / DRC-013 false alarms
    for path in [
        "examples/01_usbc_ldo.kirch",
        "examples/02_sallen_key_lpf.kirch",
        "examples/03_rp2040_i2c_devboard.kirch",
        "examples/04_esp32_4layer_iot.kirch",
        "examples/05_buck_dcdc_converter.kirch",
    ] {
        let src = fs::read_to_string(path).expect("read example");
        let ec = parse_kirch(&src).expect("parse example");
        let mut eb = auto_place_pcb(&ec, 0);
        route_pcb(&ec, &mut eb, 8);
        let ev = evaluate_hardware(&ec, &mut eb, false);
        assert!(
            !ev.drc.iter().any(|d| matches!(d.code.as_str(), "DRC-011" | "DRC-012" | "DRC-013")),
            "{path} had false CAM DRC: {:?}",
            ev.drc
        );
    }

    // Verify WASM evaluate_dsl_json exposes min_annular_ring_mm & min_mask_dam_mm in dfm_summary
    let src = fs::read_to_string("examples/01_usbc_ldo.kirch").expect("read ldo");
    let ev_str = evaluate_dsl_json(&src, false).expect("evaluate_dsl_json");
    let j = Json::parse(&ev_str).expect("parse eval JSON");
    let dfm = j.get("dfm_summary").expect("dfm_summary");
    let ar = dfm.get("min_annular_ring_mm").and_then(Json::as_f64).expect("min_annular_ring_mm");
    let dam = dfm.get("min_mask_dam_mm").and_then(Json::as_f64).expect("min_mask_dam_mm");
    assert!(ar >= 0.10, "expected built-in board annular ring >= 0.10mm, got {ar}");
    assert!(dam >= 0.08, "expected built-in board mask dam >= 0.08mm, got {dam}");
}

#[test]
fn test_v2514_component_derating_resistor_power_capacitor_voltage_and_examples() {
    // 1. 0402 resistor (62.5 mW rated) across 5V / 250Ω => 100 mW (160%) -> DERATE-001 Error
    let r_bad_dsl = r#"
        board "Resistor Overload" { size: 35mm x 24mm }
        parts {
            R1: res_0402 = 250
        }
        nets {
            V5  { R1.1 }
            GND { R1.2 } @pour
        }
        sim {
            supply V5 = dc(5V)
            op
        }
    "#;
    let c_bad = parse_kirch(r_bad_dsl).expect("parse r_bad");
    let mut b_bad = auto_place_pcb(&c_bad, 0);
    let ev_bad = evaluate_hardware(&c_bad, &mut b_bad, false);
    assert!(
        ev_bad.thermal.iter().any(|d| d.code == "DERATE-001" && d.severity == Severity::Error),
        "expected DERATE-001 Error on overloaded 0402 resistor, got: {:?}",
        ev_bad.thermal
    );
    assert!(!ev_bad.derating.compliant);
    assert!((ev_bad.derating.worst_stress_pct - 160.0).abs() < 1.0);

    // Upgrade to 1206 (250 mW rated => 40% stress) -> DERATE-001 clears cleanly
    let r_ok_dsl = r_bad_dsl.replace("res_0402", "res_1206");
    let c_ok = parse_kirch(&r_ok_dsl).expect("parse r_ok");
    let mut b_ok = auto_place_pcb(&c_ok, 0);
    let ev_ok = evaluate_hardware(&c_ok, &mut b_ok, false);
    assert!(
        !ev_ok.thermal.iter().any(|d| d.code == "DERATE-001"),
        "1206 resistor at 40% must clear DERATE-001: {:?}",
        ev_ok.thermal
    );
    assert!(ev_ok.derating.compliant && (ev_ok.derating.worst_stress_pct - 40.0).abs() < 1.0);

    // 2. Capacitor voltage derating: 10V rated MLCC at 9V (90% -> Warning) vs 12V (120% -> Error)
    let cap_warn_dsl = r#"
        board "Cap Derating" { size: 35mm x 24mm }
        parts {
            C1: cap_0603 = 1uF (v_rated=10V)
            R1: res_0805 = 10k
        }
        nets {
            VIN { C1.1, R1.1 }
            GND { C1.2, R1.2 } @pour
        }
        sim {
            supply VIN = dc(9V)
            op
        }
    "#;
    let c_cw = parse_kirch(cap_warn_dsl).expect("parse cap warn");
    let mut b_cw = auto_place_pcb(&c_cw, 0);
    let ev_cw = evaluate_hardware(&c_cw, &mut b_cw, false);
    assert!(
        ev_cw.thermal.iter().any(|d| d.code == "DERATE-001" && d.severity == Severity::Warning),
        "expected DERATE-001 Warning at 90% capacitor voltage, got: {:?}",
        ev_cw.thermal
    );

    let cap_err_dsl = cap_warn_dsl.replace("dc(9V)", "dc(12V)");
    let c_ce = parse_kirch(&cap_err_dsl).expect("parse cap err");
    let mut b_ce = auto_place_pcb(&c_ce, 0);
    let ev_ce = evaluate_hardware(&c_ce, &mut b_ce, false);
    assert!(
        ev_ce.thermal.iter().any(|d| d.code == "DERATE-001" && d.severity == Severity::Error),
        "expected DERATE-001 Error at 120% capacitor voltage, got: {:?}",
        ev_ce.thermal
    );

    // Verify structured `derating` JSON in WASM evaluate_dsl_json
    let wasm_str = evaluate_dsl_json(&cap_err_dsl, false).expect("wasm evaluate");
    let wj = Json::parse(&wasm_str).expect("valid JSON");
    let dj = wj.get("derating").expect("derating field");
    assert_eq!(dj.get("compliant").and_then(Json::as_bool), Some(false));
    assert_eq!(dj.get("worst_designator").and_then(Json::as_str), Some("C1"));

    // 3. All 5 built-in showcase boards must have ZERO DERATE-001 false alarms (including transient peaks)
    for path in [
        "examples/01_usbc_ldo.kirch",
        "examples/02_sallen_key_lpf.kirch",
        "examples/03_rp2040_i2c_devboard.kirch",
        "examples/04_esp32_4layer_iot.kirch",
        "examples/05_buck_dcdc_converter.kirch",
    ] {
        let src = fs::read_to_string(path).expect("read example");
        let ec = parse_kirch(&src).expect("parse example");
        let sim = run_all_simulations(&ec).expect("sim example");
        let mut eb = auto_place_pcb(&ec, 0);
        route_pcb(&ec, &mut eb, 8);
        let mut ev = evaluate_hardware(&ec, &mut eb, false);
        refresh_derating_with_sim(&ec, &sim, &mut ev);
        assert!(
            !ev.thermal.iter().any(|d| d.code == "DERATE-001"),
            "{path} triggered false DERATE-001: {:?}",
            ev.thermal
        );
    }
}

#[test]
fn test_v2514_drc_014_silk_over_pad_and_dead_copper_island_pruning() {
    let dsl = r#"
        board "Silk & Dead Copper Audit" {
            size: 50mm x 36mm
            layers: 2
        }
        parts {
            R1: res_0805 = 1k @ (8mm, 18mm, 0deg)
            R2: res_0805 = 1k @ (42mm, 18mm, 0deg)
        }
        nets {
            SIG { R1.1, R2.1 }
            GND { R1.2, R2.2 } @pour
        }
    "#;
    let c = parse_kirch(dsl).expect("parse board");
    let mut board = auto_place_pcb(&c, 0);
    let sig_idx = c.nets.iter().position(|n| n.name == "SIG").expect("SIG");
    let gnd_idx = c.nets.iter().position(|n| n.name == "GND").expect("GND");

    // 1. DRC-014 Silk-over-Pad: place label directly on top of R1.1 SMD pad
    let pad0 = &board.pads[0];
    board.silk_labels.push(SilkLabel {
        part_idx: 0,
        text: "R1".to_string(),
        x: pad0.x,
        y: pad0.y,
        height_mm: 1.05,
        rot_deg: 0.0,
        bottom: false,
    });
    let d_silk = run_drc(&c, &board);
    assert!(
        d_silk.iter().any(|d| d.code == "DRC-014" && d.severity == Severity::Warning),
        "expected DRC-014 silk-over-pad warning, got: {d_silk:?}"
    );

    // Move silkscreen away via auto-placer -> DRC-014 clears cleanly!
    place_silkscreen_labels(&c, &mut board);
    let d_silk_ok = run_drc(&c, &board);
    assert!(
        !d_silk_ok.iter().any(|d| d.code == "DRC-014"),
        "re-placed silkscreen must clear DRC-014: {d_silk_ok:?}"
    );

    // 2. Dead copper island connectivity audit (DRC-015) & automatic BFS pruning:
    // Enclose a large 12x12mm square (20..32mm, 12..24mm) completely inside a closed ring of SIG traces on F.Cu
    for &(x0, y0, x1, y1) in &[
        (20.0, 12.0, 32.0, 12.0),
        (32.0, 12.0, 32.0, 24.0),
        (32.0, 24.0, 20.0, 24.0),
        (20.0, 24.0, 20.0, 12.0),
    ] {
        board.traces.push(TraceSegment {
            net_idx: sig_idx,
            layer: CopperLayer::FCu,
            x0,
            y0,
            x1,
            y1,
            width: 0.40,
        });
    }

    // First verify unpruned floating pour triggers DRC-015
    let cols = 250usize;
    let rows = 180usize;
    let mut raw_cells = vec![false; cols * rows];
    // Connected block touching R1.2 GND pad + isolated floating island inside (22..30mm, 14..22mm)
    for y in 70..110 {
        for x in 30..60 {
            raw_cells[y * cols + x] = true;
        }
        for x in 115..145 {
            raw_cells[y * cols + x] = true;
        }
    }
    board.pours.push(CopperPour {
        net_idx: gnd_idx,
        layer: CopperLayer::FCu,
        resolution_mm: 0.20,
        cols,
        rows,
        cells: raw_cells,
        thermal_spokes: Vec::new(),
        dead_islands_removed: 0,
    });
    assert_eq!(count_floating_copper_islands(&board, &board.pours[0]), 1);
    let d_float = run_drc(&c, &board);
    assert!(
        d_float.iter().any(|d| d.code == "DRC-015" && d.severity == Severity::Warning),
        "expected DRC-015 on unpruned floating copper island, got: {d_float:?}"
    );

    // Run `generate_copper_pours`: the large trapped 12x12mm island (~3000 cells >> 62 min area) MUST be pruned because it has no GND anchor!
    generate_copper_pours(&c, &mut board);
    let fcu_pour = board
        .pours
        .iter()
        .find(|p| p.layer == CopperLayer::FCu)
        .expect("F.Cu pour");
    assert!(
        fcu_pour.dead_islands_removed >= 1,
        "expected trapped floating island to be pruned, got dead_islands_removed={}",
        fcu_pour.dead_islands_removed
    );
    // Center of enclosed box (26mm, 18mm) => col=130, row=90 must be empty copper!
    assert!(
        !fcu_pour.cells[90 * fcu_pour.cols + 130],
        "center of trapped dead copper island must be removed"
    );
    assert_eq!(count_floating_copper_islands(&board, fcu_pour), 0);
    let d_pruned = run_drc(&c, &board);
    assert!(
        !d_pruned.iter().any(|d| d.code == "DRC-015"),
        "pruned pour must clear DRC-015: {d_pruned:?}"
    );

    // Verify DFM summary reports `dead_copper_islands_removed >= 1`
    let dfm = analyze_dfm(&c, Some(&board), 10);
    assert!(dfm.dead_copper_islands_removed >= 1);
}

#[test]
fn test_v2515_transient_step_response_rc_rise_time_rlc_overshoot_and_assertions() {
    // 1. First-order RC step: R=1k, C=100nF => tau=100us, exact t_r = ln(9)*RC = 219.722us, t_s(2%) = ln(50)*RC = 391.202us
    let rc_dsl = r#"
        board "RC Step Response" { size: 36mm x 24mm }
        parts {
            R1: res_0603 = 1k
            C1: cap_0603 = 100nF
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, C1.1 }
            GND  { C1.2 } @pour
        }
        sim {
            supply VIN = step(v1=0V, v2=5V, at=0s, rise=10ns)
            tran 0s..1.2ms step 2us uic probe(VOUT)
            assert tran rise_time(VOUT) < 250us
            assert tran overshoot(VOUT) < 1%
            assert tran settling_time(VOUT) < 450us
        }
    "#;
    let c_rc = parse_kirch(rc_dsl).expect("parse RC step");
    let sim_rc = run_all_simulations(&c_rc).expect("sim RC step");
    let st_rc = sim_rc.transients[0].stats.get("VOUT").expect("VOUT stats");
    let tr_exact = 9.0_f64.ln() * 1000.0 * 100e-9; // 219.722us
    let ts_exact = 50.0_f64.ln() * 1000.0 * 100e-9; // 391.202us
    let tr_sim = st_rc.rise_time_s.expect("rise_time_s");
    let os_sim = st_rc.overshoot_pct.expect("overshoot_pct");
    let ts_sim = st_rc.settling_time_s.expect("settling_time_s");
    let tr_err = ((tr_sim - tr_exact) / tr_exact).abs();
    let ts_err = ((ts_sim - ts_exact) / ts_exact).abs();
    assert!(
        tr_err < 0.015,
        "RC rise_time err {:.2}% (sim={:.3}us vs exact={:.3}us)",
        tr_err * 100.0,
        tr_sim * 1e6,
        tr_exact * 1e6
    );
    assert!(os_sim < 0.2, "RC overshoot must be ~0%, got {os_sim:.3}%");
    assert!(
        ts_err < 0.02,
        "RC 2% settling_time err {:.2}% (sim={:.3}us vs exact={:.3}us)",
        ts_err * 100.0,
        ts_sim * 1e6,
        ts_exact * 1e6
    );
    assert_eq!(sim_rc.assertions.len(), 3);
    assert!(sim_rc.assertions.iter().all(|a| a.passed), "all RC assertions must pass: {:?}", sim_rc.assertions);

    // 2. Underdamped 2nd-order RLC step: L=1mH, C=10uF, R=5Ω => zeta=0.25, exact %OS = 100*exp(-pi*0.25/sqrt(1-0.25^2)) = 44.4344%
    let rlc_dsl = r#"
        board "RLC Underdamped Step" { size: 40mm x 26mm }
        parts {
            R1: res_1206 = 5
            L1: ind_1210 = 1mH
            C1: cap_0805 = 10uF
        }
        nets {
            VIN  { R1.1 }
            N1   { R1.2, L1.1 }
            VOUT { L1.2, C1.1 }
            GND  { C1.2 } @pour
        }
        sim {
            supply VIN = step(v1=0V, v2=5V, at=0s, rise=10ns)
            tran 0s..3.5ms step 4us uic probe(VOUT)
            assert overshoot(VOUT) < 10
            assert tran overshoot(VOUT) < 50%
        }
    "#;
    let c_rlc = parse_kirch(rlc_dsl).expect("parse RLC step");
    let sim_rlc = run_all_simulations(&c_rlc).expect("sim RLC step");
    let st_rlc = sim_rlc.transients[0].stats.get("VOUT").expect("RLC VOUT stats");
    let zeta = 0.25_f64;
    let os_exact = 100.0 * (-std::f64::consts::PI * zeta / (1.0 - zeta * zeta).sqrt()).exp(); // 44.4344%
    let os_rlc = st_rlc.overshoot_pct.expect("RLC overshoot_pct");
    let os_err = ((os_rlc - os_exact) / os_exact).abs();
    assert!(
        os_err < 0.02,
        "RLC overshoot err {:.2}% (sim={os_rlc:.2}% vs exact={os_exact:.2}%)",
        os_err * 100.0
    );
    assert!(st_rlc.settling_time_s.is_some_and(|ts| ts > 0.8e-3 && ts < 2.2e-3));
    assert_eq!(sim_rlc.assertions.len(), 2);
    assert!(!sim_rlc.assertions[0].passed, "overshoot < 10% must FAIL for 44.4% underdamped RLC");
    assert!(sim_rlc.assertions[1].passed, "overshoot < 50% must PASS for 44.4% underdamped RLC");

    // 3. Verify JSON & WASM serialization expose step-response fields
    let wasm_str = compile_and_simulate_json(rc_dsl).expect("wasm sim json");
    let wj = Json::parse(&wasm_str).expect("valid JSON");
    let vout_j = wj
        .get("simulation")
        .and_then(|s| s.get("transient"))
        .and_then(|t| match t { Json::Array(a) => a.first(), _ => None })
        .and_then(|t0| t0.get("channels"))
        .and_then(|ch| ch.get("VOUT"))
        .expect("VOUT channel JSON");
    assert!(vout_j.get("rise_time_s").and_then(Json::as_f64).is_some());
    assert!(vout_j.get("overshoot_pct").and_then(Json::as_f64).is_some());
    assert!(vout_j.get("settling_time_s").and_then(Json::as_f64).is_some());
}

#[test]
fn test_v2515_rounded_corner_board_and_mounting_holes_full_pipeline() {
    let dsl = r#"
        board "Rounded Enclosure Board" {
            size: 56mm x 38mm
            layers: 2
            mask: blue
            corner_radius: 2.5mm
            mounting_hole (4.5mm, 4.5mm) drill=3.2mm pad=5.8mm net=GND
            mounting_hole (51.5mm, 4.5mm) drill=3.2mm pad=5.8mm net=GND
            mounting_hole (4.5mm, 33.5mm) drill=3.2mm
            mounting_hole (28mm, 19mm) drill=3.2mm
        }
        parts {
            R1: res_0805 = 1k @ (14mm, 19mm, 0deg)
            R2: res_0805 = 1k @ (42mm, 19mm, 0deg)
            C1: cap_0805 = 100nF @ (42mm, 12mm, 0deg)
        }
        nets {
            SIG { R1.1, R2.1, C1.1 }
            GND { R1.2, R2.2, C1.2 } @pour
        }
        sim {
            supply SIG = dc(3.3V)
            op
        }
    "#;

    let tmp = std::env::temp_dir().join("kirch_v2515_rounded_mh");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build_opts(dsl, None, &tmp, true, false, true).expect("build rounded mh board");
    assert_eq!(out.eval.erc_errors(), 0);
    assert_eq!(out.eval.drc_errors(), 0, "unexpected DRC errors: {:?}", out.eval.drc);
    assert_eq!(out.board.airwires.len(), 0);
    assert_eq!(out.board.mounting_holes.len(), 4);

    // 1. Edge.Cuts Gerber has valid RS-274X syntax + circular corner arcs (G75* + G03*)
    let edge_path = out
        .artifacts
        .export
        .gerber_files
        .iter()
        .find(|p| p.to_string_lossy().contains("Edge.Cuts"))
        .expect("Edge.Cuts gerber");
    let edge_txt = fs::read_to_string(edge_path).expect("read Edge.Cuts");
    validate_gerber_syntax(&edge_txt).expect("valid rounded Edge.Cuts Gerber");
    assert!(edge_txt.contains("G75*") && edge_txt.contains("G03*"), "expected circular arc commands in Edge.Cuts:\n{edge_txt}");

    // 2. Excellon drill file contains 3.2000mm mounting hole tool & all 4 coordinates
    let drl_txt = fs::read_to_string(&out.artifacts.export.drill_file).expect("read .drl");
    validate_excellon_syntax(&drl_txt).expect("valid Excellon .drl");
    assert!(drl_txt.contains("C3.2000"), "missing 3.2mm mounting drill tool:\n{drl_txt}");
    assert!(drl_txt.contains("X28.0000Y19.0000"), "missing center mounting hole coord:\n{drl_txt}");

    // 3. F.Cu & F.Mask flash PTH 5.8mm pad, F.Paste excludes mounting holes
    let fcu_path = out.artifacts.export.gerber_files.iter().find(|p| p.to_string_lossy().contains("F.Cu")).expect("F.Cu");
    let fmask_path = out.artifacts.export.gerber_files.iter().find(|p| p.to_string_lossy().contains("F.Mask")).expect("F.Mask");
    let fpaste_path = out.artifacts.export.gerber_files.iter().find(|p| p.to_string_lossy().contains("F.Paste")).expect("F.Paste");
    let fcu_txt = fs::read_to_string(fcu_path).expect("read F.Cu");
    let fmask_txt = fs::read_to_string(fmask_path).expect("read F.Mask");
    let fpaste_txt = fs::read_to_string(fpaste_path).expect("read F.Paste");
    assert!(fcu_txt.contains("C,5.800000"), "expected 5.8mm PTH pad on F.Cu");
    assert!(fmask_txt.contains("C,5.900000"), "expected 5.9mm soldermask opening on F.Mask");
    assert!(!fpaste_txt.contains("C,5."), "F.Paste must NOT flash mounting hole pads");

    // 4. Center NPTH mounting hole at (28, 19) is cleared from copper pour & avoided by all SIG traces
    let fcu_pour = out.board.pours.iter().find(|p| p.layer == CopperLayer::FCu).expect("F.Cu pour");
    let mc = (28.0 / fcu_pour.resolution_mm) as usize;
    let mr = (19.0 / fcu_pour.resolution_mm) as usize;
    assert!(!fcu_pour.cells[mr * fcu_pour.cols + mc], "NPTH mounting hole center must have no copper pour");

    // 5. Assembly SVG has rounded corner rx="2.50" + mounting-hole elements, 3D GLB & 2D PNG valid
    let asm_svg = fs::read_to_string(&out.artifacts.export.assembly_top_svg).expect("read assembly_top.svg");
    assert!(asm_svg.contains("rx=\"2.50\""), "assembly SVG missing rounded corner rx=2.50");
    assert_eq!(asm_svg.matches("class=\"mounting-hole\"").count(), 4);
    validate_glb_syntax(&fs::read(&out.artifacts.export.model_3d_glb).expect("read glb")).expect("valid 3D GLB");
    let png = fs::read(&out.artifacts.pcb_top_png).expect("read pcb_top.png");
    assert!(png.len() > 10_000 && &png[0..8] == b"\x89PNG\r\n\x1a\n");

    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v2516_small_signal_zin_zout_and_psrr_analytical_accuracy() {
    let fc = 1.0 / (2.0 * std::f64::consts::PI * 1000.0 * 100e-9); // 1591.5494 Hz
    let f10 = 10.0 * fc; // 15915.494 Hz
    let dsl = format!(
        r#"
        board "RC Impedance & PSRR" {{ size: 36mm x 24mm }}
        parts {{
            R1: res_0603 = 1k
            C1: cap_0603 = 100nF
        }}
        nets {{
            VCC  {{ R1.1 }}
            VOUT {{ R1.2, C1.1 }}
            GND  {{ C1.2 }} @pour
        }}
        sim {{
            supply VCC = dc(5V)
            op
            zout node(VOUT) f_start=10Hz f_stop={fc:.4}Hz points=21
            zin node(VCC) f_start=100Hz f_stop=100kHz points=21
            psrr supply(VCC) output(VOUT) min_db=18 f_start={f10:.4}Hz f_stop={:.4}Hz points=11
            psrr supply(VCC) output(VOUT) min_db=25 f_start={f10:.4}Hz f_stop={:.4}Hz points=11
        }}
        "#,
        f10 * 10.0,
        f10 * 10.0
    );

    let c = parse_kirch(&dsl).expect("parse zin/zout/psrr");
    let sim = run_all_simulations(&c).expect("run zin/zout/psrr");
    assert_eq!(sim.impedances.len(), 2);
    assert_eq!(sim.psrr.len(), 2);

    // 1. Z_out at DC (10 Hz) ≈ R = 1000Ω (< 0.5%) and at f_c ≈ R / sqrt(2) = 707.107Ω (< 0.5%)
    let zout = &sim.impedances[0];
    assert!(!zout.is_input && zout.node_net == "VOUT");
    let err_dc = ((zout.z_low_ohm - 1000.0) / 1000.0).abs();
    let z_fc_exact = 1000.0 / std::f64::consts::SQRT_2;
    let err_fc = ((zout.z_high_ohm - z_fc_exact) / z_fc_exact).abs();
    assert!(err_dc < 0.005, "Zout DC err {:.3}% (got {:.2}Ω)", err_dc * 100.0, zout.z_low_ohm);
    assert!(err_fc < 0.005, "Zout fc err {:.3}% (got {:.2}Ω vs {:.2}Ω)", err_fc * 100.0, zout.z_high_ohm, z_fc_exact);

    // 2. Z_in at 100 Hz = sqrt(R^2 + (1/(2pi*100*100n))^2) and at 100 kHz ≈ R = 1000Ω (< 0.5%)
    let zin = &sim.impedances[1];
    assert!(zin.is_input && zin.node_net == "VCC");
    let xc100 = 1.0 / (2.0 * std::f64::consts::PI * 100.0 * 100e-9);
    let zin_100_exact = (1000.0_f64.powi(2) + xc100.powi(2)).sqrt();
    assert!(((zin.z_low_ohm - zin_100_exact) / zin_100_exact).abs() < 0.005);
    assert!(((zin.z_high_ohm - 1000.0) / 1000.0).abs() < 0.005);

    // 3. PSRR at 10*fc = 20*log10(sqrt(1 + 100)) = 20.0432 dB (< 0.5%)
    let psrr_exact = 20.0 * (101.0_f64.sqrt()).log10();
    let psrr_pass = &sim.psrr[0];
    let psrr_fail = &sim.psrr[1];
    let psrr_err = ((psrr_pass.min_psrr_db - psrr_exact) / psrr_exact).abs();
    assert!(
        psrr_err < 0.005,
        "PSRR(10fc) err {:.3}% (got {:.4}dB vs exact {:.4}dB)",
        psrr_err * 100.0,
        psrr_pass.min_psrr_db,
        psrr_exact
    );
    assert!(psrr_pass.meets_spec, "min_db=18 must PASS for 20.04dB");
    assert!(!psrr_fail.meets_spec, "min_db=25 must FAIL for 20.04dB");

    let diags = audit_pdn_impedance(&sim);
    assert_eq!(
        diags.iter().filter(|d| d.code == "SIM-PSRR" && d.severity == Severity::Warning).count(),
        1,
        "expected exactly 1 SIM-PSRR warning, got: {diags:?}"
    );

    // 4. Verify structured JSON & WASM output
    let wasm_str = compile_and_simulate_json(&dsl).expect("wasm compile_and_simulate_json");
    let wj = Json::parse(&wasm_str).expect("valid JSON");
    let sim_j = wj.get("simulation").expect("simulation");
    assert!(matches!(sim_j.get("impedances"), Some(Json::Array(a)) if a.len() == 2));
    assert!(matches!(sim_j.get("psrr"), Some(Json::Array(a)) if a.len() == 2));
}

#[test]
fn test_v2516_ecad_mcad_board_outline_dxf_and_kicad_rounded_mounting_holes() {
    let dsl = r#"
        board "ECAD-MCAD DXF Board" {
            size: 56mm x 38mm
            layers: 2
            corner_radius: 2.5mm
            keepout "ANT_KO" rect(44mm, 2mm, 54mm, 10mm)
            mounting_hole (4.5mm, 4.5mm) drill=3.2mm pad=5.8mm net=GND
            mounting_hole (51.5mm, 33.5mm) drill=3.2mm
        }
        parts {
            R1: res_0805 = 1k @ (20mm, 19mm, 0deg)
            R2: res_0805 = 1k @ (34mm, 19mm, 0deg)
        }
        nets {
            SIG { R1.1, R2.1 }
            GND { R1.2, R2.2 } @pour
        }
    "#;

    let tmp = std::env::temp_dir().join("kirch_v2516_dxf_kicad");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build(dsl, &tmp, true).expect("build dxf board");

    // 1. Validate AutoCAD R12 `board_outline.dxf` on disk & via WASM API
    assert!(out.artifacts.export.board_dxf.exists(), "board_outline.dxf must be exported");
    let dxf = fs::read_to_string(&out.artifacts.export.board_dxf).expect("read dxf");
    assert!(dxf.starts_with("0\nSECTION\n2\nHEADER\n"));
    assert!(dxf.contains("$INSUNITS\n70\n4\n"));
    assert!(dxf.contains("0\nSECTION\n2\nENTITIES\n"));
    assert!(dxf.trim_end().ends_with("0\nENDSEC\n0\nEOF"));
    assert_eq!(dxf.matches("0\nARC\n8\nBOARD_OUTLINE\n").count(), 4);
    assert!(dxf.contains("40\n2.5000\n"), "DXF arc radius 2.5000mm missing");
    assert_eq!(dxf.matches("0\nCIRCLE\n8\nMOUNTING_HOLES\n").count(), 2);
    assert!(dxf.contains("10\n4.5000\n20\n33.5000\n40\n1.6000\n"), "DXF PTH hole coord/radius mismatch");
    assert!(dxf.contains("10\n51.5000\n20\n4.5000\n40\n1.6000\n"), "DXF NPTH hole coord/radius mismatch");
    assert!(dxf.contains("8\nMOUNTING_PADS\n") && dxf.contains("40\n2.9000\n"));
    assert!(dxf.contains("8\nCOURTYARDS\n") && dxf.contains("8\nKEEPOUTS\n"));

    let wasm_dxf = export_board_dxf(dsl).expect("wasm export_board_dxf");
    assert_eq!(wasm_dxf, dxf);

    // 2. Validate `.kicad_pcb` rounded `gr_arc` outline + mounting hole footprints
    let kpcb = fs::read_to_string(&out.artifacts.export.kicad_pcb).expect("read kicad_pcb");
    validate_sexpr_balanced(&kpcb).expect("balanced KiCad S-expression");
    assert_eq!(kpcb.matches("(gr_arc ").count(), 4, "expected 4 Edge.Cuts corner arcs in KiCad PCB");
    assert_eq!(kpcb.matches("(gr_line ").count(), 4, "expected 4 Edge.Cuts straight edges in KiCad PCB");
    assert_eq!(kpcb.matches("MountingHole:MountingHole_3.2mm").count(), 2);
    assert!(kpcb.contains("thru_hole circle") && kpcb.contains("np_thru_hole circle"));

    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v2517_tline_bergeron_matched_source_term_underdamped_ac_and_cir() {
    let sample_at = |t_vec: &[f64], v_vec: &[f64], t_q: f64| -> f64 {
        let idx = t_vec.partition_point(|&t| t < t_q).min(v_vec.len() - 1);
        v_vec[idx]
    };

    // 1. Fully matched: Rs=50, Z0=50, RL=50, Td=2ns, Vs=2V -> V(OUT) steps to 1.000V at t=2ns (<1% err, <1% OS)
    let matched_dsl = r#"
        board "TLine Matched" { size: 40mm x 24mm }
        parts {
            RS: res_0603 = 50
            RL: res_0603 = 50
        }
        nets {
            VS  { RS.1 }
            TX  { RS.2 }
            OUT { RL.1 }
            GND { RL.2 } @pour
        }
        sim {
            supply VS = step(v1=0V, v2=2V, at=0s, rise=50ps)
            tline T1 (TX, GND, OUT, GND) z0=50 td=2ns
            tran 0s..8ns step 40ps uic probe(TX, OUT)
        }
    "#;
    let c_m = parse_kirch(matched_dsl).expect("parse matched tline");
    let s_m = run_all_simulations(&c_m).expect("sim matched tline");
    let tr_m = &s_m.transients[0];
    let out_m = tr_m.traces.get("OUT").expect("OUT");
    assert!(sample_at(&tr_m.time_s, out_m, 1.5e-9).abs() < 0.05, "OUT must be 0 before Td");
    let v_m_ss = sample_at(&tr_m.time_s, out_m, 6.0e-9);
    assert!((v_m_ss - 1.0).abs() < 0.01, "matched OUT expected 1.00V, got {v_m_ss:.4}V");
    assert!(tr_m.stats["OUT"].overshoot_pct.unwrap_or(99.0) < 1.0);

    // 2. Source series terminated + open load (Rs=50, RL=1M): TX=1V plateau on (0,4ns), OUT=2V at t=2ns zero ringing
    let src_term_dsl = matched_dsl.replace("RL: res_0603 = 50", "RL: res_0603 = 1M");
    let c_st = parse_kirch(&src_term_dsl).expect("parse src-term tline");
    let s_st = run_all_simulations(&c_st).expect("sim src-term tline");
    let tr_st = &s_st.transients[0];
    let tx_st = tr_st.traces.get("TX").expect("TX");
    let out_st = tr_st.traces.get("OUT").expect("OUT");
    let v_tx_mid = sample_at(&tr_st.time_s, tx_st, 1.5e-9);
    let v_tx_end = sample_at(&tr_st.time_s, tx_st, 6.5e-9);
    let v_out_end = sample_at(&tr_st.time_s, out_st, 6.5e-9);
    assert!((v_tx_mid - 1.0).abs() < 0.02, "TX plateau expected 1.00V, got {v_tx_mid:.4}V");
    assert!((v_tx_end - 2.0).abs() < 0.02, "TX final expected 2.00V, got {v_tx_end:.4}V");
    assert!((v_out_end - 2.0).abs() < 0.02, "OUT final expected 2.00V, got {v_out_end:.4}V");
    assert!(tr_st.stats["OUT"].overshoot_pct.unwrap_or(99.0) < 1.0);

    // 3. Under-terminated strong reflection (Rs=10, Z0=50, RL=1M, Vs=1V): first reflection peak = 2*50/60 = 1.6667V (<1.5%)
    let ring_dsl = r#"
        board "TLine Underdamped Reflection" { size: 40mm x 24mm }
        parts {
            RS: res_0603 = 10
            RL: res_0603 = 1M
        }
        nets {
            VS  { RS.1 }
            TX  { RS.2 }
            OUT { RL.1 }
            GND { RL.2 } @pour
        }
        sim {
            supply VS = step(v1=0V, v2=1V, at=0s, rise=40ps)
            tline T1 (TX, OUT) z0=50 td=2ns
            tran 0s..10ns step 40ps uic probe(TX, OUT)
        }
    "#;
    let c_r = parse_kirch(ring_dsl).expect("parse ring tline");
    let s_r = run_all_simulations(&c_r).expect("sim ring tline");
    let v_peak = s_r.transients[0].stats["OUT"].max;
    let v_exact = 2.0 * (50.0 / 60.0); // 1.66667 V
    let rel_err = ((v_peak - v_exact) / v_exact).abs();
    assert!(
        rel_err < 0.015,
        "Bergeron first reflection peak err {:.2}% (got {v_peak:.4}V vs exact {v_exact:.4}V)",
        rel_err * 100.0
    );

    // 4. AC quarter-wave impedance transformer (f = 1/(4*2ns) = 125MHz, Z0=50, RL=100 => Zin = 50^2/100 = 25Ω) + SPICE3 .cir
    let qw_dsl = r#"
        board "Quarter-Wave Transformer" { size: 40mm x 24mm }
        parts {
            RL: res_0603 = 100
        }
        nets {
            IN  { }
            OUT { RL.1 }
            GND { RL.2 } @pour
        }
        sim {
            supply IN = dc(1V)
            tline T1 (IN, OUT) z0=50 td=2ns
            zin node(IN) f_start=125MHz f_stop=250MHz points=5
        }
    "#;
    let c_qw = parse_kirch(qw_dsl).expect("parse quarter-wave");
    let s_qw = run_all_simulations(&c_qw).expect("sim quarter-wave");
    let z_qw = s_qw.impedances[0].z_low_ohm; // at 125 MHz = lambda/4
    assert!(
        ((z_qw - 25.0) / 25.0).abs() < 0.01,
        "quarter-wave Zin expected 25.0Ω, got {z_qw:.3}Ω"
    );

    let cir = export_spice_cir(ring_dsl).expect("export tline .cir");
    assert!(cir.contains("T1 TX 0 OUT 0 Z0=50 TD=2e-9") || cir.contains("T1 TX 0 OUT 0 Z0=50 TD=2.000000e-9"), "missing T1 card:\n{cir}");
}

#[test]
fn test_v2517_html_viewer_rounded_corners_mounting_holes_and_bottom_flip() {
    let dsl = r#"
        board "HTML6 View Sync" {
            size: 50mm x 34mm
            layers: 2
            corner_radius: 2.5mm
            mounting_hole (4.5mm, 4.5mm) drill=3.2mm pad=5.8mm net=GND
            mounting_hole (45.5mm, 29.5mm) drill=3.2mm
        }
        parts {
            R1: res_0805 = 1k @ (18mm, 17mm, 0deg)
            R2: res_0805 = 1k @ (32mm, 17mm, 0deg, bottom)
        }
        nets {
            SIG { R1.1, R2.1 }
            GND { R1.2, R2.2 } @pour
        }
    "#;
    let tmp = std::env::temp_dir().join("kirch_v2517_html_sync");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build_opts(dsl, None, &tmp, true, true, false).expect("build html viewer");
    let hp = out.artifacts.html_viewer.as_ref().expect("html_viewer path");
    let html = fs::read_to_string(hp).expect("read html");
    assert!(html.starts_with("<!DOCTYPE html>"));
    assert!(!html.contains("<script src") && !html.contains("https://"));
    assert!(html.contains("\"cr\":2.5"), "missing corner_radius in HTML JSON");
    assert!(html.contains("\"mhs\":["), "missing mounting holes in HTML JSON");
    assert!(html.contains("\"bot\":true"), "missing @bottom flag in HTML JSON");
    assert!(html.contains("function flip()") && html.contains("id=\"flp\""), "missing Top/Bottom flip control");
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v2518_vcvs_feedback_amplifier_and_vccs_transconductance_exact() {
    // 1. Inverting feedback amp via VCVS (A=1e5, R1=1k, R2=10k): exact gain = -10 * A / (A + 11) = -9.99890012
    let inv_dsl = r#"
        board "VCVS Inverting Amp" { size: 40mm x 24mm }
        parts {
            R1: res_0603 = 1k
            R2: res_0603 = 10k
        }
        nets {
            VIN { R1.1 }
            INN { R1.2, R2.1 }
            OUT { R2.2 }
            GND { } @pour
        }
        sim {
            supply VIN = ac(dc=1V, mag=1V)
            vcvs E1 (OUT, GND, GND, INN) gain=1e5
            op
            ac 10Hz..100kHz pts 30 input(V_VIN) output(OUT)
        }
    "#;
    let c_inv = parse_kirch(inv_dsl).expect("parse vcvs inv");
    let s_inv = run_all_simulations(&c_inv).expect("sim vcvs inv");
    let v_out_dc = s_inv.op.as_ref().expect("op").node_voltages["OUT"];
    let exact_inv = -10.0 * 1e5 / (1e5 + 11.0);
    assert!(
        ((v_out_dc - exact_inv) / exact_inv).abs() < 1e-4,
        "VCVS inv DC err: got {v_out_dc:.6}V vs {exact_inv:.6}V"
    );
    let ac_inv = &s_inv.ac[0];
    let exact_db = 20.0 * exact_inv.abs().log10();
    assert!(
        (ac_inv.passband_db - exact_db).abs() < 1e-3,
        "VCVS inv AC err: got {:.4}dB vs {exact_db:.4}dB",
        ac_inv.passband_db
    );

    // 2. Non-inverting feedback amp via VCVS (A=1e5, R1=1k, R2=9k, VIN=0.5V): exact VOUT = 5 * A/(A+10)
    let noninv_dsl = r#"
        board "VCVS Non-Inverting Amp" { size: 40mm x 24mm }
        parts {
            R1: res_0603 = 1k
            R2: res_0603 = 9k
        }
        nets {
            INP { }
            INN { R1.1, R2.1 }
            OUT { R2.2 }
            GND { R1.2 } @pour
        }
        sim {
            supply INP = dc(0.5V)
            vcvs E1 (OUT, GND, INP, INN) gain=1e5
            op
        }
    "#;
    let c_ni = parse_kirch(noninv_dsl).expect("parse vcvs noninv");
    let s_ni = run_all_simulations(&c_ni).expect("sim vcvs noninv");
    let v_ni = s_ni.op.as_ref().expect("op").node_voltages["OUT"];
    let exact_ni = 5.0 * 1e5 / (1e5 + 10.0);
    assert!(
        ((v_ni - exact_ni) / exact_ni).abs() < 1e-4,
        "VCVS noninv DC err: got {v_ni:.6}V vs {exact_ni:.6}V"
    );

    // 3. VCCS transconductance stage (gm=10mS, RL=1k -> Vout = -gm*RL*Vin = -10*Vin) in DC, AC, Transient & .cir
    let vccs_dsl = r#"
        board "VCCS Gm Stage" { size: 40mm x 24mm }
        parts {
            RL: res_0603 = 1k
        }
        nets {
            VIN { }
            OUT { RL.1 }
            GND { RL.2 } @pour
        }
        sim {
            supply VIN = ac(dc=0.5V, mag=1V)
            vccs G1 (OUT, GND, VIN, GND) gm=10m
            op
            ac 10Hz..10kHz pts 20 input(V_VIN) output(OUT)
        }
    "#;
    let c_g = parse_kirch(vccs_dsl).expect("parse vccs");
    let s_g = run_all_simulations(&c_g).expect("sim vccs");
    let v_g = s_g.op.as_ref().expect("op").node_voltages["OUT"];
    assert!(((v_g - (-5.0)) / (-5.0)).abs() < 1e-4, "VCCS DC expected -5.000V, got {v_g:.6}V");
    assert!((s_g.ac[0].passband_db - 20.0).abs() < 1e-3, "VCCS AC expected 20.000dB, got {:.4}dB", s_g.ac[0].passband_db);

    let cir_e = export_spice_cir(inv_dsl).expect("export vcvs .cir");
    let cir_g = export_spice_cir(vccs_dsl).expect("export vccs .cir");
    assert!(cir_e.contains("E1 OUT 0 0 INN 1.000000e5"), "missing E1 card:\n{cir_e}");
    assert!(cir_g.contains("G1 OUT 0 VIN 0 0.01"), "missing G1 card:\n{cir_g}");

    // 4. Transient verification of VCVS + VCCS cascade (Vin=sin(0.2V, 1kHz) -> V(MID)=2*Vin -> V(OUT)=-10*V(MID)=-20*Vin => Vpp=8.0V)
    let tran_dsl = r#"
        board "VCVS+VCCS Transient" { size: 40mm x 24mm }
        parts {
            RL: res_0603 = 1k
        }
        nets {
            VIN { }
            MID { }
            OUT { RL.1 }
            GND { RL.2 } @pour
        }
        sim {
            supply VIN = sin(offset=0V, amp=0.2V, freq=1kHz)
            vcvs E1 (MID, VIN) gain=2
            vccs G1 (OUT, MID) gm=10m
            tran 0s..2ms step 10us probe(OUT)
        }
    "#;
    let c_tr = parse_kirch(tran_dsl).expect("parse vcvs+vccs tran");
    let s_tr = run_all_simulations(&c_tr).expect("sim vcvs+vccs tran");
    let vpp = s_tr.transients[0].stats["OUT"].vpp;
    assert!(((vpp - 8.0) / 8.0).abs() < 0.01, "VCVS+VCCS tran Vpp expected 8.0V, got {vpp:.4}V");
}

#[test]
fn test_v2518_vcvs_closed_loop_stability_sim_stab() {
    // 3 identical buffered RC poles (R=1k, C=10nF -> fp = 15915.49 Hz):
    // H(s) = K / (1 + s/wp)^3 -> f180 = sqrt(3)*fp = 27566.4 Hz, |H(f180)| = K/8
    // K=100 => GM = -21.94 dB, PM = -52.66 deg (UNSTABLE -> SIM-STAB); K=4 => GM = +6.02 dB, PM > 45 deg (STABLE)
    let make_loop = |gain: f64| {
        format!(
            r#"
            board "VCVS 3-Pole Loop" {{ size: 46mm x 30mm }}
            parts {{
                R1: res_0603 = 1k
                C1: cap_0603 = 10nF
                R2: res_0603 = 1k
                C2: cap_0603 = 10nF
                R3: res_0603 = 1k
                C3: cap_0603 = 10nF
            }}
            nets {{
                VIN {{ }}
                N0  {{ R1.1 }}
                N1  {{ R1.2, C1.1 }}
                B1  {{ R2.1 }}
                N2  {{ R2.2, C2.1 }}
                B2  {{ R3.1 }}
                OUT {{ R3.2, C3.1 }}
                GND {{ C1.2, C2.2, C3.2 }} @pour
            }}
            sim {{
                supply VIN = ac(1V)
                vcvs E0 (N0, VIN) gain={gain}
                vcvs E1 (B1, N1) gain=1
                vcvs E2 (B2, N2) gain=1
                ac 100Hz..1MHz pts 160 input(V_VIN) output(OUT)
                stability output(OUT) min_pm=45 min_gm=5
            }}
        "#
        )
    };

    let c_un = parse_kirch(&make_loop(100.0)).expect("parse unstable vcvs loop");
    let s_un = run_all_simulations(&c_un).expect("sim unstable vcvs loop");
    let st_un = &s_un.ac[0].stability;
    let f180 = st_un.phase_180_hz.expect("f180");
    let gm_db = st_un.gain_margin_db.expect("gm");
    let pm_deg = st_un.phase_margin_deg.expect("pm");
    assert!(((f180 - 27_566.44) / 27_566.44).abs() < 0.01, "f180={f180:.1}Hz");
    assert!((gm_db - (-21.938)).abs() < 0.3, "gm_db={gm_db:.2}dB");
    assert!((pm_deg - (-52.66)).abs() < 0.6, "pm_deg={pm_deg:.2}deg");
    let diags_un = audit_ac_stability(&c_un, &s_un);
    assert!(diags_un.iter().any(|d| d.code == "SIM-STAB"), "expected SIM-STAB: {diags_un:?}");

    let c_ok = parse_kirch(&make_loop(2.0)).expect("parse stable vcvs loop");
    let s_ok = run_all_simulations(&c_ok).expect("sim stable vcvs loop");
    let diags_ok = audit_ac_stability(&c_ok, &s_ok);
    assert!(diags_ok.is_empty(), "expected 0 SIM-STAB on stable K=2 loop: {diags_ok:?}");
}

#[test]
fn test_v2518_post_route_tline_net_back_annotation_and_si_ring() {
    let make_dsl = |rs_ohm: f64| {
        format!(
            r#"
            board "Post-Route SI Board" {{
                size: 80mm x 26mm
                layers: 4
                thickness: 1.6mm
                prepreg: 0.20mm
                substrate_er: 4.4
                rules {{ trace: 0.25mm; clearance: 0.20mm }}
            }}
            parts {{
                R1: res_0603 = 50 @ (8mm, 13mm, 0deg)
                R2: res_0603 = 1M @ (72mm, 13mm, 0deg)
            }}
            nets {{
                VS     {{ R1.1 }}
                CLK_HS {{ R1.2, R2.1 }}
                GND    {{ R2.2 }} @pour
            }}
            sim {{
                supply VS = dc(3.3V)
                tline_net(CLK_HS) max_overshoot=15 rs={rs_ohm} rl=1M rise=0.15ns
                op
            }}
        "#
        )
    };

    // 1. Under-terminated (rs=10Ω driving ~60mm ~56Ω microstrip, Td ~ 340ps > tr=150ps) -> heavy ringing -> SI-RING
    let dsl_bad = make_dsl(10.0);
    let c_bad = parse_kirch(&dsl_bad).expect("parse post-route si");
    let mut b_bad = auto_place_pcb(&c_bad, 0);
    route_pcb(&c_bad, &mut b_bad, 8);
    let ev_bad = evaluate_hardware(&c_bad, &mut b_bad, false);
    assert_eq!(ev_bad.si.post_route_si.len(), 1);
    let pr = &ev_bad.si.post_route_si[0];
    assert_eq!(pr.net_name, "CLK_HS");
    assert!(pr.length_mm > 50.0, "expected routed length > 50mm, got {:.2}mm", pr.length_mm);
    assert!(pr.z0_ohm > 40.0 && pr.z0_ohm < 85.0, "unexpected z0={:.2}", pr.z0_ohm);
    assert!(pr.td_ps > 250.0, "unexpected td_ps={:.1}", pr.td_ps);
    assert!(pr.overshoot_pct > 30.0, "expected ringing > 30%, got {:.1}%", pr.overshoot_pct);
    assert!(pr.exceeds_limit);
    assert!(pr.recommended_series_r_ohm > 20.0);
    assert!(
        ev_bad.si_diags.iter().any(|d| d.code == "SI-RING"),
        "expected SI-RING diagnostic, got {:?}",
        ev_bad.si_diags
    );

    // Also verify JSON / wasm_api surfaces `post_route_si`
    let wasm_json = kirch::wasm_api::evaluate_dsl_json(&dsl_bad, false).expect("wasm eval");
    assert!(wasm_json.contains("\"post_route_si\"") && wasm_json.contains("\"SI-RING\""));

    // 2. Source-matched (rs=56Ω ≈ Z0) -> overshoot < 10%, 0 SI-RING
    let c_ok = parse_kirch(&make_dsl(pr.z0_ohm)).expect("parse matched post-route si");
    let mut b_ok = auto_place_pcb(&c_ok, 0);
    route_pcb(&c_ok, &mut b_ok, 8);
    let ev_ok = evaluate_hardware(&c_ok, &mut b_ok, false);
    assert!(
        ev_ok.si.post_route_si[0].overshoot_pct < 10.0,
        "matched overshoot should be <10%, got {:.1}%",
        ev_ok.si.post_route_si[0].overshoot_pct
    );
    assert!(!ev_ok.si.post_route_si[0].exceeds_limit);
    assert!(!ev_ok.si_diags.iter().any(|d| d.code == "SI-RING"));
}

#[test]
fn test_v2518_multi_net_bus_length_match_meander_and_si_skew() {
    let dsl = r#"
        board "SPI Bus Length Match" {
            size: 64mm x 36mm
            layers: 4
            thickness: 1.6mm
            prepreg: 0.20mm
            length_match SPI (CLK, MOSI, MISO) tol=1.5mm
            rules { trace: 0.25mm; clearance: 0.20mm }
        }
        parts {
            R1: res_0603 = 33 @ (10mm, 10mm, 0deg)
            R2: res_0603 = 33 @ (10mm, 18mm, 0deg)
            R3: res_0603 = 33 @ (10mm, 26mm, 0deg)
            R4: res_0603 = 1k @ (50mm, 10mm, 0deg)
            R5: res_0603 = 1k @ (44mm, 18mm, 0deg)
            R6: res_0603 = 1k @ (40mm, 26mm, 0deg)
        }
        nets {
            CLK  { R1.2, R4.1 }
            MOSI { R2.2, R5.1 }
            MISO { R3.2, R6.1 }
            VIN  { R1.1, R2.1, R3.1 }
            GND  { R4.2, R5.2, R6.2 } @pour
        }
        sim { supply VIN = dc(3.3V); op }
    "#;
    let c = parse_kirch(dsl).expect("parse bus length match");
    let mut b_manual = auto_place_pcb(&c, 0);
    let idx_clk = c.find_net("CLK").expect("CLK").0;
    let idx_mosi = c.find_net("MOSI").expect("MOSI").0;
    let idx_miso = c.find_net("MISO").expect("MISO").0;

    // 1. Deterministic manual lengths (CLK=30mm, MOSI=26mm, MISO=22mm -> skew=8.0mm > tol=1.5mm -> SI-SKEW)
    b_manual.traces.push(TraceSegment { net_idx: idx_clk, layer: CopperLayer::FCu, x0: 12.0, y0: 10.0, x1: 42.0, y1: 10.0, width: 0.25 });
    b_manual.traces.push(TraceSegment { net_idx: idx_mosi, layer: CopperLayer::FCu, x0: 12.0, y0: 18.0, x1: 38.0, y1: 18.0, width: 0.25 });
    b_manual.traces.push(TraceSegment { net_idx: idx_miso, layer: CopperLayer::FCu, x0: 12.0, y0: 26.0, x1: 34.0, y1: 26.0, width: 0.25 });

    let ev_man = evaluate_hardware(&c, &mut b_manual, false);
    assert_eq!(ev_man.si.bus_skew.len(), 1);
    let bs = &ev_man.si.bus_skew[0];
    assert_eq!(bs.group_name, "SPI");
    assert!((bs.skew_mm - 8.0).abs() < 0.01, "expected 8.0mm skew, got {:.3}mm", bs.skew_mm);
    assert!(bs.skew_ps > 35.0, "expected skew_ps > 35ps, got {:.1}ps", bs.skew_ps);
    assert!(bs.exceeds_tol);
    let miso_m = bs.members.iter().find(|m| m.net_name == "MISO").expect("MISO member");
    assert!((miso_m.add_length_mm - 8.0).abs() < 0.01);
    assert!(
        ev_man.si_diags.iter().any(|d| d.code == "SI-SKEW"),
        "expected SI-SKEW diagnostic, got {:?}",
        ev_man.si_diags
    );
    let si_j = kirch::pipeline::si_to_json(&ev_man.si).to_compact_string();
    assert!(si_j.contains("\"bus_skew\"") && si_j.contains("\"SPI\""));

    // 2. Real autorouter with generalized serpentine meander reduces bus skew and keeps 0 DRC errors
    let mut b_routed = auto_place_pcb(&c, 0);
    route_pcb(&c, &mut b_routed, 8);
    generate_copper_pours(&c, &mut b_routed);
    place_silkscreen_labels(&c, &mut b_routed);
    let ev_routed = evaluate_hardware(&c, &mut b_routed, false);
    assert_eq!(ev_routed.drc_errors(), 0, "DRC errors after bus meandering: {:?}", ev_routed.drc);
    let routed_skew = ev_routed.si.bus_skew[0].skew_mm;
    // Straight Manhattan difference between R1-R4 (40mm) and R3-R6 (30mm) is 10.0mm; meandering must tighten it
    assert!(
        routed_skew < 8.0,
        "expected serpentine bus meandering to reduce 10mm skew below 8mm, got {routed_skew:.2}mm"
    );
}

#[test]
fn test_v2519_monte_carlo_yield_cpk_exact_and_mc_hist_png() {
    let make_dsl = |tol_str: &str| {
        format!(
            r#"
            board "MC Yield Cpk" {{ size: 40mm x 24mm }}
            parts {{
                R1: res_0603 = 10k
                R2: res_0603 = 10k
            }}
            nets {{
                VIN {{ R1.1 }}
                MID {{ R1.2, R2.1 }}
                GND {{ R2.2 }} @pour
            }}
            sim {{
                supply VIN = dc(10V)
                op
                mc runs=120 tol={tol_str} seed=7 probe(MID)
                assert op V(MID) in 4.90V..5.10V
            }}
        "#
        )
    };

    // 1. Wide 5% tolerance against tight +/-0.10V spec -> Cpk < 1.33, Yield < 99%, triggers SIM-YIELD
    let dsl_wide = make_dsl("5%");
    let c_w = parse_kirch(&dsl_wide).expect("parse mc wide");
    let s_w = run_all_simulations(&c_w).expect("sim mc wide");
    let mc_w = &s_w.monte_carlo[0];
    assert_eq!(mc_w.yields.len(), 1);
    let ys_w = &mc_w.yields[0];
    assert_eq!(ys_w.metric, "V(MID)");
    let expected_cpk = ((5.10 - ys_w.mean) / (3.0 * ys_w.std_dev))
        .min((ys_w.mean - 4.90) / (3.0 * ys_w.std_dev));
    let actual_cpk = ys_w.cpk.expect("cpk present");
    assert!(
        ((actual_cpk - expected_cpk) / expected_cpk.abs().max(1e-6)).abs() < 1e-4,
        "Cpk mismatch: got {actual_cpk:.5} vs exact {expected_cpk:.5}"
    );
    assert!(actual_cpk < 1.33, "expected Cpk < 1.33 for 5% tol, got {actual_cpk:.3}");
    assert!(ys_w.yield_pct < 99.0, "expected yield < 99% for 5% tol, got {:.1}%", ys_w.yield_pct);
    let diags_w = kirch::check::audit_mc_yield(&s_w);
    assert!(diags_w.iter().any(|d| d.code == "SIM-YIELD"), "expected SIM-YIELD: {diags_w:?}");

    // Render mc_hist.png and verify valid PNG signature
    let tmp = std::env::temp_dir().join("kirch_v2519_mc_hist.png");
    let _ = fs::remove_file(&tmp);
    kirch::plot::render_mc_hist_png(&c_w.board.name, mc_w, &tmp).expect("render mc_hist.png");
    let png = fs::read(&tmp).expect("read mc_hist.png");
    assert!(png.len() > 4000 && &png[..8] == b"\x89PNG\r\n\x1a\n", "invalid mc_hist.png");
    let _ = fs::remove_file(&tmp);

    // Verify wasm_api exposes overall_yield_pct, cpk, and SIM-YIELD
    let wj = kirch::wasm_api::evaluate_dsl_json(&dsl_wide, false).expect("wasm eval mc");
    assert!(wj.contains("\"overall_yield_pct\"") && wj.contains("\"cpk\"") && wj.contains("\"SIM-YIELD\""));

    // 2. Tight 0.1% tolerance -> Yield = 100%, Cpk > 2.0, 0 SIM-YIELD warnings
    let c_ok = parse_kirch(&make_dsl("0.1%")).expect("parse mc tight");
    let s_ok = run_all_simulations(&c_ok).expect("sim mc tight");
    let ys_ok = &s_ok.monte_carlo[0].yields[0];
    assert!((ys_ok.yield_pct - 100.0).abs() < 1e-6, "expected 100% yield, got {:.2}%", ys_ok.yield_pct);
    assert!(ys_ok.cpk.expect("cpk") > 2.0, "expected Cpk > 2.0, got {:?}", ys_ok.cpk);
    assert!(kirch::check::audit_mc_yield(&s_ok).is_empty(), "expected 0 SIM-YIELD on 0.1% tol");
}

#[test]
fn test_v2519_cccs_and_ccvs_current_controlled_sources_exact() {
    // V_IN=2V DC / 1V AC -> R1=100 -> V_SENSE(0V) => I(V_SENSE) = +20mA DC, +10mA AC
    // CCCS F1 (GND, OUT_F) ctrl=V_SENSE gain=50 -> RL_F=10 => V(OUT_F) = +10.000V DC, +5.000V AC (+13.9794 dB)
    // CCVS H1 (OUT_H, GND) ctrl=V_SENSE rm=100 => V(OUT_H) = +2.000V DC, +1.000V AC (0.000 dB)
    let dsl = r#"
        board "CCCS and CCVS Exact" { size: 42mm x 26mm }
        parts {
            R1:   res_0603 = 100
            RL_F: res_0603 = 10
            RL_H: res_0603 = 1k
        }
        nets {
            VIN   { R1.1 }
            SENSE { R1.2 }
            OUT_F { RL_F.1 }
            OUT_H { RL_H.1 }
            GND   { RL_F.2, RL_H.2 } @pour
        }
        sim {
            vsource V_IN(VIN, GND) = ac(dc=2V, mag=1V)
            vsource V_SENSE(SENSE, GND) = dc(0V)
            cccs F1 (GND, OUT_F) ctrl=V_SENSE gain=50
            ccvs H1 (OUT_H, GND) ctrl=V_SENSE rm=100
            op
            ac 10Hz..10kHz pts 20 input(V_IN) output(OUT_F)
            ac 10Hz..10kHz pts 20 input(V_IN) output(OUT_H)
        }
    "#;
    let c = parse_kirch(dsl).expect("parse cccs/ccvs");
    let s = run_all_simulations(&c).expect("sim cccs/ccvs");
    let op = s.op.as_ref().expect("op");
    let vf = op.node_voltages["OUT_F"];
    let vh = op.node_voltages["OUT_H"];
    assert!(((vf - 10.0) / 10.0).abs() < 1e-4, "CCCS DC expected 10.000V, got {vf:.6}V");
    assert!(((vh - 2.0) / 2.0).abs() < 1e-4, "CCVS DC expected 2.000V, got {vh:.6}V");

    let exact_f_db = 20.0 * 5.0_f64.log10();
    assert!((s.ac[0].passband_db - exact_f_db).abs() < 1e-3, "CCCS AC got {:.4}dB", s.ac[0].passband_db);
    assert!(s.ac[1].passband_db.abs() < 1e-3, "CCVS AC got {:.4}dB", s.ac[1].passband_db);

    // Transient verification with 1V sine
    let tran_dsl = dsl
        .replace("ac(dc=2V, mag=1V)", "sin(offset=0V, amp=1V, freq=1kHz)")
        .replace("ac 10Hz..10kHz pts 20 input(V_IN) output(OUT_F)", "tran 0s..2ms step 10us probe(OUT_F, OUT_H)")
        .replace("ac 10Hz..10kHz pts 20 input(V_IN) output(OUT_H)", "");
    let c_tr = parse_kirch(&tran_dsl).expect("parse cccs/ccvs tran");
    let s_tr = run_all_simulations(&c_tr).expect("sim cccs/ccvs tran");
    let vpp_f = s_tr.transients[0].stats["OUT_F"].vpp;
    let vpp_h = s_tr.transients[0].stats["OUT_H"].vpp;
    assert!(((vpp_f - 10.0) / 10.0).abs() < 0.01, "CCCS tran Vpp={vpp_f:.4}V");
    assert!(((vpp_h - 2.0) / 2.0).abs() < 0.01, "CCVS tran Vpp={vpp_h:.4}V");

    let cir = export_spice_cir(dsl).expect("export cccs/ccvs .cir");
    assert!(cir.contains("F1 0 OUT_F V_SENSE 50"), "missing F1 card:\n{cir}");
    assert!(cir.contains("H1 OUT_H 0 V_SENSE 100"), "missing H1 card:\n{cir}");
}

#[test]
fn test_v2519_3d_glb_polarity_marks_pin1_and_diode_cathode() {
    let dsl = r#"
        board "3D Polarity Marks" { size: 46mm x 30mm; layers: 2 }
        parts {
            U1: opamp_soic8 @ (16mm, 15mm, 0deg)
            D1: diode_sod123 @ (32mm, 12mm, 0deg)
            U2: ldo_sot23_5 @ (32mm, 20mm, 0deg, bottom)
        }
        nets {
            VIN  { U1.VCC, U2.IN, D1.A }
            VOUT { U1.OUT, U2.OUT, D1.K }
            GND  { U1.VEE, U2.GND } @pour
        }
    "#;
    let c = parse_kirch(dsl).expect("parse 3d polarity");
    let mut b = auto_place_pcb(&c, 0);
    route_pcb(&c, &mut b, 4);
    let glb = kirch::export_3d::generate_pcb_glb_bytes(&c, &b);
    kirch::export_3d::validate_glb_syntax(&glb).expect("valid glb");

    // Extract JSON chunk from GLB header (12B header + 4B jsonLen + 4B "JSON")
    let json_len = u32::from_le_bytes([glb[12], glb[13], glb[14], glb[15]]) as usize;
    let json_str = std::str::from_utf8(&glb[20..20 + json_len]).expect("glb utf8");
    assert!(json_str.contains("\"Polarity_Marks\""), "missing Polarity_Marks material in GLB");
    let parsed = kirch::json::Json::parse(json_str).expect("parse glb json");
    let accessors = match parsed.get("accessors") {
        Some(kirch::json::Json::Array(arr)) => arr,
        _ => panic!("missing accessors"),
    };
    // Verify Polarity_Marks POSITION accessor spans both top (+Y > 0) and bottom (-Y < 0) components!
    let mut has_pos_y = false;
    let mut has_neg_y = false;
    for acc in accessors {
        if let (Some(kirch::json::Json::Array(mn)), Some(kirch::json::Json::Array(mx))) =
            (acc.get("min"), acc.get("max"))
            && mn.len() == 3
            && mx.len() == 3
        {
            if mn[1].as_f64().unwrap_or(0.0) < -0.0015 {
                has_neg_y = true;
            }
            if mx[1].as_f64().unwrap_or(0.0) > 0.0015 {
                has_pos_y = true;
            }
        }
    }
    assert!(has_pos_y && has_neg_y, "expected top (+Y) and bottom (-Y) 3D polarity vertices");
}

#[test]
fn test_v2520_dc_sensitivity_divider_exact_and_cir() {
    // Voltage divider: Vout = Vin * R2 / (R1 + R2), R1=3k, R2=1k, Vin=10V => Vout = 2.5V
    // Exact relative sensitivities: S_Vin = +1.0000, S_R1 = -0.7500, S_R2 = +0.7500
    let dsl = r#"
        board "Divider Sensitivity" { size: 40mm x 26mm; layers: 2 }
        parts {
            R1: res_0603 = 3k
            R2: res_0603 = 1k
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, R2.1 }
            GND  { R2.2 }
        }
        sim {
            supply VIN = dc(10V)
            op
            sens output(VOUT)
        }
    "#;
    let c = parse_kirch(dsl).expect("parse divider sens");
    let sim = run_all_simulations(&c).expect("sim divider sens");
    assert_eq!(sim.sensitivity.len(), 1);
    let sr = &sim.sensitivity[0];
    assert_eq!(sr.output_net, "VOUT");
    assert!((sr.output_voltage_v - 2.5).abs() < 1e-6);

    // Must be sorted descending by |rel_sens|: V_VIN (1.0) first, then R1/R2 (0.75)
    assert_eq!(sr.entries[0].element, "V_VIN");
    assert!((sr.entries[0].rel_sens - 1.0).abs() < 1e-4, "S_Vin={}", sr.entries[0].rel_sens);
    assert!((sr.entries[0].abs_sens - 0.25).abs() < 1e-6);

    let find = |name: &str| sr.entries.iter().find(|e| e.element == name).expect("entry");
    let r1 = find("R1");
    let r2 = find("R2");
    assert!(((r1.rel_sens - (-0.75)) / 0.75).abs() < 1e-4, "S_R1={}", r1.rel_sens);
    assert!(((r2.rel_sens - 0.75) / 0.75).abs() < 1e-4, "S_R2={}", r2.rel_sens);
    // Exact abs_sens: dV/dR1 = -10*1000 / 4000^2 = -6.25e-4 V/Ohm; dV/dR2 = +10*3000 / 4000^2 = +1.875e-3 V/Ohm
    assert!(((r1.abs_sens - (-6.25e-4)) / 6.25e-4).abs() < 1e-4);
    assert!(((r2.abs_sens - 1.875e-3) / 1.875e-3).abs() < 1e-4);

    // SPICE3 .cir export includes `.SENS V(VOUT)`
    let cir = export_spice_cir(dsl).expect("export sens cir");
    assert!(cir.contains(".SENS V(VOUT)"), "missing .SENS card:\n{cir}");

    // WASM JSON API exposes `simulation.sensitivity`
    let j_str = compile_and_simulate_json(dsl).expect("wasm sens json");
    assert!(j_str.contains("\"sensitivity\"") && j_str.contains("\"rel_sens\""));
}

#[test]
fn test_v2520_dc_sensitivity_nonlinear_diode_and_vcvs_vs_finite_diff() {
    // 1. Nonlinear Silicon Diode + Parallel Resistor network vs central finite difference (< 0.1% err)
    let make_diode_dsl = |vin: f64, r1: f64, r2: f64| {
        format!(
            r#"
            board "Nonlinear Diode Sens" {{ size: 40mm x 26mm; layers: 2 }}
            parts {{
                R1: res_0603 = {r1:.6}
                R2: res_0603 = {r2:.6}
                D1: diode_sod123 = 1N4148 (is=2.52e-9, n=1.75)
            }}
            nets {{
                VIN  {{ R1.1 }}
                VOUT {{ R1.2, R2.1, D1.A }}
                GND  {{ R2.2, D1.K }}
            }}
            sim {{
                supply VIN = dc({vin:.6})
                op
                sens output(VOUT)
            }}
        "#
        )
    };
    let (vin0, r1_0, r2_0) = (5.0, 1000.0, 2000.0);
    let c_d = parse_kirch(&make_diode_dsl(vin0, r1_0, r2_0)).expect("parse diode sens");
    let sim_d = run_all_simulations(&c_d).expect("sim diode sens");
    let sr_d = &sim_d.sensitivity[0];

    let eval_diode_vout = |vin: f64, r1: f64, r2: f64| -> f64 {
        let c = parse_kirch(&make_diode_dsl(vin, r1, r2)).expect("parse fd");
        run_all_simulations(&c).expect("sim fd").op.expect("op").node_voltages["VOUT"]
    };
    let delta = 1e-4;
    let fd_vin = (eval_diode_vout(vin0 * (1.0 + delta), r1_0, r2_0)
        - eval_diode_vout(vin0 * (1.0 - delta), r1_0, r2_0))
        / (2.0 * vin0 * delta);
    let fd_r1 = (eval_diode_vout(vin0, r1_0 * (1.0 + delta), r2_0)
        - eval_diode_vout(vin0, r1_0 * (1.0 - delta), r2_0))
        / (2.0 * r1_0 * delta);
    let fd_r2 = (eval_diode_vout(vin0, r1_0, r2_0 * (1.0 + delta))
        - eval_diode_vout(vin0, r1_0, r2_0 * (1.0 - delta)))
        / (2.0 * r2_0 * delta);

    let find_d = |n: &str| sr_d.entries.iter().find(|e| e.element == n).expect("entry").abs_sens;
    assert!(((find_d("V_VIN") - fd_vin) / fd_vin).abs() < 1e-3, "diode dV/dVin adj={} vs fd={fd_vin}", find_d("V_VIN"));
    assert!(((find_d("R1") - fd_r1) / fd_r1).abs() < 1e-3, "diode dV/dR1 adj={} vs fd={fd_r1}", find_d("R1"));
    assert!(((find_d("R2") - fd_r2) / fd_r2).abs() < 1e-3, "diode dV/dR2 adj={} vs fd={fd_r2}", find_d("R2"));

    // 2. Closed-loop VCVS feedback amplifier (including E1.gain sensitivity!) vs central finite diff (< 0.1%)
    let make_vcvs_dsl = |vin: f64, r1: f64, r2: f64, gain: f64| {
        format!(
            r#"
            board "VCVS Feedback Sens" {{ size: 40mm x 26mm; layers: 2 }}
            parts {{
                R1: res_0603 = {r1:.6}
                R2: res_0603 = {r2:.6}
            }}
            nets {{
                VIN  {{ }}
                VF   {{ R1.1, R2.1 }}
                VOUT {{ R2.2 }}
                GND  {{ R1.2 }}
            }}
            sim {{
                supply VIN = dc({vin:.6})
                vcvs E1 (VOUT, GND, VIN, VF) gain={gain:.6}
                op
                sens output(VOUT)
            }}
        "#
        )
    };
    let (v0, rg0, rf0, a0) = (1.0, 1000.0, 9000.0, 200.0);
    let c_v = parse_kirch(&make_vcvs_dsl(v0, rg0, rf0, a0)).expect("parse vcvs sens");
    let sim_v = run_all_simulations(&c_v).expect("sim vcvs sens");
    let sr_v = &sim_v.sensitivity[0];

    let eval_vcvs = |vin: f64, r1: f64, r2: f64, g: f64| -> f64 {
        let c = parse_kirch(&make_vcvs_dsl(vin, r1, r2, g)).expect("parse vcvs fd");
        run_all_simulations(&c).expect("sim vcvs fd").op.expect("op").node_voltages["VOUT"]
    };
    let fd_v_r1 = (eval_vcvs(v0, rg0 * (1.0 + delta), rf0, a0) - eval_vcvs(v0, rg0 * (1.0 - delta), rf0, a0))
        / (2.0 * rg0 * delta);
    let fd_v_r2 = (eval_vcvs(v0, rg0, rf0 * (1.0 + delta), a0) - eval_vcvs(v0, rg0, rf0 * (1.0 - delta), a0))
        / (2.0 * rf0 * delta);
    let fd_v_a = (eval_vcvs(v0, rg0, rf0, a0 * (1.0 + delta)) - eval_vcvs(v0, rg0, rf0, a0 * (1.0 - delta)))
        / (2.0 * a0 * delta);

    let find_v = |n: &str| sr_v.entries.iter().find(|e| e.element == n).expect("entry").abs_sens;
    assert!(((find_v("R1") - fd_v_r1) / fd_v_r1).abs() < 1e-3, "vcvs dV/dR1 adj={} vs fd={fd_v_r1}", find_v("R1"));
    assert!(((find_v("R2") - fd_v_r2) / fd_v_r2).abs() < 1e-3, "vcvs dV/dR2 adj={} vs fd={fd_v_r2}", find_v("R2"));
    assert!(((find_v("E1") - fd_v_a) / fd_v_a).abs() < 1e-3, "vcvs dV/dA adj={} vs fd={fd_v_a}", find_v("E1"));
}

#[test]
fn test_v2521_spice_tf_linear_t_network_and_nonlinear_vcvs_exact() {
    // 1. T-network exact analytical verification (< 0.01% error):
    // R1=2k, R2=3k, R3=1k, R4=4k => Rin=3875 Ohm, Av=12/31, Rout=44000/31 Ohm
    let t_dsl = r#"
        board "T-Network TF" { size: 42mm x 28mm; layers: 2 }
        parts {
            R1: res_0603 = 2k
            R2: res_0603 = 3k
            R3: res_0603 = 1k
            R4: res_0603 = 4k
        }
        nets {
            VIN  { R1.1 }
            VMID { R1.2, R2.1, R3.1 }
            VOUT { R3.2, R4.1 }
            GND  { R2.2, R4.2 }
        }
        sim {
            supply VIN = dc(10V)
            op
            tf output(VOUT) input(V_VIN)
        }
    "#;
    let c_t = parse_kirch(t_dsl).expect("parse T-network tf");
    let sim_t = run_all_simulations(&c_t).expect("sim T-network tf");
    assert_eq!(sim_t.transfer_functions.len(), 1);
    let tf = &sim_t.transfer_functions[0];
    let exp_av = 12.0 / 31.0;
    let exp_rin = 3875.0;
    let exp_rout = 44_000.0 / 31.0;
    assert!(((tf.gain - exp_av) / exp_av).abs() < 1e-4, "Av={} vs {exp_av}", tf.gain);
    assert!(((tf.r_in_ohm - exp_rin) / exp_rin).abs() < 1e-4, "Rin={} vs {exp_rin}", tf.r_in_ohm);
    assert!(((tf.r_out_ohm - exp_rout) / exp_rout).abs() < 1e-4, "Rout={} vs {exp_rout}", tf.r_out_ohm);

    let cir = export_spice_cir(t_dsl).expect("export tf cir");
    assert!(cir.contains(".TF V(VOUT) V_VIN"), "missing .TF card:\n{cir}");
    let json_s = compile_and_simulate_json(t_dsl).expect("wasm tf json");
    assert!(json_s.contains("\"transfer_function\"") && json_s.contains("\"r_out_ohm\""));

    // 2. Nonlinear Silicon Diode network vs small-perturbation finite difference (< 0.1%)
    let make_diode = |vin: f64, i_out: f64| {
        format!(
            r#"
            board "Nonlinear Diode TF" {{ size: 40mm x 26mm; layers: 2 }}
            parts {{
                R1: res_0603 = 1k
                R2: res_0603 = 2k
                D1: diode_sod123 = 1N4148 (is=2.52e-9, n=1.75)
            }}
            nets {{
                VIN  {{ R1.1 }}
                VOUT {{ R1.2, R2.1, D1.A }}
                GND  {{ R2.2, D1.K }}
            }}
            sim {{
                supply VIN = dc({vin:.8})
                isource ITEST(GND, VOUT) = dc({i_out:.10})
                op
                tf output(VOUT) input(VIN)
            }}
        "#
        )
    };
    let c_d = parse_kirch(&make_diode(5.0, 0.0)).expect("parse diode tf");
    let sim_d = run_all_simulations(&c_d).expect("sim diode tf");
    let tf_d = &sim_d.transfer_functions[0];
    let dv = 1e-4;
    let op_p = run_all_simulations(&parse_kirch(&make_diode(5.0 + dv, 0.0)).expect("p")).expect("p").op.expect("op");
    let op_m = run_all_simulations(&parse_kirch(&make_diode(5.0 - dv, 0.0)).expect("m")).expect("m").op.expect("op");
    let fd_av = (op_p.node_voltages["VOUT"] - op_m.node_voltages["VOUT"]) / (2.0 * dv);
    let fd_iin = ((-op_p.source_currents["V_VIN"]) - (-op_m.source_currents["V_VIN"])) / (2.0 * dv);
    let fd_rin = 1.0 / fd_iin;
    let di = 1e-7;
    let op_ip = run_all_simulations(&parse_kirch(&make_diode(5.0, di)).expect("ip")).expect("ip").op.expect("op");
    let op_im = run_all_simulations(&parse_kirch(&make_diode(5.0, -di)).expect("im")).expect("im").op.expect("op");
    let fd_rout = (op_ip.node_voltages["VOUT"] - op_im.node_voltages["VOUT"]) / (2.0 * di);
    assert!(((tf_d.gain - fd_av) / fd_av).abs() < 1e-3, "diode Av={} vs fd={fd_av}", tf_d.gain);
    assert!(((tf_d.r_in_ohm - fd_rin) / fd_rin).abs() < 1e-3, "diode Rin={} vs fd={fd_rin}", tf_d.r_in_ohm);
    assert!(((tf_d.r_out_ohm - fd_rout) / fd_rout).abs() < 1e-3, "diode Rout={} vs fd={fd_rout}", tf_d.r_out_ohm);

    // 3. VCVS feedback amplifier output impedance reduction: Ro=100, A=200, beta=0.1 => Rout = (100/21) || 10k
    let fb_dsl = r#"
        board "VCVS Feedback TF" { size: 40mm x 26mm; layers: 2 }
        parts {
            R1: res_0603 = 1k
            R2: res_0603 = 9k
            RO: res_0603 = 100
        }
        nets {
            VIN  { }
            VF   { R1.1, R2.1 }
            VINT { RO.1 }
            VOUT { RO.2, R2.2 }
            GND  { R1.2 }
        }
        sim {
            supply VIN = dc(1V)
            vcvs E1 (VINT, GND, VIN, VF) gain=200
            op
            tf output(VOUT) input(V_VIN)
        }
    "#;
    let c_fb = parse_kirch(fb_dsl).expect("parse fb tf");
    let sim_fb = run_all_simulations(&c_fb).expect("sim fb tf");
    let tf_fb = &sim_fb.transfer_functions[0];
    // Exact Rout = 1 / (1/100 + 200*0.1/100 + 1/10000) = 1 / (0.2101) = 4.759638 Ohm
    let exp_fb_rout = 1.0 / (0.01 + 0.2 + 1e-4);
    assert!(
        ((tf_fb.r_out_ohm - exp_fb_rout) / exp_fb_rout).abs() < 5e-4,
        "VCVS feedback Rout={} vs {exp_fb_rout}",
        tf_fb.r_out_ohm
    );
}

#[test]
fn test_v2521_board_cutout_six_views_router_avoidance_and_hv_creepage() {
    // 1. Full pipeline with internal mechanical cutout slot across all 6 views + router/pour avoidance
    let dsl = r#"
        board "HV Isolation Cutout" {
            size: 50mm x 30mm
            layers: 2
            cutout "HV_SLOT" (24mm, 7mm, 2mm, 16mm)
        }
        parts {
            R1: res_0805 = 10k @ (14mm, 15mm, 0deg)
            R2: res_0805 = 10k @ (36mm, 15mm, 0deg)
        }
        nets {
            VIN  { R1.1 }
            VMID { R1.2, R2.1 }
            GND  { R2.2 } @pour
        }
        sim {
            supply VIN = dc(5V)
            op
        }
    "#;
    let tmp = std::env::temp_dir().join("kirch_v2521_cutout");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build_opts(dsl, None, &tmp, true, true, false).expect("build cutout");
    assert_eq!(out.eval.drc_errors(), 0, "DRC errors: {:?}", out.eval.drc);

    let slot = out.circuit.board.cutouts[0].rect;
    // Verify 0 traces and 0 copper pour strips intrude into the cutout slot
    for tr in &out.board.traces {
        let d = kirch::math::segment_to_rect_dist(
            kirch::math::Point::new(tr.x0, tr.y0),
            kirch::math::Point::new(tr.x1, tr.y1),
            slot,
        );
        assert!(d >= tr.width * 0.5 + 0.15, "trace intruded into cutout slot: d={d}");
    }
    for pour in &out.board.pours {
        for r in 0..pour.rows {
            for c in 0..pour.cols {
                if pour.cells[r * pour.cols + c] {
                    let cx = (c as f64 + 0.5) * pour.resolution_mm;
                    let cy = (r as f64 + 0.5) * pour.resolution_mm;
                    assert!(
                        !(cx >= slot.min_x && cx <= slot.max_x && cy >= slot.min_y && cy <= slot.max_y),
                        "copper pour cell ({cx:.2},{cy:.2}) intruded into cutout slot"
                    );
                }
            }
        }
    }

    // Verify all 6 views contain the cutout geometry
    let edge_file = out
        .artifacts
        .export
        .gerber_files
        .iter()
        .find(|p| p.to_string_lossy().contains("Edge.Cuts"))
        .expect("Edge.Cuts");
    let edge_txt = fs::read_to_string(edge_file).expect("read Edge.Cuts");
    assert!(edge_txt.contains("X24000000Y7000000D02*"), "Edge.Cuts missing cutout:\n{edge_txt}");
    let dxf_txt = fs::read_to_string(&out.artifacts.export.board_dxf).expect("read dxf");
    assert!(dxf_txt.contains("CUTOUTS") && dxf_txt.contains("24.0000"), "DXF missing cutout");
    let kpcb_txt = fs::read_to_string(&out.artifacts.export.kicad_pcb).expect("read kicad_pcb");
    assert!(kpcb_txt.contains("(gr_rect (start ") && kpcb_txt.contains("(layer \"Edge.Cuts\")"));
    let asm_txt = fs::read_to_string(&out.artifacts.export.assembly_top_svg).expect("read asm");
    assert!(asm_txt.contains(r#"class="cutout""#), "assembly SVG missing cutout");
    let html_txt = fs::read_to_string(out.artifacts.html_viewer.as_ref().expect("html")).expect("read html");
    assert!(html_txt.contains("\"cutouts\"") && html_txt.contains("HV_SLOT"));
    let _ = fs::remove_dir_all(&tmp);

    // 2. Cutout-aware HV creepage DRC-HV verification (400V requires 1.50mm surface creepage)
    let hv_dsl = r#"
        board "HV Creepage Slot" { size: 44mm x 26mm; layers: 2 }
        parts {
            R1: res_0805 = 100k @ (10mm, 13mm, 0deg)
            R2: res_0805 = 100k @ (34mm, 13mm, 0deg)
        }
        nets {
            HV400 { R1.1 }
            MID   { R1.2, R2.1 }
            GND   { R2.2 }
        }
        sim {
            supply HV400 = dc(400V)
            op
        }
    "#;
    let mut c_hv = parse_kirch(hv_dsl).expect("parse hv");
    let op_v = run_all_simulations(&c_hv).expect("sim hv").op.expect("op").node_voltages;
    let mut board = auto_place_pcb(&c_hv, 0);
    // Two parallel traces 1.20mm copper-edge gap apart (< 1.50mm required for 400V, >= 0.75mm air clearance)
    board.traces = vec![
        kirch::pcb::TraceSegment { net_idx: 0, layer: kirch::pcb::CopperLayer::FCu, x0: 20.0, y0: 10.0, x1: 20.0, y1: 16.0, width: 0.20 },
        kirch::pcb::TraceSegment { net_idx: 2, layer: kirch::pcb::CopperLayer::FCu, x0: 21.4, y0: 10.0, x1: 21.4, y1: 16.0, width: 0.20 },
    ];
    // Without slot -> DRC-HV violation!
    let d_noslot = kirch::check::run_hv_clearance_drc(&c_hv, &board, &op_v);
    assert_eq!(d_noslot.len(), 1, "expected DRC-HV without cutout slot, got {d_noslot:?}");
    assert_eq!(d_noslot[0].code, "DRC-HV");

    // Add physical 0.6mm x 8.0mm isolation slot between the traces -> creepage > 4.5mm >= 1.50mm -> 0 violations!
    c_hv.board.cutouts.push(kirch::circuit::BoardCutout {
        name: "ISO".to_string(),
        rect: kirch::math::Rect::new(20.4, 9.0, 21.0, 17.0),
    });
    let creep = kirch::check::compute_hv_creepage_mm(
        kirch::math::Point::new(20.0, 13.0),
        kirch::math::Point::new(21.4, 13.0),
        &c_hv.board.cutouts,
    );
    assert!(creep > 8.0, "expected creepage around 8mm slot > 8.0mm, got {creep:.3}mm");
    let d_slotted = kirch::check::run_hv_clearance_drc(&c_hv, &board, &op_v);
    assert!(d_slotted.is_empty(), "expected 0 DRC-HV with adequate HV cutout slot, got {d_slotted:?}");

    // Air-arc guard: if gap drops to 0.40mm (< 0.50 * 1.50 = 0.75mm), even a slot cannot prevent air breakdown!
    board.traces[1].x0 = 20.6;
    board.traces[1].x1 = 20.6;
    c_hv.board.cutouts[0].rect = kirch::math::Rect::new(20.15, 9.0, 20.45, 17.0);
    let d_arc = kirch::check::run_hv_clearance_drc(&c_hv, &board, &op_v);
    assert_eq!(d_arc.len(), 1, "expected DRC-HV when air gap < 50% of HV spec");
}

#[test]
fn test_v2522_2d_thermal_pde_energy_conservation_coupling_and_png() {
    let make_board = |x1: f64, y1: f64, x2: f64, y2: f64| {
        format!(
            r#"
            board "Thermal PDE Test" {{
                size: 50mm x 40mm
                layers: 2
            }}
            parts {{
                R1: res_1206 = 25 @ ({x1:.1}mm, {y1:.1}mm, 0deg)
                R2: res_1206 = 25 @ ({x2:.1}mm, {y2:.1}mm, 0deg)
            }}
            nets {{
                VIN {{ R1.1, R2.1 }}
                GND {{ R1.2, R2.2 }}
            }}
            sim {{
                supply VIN = dc(5V)
                op
            }}
        "#
        )
    };
    // Each resistor: V=5V, R=25 Ohm => P=1.0W each, P_total = 2.0W on 50x40mm (A = 2e-3 m^2)
    // Exact global energy balance: T_avg - T_amb = P_total / (2 * 12 * A) = 2.0 / 0.048 = 41.6667 C
    let close_dsl = make_board(23.0, 20.0, 27.0, 20.0);
    let far_dsl = make_board(8.0, 8.0, 42.0, 32.0);

    let c_close = parse_kirch(&close_dsl).expect("parse close");
    let mut b_close = auto_place_pcb(&c_close, 0);
    route_pcb(&c_close, &mut b_close, 4);
    let ev_close = evaluate_hardware(&c_close, &mut b_close, false);

    let c_far = parse_kirch(&far_dsl).expect("parse far");
    let mut b_far = auto_place_pcb(&c_far, 0);
    route_pcb(&c_far, &mut b_far, 4);
    let ev_far = evaluate_hardware(&c_far, &mut b_far, false);

    let expected_rise = 2.0 / (24.0 * 0.050 * 0.040);
    let actual_rise = ev_close.thermal_map.t_avg_c - ev_close.thermal_map.t_amb_c;
    assert!(
        ((actual_rise - expected_rise) / expected_rise).abs() < 0.01,
        "global thermal energy conservation failed: actual_rise={actual_rise:.4}C vs expected={expected_rise:.4}C"
    );
    // Thermal crosstalk: closely spaced 1W resistors must run significantly hotter at peak than far apart!
    assert!(
        ev_close.thermal_map.t_max_c > ev_far.thermal_map.t_max_c + 5.0,
        "expected thermal coupling close ({:.2}C) > far ({:.2}C) + 5C",
        ev_close.thermal_map.t_max_c,
        ev_far.thermal_map.t_max_c
    );
    assert!(
        ev_close.thermal_map.t_max_c > 85.0
            && ev_close.thermal.iter().any(|d| d.code == "THERM-003"),
        "expected THERM-003 hotspot warning for close 2W board (Tmax={:.2}C), got {:?}",
        ev_close.thermal_map.t_max_c,
        ev_close.thermal
    );

    // Full build outputs valid `thermal_map.png` and WASM JSON exposes `thermal_map`
    let tmp = std::env::temp_dir().join("kirch_v2522_thermal");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build(&close_dsl, &tmp, false).expect("build thermal");
    let png = fs::read(&out.artifacts.thermal_map_png).expect("read thermal_map.png");
    assert!(png.len() > 200 && &png[..8] == b"\x89PNG\r\n\x1a\n", "invalid thermal_map.png");
    let _ = fs::remove_dir_all(&tmp);

    let wasm_j = evaluate_dsl_json(&close_dsl, false).expect("wasm thermal json");
    assert!(wasm_j.contains("\"thermal_map\"") && wasm_j.contains("\"hotspot_mm\""));
}

#[test]
fn test_v2522_spice_tc1_tc2_drift_and_rf_rollett_stability_k() {
    // 1. Resistor TC1/TC2 temperature drift exact closed-form check (< 0.01%)
    let tc_dsl = r#"
        board "TC1/TC2 Drift" { size: 40mm x 26mm; layers: 2 }
        parts {
            R1: res_0603 = 1k (tc1=1000ppm, tc2=2e-6)
            R2: res_0603 = 1k (tc1=0, tc2=0)
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, R2.1 }
            GND  { R2.2 }
        }
        sim {
            supply VIN = dc(10V)
            op
            temp -20C..100C step 20C probe(VOUT)
        }
    "#;
    let c_tc = parse_kirch(tc_dsl).expect("parse tc");
    let sim_tc = run_all_simulations(&c_tc).expect("sim tc");
    let ts = &sim_tc.temp_sweeps[0];
    let last_idx = ts.temps_c.len() - 1;
    assert!((ts.temps_c[last_idx] - 100.0).abs() < 1e-6);
    let dt = 100.0 - kirch::spice::T_NOM_C;
    let r1_hot = 1000.0 * (1.0 + 1e-3 * dt + 2e-6 * dt * dt);
    let exp_vout = 10.0 * (1000.0 / (r1_hot + 1000.0));
    let act_vout = ts.traces["VOUT"][last_idx];
    assert!(
        ((act_vout - exp_vout) / exp_vout).abs() < 1e-4,
        "TC1/TC2 Vout={act_vout:.6}V vs exact {exp_vout:.6}V"
    );

    // 2. Passive 6dB matched T-attenuator: unconditionally stable (K > 1, |Delta| < 1)
    let atten_dsl = r#"
        board "6dB RF Attenuator" { size: 40mm x 26mm; layers: 2 }
        parts {
            R1: res_0603 = 16.61
            R2: res_0603 = 16.61
            R3: res_0603 = 66.94
        }
        nets {
            P1  { R1.1 }
            MID { R1.2, R2.1, R3.1 }
            P2  { R2.2 }
            GND { R3.2 }
        }
        sim {
            sparam 1MHz..100MHz pts 20 z0=50ohm port1(P1) port2(P2)
        }
    "#;
    let c_att = parse_kirch(atten_dsl).expect("parse atten");
    let sim_att = run_all_simulations(&c_att).expect("sim atten");
    let sp_att = &sim_att.sparams[0];
    assert!(sp_att.unconditionally_stable, "passive 6dB attenuator must be unconditionally stable");
    // Analytical: |S21| = |S12| = 0.5012 => |Delta| = 0.2512, K = (1 + 0.2512^2) / (2 * 0.2512) = 2.116
    assert!(sp_att.min_rollett_k > 2.0 && sp_att.min_rollett_k < 2.25, "K={}", sp_att.min_rollett_k);
    assert!(sp_att.max_delta_mag < 0.30, "|Delta|={}", sp_att.max_delta_mag);
    let diags_att = audit_pdn_impedance(&sim_att);
    assert!(diags_att.iter().all(|d| d.code != "SIM-RFSTAB"));

    // 3. Potentially unstable active RF amplifier (high gm + feedback capacitor -> K < 1 -> SIM-RFSTAB!)
    let amp_dsl = r#"
        board "Active RF Amp" { size: 40mm x 26mm; layers: 2 }
        parts {
            R1: res_0603 = 500
            R2: res_0603 = 500
            CFB: cap_0603 = 10pF
        }
        nets {
            P1  { R1.1, CFB.1 }
            P2  { R2.1, CFB.2 }
            GND { R1.2, R2.2 }
        }
        sim {
            vccs G1 (P2, GND, P1, GND) gm=0.12
            sparam 10MHz..500MHz pts 40 z0=50ohm port1(P1) port2(P2)
        }
    "#;
    let c_amp = parse_kirch(amp_dsl).expect("parse rf amp");
    let sim_amp = run_all_simulations(&c_amp).expect("sim rf amp");
    let sp_amp = &sim_amp.sparams[0];
    assert!(
        !sp_amp.unconditionally_stable && sp_amp.min_rollett_k < 1.0,
        "expected potentially unstable RF amp (K < 1), got K={:.4}, |Delta|={:.4}",
        sp_amp.min_rollett_k,
        sp_amp.max_delta_mag
    );
    let diags_amp = audit_pdn_impedance(&sim_amp);
    assert!(
        diags_amp.iter().any(|d| d.code == "SIM-RFSTAB"),
        "expected SIM-RFSTAB warning, got {diags_amp:?}"
    );
    let json_s = compile_and_simulate_json(amp_dsl).expect("wasm sparam json");
    assert!(json_s.contains("\"min_rollett_k\"") && json_s.contains("\"unconditionally_stable\""));
}

#[test]
fn test_v2523_rc_group_delay_exact_and_rf_smith_chart_png() {
    // 1. 1st-order RC LPF: R=1k, C=100nF => tau = RC = 100 us; tau_g(0) = 100 us, tau_g(fc) = 50 us (< 1% err)
    let rc_dsl = r#"
        board "RC Group Delay" { size: 40mm x 26mm; layers: 2 }
        parts {
            R1: res_0603 = 1k
            C1: cap_0603 = 100nF
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, C1.1 }
            GND  { C1.2 }
        }
        sim {
            supply VIN = ac(1V)
            ac 10Hz..100kHz pts 120 input(V_VIN) output(VOUT)
        }
    "#;
    let c_rc = parse_kirch(rc_dsl).expect("parse rc gd");
    let sim_rc = run_all_simulations(&c_rc).expect("sim rc gd");
    let ac = &sim_rc.ac[0];
    let tau = 100e-6;
    assert!(
        ((ac.group_delay_low_s - tau) / tau).abs() < 0.01,
        "low-freq group delay={}s vs exact 100us",
        ac.group_delay_low_s
    );
    let gd_fc = ac.group_delay_at_cutoff_s.expect("group delay at cutoff");
    assert!(
        ((gd_fc - 0.5 * tau) / (0.5 * tau)).abs() < 0.01,
        "cutoff group delay={gd_fc}s vs exact 50us"
    );
    let wasm_j = compile_and_simulate_json(rc_dsl).expect("wasm ac gd json");
    assert!(wasm_j.contains("\"group_delay_low_s\"") && wasm_j.contains("\"group_delay_at_cutoff_s\""));

    // 2. RF 2-port LC filter generates valid `smith_chart.png` and S21 group delay
    let rf_dsl = r#"
        board "RF LC Smith" { size: 42mm x 28mm; layers: 2 }
        parts {
            L1: ind_0805 = 1.125uH
            C1: cap_0603 = 450pF
        }
        nets {
            P1  { L1.1 }
            P2  { L1.2, C1.1 }
            GND { C1.2 } @pour
        }
        sim {
            sparam 1MHz..100MHz pts 60 z0=50ohm port1(P1) port2(P2)
        }
    "#;
    let tmp = std::env::temp_dir().join("kirch_v2523_smith");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build(rf_dsl, &tmp, true).expect("build rf smith");
    assert_eq!(out.artifacts.smith_pngs.len(), 1);
    let png = fs::read(&out.artifacts.smith_pngs[0]).expect("read smith_chart.png");
    assert!(png.len() > 5000 && &png[..8] == b"\x89PNG\r\n\x1a\n", "invalid smith_chart.png");
    assert!(out.sim.sparams[0].group_delay_low_s > 0.0);
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v2523_copper_balance_dfm_cu_and_html_thermal_overlay() {
    // 1. Balanced built-in board has 0 DFM-CU false alarms
    let ldo_src = fs::read_to_string("examples/01_usbc_ldo.kirch").expect("read ldo");
    let c_ldo = parse_kirch(&ldo_src).expect("parse ldo");
    let mut b_ldo = auto_place_pcb(&c_ldo, 0);
    route_pcb(&c_ldo, &mut b_ldo, 6);
    kirch::pcb_render::generate_copper_pours(&c_ldo, &mut b_ldo);
    let bal_ok = kirch::dfm::compute_copper_balance(&b_ldo);
    assert!(!bal_ok.exceeds_limit, "balanced LDO board should not trigger DFM-CU: {bal_ok:?}");

    // 2. Deliberately imbalanced board (F.Cu poured, B.Cu stripped) triggers DFM-CU warning!
    b_ldo.pours.retain(|p| p.layer == kirch::pcb::CopperLayer::FCu);
    let bal_bad = kirch::dfm::compute_copper_balance(&b_ldo);
    assert!(
        bal_bad.exceeds_limit && bal_bad.imbalance_pct > 25.0,
        "expected copper imbalance > 25%, got {bal_bad:?}"
    );
    let ev_bad = evaluate_hardware(&c_ldo, &mut b_ldo, false);
    assert!(
        ev_bad.drc.iter().any(|d| d.code == "DFM-CU"),
        "expected DFM-CU warning on imbalanced copper layers, got {:?}",
        ev_bad.drc
    );
    let dfm_j = kirch::dfm::dfm_to_json(&kirch::dfm::analyze_dfm(&c_ldo, Some(&b_ldo), 10)).to_compact_string();
    assert!(dfm_j.contains("\"copper_balance\"") && dfm_j.contains("\"imbalance_pct\""));

    // 3. Zero-CDN HTML5 viewer includes toggleable Thermal IR overlay (`id="lH"` + `th` grid)
    let tmp = std::env::temp_dir().join("kirch_v2523_html_thermal");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build_opts(&ldo_src, None, &tmp, true, true, false).expect("build html thermal");
    let html = fs::read_to_string(out.artifacts.html_viewer.as_ref().expect("html")).expect("read html");
    assert!(html.contains(r#"id="lH""#) && html.contains(">Thermal</label>"));
    assert!(html.contains("\"th\":{") && html.contains("\"hx\":"));
    assert!(!html.contains("<script src") && !html.contains("https://"));
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v2524_power_efficiency_exact_90pct_ripple_losses_and_sim_eff() {
    // 1. Series loss network: Vin=10V, Rs=1 Ohm, RL=9 Ohm => Pin=10W, Pout=9W, eta=90.00% (< 0.1% err)
    let exact_dsl = r#"
        board "Series Efficiency 90pct" { size: 40mm x 26mm; layers: 2 }
        parts {
            RS: res_1206 = 1
            RL: res_1206 = 9
        }
        nets {
            VIN  { RS.1 }
            VOUT { RS.2, RL.1 }
            GND  { RL.2 }
        }
        sim {
            supply VIN = dc(10V)
            op
            tran 0s..1ms step 25us probe(VOUT)
            efficiency input(V_VIN) load(RL) min_eff=85 window_pct=25
        }
    "#;
    let c_ex = parse_kirch(exact_dsl).expect("parse exact eff");
    let sim_ex = run_all_simulations(&c_ex).expect("sim exact eff");
    assert_eq!(sim_ex.efficiency.len(), 1);
    let eff = &sim_ex.efficiency[0];
    assert!(
        (eff.efficiency_pct - 90.0).abs() < 0.1,
        "expected 90.00% efficiency, got {:.4}%",
        eff.efficiency_pct
    );
    assert!((eff.p_in_w - 10.0).abs() < 1e-3 && (eff.p_out_w - 9.0).abs() < 1e-3);
    assert!((eff.p_loss_w - 1.0).abs() < 1e-3);
    assert!(eff.meets_spec && audit_pdn_impedance(&sim_ex).iter().all(|d| d.code != "SIM-EFF"));
    assert_eq!(eff.losses[0].designator, "RS");
    assert!((eff.losses[0].loss_share_pct - 100.0).abs() < 0.2);

    let wasm_j = compile_and_simulate_json(exact_dsl).expect("wasm eff json");
    assert!(wasm_j.contains("\"efficiency\"") && wasm_j.contains("\"loss_share_pct\""));

    // 2. Pulsed switching rectifier + RC filter -> non-zero ripple, multi-part losses & SIM-EFF trigger
    let sw_dsl = r#"
        board "Pulsed Rectifier Efficiency" { size: 42mm x 28mm; layers: 2 }
        parts {
            RS: res_0805 = 4
            D1: schottky_sod123 = SS14
            C1: cap_0805 = 22uF
            RL: res_0805 = 10
        }
        nets {
            VIN  { RS.1 }
            VA   { RS.2, D1.A }
            VOUT { D1.K, C1.1, RL.1 }
            GND  { C1.2, RL.2 }
        }
        sim {
            supply VIN = pulse(v1=0V, v2=10V, delay=0s, rise=1us, fall=1us, width=50us, period=100us)
            tran 0s..2ms step 5us uic probe(VOUT)
            efficiency input(V_VIN) load(RL) min_eff=90 window_pct=25
        }
    "#;
    let c_sw = parse_kirch(sw_dsl).expect("parse sw eff");
    let sim_sw = run_all_simulations(&c_sw).expect("sim sw eff");
    let eff_sw = &sim_sw.efficiency[0];
    assert!(eff_sw.output_ripple_pct > 0.1, "expected non-zero ripple, got {:.4}%", eff_sw.output_ripple_pct);
    assert!(eff_sw.losses.iter().any(|l| l.designator == "RS") && eff_sw.losses.iter().any(|l| l.designator == "D1"));
    assert!(!eff_sw.meets_spec && eff_sw.efficiency_pct < 90.0 && eff_sw.efficiency_pct > 30.0);
    let diags_sw = audit_pdn_impedance(&sim_sw);
    assert!(
        diags_sw.iter().any(|d| d.code == "SIM-EFF"),
        "expected SIM-EFF warning when eta={:.2}% < 90%, got {diags_sw:?}",
        eff_sw.efficiency_pct
    );
}

#[test]
fn test_v2524_thermal_vias_drc_zero_and_2d_pde_temp_drop() {
    let make_dsl = |tv: bool| {
        format!(
            r#"
            board "Thermal Vias Coupling" {{
                size: 50mm x 40mm
                layers: 2
                thermal_vias: {tv}
            }}
            parts {{
                R1: res_1206 = 25 @ (22mm, 20mm, 0deg)
                R2: res_1206 = 25 @ (28mm, 20mm, 0deg)
            }}
            nets {{
                VIN {{ R1.1, R2.1 }}
                GND {{ R1.2, R2.2 }} @pour
            }}
            sim {{
                supply VIN = dc(5V)
                op
            }}
        "#
        )
    };

    let c_off = parse_kirch(&make_dsl(false)).expect("parse off");
    let mut b_off = auto_place_pcb(&c_off, 0);
    route_pcb(&c_off, &mut b_off, 6);
    kirch::pcb_render::generate_copper_pours(&c_off, &mut b_off);
    let ev_off = evaluate_hardware(&c_off, &mut b_off, false);

    let c_on = parse_kirch(&make_dsl(true)).expect("parse on");
    let mut b_on = auto_place_pcb(&c_on, 0);
    route_pcb(&c_on, &mut b_on, 6);
    kirch::pcb_render::generate_copper_pours(&c_on, &mut b_on);
    let ev_on = evaluate_hardware(&c_on, &mut b_on, false);

    assert!(
        b_on.vias.len() >= b_off.vias.len() + 6,
        "expected >=6 thermal vias added (off={}, on={})",
        b_off.vias.len(),
        b_on.vias.len()
    );
    assert_eq!(ev_on.drc_errors(), 0, "thermal vias must produce 0 DRC errors: {:?}", ev_on.drc);

    // Energy conservation still holds (< 1%), while peak hotspot temperature drops > 3°C!
    let expected_rise = 2.0 / (24.0 * 0.050 * 0.040);
    let rise_on = ev_on.thermal_map.t_avg_c - ev_on.thermal_map.t_amb_c;
    assert!(((rise_on - expected_rise) / expected_rise).abs() < 0.01);
    let drop_c = ev_off.thermal_map.t_max_c - ev_on.thermal_map.t_max_c;
    assert!(
        drop_c > 3.0,
        "expected thermal vias to reduce hotspot Tmax by > 3.0°C (off={:.2}°C, on={:.2}°C, drop={drop_c:.2}°C)",
        ev_off.thermal_map.t_max_c,
        ev_on.thermal_map.t_max_c
    );

    // Verify thermal vias are exported cleanly into Excellon drill file
    let drl = kirch::export::generate_excellon_drill(&b_on);
    kirch::export::validate_excellon_syntax(&drl).expect("valid drl with thermal vias");
    assert!(drl.lines().filter(|l| l.starts_with('X')).count() >= b_on.vias.len());
}

#[test]
fn test_v2525_high_speed_trace_and_via_stub_resonance_si_stub_and_examples_clean() {
    // 1. Exact 10.0 mm dangling FR-4 microstrip stub -> f_null = c / (4 * L * sqrt(eps_eff)) < 1% error
    let dsl = r#"
        board "Stub Audit Board" {
            size: 60mm x 40mm
            layers: 2
            thickness: 1.6mm
            er: 4.5
            copper_oz: 1.0
        }
        parts {
            R1: res_0603 = 50 @ (15mm, 20mm, 0deg)
            R2: res_0603 = 50 @ (45mm, 20mm, 0deg)
        }
        nets {
            SIG { R1.2, R2.1 } @impedance(50ohm)
            GND { R1.1, R2.2 } @pour
        }
    "#;
    let c = parse_kirch(dsl).expect("parse stub board");
    let mut board = auto_place_pcb(&c, 0);
    let sig_idx = c.nets.iter().position(|n| n.name == "SIG").expect("SIG");
    let sig_pads: Vec<(f64, f64)> = board
        .pads
        .iter()
        .filter(|p| p.net_idx == Some(sig_idx))
        .map(|p| (p.x, p.y))
        .collect();
    assert_eq!(sig_pads.len(), 2);
    let (p0, p1) = (sig_pads[0], sig_pads[1]);
    let mx = 0.5 * (p0.0 + p1.0);
    let my = 0.5 * (p0.1 + p1.1);

    // Main trace + 10.0 mm perpendicular dangling stub
    board.traces.push(TraceSegment {
        net_idx: sig_idx,
        layer: CopperLayer::FCu,
        x0: p0.0,
        y0: p0.1,
        x1: p1.0,
        y1: p1.1,
        width: 0.25,
    });
    board.traces.push(TraceSegment {
        net_idx: sig_idx,
        layer: CopperLayer::FCu,
        x0: mx,
        y0: my,
        x1: mx,
        y1: my - 10.0,
        width: 0.25,
    });

    let ev_stub = evaluate_hardware(&c, &mut board, false);
    let st = ev_stub
        .si
        .stubs
        .iter()
        .find(|s| s.net_name == "SIG" && s.kind == "trace_stub")
        .expect("expected trace_stub on SIG");
    assert!(
        ((st.length_mm - 10.0) / 10.0).abs() < 0.01,
        "expected 10.0mm stub, got {:.4}mm",
        st.length_mm
    );
    let expected_f_null = 299.792458 / (4.0 * 10.0 * st.eps_eff.sqrt());
    assert!(
        ((st.f_null_ghz - expected_f_null) / expected_f_null).abs() < 0.01,
        "f_null={:.4}GHz vs exact {:.4}GHz (eps_eff={:.3})",
        st.f_null_ghz,
        expected_f_null,
        st.eps_eff
    );
    assert!(st.exceeds_limit && st.f_null_ghz < 5.0);
    assert!(
        ev_stub.si_diags.iter().any(|d| d.code == "SI-STUB"),
        "expected SI-STUB warning, got {:?}",
        ev_stub.si_diags
    );

    // Trim dangling stub -> 0 stubs & SI-STUB clears
    board.traces.pop();
    let ev_clean = evaluate_hardware(&c, &mut board, false);
    assert!(ev_clean.si.stubs.is_empty(), "trimmed board should have 0 stubs: {:?}", ev_clean.si.stubs);
    assert!(!ev_clean.si_diags.iter().any(|d| d.code == "SI-STUB"));

    // 2. 4-layer multilayer via barrel stub: F.Cu (z=0.0) -> In1.Cu (z=0.20mm) on 1.6mm board => 1.40mm barrel stub
    let dsl4 = r#"
        board "4L Via Stub" {
            size: 60mm x 40mm
            layers: 4
            thickness: 1.6mm
            er: 4.5
        }
        parts {
            R1: res_0603 = 50 @ (15mm, 20mm, 0deg)
            R2: res_0603 = 50 @ (45mm, 20mm, 0deg)
        }
        nets {
            CLK { R1.2, R2.1 } @impedance(50ohm)
            GND { R1.1, R2.2 } @pour
        }
    "#;
    let c4 = parse_kirch(dsl4).expect("parse 4L");
    let mut b4 = auto_place_pcb(&c4, 0);
    let clk_idx = c4.nets.iter().position(|n| n.name == "CLK").expect("CLK");
    let cp: Vec<(f64, f64)> = b4.pads.iter().filter(|p| p.net_idx == Some(clk_idx)).map(|p| (p.x, p.y)).collect();
    let vx = 0.5 * (cp[0].0 + cp[1].0);
    let vy = cp[0].1;
    b4.traces.push(TraceSegment { net_idx: clk_idx, layer: CopperLayer::FCu, x0: cp[0].0, y0: cp[0].1, x1: vx, y1: vy, width: 0.25 });
    b4.traces.push(TraceSegment { net_idx: clk_idx, layer: CopperLayer::In1Cu, x0: vx, y0: vy, x1: cp[1].0, y1: cp[1].1, width: 0.25 });
    b4.vias.push(kirch::pcb::Via { net_idx: clk_idx, x: vx, y: vy, drill: 0.3, size: 0.6 });
    let ev4 = evaluate_hardware(&c4, &mut b4, false);
    let vs = ev4
        .si
        .stubs
        .iter()
        .find(|s| s.net_name == "CLK" && s.kind == "via_stub")
        .expect("expected via_stub on 4L CLK");
    assert!(((vs.length_mm - 1.40) / 1.40).abs() < 0.01, "expected 1.40mm via stub, got {:.3}mm", vs.length_mm);
    let expected_vf = 299.792458 / (4.0 * 1.40 * 4.5_f64.sqrt());
    assert!(((vs.f_null_ghz - expected_vf) / expected_vf).abs() < 0.01);
    assert!(vs.exceeds_limit);
    assert!(
        ev4.si_diags.iter().any(|d| d.code == "SI-STUB" && d.message.contains("backdrill")),
        "expected SI-STUB backdrill warning, got {:?}",
        ev4.si_diags
    );

    // Verify `signal_integrity.stubs` is exposed in JSON
    let si_j = kirch::pipeline::si_to_json(&ev4.si);
    assert!(matches!(si_j.get("stubs"), Some(Json::Array(a)) if !a.is_empty()));

    // 3. All 5 built-in example boards must produce 0 SI-STUB false alarms
    for ex in [
        "examples/01_usbc_ldo.kirch",
        "examples/02_sallen_key_lpf.kirch",
        "examples/03_rp2040_i2c_devboard.kirch",
        "examples/04_esp32_4layer_iot.kirch",
        "examples/05_buck_dcdc_converter.kirch",
    ] {
        let src = fs::read_to_string(ex).expect("read example");
        let ce = parse_kirch(&src).expect("parse example");
        let mut be = auto_place_pcb(&ce, 0);
        route_pcb(&ce, &mut be, 6);
        let eve = evaluate_hardware(&ce, &mut be, false);
        assert!(
            !eve.si_diags.iter().any(|d| d.code == "SI-STUB"),
            "example {ex} triggered unexpected SI-STUB: {:?}",
            eve.si_diags
        );
    }
}

#[test]
fn test_v2525_efficiency_mosfet_bjt_ldo_energy_conservation_and_html_badge() {
    // 1. LDO linear regulator: Pin == Pout + P_LDO (< 1% energy conservation error) + HTML5 badge
    let ldo_dsl = r#"
        board "LDO Efficiency" { size: 42mm x 28mm }
        parts {
            U1: ldo_sot223 = 3.3V
            RL: res_0805 = 33
        }
        nets {
            VIN  { U1.IN }
            VOUT { U1.OUT, RL.1 }
            GND  { U1.GND, RL.2 } @pour
        }
        sim {
            supply VIN = dc(5V)
            op
            efficiency input(V_VIN) load(RL) min_eff=60
        }
    "#;
    let c_ldo = parse_kirch(ldo_dsl).expect("parse ldo eff");
    let sim_ldo = run_all_simulations(&c_ldo).expect("sim ldo eff");
    let eff_ldo = &sim_ldo.efficiency[0];
    let loss_sum_ldo: f64 = eff_ldo.losses.iter().map(|l| l.power_w).sum();
    assert!(
        eff_ldo.losses.iter().any(|l| l.designator == "U1" && l.power_w > 0.1),
        "expected U1 LDO pass loss in waterfall: {:?}",
        eff_ldo.losses
    );
    let err_ldo = ((eff_ldo.p_out_w + loss_sum_ldo - eff_ldo.p_in_w) / eff_ldo.p_in_w).abs();
    assert!(
        err_ldo < 0.01,
        "LDO energy conservation err={:.4}% (Pin={:.4}W, Pout={:.4}W, Ploss_sum={:.4}W)",
        err_ldo * 100.0,
        eff_ldo.p_in_w,
        eff_ldo.p_out_w,
        loss_sum_ldo
    );
    // Exact LDO efficiency accounting for AMS1117 5mA quiescent current: (3.3*0.100)/(5.0*0.105) ≈ 62.86%
    assert!((eff_ldo.efficiency_pct - 62.8).abs() < 0.8, "expected ~62.8% LDO eff (with Iq=5mA), got {:.2}%", eff_ldo.efficiency_pct);

    // Verify HTML5 viewer renders compact efficiency & loss badge cleanly
    let sch = kirch::schematic::layout_schematic(&c_ldo);
    let mut b_ldo = auto_place_pcb(&c_ldo, 0);
    route_pcb(&c_ldo, &mut b_ldo, 4);
    let ev_ldo = evaluate_hardware(&c_ldo, &mut b_ldo, false);
    let html = kirch::html_viewer::generate_html_viewer(&c_ldo, &sch, &b_ldo, &sim_ldo, &ev_ldo);
    assert!(html.contains("\"efficiency\"") && html.contains("Eff:") && html.contains("Loss:"));

    // 2. MOSFET switching/pass stage transient efficiency + exact energy conservation (< 1%)
    let mos_dsl = r#"
        board "MOSFET Efficiency" { size: 40mm x 28mm }
        parts {
            Q1: nmos_sot23 (vth=1.5, kp=2.0)
            RL: res_0805 = 20
        }
        nets {
            VIN  { Q1.D }
            VG   { Q1.G }
            VOUT { Q1.S, RL.1 }
            GND  { RL.2 } @pour
        }
        sim {
            supply VIN = dc(10V)
            supply VG  = dc(8V)
            op
            tran 0s..100us step 5us probe(VOUT)
            efficiency input(V_VIN) load(RL) min_eff=40 window_pct=40
        }
    "#;
    let c_mos = parse_kirch(mos_dsl).expect("parse mos eff");
    let sim_mos = run_all_simulations(&c_mos).expect("sim mos eff");
    let eff_mos = &sim_mos.efficiency[0];
    let loss_sum_mos: f64 = eff_mos.losses.iter().map(|l| l.power_w).sum();
    assert!(
        eff_mos.losses.iter().any(|l| l.designator == "Q1" && l.power_w > 0.05),
        "expected Q1 MOSFET dissipation in waterfall: {:?}",
        eff_mos.losses
    );
    let err_mos = ((eff_mos.p_out_w + loss_sum_mos - eff_mos.p_in_w) / eff_mos.p_in_w).abs();
    assert!(
        err_mos < 0.01,
        "MOSFET energy conservation err={:.4}% (Pin={:.4}W, Pout={:.4}W, Ploss_sum={:.4}W)",
        err_mos * 100.0,
        eff_mos.p_in_w,
        eff_mos.p_out_w,
        loss_sum_mos
    );

    // 3. BJT series pass stage: Q1 collector-emitter + base-emitter loss included in waterfall
    let bjt_dsl = r#"
        board "BJT Efficiency" { size: 40mm x 28mm }
        parts {
            Q1: npn_sot23
            RB: res_0603 = 2.2k
            RL: res_0805 = 100
        }
        nets {
            VIN  { Q1.C, RB.1 }
            VB   { RB.2, Q1.B }
            VOUT { Q1.E, RL.1 }
            GND  { RL.2 } @pour
        }
        sim {
            supply VIN = dc(10V)
            op
            efficiency input(V_VIN) load(RL) min_eff=50
        }
    "#;
    let c_bjt = parse_kirch(bjt_dsl).expect("parse bjt eff");
    let sim_bjt = run_all_simulations(&c_bjt).expect("sim bjt eff");
    let eff_bjt = &sim_bjt.efficiency[0];
    let loss_sum_bjt: f64 = eff_bjt.losses.iter().map(|l| l.power_w).sum();
    assert!(
        eff_bjt.losses.iter().any(|l| l.designator == "Q1" && l.power_w > 0.01),
        "expected Q1 BJT dissipation in waterfall: {:?}",
        eff_bjt.losses
    );
    let err_bjt = ((eff_bjt.p_out_w + loss_sum_bjt - eff_bjt.p_in_w) / eff_bjt.p_in_w).abs();
    assert!(
        err_bjt < 0.01,
        "BJT energy conservation err={:.4}% (Pin={:.4}W, Pout={:.4}W, Ploss_sum={:.4}W)",
        err_bjt * 100.0,
        eff_bjt.p_in_w,
        eff_bjt.p_out_w,
        loss_sum_bjt
    );
}

#[test]
fn test_v2526_return_path_split_plane_emc_si_ret_and_examples_clean() {
    // 1. High-speed trace crossing over a keepout reference-plane void -> triggers SI-RET
    let dsl_ko = r#"
        board "Split Plane Audit" {
            size: 60mm x 40mm
            layers: 2
            thickness: 1.6mm
            keepout "SPLIT" rect(26mm, 14mm, 34mm, 26mm)
        }
        parts {
            R1: res_0603 = 50 @ (15mm, 20mm, 0deg)
            R2: res_0603 = 50 @ (45mm, 20mm, 0deg)
        }
        nets {
            SIG { R1.2, R2.1 } @impedance(50ohm)
            GND { R1.1, R2.2 } @pour
        }
    "#;
    let c_ko = parse_kirch(dsl_ko).expect("parse split board");
    let mut b_ko = auto_place_pcb(&c_ko, 0);
    let sig_idx = c_ko.nets.iter().position(|n| n.name == "SIG").expect("SIG");
    let sp: Vec<(f64, f64)> = b_ko.pads.iter().filter(|p| p.net_idx == Some(sig_idx)).map(|p| (p.x, p.y)).collect();
    b_ko.traces.push(TraceSegment {
        net_idx: sig_idx,
        layer: CopperLayer::FCu,
        x0: sp[0].0,
        y0: sp[0].1,
        x1: sp[1].0,
        y1: sp[1].1,
        width: 0.25,
    });
    let ev_ko = evaluate_hardware(&c_ko, &mut b_ko, false);
    let rp = ev_ko
        .si
        .return_path
        .iter()
        .find(|r| r.net_name == "SIG" && r.cause == "keepout_split")
        .expect("expected keepout_split return-path entry");
    assert!((rp.cross_mm - 8.0).abs() < 0.2, "expected ~8mm void crossing, got {:.2}mm", rp.cross_mm);
    assert!(rp.detour_mm > 8.0 && rp.delta_l_nh > 1.0 && rp.exceeds_limit);
    assert!(
        ev_ko.si_diags.iter().any(|d| d.code == "SI-RET"),
        "expected SI-RET warning on split-plane crossing, got {:?}",
        ev_ko.si_diags
    );
    let si_j = kirch::pipeline::si_to_json(&ev_ko.si);
    assert!(matches!(si_j.get("return_path"), Some(Json::Array(a)) if !a.is_empty()));

    // 2. 2-layer opposite-layer perpendicular non-GND trace slicing the B.Cu GND return pour
    let dsl_2l = r#"
        board "2L Ref Slot" {
            size: 60mm x 40mm
            layers: 2
            thickness: 1.6mm
        }
        parts {
            R1: res_0603 = 50 @ (15mm, 20mm, 0deg)
            R2: res_0603 = 50 @ (45mm, 20mm, 0deg)
            R3: res_0603 = 1k @ (30mm, 8mm, 0deg)
            R4: res_0603 = 1k @ (30mm, 32mm, 0deg)
        }
        nets {
            SIG  { R1.2, R2.1 } @impedance(50ohm)
            SLOW { R3.2, R4.1 }
            GND  { R1.1, R2.2, R3.1, R4.2 } @pour
        }
    "#;
    let c2 = parse_kirch(dsl_2l).expect("parse 2L slot");
    let mut b2 = auto_place_pcb(&c2, 0);
    let sig2 = c2.nets.iter().position(|n| n.name == "SIG").expect("SIG");
    let slow2 = c2.nets.iter().position(|n| n.name == "SLOW").expect("SLOW");
    b2.traces.push(TraceSegment { net_idx: sig2, layer: CopperLayer::FCu, x0: 15.0, y0: 20.0, x1: 45.0, y1: 20.0, width: 0.25 });
    b2.traces.push(TraceSegment { net_idx: slow2, layer: CopperLayer::BCu, x0: 30.0, y0: 10.0, x1: 30.0, y1: 30.0, width: 0.30 });
    let ev2 = evaluate_hardware(&c2, &mut b2, false);
    assert!(
        ev2.si.return_path.iter().any(|r| r.net_name == "SIG" && r.cause == "ref_trace_slot" && r.exceeds_limit),
        "expected ref_trace_slot on 2L crossing: {:?}",
        ev2.si.return_path
    );
    assert!(ev2.si_diags.iter().any(|d| d.code == "SI-RET"));

    // Remove the crossing trace -> SI-RET clears cleanly
    b2.traces.pop();
    let ev2_clean = evaluate_hardware(&c2, &mut b2, false);
    assert!(!ev2_clean.si_diags.iter().any(|d| d.code == "SI-RET"));

    // 3. All 5 built-in example boards must produce 0 SI-RET false alarms
    for ex in [
        "examples/01_usbc_ldo.kirch",
        "examples/02_sallen_key_lpf.kirch",
        "examples/03_rp2040_i2c_devboard.kirch",
        "examples/04_esp32_4layer_iot.kirch",
        "examples/05_buck_dcdc_converter.kirch",
    ] {
        let src = fs::read_to_string(ex).expect("read example");
        let ce = parse_kirch(&src).expect("parse example");
        let mut be = auto_place_pcb(&ce, 0);
        route_pcb(&ce, &mut be, 6);
        let eve = evaluate_hardware(&ce, &mut be, false);
        assert!(
            !eve.si_diags.iter().any(|d| d.code == "SI-RET"),
            "example {ex} triggered unexpected SI-RET: {:?}",
            eve.si_diags
        );
    }
}

#[test]
fn test_v2526_prbs_eye_diagram_wideband_vs_isi_closed_si_eye_and_png() {
    // 1. Wideband channel (R=50, C=1pF -> fc=3.18GHz >> 100Mbps): eye height > 90%, width > 0.85 UI, 0 SI-EYE
    let wb_dsl = r#"
        board "Wideband Eye" { size: 40mm x 26mm }
        parts {
            R1: res_0603 = 50
            C1: cap_0603 = 1pF
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, C1.1 }
            GND  { C1.2 } @pour
        }
        sim {
            supply VIN = dc(1V)
            op
            eye input(V_VIN) output(VOUT) bitrate=100M bits=24 rise=0.5ns min_eye=50
        }
    "#;
    let c_wb = parse_kirch(wb_dsl).expect("parse wb eye");
    let sim_wb = run_all_simulations(&c_wb).expect("sim wb eye");
    assert_eq!(sim_wb.eye.len(), 1);
    let e_wb = &sim_wb.eye[0];
    assert!(
        e_wb.eye_height_pct > 90.0 && e_wb.eye_width_ui > 0.85 && e_wb.meets_spec,
        "wideband channel should have wide open eye: H={:.1}%, W={:.2}UI, J={:.1}ps",
        e_wb.eye_height_pct,
        e_wb.eye_width_ui,
        e_wb.jitter_pp_ps
    );
    assert!(!audit_pdn_impedance(&sim_wb).iter().any(|d| d.code == "SI-EYE"));

    // 2. Bandwidth-limited ISI channel (R=100, C=80pF -> fc=19.9MHz ≈ 0.20*bitrate @ 100Mbps):
    // Analytical 1st-order RC eye opening at optimal sample instant ≈ 1 - 2*exp(-UI/tau) = 42.7% (< 55%) -> triggers SI-EYE
    let isi_dsl = r#"
        board "ISI Closed Eye" { size: 40mm x 26mm }
        parts {
            R1: res_0603 = 100
            C1: cap_0603 = 80pF
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, C1.1 }
            GND  { C1.2 } @pour
        }
        sim {
            supply VIN = dc(1V)
            op
            eye input(V_VIN) output(VOUT) bitrate=100M bits=24 rise=0.5ns min_eye=55
        }
    "#;
    let c_isi = parse_kirch(isi_dsl).expect("parse isi eye");
    let sim_isi = run_all_simulations(&c_isi).expect("sim isi eye");
    let e_isi = &sim_isi.eye[0];
    assert!(
        e_isi.eye_height_pct < 55.0 && !e_isi.meets_spec && e_isi.jitter_pp_ps > 10.0,
        "ISI channel should close eye < 55% and show jitter: H={:.1}%, W={:.2}UI, J={:.1}ps",
        e_isi.eye_height_pct,
        e_isi.eye_width_ui,
        e_isi.jitter_pp_ps
    );
    let diags = audit_pdn_impedance(&sim_isi);
    assert!(
        diags.iter().any(|d| d.code == "SI-EYE"),
        "expected SI-EYE warning on closed eye, got {diags:?}"
    );

    // 3. Full build emits valid `eye_diagram.png` and WASM JSON exposes `simulation.eye`
    let tmp = std::env::temp_dir().join("kirch_v2526_eye_png");
    let _ = fs::remove_dir_all(&tmp);
    let out = run_full_build(isi_dsl, &tmp, false).expect("build isi eye");
    assert_eq!(out.artifacts.eye_pngs.len(), 1);
    let png = fs::read(&out.artifacts.eye_pngs[0]).expect("read eye_diagram.png");
    assert!(png.len() > 10_000 && &png[0..8] == b"\x89PNG\r\n\x1a\n");

    let wasm_sim = compile_and_simulate_json(isi_dsl).expect("wasm compile_and_simulate_json");
    let wj = Json::parse(&wasm_sim).expect("parse wasm sim json");
    assert!(matches!(
        wj.get("simulation").and_then(|s| s.get("eye")),
        Some(Json::Array(a)) if a.len() == 1
    ));
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_v2527_inrush_rc_step_exact_ipeak_charge_i2t_and_soft_start_clears() {
    // 1. Analytical RC capacitive step charging: V0=10V, R=2Ohm, C=100uF (tau=200us)
    //    Exact closed-form: I_peak = V0/R = 5.00A, Q = C*V0 = 1.00mC, I²t = V0²*C/(2*R) = 0.0025 A²s
    let hard_dsl = r#"
        board "Hard Start Inrush" { size: 40mm x 26mm }
        parts {
            R1: res_1206 = 2
            C1: cap_0805 = 100uF
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, C1.1 }
            GND  { C1.2 } @pour
        }
        sim {
            supply VIN = step(v1=0V, v2=10V, at=2us, rise=0.2us)
            op
            tran 0s..2.5ms step 2us uic probe(VOUT)
            inrush source(V_VIN) max_i=2.0 max_i2t=0.0015
            assert inrush(V_VIN) < 2A
        }
    "#;
    let c_hard = parse_kirch(hard_dsl).expect("parse hard inrush");
    let sim_hard = run_all_simulations(&c_hard).expect("sim hard inrush");
    assert_eq!(sim_hard.inrush.len(), 1);
    let r = &sim_hard.inrush[0];
    assert!(
        ((r.i_peak_a - 5.0) / 5.0).abs() < 0.015,
        "I_peak={:.4}A vs exact 5.000A",
        r.i_peak_a
    );
    assert!(
        ((r.charge_c - 1.0e-3) / 1.0e-3).abs() < 0.015,
        "Q={:.6}C vs exact 0.001000C",
        r.charge_c
    );
    assert!(
        ((r.i2t_a2s - 0.0025) / 0.0025).abs() < 0.02,
        "I²t={:.6}A²s vs exact 0.002500A²s",
        r.i2t_a2s
    );
    assert!(!r.meets_spec);
    assert!(!sim_hard.assertions[0].passed);
    assert!(
        audit_pdn_impedance(&sim_hard).iter().any(|d| d.code == "SIM-INRUSH"),
        "expected SIM-INRUSH warning"
    );

    // 2. Soft-start ramp (1.0ms rise -> I_peak ≈ C * dV/dt = 1.0A < 2.0A): clears SIM-INRUSH & passes assert!
    let soft_dsl = r#"
        board "Soft Start Inrush" { size: 40mm x 26mm }
        parts {
            R1: res_1206 = 2
            C1: cap_0805 = 100uF
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, C1.1 }
            GND  { C1.2 } @pour
        }
        sim {
            supply VIN = step(v1=0V, v2=10V, at=2us, rise=1.0ms)
            op
            tran 0s..2.5ms step 5us uic probe(VOUT)
            inrush source(V_VIN) max_i=2.0 max_i2t=0.0020
            assert inrush(V_VIN) < 2A
        }
    "#;
    let c_soft = parse_kirch(soft_dsl).expect("parse soft inrush");
    let sim_soft = run_all_simulations(&c_soft).expect("sim soft inrush");
    let rs = &sim_soft.inrush[0];
    assert!(
        rs.i_peak_a < 1.2 && rs.i_peak_a > 0.85 && rs.meets_spec,
        "expected soft-start I_peak ~1.0A, got {:.3}A",
        rs.i_peak_a
    );
    assert!(sim_soft.assertions[0].passed);
    assert!(!audit_pdn_impedance(&sim_soft).iter().any(|d| d.code == "SIM-INRUSH"));
}

#[test]
fn test_v2527_inrush_ntc_surge_ratio_json_and_wasm_api() {
    let dsl = r#"
        board "NTC Bulk Load" { size: 42mm x 28mm }
        parts {
            RNTC: res_1206 = 1
            CBULK: cap_0805 = 100uF
            RL: res_0805 = 20
        }
        nets {
            VIN  { RNTC.1 }
            VOUT { RNTC.2, CBULK.1, RL.1 }
            GND  { CBULK.2, RL.2 } @pour
        }
        sim {
            supply VIN = step(v1=0V, v2=10V, at=2us, rise=0.2us)
            op
            tran 0s..1.5ms step 3us uic probe(VOUT)
            inrush source(V_VIN) max_i=3.0
        }
    "#;
    let wasm_sim = compile_and_simulate_json(dsl).expect("wasm sim inrush");
    let wj = Json::parse(&wasm_sim).expect("parse wasm sim");
    let arr = match wj.get("simulation").and_then(|s| s.get("inrush")) {
        Some(Json::Array(a)) => a,
        other => panic!("expected simulation.inrush array, got {other:?}"),
    };
    assert_eq!(arr.len(), 1);
    let ipk = arr[0].get("i_peak_a").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let iss = arr[0].get("i_steady_a").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let sr = arr[0].get("surge_ratio").and_then(|v| v.as_f64()).unwrap_or(0.0);
    assert!(ipk > 8.5 && iss > 0.40 && iss < 0.55 && sr > 15.0, "ipk={ipk}, iss={iss}, sr={sr}");

    let insp = kirch::wasm_api::inspect_dsl_json(dsl).expect("wasm inspect");
    assert!(insp.contains("\"inrush\""));
}

#[test]
fn test_v2528_power_quality_resistive_rl_45deg_and_diode_rectifier_thd_sim_pf() {
    // 1. Pure resistive AC load: PF = 1.000 (< 0.5% err), THD_I < 1.0%, 0 SIM-PF
    let res_dsl = r#"
        board "Resistive AC PQ" { size: 40mm x 26mm }
        parts {
            R1: res_1206 = 10
        }
        nets {
            VIN { R1.1 }
            GND { R1.2 } @pour
        }
        sim {
            supply VIN = sin(offset=0, amp=10V, freq=50)
            op
            tran 0s..40ms step 0.2ms probe(VIN)
            power_quality source(V_VIN) freq=50 min_pf=0.85 max_thd=20
        }
    "#;
    let c_res = parse_kirch(res_dsl).expect("parse res pq");
    let sim_res = run_all_simulations(&c_res).expect("sim res pq");
    let pq_r = &sim_res.power_quality[0];
    assert!((pq_r.power_factor - 1.0).abs() < 0.005, "expected PF=1.000, got {:.4}", pq_r.power_factor);
    assert!(pq_r.thd_i_pct < 1.0, "expected THD_I < 1%, got {:.2}%", pq_r.thd_i_pct);
    assert!(pq_r.meets_spec);
    assert!(!audit_pdn_impedance(&sim_res).iter().any(|d| d.code == "SIM-PF"));

    // 2. Pure RL lagging AC load with phi = 45° (R=10, L=R/(2*pi*50)=31.831mH): PF = cos(45°) = 0.7071 (< 1.5% err)
    let rl_dsl = r#"
        board "RL 45deg PQ" { size: 40mm x 26mm }
        parts {
            R1: res_1206 = 10
            L1: ind_1210 = 31.831mH
        }
        nets {
            VIN { R1.1 }
            MID { R1.2, L1.1 }
            GND { L1.2 } @pour
        }
        sim {
            supply VIN = sin(offset=0, amp=10V, freq=50)
            op
            tran 0s..120ms step 0.2ms probe(MID)
            power_quality source(V_VIN) freq=50 min_pf=0.85 max_thd=20
        }
    "#;
    let c_rl = parse_kirch(rl_dsl).expect("parse rl pq");
    let sim_rl = run_all_simulations(&c_rl).expect("sim rl pq");
    let pq_rl = &sim_rl.power_quality[0];
    let exact_pf = std::f64::consts::FRAC_1_SQRT_2;
    assert!(
        ((pq_rl.power_factor - exact_pf) / exact_pf).abs() < 0.015,
        "RL 45deg PF={:.4} vs exact {:.4}",
        pq_rl.power_factor,
        exact_pf
    );
    assert!(pq_rl.thd_i_pct < 1.0 && !pq_rl.meets_spec);
    assert!(
        audit_pdn_impedance(&sim_rl).iter().any(|d| d.code == "SIM-PF"),
        "expected SIM-PF warning on PF=0.707 < 0.85"
    );

    // 3. Nonlinear diode rectifier + cap filter: high current THD (> 25%) & low true PF -> triggers SIM-PF + JSON/WASM
    let rect_dsl = r#"
        board "Rectifier Harmonics PQ" { size: 44mm x 28mm }
        parts {
            RS: res_1206 = 1
            D1: diode_sod123
            C1: cap_0805 = 220uF
            RL: res_1206 = 100
        }
        nets {
            VIN  { RS.1 }
            N1   { RS.2, D1.A }
            VOUT { D1.K, C1.1, RL.1 }
            GND  { C1.2, RL.2 } @pour
        }
        sim {
            supply VIN = sin(offset=0, amp=15V, freq=50)
            op
            tran 0s..120ms step 0.2ms uic probe(VOUT)
            power_quality source(V_VIN) freq=50 min_pf=0.85 max_thd=20
        }
    "#;
    let c_rect = parse_kirch(rect_dsl).expect("parse rect pq");
    let sim_rect = run_all_simulations(&c_rect).expect("sim rect pq");
    let pq_rect = &sim_rect.power_quality[0];
    assert!(
        pq_rect.thd_i_pct > 25.0 && pq_rect.power_factor < 0.80 && !pq_rect.meets_spec,
        "expected rectifier THD_I > 25% & PF < 0.80, got THD_I={:.1}%, PF={:.3}",
        pq_rect.thd_i_pct,
        pq_rect.power_factor
    );
    assert!(audit_pdn_impedance(&sim_rect).iter().any(|d| d.code == "SIM-PF"));

    let wasm_sim = compile_and_simulate_json(rect_dsl).expect("wasm pq json");
    let wj = Json::parse(&wasm_sim).expect("parse wasm pq json");
    assert!(matches!(
        wj.get("simulation").and_then(|s| s.get("power_quality")),
        Some(Json::Array(a)) if a.len() == 1
    ));
    assert!(kirch::wasm_api::inspect_dsl_json(rect_dsl).expect("inspect pq").contains("\"power_quality\""));
}

#[test]
fn test_v2528_diff_pair_tight_coupling_and_uncoupled_detour_si_diff() {
    let dsl = r#"
        board "Diff Coupling Audit" {
            size: 60mm x 40mm
            layers: 2
        }
        parts {
            R1: res_0603 = 50 @ (12mm, 18mm, 0deg)
            R2: res_0603 = 50 @ (12mm, 22mm, 0deg)
            R3: res_0603 = 50 @ (46mm, 18mm, 0deg)
            R4: res_0603 = 50 @ (46mm, 22mm, 0deg)
        }
        nets {
            DP  { R1.2, R3.1 } @diff_pair(pair=USB, width=0.25mm, gap=0.20mm)
            DN  { R2.2, R4.1 } @diff_pair(pair=USB, width=0.25mm, gap=0.20mm)
            GND { R1.1, R2.1, R3.2, R4.2 } @pour
        }
    "#;
    let c = parse_kirch(dsl).expect("parse diff coupling");
    let dp_idx = c.nets.iter().position(|n| n.name == "DP").expect("DP");
    let dn_idx = c.nets.iter().position(|n| n.name == "DN").expect("DN");

    // 1. Tightly coupled parallel diff pair (w=0.25mm, center-to-center 0.45mm => edge gap 0.20mm) -> >95% coupled, 0 SI-DIFF
    let mut b_tight = auto_place_pcb(&c, 0);
    b_tight.traces.push(TraceSegment { net_idx: dp_idx, layer: CopperLayer::FCu, x0: 14.0, y0: 20.00, x1: 44.0, y1: 20.00, width: 0.25 });
    b_tight.traces.push(TraceSegment { net_idx: dn_idx, layer: CopperLayer::FCu, x0: 14.0, y0: 20.45, x1: 44.0, y1: 20.45, width: 0.25 });
    let ev_tight = evaluate_hardware(&c, &mut b_tight, false);
    let dc_t = ev_tight.si.diff_coupling.iter().find(|d| d.pair_name == "USB").expect("USB coupling");
    assert!(
        dc_t.coupled_pct > 95.0 && dc_t.max_uncoupled_mm < 0.5 && (dc_t.avg_gap_mm - 0.20).abs() < 0.02 && !dc_t.exceeds_limit,
        "expected tight coupling: {dc_t:?}"
    );
    assert!(!ev_tight.si_diags.iter().any(|d| d.code == "SI-DIFF"));

    // 2. Wide uncoupled separation detour in the middle (14mm span separated by 3.0mm) -> triggers SI-DIFF
    let mut b_sep = auto_place_pcb(&c, 0);
    b_sep.traces.push(TraceSegment { net_idx: dp_idx, layer: CopperLayer::FCu, x0: 14.0, y0: 20.00, x1: 44.0, y1: 20.00, width: 0.25 });
    b_sep.traces.push(TraceSegment { net_idx: dn_idx, layer: CopperLayer::FCu, x0: 14.0, y0: 20.45, x1: 22.0, y1: 20.45, width: 0.25 });
    b_sep.traces.push(TraceSegment { net_idx: dn_idx, layer: CopperLayer::FCu, x0: 22.0, y0: 20.45, x1: 22.0, y1: 24.00, width: 0.25 });
    b_sep.traces.push(TraceSegment { net_idx: dn_idx, layer: CopperLayer::FCu, x0: 22.0, y0: 24.00, x1: 36.0, y1: 24.00, width: 0.25 });
    b_sep.traces.push(TraceSegment { net_idx: dn_idx, layer: CopperLayer::FCu, x0: 36.0, y0: 24.00, x1: 36.0, y1: 20.45, width: 0.25 });
    b_sep.traces.push(TraceSegment { net_idx: dn_idx, layer: CopperLayer::FCu, x0: 36.0, y0: 20.45, x1: 44.0, y1: 20.45, width: 0.25 });
    let ev_sep = evaluate_hardware(&c, &mut b_sep, false);
    let dc_s = ev_sep.si.diff_coupling.iter().find(|d| d.pair_name == "USB").expect("USB separated coupling");
    assert!(
        dc_s.coupled_pct < 65.0 && dc_s.max_uncoupled_mm > 10.0 && dc_s.exceeds_limit,
        "expected uncoupled detour failure: {dc_s:?}"
    );
    assert!(
        ev_sep.si_diags.iter().any(|d| d.code == "SI-DIFF"),
        "expected SI-DIFF warning, got {:?}",
        ev_sep.si_diags
    );
    let si_j = kirch::pipeline::si_to_json(&ev_sep.si);
    assert!(matches!(si_j.get("diff_coupling"), Some(Json::Array(a)) if a.len() == 1));
}

#[test]
fn test_v2529_skin_effect_dielectric_insertion_loss_and_lossy_ac_tline() {
    // 1. Exact analytical copper skin depth at 1 GHz (2.090 um, < 0.5% err) & scaling laws (< 0.1% err)
    let d1 = kirch::si::copper_skin_depth_um(1e9);
    assert!(((d1 - 2.090) / 2.090).abs() < 0.005, "skin depth @ 1GHz = {d1:.4}um vs 2.090um");
    let ac1 = kirch::si::conductor_loss_db_per_cm(1e9, 0.35, 50.0, 1.0);
    let ac4 = kirch::si::conductor_loss_db_per_cm(4e9, 0.35, 50.0, 1.0);
    assert!(((ac4 / ac1) - 2.0).abs() < 1e-3, "alpha_c(4f)/alpha_c(f) = {:.6}", ac4 / ac1);
    let ad1 = kirch::si::dielectric_loss_db_per_cm(1e9, 4.4, 3.3, 0.02);
    let ad10 = kirch::si::dielectric_loss_db_per_cm(10e9, 4.4, 3.3, 0.02);
    assert!(((ad10 / ad1) - 10.0).abs() < 1e-3, "alpha_d(10f)/alpha_d(f) = {:.6}", ad10 / ad1);

    // 2. Lossy AC `tline` matched termination: RS=50, Z0=50, RL=50, loss_db=3.0 @ 1GHz
    //    At f=1GHz: |V(OUT)/V(VS)| = 0.5 * 10^(-3/20) => -9.0206 dB (exact exp(-alpha*l) attenuation < 0.5% err)
    //    At f=4GHz: skin-effect loss doubles to 6.0 dB => |V(OUT)/V(VS)| = -12.0206 dB
    let tl_dsl = r#"
        board "Lossy TLine AC" {
            size: 50mm x 30mm
            er: 4.4
            tan_delta: 0.02
        }
        parts {
            RS: res_0603 = 50
            RL: res_0603 = 50
        }
        nets {
            VS   { RS.1 }
            IN   { RS.2 }
            OUT  { RL.1 } @impedance(50ohm)
            GND  { RL.2 } @pour
        }
        sim {
            tline T1 (IN, OUT) z0=50 td=0.5ns loss_db=3.0
            supply VS = ac(1V)
            op
            ac 1GHz..4GHz pts 5 input(V_VS) output(OUT)
        }
    "#;
    let c_tl = parse_kirch(tl_dsl).expect("parse lossy tline");
    let sim_tl = run_all_simulations(&c_tl).expect("sim lossy tline");
    let ac = &sim_tl.ac[0];
    let mag_1g = 10.0_f64.powf(ac.mag_db[0] / 20.0);
    let exact_1g = 0.5 * (-3.0 / 8.685_889_638_f64).exp();
    assert!(
        ((mag_1g - exact_1g) / exact_1g).abs() < 0.005,
        "|H(1GHz)|={mag_1g:.5} vs exact {exact_1g:.5} ({:.3}dB)",
        ac.mag_db[0]
    );
    let mag_4g = 10.0_f64.powf(ac.mag_db[ac.mag_db.len() - 1] / 20.0);
    let exact_4g = 0.5 * (-6.0 / 8.685_889_638_f64).exp();
    assert!(
        ((mag_4g - exact_4g) / exact_4g).abs() < 0.005,
        "|H(4GHz)|={mag_4g:.5} vs exact {exact_4g:.5}"
    );

    // 3. Board high-speed insertion loss budget serialized in `signal_integrity.insertion_loss`
    let mut b_tl = auto_place_pcb(&c_tl, 0);
    let out_idx = c_tl.nets.iter().position(|n| n.name == "OUT").expect("OUT");
    b_tl.traces.push(TraceSegment { net_idx: out_idx, layer: CopperLayer::FCu, x0: 10.0, y0: 15.0, x1: 40.0, y1: 15.0, width: 0.35 });
    let ev = evaluate_hardware(&c_tl, &mut b_tl, false);
    let il = ev.si.insertion_loss.iter().find(|r| r.net_name == "OUT").expect("OUT insertion_loss");
    assert!(il.il_1ghz_db > 0.05 && il.il_5ghz_db > il.il_1ghz_db && il.il_10ghz_db > il.il_5ghz_db);
    let si_j = kirch::pipeline::si_to_json(&ev.si);
    assert!(matches!(si_j.get("insertion_loss"), Some(Json::Array(a)) if a.len() == 1));
}

#[test]
fn test_v2529_onderdonk_copper_fusing_i2t_dfm_fuse_and_examples_clean() {
    // 1. Exact closed-form Onderdonk (1944) for 1oz (0.035mm) x 0.25mm trace @ 25°C (< 0.5% error)
    let w_mil = 0.25 / 0.0254;
    let t_mil = 0.035 / 0.0254;
    let a_cmil = (4.0 / std::f64::consts::PI) * w_mil * t_mil;
    let exact_i2t = a_cmil * a_cmil * (((1083.0 - 25.0) / (234.0 + 25.0) + 1.0_f64).log10() / 33.0);
    let calc_i2t = kirch::dfm::onderdonk_i2t_melt(0.25, 0.035, 25.0);
    let calc_i10ms = kirch::dfm::onderdonk_fusing_current_a(0.25, 0.035, 0.010, 25.0);
    assert!(((calc_i2t - exact_i2t) / exact_i2t).abs() < 0.005, "I²t={calc_i2t:.4} vs exact {exact_i2t:.4}");
    assert!(((calc_i10ms - (exact_i2t / 0.01).sqrt()) / (exact_i2t / 0.01).sqrt()).abs() < 0.005);

    // 2. Thin 0.15mm 0.5oz power trace with heavy capacitive inrush -> triggers DFM-FUSE; widening to 2.0mm clears it!
    let make_dsl = |w_mm: f64| {
        format!(
            r#"
            board "Fuse Audit" {{
                size: 46mm x 30mm
                copper_oz: 0.5
            }}
            parts {{
                R1: res_1206 = 0.2
                C1: cap_0805 = 10mF
            }}
            nets {{
                VIN  {{ R1.1 }} @power(width={w_mm:.2}mm)
                VOUT {{ R1.2, C1.1 }}
                GND  {{ C1.2 }} @pour
            }}
            sim {{
                supply VIN = step(v1=0V, v2=12V, at=10us, rise=1us)
                op
                tran 0s..15ms step 20us uic probe(VOUT)
                inrush source(V_VIN) max_i=100
            }}
        "#
        )
    };
    let c_thin = parse_kirch(&make_dsl(0.15)).expect("parse thin fuse");
    let sim_thin = run_all_simulations(&c_thin).expect("sim thin fuse");
    let b_thin = auto_place_pcb(&c_thin, 0);
    let d_thin = kirch::check::audit_trace_fusing(&c_thin, &b_thin, &sim_thin);
    assert!(
        d_thin.iter().any(|d| d.code == "DFM-FUSE" && d.severity == Severity::Error),
        "expected DFM-FUSE error on 0.15mm 0.5oz trace under 3.6 A²s inrush, got {d_thin:?}"
    );

    let c_wide = parse_kirch(&make_dsl(2.00)).expect("parse wide fuse");
    let sim_wide = run_all_simulations(&c_wide).expect("sim wide fuse");
    let b_wide = auto_place_pcb(&c_wide, 0);
    let d_wide = kirch::check::audit_trace_fusing(&c_wide, &b_wide, &sim_wide);
    assert!(d_wide.is_empty(), "widened 2.0mm trace must clear DFM-FUSE, got {d_wide:?}");

    // 3. `dfm_summary.fusing` JSON field populated & all 5 built-in examples produce 0 DFM-FUSE alerts
    let dfm = kirch::dfm::analyze_dfm(&c_wide, Some(&b_wide), 10);
    let dj = kirch::dfm::dfm_to_json(&dfm);
    assert!(matches!(dj.get("fusing"), Some(Json::Array(a)) if !a.is_empty()));

    for ex in [
        "examples/01_usbc_ldo.kirch",
        "examples/02_sallen_key_lpf.kirch",
        "examples/03_rp2040_i2c_devboard.kirch",
        "examples/04_esp32_4layer_iot.kirch",
        "examples/05_buck_dcdc_converter.kirch",
    ] {
        let src = fs::read_to_string(ex).expect("read example");
        let ce = parse_kirch(&src).expect("parse example");
        let se = run_all_simulations(&ce).expect("sim example");
        let be = auto_place_pcb(&ce, 0);
        assert!(kirch::check::audit_trace_fusing(&ce, &be, &se).is_empty(), "unexpected DFM-FUSE on {ex}");
    }
}

#[test]
fn test_v2530_ac_resonance_q_factor_exact_and_sim_peak_damping() {
    // 1. Series RLC bandpass filter: R=10, L=100uH, C=10nF -> exact f0=159.155kHz, Q=10.000, BW=15.915kHz (< 1.0% err)
    let rlc_dsl = r#"
        board "RLC Bandpass Q" { size: 42mm x 28mm }
        parts {
            L1: ind_0805 = 100uH
            C1: cap_0603 = 10nF
            R1: res_0603 = 10
        }
        nets {
            VIN  { L1.1 }
            N1   { L1.2, C1.1 }
            VOUT { C1.2, R1.1 }
            GND  { R1.2 } @pour
        }
        sim {
            supply VIN = ac(1V)
            op
            ac 20kHz..1MHz pts 300 input(V_VIN) output(VOUT)
        }
    "#;
    let c_rlc = parse_kirch(rlc_dsl).expect("parse rlc bp");
    let sim_rlc = run_all_simulations(&c_rlc).expect("sim rlc bp");
    let ac = &sim_rlc.ac[0];
    let exact_f0 = 1.0 / (2.0 * std::f64::consts::PI * (100e-6_f64 * 10e-9_f64).sqrt());
    let exact_q = (100e-6_f64 / 10e-9_f64).sqrt() / 10.0;
    let q = ac.q_factor.expect("measured Q factor");
    let bw = ac.bw_3db_hz.expect("measured -3dB BW");
    assert!(((ac.peak_freq_hz - exact_f0) / exact_f0).abs() < 0.01, "f0={:.1}Hz vs exact {exact_f0:.1}Hz", ac.peak_freq_hz);
    assert!(((q - exact_q) / exact_q).abs() < 0.01, "Q={q:.4} vs exact {exact_q:.4} (BW={bw:.1}Hz)");

    // Verify JSON exposes peak_freq_hz, peaking_db, bw_3db_hz, q_factor
    let wj = Json::parse(&compile_and_simulate_json(rlc_dsl).expect("wasm ac json")).expect("parse json");
    let ac0 = match wj.get("simulation").and_then(|s| s.get("ac")) {
        Some(Json::Array(a)) => &a[0],
        other => panic!("expected ac array, got {other:?}"),
    };
    assert!(ac0.get("q_factor").and_then(Json::as_f64).is_some_and(|v| (v - 10.0).abs() < 0.15));

    // 2. Underdamped LC power filter triggers SIM-PEAK; adding series damping clears it!
    let make_lc = |r_damp: f64| {
        format!(
            r#"
            board "LC Filter Peaking" {{ size: 42mm x 28mm }}
            parts {{
                RD: res_0805 = {r_damp}
                L1: ind_1210 = 100uH
                C1: cap_0805 = 10uF
                RL: res_0805 = 100
            }}
            nets {{
                VIN  {{ RD.1 }}
                N1   {{ RD.2, L1.1 }}
                VOUT {{ L1.2, C1.1, RL.1 }}
                GND  {{ C1.2, RL.2 }} @pour
            }}
            sim {{
                supply VIN = ac(1V)
                op
                ac 100Hz..100kHz pts 200 input(V_VIN) output(VOUT) max_peak=3
            }}
        "#
        )
    };
    let c_und = parse_kirch(&make_lc(0.2)).expect("parse underdamped lc");
    let sim_und = run_all_simulations(&c_und).expect("sim underdamped lc");
    assert!(sim_und.ac[0].peaking_db > 10.0, "expected strong LC peaking, got {:.2}dB", sim_und.ac[0].peaking_db);
    assert!(
        kirch::check::audit_ac_stability(&c_und, &sim_und).iter().any(|d| d.code == "SIM-PEAK"),
        "expected SIM-PEAK warning on underdamped LC filter"
    );

    let c_dmp = parse_kirch(&make_lc(6.0)).expect("parse damped lc");
    let sim_dmp = run_all_simulations(&c_dmp).expect("sim damped lc");
    assert!(sim_dmp.ac[0].peaking_db < 1.0);
    assert!(!kirch::check::audit_ac_stability(&c_dmp, &sim_dmp).iter().any(|d| d.code == "SIM-PEAK"));
}

#[test]
fn test_v2530_trace_joule_heating_coupled_to_2d_thermal_pde_and_energy_balance() {
    // 2.0A flowing through a thin 100mm x 0.20mm 1oz copper trace -> ~1.0W copper Joule self-heating
    let dsl = r#"
        board "Trace Joule Thermal" {
            size: 120mm x 40mm
            layers: 2
            copper_oz: 1.0
        }
        parts {
            R1: res_1206 = 0.5 @ (110mm, 20mm, 0deg)
        }
        nets {
            VIN { R1.1 } @power(width=0.20mm)
            GND { R1.2 } @pour
        }
        sim {
            supply VIN = dc(1V)
            op
        }
    "#;
    let c = parse_kirch(dsl).expect("parse joule board");
    let mut b = auto_place_pcb(&c, 0);
    let vin_idx = c.nets.iter().position(|n| n.name == "VIN").expect("VIN");
    b.traces.push(TraceSegment {
        net_idx: vin_idx,
        layer: CopperLayer::FCu,
        x0: 10.0,
        y0: 20.0,
        x1: 110.0,
        y1: 20.0,
        width: 0.20,
    });

    let ev = evaluate_hardware(&c, &mut b, false);
    let tm_parts_only = kirch::pcb_render::solve_board_thermal_map(&c, &b, &ev.part_powers);
    assert!(
        ev.thermal_map.trace_joule_w > 0.8,
        "expected >0.8W copper trace Joule power deposited, got {:.4}W",
        ev.thermal_map.trace_joule_w
    );
    assert!(
        ev.thermal_map.t_max_c > tm_parts_only.t_max_c + 3.0,
        "trace self-heating must raise board peak temperature (with_trace={:.2}°C vs parts_only={:.2}°C)",
        ev.thermal_map.t_max_c,
        tm_parts_only.t_max_c
    );

    // Exact global energy balance: T_avg - T_amb == (P_parts + P_traces) / (2 * h_conv * A_board) (< 1% error)
    let area_m2 = 0.120 * 0.040;
    let expected_rise = ev.thermal_map.total_power_w / (24.0 * area_m2);
    let actual_rise = ev.thermal_map.t_avg_c - ev.thermal_map.t_amb_c;
    assert!(
        ((actual_rise - expected_rise) / expected_rise).abs() < 0.01,
        "global energy conservation rise={actual_rise:.3}°C vs exact {expected_rise:.3}°C"
    );

    // Verify `trace_joule_w` is exposed in eval JSON
    let ej = kirch::pipeline::eval_summary_json(&c, &b, &ev);
    assert!(
        ej.get("thermal_map")
            .and_then(|t| t.get("trace_joule_w"))
            .and_then(Json::as_f64)
            .is_some_and(|w| w > 0.8)
    );
}

#[test]
fn test_v2531_electro_thermal_ptc_equilibrium_and_ntc_runaway() {
    // 1. PTC (tc1 = +0.008 /K) self-heating resistor: negative electro-thermal feedback converges
    //    to exact self-consistent equilibrium P(T) = V^2 / R(T) & 2D PDE energy balance (< 1.0% error).
    let dsl_ptc = r#"
        board "PTC Electro-Thermal" { size: 40mm x 30mm; layers: 2 }
        parts {
            R1: res_1206 = 25 (tc1=0.008, rth_jc=5) @ (20mm, 15mm, 0deg)
        }
        nets {
            VIN { R1.1 }
            GND { R1.2 } @pour
        }
        sim {
            supply VIN = dc(5V)
            op
            electro_thermal max_iter=12 tol=0.05 runaway_c=135
        }
    "#;
    let c_ptc = parse_kirch(dsl_ptc).expect("parse ptc");
    let b_ptc = auto_place_pcb(&c_ptc, 0);
    let (et_ptc, tm_ptc, _) = kirch::spice::run_electro_thermal_cosim(&c_ptc, &b_ptc, &[], 12, 0.05, 135.0)
        .expect("run ptc cosim");
    assert!(et_ptc.converged, "PTC electro-thermal must converge: {et_ptc:?}");
    assert!(!et_ptc.runaway, "PTC must not trigger thermal runaway: {et_ptc:?}");
    assert!(et_ptc.iterations >= 2);
    assert!(
        et_ptc.final_total_power_w < et_ptc.initial_total_power_w,
        "PTC self-heating must reduce power ({:.4}W -> {:.4}W)",
        et_ptc.initial_total_power_w,
        et_ptc.final_total_power_w
    );

    // Exact analytical equilibrium check: P_final == V^2 / (R0 * (1 + tc1 * (T_R1 - T_nom)))
    let t_r1 = et_ptc
        .part_temps_c
        .iter()
        .find(|(d, _)| d == "R1")
        .map(|&(_, t)| t)
        .expect("R1 temp");
    let r_exact = 25.0 * (1.0 + 0.008 * (t_r1 - kirch::spice::T_NOM_C));
    let p_exact = 25.0 / r_exact;
    let p_err = ((et_ptc.final_total_power_w - p_exact) / p_exact).abs();
    assert!(
        p_err < 0.01,
        "PTC self-consistent power err {:.3}% (got {:.4}W vs exact {:.4}W at T={:.2}°C)",
        p_err * 100.0,
        et_ptc.final_total_power_w,
        p_exact,
        t_r1
    );

    // Global 2D PDE energy balance at converged equilibrium (< 1.0% error)
    let expected_rise = et_ptc.final_total_power_w / (24.0 * 0.040 * 0.030);
    let actual_rise = tm_ptc.t_avg_c - tm_ptc.t_amb_c;
    assert!(
        ((actual_rise - expected_rise) / expected_rise).abs() < 0.01,
        "converged PDE energy balance rise={actual_rise:.3}°C vs exact {expected_rise:.3}°C"
    );

    // Verify WASM JSON exposes `simulation.electro_thermal` with zero `THERM-RUNAWAY`
    let j_ptc = Json::parse(&evaluate_dsl_json(dsl_ptc, false).expect("wasm eval ptc")).expect("json");
    assert_eq!(
        j_ptc.get("simulation").and_then(|s| s.get("electro_thermal")).and_then(|e| e.get("converged")),
        Some(&Json::Bool(true))
    );
    assert!(
        !j_ptc
            .get("thermal")
            .and_then(|t| match t { Json::Array(a) => Some(a), _ => None })
            .is_some_and(|a| a.iter().any(|d| d.get("code") == Some(&Json::str_val("THERM-RUNAWAY"))))
    );

    // 2. NTC (tc1 = -0.008 /K) strong positive feedback: starts below 135°C in uncoupled SPICE,
    //    escalates monotonically each electro-thermal iteration and triggers THERM-RUNAWAY!
    let dsl_ntc = r#"
        board "NTC Runaway" { size: 40mm x 30mm; layers: 2 }
        parts {
            R1: res_1206 = 25 (tc1=-0.008, rth_jc=8) @ (20mm, 15mm, 0deg)
        }
        nets {
            VIN { R1.1 }
            GND { R1.2 } @pour
        }
        sim {
            supply VIN = dc(5V)
            op
            electro_thermal max_iter=8 tol=0.2 runaway_c=135
        }
    "#;
    let c_ntc = parse_kirch(dsl_ntc).expect("parse ntc");
    let mut sim_ntc = run_all_simulations(&c_ntc).expect("sim ntc");
    let mut b_ntc = auto_place_pcb(&c_ntc, 0);
    let mut ev_ntc = evaluate_hardware(&c_ntc, &mut b_ntc, false);
    kirch::check::run_coupled_electro_thermal(&c_ntc, &b_ntc, &mut sim_ntc, &mut ev_ntc);

    let et_ntc = sim_ntc.electro_thermal.as_ref().expect("electro_thermal result");
    assert!(et_ntc.runaway, "NTC positive feedback must trigger thermal runaway: {et_ntc:?}");
    assert!(et_ntc.final_t_max_c > et_ntc.initial_t_max_c, "NTC peak temp must rise");
    assert!(et_ntc.final_total_power_w > et_ntc.initial_total_power_w, "NTC power must escalate");
    assert!(et_ntc.t_history_c.len() >= 2);
    for w in et_ntc.t_history_c.windows(2) {
        assert!(w[1] > w[0], "NTC temperature history must climb monotonically: {:?}", et_ntc.t_history_c);
    }
    assert!(
        ev_ntc.thermal.iter().any(|d| d.code == "THERM-RUNAWAY" && d.severity == Severity::Error),
        "expected THERM-RUNAWAY Error diagnostic, got: {:?}",
        ev_ntc.thermal
    );
}

#[test]
fn test_v2531_via_impedance_johnson_bogatin_exact_si_via_and_examples_clean() {
    // 1. Analytical Howard Johnson / Bogatin verification (< 0.5% error)
    let (h_mm, d_mm, d1_mm, d2_mm, er, z0) = (1.6_f64, 0.3_f64, 0.6_f64, 1.1_f64, 4.4_f64, 50.0_f64);
    let (l_nh, c_pf, z_via, mm_pct, gamma) =
        kirch::si::calc_via_impedance(h_mm, d_mm, d1_mm, d2_mm, er, z0);

    let h_in = h_mm / 25.4;
    let d_in = d_mm / 25.4;
    let d1_in = d1_mm / 25.4;
    let d2_in = d2_mm / 25.4;
    let l_exact = 5.08 * h_in * ((4.0 * h_in / d_in).ln() + 1.0);
    let c_exact = (1.41 * er * h_in * d1_in) / (d2_in - d1_in);
    let z_exact = (1000.0 * l_exact / c_exact).sqrt();
    let gamma_exact = (z_exact - z0).abs() / (z_exact + z0);
    let mm_exact = ((z_exact - z0).abs() / z0) * 100.0;

    assert!(((l_nh - l_exact) / l_exact).abs() < 0.005, "L_via {l_nh:.4} vs {l_exact:.4}");
    assert!(((c_pf - c_exact) / c_exact).abs() < 0.005, "C_via {c_pf:.4} vs {c_exact:.4}");
    assert!(((z_via - z_exact) / z_exact).abs() < 0.005, "Z_via {z_via:.4} vs {z_exact:.4}");
    assert!((gamma - gamma_exact).abs() < 0.002);
    assert!((mm_pct - mm_exact).abs() < 0.1);

    // 2. Oversized pad / tight clearance high-speed via triggers SI-VIA; optimized pad clears it
    let dsl = r#"
        board "HS Via Test" {
            size: 40mm x 26mm
            layers: 4
            thickness: 1.6mm
            substrate_er: 4.4
            rules { clearance: 0.15mm; trace: 0.20mm }
        }
        parts {
            R1: res_0603 = 50 @ (10mm, 13mm, 0deg)
            R2: res_0603 = 50 @ (30mm, 13mm, 0deg)
        }
        nets {
            RF_SIG { R1.1, R2.1 } @impedance(50ohm)
            GND    { R1.2, R2.2 } @pour
        }
    "#;
    let c = parse_kirch(dsl).expect("parse hs via");
    let rf_idx = c.nets.iter().position(|n| n.name == "RF_SIG").expect("RF_SIG");

    // Bad via: oversized 1.2mm pad -> high C_via -> Z_via ~ 27.9Ω -> mismatch ~44.2% > 35% -> SI-VIA
    let mut b_bad = auto_place_pcb(&c, 0);
    b_bad.vias.push(kirch::pcb::Via {
        net_idx: rf_idx,
        x: 20.0,
        y: 13.0,
        size: 1.20,
        drill: 0.30,
    });
    let ev_bad = evaluate_hardware(&c, &mut b_bad, false);
    assert_eq!(ev_bad.si.via_impedance.len(), 1);
    assert!(ev_bad.si.via_impedance[0].exceeds_limit, "oversized via must exceed 35% mismatch");
    assert!(
        ev_bad.si_diags.iter().any(|d| d.code == "SI-VIA"),
        "expected SI-VIA warning, got: {:?}",
        ev_bad.si_diags
    );

    // Verify JSON serialization of `signal_integrity.via_impedance`
    let si_j = kirch::pipeline::si_to_json(&ev_bad.si);
    assert!(matches!(si_j.get("via_impedance"), Some(Json::Array(a)) if a.len() == 1));

    // Good via: optimized 0.55mm pad / 0.25mm drill -> Z_via ~ 44.5Ω -> mismatch ~11% < 35% -> 0 SI-VIA
    let mut b_ok = auto_place_pcb(&c, 0);
    b_ok.vias.push(kirch::pcb::Via {
        net_idx: rf_idx,
        x: 20.0,
        y: 13.0,
        size: 0.55,
        drill: 0.25,
    });
    let ev_ok = evaluate_hardware(&c, &mut b_ok, false);
    assert_eq!(ev_ok.si.via_impedance.len(), 1);
    assert!(!ev_ok.si.via_impedance[0].exceeds_limit);
    assert!(!ev_ok.si_diags.iter().any(|d| d.code == "SI-VIA"));

    // 3. Zero SI-VIA / THERM-RUNAWAY false alarms across all 5 built-in example boards
    for ex in [
        "examples/01_usbc_ldo.kirch",
        "examples/02_sallen_key_lpf.kirch",
        "examples/03_rp2040_i2c_devboard.kirch",
        "examples/04_esp32_4layer_iot.kirch",
        "examples/05_buck_dcdc_converter.kirch",
    ] {
        let src = fs::read_to_string(ex).expect("read example");
        let ce = parse_kirch(&src).expect("parse example");
        let mut be = auto_place_pcb(&ce, 0);
        route_pcb(&ce, &mut be, 8);
        generate_copper_pours(&ce, &mut be);
        place_silkscreen_labels(&ce, &mut be);
        let ev = evaluate_hardware(&ce, &mut be, false);
        assert!(
            !ev.si_diags.iter().any(|d| d.code == "SI-VIA"),
            "unexpected SI-VIA false positive on {ex}: {:?}",
            ev.si_diags
        );
        assert!(
            !ev.thermal.iter().any(|d| d.code == "THERM-RUNAWAY"),
            "unexpected THERM-RUNAWAY false positive on {ex}"
        );
    }
}

#[test]
fn test_v2532_inductor_saturation_rl_step_exact_and_sim_isat() {
    // RL step charging: V=10V, R=2Ohm, L=100uH -> tau=50us, I_final = 5.00A
    let make_rl = |i_sat: &str| {
        format!(
            r#"
        board "RL Inductor Saturation" {{ size: 36mm x 24mm }}
        parts {{
            R1: res_1206 = 2
            L1: ind_0805 = 100u i_sat={i_sat}
        }}
        nets {{
            VIN {{ R1.1 }}
            SW  {{ R1.2, L1.1 }}
            GND {{ L1.2 }} @pour
        }}
        sim {{
            supply VIN = dc(10V)
            op
            tran 0s..400us step 2us uic probe(SW)
        }}
        "#
        )
    };

    // 1. i_sat = 4A -> I_peak = 5.00A (< 1% err) -> 125% -> SIM-ISAT Error
    let dsl_err = make_rl("4A");
    let c_err = parse_kirch(&dsl_err).expect("parse rl err");
    let sim_err = run_all_simulations(&c_err).expect("sim rl err");
    assert_eq!(sim_err.inductor_saturation.len(), 1);
    let ind = &sim_err.inductor_saturation[0];
    assert_eq!(ind.designator, "L1");
    assert!(
        ((ind.i_peak_a - 5.0) / 5.0).abs() < 0.01,
        "RL step I_peak={:.4}A vs exact 5.000A",
        ind.i_peak_a
    );
    assert!(ind.i_ripple_a > 4.9, "expected ripple >4.9A from 0->5A step, got {:.3}A", ind.i_ripple_a);
    assert!(ind.sat_pct > 120.0 && ind.status == "error");

    let mut b_err = auto_place_pcb(&c_err, 0);
    let mut ev_err = evaluate_hardware(&c_err, &mut b_err, false);
    kirch::check::refresh_derating_with_sim(&c_err, &sim_err, &mut ev_err);
    assert!(
        ev_err.thermal.iter().any(|d| d.code == "SIM-ISAT" && d.severity == Severity::Error),
        "expected SIM-ISAT Error, got: {:?}",
        ev_err.thermal
    );
    assert!(ev_err.derating.items.iter().any(|it| it.metric == "i_sat_a" && it.status == "error"));

    // Verify WASM JSON exposes `simulation.inductor_saturation`
    let j = Json::parse(&compile_and_simulate_json(&dsl_err).expect("wasm sim")).expect("json");
    assert!(matches!(
        j.get("simulation").and_then(|s| s.get("inductor_saturation")),
        Some(Json::Array(a)) if a.len() == 1
    ));

    // 2. i_sat = 5.5A -> ~90.9% -> SIM-ISAT Warning
    let c_warn = parse_kirch(&make_rl("5.5A")).expect("parse rl warn");
    let sim_warn = run_all_simulations(&c_warn).expect("sim rl warn");
    let dw = kirch::check::audit_inductor_saturation(&sim_warn);
    assert!(dw.iter().any(|d| d.code == "SIM-ISAT" && d.severity == Severity::Warning));

    // 3. i_sat = 8A -> ~62.5% -> 0 SIM-ISAT
    let c_ok = parse_kirch(&make_rl("8A")).expect("parse rl ok");
    let sim_ok = run_all_simulations(&c_ok).expect("sim rl ok");
    assert_eq!(sim_ok.inductor_saturation[0].status, "pass");
    assert!(kirch::check::audit_inductor_saturation(&sim_ok).is_empty());
}

#[test]
fn test_v2532_return_gnd_via_si_retvia_autofix_zero_drc_and_examples_clean() {
    let dsl = r#"
        board "HS Return Via Test" {
            size: 44mm x 28mm
            layers: 4
            rules { clearance: 0.20mm; trace: 0.25mm }
        }
        parts {
            R1: res_0603 = 50 @ (8mm, 14mm, 0deg)
            R2: res_0603 = 50 @ (36mm, 14mm, 0deg)
        }
        nets {
            RF_SIG { R1.1, R2.1 } @impedance(50ohm)
            GND    { R1.2, R2.2 } @pour
        }
    "#;
    let c = parse_kirch(dsl).expect("parse retvia");
    let rf_idx = c.nets.iter().position(|n| n.name == "RF_SIG").expect("RF_SIG");

    // 1. Without --autofix: isolated high-speed via at (22, 14) triggers SI-RETVIA
    let mut b = auto_place_pcb(&c, 0);
    b.vias.push(kirch::pcb::Via {
        net_idx: rf_idx,
        x: 22.0,
        y: 14.0,
        size: 0.60,
        drill: 0.30,
    });
    let ev = evaluate_hardware(&c, &mut b, false);
    assert_eq!(ev.si.return_vias.len(), 1);
    assert!(ev.si.return_vias[0].exceeds_limit);
    assert!(ev.si.return_vias[0].nearest_gnd_via_mm > 2.5);
    assert!(
        ev.si_diags.iter().any(|d| d.code == "SI-RETVIA"),
        "expected SI-RETVIA warning, got: {:?}",
        ev.si_diags
    );
    let si_j = kirch::pipeline::si_to_json(&ev.si);
    assert!(matches!(si_j.get("return_vias"), Some(Json::Array(a)) if a.len() == 1));

    // 2. With --autofix: automatically places DRC-safe GND return via within 2.5mm -> 0 SI-RETVIA & 0 DRC!
    let mut b_fix = auto_place_pcb(&c, 0);
    b_fix.vias.push(kirch::pcb::Via {
        net_idx: rf_idx,
        x: 22.0,
        y: 14.0,
        size: 0.60,
        drill: 0.30,
    });
    let ev_fix = evaluate_hardware(&c, &mut b_fix, true);
    assert_eq!(ev_fix.si.return_vias.len(), 1);
    assert!(
        !ev_fix.si.return_vias[0].exceeds_limit && ev_fix.si.return_vias[0].nearest_gnd_via_mm <= 2.5,
        "autofix must place GND return via within 2.5mm, got {:.2}mm",
        ev_fix.si.return_vias[0].nearest_gnd_via_mm
    );
    assert!(!ev_fix.si_diags.iter().any(|d| d.code == "SI-RETVIA"));
    assert_eq!(ev_fix.drc_errors(), 0, "autofix return GND via must have 0 DRC errors: {:?}", ev_fix.drc);

    // 3. Zero SI-RETVIA / SIM-ISAT false alarms across all 5 built-in example boards
    for ex in [
        "examples/01_usbc_ldo.kirch",
        "examples/02_sallen_key_lpf.kirch",
        "examples/03_rp2040_i2c_devboard.kirch",
        "examples/04_esp32_4layer_iot.kirch",
        "examples/05_buck_dcdc_converter.kirch",
    ] {
        let src = fs::read_to_string(ex).expect("read example");
        let ce = parse_kirch(&src).expect("parse example");
        let sim_e = run_all_simulations(&ce).expect("sim example");
        assert!(kirch::check::audit_inductor_saturation(&sim_e).is_empty(), "SIM-ISAT false alarm on {ex}");
        let mut be = auto_place_pcb(&ce, 0);
        route_pcb(&ce, &mut be, 8);
        generate_copper_pours(&ce, &mut be);
        place_silkscreen_labels(&ce, &mut be);
        let ev_e = evaluate_hardware(&ce, &mut be, false);
        assert!(
            !ev_e.si_diags.iter().any(|d| d.code == "SI-RETVIA"),
            "unexpected SI-RETVIA false alarm on {ex}: {:?}",
            ev_e.si_diags
        );
    }
}
