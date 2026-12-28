//! v2.5.0 integration tests:
//! 1. Smooth Voltage-Controlled Switch (`sw`) + 12V->5V Buck DC-DC converter analytical verification
//! 2. Native KiCad `.kicad_sch` roundtrip & external KiCad v8 import + CLI `kirch import-kicad-sch`
//! 3. Browser WASM in-memory public API (`compile_and_simulate_json`, `compile_and_render_svg`, `evaluate_dsl_json`)

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::process::Command;

use kirch::check::{Severity, run_erc};
use kirch::dsl::parse_kirch;
use kirch::json::Json;
use kirch::kicad_sch::{import_kicad_sch_to_dsl, parse_kicad_sch};
use kirch::pipeline::run_full_build;
use kirch::spice::run_all_simulations;
use kirch::wasm_api::{
    compile_and_render_svg, compile_and_simulate_json, evaluate_dsl_json, import_kicad_sch_dsl,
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
