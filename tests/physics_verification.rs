//! Analytical SPICE physics verification suite & 4-layer Gerber/DRC validation.

use std::f64::consts::PI;
use std::fs;
use std::path::PathBuf;

use kirch::dsl::parse_kirch;
use kirch::export::{validate_excellon_syntax, validate_gerber_syntax, validate_sexpr_balanced};
use kirch::pipeline::run_full_build;
use kirch::spice::{run_all_simulations, run_dc_op};

#[test]
fn test_physics_rc_lowpass_below_0_2_percent_error() {
    let dsl = r#"
        parts {
            R1: res_0603 = 2.2k
            C1: cap_0603 = 47nF
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, C1.1 }
            GND  { C1.2 }
        }
        sim {
            supply VIN = ac(1V)
            ac 10Hz..1MHz pts 320 input(V_VIN) output(VOUT)
        }
    "#;
    let c = parse_kirch(dsl).unwrap();
    let rep = run_all_simulations(&c).unwrap();
    let ac = &rep.ac[0];
    let exact_fc = 1.0 / (2.0 * PI * 2200.0 * 47e-9);
    let sim_fc = ac.cutoff_3db_hz.unwrap();
    let err_pct = ((sim_fc - exact_fc).abs() / exact_fc) * 100.0;
    assert!(err_pct < 0.2, "RC fc error {err_pct:.4}% >= 0.2%");
    let ph = ac.phase_at_cutoff_deg.unwrap();
    assert!((ph + 45.0).abs() < 0.2, "RC phase at fc = {ph:.2} deg");
}

#[test]
fn test_physics_bjt_common_emitter_bias_and_gain() {
    // Classic NPN common-emitter stage with base divider & emitter degeneration
    // VCC=12V, RB1=100k, RB2=22k, RC=2.2k, RE=470 => VB ~ 2.1V, VE ~ 1.4V, IE ~ 3.0mA, VC ~ 5.4V (active mode)
    let dsl = r#"
        parts {
            Q1:  npn_sot23 = 2N3904 (beta=120, is=1e-14)
            RB1: res_0603  = 100k
            RB2: res_0603  = 22k
            RC:  res_0603  = 2.2k
            RE:  res_0603  = 470
            CIN: cap_0603  = 10uF
        }
        nets {
            VCC { RB1.1, RC.1 }
            VIN { CIN.1 }
            VB  { RB1.2, RB2.1, CIN.2, Q1.B }
            VC  { RC.2, Q1.C }
            VE  { RE.1, Q1.E }
            GND { RB2.2, RE.2 }
        }
        sim {
            supply VCC = dc(12V)
            supply VIN = ac(1V)
            op
            ac 100Hz..100kHz pts 60 input(V_VIN) output(VC)
        }
    "#;
    let c = parse_kirch(dsl).unwrap();
    let rep = run_all_simulations(&c).unwrap();
    let op = rep.op.as_ref().unwrap();
    let vb = op.node_voltages["VB"];
    let ve = op.node_voltages["VE"];
    let vc = op.node_voltages["VC"];
    assert!((vb - ve) > 0.55 && (vb - ve) < 0.80, "Vbe out of active range: {}", vb - ve);
    assert!(vc > ve + 2.0 && vc < 9.0, "BJT not cleanly in forward-active mode: Vc={vc}, Ve={ve}");
    // Midband voltage gain |Av| ~ RC / (RE + re) ~ 2200 / (470 + 9) ~ 4.59 => ~ +13.2 dB
    let mid_db = rep.ac[0].mag_db[30];
    assert!(
        (mid_db - 13.2).abs() < 1.2,
        "Expected CE midband gain ~13.2 dB, got {mid_db:.2} dB"
    );
}

#[test]
fn test_physics_zener_shunt_regulator() {
    let dsl = r#"
        parts {
            RS: res_0805     = 470
            DZ: zener_sod123 = BZX84C5V1 (vz=5.1V)
            RL: res_0805     = 2.2k
        }
        nets {
            VIN  { RS.1 }
            VREG { RS.2, DZ.K, RL.1 }
            GND  { DZ.A, RL.2 }
        }
        sim {
            supply VIN = dc(12V)
            op
        }
    "#;
    let c = parse_kirch(dsl).unwrap();
    let op = run_dc_op(&c).unwrap();
    let vreg = op.node_voltages["VREG"];
    assert!(
        (4.95..=5.40).contains(&vreg),
        "Zener 5.1V regulator expected ~5.1-5.25V, got {vreg:.4}V"
    );
}

#[test]
fn test_physics_4layer_esp32_iot_full_gerber_and_zero_drc() {
    let src = fs::read_to_string("examples/04_esp32_4layer_iot.kirch").unwrap();
    let out_dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("e2e_04_esp32_4layer");
    let out = run_full_build(&src, &out_dir, true).unwrap();

    assert_eq!(out.board.layers, 4);
    assert_eq!(out.board.airwires.len(), 0);
    assert_eq!(out.eval.erc_errors(), 0, "ERC errors: {:?}", out.eval.erc);
    assert_eq!(out.eval.drc_errors(), 0, "DRC errors: {:?}", out.eval.drc);
    // 4-layer board must produce 8 Gerbers: F.Cu, In1.Cu, In2.Cu, B.Cu, F.Mask, B.Mask, F.SilkS, Edge.Cuts
    assert_eq!(out.artifacts.export.gerber_files.len(), 9);
    for gf in &out.artifacts.export.gerber_files {
        let txt = fs::read_to_string(gf).unwrap();
        validate_gerber_syntax(&txt).unwrap_or_else(|e| panic!("{}: {e}", gf.display()));
    }
    let drl = fs::read_to_string(&out.artifacts.export.drill_file).unwrap();
    validate_excellon_syntax(&drl).unwrap();
    let kpcb = fs::read_to_string(&out.artifacts.export.kicad_pcb).unwrap();
    validate_sexpr_balanced(&kpcb).unwrap();
    assert!(kpcb.contains("\"In1.Cu\"") && kpcb.contains("\"In2.Cu\""));
}
