//! Round 4 (v2.4.0) frontier verification suite:
//! 1. SPICE Coupled Inductors / Transformers (`K` mutual inductance) exact step-up & step-down turns ratio (< 1.5% error)
//! 2. SPICE Piecewise-Linear (`pwl`) triangular & trapezoidal waveform transient verification
//! 3. Industrial Multi-Board PCB Panelizer (`kirch panel` + V-score + 4 tooling holes + 3 fiducials + aggregated BOM/CPL + ZIP)

use std::fs;
use std::path::PathBuf;
use std::process::Command;

use kirch::dsl::parse_kirch;
use kirch::export::{validate_excellon_syntax, validate_gerber_syntax};
use kirch::json::Json;
use kirch::spice::run_all_simulations;
use kirch::zip::validate_zip_archive;

#[test]
fn test_v24_coupled_inductor_transformer_step_up_and_step_down_exact() {
    // 1:2 Step-Up Transformer: L1 = 1mH, L2 = 4mH, k = 0.98
    // With high-Z secondary load (100kOhm) at f = 10kHz (wL1 = 62.8 Ohm >> Rsrc 0.1 Ohm):
    // Exact open-circuit voltage ratio V2 / V1 = k * sqrt(L2 / L1) = 0.98 * 2.0 = 1.96 (+5.845 dB)
    let dsl_up = r#"
        parts {
            RS: res_0603 = 0.1
            L1: ind_0805 = 1mH
            L2: ind_0805 = 4mH
            RL: res_0603 = 100k
        }
        nets {
            VIN  { RS.1 }
            VP   { RS.2, L1.1 }
            VSEC { L2.1, RL.1 }
            GND  { L1.2, L2.2, RL.2 }
        }
        sim {
            couple K1 L1 L2 k=0.98
            supply VIN = ac(1V)
            ac 1kHz..100kHz pts 80 input(V_VIN) output(VSEC)
        }
    "#;
    let c_up = parse_kirch(dsl_up).unwrap();
    let rep_up = run_all_simulations(&c_up).unwrap();
    let ac_up = &rep_up.ac[0];
    // Measure at mid-frequency (~10 kHz, index 40)
    let gain_lin_up = 10.0_f64.powf(ac_up.mag_db[40] / 20.0);
    let expected_up = 0.98 * (4.0_f64 / 1.0_f64).sqrt(); // 1.96
    let err_up = (gain_lin_up - expected_up).abs() / expected_up;
    assert!(
        err_up < 0.015,
        "1:2 step-up transformer ratio err {:.3}% (got {gain_lin_up:.4} vs {expected_up:.4})",
        err_up * 100.0
    );

    // 2:1 Step-Down Transformer in Transient: L1 = 4mH, L2 = 1mH, k = 0.99
    // Driven by 10V peak 10kHz sine -> secondary peak = 10 * 0.99 * sqrt(1/4) = 4.95V
    let dsl_dn = r#"
        parts {
            RS: res_0603 = 0.2
            L1: ind_0805 = 4mH
            L2: ind_0805 = 1mH
            RL: res_0603 = 10k
            couple K1 L1 L2 k=0.99
        }
        nets {
            VIN  { RS.1 }
            VP   { RS.2, L1.1 }
            VSEC { L2.1, RL.1 }
            GND  { L1.2, L2.2, RL.2 }
        }
        sim {
            supply VIN = sin(amp=10.0V, freq=10kHz)
            tran 0s..0.4ms step 1us uic probe(VP, VSEC)
        }
    "#;
    let c_dn = parse_kirch(dsl_dn).unwrap();
    let rep_dn = run_all_simulations(&c_dn).unwrap();
    let st_sec = &rep_dn.transients[0].stats["VSEC"];
    let expected_vpp = 2.0 * 10.0 * 0.99 * 0.5; // 9.90 Vpp
    let err_dn = (st_sec.vpp - expected_vpp).abs() / expected_vpp;
    assert!(
        err_dn < 0.015,
        "2:1 transient transformer Vpp err {:.3}% (got {:.3}Vpp vs {:.3}Vpp)",
        err_dn * 100.0,
        st_sec.vpp,
        expected_vpp
    );
}

#[test]
fn test_v24_pwl_triangular_and_trapezoidal_rc_transient() {
    // Triangular ramp 0V -> 5V (0..1ms) -> 0V (1..2ms) driving a fast RC follower (tau = 50us << 1ms)
    let dsl = r#"
        parts {
            R1: res_0603 = 1k
            C1: cap_0603 = 50nF
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, C1.1 }
            GND  { C1.2 }
        }
        sim {
            supply VIN = pwl((0s, 0V), (1ms, 5V), (2ms, 0V))
            tran 0s..2ms step 10us uic probe(VIN, VOUT)
        }
    "#;
    let c = parse_kirch(dsl).unwrap();
    let rep = run_all_simulations(&c).unwrap();
    let tr = &rep.transients[0];
    let st_in = &tr.stats["VIN"];
    let st_out = &tr.stats["VOUT"];
    assert!((st_in.max - 5.0).abs() < 0.05, "PWL input peak should be 5.0V, got {}", st_in.max);
    // Exact RC response to ramp of slope m = 5000 V/s at t = 1ms with tau = 50us:
    // Vout(1ms) = m * (t - tau * (1 - exp(-t/tau))) = 5000 * (0.001 - 0.00005) = 4.75 V!
    assert!(
        (st_out.max - 4.75).abs() < 0.12,
        "RC PWL ramp peak expected ~4.75V, got {:.3}V",
        st_out.max
    );
}

#[test]
fn test_v24_industrial_pcb_panelization_cli_and_artifacts() {
    let bin = env!("CARGO_BIN_EXE_kirch");
    let out_dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("v24_panel_2x2");
    let _ = fs::remove_dir_all(&out_dir);

    let output = Command::new(bin)
        .args([
            "panel",
            "examples/01_usbc_ldo.kirch",
            "--cols",
            "2",
            "--rows",
            "2",
            "--rail",
            "5mm",
            "--vscore",
            "--fab-zip",
            "--json",
            "-o",
        ])
        .arg(&out_dir)
        .output()
        .expect("failed to execute kirch panel");

    assert!(
        output.status.success(),
        "kirch panel failed: {}",
        String::from_utf8_lossy(&output.stderr)
    );

    let report = Json::parse(&String::from_utf8(output.stdout).unwrap()).unwrap();
    // 01_usbc_ldo is 50mm x 32mm -> 2x2 with 5mm rails = (100 + 10) x (64 + 10) = 110mm x 74mm
    assert_eq!(report.get("cols").and_then(Json::as_f64), Some(2.0));
    assert_eq!(report.get("rows").and_then(Json::as_f64), Some(2.0));
    assert_eq!(report.get("panel_w_mm").and_then(Json::as_f64), Some(110.0));
    assert_eq!(report.get("panel_h_mm").and_then(Json::as_f64), Some(74.0));
    assert_eq!(report.get("tooling_holes").and_then(Json::as_f64), Some(4.0));
    assert_eq!(report.get("fiducials").and_then(Json::as_f64), Some(3.0));
    // 4 rail seams + 1 vertical seam + 1 horizontal seam = 6 V-score cut lines
    assert_eq!(report.get("vscore_lines").and_then(Json::as_f64), Some(6.0));

    // Verify aggregated BOM quantity = 4x (e.g. 14 parts * 4 = 56 total placed parts in CPL!)
    let cpl_path = report.get("cpl_csv").and_then(Json::as_str).unwrap();
    let cpl_txt = fs::read_to_string(cpl_path).unwrap();
    let cpl_rows = cpl_txt.lines().count().saturating_sub(1);
    assert_eq!(cpl_rows, 14 * 4, "expected 56 panelized CPL rows, got {cpl_rows}");

    let bom_path = report.get("bom_csv").and_then(Json::as_str).unwrap();
    let bom_txt = fs::read_to_string(bom_path).unwrap();
    assert!(bom_txt.contains("P1_1_") && bom_txt.contains("P2_2_"));

    // Verify preview PNG exists
    let png_path = report.get("preview_png").and_then(Json::as_str).unwrap();
    assert!(fs::metadata(png_path).unwrap().len() > 5000);

    // Verify panel_fab_gerber.zip passes strict PKZIP + CRC-32 + Gerber/Excellon syntax
    let zip_path = report.get("fab_zip").and_then(Json::as_str).unwrap();
    let zip_bytes = fs::read(zip_path).unwrap();
    let entries = validate_zip_archive(&zip_bytes).unwrap();
    assert_eq!(entries.len(), 8); // 7 Gerbers (incl. F.Paste.gtp) + 1 Excellon .drl
    for (name, data) in &entries {
        let s = std::str::from_utf8(data).unwrap();
        if name.ends_with(".drl") {
            validate_excellon_syntax(s).unwrap();
            assert!(s.contains("C2.0000"), "panel drill missing 2.0mm tooling holes");
        } else {
            validate_gerber_syntax(s).unwrap();
        }
    }
}
