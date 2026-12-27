//! Round 2 (v2.2.0) frontier feature verification suite:
//! 1. SPICE `.noise` Johnson-Nyquist thermal noise (`sqrt(4kTRB)`) & RC `sqrt(kT/C)` theorem (< 2% error) + `noise_psd.png`
//! 2. SPICE `.noise` diode shot noise (`2qI`) & OpAmp input-referred noise propagation
//! 3. Hierarchical reusable `subckt` / `use` expansion (`S1_R1`, `S1_C1`, ...) + full SPICE/PCB build
//! 4. Native KiCad v8 `.kicad_mod` footprint import via DSL `footprint(...)` & CLI `kirch import-footprint`
//! 5. Zero-CDN single-file interactive HTML5 `board_viewer.html` end-to-end build (`--html`)

use std::fs;
use std::path::PathBuf;
use std::process::Command;

use kirch::dsl::parse_kirch;
use kirch::export::validate_gerber_syntax;
use kirch::export_3d::validate_glb_syntax;
use kirch::json::Json;
use kirch::pipeline::run_full_build_ex;
use kirch::spice::run_all_simulations;

const K_B: f64 = 1.380_649e-23;
const T_NOM: f64 = 300.0;

#[test]
fn test_v22_spice_noise_johnson_nyquist_and_kt_over_c_exact() {
    // 1. Pure resistor Johnson-Nyquist thermal noise: R = 10k, B = 100kHz - 10Hz
    // Exact: spot = sqrt(4*k*T*R) = 12.8716 nV/rtHz, Vrms = sqrt(4*k*T*R*B) = 4.0702 uVrms
    let dsl_r = r#"
        parts {
            R1: res_0603 = 10k
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2 }
            GND  {}
        }
        sim {
            supply VIN = dc(0V)
            noise 10Hz..100kHz pts 200 output(VOUT) ref(1V)
        }
    "#;
    let c_r = parse_kirch(dsl_r).unwrap();
    let rep_r = run_all_simulations(&c_r).unwrap();
    assert_eq!(rep_r.noise.len(), 1);
    let nr = &rep_r.noise[0];
    let exact_spot_nv = (4.0 * K_B * T_NOM * 10_000.0).sqrt() * 1e9;
    let exact_rms_v = (4.0 * K_B * T_NOM * 10_000.0 * (100_000.0 - 10.0)).sqrt();
    let spot_err = (nr.spot_nv_rt_hz[100] - exact_spot_nv).abs() / exact_spot_nv;
    let rms_err = (nr.total_rms_v - exact_rms_v).abs() / exact_rms_v;
    assert!(
        spot_err < 0.005,
        "Johnson-Nyquist spot noise err {:.3}% (got {:.4} vs {:.4} nV/rtHz)",
        spot_err * 100.0,
        nr.spot_nv_rt_hz[100],
        exact_spot_nv
    );
    assert!(
        rms_err < 0.01,
        "Johnson-Nyquist integrated RMS err {:.3}% (got {:.4}uV vs {:.4}uV)",
        rms_err * 100.0,
        nr.total_rms_uv,
        exact_rms_v * 1e6
    );

    // 2. RC Lowpass exact kT/C Noise Theorem: R = 10k, C = 10nF -> Vrms = sqrt(kT/C) = 0.64358 uVrms
    let dsl_rc = r#"
        board "RC Noise kT/C" { size: 42mm x 26mm }
        parts {
            R1: res_0603 = 10k
            C1: cap_0603 = 10nF
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, C1.1 }
            GND  { C1.2 } @pour
        }
        sim {
            supply VIN = dc(0V)
            noise 1Hz..500kHz pts 400 output(VOUT) ref(1V)
            assert noise rms(VOUT) in 0.60uV..0.68uV
        }
    "#;
    let out_dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("v22_noise_ktc");
    let out = run_full_build_ex(dsl_rc, None, &out_dir, true, false).unwrap();
    let nrc = &out.sim.noise[0];
    let exact_ktc = (K_B * T_NOM / 10e-9).sqrt();
    let ktc_err = (nrc.total_rms_v - exact_ktc).abs() / exact_ktc;
    assert!(
        ktc_err < 0.015,
        "RC kT/C noise theorem error {:.3}% >= 1.5% (got {:.4}uV vs {:.4}uV)",
        ktc_err * 100.0,
        nrc.total_rms_uv,
        exact_ktc * 1e6
    );
    assert!(out.sim.assertions[0].passed);
    assert_eq!(out.artifacts.noise_pngs.len(), 1);
    assert!(fs::metadata(&out.artifacts.noise_pngs[0]).unwrap().len() > 3000);
}

#[test]
fn test_v22_spice_noise_diode_shot_and_opamp_contributors() {
    // OpAmp unity-gain buffer with en=20nV/rtHz driven by a forward-biased diode + resistor
    let dsl = r#"
        parts {
            R1: res_0603 = 1k
            D1: diode_sod123 = 1N4148
            U1: opamp_soic8 = OPA134 (gbw=8MHz, aol=100000, en=20nV, fc_noise=10Hz)
        }
        nets {
            VIN  { R1.1 }
            VD   { R1.2, D1.A, U1.INP }
            VOUT { U1.OUT, U1.INM }
            GND  { D1.K }
        }
        sim {
            supply VIN = dc(5V)
            op
            noise 100Hz..100kHz pts 120 output(VOUT) ref(1V)
        }
    "#;
    let c = parse_kirch(dsl).unwrap();
    let rep = run_all_simulations(&c).unwrap();
    let ns = &rep.noise[0];
    // At 10kHz, OpAmp en = 20 nV/rtHz dominates over ~1nV resistor/diode parallel impedance
    assert!(
        ns.spot_nv_rt_hz[60] > 18.0 && ns.spot_nv_rt_hz[60] < 24.0,
        "expected ~20 nV/rtHz OpAmp noise floor, got {:.2} nV/rtHz",
        ns.spot_nv_rt_hz[60]
    );
    assert!(ns.snr_db > 80.0 && ns.snr_db < 150.0);
    assert!(
        ns.top_contributors.first().is_some_and(|(name, pct)| name == "U1" && *pct > 80.0),
        "expected U1 as top noise contributor, got {:?}",
        ns.top_contributors
    );
}

#[test]
fn test_v22_hierarchical_subckt_expansion_and_full_build() {
    // Two cascaded RC stages using reusable `subckt rc_stage(IN, OUT, GND)`
    // Identical stages R=1k, C=100nF -> f_0 = 1591.55 Hz; cascaded -3dB fc = f_0 * sqrt((sqrt(13)-3)/2) ~ 0.374 * f_0 ~ 595 Hz!
    let dsl = r#"
        board "Cascaded Subckt LPF" {
            size: 48mm x 30mm
            layers: 2
            mask: green
        }
        subckt rc_stage(IN, OUT, GND) {
            parts {
                R1: res_0603 = 1k
                C1: cap_0603 = 100nF
            }
            nets {
                IN  { R1.1 }
                OUT { R1.2, C1.1 }
                GND { C1.2 }
            }
        }
        parts {
            use S1: rc_stage(IN=VIN, OUT=N1, GND=GND)
            use S2: rc_stage(IN=N1, OUT=VOUT, GND=GND)
        }
        nets {
            GND {} @pour
        }
        sim {
            supply VIN = ac(1V)
            ac 10Hz..100kHz pts 200 input(V_VIN) output(VOUT)
        }
    "#;
    let out_dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("v22_subckt_lpf");
    let out = run_full_build_ex(dsl, None, &out_dir, true, true).unwrap();

    // Verify deterministic hierarchical refdes expansion
    let refs: Vec<&str> = out.circuit.parts.iter().map(|p| p.designator.as_str()).collect();
    assert_eq!(refs, vec!["S1_R1", "S1_C1", "S2_R1", "S2_C1"]);
    assert_eq!(out.eval.erc_errors(), 0);
    assert_eq!(out.eval.drc_errors(), 0);
    assert_eq!(out.board.airwires.len(), 0);

    // Exact 2-stage passive RC -3dB cutoff: |H(jw)|^2 = 1 / ((1 - x^2)^2 + 9x^2) = 1/2 => x^4 + 7x^2 - 1 = 0 => x = sqrt((sqrt(53)-7)/2) = 0.37423
    let exact_fc = (1.0 / (2.0 * std::f64::consts::PI * 1000.0 * 100e-9)) * ((53.0_f64.sqrt() - 7.0) * 0.5).sqrt();
    let sim_fc = out.sim.ac[0].cutoff_3db_hz.unwrap();
    let err = (sim_fc - exact_fc).abs() / exact_fc;
    assert!(
        err < 0.01,
        "cascaded subckt fc error {:.3}% (got {sim_fc:.2}Hz vs {exact_fc:.2}Hz)",
        err * 100.0
    );

    // Verify interactive HTML viewer generated
    let hp = out.artifacts.html_viewer.as_ref().expect("HTML viewer missing");
    let html = fs::read_to_string(hp).unwrap();
    assert!(html.contains("S1_R1") && html.contains("S2_C1"));
}

#[test]
fn test_v22_kicad_mod_dsl_import_cli_and_html_viewer() {
    let tmp = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("v22_kicad_mod_e2e");
    fs::create_dir_all(&tmp).unwrap();

    let mod_path = tmp.join("custom_ic.kicad_mod");
    let mod_src = r#"
(footprint "Custom_QFP4_Test"
  (version 20240108)
  (layer "F.Cu")
  (fp_rect (start -2.0 -2.0) (end 2.0 2.0) (stroke (width 0.12)) (layer "F.SilkS"))
  (fp_rect (start -3.8 -2.8) (end 3.8 2.8) (stroke (width 0.05)) (layer "F.CrtYd"))
  (pad "1" smd roundrect (at -2.6 -0.8) (size 1.4 0.6) (layers "F.Cu" "F.Mask"))
  (pad "2" smd roundrect (at -2.6 0.8) (size 1.4 0.6) (layers "F.Cu" "F.Mask"))
  (pad "3" smd roundrect (at 2.6 0.8) (size 1.4 0.6) (layers "F.Cu" "F.Mask"))
  (pad "4" smd roundrect (at 2.6 -0.8) (size 1.4 0.6) (layers "F.Cu" "F.Mask"))
)
"#;
    fs::write(&mod_path, mod_src).unwrap();

    // 1. Test CLI `kirch import-footprint <file.kicad_mod> --json`
    let bin = env!("CARGO_BIN_EXE_kirch");
    let cli_out = Command::new(bin)
        .arg("import-footprint")
        .arg(&mod_path)
        .arg("--json")
        .output()
        .expect("failed to run kirch import-footprint");
    assert!(
        cli_out.status.success(),
        "import-footprint failed: {}",
        String::from_utf8_lossy(&cli_out.stderr)
    );
    let parsed_json = Json::parse(&String::from_utf8(cli_out.stdout).unwrap()).unwrap();
    assert_eq!(parsed_json.get("footprint").and_then(Json::as_str), Some("Custom_QFP4_Test"));
    assert_eq!(parsed_json.get("pin_count").and_then(Json::as_f64), Some(4.0));

    // 2. Test referencing the `.kicad_mod` inside `.kirch` DSL + full build with `--html`
    let kirch_dsl = r#"
        board "Custom KiCad Mod Board" {
            size: 46mm x 30mm
            layers: 2
            mask: black
        }
        parts {
            U1: footprint("custom_ic.kicad_mod") = CUSTOM_ASIC
            R1: res_0603 = 10k
            C1: cap_0603 = 100nF
        }
        nets {
            VIN  { U1.1, R1.1 }
            VOUT { U1.4, R1.2, C1.1 }
            GND  { U1.2, U1.3, C1.2 } @pour
        }
        sim {
            supply VIN = dc(3.3V)
            op
        }
    "#;
    let out_dir = tmp.join("build_out");
    let out = run_full_build_ex(kirch_dsl, Some(&tmp), &out_dir, true, true).unwrap();
    assert_eq!(out.eval.erc_errors(), 0);
    assert_eq!(out.eval.drc_errors(), 0);
    assert_eq!(out.board.airwires.len(), 0);
    assert_eq!(out.circuit.parts[0].spec.footprint_name, "Custom_QFP4_Test");

    for gf in &out.artifacts.export.gerber_files {
        validate_gerber_syntax(&fs::read_to_string(gf).unwrap()).unwrap();
    }
    validate_glb_syntax(&fs::read(&out.artifacts.export.model_3d_glb).unwrap()).unwrap();
    let html_path = out.artifacts.html_viewer.as_ref().unwrap();
    assert!(fs::metadata(html_path).unwrap().len() > 6000);
}
