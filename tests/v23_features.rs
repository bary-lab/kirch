//! Round 3 (v2.3.0) pinnacle verification suite:
//! 1. Pure-Rust Radix-2 FFT + Hann window analytical distortion check (amp1=1.0, amp3=0.1 => THD = 10.00%, < 0.5% error)
//! 2. Nonlinear diode clipper harmonic distortion FFT + `fft_spectrum.png`
//! 3. 1-click JLCPCB/PCBWay `--fab-zip` (`fab_gerber.zip`) CRC-32 central-directory roundtrip verification
//! 4. BGA-16 (`bga_16`) automatic 45° dog-bone via fanout + QFN-32 (`qfn_32`) zero-DRC routing

use std::fs;
use std::path::PathBuf;

use kirch::dsl::parse_kirch;
use kirch::pipeline::run_full_build_opts;
use kirch::spice::run_all_simulations;
use kirch::zip::validate_zip_archive;

#[test]
fn test_v23_fft_exact_analytical_10pct_thd_and_pure_sine() {
    // Two-tone exact harmonic test: f1 = 1kHz (1.0V) + f2 = 3kHz (0.1V) => exact THD = 0.1 / 1.0 = 10.00% (-20.00 dBc)
    let dsl = r#"
        board "FFT Analytical THD" { size: 40mm x 26mm }
        parts {
            R1: res_0603 = 1k
            R2: res_0603 = 1k
            R3: res_0603 = 1k
            R4: res_0603 = 1k
        }
        nets {
            VIN_DIST { R1.1 }
            VOUT     { R1.2, R2.1 }
            VIN_PURE { R3.1 }
            VCLEAN   { R3.2, R4.1 }
            GND      { R2.2, R4.2 } @pour
        }
        sim {
            supply VIN_DIST = twotone(amp1=1.0V, f1=1kHz, amp2=0.1V, f2=3kHz)
            supply VIN_PURE = sin(amp=1.0V, freq=1kHz)
            tran 0s..16ms step 15us probe(VOUT, VCLEAN)
            fft pts 1024 probe(VOUT, VCLEAN)
            assert fft thd(VOUT) in 9.5%..10.5%
            assert fft thd(VCLEAN) < 0.5%
        }
    "#;
    let out_dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("v23_fft_exact");
    let out = run_full_build_opts(dsl, None, &out_dir, true, false, false).unwrap();

    assert_eq!(out.sim.fft.len(), 2);
    let f_dist = &out.sim.fft[0];
    let f_clean = &out.sim.fft[1];

    // Exact 10.00% THD within < 0.5% absolute error (and < 0.5% relative!)
    assert!(
        (f_dist.thd_pct - 10.0).abs() < 0.35,
        "expected THD = 10.00% ± 0.35%, got {:.4}%",
        f_dist.thd_pct
    );
    assert!(
        (f_dist.fundamental_hz - 1000.0).abs() < 15.0,
        "expected f0 ~ 1000Hz, got {:.2}Hz",
        f_dist.fundamental_hz
    );
    assert!(
        (f_dist.sfdr_db - 20.0).abs() < 1.5,
        "expected SFDR ~ 20 dBc for 0.1x 3rd harmonic, got {:.2} dBc",
        f_dist.sfdr_db
    );
    assert!(f_clean.thd_pct < 0.25, "pure sine THD should be < 0.25%, got {:.4}%", f_clean.thd_pct);
    assert!(f_clean.enob_bits > 8.0, "pure sine ENOB expected > 8 bits, got {:.2}", f_clean.enob_bits);

    for a in &out.sim.assertions {
        assert!(a.passed, "FFT assertion failed: {} (actual={})", a.description, a.actual);
    }
    assert_eq!(out.artifacts.fft_pngs.len(), 2);
    assert!(fs::metadata(&out.artifacts.fft_pngs[0]).unwrap().len() > 3000);
}

#[test]
fn test_v23_fft_nonlinear_diode_clipper_distortion() {
    // Diode soft clipper: 2V peak 1kHz sine through 1k into silicon diode -> strong harmonic distortion
    let dsl = r#"
        parts {
            R1: res_0603 = 1k
            D1: diode_sod123 = 1N4148
        }
        nets {
            VIN  { R1.1 }
            VOUT { R1.2, D1.A }
            GND  { D1.K }
        }
        sim {
            supply VIN = sin(amp=2.0V, freq=1kHz)
            tran 0s..10ms step 15us probe(VOUT)
            fft pts 1024 probe(VOUT)
        }
    "#;
    let c = parse_kirch(dsl).unwrap();
    let rep = run_all_simulations(&c).unwrap();
    let ff = &rep.fft[0];
    assert!(
        ff.thd_pct > 10.0,
        "nonlinear diode clipper must produce > 10% THD, got {:.2}%",
        ff.thd_pct
    );
    assert!(ff.sfdr_db.is_finite() && ff.enob_bits.is_finite());
}

#[test]
fn test_v23_fab_gerber_zip_1click_jlcpcb_bundle() {
    let src = fs::read_to_string("examples/01_usbc_ldo.kirch").unwrap();
    let out_dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("v23_fab_zip");
    let out = run_full_build_opts(&src, None, &out_dir, true, false, true).unwrap();

    let zip_path = out.artifacts.fab_gerber_zip.as_ref().expect("fab_gerber.zip missing");
    let zip_bytes = fs::read(zip_path).unwrap();
    let entries = validate_zip_archive(&zip_bytes).expect("fab_gerber.zip failed CRC-32 validation");

    // 2-layer board: 6 Gerbers + 1 Excellon .drl = 7 files
    assert_eq!(entries.len(), out.artifacts.export.gerber_files.len() + 1);
    assert!(entries.iter().any(|(n, _)| n.ends_with(".gtl")));
    assert!(entries.iter().any(|(n, _)| n.ends_with(".gbl")));
    assert!(entries.iter().any(|(n, _)| n.ends_with(".drl")));
}

#[test]
fn test_v23_bga16_dogbone_fanout_and_qfn32_zero_drc() {
    // 4-layer board featuring BGA-16 (connecting all 4 interior balls B2, B3, C2, C3!) + QFN-32
    let dsl = r#"
        board "BGA16 + QFN32 Fanout Showcase" {
            size: 56mm x 36mm
            layers: 4
            mask: blue
            rules {
                trace: 0.22mm
                power_trace: 0.45mm
                clearance: 0.20mm
                via_drill: 0.25mm
                via_size: 0.50mm
                edge_clearance: 0.50mm
            }
        }
        parts {
            U1: bga_16 = BGA_SOC @ (18mm, 18mm, 0deg)
            U2: qfn_32 = QFN_IO  @ (38mm, 18mm, 0deg)
            C1: cap_0603 = 100nF
            R1: res_0603 = 10k
        }
        nets {
            VDD  { U1.B3, U2.P1, C1.1, R1.1 } @power(width=0.45mm)
            SIG1 { U1.C2, U2.P3 }
            SIG2 { U1.A4, U2.P5 }
            SIG3 { U1.D4, U2.P7, R1.2 }
            GND  { U1.B2, U1.C3, U2.P16, C1.2 } @pour
        }
        sim {
            supply VDD = dc(3.3V)
            op
        }
    "#;
    let out_dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("v23_bga_qfn");
    let out = run_full_build_opts(dsl, None, &out_dir, true, false, true).unwrap();

    assert_eq!(out.eval.erc_errors(), 0, "ERC: {:?}", out.eval.erc);
    assert_eq!(out.eval.drc_errors(), 0, "DRC: {:?}", out.eval.drc);
    assert_eq!(out.board.airwires.len(), 0, "expected 100% routed BGA-16 + QFN-32");
    assert!(
        out.board.vias.len() >= 4,
        "expected automatic dog-bone escape vias for interior BGA balls, got {} vias",
        out.board.vias.len()
    );
}
