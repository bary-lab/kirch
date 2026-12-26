//! End-to-end integration tests verifying all 3 showcase hardware projects:
//! schematic -> real SPICE simulation -> auto 2L PCB routing -> 0 ERC / 0 DRC -> valid Gerber/Excellon/KiCad.

use std::fs;
use std::path::PathBuf;

use kirch::export::{validate_excellon_syntax, validate_gerber_syntax, validate_sexpr_balanced};
use kirch::pipeline::run_full_build;

fn run_example_e2e(rel_path: &str, name: &str) {
    let src = fs::read_to_string(rel_path)
        .unwrap_or_else(|e| panic!("failed to read {rel_path}: {e}"));
    let out_dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name);
    let out = run_full_build(&src, &out_dir, true)
        .unwrap_or_else(|e| panic!("e2e build failed for {name}: {e}"));

    // 1. All physical SPICE assertions pass
    for a in &out.sim.assertions {
        assert!(
            a.passed,
            "{name}: SPICE assertion failed: {} (actual={})",
            a.description, a.actual
        );
    }

    // 2. 100% routed, 0 airwires, 0 ERC errors, 0 DRC errors, 0 thermal errors
    assert_eq!(out.board.airwires.len(), 0, "{name}: unrouted airwires remain");
    assert_eq!(out.eval.erc_errors(), 0, "{name}: ERC errors: {:?}", out.eval.erc);
    assert_eq!(out.eval.drc_errors(), 0, "{name}: DRC errors: {:?}", out.eval.drc);
    assert!(
        out.eval
            .thermal
            .iter()
            .all(|d| d.severity != kirch::check::Severity::Error),
        "{name}: thermal overload: {:?}",
        out.eval.thermal
    );

    // 3. 100% Gerber, Excellon, and KiCad S-Expr syntax compliance
    assert!(out.artifacts.export.gerber_files.len() >= 6);
    for gf in &out.artifacts.export.gerber_files {
        let txt = fs::read_to_string(gf).unwrap();
        validate_gerber_syntax(&txt).unwrap_or_else(|e| panic!("{}: {e}", gf.display()));
    }
    let drl = fs::read_to_string(&out.artifacts.export.drill_file).unwrap();
    validate_excellon_syntax(&drl).unwrap();
    let kpcb = fs::read_to_string(&out.artifacts.export.kicad_pcb).unwrap();
    validate_sexpr_balanced(&kpcb).unwrap();
    let ksch = fs::read_to_string(&out.artifacts.export.kicad_sch).unwrap();
    validate_sexpr_balanced(&ksch).unwrap();

    // 4. All rendered visual PNGs exist and are non-trivial
    assert!(fs::metadata(&out.artifacts.schematic_png).unwrap().len() > 5000);
    assert!(fs::metadata(&out.artifacts.pcb_top_png).unwrap().len() > 5000);
    assert!(fs::metadata(&out.artifacts.pcb_bottom_png).unwrap().len() > 4000);
}

#[test]
fn test_e2e_01_usbc_ldo() {
    run_example_e2e("examples/01_usbc_ldo.kirch", "e2e_01_usbc_ldo");
}

#[test]
fn test_e2e_02_sallen_key_lpf() {
    run_example_e2e("examples/02_sallen_key_lpf.kirch", "e2e_02_sallen_key_lpf");
}

#[test]
fn test_e2e_03_rp2040_i2c_devboard() {
    run_example_e2e("examples/03_rp2040_i2c_devboard.kirch", "e2e_03_rp2040_i2c_devboard");
}
