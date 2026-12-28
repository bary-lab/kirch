//! Pure-Rust AC small-signal frequency-domain MNA solver (complex LU factorization + phase unwrapping).

use std::collections::BTreeMap;
use std::f64::consts::PI;

use crate::circuit::Circuit;
use crate::library::PartKind;
use crate::math::{Complex64, solve_linear_complex};
use crate::spice::{
    AcResult, ImpedanceResult, NoiseResult, PdnPoint, PdnResult, PsrrPoint, PsrrResult,
    SParamPoint, SParamResult, SpiceElem, SpiceNetlist, StabilityMetrics, diode_iv, ldo_reg_eval,
    vswitch_eval,
};

const VT: f64 = 0.025_851_99;
const GMIN: f64 = 1e-12;
const K_BOLTZMANN: f64 = 1.380_649e-23;
const Q_ELECTRON: f64 = 1.602_176_634e-19;

#[inline(never)]
fn c_add(a: &mut [Complex64], idx: usize, v: Complex64) {
    if let Some(cell) = a.get_mut(idx) {
        *cell += v;
    }
}

#[inline(never)]
fn node_v(x: &[f64], node: usize) -> f64 {
    if node == 0 { 0.0 } else { x.get(node - 1).copied().unwrap_or(0.0) }
}

#[inline(never)]
fn c_stamp_y(a: &mut [Complex64], dim: usize, n1: usize, n2: usize, y: Complex64) {
    if n1 > 0 { c_add(a, (n1 - 1) * dim + (n1 - 1), y); }
    if n2 > 0 { c_add(a, (n2 - 1) * dim + (n2 - 1), y); }
    if n1 > 0 && n2 > 0 {
        c_add(a, (n1 - 1) * dim + (n2 - 1), -y);
        c_add(a, (n2 - 1) * dim + (n1 - 1), -y);
    }
}

#[inline(never)]
fn c_stamp_vccs(
    a: &mut [Complex64],
    dim: usize,
    out_p: usize,
    out_n: usize,
    ctrl_p: usize,
    ctrl_n: usize,
    gm: Complex64,
) {
    if out_p > 0 {
        if ctrl_p > 0 { c_add(a, (out_p - 1) * dim + (ctrl_p - 1), gm); }
        if ctrl_n > 0 { c_add(a, (out_p - 1) * dim + (ctrl_n - 1), -gm); }
    }
    if out_n > 0 {
        if ctrl_p > 0 { c_add(a, (out_n - 1) * dim + (ctrl_p - 1), -gm); }
        if ctrl_n > 0 { c_add(a, (out_n - 1) * dim + (ctrl_n - 1), gm); }
    }
}

/// Assemble linearized small-signal MNA matrix `Y(j*omega)` and optional AC excitation RHS `b`.
#[inline(never)]
fn assemble_ac_system(
    netlist: &SpiceNetlist,
    x_op: &[f64],
    omega: f64,
    input_source: Option<&str>,
) -> (Vec<Complex64>, Vec<Complex64>, f64) {
    let dim = netlist.dim();
    let mut a = vec![Complex64::ZERO; dim * dim];
    let mut b = vec![Complex64::ZERO; dim];

    for n in 1..=netlist.num_nodes {
        a[(n - 1) * dim + (n - 1)] += Complex64::new(GMIN, 0.0);
    }

    let mut ref_mag = 1.0_f64;

    for elem in &netlist.elements {
        match elem {
            SpiceElem::Resistor { n1, n2, r, .. } => {
                c_stamp_y(&mut a, dim, *n1, *n2, Complex64::new(1.0 / *r, 0.0));
            }
            SpiceElem::Capacitor { n1, n2, c, .. } => {
                c_stamp_y(&mut a, dim, *n1, *n2, Complex64::new(0.0, omega * *c));
            }
            SpiceElem::Inductor { n1, n2, l, branch, .. } => {
                let row = netlist.num_nodes + *branch;
                if *n1 > 0 {
                    a[(*n1 - 1) * dim + row] += Complex64::ONE;
                    a[row * dim + (*n1 - 1)] += Complex64::ONE;
                }
                if *n2 > 0 {
                    a[(*n2 - 1) * dim + row] -= Complex64::ONE;
                    a[row * dim + (*n2 - 1)] -= Complex64::ONE;
                }
                a[row * dim + row] -= Complex64::new(1e-6, omega * *l);
            }
            SpiceElem::MutualInductance { branch1, branch2, m, .. } => {
                let r1 = netlist.num_nodes + *branch1;
                let r2 = netlist.num_nodes + *branch2;
                let jm = Complex64::new(0.0, omega * *m);
                a[r1 * dim + r2] -= jm;
                a[r2 * dim + r1] -= jm;
            }
            SpiceElem::VSource { name, n_pos, n_neg, waveform, branch } => {
                let row = netlist.num_nodes + *branch;
                if *n_pos > 0 {
                    a[(*n_pos - 1) * dim + row] += Complex64::ONE;
                    a[row * dim + (*n_pos - 1)] += Complex64::ONE;
                }
                if *n_neg > 0 {
                    a[(*n_neg - 1) * dim + row] -= Complex64::ONE;
                    a[row * dim + (*n_neg - 1)] -= Complex64::ONE;
                }
                if let Some(inp) = input_source {
                    let (mut mag, phase) = waveform.ac_phasor();
                    if name.eq_ignore_ascii_case(inp) && mag == 0.0 {
                        mag = 1.0;
                    }
                    if name.eq_ignore_ascii_case(inp) && mag > 0.0 {
                        ref_mag = mag;
                    }
                    if mag > 0.0 {
                        let rad = phase.to_radians();
                        b[row] = Complex64::new(mag * rad.cos(), mag * rad.sin());
                    }
                }
            }
            SpiceElem::ISource { name, n_pos, n_neg, waveform } => {
                if let Some(inp) = input_source {
                    let (mut mag, phase) = waveform.ac_phasor();
                    if name.eq_ignore_ascii_case(inp) && mag == 0.0 {
                        mag = 1.0;
                    }
                    if mag > 0.0 {
                        let rad = phase.to_radians();
                        let val = Complex64::new(mag * rad.cos(), mag * rad.sin());
                        if *n_pos > 0 {
                            b[*n_pos - 1] -= val;
                        }
                        if *n_neg > 0 {
                            b[*n_neg - 1] += val;
                        }
                    }
                }
            }
            SpiceElem::Diode { n_a, n_k, is, n_id, vz, .. } => {
                let vd = node_v(x_op, *n_a) - node_v(x_op, *n_k);
                let (_, gd) = diode_iv(vd, *is, *n_id, *vz);
                c_stamp_y(&mut a, dim, *n_a, *n_k, Complex64::new(gd, 0.0));
            }
            SpiceElem::Bjt { is_npn, n_c, n_b, n_e, is, bf, br, .. } => {
                let sign = if *is_npn { 1.0 } else { -1.0 };
                let vbe = sign * (node_v(x_op, *n_b) - node_v(x_op, *n_e));
                let vbc = sign * (node_v(x_op, *n_b) - node_v(x_op, *n_c));
                let gf = (*is / VT) * (vbe / VT).clamp(-80.0, 40.0).exp() + GMIN;
                let gr = (*is / VT) * (vbc / VT).clamp(-80.0, 40.0).exp() + GMIN;
                c_stamp_vccs(&mut a, dim, *n_c, *n_e, *n_b, *n_e, Complex64::new(gf, 0.0));
                c_stamp_vccs(&mut a, dim, *n_c, *n_e, *n_b, *n_c, Complex64::new(-gr * (1.0 + 1.0 / *br), 0.0));
                c_stamp_vccs(&mut a, dim, *n_b, *n_e, *n_b, *n_e, Complex64::new(gf / *bf, 0.0));
                c_stamp_vccs(&mut a, dim, *n_b, *n_e, *n_b, *n_c, Complex64::new(gr / *br, 0.0));
            }
            SpiceElem::Mosfet { is_nmos, n_d, n_g, n_s, vth, kp, lambda, .. } => {
                let sign = if *is_nmos { 1.0 } else { -1.0 };
                let vds_raw = sign * (node_v(x_op, *n_d) - node_v(x_op, *n_s));
                let (nd, ns) = if vds_raw >= 0.0 { (*n_d, *n_s) } else { (*n_s, *n_d) };
                let vgs = sign * (node_v(x_op, *n_g) - node_v(x_op, ns));
                let vds = sign * (node_v(x_op, nd) - node_v(x_op, ns));
                let vov = vgs - vth.abs();
                let (gm, gds) = if vov <= 0.0 {
                    (0.0, GMIN)
                } else if vds < vov {
                    let mod_l = 1.0 + *lambda * vds;
                    let gm = *kp * vds * mod_l;
                    let gds = *kp * ((vov - vds) * mod_l + *lambda * (vov * vds - 0.5 * vds * vds)) + GMIN;
                    (gm, gds)
                } else {
                    let mod_l = 1.0 + *lambda * vds;
                    let gm = *kp * vov * mod_l;
                    let gds = 0.5 * *kp * vov * vov * *lambda + GMIN;
                    (gm, gds)
                };
                c_stamp_vccs(&mut a, dim, nd, ns, *n_g, ns, Complex64::new(gm, 0.0));
                c_stamp_y(&mut a, dim, nd, ns, Complex64::new(gds, 0.0));
            }
            SpiceElem::OpAmp { n_inp, n_inm, n_out, n_vcc, n_vee, n_int, aol, gbw, r_out, .. } => {
                c_stamp_y(&mut a, dim, *n_inp, *n_inm, Complex64::new(1e-7, 0.0));
                let gm0 = 1e-3;
                let g_int = gm0 / *aol;
                let c_int = gm0 / (2.0 * PI * gbw.max(1e3));
                c_stamp_vccs(&mut a, dim, 0, *n_int, *n_inp, *n_inm, Complex64::new(gm0, 0.0));
                c_stamp_y(&mut a, dim, *n_int, 0, Complex64::new(g_int, omega * c_int));

                let (v_hi, v_lo) = match (*n_vcc, *n_vee) {
                    (Some(vc), Some(ve)) => {
                        let hi = node_v(x_op, vc) - 0.1;
                        let lo = node_v(x_op, ve) + 0.1;
                        if hi > lo + 0.5 { (hi, lo) } else { (15.0, -15.0) }
                    }
                    (Some(vc), None) => {
                        let hi = node_v(x_op, vc) - 0.1;
                        if hi > 0.5 { (hi, 0.05) } else { (15.0, -15.0) }
                    }
                    _ => (15.0, -15.0),
                };
                let v_mid = 0.5 * (v_hi + v_lo);
                let v_span = (0.5 * (v_hi - v_lo)).max(0.5);
                let v_int = node_v(x_op, *n_int);
                let th = ((v_int - v_mid) / v_span).clamp(-20.0, 20.0).tanh();
                let dv_dvint = 1.0 - th * th;

                let g_out = 1.0 / r_out.max(1.0);
                c_stamp_y(&mut a, dim, *n_out, 0, Complex64::new(g_out, 0.0));
                c_stamp_vccs(&mut a, dim, *n_out, 0, *n_int, 0, Complex64::new(-g_out * dv_dvint, 0.0));
            }
            SpiceElem::Ldo { n_in, n_out, n_gnd, n_en, v_ref, v_drop, iq, r_out, .. } => {
                let v_in = node_v(x_op, *n_in) - node_v(x_op, *n_gnd);
                let v_en = n_en.map(|ne| node_v(x_op, ne) - node_v(x_op, *n_gnd));
                let (_, dvreg_dvin, dvreg_dven) = ldo_reg_eval(v_in, v_en, *v_ref, *v_drop);
                let g_out = 1.0 / r_out.max(0.01);
                c_stamp_y(&mut a, dim, *n_out, *n_gnd, Complex64::new(g_out, 0.0));
                c_stamp_vccs(&mut a, dim, *n_out, *n_gnd, *n_in, *n_gnd, Complex64::new(-g_out * dvreg_dvin, 0.0));
                if let Some(ne) = *n_en {
                    c_stamp_vccs(&mut a, dim, *n_out, *n_gnd, ne, *n_gnd, Complex64::new(-g_out * dvreg_dven, 0.0));
                }
                let uq = (v_in / 0.5).clamp(-20.0, 20.0);
                let thq = uq.tanh();
                let diq_dvin = *iq * (1.0 - thq * thq) / 0.5;
                c_stamp_vccs(&mut a, dim, *n_in, *n_gnd, *n_in, *n_gnd, Complex64::new(g_out * dvreg_dvin + diq_dvin, 0.0));
                c_stamp_vccs(&mut a, dim, *n_in, *n_gnd, *n_out, *n_gnd, Complex64::new(-g_out, 0.0));
            }
            SpiceElem::Timer555 { n_gnd, n_out, n_cv, n_vcc, .. } => {
                c_stamp_y(&mut a, dim, *n_vcc, *n_cv, Complex64::new(1.0 / 5000.0, 0.0));
                c_stamp_y(&mut a, dim, *n_cv, *n_gnd, Complex64::new(1.0 / 10_000.0, 0.0));
                c_stamp_y(&mut a, dim, *n_out, *n_gnd, Complex64::new(1.0 / 1000.0, 0.0));
            }
            SpiceElem::VSwitch { n1, n2, n_cp, n_cn, r_on, r_off, v_th, v_hyst, .. } => {
                let v_s = node_v(x_op, *n1) - node_v(x_op, *n2);
                let v_c = node_v(x_op, *n_cp) - node_v(x_op, *n_cn);
                let (g, dg_dvc) = vswitch_eval(v_c, *r_on, *r_off, *v_th, *v_hyst);
                c_stamp_y(&mut a, dim, *n1, *n2, Complex64::new(g, 0.0));
                c_stamp_vccs(&mut a, dim, *n1, *n2, *n_cp, *n_cn, Complex64::new(dg_dvc * v_s, 0.0));
            }
            SpiceElem::TLine { n1p, n1n, n2p, n2n, z0, td, loss_db, .. } => {
                // Exact hyperbolic 2-port admittance matrix with skin-effect loss `alpha(f) = (loss_db / 8.685889638) * sqrt(f / 1GHz)`
                let freq_hz = omega / (2.0 * std::f64::consts::PI);
                let alpha = if *loss_db > 0.0 {
                    ((*loss_db / 8.685_889_638) * (freq_hz.max(1.0) / 1e9).sqrt()).max(1e-6)
                } else {
                    1e-6_f64
                };
                let theta = omega * *td;
                let (sa, ca) = (alpha.sinh(), alpha.cosh());
                let (st, ct) = (theta.sin(), theta.cos());
                let sinh_g = Complex64::new(sa * ct, ca * st);
                let cosh_g = Complex64::new(ca * ct, sa * st);
                let denom = Complex64::new(*z0, 0.0) * sinh_g;
                let y11 = cosh_g / denom;
                let y12 = Complex64::new(-1.0, 0.0) / denom;
                c_stamp_y(&mut a, dim, *n1p, *n1n, y11);
                c_stamp_y(&mut a, dim, *n2p, *n2n, y11);
                c_stamp_vccs(&mut a, dim, *n1p, *n1n, *n2p, *n2n, y12);
                c_stamp_vccs(&mut a, dim, *n2p, *n2n, *n1p, *n1n, y12);
            }
            SpiceElem::Vcvs { n_op, n_on, n_cp, n_cn, gain, branch, .. } => {
                let row = netlist.num_nodes + *branch;
                if *n_op > 0 {
                    a[(*n_op - 1) * dim + row] += Complex64::ONE;
                    a[row * dim + (*n_op - 1)] += Complex64::ONE;
                }
                if *n_on > 0 {
                    a[(*n_on - 1) * dim + row] -= Complex64::ONE;
                    a[row * dim + (*n_on - 1)] -= Complex64::ONE;
                }
                if *n_cp > 0 {
                    a[row * dim + (*n_cp - 1)] -= Complex64::new(*gain, 0.0);
                }
                if *n_cn > 0 {
                    a[row * dim + (*n_cn - 1)] += Complex64::new(*gain, 0.0);
                }
            }
            SpiceElem::Vccs { n_op, n_on, n_cp, n_cn, gm, .. } => {
                c_stamp_vccs(&mut a, dim, *n_op, *n_on, *n_cp, *n_cn, Complex64::new(*gm, 0.0));
            }
            SpiceElem::Cccs { n_op, n_on, ctrl_branch, gain, .. } => {
                let c_col = netlist.num_nodes + *ctrl_branch;
                let g = Complex64::new(*gain, 0.0);
                if *n_op > 0 { a[(*n_op - 1) * dim + c_col] += g; }
                if *n_on > 0 { a[(*n_on - 1) * dim + c_col] -= g; }
            }
            SpiceElem::Ccvs { n_op, n_on, ctrl_branch, rm, branch, .. } => {
                let row = netlist.num_nodes + *branch;
                let c_col = netlist.num_nodes + *ctrl_branch;
                if *n_op > 0 {
                    a[(*n_op - 1) * dim + row] += Complex64::ONE;
                    a[row * dim + (*n_op - 1)] += Complex64::ONE;
                }
                if *n_on > 0 {
                    a[(*n_on - 1) * dim + row] -= Complex64::ONE;
                    a[row * dim + (*n_on - 1)] -= Complex64::ONE;
                }
                a[row * dim + c_col] -= Complex64::new(*rm, 0.0);
            }
        }
    }

    (a, b, ref_mag)
}

/// Compute Bode loop-stability margins (UGF, Phase Margin, -180° crossover, Gain Margin, Resonant Peaking)
/// using log-frequency linear interpolation for high crossover accuracy.
pub fn compute_bode_stability(
    freqs_hz: &[f64],
    mag_db: &[f64],
    phase_deg: &[f64],
    passband_db: f64,
) -> StabilityMetrics {
    let n = freqs_hz.len().min(mag_db.len()).min(phase_deg.len());
    if n < 2 {
        return StabilityMetrics::default();
    }

    let max_mag_db = mag_db[..n]
        .iter()
        .copied()
        .fold(f64::NEG_INFINITY, f64::max);
    let resonant_peaking_db = if max_mag_db.is_finite() {
        (max_mag_db - passband_db).max(0.0)
    } else {
        0.0
    };

    // Align DC/low-frequency phase offset (handles inverting stages starting at ±180° cleanly)
    let phase_base = (phase_deg[0] / 180.0).round() * 180.0;

    let mut unity_gain_hz = None;
    let mut phase_margin_deg = None;
    let mut phase_180_hz = None;
    let mut gain_margin_db = None;

    // Unity-gain crossover (0 dB downward crossing when curve actually rises above 0.25 dB)
    if max_mag_db > 0.25 {
        for i in 1..n {
            let m0 = mag_db[i - 1];
            let m1 = mag_db[i];
            if m0 >= 0.0 && m1 <= 0.0 && (m0 - m1).abs() > 1e-12 {
                let t = ((0.0 - m0) / (m1 - m0)).clamp(0.0, 1.0);
                let lf = freqs_hz[i - 1].log10() + t * (freqs_hz[i].log10() - freqs_hz[i - 1].log10());
                let ph0 = phase_deg[i - 1] - phase_base;
                let ph1 = phase_deg[i] - phase_base;
                let ph_ugf = ph0 + t * (ph1 - ph0);
                unity_gain_hz = Some(10.0_f64.powf(lf));
                phase_margin_deg = Some(180.0 + ph_ugf);
                break;
            }
        }
    }

    // -180° phase crossover (relative to DC phase reference)
    for i in 1..n {
        let p0 = phase_deg[i - 1] - phase_base;
        let p1 = phase_deg[i] - phase_base;
        if p0 >= -180.0 && p1 <= -180.0 && (p0 - p1).abs() > 1e-12 {
            let t = ((-180.0 - p0) / (p1 - p0)).clamp(0.0, 1.0);
            let lf = freqs_hz[i - 1].log10() + t * (freqs_hz[i].log10() - freqs_hz[i - 1].log10());
            let m_180 = mag_db[i - 1] + t * (mag_db[i] - mag_db[i - 1]);
            phase_180_hz = Some(10.0_f64.powf(lf));
            gain_margin_db = Some(-m_180);
            break;
        }
    }

    StabilityMetrics {
        unity_gain_hz,
        phase_margin_deg,
        phase_180_hz,
        gain_margin_db,
        resonant_peaking_db,
    }
}

/// Compute exact group delay `tau_g(w) = -d(phi)/dw` (seconds) from unwrapped phase (degrees)
/// on logarithmic/non-uniform frequency grids using 2nd-order 3-point Lagrange differentiation.
#[inline(never)]
pub fn compute_group_delay(freqs_hz: &[f64], phase_deg: &[f64]) -> (Vec<f64>, f64, f64) {
    let n = freqs_hz.len().min(phase_deg.len());
    if n < 2 {
        return (vec![0.0; n], 0.0, 0.0);
    }
    let w: Vec<f64> = freqs_hz[..n].iter().map(|&f| 2.0 * PI * f).collect();
    let phi: Vec<f64> = phase_deg[..n].iter().map(|&p| p.to_radians()).collect();
    let mut gd = vec![0.0_f64; n];
    if n == 2 {
        let d = -(phi[1] - phi[0]) / (w[1] - w[0]).max(1e-18);
        gd[0] = d;
        gd[1] = d;
    } else {
        // Interior: 2nd-order non-uniform Lagrange derivative
        for k in 1..(n - 1) {
            let h1 = (w[k] - w[k - 1]).max(1e-18);
            let h2 = (w[k + 1] - w[k]).max(1e-18);
            let h12 = h1 + h2;
            let dphi_dw = -(h2 / (h1 * h12)) * phi[k - 1]
                + ((h2 - h1) / (h1 * h2)) * phi[k]
                + (h1 / (h2 * h12)) * phi[k + 1];
            gd[k] = -dphi_dw;
        }
        // Left endpoint (forward 3-point)
        let h1 = (w[1] - w[0]).max(1e-18);
        let h2 = (w[2] - w[1]).max(1e-18);
        let h12 = h1 + h2;
        gd[0] = -(-((2.0 * h1 + h2) / (h1 * h12)) * phi[0]
            + (h12 / (h1 * h2)) * phi[1]
            - (h1 / (h2 * h12)) * phi[2]);
        // Right endpoint (backward 3-point)
        let h1 = (w[n - 2] - w[n - 3]).max(1e-18);
        let h2 = (w[n - 1] - w[n - 2]).max(1e-18);
        let h12 = h1 + h2;
        gd[n - 1] = -((h2 / (h1 * h12)) * phi[n - 3]
            - (h12 / (h1 * h2)) * phi[n - 2]
            + ((h1 + 2.0 * h2) / (h2 * h12)) * phi[n - 1]);
    }
    let low = gd[0];
    let max_gd = gd.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    (gd, low, if max_gd.is_finite() { max_gd } else { 0.0 })
}

/// Run logarithmic AC frequency sweep linearized around the DC operating point `x_op`.
#[inline(never)]
pub(crate) fn run_ac_analysis(
    netlist: &SpiceNetlist,
    x_op: &[f64],
    f_start: f64,
    f_stop: f64,
    points: usize,
    input_source: &str,
    output_net: &str,
) -> Result<AcResult, String> {
    let dim = netlist.dim();
    let Some(out_node) = netlist.node_id(output_net) else {
        return Err(format!("AC output net '{output_net}' not found"));
    };
    if out_node == 0 {
        return Err("AC output net cannot be GND".to_string());
    }
    if f_start <= 0.0 || f_stop <= f_start {
        return Err(format!("invalid AC frequency range {f_start}..{f_stop} Hz"));
    }

    let pts = points.max(10);
    let log_start = f_start.log10();
    let log_stop = f_stop.log10();

    let mut freqs_hz = Vec::with_capacity(pts);
    let mut mag_db = Vec::with_capacity(pts);
    let mut phase_deg = Vec::with_capacity(pts);
    let mut prev_phase: Option<f64> = None;

    for k in 0..pts {
        let frac = (k as f64) / ((pts - 1) as f64);
        let freq = 10.0_f64.powf(log_start + frac * (log_stop - log_start));
        let omega = 2.0 * PI * freq;

        let (a, b, ref_mag) = assemble_ac_system(netlist, x_op, omega, Some(input_source));
        let x_ac = solve_linear_complex(dim, &a, &b)?;
        let h = x_ac[out_node - 1] / Complex64::new(ref_mag, 0.0);
        let db = h.db();
        let mut ph = h.arg_deg();
        if let Some(prev) = prev_phase {
            while ph - prev > 180.0 {
                ph -= 360.0;
            }
            while ph - prev < -180.0 {
                ph += 360.0;
            }
        }
        prev_phase = Some(ph);

        freqs_hz.push(freq);
        mag_db.push(db);
        phase_deg.push(ph);
    }

    // Passband gain = maximum gain in lower passband (or overall peak)
    let passband_db = mag_db
        .first()
        .copied()
        .unwrap_or(0.0);
    let target_db = passband_db - 3.0103;

    // Interpolate -3 dB cutoff frequency in log-frequency space
    let mut cutoff_3db_hz = None;
    let mut phase_at_cutoff_deg = None;
    for i in 1..freqs_hz.len() {
        let m0 = mag_db[i - 1];
        let m1 = mag_db[i];
        if (m0 >= target_db && m1 <= target_db) || (m0 <= target_db && m1 >= target_db) {
            let denom = (m1 - m0).abs();
            let t = if denom > 1e-12 {
                ((target_db - m0) / (m1 - m0)).clamp(0.0, 1.0)
            } else {
                0.5
            };
            let lf = freqs_hz[i - 1].log10() + t * (freqs_hz[i].log10() - freqs_hz[i - 1].log10());
            cutoff_3db_hz = Some(10.0_f64.powf(lf));
            phase_at_cutoff_deg = Some(phase_deg[i - 1] + t * (phase_deg[i] - phase_deg[i - 1]));
            break;
        }
    }

    let (group_delay_s, group_delay_low_s, group_delay_max_s) =
        compute_group_delay(&freqs_hz, &phase_deg);
    let group_delay_at_cutoff_s = cutoff_3db_hz.and_then(|fc| {
        for i in 1..freqs_hz.len() {
            if freqs_hz[i - 1] <= fc && freqs_hz[i] >= fc {
                let lf0 = freqs_hz[i - 1].log10();
                let lf1 = freqs_hz[i].log10();
                let t = ((fc.log10() - lf0) / (lf1 - lf0).max(1e-12)).clamp(0.0, 1.0);
                return Some(group_delay_s[i - 1] + t * (group_delay_s[i] - group_delay_s[i - 1]));
            }
        }
        None
    });

    let stability = compute_bode_stability(&freqs_hz, &mag_db, &phase_deg, passband_db);

    // Resonant peak frequency f0 (3-point parabolic refinement in log-frequency), -3 dB BW & Q-factor
    let mut pk_idx = 0usize;
    let mut pk_val = f64::NEG_INFINITY;
    for (i, &m) in mag_db.iter().enumerate() {
        if m > pk_val {
            pk_val = m;
            pk_idx = i;
        }
    }
    let (peak_freq_hz, peak_db) = if pk_idx > 0 && pk_idx + 1 < freqs_hz.len() {
        let (y0, y1, y2) = (mag_db[pk_idx - 1], mag_db[pk_idx], mag_db[pk_idx + 1]);
        let denom = y0 - 2.0 * y1 + y2;
        let delta = if denom.abs() > 1e-12 {
            (0.5 * (y0 - y2) / denom).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let step_lf = freqs_hz[pk_idx].log10() - freqs_hz[pk_idx - 1].log10();
        let f0 = 10.0_f64.powf(freqs_hz[pk_idx].log10() + delta * step_lf);
        let p_db = (y1 - 0.25 * (y0 - y2) * delta).max(y1);
        (f0, p_db)
    } else {
        (freqs_hz.get(pk_idx).copied().unwrap_or(f_start), pk_val)
    };
    let peaking_db = (peak_db - passband_db).max(0.0);

    let th_3db = peak_db - 3.0103;
    let mut f_lo: Option<f64> = None;
    for i in (1..=pk_idx).rev() {
        let (m0, m1) = (mag_db[i - 1], mag_db[i]);
        if m0 <= th_3db && m1 >= th_3db {
            let t = if (m1 - m0).abs() > 1e-12 { ((th_3db - m0) / (m1 - m0)).clamp(0.0, 1.0) } else { 0.5 };
            let lf = freqs_hz[i - 1].log10() + t * (freqs_hz[i].log10() - freqs_hz[i - 1].log10());
            f_lo = Some(10.0_f64.powf(lf));
            break;
        }
    }
    let mut f_hi: Option<f64> = None;
    for i in (pk_idx + 1)..freqs_hz.len() {
        let (m0, m1) = (mag_db[i - 1], mag_db[i]);
        if m0 >= th_3db && m1 <= th_3db {
            let t = if (m0 - m1).abs() > 1e-12 { ((th_3db - m0) / (m1 - m0)).clamp(0.0, 1.0) } else { 0.5 };
            let lf = freqs_hz[i - 1].log10() + t * (freqs_hz[i].log10() - freqs_hz[i - 1].log10());
            f_hi = Some(10.0_f64.powf(lf));
            break;
        }
    }
    let (bw_3db_hz, q_factor) = match (f_lo, f_hi) {
        (Some(fl), Some(fh)) if fh > fl => {
            let bw = fh - fl;
            (Some(bw), Some(peak_freq_hz / bw))
        }
        _ => (None, None),
    };

    Ok(AcResult {
        input_source: input_source.to_string(),
        output_net: output_net.to_string(),
        freqs_hz,
        mag_db,
        phase_deg,
        passband_db,
        cutoff_3db_hz,
        phase_at_cutoff_deg,
        stability,
        group_delay_s,
        group_delay_low_s,
        group_delay_max_s,
        group_delay_at_cutoff_s,
        peak_freq_hz,
        peak_db,
        peaking_db,
        bw_3db_hz,
        q_factor,
        max_peak_db: None,
    })
}

/// SPICE small-signal `.noise` spectral density analysis via adjoint MNA (`Y(jω)^T z = e_out`).
/// Propagates Johnson-Nyquist resistor thermal noise (`4kTR`), diode/BJT shot noise (`2qI`),
/// MOSFET channel thermal noise (`8/3 kT gm`), and OpAmp input-referred voltage/current + 1/f noise.
#[inline(never)]
pub(crate) fn run_noise_analysis(
    netlist: &SpiceNetlist,
    x_op: &[f64],
    f_start: f64,
    f_stop: f64,
    points: usize,
    output_net: &str,
    ref_signal_vrms: f64,
) -> Result<NoiseResult, String> {
    let dim = netlist.dim();
    let Some(out_node) = netlist.node_id(output_net) else {
        return Err(format!("Noise output net '{output_net}' not found"));
    };
    if out_node == 0 {
        return Err("Noise output net cannot be GND".to_string());
    }
    if f_start <= 0.0 || f_stop <= f_start {
        return Err(format!("invalid noise frequency range {f_start}..{f_stop} Hz"));
    }

    let pts = points.clamp(16, 2000);
    let log_start = f_start.log10();
    let log_stop = f_stop.log10();
    let t_k = (netlist.temp_c + 273.15).max(50.0);
    let four_kt = 4.0 * K_BOLTZMANN * t_k;

    let mut freqs_hz = Vec::with_capacity(pts);
    let mut psd_v2_hz = Vec::with_capacity(pts);
    let mut spot_nv_rt_hz = Vec::with_capacity(pts);
    let mut contrib_var: BTreeMap<String, f64> = BTreeMap::new();
    let mut prev_contrib: BTreeMap<String, f64> = BTreeMap::new();

    let z_diff_sq = |z: &[Complex64], n1: usize, n2: usize| -> f64 {
        let z1 = if n1 == 0 { Complex64::ZERO } else { z[n1 - 1] };
        let z2 = if n2 == 0 { Complex64::ZERO } else { z[n2 - 1] };
        (z1 - z2).norm_sq()
    };

    for k in 0..pts {
        let frac = (k as f64) / ((pts - 1) as f64);
        let freq = 10.0_f64.powf(log_start + frac * (log_stop - log_start));
        let omega = 2.0 * PI * freq;

        let (a, _, _) = assemble_ac_system(netlist, x_op, omega, None);
        // Transpose A -> A^T for adjoint transimpedance vector z
        let mut a_t = vec![Complex64::ZERO; dim * dim];
        for r in 0..dim {
            for c in 0..dim {
                a_t[c * dim + r] = a[r * dim + c];
            }
        }
        let mut e_out = vec![Complex64::ZERO; dim];
        e_out[out_node - 1] = Complex64::ONE;
        let z = solve_linear_complex(dim, &a_t, &e_out)?;

        let mut total_s_v = 0.0_f64;
        let mut step_contrib: BTreeMap<String, f64> = BTreeMap::new();

        for elem in &netlist.elements {
            let (name, sv_contrib) = match elem {
                SpiceElem::Resistor { name, n1, n2, r, .. } => {
                    let s_i = four_kt / (*r).max(1e-6);
                    (name.as_str(), s_i * z_diff_sq(&z, *n1, *n2))
                }
                SpiceElem::Diode { name, n_a, n_k, is, n_id, vz, .. } => {
                    let vd = node_v(x_op, *n_a) - node_v(x_op, *n_k);
                    let (id, _) = diode_iv(vd, *is, *n_id, *vz);
                    let s_i = 2.0 * Q_ELECTRON * id.abs();
                    (name.as_str(), s_i * z_diff_sq(&z, *n_a, *n_k))
                }
                SpiceElem::Bjt { name, is_npn, n_c, n_b, n_e, is, bf, br, .. } => {
                    let sign = if *is_npn { 1.0 } else { -1.0 };
                    let vbe = sign * (node_v(x_op, *n_b) - node_v(x_op, *n_e));
                    let vbc = sign * (node_v(x_op, *n_b) - node_v(x_op, *n_c));
                    let ifwd = *is * ((vbe / VT).clamp(-80.0, 40.0).exp() - 1.0);
                    let irev = *is * ((vbc / VT).clamp(-80.0, 40.0).exp() - 1.0);
                    let ic = (ifwd - irev * (1.0 + 1.0 / *br)).abs();
                    let ib = (ifwd / *bf + irev / *br).abs();
                    let s_ic = 2.0 * Q_ELECTRON * ic * z_diff_sq(&z, *n_c, *n_e);
                    let s_ib = 2.0 * Q_ELECTRON * ib * z_diff_sq(&z, *n_b, *n_e);
                    (name.as_str(), s_ic + s_ib)
                }
                SpiceElem::Mosfet { name, is_nmos, n_d, n_g, n_s, vth, kp, lambda, .. } => {
                    let sign = if *is_nmos { 1.0 } else { -1.0 };
                    let vds_raw = sign * (node_v(x_op, *n_d) - node_v(x_op, *n_s));
                    let (nd, ns) = if vds_raw >= 0.0 { (*n_d, *n_s) } else { (*n_s, *n_d) };
                    let vgs = sign * (node_v(x_op, *n_g) - node_v(x_op, ns));
                    let vds = sign * (node_v(x_op, nd) - node_v(x_op, ns));
                    let vov = vgs - vth.abs();
                    let gm = if vov <= 0.0 {
                        0.0
                    } else if vds < vov {
                        *kp * vds * (1.0 + *lambda * vds)
                    } else {
                        *kp * vov * (1.0 + *lambda * vds)
                    };
                    let s_id = (2.0 / 3.0) * four_kt * gm;
                    (name.as_str(), s_id * z_diff_sq(&z, nd, ns))
                }
                SpiceElem::OpAmp { name, n_inp, n_inm, n_out, n_int, r_out, en_v_rt_hz, in_a_rt_hz, fc_noise_hz, .. } => {
                    let gm0 = 1e-3;
                    let flicker = if *fc_noise_hz > 0.0 { 1.0 + *fc_noise_hz / freq } else { 1.0 };
                    // Input-referred voltage noise -> equivalent current gm0 * en into internal gain node
                    let s_en = (gm0 * *en_v_rt_hz).powi(2) * flicker * z_diff_sq(&z, 0, *n_int);
                    // Input-referred current noise on INP and INM
                    let s_in = (*in_a_rt_hz).powi(2) * flicker
                        * (z_diff_sq(&z, *n_inp, 0) + z_diff_sq(&z, *n_inm, 0));
                    // Output resistance thermal noise
                    let s_ro = (four_kt / r_out.max(1.0)) * z_diff_sq(&z, *n_out, 0);
                    (name.as_str(), s_en + s_in + s_ro)
                }
                _ => continue,
            };

            if sv_contrib > 0.0 {
                total_s_v += sv_contrib;
                *step_contrib.entry(name.to_string()).or_insert(0.0) += sv_contrib;
            }
        }

        if k > 0 {
            let df = freq - freqs_hz[k - 1];
            for (name, &sv) in &step_contrib {
                let prev_sv = prev_contrib.get(name).copied().unwrap_or(sv);
                *contrib_var.entry(name.clone()).or_insert(0.0) += 0.5 * (prev_sv + sv) * df;
            }
        }
        prev_contrib = step_contrib;

        freqs_hz.push(freq);
        psd_v2_hz.push(total_s_v);
        spot_nv_rt_hz.push(total_s_v.max(0.0).sqrt() * 1e9);
    }

    // Trapezoidal integration of output voltage PSD over linear frequency
    let mut total_var = 0.0_f64;
    for i in 1..freqs_hz.len() {
        let df = freqs_hz[i] - freqs_hz[i - 1];
        total_var += 0.5 * (psd_v2_hz[i - 1] + psd_v2_hz[i]) * df;
    }
    let total_rms_v = total_var.max(0.0).sqrt();
    let total_rms_uv = total_rms_v * 1e6;
    let ref_v = ref_signal_vrms.max(1e-9);
    let snr_db = 20.0 * (ref_v / total_rms_v.max(1e-18)).log10();
    let peak_spot_nv_rt_hz = spot_nv_rt_hz.iter().copied().fold(0.0_f64, f64::max);

    let mut top_contributors: Vec<(String, f64)> = if total_var > 1e-30 {
        contrib_var
            .into_iter()
            .map(|(k, v)| (k, (v / total_var) * 100.0))
            .collect()
    } else {
        Vec::new()
    };
    crate::math::compact_sort_by(&mut top_contributors, |a, b| {
        b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal)
    });
    top_contributors.truncate(6);

    Ok(NoiseResult {
        output_net: output_net.to_string(),
        freqs_hz,
        spot_nv_rt_hz,
        total_rms_v,
        total_rms_uv,
        snr_db,
        ref_signal_vrms: ref_v,
        peak_spot_nv_rt_hz,
        top_contributors,
    })
}

/// Run 2-port small-signal S-parameter extraction (`S11, S21, S12, S22`) using Norton port terminations `G0 = 1/Z0`.
#[allow(clippy::too_many_arguments)]
#[inline(never)]
pub(crate) fn run_sparam_analysis(
    netlist: &SpiceNetlist,
    x_op: &[f64],
    f_start: f64,
    f_stop: f64,
    points: usize,
    z0_ohm: f64,
    port1_net: &str,
    port2_net: &str,
) -> Result<SParamResult, String> {
    let dim = netlist.dim();
    let Some(p1) = netlist.node_id(port1_net) else {
        return Err(format!("S-parameter port1 net '{port1_net}' not found"));
    };
    let Some(p2) = netlist.node_id(port2_net) else {
        return Err(format!("S-parameter port2 net '{port2_net}' not found"));
    };
    if p1 == 0 || p2 == 0 {
        return Err("S-parameter port nets cannot be GND".to_string());
    }
    if f_start <= 0.0 || f_stop <= f_start {
        return Err(format!("invalid S-parameter frequency range {f_start}..{f_stop} Hz"));
    }

    let z0 = z0_ohm.max(1.0);
    let g0 = Complex64::new(1.0 / z0, 0.0);
    let two_g0 = Complex64::new(2.0 / z0, 0.0);
    let pts = points.clamp(5, 2000);
    let log_start = f_start.log10();
    let log_stop = f_stop.log10();

    let mut out_pts: Vec<SParamPoint> = Vec::with_capacity(pts);
    let mut min_rl = f64::INFINITY;
    let mut max_rl = f64::NEG_INFINITY;
    let mut min_il = f64::INFINITY;
    let mut max_vswr = 1.0_f64;
    let mut min_k = f64::INFINITY;
    let mut max_delta = 0.0_f64;
    let mut uncond_stable = true;

    for k in 0..pts {
        let frac = (k as f64) / ((pts - 1) as f64);
        let freq = 10.0_f64.powf(log_start + frac * (log_stop - log_start));
        let omega = 2.0 * PI * freq;

        let (mut a, _, _) = assemble_ac_system(netlist, x_op, omega, None);
        // Add reference port termination admittances G0 = 1/Z0 at Port 1 and Port 2 to GND
        a[(p1 - 1) * dim + (p1 - 1)] += g0;
        a[(p2 - 1) * dim + (p2 - 1)] += g0;

        // Excitation 1: incident wave a1 = 1 (Norton I1 = 2/Z0 at port 1, a2 = 0)
        let mut b1 = vec![Complex64::ZERO; dim];
        b1[p1 - 1] = two_g0;
        let x1 = solve_linear_complex(dim, &a, &b1)?;
        let s11 = x1[p1 - 1] - Complex64::ONE;
        let s21 = x1[p2 - 1];

        // Excitation 2: incident wave a2 = 1 (Norton I2 = 2/Z0 at port 2, a1 = 0)
        let mut b2 = vec![Complex64::ZERO; dim];
        b2[p2 - 1] = two_g0;
        let x2 = solve_linear_complex(dim, &a, &b2)?;
        let s12 = x2[p1 - 1];
        let s22 = x2[p2 - 1] - Complex64::ONE;

        let m11_sq = s11.norm_sq();
        let m22_sq = s22.norm_sq();
        let m11 = m11_sq.sqrt();
        let m21 = s21.norm_sq().sqrt();
        let rl_db = -20.0 * m11.max(1e-12).log10();
        let il_db = -20.0 * m21.max(1e-12).log10();
        let vswr = (1.0 + m11) / (1.0 - m11).max(1e-9);

        // Rollett stability factor K & determinant |Δ| = |S11*S22 - S12*S21|
        let delta = s11 * s22 - s12 * s21;
        let delta_mag = delta.abs();
        let denom = 2.0 * (s12 * s21).abs();
        let rollett_k = if denom > 1e-15 {
            (1.0 - m11_sq - m22_sq + delta_mag * delta_mag) / denom
        } else if m11_sq <= 1.0 + 1e-6 && m22_sq <= 1.0 + 1e-6 {
            1e6
        } else {
            0.0
        };
        if rollett_k < 1.0 - 1e-6 || delta_mag > 1.0 + 1e-6 || m11_sq > 1.0 + 1e-6 || m22_sq > 1.0 + 1e-6 {
            uncond_stable = false;
        }
        min_k = min_k.min(rollett_k);
        max_delta = max_delta.max(delta_mag);

        min_rl = min_rl.min(rl_db);
        max_rl = max_rl.max(rl_db);
        min_il = min_il.min(il_db);
        max_vswr = max_vswr.max(vswr);

        out_pts.push(SParamPoint {
            freq_hz: freq,
            s11: (s11.re, s11.im),
            s21: (s21.re, s21.im),
            s12: (s12.re, s12.im),
            s22: (s22.re, s22.im),
            return_loss_db: rl_db,
            insertion_loss_db: il_db,
            vswr,
            rollett_k,
            delta_mag,
        });
    }

    // Interpolate -3 dB insertion-loss cutoff relative to low-frequency S21
    let mut cutoff_3db_hz = None;
    if let Some(first) = out_pts.first() {
        let target_il = first.insertion_loss_db + 3.0103;
        for w in out_pts.windows(2) {
            let il0 = w[0].insertion_loss_db;
            let il1 = w[1].insertion_loss_db;
            if (il0 <= target_il && il1 >= target_il) || (il0 >= target_il && il1 <= target_il) {
                let d = (il1 - il0).abs();
                let t = if d > 1e-12 {
                    ((target_il - il0) / (il1 - il0)).clamp(0.0, 1.0)
                } else {
                    0.5
                };
                let lf = w[0].freq_hz.log10() + t * (w[1].freq_hz.log10() - w[0].freq_hz.log10());
                cutoff_3db_hz = Some(10.0_f64.powf(lf));
                break;
            }
        }
    }

    // Unwrap S21 phase to compute 2-port transmission group delay
    let mut sp_freqs = Vec::with_capacity(out_pts.len());
    let mut sp_phase = Vec::with_capacity(out_pts.len());
    let mut prev_ph = 0.0_f64;
    for (idx, pt) in out_pts.iter().enumerate() {
        sp_freqs.push(pt.freq_hz);
        let mut ph = pt.s21.1.atan2(pt.s21.0).to_degrees();
        if idx > 0 {
            while ph - prev_ph > 180.0 {
                ph -= 360.0;
            }
            while ph - prev_ph < -180.0 {
                ph += 360.0;
            }
        }
        prev_ph = ph;
        sp_phase.push(ph);
    }
    let (group_delay_s, group_delay_low_s, group_delay_max_s) =
        compute_group_delay(&sp_freqs, &sp_phase);

    Ok(SParamResult {
        port1_net: port1_net.to_string(),
        port2_net: port2_net.to_string(),
        z0_ohm: z0,
        points: out_pts,
        cutoff_3db_hz,
        min_return_loss_db: min_rl,
        max_return_loss_db: max_rl,
        min_insertion_loss_db: min_il,
        max_vswr,
        min_rollett_k: if min_k.is_finite() { min_k } else { 1.0 },
        max_delta_mag: max_delta,
        unconditionally_stable: uncond_stable,
        group_delay_s,
        group_delay_low_s,
        group_delay_max_s,
    })
}

/// Package-realistic default decoupling capacitor series parasitics `(ESR_ohm, ESL_henry)`.
pub fn default_cap_parasitics(footprint: &str) -> (f64, f64) {
    let fp = footprint.to_ascii_lowercase();
    if fp.contains("cp_") || fp.contains("radial") || fp.contains("elec") {
        (0.250, 5.0e-9)
    } else if fp.contains("0402") {
        (0.015, 0.35e-9)
    } else if fp.contains("0603") {
        (0.020, 0.55e-9)
    } else if fp.contains("0805") {
        (0.018, 0.75e-9)
    } else if fp.contains("1206") {
        (0.015, 1.00e-9)
    } else {
        (0.020, 0.60e-9)
    }
}

/// PDN Target Impedance & Anti-Resonance Spectrum Analysis (`1 A AC` injection on `rail_net` vs `GND`).
/// Models every capacitor with physical series RLC (`ESR` + `ESL` + `C`) to capture SRF valleys and
/// multi-capacitor parallel anti-resonance peaks.
#[allow(clippy::too_many_arguments)]
#[inline(never)]
pub(crate) fn run_pdn_analysis(
    circuit: &Circuit,
    netlist: &SpiceNetlist,
    x_op: &[f64],
    rail_net: &str,
    z_target_ohm: f64,
    f_start: f64,
    f_stop: f64,
    points: usize,
) -> Result<PdnResult, String> {
    let dim = netlist.dim();
    let Some(rail_node) = netlist.node_id(rail_net) else {
        return Err(format!("PDN rail net '{rail_net}' not found"));
    };
    if rail_node == 0 {
        return Err("PDN rail net cannot be GND".to_string());
    }
    if f_start <= 0.0 || f_stop <= f_start {
        return Err(format!("invalid PDN frequency range {f_start}..{f_stop} Hz"));
    }

    // Build a PDN-ready copy of the netlist:
    // 1. Strip ideal capacitor & `{des}_ESR` elements (we stamp exact physical ESR+ESL+C directly between pin nodes)
    // 2. Open-circuit any ideal DC VSource connected directly across `(rail_node, GND)` so decoupling banks are visible
    let mut pdn_nl = netlist.clone();
    let mut cap_models: Vec<(usize, usize, f64, f64, f64)> = Vec::new();
    let mut cap_esr_nodes: Vec<usize> = Vec::new();

    for (p_idx, part) in circuit.parts.iter().enumerate() {
        if part.spec.kind != PartKind::Capacitor {
            continue;
        }
        let n1 = part
            .spec
            .find_pin("1")
            .and_then(|(pi, _)| circuit.pin_net(p_idx, pi))
            .and_then(|ni| netlist.node_id(&circuit.nets[ni].name));
        let n2 = part
            .spec
            .find_pin("2")
            .and_then(|(pi, _)| circuit.pin_net(p_idx, pi))
            .and_then(|ni| netlist.node_id(&circuit.nets[ni].name));
        if let (Some(a), Some(b)) = (n1, n2) {
            let c_val = part.numeric_value.unwrap_or(100e-9).max(1e-15);
            let (def_esr, def_esl) = default_cap_parasitics(&part.spec.footprint_name);
            let esr = part.param("esr").unwrap_or(def_esr).max(1e-6);
            let esl = part.param("esl").unwrap_or(def_esl).max(0.0);
            cap_models.push((a, b, c_val, esr, esl));
        }
    }

    let mut direct_rail_branches: Vec<usize> = Vec::new();
    pdn_nl.elements.retain(|elem| match elem {
        SpiceElem::Capacitor { .. } => false,
        SpiceElem::Resistor { name, n2, .. } if name.ends_with("_ESR") => {
            if *n2 > 0 {
                cap_esr_nodes.push(*n2);
            }
            false
        }
        SpiceElem::VSource { n_pos, n_neg, branch, .. }
            if (*n_pos == rail_node && *n_neg == 0) || (*n_pos == 0 && *n_neg == rail_node) =>
        {
            direct_rail_branches.push(*branch);
            false
        }
        _ => true,
    });

    let eval_z = |freq: f64| -> Result<Complex64, String> {
        let omega = 2.0 * PI * freq;
        let (mut a, _, _) = assemble_ac_system(&pdn_nl, x_op, omega, None);
        // Tie off removed ESR internal nodes & opened direct-rail VSource branch rows cleanly
        for &nid in &cap_esr_nodes {
            a[(nid - 1) * dim + (nid - 1)] += Complex64::ONE;
        }
        for &br in &direct_rail_branches {
            let row = pdn_nl.num_nodes + br;
            a[row * dim + row] = Complex64::ONE;
        }
        // Stamp exact physical series RLC admittance Y_c = 1 / (ESR + j*(w*ESL - 1/(w*C)))
        for &(n1, n2, c_val, esr, esl) in &cap_models {
            let z_c = Complex64::new(esr, omega * esl - 1.0 / (omega * c_val));
            let y_c = Complex64::ONE / z_c;
            c_stamp_y(&mut a, dim, n1, n2, y_c);
        }
        let mut b = vec![Complex64::ZERO; dim];
        b[rail_node - 1] = Complex64::ONE; // 1 A AC current injection into rail_net
        let x = solve_linear_complex(dim, &a, &b)?;
        Ok(x[rail_node - 1])
    };

    let pts = points.clamp(16, 2000);
    let log_start = f_start.log10();
    let log_stop = f_stop.log10();
    let mut out_pts: Vec<PdnPoint> = Vec::with_capacity(pts);
    let mut min_idx = 0usize;
    let mut max_idx = 0usize;

    for k in 0..pts {
        let frac = (k as f64) / ((pts - 1) as f64);
        let freq = 10.0_f64.powf(log_start + frac * (log_stop - log_start));
        let z = eval_z(freq)?;
        let z_ohm = z.abs();
        let phase_deg = z.arg_deg();
        if k > 0 {
            if z_ohm < out_pts[min_idx].z_ohm {
                min_idx = k;
            }
            if z_ohm > out_pts[max_idx].z_ohm {
                max_idx = k;
            }
        }
        out_pts.push(PdnPoint {
            freq_hz: freq,
            z_ohm,
            phase_deg,
        });
    }

    // Refine exact minimum impedance valley (SRF) via golden-section search in log-frequency space
    let refine_ext = |idx: usize, find_max: bool| -> (f64, f64) {
        let mut lo = out_pts[idx.saturating_sub(1)].freq_hz.log10();
        let mut hi = out_pts[(idx + 1).min(out_pts.len() - 1)].freq_hz.log10();
        let mut best_f = out_pts[idx].freq_hz;
        let mut best_z = out_pts[idx].z_ohm;
        if (hi - lo).abs() < 1e-12 {
            return (best_f, best_z);
        }
        let phi = 0.618_033_988_749_895_f64;
        for _ in 0..22 {
            let m1 = hi - phi * (hi - lo);
            let m2 = lo + phi * (hi - lo);
            let f1 = 10.0_f64.powf(m1);
            let f2 = 10.0_f64.powf(m2);
            let z1 = eval_z(f1).map(|z| z.abs()).unwrap_or(best_z);
            let z2 = eval_z(f2).map(|z| z.abs()).unwrap_or(best_z);
            if find_max {
                if z1 > best_z {
                    best_z = z1;
                    best_f = f1;
                }
                if z2 > best_z {
                    best_z = z2;
                    best_f = f2;
                }
                if z1 > z2 {
                    hi = m2;
                } else {
                    lo = m1;
                }
            } else {
                if z1 < best_z {
                    best_z = z1;
                    best_f = f1;
                }
                if z2 < best_z {
                    best_z = z2;
                    best_f = f2;
                }
                if z1 < z2 {
                    hi = m2;
                } else {
                    lo = m1;
                }
            }
        }
        (best_f, best_z)
    };

    let (f_min_hz, z_min_ohm) = refine_ext(min_idx, false);
    let (mut f_max_hz, mut z_max_ohm) = refine_ext(max_idx, true);

    // Detect interior anti-resonance peaks (local maxima with > 5% prominence above adjacent valleys)
    let mut anti_resonances: Vec<(f64, f64)> = Vec::new();
    for i in 1..(out_pts.len() - 1) {
        let zc = out_pts[i].z_ohm;
        if zc > out_pts[i - 1].z_ohm && zc > out_pts[i + 1].z_ohm {
            let left_min = out_pts[..i]
                .iter()
                .rev()
                .take(8)
                .map(|p| p.z_ohm)
                .fold(zc, f64::min);
            let right_min = out_pts[(i + 1)..]
                .iter()
                .take(8)
                .map(|p| p.z_ohm)
                .fold(zc, f64::min);
            if zc > 1.05 * left_min.max(right_min) {
                let (fp, zp) = refine_ext(i, true);
                if zp > z_max_ohm {
                    z_max_ohm = zp;
                    f_max_hz = fp;
                }
                anti_resonances.push((fp, zp));
            }
        }
    }
    crate::math::compact_sort_by(&mut anti_resonances, |a, b| {
        b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal)
    });

    let z_tgt = z_target_ohm.max(1e-4);
    let exceeds_target = z_max_ohm > z_tgt;

    Ok(PdnResult {
        rail_net: rail_net.to_string(),
        z_target_ohm: z_tgt,
        points: out_pts,
        z_min_ohm,
        f_min_hz,
        z_max_ohm,
        f_max_hz,
        anti_resonances,
        exceeds_target,
    })
}

/// Small-signal Thévenin input/output impedance sweep `Z(f) = V(node) / 1A AC` with independent sources zeroed
/// (any ideal VSource directly across `(node, GND)` is opened so input impedance is measurable).
#[inline(never)]
pub(crate) fn run_impedance_analysis(
    netlist: &SpiceNetlist,
    x_op: &[f64],
    is_input: bool,
    node_net: &str,
    f_start: f64,
    f_stop: f64,
    points: usize,
) -> Result<ImpedanceResult, String> {
    let dim = netlist.dim();
    let Some(target) = netlist.node_id(node_net) else {
        return Err(format!("impedance node '{node_net}' not found"));
    };
    if target == 0 {
        return Err("impedance node cannot be GND".to_string());
    }
    if f_start <= 0.0 || f_stop <= f_start {
        return Err(format!("invalid impedance range {f_start}..{f_stop} Hz"));
    }

    let mut nl = netlist.clone();
    let mut opened_branches = Vec::new();
    nl.elements.retain(|elem| match elem {
        SpiceElem::VSource { n_pos, n_neg, branch, .. }
            if (*n_pos == target && *n_neg == 0) || (*n_pos == 0 && *n_neg == target) =>
        {
            opened_branches.push(*branch);
            false
        }
        _ => true,
    });

    let pts = points.clamp(4, 2000);
    let log0 = f_start.log10();
    let log1 = f_stop.log10();
    let mut out = Vec::with_capacity(pts);
    let mut z_min = f64::INFINITY;
    let mut z_max = 0.0_f64;

    for k in 0..pts {
        let freq = 10.0_f64.powf(log0 + (k as f64) / ((pts - 1) as f64) * (log1 - log0));
        let (mut a, _, _) = assemble_ac_system(&nl, x_op, 2.0 * PI * freq, None);
        for &br in &opened_branches {
            let r = nl.num_nodes + br;
            a[r * dim + r] = Complex64::ONE;
        }
        let mut b = vec![Complex64::ZERO; dim];
        b[target - 1] = Complex64::ONE;
        let x = solve_linear_complex(dim, &a, &b)?;
        let z = x[target - 1];
        let z_ohm = z.abs();
        z_min = z_min.min(z_ohm);
        z_max = z_max.max(z_ohm);
        out.push(PdnPoint {
            freq_hz: freq,
            z_ohm,
            phase_deg: z.arg_deg(),
        });
    }

    let z_low_ohm = out.first().map(|p| p.z_ohm).unwrap_or(0.0);
    let z_high_ohm = out.last().map(|p| p.z_ohm).unwrap_or(0.0);
    Ok(ImpedanceResult {
        is_input,
        node_net: node_net.to_string(),
        points: out,
        z_low_ohm,
        z_high_ohm,
        z_min_ohm: if z_min.is_finite() { z_min } else { 0.0 },
        z_max_ohm: z_max,
    })
}

/// Power Supply Rejection Ratio sweep: injects `1 V AC` ripple on `supply_net` and measures
/// `PSRR(f) = -20 * log10(|V(output_net) / V(supply_net)|)` in dB.
#[inline(never)]
#[allow(clippy::too_many_arguments)]
pub(crate) fn run_psrr_analysis(
    netlist: &SpiceNetlist,
    x_op: &[f64],
    supply_net: &str,
    output_net: &str,
    min_db_spec: f64,
    f_start: f64,
    f_stop: f64,
    points: usize,
) -> Result<PsrrResult, String> {
    let dim = netlist.dim();
    let Some(sup_node) = netlist.node_id(supply_net) else {
        return Err(format!("PSRR supply net '{supply_net}' not found"));
    };
    let Some(out_node) = netlist.node_id(output_net) else {
        return Err(format!("PSRR output net '{output_net}' not found"));
    };
    if sup_node == 0 || out_node == 0 {
        return Err("PSRR supply/output net cannot be GND".to_string());
    }
    if f_start <= 0.0 || f_stop <= f_start {
        return Err(format!("invalid PSRR range {f_start}..{f_stop} Hz"));
    }

    let sup_src_name = netlist.elements.iter().find_map(|elem| {
        if let SpiceElem::VSource { name, n_pos, n_neg, .. } = elem
            && (name.eq_ignore_ascii_case(supply_net)
                || name.eq_ignore_ascii_case(&format!("V_{supply_net}"))
                || (*n_pos == sup_node && *n_neg == 0)
                || (*n_pos == 0 && *n_neg == sup_node))
        {
            Some(name.clone())
        } else {
            None
        }
    });

    let pts = points.clamp(4, 2000);
    let log0 = f_start.log10();
    let log1 = f_stop.log10();
    let mut out = Vec::with_capacity(pts);
    let mut min_psrr = f64::INFINITY;
    let mut f_min = f_start;
    let mut max_psrr = f64::NEG_INFINITY;

    for k in 0..pts {
        let freq = 10.0_f64.powf(log0 + (k as f64) / ((pts - 1) as f64) * (log1 - log0));
        let (mut a, mut b, _) =
            assemble_ac_system(netlist, x_op, 2.0 * PI * freq, sup_src_name.as_deref());
        if sup_src_name.is_none() {
            let r = sup_node - 1;
            for c in 0..dim {
                a[r * dim + c] = Complex64::ZERO;
            }
            a[r * dim + r] = Complex64::ONE;
            b[r] = Complex64::ONE;
        }
        let x = solve_linear_complex(dim, &a, &b)?;
        let v_sup = x[sup_node - 1].abs().max(1e-12);
        let v_out = x[out_node - 1].abs().max(1e-15);
        let psrr_db = (-20.0 * (v_out / v_sup).log10()).clamp(-60.0, 240.0);
        if psrr_db < min_psrr {
            min_psrr = psrr_db;
            f_min = freq;
        }
        max_psrr = max_psrr.max(psrr_db);
        out.push(PsrrPoint { freq_hz: freq, psrr_db });
    }

    let min_psrr_db = if min_psrr.is_finite() { min_psrr } else { 0.0 };
    let max_psrr_db = if max_psrr.is_finite() { max_psrr } else { 0.0 };
    Ok(PsrrResult {
        supply_net: supply_net.to_string(),
        output_net: output_net.to_string(),
        min_db_spec,
        points: out,
        min_psrr_db,
        f_min_psrr_hz: f_min,
        max_psrr_db,
        meets_spec: min_psrr_db >= min_db_spec,
    })
}

#[cfg(test)]
mod tests {
    use crate::dsl::parse_kirch;
    use crate::spice::run_all_simulations;
    use std::f64::consts::PI;

    #[test]
    fn test_rc_lowpass_cutoff_and_phase_exact() {
        // R = 1k, C = 100nF => fc = 1 / (2*pi*1e3*1e-7) = 1591.5494 Hz, phase(fc) = -45.0 deg
        let dsl = r#"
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
                ac 10Hz..1MHz pts 300 input(V_VIN) output(VOUT)
                assert ac fc(VOUT) in 1585Hz..1598Hz
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let rep = run_all_simulations(&c).unwrap();
        assert_eq!(rep.ac.len(), 1);
        let ac = &rep.ac[0];
        let expected_fc = 1.0 / (2.0 * PI * 1000.0 * 100e-9);
        let fc = ac.cutoff_3db_hz.expect("cutoff frequency not found");
        let rel_err = (fc - expected_fc).abs() / expected_fc;
        assert!(
            rel_err < 0.002,
            "RC cutoff err {:.4}% (got {fc:.2} Hz vs {expected_fc:.2} Hz)",
            rel_err * 100.0
        );
        let ph = ac.phase_at_cutoff_deg.unwrap();
        assert!(
            (ph - (-45.0)).abs() < 0.25,
            "RC phase at fc should be -45 deg, got {ph:.2} deg"
        );
        assert!(rep.assertions[0].passed);
    }

    #[test]
    fn test_sallen_key_butterworth_2nd_order_lpf() {
        // Unity-gain 2nd-order Sallen-Key Butterworth LPF:
        // R1 = R2 = 10k, C1 = 22.5079nF, C2 = 11.25395nF => fc = 1 / (2*pi*R*sqrt(C1*C2)) = 1000.0 Hz, Q = 0.7071
        let dsl = r#"
            parts {
                R1: res_0603 = 10k
                R2: res_0603 = 10k
                C1: cap_0603 = 22.508nF
                C2: cap_0603 = 11.254nF
                U1: opamp_soic8 = OPA134 (gbw=8MHz, aol=100000)
            }
            nets {
                VIN  { R1.1 }
                N1   { R1.2, R2.1, C1.1 }
                N2   { R2.2, C2.1, U1.INP }
                VOUT { U1.OUT, U1.INM, C1.2 }
                GND  { C2.2 }
            }
            sim {
                supply VIN = ac(1V)
                ac 10Hz..100kHz pts 250 input(V_VIN) output(VOUT)
                assert ac fc(VOUT) in 995Hz..1005Hz
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let rep = run_all_simulations(&c).unwrap();
        let ac = &rep.ac[0];
        let fc = ac.cutoff_3db_hz.expect("Sallen-Key cutoff missing");
        assert!(
            (fc - 1000.0).abs() / 1000.0 < 0.005,
            "Sallen-Key fc expected ~1000Hz, got {fc:.2}Hz"
        );
        let ph = ac.phase_at_cutoff_deg.unwrap();
        assert!(
            (ph - (-90.0)).abs() < 1.5,
            "Butterworth 2nd-order phase at fc should be -90 deg, got {ph:.2} deg"
        );
        // Check -40 dB/decade roll-off at 10x fc (10 kHz -> ~ -40 dB)
        let idx_10k = ac
            .freqs_hz
            .iter()
            .enumerate()
            .min_by(|a, b| (a.1 - 10_000.0).abs().partial_cmp(&(b.1 - 10_000.0).abs()).unwrap())
            .unwrap()
            .0;
        let gain_10k = ac.mag_db[idx_10k];
        assert!(
            (gain_10k - (-40.0)).abs() < 1.0,
            "Expected -40 dB/dec at 10kHz, got {gain_10k:.2} dB"
        );
        assert!(rep.assertions[0].passed);
    }
}
