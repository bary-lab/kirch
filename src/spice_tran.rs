//! Pure-Rust Transient time-domain MNA solver using adaptive Backward-Euler / Trapezoidal integration.

use std::collections::BTreeMap;
use std::f64::consts::PI;

use crate::circuit::Circuit;
use crate::math::{Complex64, fft_radix2, solve_linear_real};
use crate::spice::{
    ChannelStats, FftResult, SpiceElem, SpiceNetlist, TransientResult, diode_iv, pnjlim,
    stamp_ldo, stamp_opamp_dc, vswitch_eval,
};

const VT: f64 = 0.025_851_99;
const GMIN: f64 = 1e-12;

#[inline]
fn node_v(x: &[f64], node: usize) -> f64 {
    if node == 0 { 0.0 } else { x[node - 1] }
}

#[inline]
fn stamp_g(a: &mut [f64], dim: usize, n1: usize, n2: usize, g: f64) {
    if n1 > 0 {
        a[(n1 - 1) * dim + (n1 - 1)] += g;
    }
    if n2 > 0 {
        a[(n2 - 1) * dim + (n2 - 1)] += g;
    }
    if n1 > 0 && n2 > 0 {
        a[(n1 - 1) * dim + (n2 - 1)] -= g;
        a[(n2 - 1) * dim + (n1 - 1)] -= g;
    }
}

#[inline]
fn stamp_vccs(
    a: &mut [f64],
    dim: usize,
    out_p: usize,
    out_n: usize,
    ctrl_p: usize,
    ctrl_n: usize,
    gm: f64,
) {
    if out_p > 0 {
        if ctrl_p > 0 {
            a[(out_p - 1) * dim + (ctrl_p - 1)] += gm;
        }
        if ctrl_n > 0 {
            a[(out_p - 1) * dim + (ctrl_n - 1)] -= gm;
        }
    }
    if out_n > 0 {
        if ctrl_p > 0 {
            a[(out_n - 1) * dim + (ctrl_p - 1)] -= gm;
        }
        if ctrl_n > 0 {
            a[(out_n - 1) * dim + (ctrl_n - 1)] += gm;
        }
    }
}

#[inline]
fn stamp_rhs(b: &mut [f64], n_pos: usize, n_neg: usize, i_from_pos_to_neg: f64) {
    if n_pos > 0 {
        b[n_pos - 1] -= i_from_pos_to_neg;
    }
    if n_neg > 0 {
        b[n_neg - 1] += i_from_pos_to_neg;
    }
}

/// Dynamic memory state carried across transient timesteps for energy-storage and latch elements.
#[derive(Clone)]
struct TranState {
    /// Previous capacitor branch currents (indexed by capacitor order, including OpAmp internal C_int).
    cap_i: Vec<f64>,
    /// Previous capacitor terminal voltages `v(n1) - v(n2)`.
    cap_v: Vec<f64>,
    /// Previous inductor terminal voltages `v(n1) - v(n2)`.
    ind_v: Vec<f64>,
    /// Previous inductor branch currents.
    ind_i: Vec<f64>,
    /// NE555 flip-flop latch output states (`true` = HIGH / charging, `false` = LOW / discharging).
    latch_555: Vec<bool>,
    /// Bergeron characteristic-wave history per `TLine`: `(time_s, w1_leaving = G*v1 + i1, w2_leaving = G*v2 + i2)`.
    tline_hist: Vec<Vec<(f64, f64, f64)>>,
}

/// Linearly interpolate `(w1, w2)` at delayed time `t_query` from a `TLine` history buffer.
#[inline(never)]
fn tline_interp(hist: &[(f64, f64, f64)], t_query: f64) -> (f64, f64) {
    if hist.is_empty() {
        return (0.0, 0.0);
    }
    if t_query <= hist[0].0 {
        return (hist[0].1, hist[0].2);
    }
    let last = hist.len() - 1;
    if t_query >= hist[last].0 {
        return (hist[last].1, hist[last].2);
    }
    let idx = hist.partition_point(|&(t, _, _)| t < t_query);
    if idx == 0 {
        return (hist[0].1, hist[0].2);
    }
    let (t0, w10, w20) = hist[idx - 1];
    let (t1, w11, w21) = hist[idx];
    let dt = t1 - t0;
    if dt <= 1e-18 {
        return (w11, w21);
    }
    let f = ((t_query - t0) / dt).clamp(0.0, 1.0);
    (w10 + f * (w11 - w10), w20 + f * (w21 - w20))
}

impl TranState {
    fn from_initial(netlist: &SpiceNetlist, x0: &[f64]) -> Self {
        let mut cap_v = Vec::new();
        let mut cap_i = Vec::new();
        let mut ind_v = Vec::new();
        let mut ind_i = Vec::new();
        let mut latch_555 = Vec::new();
        let mut tline_hist = Vec::new();

        for elem in &netlist.elements {
            match elem {
                SpiceElem::Capacitor { n1, n2, .. } => {
                    cap_v.push(node_v(x0, *n1) - node_v(x0, *n2));
                    cap_i.push(0.0);
                }
                SpiceElem::OpAmp { n_int, .. } => {
                    cap_v.push(node_v(x0, *n_int));
                    cap_i.push(0.0);
                }
                SpiceElem::Inductor { n1, n2, branch, .. } => {
                    ind_v.push(node_v(x0, *n1) - node_v(x0, *n2));
                    ind_i.push(x0[netlist.num_nodes + *branch]);
                }
                SpiceElem::Timer555 { .. } => {
                    latch_555.push(true); // Start charging
                }
                SpiceElem::TLine { n1p, n1n, n2p, n2n, z0, .. } => {
                    let g = 1.0 / *z0;
                    let v1 = node_v(x0, *n1p) - node_v(x0, *n1n);
                    let v2 = node_v(x0, *n2p) - node_v(x0, *n2n);
                    let i_dc = (v1 - v2) * 1e3;
                    tline_hist.push(vec![(0.0, g * v1 + i_dc, g * v2 - i_dc)]);
                }
                _ => {}
            }
        }
        Self {
            cap_i,
            cap_v,
            ind_v,
            ind_i,
            latch_555,
            tline_hist,
        }
    }

    fn update_after_step(&mut self, netlist: &SpiceNetlist, x: &[f64], t_now: f64, h: f64, use_trap: bool) {
        let mut c_idx = 0usize;
        let mut l_idx = 0usize;
        let mut t_idx = 0usize;
        let mut tl_idx = 0usize;
        for elem in &netlist.elements {
            match elem {
                SpiceElem::Capacitor { n1, n2, c, .. } => {
                    let vn = node_v(x, *n1) - node_v(x, *n2);
                    let i_new = if use_trap {
                        (2.0 * *c / h) * (vn - self.cap_v[c_idx]) - self.cap_i[c_idx]
                    } else {
                        (*c / h) * (vn - self.cap_v[c_idx])
                    };
                    self.cap_v[c_idx] = vn;
                    self.cap_i[c_idx] = i_new;
                    c_idx += 1;
                }
                SpiceElem::OpAmp { n_int, gbw, .. } => {
                    let c_int = 1e-3 / (2.0 * PI * gbw.max(1e3));
                    let vn = node_v(x, *n_int);
                    let i_new = if use_trap {
                        (2.0 * c_int / h) * (vn - self.cap_v[c_idx]) - self.cap_i[c_idx]
                    } else {
                        (c_int / h) * (vn - self.cap_v[c_idx])
                    };
                    self.cap_v[c_idx] = vn;
                    self.cap_i[c_idx] = i_new;
                    c_idx += 1;
                }
                SpiceElem::Inductor { n1, n2, branch, .. } => {
                    self.ind_v[l_idx] = node_v(x, *n1) - node_v(x, *n2);
                    self.ind_i[l_idx] = x[netlist.num_nodes + *branch];
                    l_idx += 1;
                }
                SpiceElem::Timer555 { n_gnd, n_trig, n_rst, n_cv, n_thres, n_vcc, .. } => {
                    let vg = node_v(x, *n_gnd);
                    let vcc = (node_v(x, *n_vcc) - vg).max(0.1);
                    let v_cv = (node_v(x, *n_cv) - vg).clamp(0.2 * vcc, 0.95 * vcc);
                    let v_hi = v_cv; // 2/3 VCC nominal
                    let v_lo = 0.5 * v_cv; // 1/3 VCC nominal
                    let v_tr = node_v(x, *n_trig) - vg;
                    let v_th = node_v(x, *n_thres) - vg;
                    let v_rs = node_v(x, *n_rst) - vg;

                    let q = &mut self.latch_555[t_idx];
                    if v_rs < 0.7 {
                        *q = false;
                    } else if v_tr < v_lo {
                        *q = true;
                    } else if v_th > v_hi {
                        *q = false;
                    }
                    t_idx += 1;
                }
                SpiceElem::TLine { n1p, n1n, n2p, n2n, z0, td, .. } => {
                    let g = 1.0 / *z0;
                    let v1 = node_v(x, *n1p) - node_v(x, *n1n);
                    let v2 = node_v(x, *n2p) - node_v(x, *n2n);
                    let (w1_del, w2_del) = tline_interp(&self.tline_hist[tl_idx], t_now - *td);
                    let w1_now = 2.0 * g * v1 - w2_del;
                    let w2_now = 2.0 * g * v2 - w1_del;
                    self.tline_hist[tl_idx].push((t_now, w1_now, w2_now));
                    tl_idx += 1;
                }
                _ => {}
            }
        }
    }
}

/// Run adaptive time-domain Transient simulation.
#[allow(clippy::too_many_arguments)]
pub(crate) fn run_transient_analysis(
    circuit: &Circuit,
    netlist: &SpiceNetlist,
    x_op: &[f64],
    t_start: f64,
    t_stop: f64,
    t_step: f64,
    uic: bool,
    probes: &[String],
) -> Result<TransientResult, String> {
    if t_stop <= t_start {
        return Err(format!("invalid transient window {t_start}..{t_stop}"));
    }
    let dim = netlist.dim();
    let probe_nets: Vec<String> = if probes.is_empty() {
        circuit
            .nets
            .iter()
            .filter(|n| !n.is_ground)
            .take(4)
            .map(|n| n.name.clone())
            .collect()
    } else {
        probes.to_vec()
    };

    let mut x = if uic { vec![0.0_f64; dim] } else { x_op.to_vec() };
    let mut state = TranState::from_initial(netlist, &x);

    let mut h_max = t_step.min((t_stop - t_start) / 20.0).max(1e-13);
    for elem in &netlist.elements {
        if let SpiceElem::TLine { td, .. } = elem {
            h_max = h_max.min((*td * 0.1).max(1e-13));
        }
    }
    let h_min = (h_max * 1e-4).max(1e-15);

    let mut time_s = Vec::with_capacity(512);
    let mut traces: BTreeMap<String, Vec<f64>> = probe_nets
        .iter()
        .map(|p| (p.clone(), Vec::with_capacity(512)))
        .collect();

    let mut branch_lookup: BTreeMap<String, usize> = BTreeMap::new();
    for elem in &netlist.elements {
        match elem {
            SpiceElem::Inductor { name, branch, .. } | SpiceElem::VSource { name, branch, .. } => {
                branch_lookup.insert(name.to_ascii_uppercase(), *branch);
            }
            _ => {}
        }
    }

    let record_point = |t: f64,
                        x_cur: &[f64],
                        time_vec: &mut Vec<f64>,
                        trace_map: &mut BTreeMap<String, Vec<f64>>| {
        if t >= t_start - 1e-15 {
            time_vec.push(t);
            for p in &probe_nets {
                let p_trim = p.trim();
                let v = if (p_trim.starts_with("I(") || p_trim.starts_with("i(")) && p_trim.ends_with(')') {
                    let inner = &p_trim[2..p_trim.len() - 1];
                    branch_lookup
                        .get(&inner.to_ascii_uppercase())
                        .and_then(|&br| x_cur.get(netlist.num_nodes + br))
                        .copied()
                        .unwrap_or(0.0)
                } else if (p_trim.starts_with("V(") || p_trim.starts_with("v(")) && p_trim.ends_with(')') {
                    let inner = &p_trim[2..p_trim.len() - 1];
                    netlist.node_id(inner).map(|nid| node_v(x_cur, nid)).unwrap_or(0.0)
                } else {
                    netlist.node_id(p_trim).map(|nid| node_v(x_cur, nid)).unwrap_or(0.0)
                };
                if let Some(vec) = trace_map.get_mut(p) {
                    vec.push(v);
                }
            }
        }
    };

    let mut t = 0.0_f64;
    record_point(t, &x, &mut time_s, &mut traces);

    let mut h = (h_max * 0.5).max(h_min);
    let mut step_count = 0usize;
    let max_steps = 40_000usize;
    // Use L-stable Backward Euler on initial UIC steps to prevent trapezoidal ringing on stiff capacitor steps
    let mut be_remaining: usize = if uic { 4 } else { 1 };

    let next_bp = |t_cur: f64| -> Option<f64> {
        let mut best: Option<f64> = None;
        for elem in &netlist.elements {
            let wf = match elem {
                SpiceElem::VSource { waveform, .. } | SpiceElem::ISource { waveform, .. } => waveform,
                _ => continue,
            };
            if let Some(bp) = wf.next_breakpoint(t_cur) {
                best = Some(match best {
                    Some(cur) => cur.min(bp),
                    None => bp,
                });
            }
        }
        best
    };

    while t < t_stop - 1e-14 && step_count < max_steps {
        let mut h_try = h.min(t_stop - t);
        let mut hit_bp = false;
        if let Some(bp) = next_bp(t)
            && bp < t + h_try - 1e-14
        {
            h_try = (bp - t).max(1e-12);
            hit_bp = true;
        }
        let mut accepted = false;

        for _retry in 0..10 {
            let t_next = t + h_try;
            let use_trap = be_remaining == 0;
            match solve_tran_step(netlist, &x, &state, t_next, h_try, use_trap) {
                Ok((x_next, iters)) => {
                    // Check step voltage change for adaptive control
                    let mut max_dv = 0.0_f64;
                    for i in 0..netlist.num_nodes {
                        max_dv = max_dv.max((x_next[i] - x[i]).abs());
                    }
                    // If a large jump happened on a non-minimum step, refine with smaller step & BE damping
                    if max_dv > 0.45 && h_try > h_min * 4.0 && (iters > 8 || use_trap) {
                        h_try *= 0.5;
                        hit_bp = false;
                        be_remaining = be_remaining.max(2);
                        continue;
                    }

                    let prev_latch = state.latch_555.clone();
                    state.update_after_step(netlist, &x_next, t_next, h_try, use_trap);
                    let latch_flipped = state.latch_555 != prev_latch;

                    x = x_next;
                    t = t_next;
                    record_point(t, &x, &mut time_s, &mut traces);

                    // Adapt next step size
                    if latch_flipped {
                        // Use Backward Euler right after digital latch transition to avoid ringing
                        be_remaining = 2;
                        h = (h_try * 0.5).max(h_min);
                    } else if hit_bp {
                        // Switch cleanly to 1-step Backward Euler right after hitting a waveform corner
                        be_remaining = be_remaining.max(1);
                        h = h.min(h_max);
                    } else {
                        be_remaining = be_remaining.saturating_sub(1);
                        if iters <= 4 && max_dv < 0.15 {
                            h = (h_try * 1.25).min(h_max);
                        } else if iters >= 15 {
                            h = (h_try * 0.7).max(h_min);
                        } else {
                            h = h_try.min(h_max);
                        }
                    }

                    accepted = true;
                    break;
                }
                Err(_) => {
                    h_try *= 0.5;
                    hit_bp = false;
                    be_remaining = be_remaining.max(2);
                    if h_try < h_min {
                        break;
                    }
                }
            }
        }

        if !accepted {
            return Err(format!("transient solver failed to converge at t={t:.6e}s"));
        }
        step_count += 1;
    }

    // Compute per-channel statistics (overall & steady-state second-half ripple)
    let mut stats = BTreeMap::new();
    for (name, vals) in &traces {
        if vals.is_empty() {
            continue;
        }
        let mut min_v = f64::INFINITY;
        let mut max_v = f64::NEG_INFINITY;
        let mut sum = 0.0;
        let mut sum_sq = 0.0;
        for &v in vals {
            min_v = min_v.min(v);
            max_v = max_v.max(v);
            sum += v;
            sum_sq += v * v;
        }
        let n = vals.len() as f64;
        let half = vals.len() / 2;
        let mut r_min = f64::INFINITY;
        let mut r_max = f64::NEG_INFINITY;
        for &v in &vals[half..] {
            r_min = r_min.min(v);
            r_max = r_max.max(v);
        }
        let (rise_time_s, overshoot_pct, settling_time_s) =
            compute_step_response_metrics(&time_s, vals);
        stats.insert(
            name.clone(),
            ChannelStats {
                min: min_v,
                max: max_v,
                avg: sum / n,
                vpp: max_v - min_v,
                rms: (sum_sq / n).sqrt(),
                ripple_vpp: (r_max - r_min).max(0.0),
                rise_time_s,
                overshoot_pct,
                settling_time_s,
            },
        );
    }

    Ok(TransientResult {
        time_s,
        traces,
        stats,
    })
}

/// Extract industrial step-response metrics `(rise_time_s [10%-90%], overshoot_pct [%], settling_time_s [±2%])`
/// with linear sub-sample threshold crossing interpolation.
#[inline(never)]
pub fn compute_step_response_metrics(
    time_s: &[f64],
    vals: &[f64],
) -> (Option<f64>, Option<f64>, Option<f64>) {
    let n = time_s.len().min(vals.len());
    if n < 4 {
        return (None, None, None);
    }
    let v_init = vals[0];
    let tail_start = n - (n / 10).max(1);
    let tail_sum: f64 = vals[tail_start..n].iter().sum();
    let v_final = tail_sum / ((n - tail_start) as f64);
    let dv = v_final - v_init;
    let abs_dv = dv.abs();
    if !abs_dv.is_finite() || abs_dv < 1e-6 {
        return (None, None, None);
    }
    let sgn = dv.signum();

    // 1. 10%–90% rise time via linear crossing interpolation
    let mut t10: Option<f64> = None;
    let mut t90: Option<f64> = None;
    let y10 = 0.10 * abs_dv;
    let y90 = 0.90 * abs_dv;
    for i in 1..n {
        let p0 = sgn * (vals[i - 1] - v_init);
        let p1 = sgn * (vals[i] - v_init);
        if t10.is_none() && p0 < y10 && p1 >= y10 && (p1 - p0).abs() > 1e-18 {
            let frac = (y10 - p0) / (p1 - p0);
            t10 = Some(time_s[i - 1] + frac * (time_s[i] - time_s[i - 1]));
        }
        if t10.is_some() && t90.is_none() && p0 < y90 && p1 >= y90 && (p1 - p0).abs() > 1e-18 {
            let frac = (y90 - p0) / (p1 - p0);
            t90 = Some(time_s[i - 1] + frac * (time_s[i] - time_s[i - 1]));
            break;
        }
    }
    let rise_time_s = match (t10, t90) {
        (Some(a), Some(b)) if b > a => Some(b - a),
        _ => None,
    };

    // 2. Peak overshoot percentage relative to steady-state step amplitude
    let mut max_prog = 0.0_f64;
    for &v in &vals[..n] {
        let prog = sgn * (v - v_init);
        if prog > max_prog {
            max_prog = prog;
        }
    }
    let overshoot_pct = Some((((max_prog - abs_dv).max(0.0)) / abs_dv) * 100.0);

    // 3. 2% settling time: last time waveform leaves ±2% band around v_final (measured from step onset)
    let band = 0.02 * abs_dv;
    let mut t_onset = time_s[0];
    let onset_thr = 0.01 * abs_dv;
    for i in 1..n {
        let p0 = sgn * (vals[i - 1] - v_init);
        let p1 = sgn * (vals[i] - v_init);
        if p1 >= onset_thr {
            t_onset = if p0 < onset_thr && (p1 - p0).abs() > 1e-18 {
                time_s[i - 1] + ((onset_thr - p0) / (p1 - p0)) * (time_s[i] - time_s[i - 1])
            } else {
                time_s[i - 1]
            };
            break;
        }
    }
    let mut last_out: Option<usize> = None;
    for i in (0..n).rev() {
        if (vals[i] - v_final).abs() > band {
            last_out = Some(i);
            break;
        }
    }
    let settling_time_s = match last_out {
        Some(k) if k + 1 < n => {
            let e0 = (vals[k] - v_final).abs();
            let e1 = (vals[k + 1] - v_final).abs();
            let t_cross = if (e0 - e1).abs() > 1e-18 {
                time_s[k] + ((e0 - band) / (e0 - e1)).clamp(0.0, 1.0) * (time_s[k + 1] - time_s[k])
            } else {
                time_s[k + 1]
            };
            Some((t_cross - t_onset).max(0.0))
        }
        Some(_) => None, // Never settled within simulation window
        None => Some(0.0),
    };

    (rise_time_s, overshoot_pct, settling_time_s)
}

fn solve_tran_step(
    netlist: &SpiceNetlist,
    x_prev: &[f64],
    state: &TranState,
    t_next: f64,
    h: f64,
    use_trap: bool,
) -> Result<(Vec<f64>, usize), String> {
    let dim = netlist.dim();
    let mut x = x_prev.to_vec();
    let mut junc_prev: Vec<f64> = Vec::new();
    let max_iters = 50usize;

    for iter in 0..max_iters {
        let mut a = vec![0.0_f64; dim * dim];
        let mut b = vec![0.0_f64; dim];

        for n in 1..=netlist.num_nodes {
            a[(n - 1) * dim + (n - 1)] += GMIN;
        }

        let mut c_idx = 0usize;
        let mut l_idx = 0usize;
        let mut j_idx = 0usize;
        let mut t_idx = 0usize;
        let mut tl_idx = 0usize;
        let mut noncon = false;

        for elem in &netlist.elements {
            match elem {
                SpiceElem::Resistor { n1, n2, r, .. } => {
                    stamp_g(&mut a, dim, *n1, *n2, 1.0 / *r);
                }
                SpiceElem::Capacitor { n1, n2, c, .. } => {
                    let (geq, ieq) = if use_trap {
                        let g = 2.0 * *c / h;
                        (g, -g * state.cap_v[c_idx] - state.cap_i[c_idx])
                    } else {
                        let g = *c / h;
                        (g, -g * state.cap_v[c_idx])
                    };
                    stamp_g(&mut a, dim, *n1, *n2, geq);
                    stamp_rhs(&mut b, *n1, *n2, ieq);
                    c_idx += 1;
                }
                SpiceElem::Inductor { n1, n2, l, branch, .. } => {
                    let row = netlist.num_nodes + *branch;
                    if *n1 > 0 {
                        a[(*n1 - 1) * dim + row] += 1.0;
                        a[row * dim + (*n1 - 1)] += 1.0;
                    }
                    if *n2 > 0 {
                        a[(*n2 - 1) * dim + row] -= 1.0;
                        a[row * dim + (*n2 - 1)] -= 1.0;
                    }
                    // V(n1) - V(n2) - Req * I_{n+1} = Veq
                    let (req, veq) = if use_trap {
                        let r = 2.0 * *l / h;
                        (r + 1e-6, -r * state.ind_i[l_idx] - state.ind_v[l_idx])
                    } else {
                        let r = *l / h;
                        (r + 1e-6, -r * state.ind_i[l_idx])
                    };
                    a[row * dim + row] -= req;
                    b[row] += veq;
                    l_idx += 1;
                }
                SpiceElem::MutualInductance { l1_idx, l2_idx, branch1, branch2, m, .. } => {
                    let r1 = netlist.num_nodes + *branch1;
                    let r2 = netlist.num_nodes + *branch2;
                    let rm = if use_trap { 2.0 * *m / h } else { *m / h };
                    a[r1 * dim + r2] -= rm;
                    a[r2 * dim + r1] -= rm;
                    b[r1] -= rm * state.ind_i[*l2_idx];
                    b[r2] -= rm * state.ind_i[*l1_idx];
                }
                SpiceElem::VSource { n_pos, n_neg, waveform, branch, .. } => {
                    let row = netlist.num_nodes + *branch;
                    if *n_pos > 0 {
                        a[(*n_pos - 1) * dim + row] += 1.0;
                        a[row * dim + (*n_pos - 1)] += 1.0;
                    }
                    if *n_neg > 0 {
                        a[(*n_neg - 1) * dim + row] -= 1.0;
                        a[row * dim + (*n_neg - 1)] -= 1.0;
                    }
                    b[row] = waveform.eval_at(t_next);
                }
                SpiceElem::ISource { n_pos, n_neg, waveform, .. } => {
                    stamp_rhs(&mut b, *n_pos, *n_neg, waveform.eval_at(t_next));
                }
                SpiceElem::Vcvs { n_op, n_on, n_cp, n_cn, gain, branch, .. } => {
                    let row = netlist.num_nodes + *branch;
                    if *n_op > 0 {
                        a[(*n_op - 1) * dim + row] += 1.0;
                        a[row * dim + (*n_op - 1)] += 1.0;
                    }
                    if *n_on > 0 {
                        a[(*n_on - 1) * dim + row] -= 1.0;
                        a[row * dim + (*n_on - 1)] -= 1.0;
                    }
                    if *n_cp > 0 {
                        a[row * dim + (*n_cp - 1)] -= *gain;
                    }
                    if *n_cn > 0 {
                        a[row * dim + (*n_cn - 1)] += *gain;
                    }
                }
                SpiceElem::Vccs { n_op, n_on, n_cp, n_cn, gm, .. } => {
                    stamp_vccs(&mut a, dim, *n_op, *n_on, *n_cp, *n_cn, *gm);
                }
                SpiceElem::Diode { n_a, n_k, is, n_id, vz, .. } => {
                    let vd_raw = node_v(&x, *n_a) - node_v(&x, *n_k);
                    let nvt = *n_id * VT;
                    let vcrit = nvt * (nvt / (std::f64::consts::SQRT_2 * (*is).max(1e-30))).max(1.0).ln();
                    let vd = if iter == 0 {
                        vd_raw.clamp(-100.0, vcrit.max(1.0))
                    } else {
                        pnjlim(vd_raw, junc_prev[j_idx], nvt, vcrit)
                    };
                    if (vd - vd_raw).abs() > 1e-4 {
                        noncon = true;
                    }
                    if j_idx == junc_prev.len() {
                        junc_prev.push(vd);
                    } else {
                        junc_prev[j_idx] = vd;
                    }
                    j_idx += 1;

                    let (id, gd) = diode_iv(vd, *is, *n_id, *vz);
                    let ieq = id - gd * vd;
                    stamp_g(&mut a, dim, *n_a, *n_k, gd);
                    stamp_rhs(&mut b, *n_a, *n_k, ieq);
                }
                SpiceElem::Bjt { is_npn, n_c, n_b, n_e, is, bf, br, .. } => {
                    let sign = if *is_npn { 1.0 } else { -1.0 };
                    let vbe_raw = sign * (node_v(&x, *n_b) - node_v(&x, *n_e));
                    let vbc_raw = sign * (node_v(&x, *n_b) - node_v(&x, *n_c));
                    let vcrit = VT * (VT / (std::f64::consts::SQRT_2 * (*is).max(1e-30))).max(1.0).ln();

                    let vbe = if iter == 0 {
                        vbe_raw.clamp(-10.0, 0.8)
                    } else {
                        pnjlim(vbe_raw, junc_prev[j_idx], VT, vcrit)
                    };
                    if (vbe - vbe_raw).abs() > 1e-4 {
                        noncon = true;
                    }
                    if j_idx == junc_prev.len() { junc_prev.push(vbe); } else { junc_prev[j_idx] = vbe; }
                    j_idx += 1;

                    let vbc = if iter == 0 {
                        vbc_raw.clamp(-10.0, 0.8)
                    } else {
                        pnjlim(vbc_raw, junc_prev[j_idx], VT, vcrit)
                    };
                    if (vbc - vbc_raw).abs() > 1e-4 {
                        noncon = true;
                    }
                    if j_idx == junc_prev.len() { junc_prev.push(vbc); } else { junc_prev[j_idx] = vbc; }
                    j_idx += 1;

                    let ef = (vbe / VT).clamp(-80.0, 40.0).exp();
                    let er = (vbc / VT).clamp(-80.0, 40.0).exp();
                    let ifwd = *is * (ef - 1.0);
                    let irev = *is * (er - 1.0);
                    let gf = (*is / VT) * ef + GMIN;
                    let gr = (*is / VT) * er + GMIN;
                    let ic = sign * (ifwd - irev * (1.0 + 1.0 / *br));
                    let ib = sign * (ifwd / *bf + irev / *br);

                    let dic_dvbe = gf;
                    let dic_dvbc = -gr * (1.0 + 1.0 / *br);
                    let dib_dvbe = gf / *bf;
                    let dib_dvbc = gr / *br;

                    stamp_vccs(&mut a, dim, *n_c, *n_e, *n_b, *n_e, dic_dvbe);
                    stamp_vccs(&mut a, dim, *n_c, *n_e, *n_b, *n_c, dic_dvbc);
                    stamp_vccs(&mut a, dim, *n_b, *n_e, *n_b, *n_e, dib_dvbe);
                    stamp_vccs(&mut a, dim, *n_b, *n_e, *n_b, *n_c, dib_dvbc);

                    let ic_eq = ic - sign * (dic_dvbe * vbe + dic_dvbc * vbc);
                    let ib_eq = ib - sign * (dib_dvbe * vbe + dib_dvbc * vbc);
                    stamp_rhs(&mut b, *n_c, *n_e, ic_eq);
                    stamp_rhs(&mut b, *n_b, *n_e, ib_eq);
                }
                SpiceElem::Mosfet { is_nmos, n_d, n_g, n_s, vth, kp, lambda, .. } => {
                    let sign = if *is_nmos { 1.0 } else { -1.0 };
                    let vds_raw = sign * (node_v(&x, *n_d) - node_v(&x, *n_s));
                    let (nd, ns, rev) = if vds_raw >= 0.0 { (*n_d, *n_s, false) } else { (*n_s, *n_d, true) };
                    let vgs = sign * (node_v(&x, *n_g) - node_v(&x, ns));
                    let vds = sign * (node_v(&x, nd) - node_v(&x, ns));
                    let vov = vgs - vth.abs();
                    let (id_mag, gm, gds) = if vov <= 0.0 {
                        (GMIN * vds, 0.0, GMIN)
                    } else if vds < vov {
                        let mod_l = 1.0 + *lambda * vds;
                        let id = *kp * (vov * vds - 0.5 * vds * vds) * mod_l;
                        let gm = *kp * vds * mod_l;
                        let gds = *kp * ((vov - vds) * mod_l + *lambda * (vov * vds - 0.5 * vds * vds)) + GMIN;
                        (id, gm, gds)
                    } else {
                        let mod_l = 1.0 + *lambda * vds;
                        let id = 0.5 * *kp * vov * vov * mod_l;
                        let gm = *kp * vov * mod_l;
                        let gds = 0.5 * *kp * vov * vov * *lambda + GMIN;
                        (id, gm, gds)
                    };
                    let dir = if rev { -sign } else { sign };
                    let id = dir * id_mag;
                    let ieq = id - dir * (gm * vgs + gds * vds);
                    stamp_vccs(&mut a, dim, nd, ns, *n_g, ns, gm);
                    stamp_g(&mut a, dim, nd, ns, gds);
                    stamp_rhs(&mut b, nd, ns, ieq);
                }
                SpiceElem::OpAmp { n_inp, n_inm, n_out, n_vcc, n_vee, n_int, aol, gbw, r_out, .. } => {
                    stamp_opamp_dc(&mut a, &mut b, dim, &x, *n_inp, *n_inm, *n_out, *n_vcc, *n_vee, *n_int, *aol, *r_out);
                    // Stamp OpAmp internal dominant pole capacitance C_int
                    let c_int = 1e-3 / (2.0 * PI * gbw.max(1e3));
                    let (geq, ieq) = if use_trap {
                        let g = 2.0 * c_int / h;
                        (g, -g * state.cap_v[c_idx] - state.cap_i[c_idx])
                    } else {
                        let g = c_int / h;
                        (g, -g * state.cap_v[c_idx])
                    };
                    stamp_g(&mut a, dim, *n_int, 0, geq);
                    stamp_rhs(&mut b, *n_int, 0, ieq);
                    c_idx += 1;
                }
                SpiceElem::Ldo { n_in, n_out, n_gnd, n_en, v_ref, v_drop, iq, r_out, .. } => {
                    stamp_ldo(&mut a, &mut b, dim, &x, *n_in, *n_out, *n_gnd, *n_en, *v_ref, *v_drop, *iq, *r_out);
                }
                SpiceElem::Timer555 { n_gnd, n_out, n_cv, n_dis, n_vcc, .. } => {
                    // Internal 3x5k divider establishing CV = 2/3 VCC
                    stamp_g(&mut a, dim, *n_vcc, *n_cv, 1.0 / 5000.0);
                    stamp_g(&mut a, dim, *n_cv, *n_gnd, 1.0 / 10_000.0);

                    let q_high = state.latch_555[t_idx];
                    t_idx += 1;
                    let vg = node_v(&x, *n_gnd);
                    let vcc = node_v(&x, *n_vcc) - vg;
                    let v_out_target = if q_high { (vcc - 0.15).max(0.0) } else { 0.08 };
                    let g_drv = 1.0 / 30.0;
                    stamp_g(&mut a, dim, *n_out, *n_gnd, g_drv);
                    stamp_rhs(&mut b, *n_out, *n_gnd, -g_drv * v_out_target);

                    // Discharge open-collector transistor: ON (20 Ohm) when Q is LOW, OFF (10 MOhm) when Q is HIGH
                    let g_dis = if q_high { 1e-7 } else { 1.0 / 20.0 };
                    stamp_g(&mut a, dim, *n_dis, *n_gnd, g_dis);
                }
                SpiceElem::VSwitch { n1, n2, n_cp, n_cn, r_on, r_off, v_th, v_hyst, .. } => {
                    let v_s = node_v(&x, *n1) - node_v(&x, *n2);
                    let v_c = node_v(&x, *n_cp) - node_v(&x, *n_cn);
                    let (g, dg_dvc) = vswitch_eval(v_c, *r_on, *r_off, *v_th, *v_hyst);
                    let gm = dg_dvc * v_s;
                    stamp_g(&mut a, dim, *n1, *n2, g);
                    stamp_vccs(&mut a, dim, *n1, *n2, *n_cp, *n_cn, gm);
                    stamp_rhs(&mut b, *n1, *n2, -gm * v_c);
                }
                SpiceElem::TLine { n1p, n1n, n2p, n2n, z0, td, .. } => {
                    let g = 1.0 / *z0;
                    let (w1_del, w2_del) = tline_interp(&state.tline_hist[tl_idx], t_next - *td);
                    stamp_g(&mut a, dim, *n1p, *n1n, g);
                    stamp_rhs(&mut b, *n1p, *n1n, -w2_del);
                    stamp_g(&mut a, dim, *n2p, *n2n, g);
                    stamp_rhs(&mut b, *n2p, *n2n, -w1_del);
                    tl_idx += 1;
                }
            }
        }

        let x_next = solve_linear_real(dim, &a, &b)?;
        let mut max_err = 0.0_f64;
        for i in 0..dim {
            let tol = if i < netlist.num_nodes {
                1e-5 + 1e-3 * x_next[i].abs().max(x[i].abs())
            } else {
                1e-8 + 1e-3 * x_next[i].abs().max(x[i].abs())
            };
            max_err = max_err.max((x_next[i] - x[i]).abs() / tol);
        }
        x = x_next;
        if !noncon && max_err < 1.0 {
            return Ok((x, iter + 1));
        }
    }
    Err("transient NR step did not converge".to_string())
}

/// Compute Radix-2 Cooley-Tukey Hann-windowed FFT spectral distortion metrics (`THD`, `SFDR`, `SINAD`, `ENOB`)
/// on a probed transient channel by uniformly resampling adaptive simulation points onto `N = 2^k` samples.
pub fn compute_transient_fft(
    tran: &TransientResult,
    net_name: &str,
    requested_points: usize,
) -> Result<FftResult, String> {
    let Some((_, values)) = tran
        .traces
        .iter()
        .find(|(k, _)| k.eq_ignore_ascii_case(net_name))
    else {
        return Err(format!("FFT probe net '{net_name}' not found in transient results"));
    };
    if tran.time_s.len() < 16 || values.len() != tran.time_s.len() {
        return Err(format!("transient waveform '{net_name}' has too few samples for FFT"));
    }

    let t0 = tran.time_s[0];
    let t1 = tran.time_s[tran.time_s.len() - 1];
    let dur = t1 - t0;
    if dur <= 1e-15 {
        return Err("transient duration too short for FFT".to_string());
    }

    // Choose power-of-two FFT length in [256, 4096]
    let n = requested_points.clamp(256, 4096).next_power_of_two().min(4096);
    let dt = dur / (n as f64);
    let sample_rate_hz = 1.0 / dt;

    // Linearly resample adaptive transient waveform onto uniform grid
    let mut uniform = vec![0.0_f64; n];
    let mut src_idx = 0usize;
    let src_len = tran.time_s.len();
    for (k, slot) in uniform.iter_mut().enumerate() {
        let tk = t0 + (k as f64) * dt;
        while src_idx + 2 < src_len && tran.time_s[src_idx + 1] < tk {
            src_idx += 1;
        }
        let ta = tran.time_s[src_idx];
        let tb = tran.time_s[src_idx + 1];
        let va = values[src_idx];
        let vb = values[src_idx + 1];
        let frac = if (tb - ta).abs() > 1e-18 {
            ((tk - ta) / (tb - ta)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        *slot = va + (vb - va) * frac;
    }

    // Remove DC mean & apply periodic Hann window
    let mean = uniform.iter().sum::<f64>() / (n as f64);
    let mut buf = Vec::with_capacity(n);
    for (k, &v) in uniform.iter().enumerate() {
        let w = 0.5 * (1.0 - (std::f64::consts::TAU * (k as f64) / (n as f64)).cos());
        buf.push(Complex64::new((v - mean) * w, 0.0));
    }

    fft_radix2(&mut buf);

    let half = n / 2;
    let df = sample_rate_hz / (n as f64);
    let scale = 4.0 / (n as f64); // 2/N single-sided * 2 (Hann coherent gain compensation)
    let mut freqs_hz = Vec::with_capacity(half);
    let mut mag_dbv = Vec::with_capacity(half);
    let mut power = Vec::with_capacity(half);

    for (k, c) in buf.iter().take(half).enumerate() {
        let amp = c.abs() * scale;
        freqs_hz.push((k as f64) * df);
        mag_dbv.push(20.0 * amp.max(1e-12).log10());
        power.push(c.norm_sq());
    }

    // Locate fundamental peak bin (skip DC bins 0..=2)
    let mut fund_bin = 3usize;
    let mut fund_peak = 0.0_f64;
    for (k, &p) in power.iter().enumerate().take(half.saturating_sub(2)).skip(3) {
        if p > fund_peak {
            fund_peak = p;
            fund_bin = k;
        }
    }

    // Parabolic sub-bin interpolation in log-magnitude for exact fundamental frequency
    let bin_shift = if fund_bin > 1 && fund_bin + 1 < half {
        let a = power[fund_bin - 1].max(1e-30).ln();
        let b = power[fund_bin].max(1e-30).ln();
        let c = power[fund_bin + 1].max(1e-30).ln();
        let denom = a - 2.0 * b + c;
        if denom.abs() > 1e-12 {
            (0.5 * (a - c) / denom).clamp(-0.5, 0.5)
        } else {
            0.0
        }
    } else {
        0.0
    };
    let fund_bin_exact = (fund_bin as f64) + bin_shift;
    let fundamental_hz = fund_bin_exact * df;

    // Integrate Hann window power over ±2 bins around a fractional bin center
    let bin_window_power = |center: f64| -> f64 {
        let c_idx = center.round() as isize;
        let mut sum = 0.0_f64;
        for d in -2..=2isize {
            let idx = c_idx + d;
            if idx >= 3 && (idx as usize) < half {
                sum += power[idx as usize];
            }
        }
        sum
    };

    let p_fund = bin_window_power(fund_bin_exact).max(1e-30);
    // Recover true peak amplitude from integrated Hann bin energy (ENBW power factor = 0.375)
    let fundamental_v_peak = (2.0 * p_fund / (0.375 * (n as f64) * (n as f64))).sqrt() * std::f64::consts::SQRT_2;

    // Sum harmonic powers h = 2..=10
    let mut p_harm_sum = 0.0_f64;
    for h in 2..=10usize {
        let h_center = fund_bin_exact * (h as f64);
        if h_center + 2.0 >= (half as f64) {
            break;
        }
        p_harm_sum += bin_window_power(h_center);
    }

    let thd_ratio = (p_harm_sum / p_fund).sqrt();
    let thd_pct = thd_ratio * 100.0;
    let thd_db = 20.0 * thd_ratio.max(1e-12).log10();

    // SFDR: ratio of fundamental peak to strongest non-fundamental spur (outside ±3 bins around f0 & DC)
    let mut max_spur_p = 0.0_f64;
    let mut p_nd_total = 0.0_f64;
    for (k, &p) in power.iter().enumerate().skip(3) {
        if ((k as f64) - fund_bin_exact).abs() <= 3.5 {
            continue;
        }
        if p > max_spur_p {
            max_spur_p = p;
        }
        p_nd_total += p;
    }
    let sfdr_db = 10.0 * (fund_peak.max(1e-30) / max_spur_p.max(1e-30)).log10();
    let sinad_db = 10.0 * (p_fund / p_nd_total.max(1e-30)).log10();
    let enob_bits = ((sinad_db - 1.76) / 6.02).max(0.0);

    Ok(FftResult {
        net_name: net_name.to_string(),
        sample_rate_hz,
        fft_points: n,
        freqs_hz,
        mag_dbv,
        fundamental_hz,
        fundamental_v_peak,
        thd_pct,
        thd_db,
        sfdr_db,
        sinad_db,
        enob_bits,
    })
}

/// Run a compact Bergeron transient step-response simulation of a single post-route transmission line
/// (`R_source -> TLine(Z0, td) -> R_load`) and return exact peak overshoot percentage (`%`).
pub(crate) fn simulate_tline_step_overshoot(
    z0_ohm: f64,
    td_s: f64,
    r_source_ohm: f64,
    r_load_ohm: f64,
    rise_s: f64,
) -> f64 {
    if td_s < 1e-13 || z0_ohm < 1.0 {
        return 0.0;
    }
    let mut net_to_node = BTreeMap::new();
    net_to_node.insert("GND".to_string(), 0);
    net_to_node.insert("VS".to_string(), 1);
    net_to_node.insert("TX".to_string(), 2);
    net_to_node.insert("OUT".to_string(), 3);
    let nl = SpiceNetlist {
        num_nodes: 3,
        num_branches: 1,
        net_to_node,
        node_names: vec!["GND".into(), "VS".into(), "TX".into(), "OUT".into()],
        temp_c: 26.85,
        elements: vec![
            SpiceElem::VSource {
                name: "V_STEP".into(),
                n_pos: 1,
                n_neg: 0,
                waveform: crate::circuit::Waveform::Step {
                    v1: 0.0,
                    v2: 1.0,
                    t_step_s: 0.0,
                    rise_s: rise_s.max(1e-12),
                },
                branch: 0,
            },
            SpiceElem::Resistor { name: "RS".into(), part_idx: None, n1: 1, n2: 2, r: r_source_ohm.max(0.1) },
            SpiceElem::TLine { name: "T_POST".into(), n1p: 2, n1n: 0, n2p: 3, n2n: 0, z0: z0_ohm, td: td_s },
            SpiceElem::Resistor { name: "RL".into(), part_idx: None, n1: 3, n2: 0, r: r_load_ohm.max(1.0) },
        ],
    };
    let mut x = vec![0.0_f64; nl.dim()];
    let mut state = TranState::from_initial(&nl, &x);
    let t_stop = (6.0 * td_s).max(4.0 * rise_s);
    let h = (td_s / 12.0).min(rise_s / 6.0).clamp(t_stop / 400.0, t_stop / 40.0);
    let mut t = 0.0_f64;
    let mut v_max = 0.0_f64;
    while t < t_stop {
        let t_next = (t + h).min(t_stop);
        let dt = (t_next - t).max(1e-15);
        if let Ok((x_next, _)) = solve_tran_step(&nl, &x, &state, t_next, dt, false) {
            state.update_after_step(&nl, &x_next, t_next, dt, false);
            x = x_next;
            v_max = v_max.max(node_v(&x, 3));
        }
        t = t_next;
    }
    let v_final = r_load_ohm / (r_source_ohm + r_load_ohm);
    if v_final > 1e-6 && v_max > v_final {
        ((v_max - v_final) / v_final) * 100.0
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use crate::dsl::parse_kirch;
    use crate::spice::run_all_simulations;

    #[test]
    fn test_rlc_underdamped_step_exact_analytical() {
        // Series RLC step response: R = 10 Ohm, L = 1 mH, C = 1 uF, Vstep = 5V
        // alpha = R/(2L) = 5000, w0 = 1/sqrt(LC) = 31622.7766, wd = sqrt(w0^2 - alpha^2) = 31224.98999
        let dsl = r#"
            parts {
                R1: res_0603 = 10
                L1: ind_0805 = 1mH
                C1: cap_0603 = 1uF
            }
            nets {
                VIN  { R1.1 }
                N1   { R1.2, L1.1 }
                VOUT { L1.2, C1.1 }
                GND  { C1.2 }
            }
            sim {
                supply VIN = step(v1=0V, v2=5V, at=0s, rise=0s)
                tran 0s..1ms step 2us uic probe(VOUT)
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let rep = run_all_simulations(&c).unwrap();
        let tr = &rep.transients[0];
        let vout = &tr.traces["VOUT"];

        let alpha = 10.0 / (2.0 * 1e-3);
        let w0 = 1.0 / (1e-3_f64 * 1e-6_f64).sqrt();
        let wd = (w0 * w0 - alpha * alpha).sqrt();

        let mut max_err = 0.0_f64;
        for (&t, &v_sim) in tr.time_s.iter().zip(vout.iter()) {
            let v_exact = 5.0 * (1.0 - (-alpha * t).exp() * ((wd * t).cos() + (alpha / wd) * (wd * t).sin()));
            max_err = max_err.max((v_sim - v_exact).abs());
        }
        assert!(
            max_err < 0.025,
            "RLC underdamped analytical error too high: {max_err:.5} V"
        );
        // Verify overshoot peak matches theory: 5 * (1 + exp(-pi*alpha/wd)) = 8.023 V
        let expected_peak = 5.0 * (1.0 + (-std::f64::consts::PI * alpha / wd).exp());
        let sim_peak = tr.stats["VOUT"].max;
        assert!(
            (sim_peak - expected_peak).abs() / expected_peak < 0.005,
            "RLC overshoot peak mismatch: sim={sim_peak:.4}V vs exact={expected_peak:.4}V"
        );
    }

    #[test]
    fn test_sallen_key_twotone_transient_filtering() {
        // 400 Hz (passband) + 15 kHz (stopband) through 1 kHz 2nd-order Sallen-Key LPF
        let dsl = r#"
            parts {
                R1: res_0603 = 10k
                R2: res_0603 = 10k
                C1: cap_0603 = 22.508nF
                C2: cap_0603 = 11.254nF
                U1: opamp_soic8 = OPA134 (gbw=8MHz)
            }
            nets {
                VIN  { R1.1 }
                N1   { R1.2, R2.1, C1.1 }
                N2   { R2.2, C2.1, U1.INP }
                VOUT { U1.OUT, U1.INM, C1.2 }
                GND  { C2.2 }
            }
            sim {
                supply VIN = twotone(amp1=1.0V, f1=400Hz, amp2=0.6V, f2=15kHz)
                tran 0s..6ms step 10us probe(VIN, VOUT)
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let rep = run_all_simulations(&c).unwrap();
        let tr = &rep.transients[0];
        let in_vpp = tr.stats["VIN"].vpp;
        let out_vpp = tr.stats["VOUT"].ripple_vpp;
        // Input Vpp ~ 2*(1.0+0.6)=3.2V; Output should be clean 400Hz sine Vpp ~ 2.0V (15kHz strongly attenuated!)
        assert!(in_vpp > 2.9, "input Vpp too small: {in_vpp}");
        assert!(
            (1.85..=2.12).contains(&out_vpp),
            "filtered output Vpp expected ~2.0V (clean 400Hz), got {out_vpp:.3}V"
        );
    }

    #[test]
    fn test_ne555_astable_oscillator() {
        // Astable NE555: RA=10k, RB=10k, C=100nF => T = ln(2)*(10k + 20k)*100nF = 2.079 ms (~481 Hz)
        let dsl = r#"
            parts {
                U1: timer555_soic8 = NE555
                RA: res_0603 = 10k
                RB: res_0603 = 10k
                CT: cap_0603 = 100nF
                CC: cap_0603 = 10nF
            }
            nets {
                VCC  { U1.VCC, U1.RST, RA.1 }
                DIS  { U1.DIS, RA.2, RB.1 }
                CAP  { RB.2, U1.THRES, U1.TRIG, CT.1 }
                CV   { U1.CV, CC.1 }
                VOUT { U1.OUT }
                GND  { U1.GND, CT.2, CC.2 }
            }
            sim {
                supply VCC = dc(5.0V)
                tran 0s..10ms step 20us uic probe(VOUT, CAP)
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let rep = run_all_simulations(&c).unwrap();
        let tr = &rep.transients[0];
        let vout = &tr.traces["VOUT"];
        // Count rising edges across 2.5V
        let mut edges = Vec::new();
        for i in 1..vout.len() {
            if vout[i - 1] < 2.5 && vout[i] >= 2.5 {
                edges.push(tr.time_s[i]);
            }
        }
        assert!(edges.len() >= 3, "NE555 failed to oscillate, edges={edges:?}");
        let period = edges[2] - edges[1];
        let expected_t = 2.0_f64.ln() * (10_000.0 + 20_000.0) * 100e-9;
        assert!(
            (period - expected_t).abs() / expected_t < 0.05,
            "NE555 period mismatch: sim={period:.6}s vs theory={expected_t:.6}s"
        );
    }
}
