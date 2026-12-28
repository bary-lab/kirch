//! Pure-Rust SPICE circuit simulator using Modified Nodal Analysis (MNA).
//! Supports nonlinear DC Operating Point (Newton-Raphson + pnjlim + Gmin/Source stepping),
//! DC Sweep, AC small-signal frequency response, and adaptive Transient simulation.

use std::collections::BTreeMap;

use crate::circuit::{AnalysisSpec, Circuit, SimAssertion, SourceKind, Waveform};
use crate::library::PartKind;
use crate::math::solve_linear_real;

const VT: f64 = 0.025_851_99; // Thermal voltage kT/q at 300 K (V)
const T_NOM_K: f64 = 300.0; // Nominal SPICE reference temperature (26.85 °C)
/// Nominal SPICE reference temperature in °C (`300 K - 273.15 = 26.85 °C`).
pub const T_NOM_C: f64 = T_NOM_K - 273.15;
const K_B_OVER_Q: f64 = 8.617_333_262e-5; // Boltzmann constant / elementary charge (V/K)
const GMIN_DEFAULT: f64 = 1e-12;

/// Thermal voltage `V_T = k_B * T / q` at temperature `temp_c` (°C).
#[inline]
pub fn thermal_voltage(temp_c: f64) -> f64 {
    let t_k = (temp_c + 273.15).max(50.0);
    K_B_OVER_Q * t_k
}

/// SPICE temperature scaling for diode/BJT reverse saturation current `I_S(T)`.
#[inline]
pub fn scale_is_for_temp(is_nom: f64, n_id: f64, eg_ev: f64, temp_c: f64) -> f64 {
    let t_k = (temp_c + 273.15).max(50.0);
    if (t_k - T_NOM_K).abs() < 1e-4 {
        return is_nom;
    }
    let ratio = t_k / T_NOM_K;
    let vt_nom = K_B_OVER_Q * T_NOM_K;
    let xti = 3.0;
    let expo = ((eg_ev / (n_id * vt_nom)) * (1.0 - T_NOM_K / t_k)).clamp(-60.0, 60.0);
    (is_nom * ratio.powf(xti / n_id) * expo.exp()).max(1e-30)
}

/// Compiled MNA simulation netlist with internal nodes and branch currents.
#[derive(Debug, Clone)]
#[allow(dead_code)]
pub(crate) struct SpiceNetlist {
    /// Number of non-ground voltage nodes (`1..=num_nodes`, node `0` is GND).
    pub num_nodes: usize,
    /// Number of extra MNA branch-current unknowns (voltage sources + inductors).
    pub num_branches: usize,
    /// Map from canonical circuit net name (uppercase) -> MNA node id (`0` = GND).
    pub net_to_node: crate::math::StrIdxMap,
    /// Original display name for each node `1..=num_nodes`.
    pub node_names: Vec<String>,
    /// Operating temperature in °C (default 26.85 °C = 300 K).
    pub temp_c: f64,
    /// Optional per-part local junction temperatures (°C) for electro-thermal co-simulation.
    pub part_temps_c: Vec<f64>,
    pub elements: Vec<SpiceElem>,
}

impl SpiceNetlist {
    pub fn dim(&self) -> usize {
        self.num_nodes + self.num_branches
    }

    pub fn node_id(&self, net_name: &str) -> Option<usize> {
        self.net_to_node.get(&net_name.to_ascii_uppercase()).copied()
    }
}

#[derive(Debug, Clone)]
#[allow(dead_code)]
pub(crate) enum SpiceElem {
    Resistor {
        name: String,
        part_idx: Option<usize>,
        n1: usize,
        n2: usize,
        r: f64,
    },
    Capacitor {
        name: String,
        part_idx: Option<usize>,
        n1: usize,
        n2: usize,
        c: f64,
    },
    Inductor {
        name: String,
        part_idx: Option<usize>,
        n1: usize,
        n2: usize,
        l: f64,
        branch: usize,
    },
    /// Mutual inductance coupling `M = k * sqrt(L1 * L2)` between two inductor branches.
    MutualInductance {
        name: String,
        l1_idx: usize,
        l2_idx: usize,
        branch1: usize,
        branch2: usize,
        m: f64,
    },
    VSource {
        name: String,
        n_pos: usize,
        n_neg: usize,
        waveform: Waveform,
        branch: usize,
    },
    ISource {
        name: String,
        n_pos: usize,
        n_neg: usize,
        waveform: Waveform,
    },
    Diode {
        name: String,
        part_idx: Option<usize>,
        n_a: usize,
        n_k: usize,
        is: f64,
        n_id: f64,
        eg: f64,
        vz: Option<f64>,
    },
    Bjt {
        name: String,
        part_idx: Option<usize>,
        is_npn: bool,
        n_c: usize,
        n_b: usize,
        n_e: usize,
        is: f64,
        bf: f64,
        br: f64,
    },
    Mosfet {
        name: String,
        part_idx: Option<usize>,
        is_nmos: bool,
        n_d: usize,
        n_g: usize,
        n_s: usize,
        vth: f64,
        kp: f64,
        lambda: f64,
    },
    /// Physical single-pole OpAmp macromodel:
    /// Input stage `g_m * (v_p - v_m)` drives internal pole node `(R_int || C_int)` -> soft rail-clamped output via `R_out`.
    OpAmp {
        name: String,
        part_idx: Option<usize>,
        n_inp: usize,
        n_inm: usize,
        n_out: usize,
        n_vcc: Option<usize>,
        n_vee: Option<usize>,
        n_int: usize,
        aol: f64,
        gbw: f64,
        r_out: f64,
        /// Input-referred voltage noise density (V/sqrt(Hz), default 8 nV/sqrt(Hz)).
        en_v_rt_hz: f64,
        /// Input-referred current noise density (A/sqrt(Hz), default 1 fA/sqrt(Hz)).
        in_a_rt_hz: f64,
        /// 1/f flicker noise corner frequency (Hz, default 10 Hz).
        fc_noise_hz: f64,
    },
    /// Physical LDO macromodel with smooth dropout, quiescent current, and input-output current conservation.
    Ldo {
        name: String,
        part_idx: Option<usize>,
        n_in: usize,
        n_out: usize,
        n_gnd: usize,
        n_en: Option<usize>,
        v_ref: f64,
        v_drop: f64,
        iq: f64,
        r_out: f64,
    },
    /// Physical NE555 timer macromodel (comparator thresholds at 1/3 and 2/3 VCC, latch state, discharge switch).
    Timer555 {
        name: String,
        part_idx: Option<usize>,
        n_gnd: usize,
        n_trig: usize,
        n_out: usize,
        n_rst: usize,
        n_cv: usize,
        n_thres: usize,
        n_dis: usize,
        n_vcc: usize,
    },
    /// Smooth voltage-controlled switch (`R_on`, `R_off`, `V_th`, `V_hyst`) using log-conductance logistic transition.
    VSwitch {
        name: String,
        part_idx: Option<usize>,
        n1: usize,
        n2: usize,
        n_cp: usize,
        n_cn: usize,
        r_on: f64,
        r_off: f64,
        v_th: f64,
        v_hyst: f64,
    },
    /// Lossless 2-port transmission line (`Z0`, propagation delay `td`).
    TLine {
        name: String,
        n1p: usize,
        n1n: usize,
        n2p: usize,
        n2n: usize,
        z0: f64,
        td: f64,
        loss_db: f64,
    },
    /// Linear Voltage-Controlled Voltage Source (`V(n_op) - V(n_on) = gain * (V(n_cp) - V(n_cn))`).
    Vcvs {
        name: String,
        n_op: usize,
        n_on: usize,
        n_cp: usize,
        n_cn: usize,
        gain: f64,
        branch: usize,
    },
    /// Linear Voltage-Controlled Current Source (`I(n_op -> n_on) = gm * (V(n_cp) - V(n_cn))`).
    Vccs {
        name: String,
        n_op: usize,
        n_on: usize,
        n_cp: usize,
        n_cn: usize,
        gm: f64,
    },
    /// Linear Current-Controlled Current Source (`I(n_op -> n_on) = gain * I(ctrl_branch)`).
    Cccs {
        name: String,
        n_op: usize,
        n_on: usize,
        ctrl_branch: usize,
        gain: f64,
    },
    /// Linear Current-Controlled Voltage Source (`V(n_op) - V(n_on) = rm * I(ctrl_branch)`).
    Ccvs {
        name: String,
        n_op: usize,
        n_on: usize,
        ctrl_branch: usize,
        rm: f64,
        branch: usize,
    },
}

/// Real per-component electrical power and thermal estimation computed from DC OP.
#[derive(Debug, Clone)]
pub struct PartPower {
    pub designator: String,
    pub power_w: f64,
    pub current_a: f64,
    pub voltage_drop_v: f64,
    pub temp_rise_c: f64,
    pub max_power_w: f64,
}

#[derive(Debug, Clone)]
pub struct OpResult {
    pub node_voltages: BTreeMap<String, f64>,
    pub source_currents: BTreeMap<String, f64>,
    pub part_powers: Vec<PartPower>,
    pub total_power_w: f64,
    pub iterations: usize,
}

#[derive(Debug, Clone)]
pub struct DcSweepResult {
    pub source_name: String,
    pub sweep_values: Vec<f64>,
    pub traces: BTreeMap<String, Vec<f64>>,
}

#[derive(Debug, Clone, Default)]
pub struct StabilityMetrics {
    /// Unity-gain crossover frequency (`0 dB`) interpolated in log-frequency space.
    pub unity_gain_hz: Option<f64>,
    /// Phase margin at `unity_gain_hz` in degrees (`180° + phase_rel(f_ugf)`).
    pub phase_margin_deg: Option<f64>,
    /// `-180°` phase crossover frequency interpolated in log-frequency space.
    pub phase_180_hz: Option<f64>,
    /// Gain margin at `phase_180_hz` in dB (`-mag_db(f_180)`).
    pub gain_margin_db: Option<f64>,
    /// Resonant peaking above low-frequency passband gain in dB (`>= 0.0`).
    pub resonant_peaking_db: f64,
}

#[derive(Debug, Clone)]
pub struct AcResult {
    pub input_source: String,
    pub output_net: String,
    pub freqs_hz: Vec<f64>,
    pub mag_db: Vec<f64>,
    pub phase_deg: Vec<f64>,
    pub passband_db: f64,
    pub cutoff_3db_hz: Option<f64>,
    pub phase_at_cutoff_deg: Option<f64>,
    pub stability: StabilityMetrics,
    /// Group delay `tau_g(w) = -d(phi)/dw` in seconds at each frequency point.
    pub group_delay_s: Vec<f64>,
    /// Low-frequency passband group delay in seconds.
    pub group_delay_low_s: f64,
    /// Peak group delay across the swept band in seconds.
    pub group_delay_max_s: f64,
    /// Interpolated group delay at `-3 dB` cutoff frequency in seconds.
    pub group_delay_at_cutoff_s: Option<f64>,
    /// Resonant / maximum response frequency `f_0` refined via 3-point parabolic log-frequency fit.
    pub peak_freq_hz: f64,
    /// Peak magnitude gain at `f_0` in dB.
    pub peak_db: f64,
    /// Peaking rise above low-frequency passband gain `(peak_db - passband_db).max(0.0)` in dB.
    pub peaking_db: f64,
    /// `-3 dB` bandwidth `f_hi - f_lo` around the resonant peak (when both skirts cross `peak_db - 3.0103 dB`).
    pub bw_3db_hz: Option<f64>,
    /// Measured resonant quality factor `Q = f_0 / BW_{-3dB}`.
    pub q_factor: Option<f64>,
    /// Optional explicit peaking threshold from `ac ... max_peak=...` for `SIM-PEAK` audit.
    pub max_peak_db: Option<f64>,
}

#[derive(Debug, Clone)]
pub struct ChannelStats {
    pub min: f64,
    pub max: f64,
    pub avg: f64,
    pub vpp: f64,
    pub rms: f64,
    pub ripple_vpp: f64,
    /// 10%–90% step rise time (seconds) when a monotonic/step transition is detected.
    pub rise_time_s: Option<f64>,
    /// Peak percent overshoot relative to final steady-state step amplitude (`%`).
    pub overshoot_pct: Option<f64>,
    /// 2% settling time (seconds) after which waveform stays within `±2%` of final value.
    pub settling_time_s: Option<f64>,
}

#[derive(Debug, Clone)]
pub struct TransientResult {
    pub time_s: Vec<f64>,
    pub traces: BTreeMap<String, Vec<f64>>,
    pub stats: BTreeMap<String, ChannelStats>,
    pub(crate) state_dim: usize,
    pub(crate) states_flat: Vec<f64>,
}

#[derive(Debug, Clone)]
pub struct AssertionOutcome {
    pub description: String,
    pub passed: bool,
    pub actual: f64,
}

#[derive(Debug, Clone)]
pub struct TempSweepResult {
    pub temps_c: Vec<f64>,
    pub traces: BTreeMap<String, Vec<f64>>,
}

#[derive(Debug, Clone)]
pub struct McChannelStats {
    pub nominal: f64,
    pub min: f64,
    pub max: f64,
    pub mean: f64,
    pub std_dev: f64,
}

#[derive(Debug, Clone)]
pub struct McYieldSpec {
    pub metric: String,
    pub lsl: Option<f64>,
    pub usl: Option<f64>,
    pub mean: f64,
    pub std_dev: f64,
    pub yield_pct: f64,
    pub cpk: Option<f64>,
    pub samples: Vec<f64>,
}

#[derive(Debug, Clone)]
pub struct MonteCarloResult {
    pub runs: usize,
    pub seed: u64,
    pub tol_pct: f64,
    pub channels: BTreeMap<String, McChannelStats>,
    pub ac_cutoff_hz: Option<McChannelStats>,
    pub assertions_passed: usize,
    pub assertions_total: usize,
    pub overall_yield_pct: f64,
    pub yields: Vec<McYieldSpec>,
    pub raw_samples: BTreeMap<String, Vec<f64>>,
}

#[derive(Debug, Clone)]
pub struct NoiseResult {
    pub output_net: String,
    pub freqs_hz: Vec<f64>,
    /// Output voltage noise spectral density in `nV/sqrt(Hz)`.
    pub spot_nv_rt_hz: Vec<f64>,
    /// Integrated total RMS output noise in `V_rms`.
    pub total_rms_v: f64,
    /// Integrated total RMS output noise in `uV_rms`.
    pub total_rms_uv: f64,
    /// Signal-to-noise ratio in dB relative to `ref_signal_vrms`.
    pub snr_db: f64,
    pub ref_signal_vrms: f64,
    pub peak_spot_nv_rt_hz: f64,
    /// Top noise contributors sorted descending: `(designator, pct_of_total_variance)`.
    pub top_contributors: Vec<(String, f64)>,
}

#[derive(Debug, Clone)]
pub struct FftResult {
    pub net_name: String,
    pub sample_rate_hz: f64,
    pub fft_points: usize,
    pub freqs_hz: Vec<f64>,
    /// Single-sided amplitude spectrum in dBV (`20*log10(V_peak)`).
    pub mag_dbv: Vec<f64>,
    pub fundamental_hz: f64,
    pub fundamental_v_peak: f64,
    /// Total Harmonic Distortion in percent (e.g., `10.0` = 10%).
    pub thd_pct: f64,
    /// Total Harmonic Distortion in dBc (`20*log10(THD)`).
    pub thd_db: f64,
    /// Spurious-Free Dynamic Range in dBc.
    pub sfdr_db: f64,
    /// Signal-to-Noise-and-Distortion ratio in dB.
    pub sinad_db: f64,
    /// Effective Number of Bits (`(SINAD - 1.76) / 6.02`).
    pub enob_bits: f64,
}

#[derive(Debug, Clone)]
pub struct ParamSweepPoint {
    pub param_value: f64,
    pub op_voltages: BTreeMap<String, f64>,
    pub ac_cutoff_hz: Option<f64>,
    pub ac_passband_db: Option<f64>,
    pub tran_summary: BTreeMap<String, f64>,
}

#[derive(Debug, Clone)]
pub struct ParamSweepResult {
    pub target: String,
    pub log_scale: bool,
    pub points: Vec<ParamSweepPoint>,
}

#[derive(Debug, Clone)]
pub struct SParamPoint {
    pub freq_hz: f64,
    pub s11: (f64, f64),
    pub s21: (f64, f64),
    pub s12: (f64, f64),
    pub s22: (f64, f64),
    pub return_loss_db: f64,
    pub insertion_loss_db: f64,
    pub vswr: f64,
    /// Rollett stability factor `K = (1 - |S11|^2 - |S22|^2 + |Δ|^2) / (2 |S12 S21|)`.
    pub rollett_k: f64,
    /// Stability determinant magnitude `|Δ| = |S11*S22 - S12*S21|`.
    pub delta_mag: f64,
}

#[derive(Debug, Clone)]
pub struct SParamResult {
    pub port1_net: String,
    pub port2_net: String,
    pub z0_ohm: f64,
    pub points: Vec<SParamPoint>,
    pub cutoff_3db_hz: Option<f64>,
    pub min_return_loss_db: f64,
    pub max_return_loss_db: f64,
    pub min_insertion_loss_db: f64,
    pub max_vswr: f64,
    /// Minimum Rollett K across the sweep (`K > 1` required for unconditional stability).
    pub min_rollett_k: f64,
    /// Maximum `|Δ|` across the sweep (`|Δ| < 1` required for unconditional stability).
    pub max_delta_mag: f64,
    /// `true` when unconditionally stable across the entire swept band (`K >= 1, |Δ| <= 1, |S11|,|S22| <= 1`).
    pub unconditionally_stable: bool,
    /// Transmission (`S21`) group delay `tau_g = -d(arg S21)/dw` in seconds.
    pub group_delay_s: Vec<f64>,
    pub group_delay_low_s: f64,
    pub group_delay_max_s: f64,
}

#[derive(Debug, Clone)]
pub struct CornerChannelStats {
    pub nominal: f64,
    pub wc_min: f64,
    pub wc_max: f64,
    pub rss_delta: f64,
    pub min_corner_desc: String,
    pub max_corner_desc: String,
}

#[derive(Debug, Clone)]
pub struct WorstCaseCornerResult {
    pub t_min_c: f64,
    pub t_max_c: f64,
    pub tol_pct: f64,
    pub param_count: usize,
    pub solves_count: usize,
    pub channels: BTreeMap<String, CornerChannelStats>,
    pub ac_cutoff_hz: Option<CornerChannelStats>,
}

#[derive(Debug, Clone)]
pub struct PdnPoint {
    pub freq_hz: f64,
    pub z_ohm: f64,
    pub phase_deg: f64,
}

#[derive(Debug, Clone)]
pub struct PdnResult {
    pub rail_net: String,
    pub z_target_ohm: f64,
    pub points: Vec<PdnPoint>,
    pub z_min_ohm: f64,
    pub f_min_hz: f64,
    pub z_max_ohm: f64,
    pub f_max_hz: f64,
    /// Detected anti-resonance peaks `(freq_hz, z_ohm)` sorted descending by impedance.
    pub anti_resonances: Vec<(f64, f64)>,
    pub exceeds_target: bool,
}

#[derive(Debug, Clone)]
pub struct ImpedanceResult {
    pub is_input: bool,
    pub node_net: String,
    pub points: Vec<PdnPoint>,
    pub z_low_ohm: f64,
    pub z_high_ohm: f64,
    pub z_min_ohm: f64,
    pub z_max_ohm: f64,
}

#[derive(Debug, Clone)]
pub struct PsrrPoint {
    pub freq_hz: f64,
    pub psrr_db: f64,
}

#[derive(Debug, Clone)]
pub struct PsrrResult {
    pub supply_net: String,
    pub output_net: String,
    pub min_db_spec: f64,
    pub points: Vec<PsrrPoint>,
    pub min_psrr_db: f64,
    pub f_min_psrr_hz: f64,
    pub max_psrr_db: f64,
    pub meets_spec: bool,
}

#[derive(Debug, Clone)]
pub struct SensitivityEntry {
    pub element: String,
    pub param: String,
    pub value: f64,
    /// Exact absolute sensitivity `dV_out / d(param)` (V per unit parameter).
    pub abs_sens: f64,
    /// Normalized relative sensitivity `(p / V_out) * (dV_out / dp)` (% change in V_out per 1% param change).
    pub rel_sens: f64,
}

#[derive(Debug, Clone)]
pub struct SensitivityResult {
    pub output_net: String,
    pub output_voltage_v: f64,
    /// Entries sorted descending by `|rel_sens|`.
    pub entries: Vec<SensitivityEntry>,
}

/// SPICE3 `.TF` small-signal DC transfer function result (`Av = dV_out/dV_in`, `Rin`, `Rout`).
#[derive(Debug, Clone)]
pub struct TransferFunctionResult {
    pub output_net: String,
    pub input_source: String,
    pub gain: f64,
    pub r_in_ohm: f64,
    pub r_out_ohm: f64,
}

#[derive(Debug, Clone)]
pub struct EfficiencyLossItem {
    pub designator: String,
    pub power_w: f64,
    pub loss_share_pct: f64,
}

#[derive(Debug, Clone)]
pub struct EfficiencyResult {
    pub input_source: String,
    pub load_part: String,
    pub p_in_w: f64,
    pub p_out_w: f64,
    pub p_loss_w: f64,
    pub efficiency_pct: f64,
    pub min_eff_pct: f64,
    pub output_v_avg: f64,
    pub output_ripple_pct: f64,
    pub meets_spec: bool,
    pub losses: Vec<EfficiencyLossItem>,
}

#[derive(Debug, Clone)]
pub struct EyeDiagramResult {
    pub input_source: String,
    pub output_net: String,
    pub bitrate_bps: f64,
    pub ui_s: f64,
    pub bits: usize,
    pub v_low: f64,
    pub v_high: f64,
    pub eye_height_v: f64,
    pub eye_height_pct: f64,
    pub eye_width_ui: f64,
    pub jitter_pp_ps: f64,
    pub min_eye_pct: f64,
    pub meets_spec: bool,
    /// Number of samples per folded 1.5-UI trace (`[-0.25 UI .. +1.25 UI]`).
    pub samples_per_trace: usize,
    /// Flat row-major folded traces (`n_traces * samples_per_trace`).
    pub folded_flat: Vec<f64>,
}

#[derive(Debug, Clone)]
pub struct InrushResult {
    pub source_name: String,
    pub i_peak_a: f64,
    pub t_peak_s: f64,
    pub i_steady_a: f64,
    pub surge_ratio: f64,
    pub i2t_a2s: f64,
    pub charge_c: f64,
    pub max_i_a: f64,
    pub max_i2t: Option<f64>,
    pub meets_spec: bool,
}

#[derive(Debug, Clone)]
pub struct PowerQualityResult {
    pub source_name: String,
    pub freq_hz: f64,
    pub v_rms: f64,
    pub i_rms: f64,
    pub real_power_w: f64,
    pub apparent_power_va: f64,
    pub reactive_power_var: f64,
    pub power_factor: f64,
    pub displacement_pf: f64,
    pub thd_i_pct: f64,
    pub min_pf: f64,
    pub max_thd_pct: f64,
    pub meets_spec: bool,
}

#[derive(Debug, Clone)]
pub struct ElectroThermalResult {
    pub iterations: usize,
    pub converged: bool,
    pub runaway: bool,
    pub runaway_limit_c: f64,
    pub initial_t_max_c: f64,
    pub final_t_max_c: f64,
    pub initial_total_power_w: f64,
    pub final_total_power_w: f64,
    pub max_delta_t_c: f64,
    pub t_history_c: Vec<f64>,
    pub part_temps_c: Vec<(String, f64)>,
}

#[derive(Debug, Clone)]
pub struct InductorSatReport {
    pub designator: String,
    pub i_peak_a: f64,
    pub i_min_a: f64,
    pub i_ripple_a: f64,
    pub i_sat_a: f64,
    pub sat_pct: f64,
    pub status: String,
}

#[derive(Debug, Clone, Default)]
pub struct SimReport {
    pub op: Option<OpResult>,
    pub dc_sweeps: Vec<DcSweepResult>,
    pub ac: Vec<AcResult>,
    pub transients: Vec<TransientResult>,
    pub temp_sweeps: Vec<TempSweepResult>,
    pub monte_carlo: Vec<MonteCarloResult>,
    pub noise: Vec<NoiseResult>,
    pub fft: Vec<FftResult>,
    pub param_sweeps: Vec<ParamSweepResult>,
    pub sparams: Vec<SParamResult>,
    pub worst_case_corners: Vec<WorstCaseCornerResult>,
    pub pdn: Vec<PdnResult>,
    pub impedances: Vec<ImpedanceResult>,
    pub psrr: Vec<PsrrResult>,
    pub sensitivity: Vec<SensitivityResult>,
    pub transfer_functions: Vec<TransferFunctionResult>,
    pub efficiency: Vec<EfficiencyResult>,
    pub eye: Vec<EyeDiagramResult>,
    pub inrush: Vec<InrushResult>,
    pub power_quality: Vec<PowerQualityResult>,
    pub electro_thermal: Option<ElectroThermalResult>,
    pub inductor_saturation: Vec<InductorSatReport>,
    pub assertions: Vec<AssertionOutcome>,
}

/// Compile a `Circuit` IR into a physical `SpiceNetlist`.
#[inline(never)]
pub(crate) fn compile_spice(circuit: &Circuit) -> Result<SpiceNetlist, String> {
    let mut net_to_node = crate::math::StrIdxMap::new();
    let mut node_names = vec!["GND".to_string()]; // index 0 = GND
    let mut next_node = 1usize;

    for net in &circuit.nets {
        let key = net.name.to_ascii_uppercase();
        if net.is_ground {
            net_to_node.insert(key, 0);
        } else {
            net_to_node.insert(key, next_node);
            node_names.push(net.name.clone());
            next_node += 1;
        }
    }

    let mut elements: Vec<SpiceElem> = Vec::new();
    let mut next_branch = 0usize;

    let pin_node = |part_idx: usize, pin_name: &str, net_map: &crate::math::StrIdxMap| -> Option<usize> {
        let part = &circuit.parts[part_idx];
        let (pin_idx, _) = part.spec.find_pin(pin_name)?;
        let net_idx = circuit.pin_net(part_idx, pin_idx)?;
        net_map.get(&circuit.nets[net_idx].name.to_ascii_uppercase()).copied()
    };

    for (p_idx, part) in circuit.parts.iter().enumerate() {
        let des = part.designator.clone();
        match part.spec.kind {
            PartKind::Resistor => {
                if let (Some(n1), Some(n2)) = (pin_node(p_idx, "1", &net_to_node), pin_node(p_idx, "2", &net_to_node)) {
                    let r = part.numeric_value.unwrap_or(1000.0).max(1e-6);
                    elements.push(SpiceElem::Resistor { name: des, part_idx: Some(p_idx), n1, n2, r });
                }
            }
            PartKind::Fuse => {
                if let (Some(n1), Some(n2)) = (pin_node(p_idx, "1", &net_to_node), pin_node(p_idx, "2", &net_to_node)) {
                    let r = part.param("r").unwrap_or(0.05).max(1e-4);
                    elements.push(SpiceElem::Resistor { name: des, part_idx: Some(p_idx), n1, n2, r });
                }
            }
            PartKind::Switch => {
                if let (Some(n1), Some(n2)) = (pin_node(p_idx, "1", &net_to_node), pin_node(p_idx, "2", &net_to_node)) {
                    let r = part.param("ron").unwrap_or(1e7);
                    elements.push(SpiceElem::Resistor { name: des, part_idx: Some(p_idx), n1, n2, r });
                }
            }
            PartKind::VSwitch => {
                if let (Some(n1), Some(n2), Some(n_cp)) = (
                    pin_node(p_idx, "IN", &net_to_node),
                    pin_node(p_idx, "OUT", &net_to_node),
                    pin_node(p_idx, "CTRL_P", &net_to_node),
                ) {
                    let n_cn = pin_node(p_idx, "CTRL_N", &net_to_node).unwrap_or(0);
                    let r_on = part.param("ron").or(part.param("r_on")).unwrap_or(0.05).max(1e-4);
                    let r_off = part.param("roff").or(part.param("r_off")).unwrap_or(1e6).max(r_on * 10.0);
                    let v_th = part.param("vth").or(part.param("v_th")).or(part.param("vt")).unwrap_or(2.5);
                    let v_hyst = part
                        .param("vhyst")
                        .or(part.param("v_hyst"))
                        .or(part.param("vh"))
                        .unwrap_or(0.2)
                        .abs()
                        .max(0.04);
                    elements.push(SpiceElem::VSwitch {
                        name: des,
                        part_idx: Some(p_idx),
                        n1,
                        n2,
                        n_cp,
                        n_cn,
                        r_on,
                        r_off,
                        v_th,
                        v_hyst,
                    });
                }
            }
            PartKind::Capacitor => {
                if let (Some(n1), Some(n2)) = (pin_node(p_idx, "1", &net_to_node), pin_node(p_idx, "2", &net_to_node)) {
                    let c = part.numeric_value.unwrap_or(100e-9).max(1e-15);
                    if let Some(esr) = part.param("esr")
                        && esr > 1e-6
                    {
                        let n_mid = next_node;
                        next_node += 1;
                        node_names.push(format!("__esr_{des}"));
                        elements.push(SpiceElem::Resistor {
                            name: format!("{des}_ESR"),
                            part_idx: Some(p_idx),
                            n1,
                            n2: n_mid,
                            r: esr,
                        });
                        elements.push(SpiceElem::Capacitor {
                            name: des,
                            part_idx: Some(p_idx),
                            n1: n_mid,
                            n2,
                            c,
                        });
                    } else {
                        elements.push(SpiceElem::Capacitor { name: des, part_idx: Some(p_idx), n1, n2, c });
                    }
                }
            }
            PartKind::Inductor => {
                if let (Some(n1), Some(n2)) = (pin_node(p_idx, "1", &net_to_node), pin_node(p_idx, "2", &net_to_node)) {
                    let l = part.numeric_value.unwrap_or(10e-6).max(1e-12);
                    let branch = next_branch;
                    next_branch += 1;
                    elements.push(SpiceElem::Inductor { name: des, part_idx: Some(p_idx), n1, n2, l, branch });
                }
            }
            PartKind::Diode | PartKind::Schottky | PartKind::Zener | PartKind::Led => {
                if let (Some(na), Some(nk)) = (pin_node(p_idx, "A", &net_to_node), pin_node(p_idx, "K", &net_to_node)) {
                    let (def_is, def_n, def_vz) = match part.spec.kind {
                        PartKind::Diode => (2.52e-9, 1.75, None),
                        PartKind::Schottky => (3.0e-5, 1.05, None),
                        PartKind::Zener => (2.52e-9, 1.75, Some(part.param("vz").or(part.numeric_value).unwrap_or(5.1))),
                        PartKind::Led => {
                            let vf = part.param("vf").unwrap_or_else(|| {
                                let v = part.value_str.to_ascii_lowercase();
                                if v.contains("blue") || v.contains("white") {
                                    3.0
                                } else if v.contains("green") {
                                    2.1
                                } else {
                                    1.9
                                }
                            });
                            let n_id = part.param("n").unwrap_or(2.0);
                            // Solve I_s so that I(vf) = 10 mA
                            let is_calc = 0.01 / ((vf / (n_id * VT)).exp() - 1.0).max(1.0);
                            (is_calc.max(1e-24), n_id, None)
                        }
                        _ => unreachable!(),
                    };
                    let is = part.param("is").unwrap_or(def_is);
                    let n_id = part.param("n").unwrap_or(def_n);
                    let vz = part.param("vz").or(def_vz);
                    let eg = match part.spec.kind {
                        PartKind::Schottky => 0.69,
                        PartKind::Led => 1.95,
                        _ => 1.11,
                    };
                    elements.push(SpiceElem::Diode {
                        name: des,
                        part_idx: Some(p_idx),
                        n_a: na,
                        n_k: nk,
                        is,
                        n_id,
                        eg,
                        vz,
                    });
                }
            }
            PartKind::Npn | PartKind::Pnp => {
                if let (Some(nc), Some(nb), Some(ne)) = (
                    pin_node(p_idx, "C", &net_to_node),
                    pin_node(p_idx, "B", &net_to_node),
                    pin_node(p_idx, "E", &net_to_node),
                ) {
                    elements.push(SpiceElem::Bjt {
                        name: des,
                        part_idx: Some(p_idx),
                        is_npn: part.spec.kind == PartKind::Npn,
                        n_c: nc,
                        n_b: nb,
                        n_e: ne,
                        is: part.param("is").unwrap_or(1e-14),
                        bf: part.param("beta").or(part.param("bf")).unwrap_or(100.0),
                        br: part.param("br").unwrap_or(2.0),
                    });
                }
            }
            PartKind::Nmos | PartKind::Pmos => {
                if let (Some(nd), Some(ng), Some(ns)) = (
                    pin_node(p_idx, "D", &net_to_node),
                    pin_node(p_idx, "G", &net_to_node),
                    pin_node(p_idx, "S", &net_to_node),
                ) {
                    let is_nmos = part.spec.kind == PartKind::Nmos;
                    elements.push(SpiceElem::Mosfet {
                        name: des,
                        part_idx: Some(p_idx),
                        is_nmos,
                        n_d: nd,
                        n_g: ng,
                        n_s: ns,
                        vth: part.param("vth").unwrap_or(if is_nmos { 1.5 } else { -1.5 }),
                        kp: part.param("kp").unwrap_or(0.05),
                        lambda: part.param("lambda").unwrap_or(0.02),
                    });
                }
            }
            PartKind::OpAmp => {
                if let (Some(np), Some(nm), Some(no)) = (
                    pin_node(p_idx, "INP", &net_to_node),
                    pin_node(p_idx, "INM", &net_to_node),
                    pin_node(p_idx, "OUT", &net_to_node),
                ) {
                    let n_vcc = pin_node(p_idx, "VCC", &net_to_node);
                    let n_vee = pin_node(p_idx, "VEE", &net_to_node);
                    let n_int = next_node;
                    next_node += 1;
                    node_names.push(format!("__opamp_int_{des}"));
                    elements.push(SpiceElem::OpAmp {
                        name: des,
                        part_idx: Some(p_idx),
                        n_inp: np,
                        n_inm: nm,
                        n_out: no,
                        n_vcc,
                        n_vee,
                        n_int,
                        aol: part.param("aol").unwrap_or(1e5),
                        gbw: part.param("gbw").unwrap_or(3e6),
                        r_out: part.param("rout").unwrap_or(50.0),
                        en_v_rt_hz: part.param("en").unwrap_or(8e-9),
                        in_a_rt_hz: part.param("in_noise").unwrap_or(1e-15),
                        fc_noise_hz: part.param("fc_noise").unwrap_or(10.0),
                    });
                }
            }
            PartKind::Ldo => {
                if let (Some(ni), Some(no), Some(ng)) = (
                    pin_node(p_idx, "IN", &net_to_node),
                    pin_node(p_idx, "OUT", &net_to_node),
                    pin_node(p_idx, "GND", &net_to_node),
                ) {
                    let n_en = pin_node(p_idx, "EN", &net_to_node);
                    let v_ref = part.param("vout").unwrap_or_else(|| {
                        if part.value_str.contains("5.0") || part.value_str.contains("5V") {
                            5.0
                        } else if part.value_str.contains("1.8") {
                            1.8
                        } else {
                            3.3
                        }
                    });
                    elements.push(SpiceElem::Ldo {
                        name: des,
                        part_idx: Some(p_idx),
                        n_in: ni,
                        n_out: no,
                        n_gnd: ng,
                        n_en,
                        v_ref,
                        v_drop: part.param("vdrop").unwrap_or(1.1),
                        iq: part.param("iq").unwrap_or(5e-3),
                        r_out: part.param("rout").unwrap_or(0.08),
                    });
                }
            }
            PartKind::Timer555 => {
                if let (Some(ng), Some(nt), Some(no), Some(nr), Some(nc), Some(nth), Some(nd), Some(nv)) = (
                    pin_node(p_idx, "GND", &net_to_node),
                    pin_node(p_idx, "TRIG", &net_to_node),
                    pin_node(p_idx, "OUT", &net_to_node),
                    pin_node(p_idx, "RST", &net_to_node),
                    pin_node(p_idx, "CV", &net_to_node),
                    pin_node(p_idx, "THRES", &net_to_node),
                    pin_node(p_idx, "DIS", &net_to_node),
                    pin_node(p_idx, "VCC", &net_to_node),
                ) {
                    elements.push(SpiceElem::Timer555 {
                        name: des,
                        part_idx: Some(p_idx),
                        n_gnd: ng,
                        n_trig: nt,
                        n_out: no,
                        n_rst: nr,
                        n_cv: nc,
                        n_thres: nth,
                        n_dis: nd,
                        n_vcc: nv,
                    });
                }
            }
            PartKind::Mcu => {
                // Model realistic MCU active supply load + GPIO LED drive if connected
                if let (Some(nv), Some(ng)) = (
                    pin_node(p_idx, "VDD", &net_to_node),
                    pin_node(p_idx, "GND", &net_to_node),
                ) {
                    let i_active = part.param("iactive").unwrap_or(0.025); // 25 mA active MCU draw
                    let r_eq = (3.3 / i_active).max(10.0);
                    elements.push(SpiceElem::Resistor {
                        name: format!("{des}_CORE"),
                        part_idx: Some(p_idx),
                        n1: nv,
                        n2: ng,
                        r: r_eq,
                    });
                    // Drive status LED GPIO pin high (to VDD through 30 Ohm output driver) when connected
                    if let Some(n_led) = pin_node(p_idx, "LED_IO", &net_to_node) {
                        elements.push(SpiceElem::Resistor {
                            name: format!("{des}_LED_DRV"),
                            part_idx: None,
                            n1: nv,
                            n2: n_led,
                            r: 30.0,
                        });
                    }
                }
            }
            PartKind::Sensor => {
                if let (Some(nv), Some(ng)) = (
                    pin_node(p_idx, "VDD", &net_to_node),
                    pin_node(p_idx, "GND", &net_to_node),
                ) {
                    let i_sens = part.param("iactive").unwrap_or(1e-3);
                    let r_eq = (3.3 / i_sens).max(100.0);
                    elements.push(SpiceElem::Resistor {
                        name: format!("{des}_CORE"),
                        part_idx: Some(p_idx),
                        n1: nv,
                        n2: ng,
                        r: r_eq,
                    });
                }
            }
            PartKind::Crystal => {
                // High-Q equivalent shunt capacitance between X1 and X2
                if let (Some(nx1), Some(nx2)) = (
                    pin_node(p_idx, "X1", &net_to_node),
                    pin_node(p_idx, "X2", &net_to_node),
                ) {
                    elements.push(SpiceElem::Capacitor {
                        name: format!("{des}_C0"),
                        part_idx: Some(p_idx),
                        n1: nx1,
                        n2: nx2,
                        c: 5e-12,
                    });
                }
            }
            PartKind::Connector | PartKind::TestPoint => {}
        }
    }

    // Independent excitation sources from `sim { ... }`
    for src in &circuit.sim.sources {
        let Some(&n_pos) = net_to_node.get(&src.pos_net.to_ascii_uppercase()) else {
            return Err(format!("source '{}' references unknown net '{}'", src.name, src.pos_net));
        };
        let Some(&n_neg) = net_to_node.get(&src.neg_net.to_ascii_uppercase()) else {
            return Err(format!("source '{}' references unknown net '{}'", src.name, src.neg_net));
        };
        match src.kind {
            SourceKind::Voltage => {
                let branch = next_branch;
                next_branch += 1;
                elements.push(SpiceElem::VSource {
                    name: src.name.clone(),
                    n_pos,
                    n_neg,
                    waveform: src.waveform.clone(),
                    branch,
                });
            }
            SourceKind::Current => {
                elements.push(SpiceElem::ISource {
                    name: src.name.clone(),
                    n_pos,
                    n_neg,
                    waveform: src.waveform.clone(),
                });
            }
        }
    }

    // Resolve mutual inductance couplings (`couple K1 L1 L2 k=0.98`)
    let mut ind_lookup: Vec<(String, usize, usize, f64)> = Vec::new();
    let mut ind_ord = 0usize;
    for elem in &elements {
        if let SpiceElem::Inductor { name, l, branch, .. } = elem {
            ind_lookup.push((name.to_ascii_uppercase(), ind_ord, *branch, *l));
            ind_ord += 1;
        }
    }
    for cpl in &circuit.sim.couplings {
        let Some(&(_, l1_idx, b1, l1_val)) = ind_lookup
            .iter()
            .find(|(n, _, _, _)| n.eq_ignore_ascii_case(&cpl.l1))
        else {
            return Err(format!(
                "coupling '{}' references unknown inductor '{}'",
                cpl.name, cpl.l1
            ));
        };
        let Some(&(_, l2_idx, b2, l2_val)) = ind_lookup
            .iter()
            .find(|(n, _, _, _)| n.eq_ignore_ascii_case(&cpl.l2))
        else {
            return Err(format!(
                "coupling '{}' references unknown inductor '{}'",
                cpl.name, cpl.l2
            ));
        };
        if l1_idx == l2_idx {
            return Err(format!(
                "coupling '{}' cannot couple inductor '{}' to itself",
                cpl.name, cpl.l1
            ));
        }
        let m = cpl.k.clamp(-0.9999, 0.9999) * (l1_val * l2_val).sqrt();
        elements.push(SpiceElem::MutualInductance {
            name: cpl.name.clone(),
            l1_idx,
            l2_idx,
            branch1: b1,
            branch2: b2,
            m,
        });
    }

    // Resolve lossless 2-port transmission lines (`tline T1 (IN, OUT) z0=50 td=2ns`)
    net_to_node.get_or_insert("GND".to_string(), 0);
    for tl in &circuit.sim.tlines {
        let lookup = |net: &str| -> Result<usize, String> {
            net_to_node
                .get(&net.to_ascii_uppercase())
                .copied()
                .ok_or_else(|| format!("tline '{}' references unknown net '{net}'", tl.name))
        };
        elements.push(SpiceElem::TLine {
            name: tl.name.clone(),
            n1p: lookup(&tl.port1_pos)?,
            n1n: lookup(&tl.port1_neg)?,
            n2p: lookup(&tl.port2_pos)?,
            n2n: lookup(&tl.port2_neg)?,
            z0: tl.z0_ohm.max(1.0),
            td: tl.td_s.max(1e-12),
            loss_db: tl.loss_db.max(0.0),
        });
    }

    // Resolve linear controlled sources (`vcvs` E / `vccs` G)
    for cs in &circuit.sim.controlled_sources {
        let lookup = |net: &str| -> Result<usize, String> {
            net_to_node
                .get(&net.to_ascii_uppercase())
                .copied()
                .ok_or_else(|| format!("controlled source '{}' references unknown net '{net}'", cs.name))
        };
        let (n_op, n_on, n_cp, n_cn) = (
            lookup(&cs.out_pos)?,
            lookup(&cs.out_neg)?,
            lookup(&cs.ctrl_pos)?,
            lookup(&cs.ctrl_neg)?,
        );
        if cs.is_vcvs {
            let branch = next_branch;
            next_branch += 1;
            elements.push(SpiceElem::Vcvs {
                name: cs.name.clone(),
                n_op,
                n_on,
                n_cp,
                n_cn,
                gain: cs.gain,
                branch,
            });
        } else {
            elements.push(SpiceElem::Vccs {
                name: cs.name.clone(),
                n_op,
                n_on,
                n_cp,
                n_cn,
                gm: cs.gain,
            });
        }
    }

    // Resolve current-controlled sources (`cccs` F / `ccvs` H referencing a VSource branch current)
    if !circuit.sim.current_controlled_sources.is_empty() {
        let mut vsrc_branches = crate::math::StrIdxMap::new();
        for elem in &elements {
            if let SpiceElem::VSource { name, branch, .. } = elem {
                vsrc_branches.insert(name.to_ascii_uppercase(), *branch);
            }
        }
        for ccs in &circuit.sim.current_controlled_sources {
            let lookup = |net: &str| -> Result<usize, String> {
                net_to_node
                    .get(&net.to_ascii_uppercase())
                    .copied()
                    .ok_or_else(|| format!("controlled source '{}' references unknown net '{net}'", ccs.name))
            };
            let key = ccs.ctrl_source.to_ascii_uppercase();
            let ctrl_branch = vsrc_branches
                .get(&key)
                .or_else(|| vsrc_branches.get(&format!("V_{key}")))
                .copied()
                .ok_or_else(|| {
                    format!(
                        "controlled source '{}' references unknown control VSource '{}'",
                        ccs.name, ccs.ctrl_source
                    )
                })?;
            let (n_op, n_on) = (lookup(&ccs.out_pos)?, lookup(&ccs.out_neg)?);
            if ccs.is_ccvs {
                let branch = next_branch;
                next_branch += 1;
                elements.push(SpiceElem::Ccvs {
                    name: ccs.name.clone(),
                    n_op,
                    n_on,
                    ctrl_branch,
                    rm: ccs.gain,
                    branch,
                });
            } else {
                elements.push(SpiceElem::Cccs {
                    name: ccs.name.clone(),
                    n_op,
                    n_on,
                    ctrl_branch,
                    gain: ccs.gain,
                });
            }
        }
    }

    Ok(SpiceNetlist {
        num_nodes: next_node - 1,
        num_branches: next_branch,
        net_to_node,
        node_names,
        temp_c: T_NOM_K - 273.15,
        part_temps_c: Vec::new(),
        elements,
    })
}

/// Produce a temperature-scaled copy of `base` using per-part local temperatures `part_temps_c` (°C).
/// Returns `(netlist, hit_ntc_floor)` where `hit_ntc_floor` flags extreme negative-TC collapse.
#[inline(never)]
pub(crate) fn netlist_at_part_temps(
    base: &SpiceNetlist,
    circuit: &Circuit,
    part_temps_c: &[f64],
) -> (SpiceNetlist, bool) {
    let mut nl = base.clone();
    nl.part_temps_c = part_temps_c.to_vec();
    let mut hit_ntc_floor = false;
    let temp_of = |part_idx: Option<usize>| -> f64 {
        part_idx
            .and_then(|i| part_temps_c.get(i).copied())
            .unwrap_or(T_NOM_C)
    };
    for elem in &mut nl.elements {
        match elem {
            SpiceElem::Resistor { part_idx, r, .. } => {
                let dt = temp_of(*part_idx) - T_NOM_C;
                let p = part_idx.and_then(|idx| circuit.parts.get(idx));
                let tc1 = p.and_then(|p| p.param("tc1")).unwrap_or(100e-6);
                let tc2 = p.and_then(|p| p.param("tc2")).unwrap_or(0.0);
                let factor = 1.0 + tc1 * dt + tc2 * dt * dt;
                if factor <= 0.05 {
                    hit_ntc_floor = true;
                }
                *r = (*r * factor.max(0.05)).max(1e-6);
            }
            SpiceElem::Capacitor { part_idx, c, .. } => {
                let dt = temp_of(*part_idx) - T_NOM_C;
                let p = part_idx.and_then(|idx| circuit.parts.get(idx));
                let tc1 = p.and_then(|p| p.param("tc1").or_else(|| p.param("tcc"))).unwrap_or(0.0);
                let tc2 = p.and_then(|p| p.param("tc2")).unwrap_or(0.0);
                if tc1 != 0.0 || tc2 != 0.0 {
                    *c = (*c * (1.0 + tc1 * dt + tc2 * dt * dt).max(0.05)).max(1e-15);
                }
            }
            SpiceElem::Diode { part_idx, is, n_id, eg, .. } => {
                *is = scale_is_for_temp(*is, *n_id, *eg, temp_of(*part_idx));
            }
            SpiceElem::Bjt { part_idx, is, bf, .. } => {
                let tc = temp_of(*part_idx);
                *is = scale_is_for_temp(*is, 1.0, 1.11, tc);
                *bf = (*bf * (1.0 + 0.005 * (tc - T_NOM_C))).clamp(5.0, 2000.0);
            }
            SpiceElem::Ldo { part_idx, v_ref, .. } => {
                let dt = temp_of(*part_idx) - T_NOM_C;
                let p = part_idx.and_then(|idx| circuit.parts.get(idx));
                let tc1 = p.and_then(|p| p.param("tc1")).unwrap_or(50e-6);
                let tc2 = p.and_then(|p| p.param("tc2")).unwrap_or(0.0);
                *v_ref *= 1.0 + tc1 * dt + tc2 * dt * dt;
            }
            _ => {}
        }
    }
    (nl, hit_ntc_floor)
}

/// Produce a temperature-scaled copy of `base` at operating temperature `temp_c` (°C).
pub(crate) fn netlist_at_temp(base: &SpiceNetlist, circuit: &Circuit, temp_c: f64) -> SpiceNetlist {
    let dt = temp_c - T_NOM_C;
    let mut nl = base.clone();
    nl.temp_c = temp_c;
    nl.part_temps_c.clear();
    for elem in &mut nl.elements {
        match elem {
            SpiceElem::Resistor { part_idx, r, .. } => {
                let p = part_idx.and_then(|idx| circuit.parts.get(idx));
                let tc1 = p.and_then(|p| p.param("tc1")).unwrap_or(100e-6);
                let tc2 = p.and_then(|p| p.param("tc2")).unwrap_or(0.0);
                *r = (*r * (1.0 + tc1 * dt + tc2 * dt * dt)).max(1e-6);
            }
            SpiceElem::Capacitor { part_idx, c, .. } => {
                let p = part_idx.and_then(|idx| circuit.parts.get(idx));
                let tc1 = p.and_then(|p| p.param("tc1").or_else(|| p.param("tcc"))).unwrap_or(0.0);
                let tc2 = p.and_then(|p| p.param("tc2")).unwrap_or(0.0);
                if tc1 != 0.0 || tc2 != 0.0 {
                    *c = (*c * (1.0 + tc1 * dt + tc2 * dt * dt)).max(1e-15);
                }
            }
            SpiceElem::Diode { is, n_id, eg, .. } => {
                *is = scale_is_for_temp(*is, *n_id, *eg, temp_c);
            }
            SpiceElem::Bjt { is, bf, .. } => {
                *is = scale_is_for_temp(*is, 1.0, 1.11, temp_c);
                *bf = (*bf * (1.0 + 0.005 * dt)).clamp(5.0, 2000.0);
            }
            SpiceElem::Ldo { part_idx, v_ref, .. } => {
                let p = part_idx.and_then(|idx| circuit.parts.get(idx));
                let tc1 = p.and_then(|p| p.param("tc1")).unwrap_or(50e-6);
                let tc2 = p.and_then(|p| p.param("tc2")).unwrap_or(0.0);
                *v_ref *= 1.0 + tc1 * dt + tc2 * dt * dt;
            }
            _ => {}
        }
    }
    nl
}

/// SPICE3 `pnjlim`: logarithmic voltage step limiter preventing Newton-Raphson overflow on PN junctions.
#[inline]
pub(crate) fn pnjlim(v_new: f64, v_old: f64, vt: f64, v_crit: f64) -> f64 {
    if v_new > v_crit && (v_new - v_old).abs() > 2.0 * vt {
        if v_old > 0.0 {
            let arg = 1.0 + (v_new - v_old) / vt;
            if arg > 0.0 {
                (v_old + vt * arg.ln()).max(v_crit * 0.85)
            } else {
                v_crit
            }
        } else {
            v_crit.min(v_new)
        }
    } else if v_new < -100.0 {
        -100.0
    } else {
        v_new
    }
}

#[inline(never)]
fn add_at(a: &mut [f64], idx: usize, v: f64) {
    if let Some(cell) = a.get_mut(idx) {
        *cell += v;
    }
}

#[inline(never)]
fn node_v(x: &[f64], node: usize) -> f64 {
    if node == 0 { 0.0 } else { x.get(node - 1).copied().unwrap_or(0.0) }
}

#[inline(never)]
fn stamp_g(a: &mut [f64], dim: usize, n1: usize, n2: usize, g: f64) {
    if n1 > 0 { add_at(a, (n1 - 1) * dim + (n1 - 1), g); }
    if n2 > 0 { add_at(a, (n2 - 1) * dim + (n2 - 1), g); }
    if n1 > 0 && n2 > 0 {
        add_at(a, (n1 - 1) * dim + (n2 - 1), -g);
        add_at(a, (n2 - 1) * dim + (n1 - 1), -g);
    }
}

#[inline(never)]
fn stamp_vccs(a: &mut [f64], dim: usize, out_p: usize, out_n: usize, ctrl_p: usize, ctrl_n: usize, gm: f64) {
    if out_p > 0 {
        if ctrl_p > 0 { add_at(a, (out_p - 1) * dim + (ctrl_p - 1), gm); }
        if ctrl_n > 0 { add_at(a, (out_p - 1) * dim + (ctrl_n - 1), -gm); }
    }
    if out_n > 0 {
        if ctrl_p > 0 { add_at(a, (out_n - 1) * dim + (ctrl_p - 1), -gm); }
        if ctrl_n > 0 { add_at(a, (out_n - 1) * dim + (ctrl_n - 1), gm); }
    }
}

#[inline(never)]
fn stamp_rhs(b: &mut [f64], n_pos: usize, n_neg: usize, current_from_pos_to_neg: f64) {
    if n_pos > 0 {
        add_at(b, n_pos - 1, -current_from_pos_to_neg);
    }
    if n_neg > 0 {
        add_at(b, n_neg - 1, current_from_pos_to_neg);
    }
}

/// Evaluate diode current `I(vd)` and dynamic conductance `dI/dvd` at thermal voltage `vt`.
pub(crate) fn diode_iv_vt(vd: f64, is: f64, n_id: f64, vz: Option<f64>, vt: f64) -> (f64, f64) {
    const EXP_LIMIT: f64 = 65.0;
    let nvt = n_id * vt;
    let arg = vd / nvt;
    let (id_fwd, gd_fwd) = if arg > EXP_LIMIT {
        let e = EXP_LIMIT.exp();
        let val = is * (e * (1.0 + (arg - EXP_LIMIT)) - 1.0);
        let deriv = (is / nvt) * e;
        (val, deriv)
    } else if arg < -80.0 {
        (-is, 0.0)
    } else {
        let e = arg.exp();
        (is * (e - 1.0), (is / nvt) * e)
    };
    let mut id = id_fwd + GMIN_DEFAULT * vd;
    let mut gd = gd_fwd + GMIN_DEFAULT;

    if let Some(v_zener) = vz {
        let rev_arg = -(vd + v_zener) / (1.5 * vt);
        let ibv = 1e-3;
        if rev_arg > 45.0 {
            let er = 45.0_f64.exp();
            id -= ibv * er * (1.0 + (rev_arg - 45.0));
            gd += (ibv / (1.5 * vt)) * er;
        } else if rev_arg > -80.0 {
            let er = rev_arg.exp();
            id -= ibv * er;
            gd += (ibv / (1.5 * vt)) * er;
        }
    }
    (id, gd)
}

/// Evaluate diode current `I(vd)` and dynamic conductance `dI/dvd` at nominal 300 K.
pub(crate) fn diode_iv(vd: f64, is: f64, n_id: f64, vz: Option<f64>) -> (f64, f64) {
    diode_iv_vt(vd, is, n_id, vz, VT)
}

/// Smooth soft-minimum `min(a, b)` with smoothness parameter `k` (V), continuously differentiable.
pub(crate) fn smooth_min(a: f64, b: f64, k: f64) -> (f64, f64, f64) {
    // smin(a, b) = -k * ln(exp(-a/k) + exp(-b/k)) = min(a, b) - k * ln(1 + exp(-|a - b| / k))
    let diff = (a - b) / k;
    let abs_d = diff.abs();
    let m = if abs_d > 35.0 {
        a.min(b)
    } else {
        a.min(b) - k * (1.0 + (-abs_d).exp()).ln()
    };
    let sig = 1.0 / (1.0 + (-diff).clamp(-40.0, 40.0).exp());
    (m, 1.0 - sig, sig)
}

/// Smooth ReLU `max(0, x)` with smoothness `k` (V).
pub(crate) fn smooth_pos(x: f64, k: f64) -> (f64, f64) {
    let u = x / k;
    let abs_u = u.abs();
    let val = if abs_u > 35.0 {
        x.max(0.0)
    } else {
        x.max(0.0) + k * (1.0 + (-abs_u).exp()).ln()
    };
    let deriv = 1.0 / (1.0 + (-u).clamp(-40.0, 40.0).exp());
    (val, deriv)
}

/// Evaluate smooth voltage-controlled switch conductance `g(v_c)` and derivative `dg/dv_c`.
/// Uses C^infinity log-conductance logistic interpolation between `1/r_off` and `1/r_on`
/// so Newton-Raphson converges quadratically without switching chatter.
pub(crate) fn vswitch_eval(v_ctrl: f64, r_on: f64, r_off: f64, v_th: f64, v_hyst: f64) -> (f64, f64) {
    let g_on = 1.0 / r_on.max(1e-4);
    let g_off = 1.0 / r_off.max(r_on.max(1e-4) * 10.0);
    let ln_on = g_on.ln();
    let ln_off = g_off.ln();
    let half_w = (v_hyst * 0.5).max(0.02);
    let u = ((v_ctrl - v_th) / half_w).clamp(-35.0, 35.0);
    let sig = 1.0 / (1.0 + (-u).exp());
    let dsig_dv = sig * (1.0 - sig) / half_w;
    let g = (ln_off + sig * (ln_on - ln_off)).exp();
    let dg_dvc = g * (ln_on - ln_off) * dsig_dv;
    (g, dg_dvc)
}

/// Evaluate LDO target voltage and derivatives wrt `v_in` and optional `v_en`.
pub(crate) fn ldo_reg_eval(
    v_in: f64,
    v_en: Option<f64>,
    v_ref: f64,
    v_drop: f64,
) -> (f64, f64, f64) {
    let (avail, davail_dvin) = smooth_pos(v_in - v_drop, 0.08);
    let (raw_reg, _, draw_davail) = smooth_min(v_ref, avail, 0.06);
    let draw_dvin = draw_davail * davail_dvin;
    if let Some(ve) = v_en {
        let u = ((ve - 1.2) / 0.1).clamp(-40.0, 40.0);
        let en = 1.0 / (1.0 + (-u).exp());
        let den_dve = en * (1.0 - en) / 0.1;
        (raw_reg * en, draw_dvin * en, raw_reg * den_dve)
    } else {
        (raw_reg, draw_dvin, 0.0)
    }
}

/// Solve DC operating point (with optional voltage-source override and source scaling factor).
#[inline(never)]
pub(crate) fn solve_dc_point(
    netlist: &SpiceNetlist,
    source_override: Option<(&str, f64)>,
    initial_guess: Option<&[f64]>,
) -> Result<(Vec<f64>, usize), String> {
    // 1. Direct Newton-Raphson with standard Gmin
    if let Ok(res) = solve_nr_dc(netlist, source_override, 1.0, GMIN_DEFAULT, initial_guess) {
        return Ok(res);
    }
    // 2. Gmin stepping fallback (1e-4 -> 1e-12)
    let mut guess = vec![0.0_f64; netlist.dim()];
    let mut total_iters = 0usize;
    let mut ok_gmin = true;
    for exp in [1e-4, 1e-6, 1e-8, 1e-10, GMIN_DEFAULT] {
        match solve_nr_dc(netlist, source_override, 1.0, exp, Some(&guess)) {
            Ok((sol, it)) => {
                guess = sol;
                total_iters += it;
            }
            Err(_) => {
                ok_gmin = false;
                break;
            }
        }
    }
    if ok_gmin {
        return Ok((guess, total_iters));
    }
    // 3. Source stepping fallback (ramp sources 0.1 -> 1.0)
    guess.fill(0.0);
    total_iters = 0;
    for step in 1..=10 {
        let alpha = (step as f64) / 10.0;
        let (sol, it) = solve_nr_dc(netlist, source_override, alpha, GMIN_DEFAULT, Some(&guess))?;
        guess = sol;
        total_iters += it;
    }
    Ok((guess, total_iters))
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn assemble_dc_system(
    netlist: &SpiceNetlist,
    x: &[f64],
    source_override: Option<(&str, f64)>,
    source_scale: f64,
    gmin: f64,
    vt: f64,
    use_pnjlim: bool,
    iter: usize,
    junc_prev: &mut Vec<f64>,
) -> (Vec<f64>, Vec<f64>, bool) {
    let dim = netlist.dim();
    let mut a = vec![0.0_f64; dim * dim];
    let mut b = vec![0.0_f64; dim];

    for n in 1..=netlist.num_nodes {
        a[(n - 1) * dim + (n - 1)] += gmin;
    }

    let mut j_idx = 0usize;
    let mut noncon = false;
    let bjt_iter = if use_pnjlim { iter } else { usize::MAX };
    for elem in &netlist.elements {
        match elem {
            SpiceElem::Resistor { n1, n2, r, .. } => {
                stamp_g(&mut a, dim, *n1, *n2, 1.0 / *r);
            }
            SpiceElem::Capacitor { n1, n2, .. } => {
                stamp_g(&mut a, dim, *n1, *n2, gmin);
            }
            SpiceElem::Inductor { n1, n2, branch, .. } => {
                let row = netlist.num_nodes + *branch;
                if *n1 > 0 {
                    a[(*n1 - 1) * dim + row] += 1.0;
                    a[row * dim + (*n1 - 1)] += 1.0;
                }
                if *n2 > 0 {
                    a[(*n2 - 1) * dim + row] -= 1.0;
                    a[row * dim + (*n2 - 1)] -= 1.0;
                }
                a[row * dim + row] -= 1e-6;
            }
            SpiceElem::MutualInductance { .. } => {}
            SpiceElem::TLine { n1p, n1n, n2p, n2n, .. } => {
                stamp_g(&mut a, dim, *n1p, *n2p, 1e3);
                if n1n != n2n {
                    stamp_g(&mut a, dim, *n1n, *n2n, 1e3);
                }
            }
            SpiceElem::Vcvs { n_op, n_on, n_cp, n_cn, gain, branch, .. } => {
                stamp_vcvs_mna(&mut a, dim, netlist.num_nodes + *branch, *n_op, *n_on, *n_cp, *n_cn, *gain);
            }
            SpiceElem::Vccs { n_op, n_on, n_cp, n_cn, gm, .. } => {
                stamp_vccs(&mut a, dim, *n_op, *n_on, *n_cp, *n_cn, *gm);
            }
            SpiceElem::Cccs { n_op, n_on, ctrl_branch, gain, .. } => {
                stamp_cccs_mna(&mut a, dim, netlist.num_nodes + *ctrl_branch, *n_op, *n_on, *gain);
            }
            SpiceElem::Ccvs { n_op, n_on, ctrl_branch, rm, branch, .. } => {
                stamp_ccvs_mna(&mut a, dim, netlist.num_nodes + *branch, netlist.num_nodes + *ctrl_branch, *n_op, *n_on, *rm);
            }
            SpiceElem::VSource { name, n_pos, n_neg, waveform, branch } => {
                let row = netlist.num_nodes + *branch;
                if *n_pos > 0 {
                    a[(*n_pos - 1) * dim + row] += 1.0;
                    a[row * dim + (*n_pos - 1)] += 1.0;
                }
                if *n_neg > 0 {
                    a[(*n_neg - 1) * dim + row] -= 1.0;
                    a[row * dim + (*n_neg - 1)] -= 1.0;
                }
                let v_dc = match source_override {
                    Some((sname, val)) if sname.eq_ignore_ascii_case(name) => val,
                    _ => waveform.dc_value(),
                };
                b[row] = v_dc * source_scale;
            }
            SpiceElem::ISource { name, n_pos, n_neg, waveform } => {
                let i_dc = match source_override {
                    Some((sname, val)) if sname.eq_ignore_ascii_case(name) => val,
                    _ => waveform.dc_value(),
                };
                stamp_rhs(&mut b, *n_pos, *n_neg, i_dc * source_scale);
            }
            SpiceElem::Diode { part_idx, n_a, n_k, is, n_id, vz, .. } => {
                let d_vt = part_idx
                    .and_then(|i| netlist.part_temps_c.get(i).copied())
                    .map(thermal_voltage)
                    .unwrap_or(vt);
                let vd_raw = node_v(x, *n_a) - node_v(x, *n_k);
                let vd = if !use_pnjlim {
                    vd_raw
                } else {
                    let nvt = *n_id * d_vt;
                    let vcrit = nvt * (nvt / (std::f64::consts::SQRT_2 * (*is).max(1e-30))).max(1.0).ln();
                    let v = if iter == 0 {
                        vd_raw.clamp(-1.0, vcrit.min(1.6))
                    } else {
                        pnjlim(vd_raw, junc_prev[j_idx], nvt, vcrit)
                    };
                    if (v - vd_raw).abs() > 1e-5 {
                        noncon = true;
                    }
                    if j_idx == junc_prev.len() {
                        junc_prev.push(v);
                    } else {
                        junc_prev[j_idx] = v;
                    }
                    j_idx += 1;
                    v
                };
                let (id, gd) = diode_iv_vt(vd, *is, *n_id, *vz, d_vt);
                let ieq = id - gd * vd;
                stamp_g(&mut a, dim, *n_a, *n_k, gd);
                stamp_rhs(&mut b, *n_a, *n_k, ieq);
            }
            SpiceElem::Bjt { part_idx, is_npn, n_c, n_b, n_e, is, bf, br, .. } => {
                let b_vt = part_idx
                    .and_then(|i| netlist.part_temps_c.get(i).copied())
                    .map(thermal_voltage)
                    .unwrap_or(vt);
                stamp_bjt_mna(
                    &mut a, &mut b, dim, x, junc_prev, &mut j_idx, &mut noncon,
                    bjt_iter, b_vt, gmin, *is_npn, *n_c, *n_b, *n_e, *is, *bf, *br,
                );
            }
            SpiceElem::Mosfet { is_nmos, n_d, n_g, n_s, vth, kp, lambda, .. } => {
                stamp_mosfet_mna(&mut a, &mut b, dim, x, gmin, *is_nmos, *n_d, *n_g, *n_s, *vth, *kp, *lambda);
            }
            SpiceElem::OpAmp { n_inp, n_inm, n_out, n_vcc, n_vee, n_int, aol, r_out, .. } => {
                stamp_opamp_dc(&mut a, &mut b, dim, x, *n_inp, *n_inm, *n_out, *n_vcc, *n_vee, *n_int, *aol, *r_out);
            }
            SpiceElem::Ldo { n_in, n_out, n_gnd, n_en, v_ref, v_drop, iq, r_out, .. } => {
                stamp_ldo(&mut a, &mut b, dim, x, *n_in, *n_out, *n_gnd, *n_en, *v_ref, *v_drop, *iq, *r_out);
            }
            SpiceElem::Timer555 { n_gnd, n_out, n_cv, n_vcc, .. } => {
                stamp_g(&mut a, dim, *n_vcc, *n_cv, 1.0 / 5000.0);
                stamp_g(&mut a, dim, *n_cv, *n_gnd, 1.0 / 10_000.0);
                stamp_g(&mut a, dim, *n_out, *n_gnd, 1.0 / 1000.0);
            }
            SpiceElem::VSwitch { n1, n2, n_cp, n_cn, r_on, r_off, v_th, v_hyst, .. } => {
                stamp_vswitch_mna(&mut a, &mut b, dim, x, *n1, *n2, *n_cp, *n_cn, *r_on, *r_off, *v_th, *v_hyst);
            }
        }
    }
    (a, b, noncon)
}

#[inline(never)]
fn solve_nr_dc(
    netlist: &SpiceNetlist,
    source_override: Option<(&str, f64)>,
    source_scale: f64,
    gmin: f64,
    initial_guess: Option<&[f64]>,
) -> Result<(Vec<f64>, usize), String> {
    let dim = netlist.dim();
    if dim == 0 {
        return Ok((Vec::new(), 0));
    }
    let mut x = match initial_guess {
        Some(g) if g.len() == dim => g.to_vec(),
        _ => vec![0.0_f64; dim],
    };

    let mut junc_prev: Vec<f64> = Vec::new();
    let max_iters = 120usize;
    let vt = thermal_voltage(netlist.temp_c);

    for iter in 0..max_iters {
        let (a, b, noncon) = assemble_dc_system(
            netlist, &x, source_override, source_scale, gmin, vt, true, iter, &mut junc_prev,
        );
        let x_next = solve_linear_real(dim, &a, &b)?;

        let mut max_err = 0.0_f64;
        for i in 0..dim {
            let tol = if i < netlist.num_nodes {
                1e-6 + 1e-4 * x_next[i].abs().max(x[i].abs())
            } else {
                1e-9 + 1e-4 * x_next[i].abs().max(x[i].abs())
            };
            let err = (x_next[i] - x[i]).abs() / tol;
            max_err = max_err.max(err);
        }
        x = x_next;
        if !noncon && max_err < 1.0 {
            return Ok((x, iter + 1));
        }
    }

    Err(format!("DC Newton-Raphson failed to converge after {max_iters} iterations"))
}

/// Adjoint-matrix DC sensitivity analysis (`J^T z = e_out`): computes exact `dV_out/dp` and
/// normalized relative sensitivity `(p/V_out)*(dV_out/dp)` for all circuit parameters in 1 solve.
#[inline(never)]
fn run_dc_sensitivity(
    netlist: &SpiceNetlist,
    x_op: &[f64],
    output_net: &str,
) -> Result<SensitivityResult, String> {
    let dim = netlist.dim();
    let out_node = netlist
        .node_id(output_net)
        .ok_or_else(|| format!("sens analysis references unknown net '{output_net}'"))?;
    if out_node == 0 {
        return Ok(SensitivityResult {
            output_net: output_net.to_string(),
            output_voltage_v: 0.0,
            entries: Vec::new(),
        });
    }
    let v_out = node_v(x_op, out_node);
    let vt = thermal_voltage(netlist.temp_c);
    let mut dummy_junc = Vec::new();
    let (jac, _, _) = assemble_dc_system(
        netlist, x_op, None, 1.0, GMIN_DEFAULT, vt, false, usize::MAX, &mut dummy_junc,
    );

    // Transpose J -> J^T and solve J^T z = e_out
    let mut jac_t = vec![0.0_f64; dim * dim];
    for r in 0..dim {
        for c in 0..dim {
            jac_t[r * dim + c] = jac[c * dim + r];
        }
    }
    let mut rhs = vec![0.0_f64; dim];
    rhs[out_node - 1] = 1.0;
    let z = solve_linear_real(dim, &jac_t, &rhs)?;

    let zv = |n: usize| -> f64 { if n == 0 { 0.0 } else { z[n - 1] } };
    let rel_of = |val: f64, abs_s: f64| -> f64 {
        if v_out.abs() > 1e-12 {
            (val / v_out) * abs_s
        } else {
            0.0
        }
    };

    let mut entries = Vec::new();
    for elem in &netlist.elements {
        match elem {
            SpiceElem::Resistor { name, n1, n2, r, .. } => {
                let dv = node_v(x_op, *n1) - node_v(x_op, *n2);
                let dz = zv(*n1) - zv(*n2);
                let abs_s = dz * dv / (*r * *r);
                entries.push(SensitivityEntry {
                    element: name.clone(),
                    param: "R".to_string(),
                    value: *r,
                    abs_sens: abs_s,
                    rel_sens: rel_of(*r, abs_s),
                });
            }
            SpiceElem::VSource { name, waveform, branch, .. } => {
                let v_dc = waveform.dc_value();
                let abs_s = z[netlist.num_nodes + *branch];
                entries.push(SensitivityEntry {
                    element: name.clone(),
                    param: "DC".to_string(),
                    value: v_dc,
                    abs_sens: abs_s,
                    rel_sens: rel_of(v_dc, abs_s),
                });
            }
            SpiceElem::ISource { name, n_pos, n_neg, waveform } => {
                let i_dc = waveform.dc_value();
                let abs_s = zv(*n_neg) - zv(*n_pos);
                entries.push(SensitivityEntry {
                    element: name.clone(),
                    param: "DC".to_string(),
                    value: i_dc,
                    abs_sens: abs_s,
                    rel_sens: rel_of(i_dc, abs_s),
                });
            }
            SpiceElem::Vcvs { name, n_cp, n_cn, gain, branch, .. } => {
                let v_ctrl = node_v(x_op, *n_cp) - node_v(x_op, *n_cn);
                let abs_s = z[netlist.num_nodes + *branch] * v_ctrl;
                entries.push(SensitivityEntry {
                    element: name.clone(),
                    param: "gain".to_string(),
                    value: *gain,
                    abs_sens: abs_s,
                    rel_sens: rel_of(*gain, abs_s),
                });
            }
            SpiceElem::Vccs { name, n_op, n_on, n_cp, n_cn, gm } => {
                let v_ctrl = node_v(x_op, *n_cp) - node_v(x_op, *n_cn);
                let abs_s = -(zv(*n_op) - zv(*n_on)) * v_ctrl;
                entries.push(SensitivityEntry {
                    element: name.clone(),
                    param: "gm".to_string(),
                    value: *gm,
                    abs_sens: abs_s,
                    rel_sens: rel_of(*gm, abs_s),
                });
            }
            _ => {}
        }
    }

    crate::math::compact_sort_by(&mut entries, |a, b| {
        b.rel_sens
            .abs()
            .partial_cmp(&a.rel_sens.abs())
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| {
                b.abs_sens
                    .abs()
                    .partial_cmp(&a.abs_sens.abs())
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .then_with(|| a.element.cmp(&b.element))
    });

    Ok(SensitivityResult {
        output_net: output_net.to_string(),
        output_voltage_v: v_out,
        entries,
    })
}

/// SPICE3 `.TF` small-signal DC transfer function: solves `J x1 = e_in` and `J x2 = e_out`
/// using the exact converged operating-point Jacobian to obtain `(Av, Rin, Rout)`.
#[inline(never)]
fn run_transfer_function(
    netlist: &SpiceNetlist,
    x_op: &[f64],
    output_net: &str,
    input_source: &str,
) -> Result<TransferFunctionResult, String> {
    let dim = netlist.dim();
    let out_node = netlist
        .node_id(output_net)
        .ok_or_else(|| format!("tf analysis references unknown output net '{output_net}'"))?;
    let vt = thermal_voltage(netlist.temp_c);
    let mut dummy_junc = Vec::new();
    let (jac, _, _) = assemble_dc_system(
        netlist, x_op, None, 1.0, GMIN_DEFAULT, vt, false, usize::MAX, &mut dummy_junc,
    );

    let alt_name = format!("V_{input_source}");
    let mut found_v: Option<(String, usize)> = None;
    let mut found_i: Option<(String, usize, usize)> = None;
    for elem in &netlist.elements {
        match elem {
            SpiceElem::VSource { name, branch, .. }
                if name.eq_ignore_ascii_case(input_source) || name.eq_ignore_ascii_case(&alt_name) =>
            {
                found_v = Some((name.clone(), *branch));
                break;
            }
            SpiceElem::ISource { name, n_pos, n_neg, .. }
                if name.eq_ignore_ascii_case(input_source) =>
            {
                found_i = Some((name.clone(), *n_pos, *n_neg));
                break;
            }
            _ => {}
        }
    }

    // Solve 1: unit excitation on input source -> gain & Rin
    let mut rhs1 = vec![0.0_f64; dim];
    let (resolved_src, gain, r_in_ohm) = if let Some((sname, branch)) = found_v {
        let row = netlist.num_nodes + branch;
        rhs1[row] = 1.0;
        let x1 = solve_linear_real(dim, &jac, &rhs1)?;
        let av = node_v(&x1, out_node);
        let i_in = -x1[row];
        let rin = if i_in.abs() > 1e-15 { 1.0 / i_in } else { 1e12 };
        (sname, av, rin)
    } else if let Some((sname, np, nn)) = found_i {
        stamp_rhs(&mut rhs1, np, nn, 1.0);
        let x1 = solve_linear_real(dim, &jac, &rhs1)?;
        let av = node_v(&x1, out_node);
        let rin = (node_v(&x1, nn) - node_v(&x1, np)).abs();
        (sname, av, rin)
    } else {
        return Err(format!("tf analysis references unknown input source '{input_source}'"));
    };

    // Solve 2: unit test current injected at output node -> Rout
    let r_out_ohm = if out_node == 0 {
        0.0
    } else {
        let mut rhs2 = vec![0.0_f64; dim];
        rhs2[out_node - 1] = 1.0;
        let x2 = solve_linear_real(dim, &jac, &rhs2)?;
        x2[out_node - 1]
    };

    Ok(TransferFunctionResult {
        output_net: output_net.to_string(),
        input_source: resolved_src,
        gain,
        r_in_ohm,
        r_out_ohm,
    })
}

/// Power conversion efficiency & component loss breakdown over steady-state transient window (or DC OP).
#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn run_efficiency_analysis(
    netlist: &SpiceNetlist,
    x_op: &[f64],
    tran: Option<&TransientResult>,
    input_source: &str,
    load_part: &str,
    min_eff_pct: f64,
    window_pct: f64,
) -> Result<EfficiencyResult, String> {
    let alt_src = format!("V_{input_source}");
    let (src_name, src_np, src_nn, src_br) = netlist
        .elements
        .iter()
        .find_map(|e| match e {
            SpiceElem::VSource { name, n_pos, n_neg, branch, .. }
                if name.eq_ignore_ascii_case(input_source) || name.eq_ignore_ascii_case(&alt_src) =>
            {
                Some((name.clone(), *n_pos, *n_neg, *branch))
            }
            _ => None,
        })
        .ok_or_else(|| format!("efficiency analysis references unknown input VSource '{input_source}'"))?;

    let (load_name, load_n1, load_n2, load_r) = netlist
        .elements
        .iter()
        .find_map(|e| match e {
            SpiceElem::Resistor { name, n1, n2, r, .. } if name.eq_ignore_ascii_case(load_part) => {
                Some((name.clone(), *n1, *n2, *r))
            }
            _ => None,
        })
        .ok_or_else(|| format!("efficiency analysis references unknown load resistor '{load_part}'"))?;

    let vt = thermal_voltage(netlist.temp_c);
    let inst_power_at = |x: &[f64]| -> (f64, f64, f64, Vec<(String, f64)>) {
        let vin = node_v(x, src_np) - node_v(x, src_nn);
        let i_in = -x.get(netlist.num_nodes + src_br).copied().unwrap_or(0.0);
        let p_in = (vin * i_in).max(0.0);
        let v_ld = node_v(x, load_n1) - node_v(x, load_n2);
        let p_out = (v_ld * v_ld) / load_r.max(1e-6);

        let mut part_p = Vec::new();
        for elem in &netlist.elements {
            match elem {
                SpiceElem::Resistor { name, n1, n2, r, .. } if !name.eq_ignore_ascii_case(&load_name) => {
                    let v = node_v(x, *n1) - node_v(x, *n2);
                    part_p.push((name.clone(), (v * v) / r.max(1e-6)));
                }
                SpiceElem::Diode { name, n_a, n_k, is, n_id, vz, .. } => {
                    let vd = node_v(x, *n_a) - node_v(x, *n_k);
                    let (id, _) = diode_iv_vt(vd, *is, *n_id, *vz, vt);
                    part_p.push((name.clone(), (id * vd).abs()));
                }
                SpiceElem::VSwitch { name, n1, n2, n_cp, n_cn, r_on, r_off, v_th, v_hyst, .. } => {
                    let vs = node_v(x, *n1) - node_v(x, *n2);
                    let vc = node_v(x, *n_cp) - node_v(x, *n_cn);
                    let (g, _) = vswitch_eval(vc, *r_on, *r_off, *v_th, *v_hyst);
                    part_p.push((name.clone(), g * vs * vs));
                }
                SpiceElem::Mosfet { name, is_nmos, n_d, n_g, n_s, vth, kp, lambda, .. } => {
                    let sign = if *is_nmos { 1.0 } else { -1.0 };
                    let vds_raw = sign * (node_v(x, *n_d) - node_v(x, *n_s));
                    let (nd, ns) = if vds_raw >= 0.0 { (*n_d, *n_s) } else { (*n_s, *n_d) };
                    let vgs = sign * (node_v(x, *n_g) - node_v(x, ns));
                    let vds = sign * (node_v(x, nd) - node_v(x, ns));
                    let vov = vgs - vth.abs();
                    let id_mag = if vov <= 0.0 {
                        GMIN_DEFAULT * vds
                    } else if vds < vov {
                        *kp * (vov * vds - 0.5 * vds * vds) * (1.0 + *lambda * vds)
                    } else {
                        0.5 * *kp * vov * vov * (1.0 + *lambda * vds)
                    };
                    part_p.push((name.clone(), (id_mag * vds).abs()));
                }
                SpiceElem::Bjt { name, is_npn, n_c, n_b, n_e, is, bf, br, .. } => {
                    let sign = if *is_npn { 1.0 } else { -1.0 };
                    let vbe = sign * (node_v(x, *n_b) - node_v(x, *n_e));
                    let vbc = sign * (node_v(x, *n_b) - node_v(x, *n_c));
                    let vce = sign * (node_v(x, *n_c) - node_v(x, *n_e));
                    let ifwd = *is * ((vbe / vt).clamp(-80.0, 40.0).exp() - 1.0);
                    let irev = *is * ((vbc / vt).clamp(-80.0, 40.0).exp() - 1.0);
                    let ic = ifwd - irev * (1.0 + 1.0 / *br);
                    let ib = ifwd / *bf + irev / *br;
                    part_p.push((name.clone(), (vce * ic + vbe * ib).abs()));
                }
                SpiceElem::Ldo { name, n_in, n_out, n_gnd, n_en, v_ref, v_drop, iq, r_out, .. } => {
                    let v_in = node_v(x, *n_in) - node_v(x, *n_gnd);
                    let v_out = node_v(x, *n_out) - node_v(x, *n_gnd);
                    let v_en = n_en.map(|ne| node_v(x, ne) - node_v(x, *n_gnd));
                    let (v_reg, _, _) = ldo_reg_eval(v_in, v_en, *v_ref, *v_drop);
                    let i_out = (v_reg - v_out) / r_out.max(0.01);
                    let i_q = *iq * (v_in / 0.5).clamp(-20.0, 20.0).tanh();
                    part_p.push((name.clone(), ((v_in - v_out) * i_out + v_in * i_q).abs()));
                }
                _ => {}
            }
        }
        (p_in, p_out, v_ld, part_p)
    };

    let (p_in_w, p_out_w, output_v_avg, output_ripple_pct, raw_losses) =
        if let Some(tr) = tran
            && tr.state_dim > 0
            && tr.time_s.len() >= 2
            && tr.states_flat.len() == tr.time_s.len() * tr.state_dim
        {
            let d = tr.state_dim;
            let state_at = |i: usize| &tr.states_flat[i * d..(i + 1) * d];
            let t0 = tr.time_s[0];
            let t1 = tr.time_s[tr.time_s.len() - 1];
            let win_frac = (window_pct / 100.0).clamp(0.05, 1.0);
            let t_cut = t1 - (t1 - t0) * win_frac;
            let start_i = tr
                .time_s
                .iter()
                .position(|&tv| tv >= t_cut)
                .unwrap_or(0)
                .min(tr.time_s.len() - 2);

            let mut sum_dt = 0.0_f64;
            let mut int_pin = 0.0_f64;
            let mut int_pout = 0.0_f64;
            let mut int_vout = 0.0_f64;
            let mut v_min = f64::INFINITY;
            let mut v_max = f64::NEG_INFINITY;

            let (mut p_in_prev, mut p_out_prev, mut v_prev, mut pp_prev) = inst_power_at(state_at(start_i));
            v_min = v_min.min(v_prev);
            v_max = v_max.max(v_prev);
            let mut acc_parts: Vec<(String, f64)> = pp_prev.iter().map(|(n, _)| (n.clone(), 0.0)).collect();

            for idx in (start_i + 1)..tr.time_s.len() {
                let dt = (tr.time_s[idx] - tr.time_s[idx - 1]).max(0.0);
                let (p_in_c, p_out_c, v_c, pp_c) = inst_power_at(state_at(idx));
                v_min = v_min.min(v_c);
                v_max = v_max.max(v_c);
                int_pin += 0.5 * (p_in_prev + p_in_c) * dt;
                int_pout += 0.5 * (p_out_prev + p_out_c) * dt;
                int_vout += 0.5 * (v_prev + v_c) * dt;
                for (k, (_, acc)) in acc_parts.iter_mut().enumerate() {
                    if k < pp_prev.len() && k < pp_c.len() {
                        *acc += 0.5 * (pp_prev[k].1 + pp_c[k].1) * dt;
                    }
                }
                sum_dt += dt;
                p_in_prev = p_in_c;
                p_out_prev = p_out_c;
                v_prev = v_c;
                pp_prev = pp_c;
            }
            let inv_dt = if sum_dt > 1e-18 { 1.0 / sum_dt } else { 1.0 };
            let v_avg = int_vout * inv_dt;
            let rip = if v_avg.abs() > 1e-9 {
                ((v_max - v_min).max(0.0) / v_avg.abs()) * 100.0
            } else {
                0.0
            };
            for (_, v) in &mut acc_parts {
                *v *= inv_dt;
            }
            (int_pin * inv_dt, int_pout * inv_dt, v_avg, rip, acc_parts)
        } else {
            let (p_in, p_out, v_ld, pp) = inst_power_at(x_op);
            (p_in, p_out, v_ld, 0.0, pp)
        };

    let p_loss_w = (p_in_w - p_out_w).max(0.0);
    let efficiency_pct = if p_in_w > 1e-12 {
        ((p_out_w / p_in_w) * 100.0).clamp(0.0, 100.0)
    } else {
        0.0
    };
    let loss_denom = p_loss_w.max(raw_losses.iter().map(|(_, p)| *p).sum::<f64>()).max(1e-12);
    let mut losses: Vec<EfficiencyLossItem> = raw_losses
        .into_iter()
        .filter(|(_, p)| *p > 1e-9)
        .map(|(designator, power_w)| EfficiencyLossItem {
            designator,
            power_w,
            loss_share_pct: (power_w / loss_denom) * 100.0,
        })
        .collect();
    crate::math::compact_sort_by(&mut losses, |a, b| {
        b.power_w.partial_cmp(&a.power_w).unwrap_or(std::cmp::Ordering::Equal)
    });

    Ok(EfficiencyResult {
        input_source: src_name,
        load_part: load_name,
        p_in_w,
        p_out_w,
        p_loss_w,
        efficiency_pct,
        min_eff_pct,
        output_v_avg,
        output_ripple_pct,
        meets_spec: efficiency_pct >= min_eff_pct,
        losses,
    })
}

/// PRBS-7 high-speed digital channel eye diagram margin analysis via PWL transient simulation.
#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn run_eye_analysis(
    circuit: &Circuit,
    netlist: &SpiceNetlist,
    x_op: &[f64],
    input_source: &str,
    output_net: &str,
    bitrate_bps: f64,
    bits: usize,
    rise_s: f64,
    min_eye_pct: f64,
) -> Result<EyeDiagramResult, String> {
    if netlist.node_id(output_net).is_none() {
        return Err(format!("eye analysis references unknown output net '{output_net}'"));
    }
    let alt_src = format!("V_{input_source}");
    let mut prbs_nl = netlist.clone();
    let (src_idx, src_name, v_lo_in, v_hi_in) = prbs_nl
        .elements
        .iter()
        .enumerate()
        .find_map(|(i, e)| match e {
            SpiceElem::VSource { name, waveform, .. }
                if name.eq_ignore_ascii_case(input_source) || name.eq_ignore_ascii_case(&alt_src) =>
            {
                let (lo, hi) = match waveform {
                    Waveform::Pulse { v1, v2, .. } if (v2 - v1).abs() > 1e-4 => (*v1, *v2),
                    Waveform::Dc(v) if v.abs() > 0.05 => (0.0, *v),
                    _ => (0.0, 1.0),
                };
                Some((i, name.clone(), lo, hi))
            }
            _ => None,
        })
        .ok_or_else(|| format!("eye analysis references unknown input VSource '{input_source}'"))?;

    let ui_s = 1.0 / bitrate_bps.max(1e3);
    let tr = rise_s.clamp(0.01 * ui_s, 0.45 * ui_s);

    // 8-bit calibration preamble (00001111) + deterministic PRBS-7 (x^7 + x^6 + 1) data bits + 1 trailing bit
    let preamble: [u8; 8] = [0, 0, 0, 0, 1, 1, 1, 1];
    let mut seq: Vec<u8> = Vec::with_capacity(8 + bits + 2);
    seq.extend_from_slice(&preamble);
    let mut lfsr: u8 = 0x5A;
    for _ in 0..(bits + 2) {
        let b = lfsr & 1;
        seq.push(b);
        let fb = ((lfsr >> 6) ^ (lfsr >> 5)) & 1;
        lfsr = ((lfsr << 1) | fb) & 0x7F;
        if lfsr == 0 {
            lfsr = 1;
        }
    }

    // Build exact piecewise-linear PRBS stimulus
    let mut pwl: Vec<(f64, f64)> = Vec::with_capacity(seq.len() * 2 + 2);
    let lvl = |b: u8| if b != 0 { v_hi_in } else { v_lo_in };
    pwl.push((0.0, lvl(seq[0])));
    for i in 1..seq.len() {
        let t_edge = (i as f64) * ui_s;
        if seq[i] != seq[i - 1] {
            let t0 = (t_edge - 0.5 * tr).max(0.0);
            let t1 = t_edge + 0.5 * tr;
            pwl.push((t0, lvl(seq[i - 1])));
            pwl.push((t1, lvl(seq[i])));
        }
    }
    let t_stop = (seq.len() as f64) * ui_s;
    pwl.push((t_stop, lvl(seq[seq.len() - 1])));

    if let SpiceElem::VSource { waveform, .. } = &mut prbs_nl.elements[src_idx] {
        *waveform = Waveform::Pwl(pwl);
    }

    let t_step = (ui_s / 16.0).min(0.5 * tr).max(ui_s / 40.0);
    let tran = crate::spice_tran::run_transient_with_states(
        circuit,
        &prbs_nl,
        x_op,
        0.0,
        t_stop,
        t_step,
        false,
        &[output_net.to_string()],
        false,
    )?;
    let trace = tran
        .traces
        .iter()
        .find(|(k, _)| k.eq_ignore_ascii_case(output_net))
        .map(|(_, v)| v)
        .ok_or_else(|| format!("eye transient missing probed net '{output_net}'"))?;

    // Uniformly resample output at M = 40 samples/UI across full record
    const M: usize = 40;
    let total_samp = seq.len() * M;
    let dt_u = ui_s / (M as f64);
    let mut uni = vec![0.0_f64; total_samp];
    let mut ti = 0usize;
    let n_tr = tran.time_s.len();
    for (s, slot) in uni.iter_mut().enumerate() {
        let tq = (s as f64) * dt_u;
        while ti + 1 < n_tr && tran.time_s[ti + 1] < tq {
            ti += 1;
        }
        *slot = if ti + 1 >= n_tr {
            trace[n_tr - 1]
        } else {
            let dt = (tran.time_s[ti + 1] - tran.time_s[ti]).max(1e-24);
            let f = ((tq - tran.time_s[ti]) / dt).clamp(0.0, 1.0);
            trace[ti] + f * (trace[ti + 1] - trace[ti])
        };
    }

    // Calibrate full DC logic swing from preamble + steady-state range
    let mut v_low = f64::INFINITY;
    let mut v_high = f64::NEG_INFINITY;
    for &v in uni.iter().skip(M) {
        v_low = v_low.min(v);
        v_high = v_high.max(v);
    }
    let v_swing = (v_high - v_low).max(1e-9);
    let v_mid = 0.5 * (v_high + v_low);

    // Cross-correlate against ideal PRBS stream to lock exact channel propagation delay (CDR)
    let data_start = 8usize;
    let data_end = 8 + bits;
    let max_lag = (2 * M).min(total_samp.saturating_sub(data_end * M));
    let mut best_lag = 0usize;
    let mut best_corr = f64::NEG_INFINITY;
    for lag in 0..=max_lag {
        let mut corr = 0.0_f64;
        for (b, &bit) in seq.iter().enumerate().take(data_end).skip(data_start) {
            let sign = if bit != 0 { 1.0 } else { -1.0 };
            let idx = b * M + M / 2 + lag;
            if idx < uni.len() {
                corr += sign * (uni[idx] - v_mid);
            }
        }
        if corr > best_corr {
            best_corr = corr;
            best_lag = lag;
        }
    }
    // Check inverted channel polarity just in case (inverting amplifier)
    let invert = best_corr < 0.0;

    // Evaluate eye height & width across every phase slot k in [0..M] using true transmitted bits
    let mut open_h = vec![0.0_f64; M];
    let mut eye_height_v = 0.0_f64;
    let mut best_k = M / 2;
    for (k, slot) in open_h.iter_mut().enumerate() {
        let mut min_hi = f64::INFINITY;
        let mut max_lo = f64::NEG_INFINITY;
        for (b, &bit) in seq.iter().enumerate().take(data_end).skip(data_start) {
            let idx = b * M + k + best_lag;
            if idx >= uni.len() {
                continue;
            }
            let v = uni[idx];
            let is_one = (bit != 0) ^ invert;
            if is_one {
                min_hi = min_hi.min(v);
            } else {
                max_lo = max_lo.max(v);
            }
        }
        let h = if min_hi.is_finite() && max_lo.is_finite() {
            (min_hi - max_lo).max(0.0)
        } else {
            0.0
        };
        *slot = h;
        if h > eye_height_v {
            eye_height_v = h;
            best_k = k;
        }
    }

    // Contiguous open eye width around best_k (in UI)
    let mut open_slots = 0usize;
    if eye_height_v > 1e-6 {
        open_slots = 1;
        let mut l = best_k;
        while l > 0 && open_h[l - 1] > 0.02 * v_swing {
            l -= 1;
            open_slots += 1;
        }
        let mut r = best_k;
        while r + 1 < M && open_h[r + 1] > 0.02 * v_swing {
            r += 1;
            open_slots += 1;
        }
    }
    let eye_width_ui = ((open_slots as f64) / (M as f64)).clamp(0.0, 1.0);
    let eye_height_pct = ((eye_height_v / v_swing) * 100.0).clamp(0.0, 100.0);

    // Measure peak-to-peak crossing jitter around UI boundaries
    let mut cross_min = f64::INFINITY;
    let mut cross_max = f64::NEG_INFINITY;
    let half_m = (M / 2) as isize;
    for b in data_start..data_end {
        if seq[b] == seq[b - 1] {
            continue;
        }
        let center = (b * M + best_lag) as isize;
        for off in (-half_m)..half_m {
            let i0 = (center + off) as usize;
            let i1 = i0 + 1;
            if i1 >= uni.len() {
                break;
            }
            let d0 = uni[i0] - v_mid;
            let d1 = uni[i1] - v_mid;
            if (d0 <= 0.0 && d1 >= 0.0) || (d0 >= 0.0 && d1 <= 0.0) {
                let frac = if (d1 - d0).abs() > 1e-12 { (-d0 / (d1 - d0)).clamp(0.0, 1.0) } else { 0.5 };
                let t_rel = ((off as f64) + frac) * dt_u;
                cross_min = cross_min.min(t_rel);
                cross_max = cross_max.max(t_rel);
                break;
            }
        }
    }
    let jitter_pp_ps = if cross_max >= cross_min {
        ((cross_max - cross_min).min(ui_s)) * 1e12
    } else {
        0.0
    };

    // Fold 1.5-UI traces centered at best_k (`[-0.75 UI .. +0.75 UI]` around eye center -> 61 samples)
    let samples_per_trace = 61usize;
    let half_span = 30isize; // 0.75 UI on each side of best_k
    let mut folded_flat = Vec::with_capacity(bits * samples_per_trace);
    for b in data_start..data_end {
        let ctr = (b * M + best_k + best_lag) as isize;
        if ctr - half_span < 0 || (ctr + half_span) as usize >= uni.len() {
            continue;
        }
        for off in (-half_span)..=half_span {
            folded_flat.push(uni[(ctr + off) as usize]);
        }
    }

    Ok(EyeDiagramResult {
        input_source: src_name,
        output_net: output_net.to_string(),
        bitrate_bps,
        ui_s,
        bits,
        v_low,
        v_high,
        eye_height_v,
        eye_height_pct,
        eye_width_ui,
        jitter_pp_ps,
        min_eye_pct,
        meets_spec: eye_height_pct >= min_eye_pct,
        samples_per_trace,
        folded_flat,
    })
}

/// Power-up inrush current, charge (`Q = ∫I dt`), and fuse/SOA melting integral (`I²t = ∫I² dt`).
#[inline(never)]
fn run_inrush_analysis(
    netlist: &SpiceNetlist,
    x_op: &[f64],
    tran: Option<&TransientResult>,
    source_name: &str,
    max_i_a: f64,
    max_i2t: Option<f64>,
) -> Result<InrushResult, String> {
    let alt_src = format!("V_{source_name}");
    let (src_name, src_br) = netlist
        .elements
        .iter()
        .find_map(|e| match e {
            SpiceElem::VSource { name, branch, .. }
                if name.eq_ignore_ascii_case(source_name) || name.eq_ignore_ascii_case(&alt_src) =>
            {
                Some((name.clone(), *branch))
            }
            _ => None,
        })
        .ok_or_else(|| format!("inrush analysis references unknown VSource '{source_name}'"))?;

    let col = netlist.num_nodes + src_br;
    let mut i_peak = 0.0_f64;
    let mut t_peak = 0.0_f64;
    let i_steady;
    let mut i2t = 0.0_f64;
    let mut charge = 0.0_f64;

    if let Some(tr) = tran
        && tr.state_dim > col
        && tr.time_s.len() >= 2
        && tr.states_flat.len() == tr.time_s.len() * tr.state_dim
    {
        let d = tr.state_dim;
        let i_at = |k: usize| -tr.states_flat[k * d + col];
        let mut i_prev = i_at(0);
        if i_prev.abs() > i_peak {
            i_peak = i_prev.abs();
            t_peak = tr.time_s[0];
        }
        let t_end = tr.time_s[tr.time_s.len() - 1];
        let t_ss = tr.time_s[0] + 0.85 * (t_end - tr.time_s[0]);
        let mut ss_int = 0.0_f64;
        let mut ss_dt = 0.0_f64;
        for k in 1..tr.time_s.len() {
            let dt = (tr.time_s[k] - tr.time_s[k - 1]).max(0.0);
            let i_cur = i_at(k);
            if i_cur.abs() > i_peak {
                i_peak = i_cur.abs();
                t_peak = tr.time_s[k];
            }
            charge += 0.5 * (i_prev + i_cur) * dt;
            // Exact integral of piecewise-linear I(t)^2 over [t_{k-1}, t_k]
            i2t += (i_prev * i_prev + i_prev * i_cur + i_cur * i_cur) * (dt / 3.0);
            if tr.time_s[k] >= t_ss {
                ss_int += 0.5 * (i_prev.abs() + i_cur.abs()) * dt;
                ss_dt += dt;
            }
            i_prev = i_cur;
        }
        i_steady = if ss_dt > 1e-18 { ss_int / ss_dt } else { i_prev.abs() };
    } else {
        i_peak = x_op.get(col).copied().unwrap_or(0.0).abs();
        i_steady = i_peak;
    }

    let surge_ratio = if i_steady > 1e-6 { i_peak / i_steady } else { 0.0 };
    let meets_spec = i_peak <= max_i_a && max_i2t.is_none_or(|m| i2t <= m);
    Ok(InrushResult {
        source_name: src_name,
        i_peak_a: i_peak,
        t_peak_s: t_peak,
        i_steady_a: i_steady,
        surge_ratio,
        i2t_a2s: i2t,
        charge_c: charge.abs(),
        max_i_a,
        max_i2t,
        meets_spec,
    })
}

/// AC steady-state power quality (`Vrms, Irms, P, S, Q, PF, displacement PF, THD_I`) over the final cycle `T = 1/f`.
#[inline(never)]
fn run_power_quality_analysis(
    netlist: &SpiceNetlist,
    tran: Option<&TransientResult>,
    source_name: &str,
    freq_hz: f64,
    min_pf: f64,
    max_thd_pct: f64,
) -> Result<PowerQualityResult, String> {
    let alt_src = format!("V_{source_name}");
    let (src_name, n_pos, n_neg, src_br) = netlist
        .elements
        .iter()
        .find_map(|e| match e {
            SpiceElem::VSource { name, n_pos, n_neg, branch, .. }
                if name.eq_ignore_ascii_case(source_name) || name.eq_ignore_ascii_case(&alt_src) =>
            {
                Some((name.clone(), *n_pos, *n_neg, *branch))
            }
            _ => None,
        })
        .ok_or_else(|| format!("power_quality references unknown VSource '{source_name}'"))?;

    let tr = tran.ok_or_else(|| "power_quality requires a transient (tran) analysis".to_string())?;
    let col = netlist.num_nodes + src_br;
    if tr.state_dim <= col || tr.time_s.len() < 4 || tr.states_flat.len() != tr.time_s.len() * tr.state_dim {
        return Err("power_quality requires transient state samples".to_string());
    }

    let d = tr.state_dim;
    let n_tr = tr.time_s.len();
    let t_end = tr.time_s[n_tr - 1];
    let period = (1.0 / freq_hz.max(0.1)).min((t_end - tr.time_s[0]).max(1e-12));
    let t_start = t_end - period;

    // Resample exactly 1 full period onto N = 128 uniform grid points -> zero spectral leakage DFT
    const N: usize = 128;
    let mut vs = [0.0_f64; N];
    let mut is = [0.0_f64; N];
    let mut ti = 0usize;
    let vi_at = |idx: usize| -> (f64, f64) {
        let row = &tr.states_flat[idx * d..(idx + 1) * d];
        (node_v(row, n_pos) - node_v(row, n_neg), -row[col])
    };
    for k in 0..N {
        let tq = t_start + (k as f64 / N as f64) * period;
        while ti + 1 < n_tr && tr.time_s[ti + 1] < tq {
            ti += 1;
        }
        let (v, i) = if ti + 1 >= n_tr {
            vi_at(n_tr - 1)
        } else {
            let (v0, i0) = vi_at(ti);
            let (v1, i1) = vi_at(ti + 1);
            let dt = (tr.time_s[ti + 1] - tr.time_s[ti]).max(1e-24);
            let f = ((tq - tr.time_s[ti]) / dt).clamp(0.0, 1.0);
            (v0 + f * (v1 - v0), i0 + f * (i1 - i0))
        };
        vs[k] = v;
        is[k] = i;
    }

    let inv_n = 1.0 / (N as f64);
    let mut sum_v2 = 0.0_f64;
    let mut sum_i2 = 0.0_f64;
    let mut sum_vi = 0.0_f64;
    for k in 0..N {
        sum_v2 += vs[k] * vs[k];
        sum_i2 += is[k] * is[k];
        sum_vi += vs[k] * is[k];
    }
    let v_rms = (sum_v2 * inv_n).sqrt();
    let i_rms = (sum_i2 * inv_n).sqrt();
    let real_power_w = sum_vi * inv_n;
    let apparent_power_va = v_rms * i_rms;
    let reactive_power_var = (apparent_power_va * apparent_power_va - real_power_w * real_power_w)
        .max(0.0)
        .sqrt();
    let power_factor = if apparent_power_va > 1e-12 {
        (real_power_w.abs() / apparent_power_va).clamp(0.0, 1.0)
    } else {
        1.0
    };

    // Exact integer-bin DFT for fundamental (h=1) & harmonics h=2..=9
    let tau = 2.0 * std::f64::consts::PI;
    let dft_bin = |arr: &[f64; N], h: usize| -> (f64, f64) {
        let mut c = 0.0_f64;
        let mut s = 0.0_f64;
        for (k, &x) in arr.iter().enumerate() {
            let ang = tau * (h as f64) * (k as f64) * inv_n;
            c += x * ang.cos();
            s += x * ang.sin();
        }
        (2.0 * inv_n * c, 2.0 * inv_n * s)
    };
    let (vc1, vs1) = dft_bin(&vs, 1);
    let (ic1, is1) = dft_bin(&is, 1);
    let i1_mag = ic1.hypot(is1);
    let mut harm_sq = 0.0_f64;
    for h in 2..=9 {
        let (hc, hs) = dft_bin(&is, h);
        harm_sq += hc * hc + hs * hs;
    }
    let thd_i_pct = if i1_mag > 1e-12 {
        (harm_sq.sqrt() / i1_mag) * 100.0
    } else {
        0.0
    };
    let dpf = {
        let phi_v = vs1.atan2(vc1);
        let phi_i = is1.atan2(ic1);
        (phi_v - phi_i).cos().abs().clamp(0.0, 1.0)
    };
    let meets_spec = power_factor >= min_pf && thd_i_pct <= max_thd_pct;

    Ok(PowerQualityResult {
        source_name: src_name,
        freq_hz,
        v_rms,
        i_rms,
        real_power_w,
        apparent_power_va,
        reactive_power_var,
        power_factor,
        displacement_pf: dpf,
        thd_i_pct,
        min_pf,
        max_thd_pct,
        meets_spec,
    })
}

fn part_rth_jc(part: &crate::circuit::PartInstance) -> f64 {
    if let Some(v) = part.param("rth_jc").or_else(|| part.param("r_th_jc")) {
        return v.max(0.0);
    }
    match part.spec.kind {
        PartKind::Diode | PartKind::Schottky | PartKind::Led | PartKind::Zener | PartKind::Npn
        | PartKind::Pnp | PartKind::Nmos | PartKind::Pmos | PartKind::Ldo | PartKind::OpAmp => 20.0,
        _ => 5.0,
    }
}

/// Bidirectional SPICE <-> 2D board thermal PDE self-consistent electro-thermal co-simulation.
/// Feeds per-part local board temperature `T_local(x_i, y_i) + P_i * R_th_jc` back into SPICE
/// (`tc1`/`tc2`, `V_T(T)`, `I_S(T)`) until `max_i |Delta T_i| < tol_c` or thermal runaway.
#[inline(never)]
pub fn run_electro_thermal_cosim(
    circuit: &Circuit,
    board: &crate::pcb::PcbBoard,
    ir_drops: &[crate::si::IrDropReport],
    max_iter: usize,
    tol_c: f64,
    runaway_c: f64,
) -> Result<(ElectroThermalResult, crate::pcb_render::ThermalMapResult, OpResult), String> {
    let base_nl = compile_spice(circuit)?;
    let (mut x_cur, it0) = if !circuit.sim.sources.is_empty() {
        solve_dc_point(&base_nl, None, None)?
    } else {
        (vec![0.0; base_nl.dim()], 0)
    };
    let mut op_cur = build_op_result(circuit, &base_nl, &x_cur, it0);
    let mut tm_cur = crate::pcb_render::solve_board_thermal_map_with_traces(
        circuit,
        board,
        &op_cur.part_powers,
        ir_drops,
    );

    let compute_part_temps = |op: &OpResult, tm: &crate::pcb_render::ThermalMapResult| -> Vec<f64> {
        let mut out = vec![tm.t_amb_c; circuit.parts.len()];
        for (i, part) in circuit.parts.iter().enumerate() {
            let p_w = op
                .part_powers
                .iter()
                .find(|pp| pp.designator.eq_ignore_ascii_case(&part.designator))
                .map(|pp| pp.power_w)
                .unwrap_or(0.0);
            let t_loc = tm.sample_part_temp_c(circuit, board, i);
            out[i] = t_loc + p_w * part_rth_jc(part);
        }
        out
    };

    let mut cur_temps = compute_part_temps(&op_cur, &tm_cur);
    let peak_of = |tm: &crate::pcb_render::ThermalMapResult, temps: &[f64]| -> f64 {
        temps.iter().copied().fold(tm.t_max_c, f64::max)
    };
    let initial_t_max_c = peak_of(&tm_cur, &cur_temps);
    let initial_total_power_w = op_cur.total_power_w;
    let mut t_history_c = vec![initial_t_max_c];

    let mut prev_delta = vec![0.0_f64; cur_temps.len()];
    let mut iterations = 0usize;
    let mut converged = false;
    let mut runaway = false;
    let mut last_max_delta = 0.0_f64;

    if !circuit.sim.sources.is_empty() {
        let mut prev_peak = initial_t_max_c;
        for it in 1..=max_iter.max(1) {
            iterations = it;
            let (nl_t, hit_floor) = netlist_at_part_temps(&base_nl, circuit, &cur_temps);
            let (x_next, it_nr) = solve_dc_point(&nl_t, None, Some(&x_cur))?;
            let op_next = build_op_result(circuit, &nl_t, &x_next, it_nr);
            let tm_next = crate::pcb_render::solve_board_thermal_map_with_traces(
                circuit,
                board,
                &op_next.part_powers,
                ir_drops,
            );
            let new_temps = compute_part_temps(&op_next, &tm_next);
            let mut max_dt = 0.0_f64;
            for i in 0..cur_temps.len() {
                max_dt = max_dt.max((new_temps[i] - cur_temps[i]).abs());
            }
            let peak_t = peak_of(&tm_next, &new_temps);
            t_history_c.push(peak_t);
            x_cur = x_next;
            op_cur = op_next;
            tm_cur = tm_next;
            last_max_delta = max_dt;

            if hit_floor || (peak_t >= runaway_c && peak_t >= prev_peak - tol_c) {
                cur_temps = new_temps;
                runaway = true;
                converged = false;
                break;
            }
            prev_peak = peak_t;
            if max_dt < tol_c {
                cur_temps = new_temps;
                converged = true;
                break;
            }
            // Adaptive damping only for sign-flipping negative-feedback oscillation (PTC)
            for i in 0..cur_temps.len() {
                let d_cur = new_temps[i] - cur_temps[i];
                if it >= 2 && d_cur * prev_delta[i] < 0.0 {
                    cur_temps[i] += 0.5 * d_cur;
                } else {
                    cur_temps[i] = new_temps[i];
                }
                prev_delta[i] = d_cur;
            }
        }
    }

    let final_t_max_c = peak_of(&tm_cur, &cur_temps);
    if !converged && !runaway && t_history_c.len() >= 3 {
        let n = t_history_c.len();
        if t_history_c[n - 1] > t_history_c[n - 2] + tol_c * 0.25
            && t_history_c[n - 2] > t_history_c[n - 3] + tol_c * 0.25
        {
            runaway = true;
        }
    }
    if final_t_max_c >= runaway_c {
        runaway = true;
    }

    let part_temps_out: Vec<(String, f64)> = circuit
        .parts
        .iter()
        .enumerate()
        .map(|(i, p)| (p.designator.clone(), cur_temps.get(i).copied().unwrap_or(tm_cur.t_amb_c)))
        .collect();

    Ok((
        ElectroThermalResult {
            iterations,
            converged,
            runaway,
            runaway_limit_c: runaway_c,
            initial_t_max_c,
            final_t_max_c,
            initial_total_power_w,
            final_total_power_w: op_cur.total_power_w,
            max_delta_t_c: last_max_delta,
            t_history_c,
            part_temps_c: part_temps_out,
        },
        tm_cur,
        op_cur,
    ))
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
pub(crate) fn stamp_vcvs_mna(
    a: &mut [f64], dim: usize, row: usize, n_op: usize, n_on: usize, n_cp: usize, n_cn: usize, gain: f64,
) {
    if n_op > 0 { add_at(a, (n_op - 1) * dim + row, 1.0); add_at(a, row * dim + (n_op - 1), 1.0); }
    if n_on > 0 { add_at(a, (n_on - 1) * dim + row, -1.0); add_at(a, row * dim + (n_on - 1), -1.0); }
    if n_cp > 0 { add_at(a, row * dim + (n_cp - 1), -gain); }
    if n_cn > 0 { add_at(a, row * dim + (n_cn - 1), gain); }
}

#[inline(never)]
pub(crate) fn stamp_cccs_mna(a: &mut [f64], dim: usize, c_col: usize, n_op: usize, n_on: usize, gain: f64) {
    if n_op > 0 { add_at(a, (n_op - 1) * dim + c_col, gain); }
    if n_on > 0 { add_at(a, (n_on - 1) * dim + c_col, -gain); }
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
pub(crate) fn stamp_ccvs_mna(
    a: &mut [f64], dim: usize, row: usize, c_col: usize, n_op: usize, n_on: usize, rm: f64,
) {
    if n_op > 0 { add_at(a, (n_op - 1) * dim + row, 1.0); add_at(a, row * dim + (n_op - 1), 1.0); }
    if n_on > 0 { add_at(a, (n_on - 1) * dim + row, -1.0); add_at(a, row * dim + (n_on - 1), -1.0); }
    add_at(a, row * dim + c_col, -rm);
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
pub(crate) fn stamp_bjt_mna(
    a: &mut [f64], b: &mut [f64], dim: usize, x: &[f64], junc_prev: &mut Vec<f64>, j_idx: &mut usize,
    noncon: &mut bool, iter: usize, vt: f64, gmin: f64, is_npn: bool,
    n_c: usize, n_b: usize, n_e: usize, is: f64, bf: f64, br: f64,
) {
    let sign = if is_npn { 1.0 } else { -1.0 };
    let vbe_raw = sign * (node_v(x, n_b) - node_v(x, n_e));
    let vbc_raw = sign * (node_v(x, n_b) - node_v(x, n_c));
    let (vbe, vbc) = if iter == usize::MAX {
        (vbe_raw, vbc_raw)
    } else {
        let vcrit = vt * (vt / (std::f64::consts::SQRT_2 * is.max(1e-30))).max(1.0).ln();
        let vbe = if iter == 0 { vbe_raw.clamp(-1.0, 0.6) } else { pnjlim(vbe_raw, junc_prev[*j_idx], vt, vcrit) };
        if (vbe - vbe_raw).abs() > 1e-5 { *noncon = true; }
        if *j_idx == junc_prev.len() { junc_prev.push(vbe); } else { junc_prev[*j_idx] = vbe; }
        *j_idx += 1;
        let vbc = if iter == 0 { vbc_raw.clamp(-1.0, 0.5) } else { pnjlim(vbc_raw, junc_prev[*j_idx], vt, vcrit) };
        if (vbc - vbc_raw).abs() > 1e-5 { *noncon = true; }
        if *j_idx == junc_prev.len() { junc_prev.push(vbc); } else { junc_prev[*j_idx] = vbc; }
        *j_idx += 1;
        (vbe, vbc)
    };
    let ef = (vbe / vt).clamp(-80.0, 40.0).exp();
    let er = (vbc / vt).clamp(-80.0, 40.0).exp();
    let ifwd = is * (ef - 1.0);
    let irev = is * (er - 1.0);
    let gf = (is / vt) * ef + gmin;
    let gr = (is / vt) * er + gmin;
    let ic = sign * (ifwd - irev * (1.0 + 1.0 / br));
    let ib = sign * (ifwd / bf + irev / br);
    let dic_dvbe = gf;
    let dic_dvbc = -gr * (1.0 + 1.0 / br);
    let dib_dvbe = gf / bf;
    let dib_dvbc = gr / br;
    stamp_vccs(a, dim, n_c, n_e, n_b, n_e, dic_dvbe);
    stamp_vccs(a, dim, n_c, n_e, n_b, n_c, dic_dvbc);
    stamp_vccs(a, dim, n_b, n_e, n_b, n_e, dib_dvbe);
    stamp_vccs(a, dim, n_b, n_e, n_b, n_c, dib_dvbc);
    stamp_rhs(b, n_c, n_e, ic - sign * (dic_dvbe * vbe + dic_dvbc * vbc));
    stamp_rhs(b, n_b, n_e, ib - sign * (dib_dvbe * vbe + dib_dvbc * vbc));
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
pub(crate) fn stamp_mosfet_mna(
    a: &mut [f64], b: &mut [f64], dim: usize, x: &[f64], gmin: f64, is_nmos: bool,
    n_d: usize, n_g: usize, n_s: usize, vth: f64, kp: f64, lambda: f64,
) {
    let sign = if is_nmos { 1.0 } else { -1.0 };
    let vds_raw = sign * (node_v(x, n_d) - node_v(x, n_s));
    let (nd, ns, rev) = if vds_raw >= 0.0 { (n_d, n_s, false) } else { (n_s, n_d, true) };
    let vgs = sign * (node_v(x, n_g) - node_v(x, ns));
    let vds = sign * (node_v(x, nd) - node_v(x, ns));
    let vov = vgs - vth.abs();
    let (id_mag, gm, gds) = if vov <= 0.0 {
        (gmin * vds, 0.0, gmin)
    } else if vds < vov {
        let mod_l = 1.0 + lambda * vds;
        (kp * (vov * vds - 0.5 * vds * vds) * mod_l, kp * vds * mod_l,
         kp * ((vov - vds) * mod_l + lambda * (vov * vds - 0.5 * vds * vds)) + gmin)
    } else {
        let mod_l = 1.0 + lambda * vds;
        (0.5 * kp * vov * vov * mod_l, kp * vov * mod_l, 0.5 * kp * vov * vov * lambda + gmin)
    };
    let dir = if rev { -sign } else { sign };
    let id = dir * id_mag;
    stamp_vccs(a, dim, nd, ns, n_g, ns, gm);
    stamp_g(a, dim, nd, ns, gds);
    stamp_rhs(b, nd, ns, id - dir * (gm * vgs + gds * vds));
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
pub(crate) fn stamp_vswitch_mna(
    a: &mut [f64], b: &mut [f64], dim: usize, x: &[f64],
    n1: usize, n2: usize, n_cp: usize, n_cn: usize, r_on: f64, r_off: f64, v_th: f64, v_hyst: f64,
) {
    let v_s = node_v(x, n1) - node_v(x, n2);
    let v_c = node_v(x, n_cp) - node_v(x, n_cn);
    let (g, dg_dvc) = vswitch_eval(v_c, r_on, r_off, v_th, v_hyst);
    let gm = dg_dvc * v_s;
    stamp_g(a, dim, n1, n2, g);
    stamp_vccs(a, dim, n1, n2, n_cp, n_cn, gm);
    stamp_rhs(b, n1, n2, -gm * v_c);
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn stamp_opamp_dc(
    a: &mut [f64],
    b: &mut [f64],
    dim: usize,
    x: &[f64],
    n_inp: usize,
    n_inm: usize,
    n_out: usize,
    n_vcc: Option<usize>,
    n_vee: Option<usize>,
    n_int: usize,
    aol: f64,
    r_out: f64,
) {
    // High differential input impedance 10 MOhm
    stamp_g(a, dim, n_inp, n_inm, 1e-7);

    // Gain stage: gm0 = 1e-3 S, R_int = aol / gm0 => DC open-loop gain = aol
    let gm0 = 1e-3;
    let g_int = gm0 / aol;
    // Current enters n_int: +gm0*(vp - vm) => KCL at n_int: -gm0*(vp - vm) + g_int*v_int = 0
    stamp_vccs(a, dim, 0, n_int, n_inp, n_inm, gm0);
    stamp_g(a, dim, n_int, 0, g_int);

    // Output stage with smooth rail clamping via tanh
    let (v_hi, v_lo) = match (n_vcc, n_vee) {
        (Some(vc), Some(ve)) => {
            let hi = node_v(x, vc) - 0.1;
            let lo = node_v(x, ve) + 0.1;
            if hi > lo + 0.5 { (hi, lo) } else { (15.0, -15.0) }
        }
        (Some(vc), None) => {
            let hi = node_v(x, vc) - 0.1;
            if hi > 0.5 { (hi, 0.05) } else { (15.0, -15.0) }
        }
        _ => (15.0, -15.0),
    };
    let v_mid = 0.5 * (v_hi + v_lo);
    let v_span = (0.5 * (v_hi - v_lo)).max(0.5);
    let v_int = node_v(x, n_int);
    let u = ((v_int - v_mid) / v_span).clamp(-20.0, 20.0);
    let th = u.tanh();
    let v_target = v_mid + v_span * th;
    let dv_dvint = 1.0 - th * th;

    let g_out = 1.0 / r_out.max(1.0);
    // Current leaving n_out to GND: g_out * (v_out - v_target)
    // Linearized: g_out * v_out - (g_out * dv_dvint) * v_int = g_out * (v_target - dv_dvint * v_int)
    stamp_g(a, dim, n_out, 0, g_out);
    stamp_vccs(a, dim, n_out, 0, n_int, 0, -g_out * dv_dvint);
    let i_rhs = g_out * (v_target - dv_dvint * v_int);
    if n_out > 0 {
        b[n_out - 1] += i_rhs;
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn stamp_ldo(
    a: &mut [f64],
    b: &mut [f64],
    dim: usize,
    x: &[f64],
    n_in: usize,
    n_out: usize,
    n_gnd: usize,
    n_en: Option<usize>,
    v_ref: f64,
    v_drop: f64,
    iq: f64,
    r_out: f64,
) {
    let v_in = node_v(x, n_in) - node_v(x, n_gnd);
    let v_out = node_v(x, n_out) - node_v(x, n_gnd);
    let v_en = n_en.map(|ne| node_v(x, ne) - node_v(x, n_gnd));

    let (v_reg, dvreg_dvin, dvreg_dven) = ldo_reg_eval(v_in, v_en, v_ref, v_drop);
    let g_out = 1.0 / r_out.max(0.01);

    // Output current flowing OUT of n_out into load: i_out = g_out * (v_reg - v_out)
    // KCL at n_out (current leaving n_out to GND): -i_out = g_out * (v_out - v_reg)
    let i_out_0 = g_out * (v_reg - v_out);
    // Linearized: i_out = i_out_0 + g_out*dvreg_dvin*(d_vin) + g_out*dvreg_dven*(d_ven) - g_out*(d_vout)
    let i_out_const = i_out_0 - g_out * (dvreg_dvin * v_in + dvreg_dven * v_en.unwrap_or(0.0) - v_out);

    // Stamp -i_out leaving n_out (entering n_gnd):
    stamp_g(a, dim, n_out, n_gnd, g_out);
    stamp_vccs(a, dim, n_out, n_gnd, n_in, n_gnd, -g_out * dvreg_dvin);
    if let Some(ne) = n_en {
        stamp_vccs(a, dim, n_out, n_gnd, ne, n_gnd, -g_out * dvreg_dven);
    }
    stamp_rhs(b, n_out, n_gnd, -i_out_const);

    // Input current entering n_in (leaving n_in to n_gnd): i_in = i_out + i_q * tanh(v_in / 0.5)
    let uq = (v_in / 0.5).clamp(-20.0, 20.0);
    let thq = uq.tanh();
    let iq_val = iq * thq;
    let diq_dvin = iq * (1.0 - thq * thq) / 0.5;
    let iq_const = iq_val - diq_dvin * v_in;

    // Stamp i_in leaving n_in to n_gnd (preserves exact KCL: i_in = i_out + i_q):
    stamp_vccs(a, dim, n_in, n_gnd, n_in, n_gnd, g_out * dvreg_dvin + diq_dvin);
    stamp_vccs(a, dim, n_in, n_gnd, n_out, n_gnd, -g_out);
    if let Some(ne) = n_en {
        stamp_vccs(a, dim, n_in, n_gnd, ne, n_gnd, g_out * dvreg_dven);
    }
    stamp_rhs(b, n_in, n_gnd, i_out_const + iq_const);
}

/// Extract DC Operating Point results including exact per-component power & thermal rise.
#[inline(never)]
fn build_op_result(circuit: &Circuit, netlist: &SpiceNetlist, x: &[f64], iterations: usize) -> OpResult {
    let mut node_voltages = BTreeMap::new();
    node_voltages.insert("GND".to_string(), 0.0);
    for net in &circuit.nets {
        if let Some(nid) = netlist.node_id(&net.name) {
            node_voltages.insert(net.name.clone(), node_v(x, nid));
        }
    }

    let mut source_currents = BTreeMap::new();
    for elem in &netlist.elements {
        if let SpiceElem::VSource { name, branch, .. } = elem {
            source_currents.insert(name.clone(), x[netlist.num_nodes + *branch]);
        }
    }

    let mut part_powers = Vec::new();
    let mut total_power_w = 0.0;

    for elem in &netlist.elements {
        match elem {
            SpiceElem::Resistor { part_idx: Some(p_idx), n1, n2, r, .. } => {
                let dv = node_v(x, *n1) - node_v(x, *n2);
                let i = dv / *r;
                let p = (dv * i).abs();
                let part = &circuit.parts[*p_idx];
                total_power_w += p;
                part_powers.push(PartPower {
                    designator: part.designator.clone(),
                    power_w: p,
                    current_a: i.abs(),
                    voltage_drop_v: dv.abs(),
                    temp_rise_c: p * part.spec.rtheta_ja,
                    max_power_w: part.spec.max_power_w,
                });
            }
            SpiceElem::Diode { part_idx: Some(p_idx), n_a, n_k, is, n_id, vz, .. } => {
                let vd = node_v(x, *n_a) - node_v(x, *n_k);
                let (id, _) = diode_iv(vd, *is, *n_id, *vz);
                let p = (vd * id).abs();
                let part = &circuit.parts[*p_idx];
                total_power_w += p;
                part_powers.push(PartPower {
                    designator: part.designator.clone(),
                    power_w: p,
                    current_a: id.abs(),
                    voltage_drop_v: vd.abs(),
                    temp_rise_c: p * part.spec.rtheta_ja,
                    max_power_w: part.spec.max_power_w,
                });
            }
            SpiceElem::Ldo { part_idx: Some(p_idx), n_in, n_out, n_gnd, n_en, v_ref, v_drop, iq, r_out, .. } => {
                let v_in = node_v(x, *n_in) - node_v(x, *n_gnd);
                let v_out = node_v(x, *n_out) - node_v(x, *n_gnd);
                let v_en = n_en.map(|ne| node_v(x, ne) - node_v(x, *n_gnd));
                let (v_reg, _, _) = ldo_reg_eval(v_in, v_en, *v_ref, *v_drop);
                let i_out = ((v_reg - v_out) / r_out.max(0.01)).max(0.0);
                let iq_eff = *iq * (v_in / 0.5).clamp(-20.0, 20.0).tanh();
                let p = ((v_in - v_out) * i_out + v_in * iq_eff).abs();
                let part = &circuit.parts[*p_idx];
                let rtheta = part.param("rtheta").unwrap_or(part.spec.rtheta_ja);
                total_power_w += p;
                part_powers.push(PartPower {
                    designator: part.designator.clone(),
                    power_w: p,
                    current_a: i_out + iq_eff,
                    voltage_drop_v: (v_in - v_out).abs(),
                    temp_rise_c: p * rtheta,
                    max_power_w: part.spec.max_power_w,
                });
            }
            SpiceElem::VSwitch { part_idx: Some(p_idx), n1, n2, n_cp, n_cn, r_on, r_off, v_th, v_hyst, .. } => {
                let v_s = node_v(x, *n1) - node_v(x, *n2);
                let v_c = node_v(x, *n_cp) - node_v(x, *n_cn);
                let (g, _) = vswitch_eval(v_c, *r_on, *r_off, *v_th, *v_hyst);
                let i = g * v_s;
                let p = (v_s * i).abs();
                let part = &circuit.parts[*p_idx];
                total_power_w += p;
                part_powers.push(PartPower {
                    designator: part.designator.clone(),
                    power_w: p,
                    current_a: i.abs(),
                    voltage_drop_v: v_s.abs(),
                    temp_rise_c: p * part.spec.rtheta_ja,
                    max_power_w: part.spec.max_power_w,
                });
            }
            _ => {}
        }
    }

    OpResult {
        node_voltages,
        source_currents,
        part_powers,
        total_power_w,
        iterations,
    }
}

/// Run DC operating point alone (useful for ERC/power estimation even if `sim` has no explicit `op`).
pub fn run_dc_op(circuit: &Circuit) -> Result<OpResult, String> {
    let netlist = compile_spice(circuit)?;
    let (x, iters) = solve_dc_point(&netlist, None, None)?;
    Ok(build_op_result(circuit, &netlist, &x, iters))
}

fn apply_param_sweep_value(circuit: &mut Circuit, target: &str, val: f64) -> Result<(), String> {
    if let Some((part_des, param_key)) = target.split_once('.') {
        if let Some(p) = circuit
            .parts
            .iter_mut()
            .find(|p| p.designator.eq_ignore_ascii_case(part_des))
        {
            p.params.insert(param_key.to_ascii_lowercase(), val);
            return Ok(());
        }
        return Err(format!("param_sweep target part '{part_des}' not found"));
    }

    if let Some(p) = circuit
        .parts
        .iter_mut()
        .find(|p| p.designator.eq_ignore_ascii_case(target))
    {
        p.numeric_value = Some(val);
        return Ok(());
    }

    let v_alias = format!("V_{target}");
    if let Some(src) = circuit.sim.sources.iter_mut().find(|s| {
        s.name.eq_ignore_ascii_case(target)
            || s.name.eq_ignore_ascii_case(&v_alias)
            || s.pos_net.eq_ignore_ascii_case(target)
    }) {
        match &mut src.waveform {
            Waveform::Dc(v) => *v = val,
            Waveform::Ac { dc, .. } => *dc = val,
            Waveform::Sin { offset, .. } => *offset = val,
            Waveform::TwoTone { offset, .. } => *offset = val,
            Waveform::Step { v2, .. } => *v2 = val,
            Waveform::Pulse { v2, .. } => *v2 = val,
            Waveform::Pwl(pts) => {
                for (_, y) in pts {
                    *y = val;
                }
            }
        }
        return Ok(());
    }

    Err(format!("param_sweep target '{target}' not found in parts or sources"))
}

#[inline(never)]
fn run_param_sweep(
    circuit: &Circuit,
    target: &str,
    start: f64,
    stop: f64,
    points: usize,
    log_scale: bool,
    probes: &[String],
) -> Result<ParamSweepResult, String> {
    let n_pts = points.clamp(2, 100);
    let mut probe_nets: Vec<String> = if probes.is_empty() {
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
    // Ensure every OpVoltageRange asserted net is sampled for yield & Cpk analysis
    for a in &circuit.sim.assertions {
        if let SimAssertion::OpVoltageRange { net, .. } = a
            && !probe_nets.iter().any(|p| p.eq_ignore_ascii_case(net))
        {
            probe_nets.push(net.clone());
        }
    }

    let ac_cfg = circuit.sim.analyses.iter().find_map(|a| {
        if let AnalysisSpec::Ac {
            f_start,
            f_stop,
            points,
            input_source,
            output_net,
            ..
        } = a
        {
            Some((*f_start, *f_stop, *points, input_source.clone(), output_net.clone()))
        } else {
            None
        }
    });

    let tran_cfg = circuit.sim.analyses.iter().find_map(|a| {
        if let AnalysisSpec::Transient {
            t_start,
            t_stop,
            t_step,
            uic,
            probes,
        } = a
        {
            Some((*t_start, *t_stop, *t_step, *uic, probes.clone()))
        } else {
            None
        }
    });

    let mut out_points = Vec::with_capacity(n_pts);
    for k in 0..n_pts {
        let frac = (k as f64) / ((n_pts - 1) as f64);
        let val = if log_scale {
            let ls = start.log10();
            let le = stop.log10();
            10.0_f64.powf(ls + frac * (le - ls))
        } else {
            start + frac * (stop - start)
        };

        let mut c_mod = circuit.clone();
        apply_param_sweep_value(&mut c_mod, target, val)?;
        let nl = compile_spice(&c_mod)?;
        let (x_op, _) = if !c_mod.sim.sources.is_empty() {
            solve_dc_point(&nl, None, None)?
        } else {
            (vec![0.0; nl.dim()], 0)
        };

        let mut op_voltages = BTreeMap::new();
        for p in &probe_nets {
            if let Some(nid) = nl.node_id(p) {
                op_voltages.insert(p.clone(), node_v(&x_op, nid));
            }
        }

        let (ac_cutoff_hz, ac_passband_db) = if let Some((f0, f1, pts, ref inp, ref out_net)) = ac_cfg {
            let ac_res = crate::spice_ac::run_ac_analysis(&nl, &x_op, f0, f1, pts, inp, out_net)?;
            (ac_res.cutoff_3db_hz, Some(ac_res.passband_db))
        } else {
            (None, None)
        };

        let mut tran_summary = BTreeMap::new();
        if let Some((t0, t1, ts, uic, ref tprobes)) = tran_cfg {
            let tr = crate::spice_tran::run_transient_analysis(&c_mod, &nl, &x_op, t0, t1, ts, uic, tprobes)?;
            for (ch, st) in tr.stats {
                tran_summary.insert(ch, st.avg);
            }
        }

        out_points.push(ParamSweepPoint {
            param_value: val,
            op_voltages,
            ac_cutoff_hz,
            ac_passband_db,
            tran_summary,
        });
    }

    Ok(ParamSweepResult {
        target: target.to_string(),
        log_scale,
        points: out_points,
    })
}

/// Run all analyses configured inside `circuit.sim` (DC OP, DC Sweep, AC, Transient) and evaluate assertions.
pub fn run_all_simulations(circuit: &Circuit) -> Result<SimReport, String> {
    let netlist = compile_spice(circuit)?;
    let mut report = SimReport::default();

    // Always compute DC OP if any analysis or source exists
    let (x_op, op_iters) = if !circuit.sim.sources.is_empty() {
        solve_dc_point(&netlist, None, None)?
    } else {
        (vec![0.0; netlist.dim()], 0)
    };

    if !circuit.sim.sources.is_empty() {
        report.op = Some(build_op_result(circuit, &netlist, &x_op, op_iters));
    }

    for analysis in &circuit.sim.analyses {
        match analysis {
            AnalysisSpec::Op => {
                // Already computed into report.op
            }
            AnalysisSpec::DcSweep {
                source_name,
                start,
                stop,
                step,
                probes,
            } => {
                let mut sweep_values = Vec::new();
                let probe_nets: Vec<String> = if probes.is_empty() {
                    circuit
                        .nets
                        .iter()
                        .filter(|n| !n.is_ground)
                        .take(4)
                        .map(|n| n.name.clone())
                        .collect()
                } else {
                    probes.clone()
                };
                let mut traces: BTreeMap<String, Vec<f64>> = probe_nets
                    .iter()
                    .map(|p| (p.clone(), Vec::new()))
                    .collect();

                let dir = if *stop >= *start { 1.0 } else { -1.0 };
                let s = step.abs().max(1e-6);
                let n_steps = (((stop - start).abs() / s).round() as usize).clamp(1, 2000);
                let mut prev_x: Option<Vec<f64>> = None;

                for k in 0..=n_steps {
                    let val = if k == n_steps { *stop } else { start + dir * (k as f64) * s };
                    let (sol, _) = solve_dc_point(&netlist, Some((source_name, val)), prev_x.as_deref())?;
                    sweep_values.push(val);
                    for p in &probe_nets {
                        let v = netlist.node_id(p).map(|nid| node_v(&sol, nid)).unwrap_or(0.0);
                        if let Some(vec) = traces.get_mut(p) {
                            vec.push(v);
                        }
                    }
                    prev_x = Some(sol);
                }

                report.dc_sweeps.push(DcSweepResult {
                    source_name: source_name.clone(),
                    sweep_values,
                    traces,
                });
            }
            AnalysisSpec::Ac {
                f_start,
                f_stop,
                points,
                input_source,
                output_net,
                max_peak_db,
            } => {
                let mut res = crate::spice_ac::run_ac_analysis(
                    &netlist,
                    &x_op,
                    *f_start,
                    *f_stop,
                    *points,
                    input_source,
                    output_net,
                )?;
                res.max_peak_db = *max_peak_db;
                report.ac.push(res);
            }
            AnalysisSpec::Transient {
                t_start,
                t_stop,
                t_step,
                uic,
                probes,
            } => {
                let need_states = circuit.sim.analyses.iter().any(|a| {
                    matches!(
                        a,
                        AnalysisSpec::Efficiency { .. }
                            | AnalysisSpec::Inrush { .. }
                            | AnalysisSpec::PowerQuality { .. }
                    )
                }) || circuit
                    .sim
                    .assertions
                    .iter()
                    .any(|a| matches!(a, SimAssertion::InrushMax { .. }))
                    || circuit.parts.iter().any(|p| {
                        p.spec.kind == PartKind::Inductor
                            && p.param("i_sat").or_else(|| p.param("isat")).is_some()
                    });
                let res = crate::spice_tran::run_transient_with_states(
                    circuit,
                    &netlist,
                    &x_op,
                    *t_start,
                    *t_stop,
                    *t_step,
                    *uic,
                    probes,
                    need_states,
                )?;
                report.transients.push(res);
            }
            AnalysisSpec::TempSweep {
                t_start_c,
                t_stop_c,
                step_c,
                probes,
            } => {
                let probe_nets: Vec<String> = if probes.is_empty() {
                    circuit
                        .nets
                        .iter()
                        .filter(|n| !n.is_ground)
                        .take(4)
                        .map(|n| n.name.clone())
                        .collect()
                } else {
                    probes.clone()
                };
                let mut temps_c = Vec::new();
                let mut traces: BTreeMap<String, Vec<f64>> = probe_nets
                    .iter()
                    .map(|p| (p.clone(), Vec::new()))
                    .collect();

                let dir = if *t_stop_c >= *t_start_c { 1.0 } else { -1.0 };
                let s = step_c.abs().max(0.5);
                let n_steps = (((t_stop_c - t_start_c).abs() / s).round() as usize).clamp(1, 200);
                let mut prev_x: Option<Vec<f64>> = Some(x_op.clone());

                for k in 0..=n_steps {
                    let tc = if k == n_steps { *t_stop_c } else { t_start_c + dir * (k as f64) * s };
                    let nl_t = netlist_at_temp(&netlist, circuit, tc);
                    let (sol, _) = solve_dc_point(&nl_t, None, prev_x.as_deref())?;
                    temps_c.push(tc);
                    for p in &probe_nets {
                        let v = nl_t.node_id(p).map(|nid| node_v(&sol, nid)).unwrap_or(0.0);
                        if let Some(vec) = traces.get_mut(p) {
                            vec.push(v);
                        }
                    }
                    prev_x = Some(sol);
                }

                report.temp_sweeps.push(TempSweepResult { temps_c, traces });
            }
            AnalysisSpec::MonteCarlo {
                runs,
                tol_override,
                seed,
                probes,
            } => {
                let mc = run_monte_carlo(circuit, &netlist, &x_op, *runs, *tol_override, *seed, probes)?;
                report.monte_carlo.push(mc);
            }
            AnalysisSpec::Noise {
                f_start,
                f_stop,
                points,
                output_net,
                ref_signal_vrms,
            } => {
                let res = crate::spice_ac::run_noise_analysis(
                    &netlist,
                    &x_op,
                    *f_start,
                    *f_stop,
                    *points,
                    output_net,
                    *ref_signal_vrms,
                )?;
                report.noise.push(res);
            }
            AnalysisSpec::Fft { probes, points } => {
                let Some(tr) = report.transients.first() else {
                    return Err("fft analysis requires a preceding 'tran' simulation".to_string());
                };
                let target_nets: Vec<String> = if probes.is_empty() {
                    tr.traces.keys().cloned().collect()
                } else {
                    probes.clone()
                };
                for net_name in target_nets {
                    let fft_res = crate::spice_tran::compute_transient_fft(tr, &net_name, *points)?;
                    report.fft.push(fft_res);
                }
            }
            AnalysisSpec::ParamSweep {
                target,
                start,
                stop,
                points,
                log_scale,
                probes,
            } => {
                let ps = run_param_sweep(circuit, target, *start, *stop, *points, *log_scale, probes)?;
                report.param_sweeps.push(ps);
            }
            AnalysisSpec::SParam {
                f_start,
                f_stop,
                points,
                z0_ohm,
                port1_net,
                port2_net,
            } => {
                let sp = crate::spice_ac::run_sparam_analysis(
                    &netlist,
                    &x_op,
                    *f_start,
                    *f_stop,
                    *points,
                    *z0_ohm,
                    port1_net,
                    port2_net,
                )?;
                report.sparams.push(sp);
            }
            AnalysisSpec::WorstCaseCorner {
                t_min_c,
                t_max_c,
                tol_override,
                probes,
            } => {
                let wc = run_worst_case_corners(
                    circuit,
                    &netlist,
                    &x_op,
                    *t_min_c,
                    *t_max_c,
                    *tol_override,
                    probes,
                )?;
                report.worst_case_corners.push(wc);
            }
            AnalysisSpec::Stability { .. } => {
                // Stability margins are extracted on every AC curve and audited via `audit_ac_stability`
            }
            AnalysisSpec::Pdn {
                rail_net,
                z_target_ohm,
                f_start,
                f_stop,
                points,
            } => {
                let p = crate::spice_ac::run_pdn_analysis(
                    circuit,
                    &netlist,
                    &x_op,
                    rail_net,
                    *z_target_ohm,
                    *f_start,
                    *f_stop,
                    *points,
                )?;
                report.pdn.push(p);
            }
            AnalysisSpec::Impedance {
                is_input,
                node_net,
                f_start,
                f_stop,
                points,
            } => {
                let z = crate::spice_ac::run_impedance_analysis(
                    &netlist, &x_op, *is_input, node_net, *f_start, *f_stop, *points,
                )?;
                report.impedances.push(z);
            }
            AnalysisSpec::Psrr {
                supply_net,
                output_net,
                min_db,
                f_start,
                f_stop,
                points,
            } => {
                let p = crate::spice_ac::run_psrr_analysis(
                    &netlist, &x_op, supply_net, output_net, *min_db, *f_start, *f_stop, *points,
                )?;
                report.psrr.push(p);
            }
            AnalysisSpec::Sensitivity { output_net } => {
                let s = run_dc_sensitivity(&netlist, &x_op, output_net)?;
                report.sensitivity.push(s);
            }
            AnalysisSpec::TransferFunction { output_net, input_source } => {
                let tf = run_transfer_function(&netlist, &x_op, output_net, input_source)?;
                report.transfer_functions.push(tf);
            }
            AnalysisSpec::Efficiency {
                input_source,
                load_part,
                min_eff_pct,
                window_pct,
            } => {
                let eff = run_efficiency_analysis(
                    &netlist,
                    &x_op,
                    report.transients.first(),
                    input_source,
                    load_part,
                    *min_eff_pct,
                    *window_pct,
                )?;
                report.efficiency.push(eff);
            }
            AnalysisSpec::Eye {
                input_source,
                output_net,
                bitrate_bps,
                bits,
                rise_s,
                min_eye_pct,
            } => {
                let eye = run_eye_analysis(
                    circuit,
                    &netlist,
                    &x_op,
                    input_source,
                    output_net,
                    *bitrate_bps,
                    *bits,
                    *rise_s,
                    *min_eye_pct,
                )?;
                report.eye.push(eye);
            }
            AnalysisSpec::Inrush {
                source_name,
                max_i_a,
                max_i2t,
            } => {
                let inr = run_inrush_analysis(
                    &netlist,
                    &x_op,
                    report.transients.first(),
                    source_name,
                    *max_i_a,
                    *max_i2t,
                )?;
                report.inrush.push(inr);
            }
            AnalysisSpec::PowerQuality {
                source_name,
                freq_hz,
                min_pf,
                max_thd_pct,
            } => {
                let pq = run_power_quality_analysis(
                    &netlist,
                    report.transients.first(),
                    source_name,
                    *freq_hz,
                    *min_pf,
                    *max_thd_pct,
                )?;
                report.power_quality.push(pq);
            }
            AnalysisSpec::ElectroThermal {
                max_iter,
                tol_c,
                runaway_c,
            } => {
                let board = crate::pcb::auto_place_pcb(circuit, 0);
                let (et, _, _) =
                    run_electro_thermal_cosim(circuit, &board, &[], *max_iter, *tol_c, *runaway_c)?;
                report.electro_thermal = Some(et);
            }
        }
    }

    // Power inductor core saturation & ripple current audit (`i_sat=` / `isat=`)
    for (pi, part) in circuit.parts.iter().enumerate() {
        if part.spec.kind != PartKind::Inductor {
            continue;
        }
        let Some(i_sat) = part.param("i_sat").or_else(|| part.param("isat")) else {
            continue;
        };
        if i_sat <= 1e-9 {
            continue;
        }
        let Some(branch) = netlist.elements.iter().find_map(|e| match e {
            SpiceElem::Inductor { part_idx: Some(idx), branch, .. } if *idx == pi => Some(*branch),
            _ => None,
        }) else {
            continue;
        };
        let col = netlist.num_nodes + branch;
        let i_op = x_op.get(col).copied().unwrap_or(0.0);
        let mut i_peak = i_op.abs();
        let mut i_min = i_op;
        let mut i_max = i_op;
        let mut has_tran = false;
        for tr in &report.transients {
            if tr.state_dim > col && tr.states_flat.len() == tr.time_s.len() * tr.state_dim && !tr.time_s.is_empty() {
                let d = tr.state_dim;
                for k in 0..tr.time_s.len() {
                    let cur = tr.states_flat[k * d + col];
                    if !has_tran {
                        i_min = cur;
                        i_max = cur;
                        has_tran = true;
                    } else {
                        i_min = i_min.min(cur);
                        i_max = i_max.max(cur);
                    }
                    i_peak = i_peak.max(cur.abs());
                }
            }
        }
        let i_ripple = (i_max - i_min).max(0.0);
        let sat_pct = (i_peak / i_sat) * 100.0;
        let status = if sat_pct > 100.0 {
            "error"
        } else if sat_pct > 80.0 {
            "warning"
        } else {
            "pass"
        };
        report.inductor_saturation.push(InductorSatReport {
            designator: part.designator.clone(),
            i_peak_a: i_peak,
            i_min_a: i_min,
            i_ripple_a: i_ripple,
            i_sat_a: i_sat,
            sat_pct,
            status: status.to_string(),
        });
    }

    // Evaluate assertions
    for assertion in &circuit.sim.assertions {
        match assertion {
            SimAssertion::OpVoltageRange { net, min_v, max_v } => {
                let actual = report
                    .op
                    .as_ref()
                    .and_then(|op| {
                        op.node_voltages
                            .iter()
                            .find(|(k, _)| k.eq_ignore_ascii_case(net))
                            .map(|(_, &v)| v)
                    })
                    .unwrap_or(f64::NAN);
                let passed = actual.is_finite() && actual >= *min_v && actual <= *max_v;
                report.assertions.push(AssertionOutcome {
                    description: format!("op V({net}) in [{min_v}V..{max_v}V]"),
                    passed,
                    actual,
                });
            }
            SimAssertion::AcCutoffRange { net, min_hz, max_hz } => {
                let actual = report
                    .ac
                    .iter()
                    .find(|a| a.output_net.eq_ignore_ascii_case(net))
                    .and_then(|a| a.cutoff_3db_hz)
                    .unwrap_or(f64::NAN);
                let passed = actual.is_finite() && actual >= *min_hz && actual <= *max_hz;
                report.assertions.push(AssertionOutcome {
                    description: format!("ac fc({net}) in [{min_hz}Hz..{max_hz}Hz]"),
                    passed,
                    actual,
                });
            }
            SimAssertion::NoiseRmsRange { net, min_v, max_v } => {
                let actual = report
                    .noise
                    .iter()
                    .find(|n| n.output_net.eq_ignore_ascii_case(net))
                    .map(|n| n.total_rms_v)
                    .unwrap_or(f64::NAN);
                let passed = actual.is_finite() && actual >= *min_v && actual <= *max_v;
                report.assertions.push(AssertionOutcome {
                    description: format!("noise rms({net}) in [{min_v}V..{max_v}V]"),
                    passed,
                    actual,
                });
            }
            SimAssertion::FftThdMax { net, max_thd_pct } => {
                let actual = report
                    .fft
                    .iter()
                    .find(|f| f.net_name.eq_ignore_ascii_case(net))
                    .map(|f| f.thd_pct)
                    .unwrap_or(f64::NAN);
                let passed = actual.is_finite() && actual <= *max_thd_pct;
                report.assertions.push(AssertionOutcome {
                    description: format!("fft thd({net}) < {max_thd_pct:.3}%"),
                    passed,
                    actual,
                });
            }
            SimAssertion::FftThdRange { net, min_thd_pct, max_thd_pct } => {
                let actual = report
                    .fft
                    .iter()
                    .find(|f| f.net_name.eq_ignore_ascii_case(net))
                    .map(|f| f.thd_pct)
                    .unwrap_or(f64::NAN);
                let passed = actual.is_finite() && actual >= *min_thd_pct && actual <= *max_thd_pct;
                report.assertions.push(AssertionOutcome {
                    description: format!("fft thd({net}) in [{min_thd_pct:.3}%..{max_thd_pct:.3}%]"),
                    passed,
                    actual,
                });
            }
            SimAssertion::TranOvershootMax { net, max_pct } => {
                let actual = find_tran_stat(&report, net)
                    .and_then(|st| st.overshoot_pct)
                    .unwrap_or(f64::NAN);
                report.assertions.push(AssertionOutcome {
                    description: format!("tran overshoot({net}) < {max_pct:.2}%"),
                    passed: actual.is_finite() && actual <= *max_pct,
                    actual,
                });
            }
            SimAssertion::TranRiseTimeMax { net, max_s } => {
                let actual = find_tran_stat(&report, net)
                    .and_then(|st| st.rise_time_s)
                    .unwrap_or(f64::NAN);
                report.assertions.push(AssertionOutcome {
                    description: format!("tran rise_time({net}) < {}", crate::math::format_eng(*max_s, "s")),
                    passed: actual.is_finite() && actual <= *max_s,
                    actual,
                });
            }
            SimAssertion::TranSettlingTimeMax { net, max_s } => {
                let actual = find_tran_stat(&report, net)
                    .and_then(|st| st.settling_time_s)
                    .unwrap_or(f64::NAN);
                report.assertions.push(AssertionOutcome {
                    description: format!("tran settling_time({net}) < {}", crate::math::format_eng(*max_s, "s")),
                    passed: actual.is_finite() && actual <= *max_s,
                    actual,
                });
            }
            SimAssertion::InrushMax { source_name, max_i_a } => {
                let alt = format!("V_{source_name}");
                let actual = report
                    .inrush
                    .iter()
                    .find(|r| r.source_name.eq_ignore_ascii_case(source_name) || r.source_name.eq_ignore_ascii_case(&alt))
                    .map(|r| r.i_peak_a)
                    .or_else(|| {
                        run_inrush_analysis(&netlist, &x_op, report.transients.first(), source_name, *max_i_a, None)
                            .ok()
                            .map(|r| r.i_peak_a)
                    })
                    .unwrap_or(f64::NAN);
                report.assertions.push(AssertionOutcome {
                    description: format!("inrush({source_name}) < {}", crate::math::format_eng(*max_i_a, "A")),
                    passed: actual.is_finite() && actual <= *max_i_a,
                    actual,
                });
            }
        }
    }

    Ok(report)
}

#[inline(never)]
fn find_tran_stat<'a>(report: &'a SimReport, net: &str) -> Option<&'a ChannelStats> {
    report.transients.iter().find_map(|tr| {
        tr.stats
            .iter()
            .find(|(k, _)| k.eq_ignore_ascii_case(net))
            .map(|(_, st)| st)
    })
}

/// Deterministic Box-Muller Gaussian PRNG for reproducible Monte Carlo tolerance analysis.
struct McRng(u64);
impl McRng {
    fn new(seed: u64) -> Self {
        Self(seed.max(1) ^ 0x9E37_79B9_7F4A_7C15)
    }
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
    fn next_uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64)).clamp(1e-12, 1.0 - 1e-12)
    }
    /// Standard normal sample clamped to `[-3.0, +3.0]` sigma (3-sigma tolerance band).
    fn next_gauss_clamped(&mut self) -> f64 {
        let u1 = self.next_uniform();
        let u2 = self.next_uniform();
        let z = (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos();
        z.clamp(-3.0, 3.0) / 3.0 // Normalized to [-1, +1] where ±1 corresponds to ±tol
    }
}

fn summarize_samples(nominal: f64, samples: &[f64]) -> McChannelStats {
    if samples.is_empty() {
        return McChannelStats {
            nominal,
            min: nominal,
            max: nominal,
            mean: nominal,
            std_dev: 0.0,
        };
    }
    let mut min_v = f64::INFINITY;
    let mut max_v = f64::NEG_INFINITY;
    let mut sum = 0.0;
    for &v in samples {
        min_v = min_v.min(v);
        max_v = max_v.max(v);
        sum += v;
    }
    let mean = sum / (samples.len() as f64);
    let var = samples.iter().map(|&v| (v - mean).powi(2)).sum::<f64>() / (samples.len() as f64);
    McChannelStats {
        nominal,
        min: min_v,
        max: max_v,
        mean,
        std_dev: var.sqrt(),
    }
}

#[inline(never)]
fn run_monte_carlo(
    circuit: &Circuit,
    base: &SpiceNetlist,
    x_nom: &[f64],
    runs: usize,
    tol_override: Option<f64>,
    seed: u64,
    probes: &[String],
) -> Result<MonteCarloResult, String> {
    let mut probe_nets: Vec<String> = if probes.is_empty() {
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
    // Ensure every OpVoltageRange asserted net is sampled for yield & Cpk analysis
    for a in &circuit.sim.assertions {
        if let SimAssertion::OpVoltageRange { net, .. } = a
            && !probe_nets.iter().any(|p| p.eq_ignore_ascii_case(net))
        {
            probe_nets.push(net.clone());
        }
    }

    let mut samples: BTreeMap<String, Vec<f64>> = probe_nets
        .iter()
        .map(|p| (p.clone(), Vec::with_capacity(runs)))
        .collect();

    // Check if an AC analysis is also configured so MC can report cutoff-frequency spread!
    let first_ac = circuit.sim.analyses.iter().find_map(|a| {
        if let AnalysisSpec::Ac { f_start, f_stop, points, input_source, output_net, .. } = a {
            Some((*f_start, *f_stop, (*points).min(80), input_source.clone(), output_net.clone()))
        } else {
            None
        }
    });
    let mut ac_fc_samples: Vec<f64> = Vec::new();
    let nom_ac_fc = if let Some((fs, fe, pts, ref inp, ref outn)) = first_ac {
        crate::spice_ac::run_ac_analysis(base, x_nom, fs, fe, pts, inp, outn)
            .ok()
            .and_then(|a| a.cutoff_3db_hz)
    } else {
        None
    };

    let mut rng = McRng::new(seed);
    let mut assertions_passed = 0usize;
    let mut assertions_total = 0usize;
    let mut runs_all_passed = 0usize;
    let mut has_checked_assertions = false;

    for _run in 0..runs {
        let mut nl = base.clone();
        for elem in &mut nl.elements {
            match elem {
                SpiceElem::Resistor { part_idx, r, .. } => {
                    let tol = part_idx
                        .and_then(|idx| circuit.parts.get(idx))
                        .and_then(|p| p.param("tol"))
                        .or(tol_override)
                        .unwrap_or(0.01); // 1% default resistor tolerance
                    let factor = 1.0 + rng.next_gauss_clamped() * tol;
                    *r = (*r * factor).max(1e-6);
                }
                SpiceElem::Capacitor { part_idx, c, .. } => {
                    let tol = part_idx
                        .and_then(|idx| circuit.parts.get(idx))
                        .and_then(|p| p.param("tol"))
                        .or(tol_override)
                        .unwrap_or(0.05); // 5% default C0G/X7R tolerance
                    let factor = 1.0 + rng.next_gauss_clamped() * tol;
                    *c = (*c * factor).max(1e-15);
                }
                SpiceElem::Inductor { part_idx, l, .. } => {
                    let tol = part_idx
                        .and_then(|idx| circuit.parts.get(idx))
                        .and_then(|p| p.param("tol"))
                        .or(tol_override)
                        .unwrap_or(0.10);
                    let factor = 1.0 + rng.next_gauss_clamped() * tol;
                    *l = (*l * factor).max(1e-12);
                }
                SpiceElem::Ldo { part_idx, v_ref, .. } => {
                    let tol = part_idx
                        .and_then(|idx| circuit.parts.get(idx))
                        .and_then(|p| p.param("tol"))
                        .or(tol_override.map(|t| t.min(0.02)))
                        .unwrap_or(0.01);
                    let factor = 1.0 + rng.next_gauss_clamped() * tol;
                    *v_ref = (*v_ref * factor).max(0.5);
                }
                _ => {}
            }
        }

        let (sol, _) = solve_dc_point(&nl, None, Some(x_nom))?;
        for p in &probe_nets {
            let v = nl.node_id(p).map(|nid| node_v(&sol, nid)).unwrap_or(0.0);
            if let Some(vec) = samples.get_mut(p) {
                vec.push(v);
            }
        }

        let run_ac_fc = if let Some((fs, fe, pts, ref inp, ref outn)) = first_ac {
            let fc = crate::spice_ac::run_ac_analysis(&nl, &sol, fs, fe, pts, inp, outn)
                .ok()
                .and_then(|a| a.cutoff_3db_hz);
            if let Some(f) = fc {
                ac_fc_samples.push(f);
            }
            fc
        } else {
            None
        };

        let mut run_ok = true;
        for a in &circuit.sim.assertions {
            assertions_total += 1;
            let ok = match a {
                SimAssertion::OpVoltageRange { net, min_v, max_v } => {
                    has_checked_assertions = true;
                    let v = nl.node_id(net).map(|nid| node_v(&sol, nid)).unwrap_or(f64::NAN);
                    v.is_finite() && v >= *min_v && v <= *max_v
                }
                SimAssertion::AcCutoffRange { min_hz, max_hz, .. } => {
                    has_checked_assertions = true;
                    run_ac_fc.is_some_and(|f| f >= *min_hz && f <= *max_hz)
                }
                SimAssertion::NoiseRmsRange { .. }
                | SimAssertion::FftThdMax { .. }
                | SimAssertion::FftThdRange { .. }
                | SimAssertion::TranOvershootMax { .. }
                | SimAssertion::TranRiseTimeMax { .. }
                | SimAssertion::TranSettlingTimeMax { .. }
                | SimAssertion::InrushMax { .. } => true,
            };
            if ok {
                assertions_passed += 1;
            } else {
                run_ok = false;
            }
        }
        if run_ok {
            runs_all_passed += 1;
        }
    }

    let mut channels = BTreeMap::new();
    for p in &probe_nets {
        let nom = base.node_id(p).map(|nid| node_v(x_nom, nid)).unwrap_or(0.0);
        let vals = samples.get(p).map(Vec::as_slice).unwrap_or(&[]);
        channels.insert(p.clone(), summarize_samples(nom, vals));
    }

    let ac_cutoff_hz = nom_ac_fc.map(|nom| summarize_samples(nom, &ac_fc_samples));

    // Compute Six-Sigma Cpk & manufacturing yield for every OpVoltageRange / AcCutoffRange assertion
    let compute_yield = |metric: String, vals: &[f64], lsl: Option<f64>, usl: Option<f64>| -> McYieldSpec {
        let st = summarize_samples(vals.first().copied().unwrap_or(0.0), vals);
        let pass = vals
            .iter()
            .filter(|&&v| {
                v.is_finite()
                    && lsl.is_none_or(|lo| v >= lo)
                    && usl.is_none_or(|hi| v <= hi)
            })
            .count();
        let yield_pct = if vals.is_empty() { 0.0 } else { (pass as f64 / vals.len() as f64) * 100.0 };
        let cpk = if st.std_dev > 1e-12 {
            match (lsl, usl) {
                (Some(lo), Some(hi)) => Some(((hi - st.mean) / (3.0 * st.std_dev)).min((st.mean - lo) / (3.0 * st.std_dev))),
                (None, Some(hi)) => Some((hi - st.mean) / (3.0 * st.std_dev)),
                (Some(lo), None) => Some((st.mean - lo) / (3.0 * st.std_dev)),
                (None, None) => None,
            }
        } else if yield_pct >= 100.0 {
            Some(99.99)
        } else {
            Some(0.0)
        };
        McYieldSpec {
            metric,
            lsl,
            usl,
            mean: st.mean,
            std_dev: st.std_dev,
            yield_pct,
            cpk,
            samples: vals.to_vec(),
        }
    };

    let mut yields = Vec::new();
    for a in &circuit.sim.assertions {
        match a {
            SimAssertion::OpVoltageRange { net, min_v, max_v } => {
                if let Some((_, vals)) = samples.iter().find(|(k, _)| k.eq_ignore_ascii_case(net)) {
                    yields.push(compute_yield(format!("V({net})"), vals, Some(*min_v), Some(*max_v)));
                }
            }
            SimAssertion::AcCutoffRange { net, min_hz, max_hz } if !ac_fc_samples.is_empty() => {
                yields.push(compute_yield(format!("fc({net})"), &ac_fc_samples, Some(*min_hz), Some(*max_hz)));
            }
            _ => {}
        }
    }
    let overall_yield_pct = if has_checked_assertions && runs > 0 {
        (runs_all_passed as f64 / runs as f64) * 100.0
    } else {
        100.0
    };

    Ok(MonteCarloResult {
        runs,
        seed,
        tol_pct: tol_override.unwrap_or(0.05) * 100.0,
        channels,
        ac_cutoff_hz,
        assertions_passed,
        assertions_total,
        overall_yield_pct,
        yields,
        raw_samples: samples,
    })
}

fn scale_spice_elem(elem: &mut SpiceElem, factor: f64) {
    match elem {
        SpiceElem::Resistor { r, .. } => *r = (*r * factor).max(1e-6),
        SpiceElem::Capacitor { c, .. } => *c = (*c * factor).max(1e-15),
        SpiceElem::Inductor { l, .. } => *l = (*l * factor).max(1e-12),
        SpiceElem::Ldo { v_ref, .. } => *v_ref = (*v_ref * factor).max(0.5),
        _ => {}
    }
}

/// Deterministic sensitivity-driven Extreme Value / Worst-Case Corner Analysis in O(K + 2M) solves.
#[inline(never)]
fn run_worst_case_corners(
    circuit: &Circuit,
    base: &SpiceNetlist,
    x_nom: &[f64],
    t_min_c: f64,
    t_max_c: f64,
    tol_override: Option<f64>,
    probes: &[String],
) -> Result<WorstCaseCornerResult, String> {
    let mut probe_nets: Vec<String> = if probes.is_empty() {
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
    // Ensure every OpVoltageRange asserted net is sampled for yield & Cpk analysis
    for a in &circuit.sim.assertions {
        if let SimAssertion::OpVoltageRange { net, .. } = a
            && !probe_nets.iter().any(|p| p.eq_ignore_ascii_case(net))
        {
            probe_nets.push(net.clone());
        }
    }

    // Collect all tolerance-bearing component parameters (element index, label, relative tolerance)
    let mut tol_params: Vec<(usize, String, f64)> = Vec::new();
    for (idx, elem) in base.elements.iter().enumerate() {
        let info = match elem {
            SpiceElem::Resistor { part_idx, .. } => part_idx.and_then(|pi| {
                circuit.parts.get(pi).map(|p| {
                    let tol = p.param("tol").or(tol_override).unwrap_or(0.01);
                    (p.designator.clone(), tol)
                })
            }),
            SpiceElem::Capacitor { part_idx, .. } => part_idx.and_then(|pi| {
                circuit.parts.get(pi).map(|p| {
                    let tol = p.param("tol").or(tol_override).unwrap_or(0.05);
                    (p.designator.clone(), tol)
                })
            }),
            SpiceElem::Inductor { part_idx, .. } => part_idx.and_then(|pi| {
                circuit.parts.get(pi).map(|p| {
                    let tol = p.param("tol").or(tol_override).unwrap_or(0.10);
                    (p.designator.clone(), tol)
                })
            }),
            SpiceElem::Ldo { part_idx, .. } => part_idx.and_then(|pi| {
                circuit.parts.get(pi).map(|p| {
                    let tol = p.param("tol").or(tol_override.map(|t| t.min(0.02))).unwrap_or(0.01);
                    (p.designator.clone(), tol)
                })
            }),
            _ => None,
        };
        if let Some((label, tol)) = info
            && tol > 1e-9
        {
            tol_params.push((idx, label, tol));
        }
    }

    let first_ac = circuit.sim.analyses.iter().find_map(|a| {
        if let AnalysisSpec::Ac {
            f_start,
            f_stop,
            points,
            input_source,
            output_net,
            ..
        } = a
        {
            Some((*f_start, *f_stop, (*points).min(120), input_source.clone(), output_net.clone()))
        } else {
            None
        }
    });

    let nom_v: Vec<f64> = probe_nets
        .iter()
        .map(|p| base.node_id(p).map(|nid| node_v(x_nom, nid)).unwrap_or(0.0))
        .collect();
    let nom_ac_fc = if let Some((fs, fe, pts, ref inp, ref outn)) = first_ac {
        crate::spice_ac::run_ac_analysis(base, x_nom, fs, fe, pts, inp, outn)
            .ok()
            .and_then(|a| a.cutoff_3db_hz)
    } else {
        None
    };

    let mut solves_count = 1usize; // Nominal OP already solved
    let eps = 0.005_f64; // +0.5% local finite-difference perturbation

    // Sensitivity pass: O(K) solves -> partial derivatives dV/dp_k and dfc/dp_k
    let mut sens_v: Vec<Vec<f64>> = vec![vec![0.0; tol_params.len()]; probe_nets.len()];
    let mut sens_fc: Vec<f64> = vec![0.0; tol_params.len()];

    for (k, &(elem_idx, _, _)) in tol_params.iter().enumerate() {
        let mut nl_p = base.clone();
        scale_spice_elem(&mut nl_p.elements[elem_idx], 1.0 + eps);
        let (sol_p, _) = solve_dc_point(&nl_p, None, Some(x_nom))?;
        solves_count += 1;
        for (pi, pnet) in probe_nets.iter().enumerate() {
            let vp = nl_p.node_id(pnet).map(|nid| node_v(&sol_p, nid)).unwrap_or(0.0);
            sens_v[pi][k] = (vp - nom_v[pi]) / eps;
        }
        if let (Some(nom_fc), Some((fs, fe, pts, inp, outn))) = (nom_ac_fc, first_ac.as_ref())
            && let Ok(ac_p) = crate::spice_ac::run_ac_analysis(&nl_p, &sol_p, *fs, *fe, *pts, inp, outn)
            && let Some(fc_p) = ac_p.cutoff_3db_hz
        {
            sens_fc[k] = (fc_p - nom_fc) / eps;
        }
    }

    // Temperature extreme sensitivity (2 solves when t_min_c < t_max_c)
    let has_temp_span = (t_max_c - t_min_c).abs() > 0.1;
    let mut t_low_v = nom_v.clone();
    let mut t_high_v = nom_v.clone();
    let mut t_low_fc = nom_ac_fc;
    let mut t_high_fc = nom_ac_fc;
    if has_temp_span {
        for (tc, out_v, out_fc) in [
            (t_min_c, &mut t_low_v, &mut t_low_fc),
            (t_max_c, &mut t_high_v, &mut t_high_fc),
        ] {
            let nl_t = netlist_at_temp(base, circuit, tc);
            let (sol_t, _) = solve_dc_point(&nl_t, None, Some(x_nom))?;
            solves_count += 1;
            for (pi, pnet) in probe_nets.iter().enumerate() {
                out_v[pi] = nl_t.node_id(pnet).map(|nid| node_v(&sol_t, nid)).unwrap_or(0.0);
            }
            if let Some((fs, fe, pts, inp, outn)) = first_ac.as_ref() {
                *out_fc = crate::spice_ac::run_ac_analysis(&nl_t, &sol_t, *fs, *fe, *pts, inp, outn)
                    .ok()
                    .and_then(|a| a.cutoff_3db_hz);
            }
        }
    }

    let build_corner_nl = |signs: &[f64], tc: f64| -> (SpiceNetlist, String) {
        let mut nl = if (tc - 27.0).abs() > 0.1 {
            netlist_at_temp(base, circuit, tc)
        } else {
            base.clone()
        };
        let mut tags = Vec::new();
        for (&(elem_idx, ref label, tol), &sgn) in tol_params.iter().zip(signs.iter()) {
            if sgn.abs() > 0.5 {
                let factor = 1.0 + sgn * tol;
                scale_spice_elem(&mut nl.elements[elem_idx], factor);
                if tags.len() < 6 {
                    let sign_ch = if sgn > 0.0 { '+' } else { '-' };
                    tags.push(format!("{label}:{sign_ch}{:.1}%", tol * 100.0));
                }
            }
        }
        tags.push(format!("T:{tc:.0}C"));
        (nl, tags.join(", "))
    };

    let mut channels = BTreeMap::new();
    for (pi, pnet) in probe_nets.iter().enumerate() {
        let nom = nom_v[pi];
        let mut min_signs = vec![0.0_f64; tol_params.len()];
        let mut max_signs = vec![0.0_f64; tol_params.len()];
        let mut rss_sq = 0.0_f64;
        for (k, &(_, _, tol)) in tol_params.iter().enumerate() {
            let dv = sens_v[pi][k];
            rss_sq += (dv * tol).powi(2);
            if dv.abs() > 1e-9 {
                min_signs[k] = if dv > 0.0 { -1.0 } else { 1.0 };
                max_signs[k] = if dv > 0.0 { 1.0 } else { -1.0 };
            }
        }
        let temp_min_c = if has_temp_span {
            let mut best = (27.0_f64, nom);
            if t_low_v[pi] < best.1 {
                best = (t_min_c, t_low_v[pi]);
            }
            if t_high_v[pi] < best.1 {
                best = (t_max_c, t_high_v[pi]);
            }
            best.0
        } else {
            t_min_c
        };
        let temp_max_c = if has_temp_span {
            let mut best = (27.0_f64, nom);
            if t_low_v[pi] > best.1 {
                best = (t_min_c, t_low_v[pi]);
            }
            if t_high_v[pi] > best.1 {
                best = (t_max_c, t_high_v[pi]);
            }
            best.0
        } else {
            t_max_c
        };
        if has_temp_span {
            let dt_dev = (t_low_v[pi] - nom).abs().max((t_high_v[pi] - nom).abs());
            rss_sq += dt_dev * dt_dev;
        }

        let (nl_min, min_desc) = build_corner_nl(&min_signs, temp_min_c);
        let (sol_min, _) = solve_dc_point(&nl_min, None, Some(x_nom))?;
        solves_count += 1;
        let v_min = nl_min.node_id(pnet).map(|nid| node_v(&sol_min, nid)).unwrap_or(nom);

        let (nl_max, max_desc) = build_corner_nl(&max_signs, temp_max_c);
        let (sol_max, _) = solve_dc_point(&nl_max, None, Some(x_nom))?;
        solves_count += 1;
        let v_max = nl_max.node_id(pnet).map(|nid| node_v(&sol_max, nid)).unwrap_or(nom);

        channels.insert(
            pnet.clone(),
            CornerChannelStats {
                nominal: nom,
                wc_min: v_min.min(v_max).min(nom),
                wc_max: v_min.max(v_max).max(nom),
                rss_delta: rss_sq.sqrt(),
                min_corner_desc: min_desc,
                max_corner_desc: max_desc,
            },
        );
    }

    let ac_cutoff_hz = if let (Some(nom_fc), Some((fs, fe, pts, inp, outn))) =
        (nom_ac_fc, first_ac.as_ref())
    {
        let mut min_signs = vec![0.0_f64; tol_params.len()];
        let mut max_signs = vec![0.0_f64; tol_params.len()];
        let mut rss_sq = 0.0_f64;
        for (k, &(_, _, tol)) in tol_params.iter().enumerate() {
            let df = sens_fc[k];
            rss_sq += (df * tol).powi(2);
            if df.abs() > 1e-6 {
                min_signs[k] = if df > 0.0 { -1.0 } else { 1.0 };
                max_signs[k] = if df > 0.0 { 1.0 } else { -1.0 };
            }
        }
        let tc_min = if has_temp_span {
            let mut best = (27.0_f64, nom_fc);
            if let Some(f) = t_low_fc
                && f < best.1
            {
                best = (t_min_c, f);
            }
            if let Some(f) = t_high_fc
                && f < best.1
            {
                best = (t_max_c, f);
            }
            best.0
        } else {
            t_min_c
        };
        let tc_max = if has_temp_span {
            let mut best = (27.0_f64, nom_fc);
            if let Some(f) = t_low_fc
                && f > best.1
            {
                best = (t_min_c, f);
            }
            if let Some(f) = t_high_fc
                && f > best.1
            {
                best = (t_max_c, f);
            }
            best.0
        } else {
            t_max_c
        };

        let (nl_min, min_desc) = build_corner_nl(&min_signs, tc_min);
        let (sol_min, _) = solve_dc_point(&nl_min, None, Some(x_nom))?;
        solves_count += 1;
        let fc_min = crate::spice_ac::run_ac_analysis(&nl_min, &sol_min, *fs, *fe, *pts, inp, outn)
            .ok()
            .and_then(|a| a.cutoff_3db_hz)
            .unwrap_or(nom_fc);

        let (nl_max, max_desc) = build_corner_nl(&max_signs, tc_max);
        let (sol_max, _) = solve_dc_point(&nl_max, None, Some(x_nom))?;
        solves_count += 1;
        let fc_max = crate::spice_ac::run_ac_analysis(&nl_max, &sol_max, *fs, *fe, *pts, inp, outn)
            .ok()
            .and_then(|a| a.cutoff_3db_hz)
            .unwrap_or(nom_fc);

        Some(CornerChannelStats {
            nominal: nom_fc,
            wc_min: fc_min.min(fc_max).min(nom_fc),
            wc_max: fc_min.max(fc_max).max(nom_fc),
            rss_delta: rss_sq.sqrt(),
            min_corner_desc: min_desc,
            max_corner_desc: max_desc,
        })
    } else {
        None
    };

    Ok(WorstCaseCornerResult {
        t_min_c,
        t_max_c,
        tol_pct: tol_override.unwrap_or(0.05) * 100.0,
        param_count: tol_params.len() + usize::from(has_temp_span),
        solves_count,
        channels,
        ac_cutoff_hz,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::parse_kirch;

    #[test]
    fn test_divider_power_conservation() {
        let dsl = r#"
            parts {
                R1: res_0603 = 1k
                R2: res_0603 = 2k
                R3: res_0603 = 2k
            }
            nets {
                VIN  { R1.1 }
                VMID { R1.2, R2.1, R3.1 }
                GND  { R2.2, R3.2 }
            }
            sim {
                supply VIN = dc(10V)
                op
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let op = run_dc_op(&c).unwrap();
        // R2 || R3 = 1k => VMID = 5.0V, I_total = 5 mA, P_total = 50 mW
        let vmid = op.node_voltages["VMID"];
        assert!((vmid - 5.0).abs() < 1e-6, "expected 5.0V, got {vmid}");
        let i_src = -op.source_currents["V_VIN"];
        let p_supplied = 10.0 * i_src;
        assert!((p_supplied - 0.05).abs() < 1e-6);
        assert!(
            (op.total_power_w - p_supplied).abs() < 1e-7,
            "power conservation violated: dissipated={} vs supplied={}",
            op.total_power_w,
            p_supplied
        );
    }

    #[test]
    fn test_diode_shockley_exponential_iv() {
        let dsl = r#"
            parts {
                R1: res_0603 = 1k
                D1: diode_sod123 = 1N4148 (is=2.52e-9, n=1.75)
            }
            nets {
                VIN { R1.1 }
                VD  { R1.2, D1.A }
                GND { D1.K }
            }
            sim {
                supply VIN = dc(5V)
                op
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let op = run_dc_op(&c).unwrap();
        let vd = op.node_voltages["VD"];
        let i_r = (5.0 - vd) / 1000.0;
        let i_shockley = 2.52e-9 * ((vd / (1.75 * VT)).exp() - 1.0);
        // Verify exact Shockley KCL balance to < 0.01%
        assert!(vd > 0.55 && vd < 0.78, "unexpected silicon diode Vf={vd}");
        assert!(
            ((i_r - i_shockley) / i_r).abs() < 1e-4,
            "Shockley mismatch: i_r={i_r}, i_shockley={i_shockley}"
        );
    }

    #[test]
    fn test_opamp_inverting_and_noninverting_gain() {
        // Inverting amplifier: Gain = -Rf/Rin = -10k/2k = -5.0
        let inv_dsl = r#"
            parts {
                U1: opamp_soic8 = TL071
                R1: res_0603 = 2k
                R2: res_0603 = 10k
            }
            nets {
                VIN  { R1.1 }
                VN   { R1.2, R2.1, U1.INM }
                VOUT { R2.2, U1.OUT }
                GND  { U1.INP }
            }
            sim {
                supply VIN = dc(1.0V)
                op
            }
        "#;
        let c1 = parse_kirch(inv_dsl).unwrap();
        let op1 = run_dc_op(&c1).unwrap();
        let vout1 = op1.node_voltages["VOUT"];
        assert!(
            (vout1 - (-5.0)).abs() / 5.0 < 0.002,
            "inverting gain error: expected -5.0V, got {vout1}"
        );

        // Non-inverting amplifier: Gain = 1 + Rf/Rg = 1 + 9k/1k = 10.0
        let noninv_dsl = r#"
            parts {
                U1: opamp_soic8 = TL071
                R1: res_0603 = 1k
                R2: res_0603 = 9k
            }
            nets {
                VIN  { U1.INP }
                VN   { U1.INM, R1.1, R2.1 }
                VOUT { U1.OUT, R2.2 }
                GND  { R1.2 }
            }
            sim {
                supply VIN = dc(0.5V)
                op
            }
        "#;
        let c2 = parse_kirch(noninv_dsl).unwrap();
        let op2 = run_dc_op(&c2).unwrap();
        let vout2 = op2.node_voltages["VOUT"];
        assert!(
            (vout2 - 5.0).abs() / 5.0 < 0.002,
            "non-inverting gain error: expected 5.0V, got {vout2}"
        );
    }

    #[test]
    fn test_ldo_regulation_and_dropout_sweep() {
        let dsl = r#"
            parts {
                U1: ldo_sot223 = AMS1117-3.3 (vout=3.3V, vdrop=1.1V, iq=5mA)
                RL: res_0603 = 330
            }
            nets {
                VIN  { U1.IN }
                VOUT { U1.OUT, RL.1 }
                GND  { U1.GND, RL.2 }
            }
            sim {
                supply VIN = dc(5.0V)
                op
                dc V_VIN 1V..5.5V step 0.5V probe(VOUT)
                assert op V(VOUT) in 3.25V..3.35V
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let rep = run_all_simulations(&c).unwrap();
        let op = rep.op.as_ref().unwrap();
        assert!((op.node_voltages["VOUT"] - 3.3).abs() < 0.02);
        assert!(rep.assertions[0].passed);
        // Check dropout at VIN=2.5V -> VOUT ~ 1.4V
        let sweep = &rep.dc_sweeps[0];
        let v_at_2v5 = sweep.traces["VOUT"][3]; // 1.0, 1.5, 2.0, 2.5
        assert!(v_at_2v5 > 1.2 && v_at_2v5 < 1.6, "unexpected dropout V={v_at_2v5}");
    }

    #[test]
    fn test_nmos_saturation_current() {
        // Vgs = 3.5V, Vth = 1.5V, Kp = 0.04, lambda = 0 => Id = 0.5 * 0.04 * (2)^2 = 80mA
        // With RD = 25 Ohm from VDD = 5V => Vd = 5 - 0.08 * 25 = 3.0V > Vov (2.0V), so firmly in saturation!
        let dsl = r#"
            parts {
                Q1: nmos_sot23 = 2N7002 (vth=1.5V, kp=0.04, lambda=0)
                RD: res_0805 = 25
            }
            nets {
                VDD { RD.1 }
                VD  { RD.2, Q1.D }
                VG  { Q1.G }
                GND { Q1.S }
            }
            sim {
                supply VDD = dc(5.0V)
                supply VG  = dc(3.5V)
                op
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let op = run_dc_op(&c).unwrap();
        let vd = op.node_voltages["VD"];
        assert!((vd - 3.0).abs() < 1e-4, "expected NMOS saturation Vd=3.0V, got {vd}");
    }
}
