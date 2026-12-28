//! High-Speed PCB Signal Integrity (SI) engine:
//! IPC-2141 / Hammerstad-Jensen microstrip & stripline characteristic impedance (`Z0`, `Zdiff`),
//! trace-width synthesis, propagation delay, and differential pair intra-pair skew auditing.

use crate::circuit::{BoardSpec, Circuit, NetClass};
use crate::pcb::{CopperLayer, PcbBoard};

const ETA0: f64 = 376.730_313_668; // Free-space wave impedance (Ohms)
const C0_MM_PER_NS: f64 = 299.792_458; // Speed of light in mm/ns
const MM_PER_MIL: f64 = 0.0254;
const IPC2221_K_OUTER: f64 = 0.048;
const IPC2221_K_INNER: f64 = 0.024;
const IPC2221_B: f64 = 0.44;
const IPC2221_C: f64 = 0.725;

/// Microstrip Near-End Crosstalk (NEXT) coupling factor `K_b ≈ 1 / (1 + (s/h)^2)`,
/// where `spacing_mm` is center-to-center trace spacing `s` and `h_mm` is dielectric height `h`.
pub fn microstrip_crosstalk_kb(spacing_mm: f64, h_mm: f64) -> f64 {
    let ratio = spacing_mm.max(0.01) / h_mm.max(0.02);
    1.0 / (1.0 + ratio * ratio)
}

/// IPC-2221 copper trace temperature rise `ΔT` (°C) for current `current_a` (A),
/// trace width `width_mm` (mm), copper weight `copper_oz` (oz/ft²), and layer position.
pub fn ipc2221_temp_rise_c(current_a: f64, width_mm: f64, copper_oz: f64, is_inner: bool) -> f64 {
    let i = current_a.abs();
    if i <= 1e-9 {
        return 0.0;
    }
    let k = if is_inner { IPC2221_K_INNER } else { IPC2221_K_OUTER };
    let t_mil = (copper_oz.max(0.25) * 0.035) / MM_PER_MIL;
    let w_mil = width_mm.max(0.02) / MM_PER_MIL;
    let area_mil2 = w_mil * t_mil;
    let ratio = i / (k * area_mil2.powf(IPC2221_C));
    ratio.powf(1.0 / IPC2221_B)
}

/// IPC-2221 maximum continuous current capacity (A) for given trace width, copper weight, and target `ΔT` (°C).
pub fn ipc2221_ampacity_a(width_mm: f64, copper_oz: f64, delta_t_c: f64, is_inner: bool) -> f64 {
    let dt = delta_t_c.max(0.1);
    let k = if is_inner { IPC2221_K_INNER } else { IPC2221_K_OUTER };
    let t_mil = (copper_oz.max(0.25) * 0.035) / MM_PER_MIL;
    let w_mil = width_mm.max(0.02) / MM_PER_MIL;
    let area_mil2 = w_mil * t_mil;
    k * dt.powf(IPC2221_B) * area_mil2.powf(IPC2221_C)
}

/// IPC-2221 minimum required trace width (mm) to carry `current_a` (A) within `max_delta_t_c` (°C).
pub fn ipc2221_min_width_mm(current_a: f64, copper_oz: f64, max_delta_t_c: f64, is_inner: bool) -> f64 {
    let i = current_a.abs();
    if i <= 1e-9 {
        return 0.0;
    }
    let dt = max_delta_t_c.max(0.5);
    let k = if is_inner { IPC2221_K_INNER } else { IPC2221_K_OUTER };
    let t_mil = (copper_oz.max(0.25) * 0.035) / MM_PER_MIL;
    let area_mil2 = (i / (k * dt.powf(IPC2221_B))).powf(1.0 / IPC2221_C);
    (area_mil2 / t_mil) * MM_PER_MIL
}

/// Single-ended microstrip impedance & effective permittivity (Hammerstad-Jensen 1980).
/// All dimensions in mm (`w` = trace width, `h` = dielectric height, `t` = copper thickness).
#[derive(Debug, Clone, Copy)]
pub struct MicrostripResult {
    pub z0_ohm: f64,
    pub er_eff: f64,
    pub delay_ps_per_mm: f64,
}

/// Edge-coupled differential pair impedance result.
#[derive(Debug, Clone, Copy)]
pub struct DiffImpedanceResult {
    pub z0_ohm: f64,
    pub z_diff_ohm: f64,
    pub z_odd_ohm: f64,
    pub z_even_ohm: f64,
    pub er_eff: f64,
    pub delay_ps_per_mm: f64,
}

/// Compute Hammerstad-Jensen microstrip single-ended characteristic impedance `Z0` and `ε_eff`.
pub fn microstrip_z0(w_mm: f64, h_mm: f64, t_mm: f64, er: f64) -> MicrostripResult {
    let h = h_mm.max(0.02);
    let w = w_mm.max(0.02);
    let t = t_mm.max(0.0);
    let er_c = er.max(1.0);

    let u = w / h;
    // Finite copper thickness width correction (Hammerstad-Jensen 1980)
    let u_eff = if t > 1e-6 {
        let th = t / h;
        let coth_arg = (6.517 * u).sqrt().clamp(1e-4, 50.0);
        let coth = coth_arg.cosh() / coth_arg.sinh();
        let du1 = (th / std::f64::consts::PI)
            * (1.0 + (4.0 * std::f64::consts::E) / (th * coth * coth)).ln();
        let dur = 0.5 * (1.0 + 1.0 / (er_c - 1.0).max(0.0).sqrt().cosh()) * du1;
        (u + dur).max(1e-4)
    } else {
        u
    };

    // Effective permittivity ε_eff(u_eff, ε_r)
    let u4 = u_eff.powi(4);
    let a = 1.0
        + (1.0 / 49.0) * ((u4 + (u_eff / 52.0).powi(2)) / (u4 + 0.432)).ln()
        + (1.0 / 18.7) * (1.0 + (u_eff / 18.1).powi(3)).ln();
    let b = 0.564 * ((er_c - 0.9) / (er_c + 3.0)).powf(0.053);
    let er_eff = 0.5 * (er_c + 1.0)
        + 0.5 * (er_c - 1.0) * (1.0 + 10.0 / u_eff).powf(-a * b);

    // Free-space microstrip impedance Z01(u_eff)
    let f_u = 6.0 + (2.0 * std::f64::consts::PI - 6.0) * (-(30.666 / u_eff).powf(0.7528)).exp();
    let z01 = (ETA0 / (2.0 * std::f64::consts::PI))
        * (f_u / u_eff + (1.0 + (2.0 / u_eff).powi(2)).sqrt()).ln();

    let z0_ohm = z01 / er_eff.sqrt();
    let delay_ps_per_mm = (er_eff.sqrt() / C0_MM_PER_NS) * 1000.0;
    MicrostripResult {
        z0_ohm,
        er_eff,
        delay_ps_per_mm,
    }
}

/// Edge-coupled differential microstrip impedance (IPC-2141 / Hammerstad-Jensen).
pub fn microstrip_diff(w_mm: f64, gap_mm: f64, h_mm: f64, t_mm: f64, er: f64) -> DiffImpedanceResult {
    let single = microstrip_z0(w_mm, h_mm, t_mm, er);
    let h = h_mm.max(0.02);
    let s = gap_mm.max(0.02);
    let coupling = 1.0 - 0.48 * (-0.96 * s / h).exp();
    let z_diff = (2.0 * single.z0_ohm * coupling).max(1.0);
    let z_odd = 0.5 * z_diff;
    let z_even = (single.z0_ohm * single.z0_ohm) / z_odd.max(1e-6);
    DiffImpedanceResult {
        z0_ohm: single.z0_ohm,
        z_diff_ohm: z_diff,
        z_odd_ohm: z_odd,
        z_even_ohm: z_even,
        er_eff: single.er_eff,
        delay_ps_per_mm: single.delay_ps_per_mm,
    }
}

/// Symmetric stripline single-ended characteristic impedance `Z0` (IPC-2141 / Cohn).
/// `b_mm` is the total dielectric spacing between the two reference planes.
pub fn stripline_z0(w_mm: f64, b_mm: f64, t_mm: f64, er: f64) -> MicrostripResult {
    let b = b_mm.max(0.10);
    let w = w_mm.max(0.02);
    let t = t_mm.clamp(0.0, b * 0.4);
    let er_c = er.max(1.0);

    // IPC-2141 / Cohn formula blended smoothly with wide-trace Wheeler approximation
    let ratio = w / (b - t);
    let z0 = if ratio < 0.35 {
        let denom = (0.67 * std::f64::consts::PI * (0.8 * w + t)).max(1e-6);
        (60.0 / er_c.sqrt()) * ((4.0 * b) / denom).max(1.05).ln()
    } else {
        let cf = (2.0 / std::f64::consts::PI)
            * ((1.0 / (1.0 - t / b)).ln() * 2.0
                - (t / b) * ((1.0 / (1.0 - t / b).powi(2)) - 1.0).max(1e-9).ln().abs() * 0.25);
        let w_eff = w + ((b - t) / std::f64::consts::PI) * cf.max(0.0);
        (30.0 * std::f64::consts::PI / er_c.sqrt()) / (w_eff / (b - t) + 0.441)
    };
    let delay_ps_per_mm = (er_c.sqrt() / C0_MM_PER_NS) * 1000.0;
    MicrostripResult {
        z0_ohm: z0.max(1.0),
        er_eff: er_c,
        delay_ps_per_mm,
    }
}

/// Edge-coupled differential stripline impedance (IPC-2141).
pub fn stripline_diff(w_mm: f64, gap_mm: f64, b_mm: f64, t_mm: f64, er: f64) -> DiffImpedanceResult {
    let single = stripline_z0(w_mm, b_mm, t_mm, er);
    let b = b_mm.max(0.10);
    let s = gap_mm.max(0.02);
    let coupling = 1.0 - 0.347 * (-2.9 * s / b).exp();
    let z_diff = (2.0 * single.z0_ohm * coupling).max(1.0);
    let z_odd = 0.5 * z_diff;
    let z_even = (single.z0_ohm * single.z0_ohm) / z_odd.max(1e-6);
    DiffImpedanceResult {
        z0_ohm: single.z0_ohm,
        z_diff_ohm: z_diff,
        z_odd_ohm: z_odd,
        z_even_ohm: z_even,
        er_eff: single.er_eff,
        delay_ps_per_mm: single.delay_ps_per_mm,
    }
}

/// Synthesize microstrip trace width (mm) to achieve target single-ended `Z0` (Ohms) via monotonic bisection.
pub fn synthesize_microstrip_width(target_z0: f64, h_mm: f64, t_mm: f64, er: f64) -> f64 {
    let mut lo = 0.03_f64;
    let mut hi = (h_mm * 12.0).max(5.0);
    for _ in 0..48 {
        let mid = 0.5 * (lo + hi);
        let z = microstrip_z0(mid, h_mm, t_mm, er).z0_ohm;
        if z > target_z0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// Synthesize edge-coupled differential microstrip trace width (mm) for target `Zdiff` at given `gap_mm`.
pub fn synthesize_diff_width(target_zdiff: f64, gap_mm: f64, h_mm: f64, t_mm: f64, er: f64) -> f64 {
    let mut lo = 0.03_f64;
    let mut hi = (h_mm * 10.0).max(4.0);
    for _ in 0..48 {
        let mid = 0.5 * (lo + hi);
        let zd = microstrip_diff(mid, gap_mm, h_mm, t_mm, er).z_diff_ohm;
        if zd > target_zdiff {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

#[derive(Debug, Clone)]
pub struct StackupSummary {
    pub layers: u8,
    pub thickness_mm: f64,
    pub substrate_er: f64,
    pub copper_oz: f64,
    pub outer_h_mm: f64,
    pub default_microstrip_z0_ohm: f64,
    pub default_diff_z_ohm: f64,
    pub inner_stripline_z0_ohm: Option<f64>,
    pub recommended_50ohm_width_mm: f64,
    pub recommended_90ohm_diff_width_mm: f64,
}

#[derive(Debug, Clone)]
pub struct NetImpedanceReport {
    pub net_name: String,
    pub topology: String, // "microstrip" | "stripline" | "diff_microstrip" | "diff_stripline"
    pub trace_width_mm: f64,
    pub diff_gap_mm: Option<f64>,
    pub computed_z_ohm: f64,
    pub target_z_ohm: Option<f64>,
    pub deviation_pct: Option<f64>,
    pub recommended_width_mm: Option<f64>,
    pub routed_length_mm: f64,
    pub prop_delay_ps: f64,
}

#[derive(Debug, Clone)]
pub struct DiffPairSkewReport {
    pub pair_name: String,
    pub net_p: String,
    pub net_n: String,
    pub length_p_mm: f64,
    pub length_n_mm: f64,
    pub skew_mm: f64,
    pub skew_ps: f64,
    pub z_diff_ohm: f64,
}

#[derive(Debug, Clone)]
pub struct TraceAmpacityReport {
    pub net_name: String,
    pub current_a: f64,
    pub trace_width_mm: f64,
    pub is_inner: bool,
    pub delta_t_c: f64,
    pub ampacity_10c_a: f64,
    pub recommended_width_10c_mm: f64,
    pub recommended_width_20c_mm: f64,
}

#[derive(Debug, Clone)]
pub struct CrosstalkPairReport {
    pub net_a: String,
    pub net_b: String,
    pub layer: String,
    pub parallel_length_mm: f64,
    pub spacing_mm: f64,
    pub min_3w_spacing_mm: f64,
    pub kb_ratio: f64,
    pub crosstalk_pct: f64,
    pub violates_3w: bool,
}

#[derive(Debug, Clone)]
pub struct IrDropReport {
    pub net_name: String,
    pub rail_voltage_v: f64,
    pub current_a: f64,
    pub trace_length_mm: f64,
    pub via_count: usize,
    pub resistance_ohm: f64,
    pub voltage_drop_mv: f64,
    pub drop_pct: f64,
    pub joule_loss_mw: f64,
    pub exceeds_limit: bool,
}

#[derive(Debug, Clone)]
pub struct PostRouteSiReport {
    pub net_name: String,
    pub length_mm: f64,
    pub z0_ohm: f64,
    pub td_ps: f64,
    pub r_source_ohm: f64,
    pub r_load_ohm: f64,
    pub overshoot_pct: f64,
    pub max_overshoot_pct: f64,
    pub recommended_series_r_ohm: f64,
    pub exceeds_limit: bool,
}

#[derive(Debug, Clone)]
pub struct BusSkewMember {
    pub net_name: String,
    pub length_mm: f64,
    pub add_length_mm: f64,
}

#[derive(Debug, Clone)]
pub struct BusSkewReport {
    pub group_name: String,
    pub tol_mm: f64,
    pub min_length_mm: f64,
    pub max_length_mm: f64,
    pub skew_mm: f64,
    pub skew_ps: f64,
    pub exceeds_tol: bool,
    pub members: Vec<BusSkewMember>,
}

#[derive(Debug, Clone)]
pub struct StubAuditReport {
    pub net_name: String,
    pub kind: String,
    pub layer: String,
    pub length_mm: f64,
    pub eps_eff: f64,
    pub f_null_ghz: f64,
    pub x_mm: f64,
    pub y_mm: f64,
    pub exceeds_limit: bool,
}

#[derive(Debug, Clone)]
pub struct ReturnPathReport {
    pub net_name: String,
    pub layer: String,
    pub cause: String,
    pub cross_mm: f64,
    pub detour_mm: f64,
    pub delta_l_nh: f64,
    pub x_mm: f64,
    pub y_mm: f64,
    pub exceeds_limit: bool,
}

#[derive(Debug, Clone)]
pub struct DiffCouplingReport {
    pub pair_name: String,
    pub net_p: String,
    pub net_n: String,
    pub target_gap_mm: f64,
    pub coupled_length_mm: f64,
    pub total_length_mm: f64,
    pub coupled_pct: f64,
    pub max_uncoupled_mm: f64,
    pub avg_gap_mm: f64,
    pub exceeds_limit: bool,
}

#[derive(Debug, Clone)]
pub struct InsertionLossReport {
    pub net_name: String,
    pub topology: String,
    pub length_mm: f64,
    pub z0_ohm: f64,
    pub alpha_1ghz_db_cm: f64,
    pub il_1ghz_db: f64,
    pub il_5ghz_db: f64,
    pub il_10ghz_db: f64,
}

#[derive(Debug, Clone)]
pub struct ViaImpedanceReport {
    pub net_name: String,
    pub x_mm: f64,
    pub y_mm: f64,
    pub drill_mm: f64,
    pub pad_mm: f64,
    pub antipad_mm: f64,
    pub l_via_nh: f64,
    pub c_via_pf: f64,
    pub z_via_ohm: f64,
    pub target_z0_ohm: f64,
    pub mismatch_pct: f64,
    pub gamma_mag: f64,
    pub exceeds_limit: bool,
}

#[derive(Debug, Clone)]
pub struct ReturnViaReport {
    pub net_name: String,
    pub x_mm: f64,
    pub y_mm: f64,
    pub nearest_gnd_via_mm: f64,
    pub exceeds_limit: bool,
}

#[derive(Debug, Clone)]
pub struct SignalIntegrityReport {
    pub stackup: StackupSummary,
    pub nets: Vec<NetImpedanceReport>,
    pub diff_pairs: Vec<DiffPairSkewReport>,
    pub ampacity: Vec<TraceAmpacityReport>,
    pub crosstalk: Vec<CrosstalkPairReport>,
    pub ir_drop: Vec<IrDropReport>,
    pub post_route_si: Vec<PostRouteSiReport>,
    pub bus_skew: Vec<BusSkewReport>,
    pub stubs: Vec<StubAuditReport>,
    pub return_path: Vec<ReturnPathReport>,
    pub diff_coupling: Vec<DiffCouplingReport>,
    pub insertion_loss: Vec<InsertionLossReport>,
    pub via_impedance: Vec<ViaImpedanceReport>,
    pub return_vias: Vec<ReturnViaReport>,
}

/// Howard Johnson / Bogatin 3D via parasitic inductance (nH), capacitance (pF), characteristic
/// impedance `Z_via = sqrt(L/C)` (Ohms), mismatch % vs `target_z0_ohm`, and reflection `|Gamma|`.
pub fn calc_via_impedance(
    thickness_mm: f64,
    drill_mm: f64,
    pad_mm: f64,
    antipad_mm: f64,
    er: f64,
    target_z0_ohm: f64,
) -> (f64, f64, f64, f64, f64) {
    let h_in = thickness_mm.max(0.1) / 25.4;
    let d_in = drill_mm.max(0.05) / 25.4;
    let d1_in = pad_mm.max(drill_mm + 0.05) / 25.4;
    let d2_in = antipad_mm.max(pad_mm + 0.05) / 25.4;
    let l_nh = 5.08 * h_in * ((4.0 * h_in / d_in).max(1.001).ln() + 1.0);
    let c_pf = (1.41 * er.max(1.0) * h_in * d1_in) / (d2_in - d1_in);
    let z_via = (1000.0 * l_nh / c_pf.max(1e-9)).sqrt();
    let z0 = target_z0_ohm.max(1.0);
    let mismatch_pct = ((z_via - z0).abs() / z0) * 100.0;
    let gamma = (z_via - z0).abs() / (z_via + z0);
    (l_nh, c_pf, z_via, mismatch_pct, gamma)
}

/// Copper electromagnetic skin depth in micrometers: `delta(f) = sqrt(rho_Cu / (pi * f * mu_0))`.
pub fn copper_skin_depth_um(freq_hz: f64) -> f64 {
    const RHO_CU: f64 = 1.724e-8;
    const MU_0: f64 = 4.0e-7 * std::f64::consts::PI;
    (RHO_CU / (std::f64::consts::PI * freq_hz.max(1.0) * MU_0)).sqrt() * 1e6
}

/// Conductor skin-effect attenuation in dB/cm (`alpha_c(f) ∝ sqrt(f)` with optional surface roughness factor >= 1.0).
pub fn conductor_loss_db_per_cm(freq_hz: f64, width_mm: f64, z0_ohm: f64, roughness: f64) -> f64 {
    const RHO_CU: f64 = 1.724e-8;
    const MU_0: f64 = 4.0e-7 * std::f64::consts::PI;
    const NP_TO_DB: f64 = 8.685_889_638;
    let rs = (std::f64::consts::PI * freq_hz.max(1.0) * MU_0 * RHO_CU).sqrt() * roughness.max(1.0);
    let w_m = (width_mm.max(0.02)) * 1e-3;
    (NP_TO_DB * rs) / (z0_ohm.max(1.0) * w_m * 100.0)
}

/// Dielectric polarization attenuation in dB/cm (`alpha_d(f) ∝ f * tan(delta)`).
pub fn dielectric_loss_db_per_cm(freq_hz: f64, er: f64, er_eff: f64, tan_delta: f64) -> f64 {
    const C0: f64 = 299_792_458.0;
    const NP_TO_DB: f64 = 8.685_889_638;
    let fill = if (er - 1.0).abs() > 1e-6 {
        (er * (er_eff - 1.0).max(0.0)) / (er_eff.max(1.0).sqrt() * (er - 1.0))
    } else {
        er_eff.max(1.0).sqrt()
    };
    NP_TO_DB * (std::f64::consts::PI * freq_hz.max(1.0) / C0) * fill * tan_delta.max(0.0) * 0.01
}

/// Quarter-wave stub resonance notch frequency in GHz: `f_null = c / (4 * L_mm * sqrt(eps_eff))`.
pub fn quarter_wave_null_ghz(stub_length_mm: f64, eps_eff: f64) -> f64 {
    const C_MM_GHZ: f64 = 299.792458;
    let l = stub_length_mm.max(1e-4);
    C_MM_GHZ / (4.0 * l * eps_eff.max(1.0).sqrt())
}

/// Copper trace DC resistance (`Ohms`) with temperature coefficient (`rho_20C = 1.724e-8 Ohm*m`, `alpha = 0.00393 /K`).
/// Uses standard copper foil thickness `t_mm = copper_oz * 0.035` (1 oz = 35 um).
pub fn copper_trace_resistance_ohm(length_mm: f64, width_mm: f64, copper_oz: f64, temp_c: f64) -> f64 {
    const RHO_20C: f64 = 1.724e-8;
    const ALPHA_CU: f64 = 0.00393;
    let rho = RHO_20C * (1.0 + ALPHA_CU * (temp_c - 20.0)).max(0.5);
    let t_mm = (copper_oz * 0.035).max(0.008);
    let w_mm = width_mm.max(0.02);
    (rho * 1e3 * length_mm.max(0.0)) / (w_mm * t_mm)
}

/// Plated through-hole via barrel DC resistance (`Ohms`, assuming standard 25 um copper barrel plating).
pub fn via_resistance_ohm(drill_mm: f64, board_thickness_mm: f64, temp_c: f64) -> f64 {
    const RHO_20C: f64 = 1.724e-8;
    const ALPHA_CU: f64 = 0.00393;
    const PLATING_MM: f64 = 0.025;
    let rho = RHO_20C * (1.0 + ALPHA_CU * (temp_c - 20.0)).max(0.5);
    let area_mm2 = std::f64::consts::PI * (drill_mm.max(0.1) + PLATING_MM) * PLATING_MM;
    (rho * 1e3 * board_thickness_mm.max(0.2)) / area_mm2
}

/// IPC-2221B Table 6-1 (B4 — External conductors with permanent polymer coating / soldermask)
/// minimum electrical clearance in millimeters for peak voltage difference `delta_v`.
pub fn ipc2221b_min_clearance_mm(delta_v: f64) -> f64 {
    let v = delta_v.abs();
    if v <= 15.0 {
        0.10
    } else if v <= 100.0 {
        0.13
    } else if v <= 150.0 {
        0.40
    } else if v <= 300.0 {
        0.80
    } else if v <= 500.0 {
        1.50
    } else {
        1.50 + 0.00305 * (v - 500.0)
    }
}

/// Compute stackup impedance summary from `BoardSpec`.
pub fn compute_stackup_summary(board: &BoardSpec) -> StackupSummary {
    let h = board.outer_dielectric_h_mm();
    let t = board.copper_thickness_mm();
    let er = board.substrate_er;
    let ms = microstrip_z0(board.rules.trace_mm, h, t, er);
    let diff = microstrip_diff(board.rules.diff_width_mm, board.rules.diff_gap_mm, h, t, er);
    let sl = if board.layers >= 4 {
        Some(stripline_z0(board.rules.trace_mm, board.inner_dielectric_b_mm(), t, er).z0_ohm)
    } else {
        None
    };
    StackupSummary {
        layers: board.layers,
        thickness_mm: board.thickness_mm,
        substrate_er: er,
        copper_oz: board.copper_oz,
        outer_h_mm: h,
        default_microstrip_z0_ohm: ms.z0_ohm,
        default_diff_z_ohm: diff.z_diff_ohm,
        inner_stripline_z0_ohm: sl,
        recommended_50ohm_width_mm: synthesize_microstrip_width(50.0, h, t, er),
        recommended_90ohm_diff_width_mm: synthesize_diff_width(90.0, board.rules.diff_gap_mm, h, t, er),
    }
}

/// Run full Signal Integrity impedance & differential skew analysis on a routed board.
pub fn analyze_signal_integrity(circuit: &Circuit, board: &PcbBoard) -> SignalIntegrityReport {
    let bspec = &circuit.board;
    let stackup = compute_stackup_summary(bspec);
    let h = bspec.outer_dielectric_h_mm();
    let b = bspec.inner_dielectric_b_mm();
    let t = bspec.copper_thickness_mm();
    let er = bspec.substrate_er;

    // Accumulate routed length & inner-layer fraction per net
    let mut net_len = vec![0.0_f64; circuit.nets.len()];
    let mut net_inner_len = vec![0.0_f64; circuit.nets.len()];
    for tr in &board.traces {
        if tr.net_idx < net_len.len() {
            let l = tr.length();
            net_len[tr.net_idx] += l;
            if matches!(tr.layer, CopperLayer::In1Cu | CopperLayer::In2Cu) {
                net_inner_len[tr.net_idx] += l;
            }
        }
    }

    let mut net_reports = Vec::new();
    type DiffGroup = (String, Vec<(usize, f64, f64)>);
    let mut diff_groups: Vec<DiffGroup> = Vec::new();

    for (ni, net) in circuit.nets.iter().enumerate() {
        let is_diff = matches!(net.class, NetClass::DiffPair { .. });
        if !is_diff && net.target_impedance_ohm.is_none() {
            continue;
        }
        let len = net_len[ni];
        let mostly_inner = bspec.layers >= 4 && len > 0.0 && (net_inner_len[ni] / len) > 0.5;
        let width = net.trace_width(&bspec.rules);

        match &net.class {
            NetClass::DiffPair { pair, width_mm, gap_mm } => {
                let res = if mostly_inner {
                    stripline_diff(*width_mm, *gap_mm, b, t, er)
                } else {
                    microstrip_diff(*width_mm, *gap_mm, h, t, er)
                };
                let dev = net
                    .target_impedance_ohm
                    .map(|tz| ((res.z_diff_ohm - tz) / tz) * 100.0);
                let rec_w = net
                    .target_impedance_ohm
                    .map(|tz| synthesize_diff_width(tz, *gap_mm, h, t, er));
                net_reports.push(NetImpedanceReport {
                    net_name: net.name.clone(),
                    topology: if mostly_inner { "diff_stripline" } else { "diff_microstrip" }.to_string(),
                    trace_width_mm: *width_mm,
                    diff_gap_mm: Some(*gap_mm),
                    computed_z_ohm: res.z_diff_ohm,
                    target_z_ohm: net.target_impedance_ohm,
                    deviation_pct: dev,
                    recommended_width_mm: rec_w,
                    routed_length_mm: len,
                    prop_delay_ps: len * res.delay_ps_per_mm,
                });
                if let Some((_, list)) = diff_groups.iter_mut().find(|(k, _)| k == pair) {
                    list.push((ni, res.z_diff_ohm, res.delay_ps_per_mm));
                } else {
                    diff_groups.push((pair.clone(), vec![(ni, res.z_diff_ohm, res.delay_ps_per_mm)]));
                }
            }
            _ => {
                let res = if mostly_inner {
                    stripline_z0(width, b, t, er)
                } else {
                    microstrip_z0(width, h, t, er)
                };
                let dev = net
                    .target_impedance_ohm
                    .map(|tz| ((res.z0_ohm - tz) / tz) * 100.0);
                let rec_w = net
                    .target_impedance_ohm
                    .map(|tz| synthesize_microstrip_width(tz, h, t, er));
                net_reports.push(NetImpedanceReport {
                    net_name: net.name.clone(),
                    topology: if mostly_inner { "stripline" } else { "microstrip" }.to_string(),
                    trace_width_mm: width,
                    diff_gap_mm: None,
                    computed_z_ohm: res.z0_ohm,
                    target_z_ohm: net.target_impedance_ohm,
                    deviation_pct: dev,
                    recommended_width_mm: rec_w,
                    routed_length_mm: len,
                    prop_delay_ps: len * res.delay_ps_per_mm,
                });
            }
        }
    }

    let mut diff_pairs = Vec::new();
    for (pair_name, members) in diff_groups {
        if members.len() >= 2 {
            let (i0, zd, delay_per_mm) = members[0];
            let (i1, _, _) = members[1];
            let lp = net_len[i0];
            let ln = net_len[i1];
            let skew_mm = (lp - ln).abs();
            diff_pairs.push(DiffPairSkewReport {
                pair_name,
                net_p: circuit.nets[i0].name.clone(),
                net_n: circuit.nets[i1].name.clone(),
                length_p_mm: lp,
                length_n_mm: ln,
                skew_mm,
                skew_ps: skew_mm * delay_per_mm,
                z_diff_ohm: zd,
            });
        }
    }

    let crosstalk = analyze_parallel_crosstalk(circuit, board, h);

    // Post-route physical trace SI back-annotation (`tline_net`) using Bergeron transient simulation
    let mut post_route_si = Vec::new();
    for spec in &circuit.sim.tline_nets {
        let Some((ni, net)) = circuit.find_net(&spec.net_name) else {
            continue;
        };
        let len = net_len[ni];
        let mostly_inner = bspec.layers >= 4 && len > 0.0 && (net_inner_len[ni] / len) > 0.5;
        let width = board
            .traces
            .iter()
            .find(|tr| tr.net_idx == ni)
            .map(|tr| tr.width)
            .unwrap_or_else(|| net.trace_width(&bspec.rules));
        let res = if mostly_inner {
            stripline_z0(width, b, t, er)
        } else {
            microstrip_z0(width, h, t, er)
        };
        let td_ps = len * res.delay_ps_per_mm;
        let overshoot_pct = if len > 0.05 {
            crate::spice_tran::simulate_tline_step_overshoot(
                res.z0_ohm,
                td_ps * 1e-12,
                spec.r_source_ohm,
                spec.r_load_ohm,
                spec.rise_s,
            )
        } else {
            0.0
        };
        let rec_r = (res.z0_ohm - spec.r_source_ohm).max(0.0);
        post_route_si.push(PostRouteSiReport {
            net_name: net.name.clone(),
            length_mm: len,
            z0_ohm: res.z0_ohm,
            td_ps,
            r_source_ohm: spec.r_source_ohm,
            r_load_ohm: spec.r_load_ohm,
            overshoot_pct,
            max_overshoot_pct: spec.max_overshoot_pct,
            recommended_series_r_ohm: rec_r,
            exceeds_limit: overshoot_pct > spec.max_overshoot_pct + 1e-4,
        });
    }

    // Multi-net high-speed bus length-matching & skew audit (`length_match`)
    let default_delay = microstrip_z0(bspec.rules.trace_mm, h, t, er).delay_ps_per_mm;
    let mut bus_skew = Vec::new();
    for grp in &bspec.length_match_groups {
        let mut raw_members: Vec<(String, f64, f64)> = Vec::new();
        for name in &grp.nets {
            if let Some((ni, net)) = circuit.find_net(name) {
                let len = net_len[ni];
                let mostly_inner = bspec.layers >= 4 && len > 0.0 && (net_inner_len[ni] / len) > 0.5;
                let w = net.trace_width(&bspec.rules);
                let d_ps_mm = if mostly_inner {
                    stripline_z0(w, b, t, er).delay_ps_per_mm
                } else {
                    microstrip_z0(w, h, t, er).delay_ps_per_mm
                };
                raw_members.push((net.name.clone(), len, d_ps_mm));
            }
        }
        if raw_members.len() < 2 {
            continue;
        }
        let min_len = raw_members.iter().map(|m| m.1).fold(f64::INFINITY, f64::min);
        let max_len = raw_members.iter().map(|m| m.1).fold(0.0_f64, f64::max);
        let skew_mm = (max_len - min_len).max(0.0);
        let avg_delay = raw_members.iter().map(|m| m.2).sum::<f64>() / raw_members.len() as f64;
        let delay_pm = if avg_delay > 0.0 { avg_delay } else { default_delay };
        let members = raw_members
            .into_iter()
            .map(|(net_name, length_mm, _)| BusSkewMember {
                net_name,
                length_mm,
                add_length_mm: (max_len - length_mm).max(0.0),
            })
            .collect();
        bus_skew.push(BusSkewReport {
            group_name: grp.name.clone(),
            tol_mm: grp.tol_mm,
            min_length_mm: min_len,
            max_length_mm: max_len,
            skew_mm,
            skew_ps: skew_mm * delay_pm,
            exceeds_tol: skew_mm > grp.tol_mm + 1e-4,
            members,
        });
    }

    let stubs = analyze_stubs(circuit, board, h, t, er);
    let return_path = analyze_return_path(circuit, board, h);
    let diff_coupling = analyze_diff_coupling(circuit, board);
    let insertion_loss = analyze_insertion_loss(circuit, &net_len, &net_inner_len, h, b, t, er);
    let via_impedance = analyze_via_impedance(circuit, board, er);
    let return_vias = analyze_return_vias(circuit, board);

    SignalIntegrityReport {
        stackup,
        nets: net_reports,
        diff_pairs,
        ampacity: Vec::new(),
        crosstalk,
        ir_drop: Vec::new(),
        post_route_si,
        bus_skew,
        stubs,
        return_path,
        diff_coupling,
        insertion_loss,
        via_impedance,
        return_vias,
    }
}

/// High-speed signal via accompanying GND return-via proximity audit (`SI-RETVIA`, limit 2.5 mm).
#[inline(never)]
pub(crate) fn analyze_return_vias(circuit: &Circuit, board: &PcbBoard) -> Vec<ReturnViaReport> {
    let is_hs = high_speed_net_mask(circuit);
    let gnd_idx = circuit.ground_net_idx();
    let mut gnd_pts: Vec<(f64, f64)> = Vec::new();
    if let Some(gi) = gnd_idx {
        for v in &board.vias {
            if v.net_idx == gi {
                gnd_pts.push((v.x, v.y));
            }
        }
        for p in &board.pads {
            if p.net_idx == Some(gi) && p.is_through_hole() {
                gnd_pts.push((p.x, p.y));
            }
        }
    }

    let mut out = Vec::new();
    for via in &board.vias {
        if via.net_idx >= circuit.nets.len()
            || circuit.nets[via.net_idx].is_ground
            || !is_hs[via.net_idx]
        {
            continue;
        }
        let nearest = gnd_pts
            .iter()
            .map(|&(gx, gy)| (via.x - gx).hypot(via.y - gy))
            .fold(999.0_f64, f64::min);
        out.push(ReturnViaReport {
            net_name: circuit.nets[via.net_idx].name.clone(),
            x_mm: via.x,
            y_mm: via.y,
            nearest_gnd_via_mm: nearest,
            exceeds_limit: nearest > 2.5,
        });
    }
    crate::math::compact_sort_by(&mut out, |a, b| {
        b.exceeds_limit
            .cmp(&a.exceeds_limit)
            .then_with(|| {
                b.nearest_gnd_via_mm
                    .partial_cmp(&a.nearest_gnd_via_mm)
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
    });
    out.truncate(16);
    out
}

/// High-speed signal via 3D parasitic L/C & impedance discontinuity audit (`SI-VIA`).
#[inline(never)]
fn analyze_via_impedance(circuit: &Circuit, board: &PcbBoard, er: f64) -> Vec<ViaImpedanceReport> {
    let bspec = &circuit.board;
    let is_hs = high_speed_net_mask(circuit);
    let antipad_clr = bspec.rules.clearance_mm.max(0.15);
    let mut out = Vec::new();
    for via in &board.vias {
        if via.net_idx >= circuit.nets.len() || circuit.nets[via.net_idx].is_ground || !is_hs[via.net_idx] {
            continue;
        }
        let net = &circuit.nets[via.net_idx];
        let target_z0 = match &net.class {
            NetClass::DiffPair { .. } => net.target_impedance_ohm.unwrap_or(90.0) * 0.5,
            _ => net.target_impedance_ohm.unwrap_or(50.0),
        };
        let antipad_mm = via.size + 2.0 * antipad_clr;
        let (l_nh, c_pf, z_via, mismatch_pct, gamma) = calc_via_impedance(
            bspec.thickness_mm,
            via.drill,
            via.size,
            antipad_mm,
            er,
            target_z0,
        );
        out.push(ViaImpedanceReport {
            net_name: net.name.clone(),
            x_mm: via.x,
            y_mm: via.y,
            drill_mm: via.drill,
            pad_mm: via.size,
            antipad_mm,
            l_via_nh: l_nh,
            c_via_pf: c_pf,
            z_via_ohm: z_via,
            target_z0_ohm: target_z0,
            mismatch_pct,
            gamma_mag: gamma,
            exceeds_limit: mismatch_pct > 35.0,
        });
    }
    crate::math::compact_sort_by(&mut out, |a, b| {
        b.exceeds_limit
            .cmp(&a.exceeds_limit)
            .then_with(|| b.mismatch_pct.partial_cmp(&a.mismatch_pct).unwrap_or(std::cmp::Ordering::Equal))
    });
    out.truncate(16);
    out
}

/// High-frequency insertion loss budget (1 GHz / 5 GHz / 10 GHz) for high-speed nets.
#[inline(never)]
fn analyze_insertion_loss(
    circuit: &Circuit,
    net_len: &[f64],
    net_inner_len: &[f64],
    h: f64,
    b: f64,
    t: f64,
    er: f64,
) -> Vec<InsertionLossReport> {
    let bspec = &circuit.board;
    let is_hs = high_speed_net_mask(circuit);
    let mut out = Vec::new();
    for (ni, net) in circuit.nets.iter().enumerate() {
        if net.is_ground || !is_hs[ni] {
            continue;
        }
        let len_mm = net_len[ni];
        if len_mm < 0.1 {
            continue;
        }
        let mostly_inner = bspec.layers >= 4 && (net_inner_len[ni] / len_mm) > 0.5;
        let w = net.trace_width(&bspec.rules);
        let imp = if mostly_inner { stripline_z0(w, b, t, er) } else { microstrip_z0(w, h, t, er) };
        let len_cm = len_mm * 0.1;
        let alpha_at = |f: f64| {
            conductor_loss_db_per_cm(f, w, imp.z0_ohm, 1.0)
                + dielectric_loss_db_per_cm(f, er, imp.er_eff, bspec.tan_delta)
        };
        let a1 = alpha_at(1e9);
        out.push(InsertionLossReport {
            net_name: net.name.clone(),
            topology: if mostly_inner { "stripline" } else { "microstrip" }.to_string(),
            length_mm: len_mm,
            z0_ohm: imp.z0_ohm,
            alpha_1ghz_db_cm: a1,
            il_1ghz_db: a1 * len_cm,
            il_5ghz_db: alpha_at(5e9) * len_cm,
            il_10ghz_db: alpha_at(10e9) * len_cm,
        });
    }
    out
}

/// Audit tight-coupling coverage (`coupled_pct`) and maximum continuous uncoupled separation (`max_uncoupled_mm`)
/// along every `@diff_pair` routed on the board (`SI-DIFF`).
#[inline(never)]
fn analyze_diff_coupling(circuit: &Circuit, board: &PcbBoard) -> Vec<DiffCouplingReport> {
    let mut pairs: Vec<(String, Vec<(usize, f64)>)> = Vec::new();
    for (ni, net) in circuit.nets.iter().enumerate() {
        if let NetClass::DiffPair { pair, gap_mm, .. } = &net.class {
            if let Some((_, list)) = pairs.iter_mut().find(|(k, _)| k.eq_ignore_ascii_case(pair)) {
                list.push((ni, *gap_mm));
            } else {
                pairs.push((pair.clone(), vec![(ni, *gap_mm)]));
            }
        }
    }

    let mut out = Vec::new();
    for (pair_name, members) in pairs {
        if members.len() < 2 {
            continue;
        }
        let (np, target_gap) = members[0];
        let (nn, _) = members[1];
        let segs_p: Vec<&crate::pcb::TraceSegment> = board.traces.iter().filter(|t| t.net_idx == np && t.length() > 1e-4).collect();
        let segs_n: Vec<&crate::pcb::TraceSegment> = board.traces.iter().filter(|t| t.net_idx == nn && t.length() > 1e-4).collect();
        if segs_p.is_empty() || segs_n.is_empty() {
            continue;
        }

        let tight_lim = (3.0 * target_gap).max(target_gap + 0.40);
        let mut total_len = 0.0_f64;
        let mut coupled_len = 0.0_f64;
        let mut gap_sum = 0.0_f64;
        let mut gap_w = 0.0_f64;
        let mut cur_unc = 0.0_f64;
        let mut max_unc = 0.0_f64;
        let mut prev_end: Option<(f64, f64, CopperLayer)> = None;

        for seg in &segs_p {
            let connected = prev_end.is_some_and(|(px, py, pl)| pl == seg.layer && (px - seg.x0).hypot(py - seg.y0) < 0.20);
            if !connected {
                cur_unc = 0.0;
            }
            let len = seg.length();
            let steps = ((len / 0.25).ceil() as usize).clamp(1, 200);
            let ds = len / (steps as f64);
            for k in 0..steps {
                let f = (k as f64 + 0.5) / (steps as f64);
                let mx = seg.x0 + f * (seg.x1 - seg.x0);
                let my = seg.y0 + f * (seg.y1 - seg.y0);
                let pt = crate::math::Point::new(mx, my);
                let mut min_edge_gap = f64::INFINITY;
                for on in &segs_n {
                    if on.layer != seg.layer {
                        continue;
                    }
                    let d = crate::math::point_to_segment_dist(
                        pt,
                        crate::math::Point::new(on.x0, on.y0),
                        crate::math::Point::new(on.x1, on.y1),
                    );
                    let edge_g = (d - 0.5 * (seg.width + on.width)).max(0.0);
                    min_edge_gap = min_edge_gap.min(edge_g);
                }
                total_len += ds;
                if min_edge_gap <= tight_lim {
                    coupled_len += ds;
                    gap_sum += min_edge_gap * ds;
                    gap_w += ds;
                    cur_unc = 0.0;
                } else {
                    cur_unc += ds;
                    max_unc = max_unc.max(cur_unc);
                }
            }
            prev_end = Some((seg.x1, seg.y1, seg.layer));
        }
        if total_len < 1e-4 {
            continue;
        }
        let coupled_pct = (coupled_len / total_len) * 100.0;
        let avg_gap = if gap_w > 1e-6 { gap_sum / gap_w } else { 0.0 };
        let exceeds = coupled_pct < 70.0 || max_unc > 5.0;
        out.push(DiffCouplingReport {
            pair_name,
            net_p: circuit.nets[np].name.clone(),
            net_n: circuit.nets[nn].name.clone(),
            target_gap_mm: target_gap,
            coupled_length_mm: coupled_len,
            total_length_mm: total_len,
            coupled_pct,
            max_uncoupled_mm: max_unc,
            avg_gap_mm: avg_gap,
            exceeds_limit: exceeds,
        });
    }
    out
}

/// Liang-Barsky segment-to-rect clipping returning `(t_enter, t_exit)` in `[0, 1]` if intersecting.
fn clip_seg_rect(x0: f64, y0: f64, x1: f64, y1: f64, r: crate::math::Rect) -> Option<(f64, f64)> {
    let dx = x1 - x0;
    let dy = y1 - y0;
    let mut t0 = 0.0_f64;
    let mut t1 = 1.0_f64;
    let checks = [
        (-dx, x0 - r.min_x),
        (dx, r.max_x - x0),
        (-dy, y0 - r.min_y),
        (dy, r.max_y - y0),
    ];
    for (p, q) in checks {
        if p.abs() < 1e-12 {
            if q < 0.0 {
                return None;
            }
        } else {
            let u = q / p;
            if p < 0.0 {
                if u > t1 { return None; }
                if u > t0 { t0 = u; }
            } else {
                if u < t0 { return None; }
                if u < t1 { t1 = u; }
            }
        }
    }
    if t1 > t0 + 1e-6 { Some((t0, t1)) } else { None }
}

#[inline(never)]
fn high_speed_net_mask(circuit: &Circuit) -> Vec<bool> {
    let mut is_hs = vec![false; circuit.nets.len()];
    for (ni, net) in circuit.nets.iter().enumerate() {
        if matches!(net.class, NetClass::DiffPair { .. }) || net.target_impedance_ohm.is_some() {
            is_hs[ni] = true;
        }
    }
    for grp in &circuit.board.length_match_groups {
        for name in &grp.nets {
            if let Some((ni, _)) = circuit.find_net(name) {
                is_hs[ni] = true;
            }
        }
    }
    for tl in &circuit.sim.tline_nets {
        if let Some((ni, _)) = circuit.find_net(&tl.net_name) {
            is_hs[ni] = true;
        }
    }
    is_hs
}

/// Audit high-speed return-path discontinuities (`SI-RET`): crossing keepout/cutout voids
/// or 2-layer opposite-layer perpendicular non-GND trace slots breaking the reference plane.
#[inline(never)]
fn analyze_return_path(circuit: &Circuit, board: &PcbBoard, h_mm: f64) -> Vec<ReturnPathReport> {
    let bspec = &circuit.board;
    let is_hs = high_speed_net_mask(circuit);

    let mut out = Vec::new();
    let slot_l_nh = |cross_mm: f64, detour_mm: f64| -> f64 {
        0.2 * detour_mm * (1.0 + cross_mm / h_mm.max(0.1)).ln().max(0.5)
    };

    for tr in &board.traces {
        if tr.net_idx >= circuit.nets.len() || circuit.nets[tr.net_idx].is_ground || !is_hs[tr.net_idx] {
            continue;
        }
        let seg_len = tr.length();
        if seg_len < 0.2 {
            continue;
        }
        let net_name = &circuit.nets[tr.net_idx].name;
        let layer_s = tr.layer.kicad_name();

        // 1. Keepout & cutout plane voids
        for (cause, rect) in bspec
            .keepouts
            .iter()
            .map(|k| ("keepout_split", k.rect))
            .chain(bspec.cutouts.iter().map(|c| ("cutout_split", c.rect)))
        {
            if let Some((t0, t1)) = clip_seg_rect(tr.x0, tr.y0, tr.x1, tr.y1, rect) {
                let cross_mm = (t1 - t0) * seg_len;
                if cross_mm < 0.25 {
                    continue;
                }
                let mx = tr.x0 + 0.5 * (t0 + t1) * (tr.x1 - tr.x0);
                let my = tr.y0 + 0.5 * (t0 + t1) * (tr.y1 - tr.y0);
                let dx_abs = (tr.x1 - tr.x0).abs();
                let dy_abs = (tr.y1 - tr.y0).abs();
                // Return current detours around the closer perpendicular edge of the void
                let d_edge = if dx_abs >= dy_abs {
                    (my - rect.min_y).abs().min((rect.max_y - my).abs())
                } else {
                    (mx - rect.min_x).abs().min((rect.max_x - mx).abs())
                };
                let detour_mm = (2.0 * d_edge + cross_mm * 0.25).max(cross_mm);
                let dl = slot_l_nh(cross_mm, detour_mm);
                out.push(ReturnPathReport {
                    net_name: net_name.clone(),
                    layer: layer_s.to_string(),
                    cause: cause.to_string(),
                    cross_mm,
                    detour_mm,
                    delta_l_nh: dl,
                    x_mm: mx,
                    y_mm: my,
                    exceeds_limit: cross_mm >= 0.5 || dl >= 0.8,
                });
            }
        }

        // 2. 2-layer opposite-layer perpendicular non-GND trace slicing the GND return pour
        if bspec.layers == 2 && matches!(tr.layer, CopperLayer::FCu | CopperLayer::BCu) {
            let opp_layer = if tr.layer == CopperLayer::FCu { CopperLayer::BCu } else { CopperLayer::FCu };
            let ux = (tr.x1 - tr.x0) / seg_len;
            let uy = (tr.y1 - tr.y0) / seg_len;
            for opp in &board.traces {
                if opp.layer != opp_layer || opp.net_idx == tr.net_idx || opp.net_idx >= circuit.nets.len() {
                    continue;
                }
                if circuit.nets[opp.net_idx].is_ground {
                    continue;
                }
                let olen = opp.length();
                if olen < 6.0 {
                    continue;
                }
                let cos_a = (ux * ((opp.x1 - opp.x0) / olen) + uy * ((opp.y1 - opp.y0) / olen)).abs();
                if cos_a > 0.5 {
                    continue;
                }
                // Exact 2D segment intersection
                let (ax, ay, bx, by) = (tr.x1 - tr.x0, tr.y1 - tr.y0, opp.x1 - opp.x0, opp.y1 - opp.y0);
                let denom = ax * by - ay * bx;
                if denom.abs() < 1e-9 {
                    continue;
                }
                let (cx, cy) = (opp.x0 - tr.x0, opp.y0 - tr.y0);
                let s = (cx * by - cy * bx) / denom;
                let u = (cx * ay - cy * ax) / denom;
                if s > 0.02 && s < 0.98 && u > 0.10 && u < 0.90 {
                    let ix = tr.x0 + s * ax;
                    let iy = tr.y0 + s * ay;
                    let d_end = (u * olen).min((1.0 - u) * olen);
                    let detour_mm = 2.0 * d_end;
                    if detour_mm < 5.0 {
                        continue;
                    }
                    let cross_mm = opp.width + 2.0 * bspec.rules.clearance_mm;
                    let dl = slot_l_nh(cross_mm, detour_mm);
                    out.push(ReturnPathReport {
                        net_name: net_name.clone(),
                        layer: layer_s.to_string(),
                        cause: "ref_trace_slot".to_string(),
                        cross_mm,
                        detour_mm,
                        delta_l_nh: dl,
                        x_mm: ix,
                        y_mm: iy,
                        exceeds_limit: detour_mm >= 6.0 && dl >= 1.5,
                    });
                }
            }
        }
    }

    crate::math::compact_sort_by(&mut out, |a, b| {
        b.exceeds_limit
            .cmp(&a.exceeds_limit)
            .then_with(|| b.delta_l_nh.partial_cmp(&a.delta_l_nh).unwrap_or(std::cmp::Ordering::Equal))
    });
    out.truncate(12);
    out
}

/// Detect dangling trace stubs, high-speed T-branch stubs, and multilayer via barrel stubs,
/// computing quarter-wave notch frequency `f_null = c / (4 * L * sqrt(eps_eff))`.
#[inline(never)]
fn analyze_stubs(
    circuit: &Circuit,
    board: &PcbBoard,
    h_mm: f64,
    t_mm: f64,
    er: f64,
) -> Vec<StubAuditReport> {
    let bspec = &circuit.board;
    let is_hs = high_speed_net_mask(circuit);

    let layer_id = |l: CopperLayer| -> u8 {
        match l {
            CopperLayer::FCu => 0,
            CopperLayer::In1Cu => 1,
            CopperLayer::In2Cu => 2,
            CopperLayer::BCu => 3,
        }
    };
    let layer_name = |lid: u8| -> &'static str {
        match lid {
            0 => "F.Cu",
            1 => "In1.Cu",
            2 => "In2.Cu",
            _ => "B.Cu",
        }
    };
    let layer_z = |lid: u8| -> f64 {
        match lid {
            0 => 0.0,
            1 => h_mm,
            2 => (bspec.thickness_mm - h_mm).max(h_mm),
            _ => bspec.thickness_mm,
        }
    };

    let mut out = Vec::new();

    // 1. Per-net trace graph for dangling trace stubs & high-speed T-branch stubs
    for (ni, net) in circuit.nets.iter().enumerate() {
        if net.is_ground {
            continue;
        }
        let mut raw_segs: Vec<(f64, f64, f64, f64, f64, u8)> = Vec::new();
        for tr in &board.traces {
            if tr.net_idx == ni && tr.length() > 1e-4 {
                raw_segs.push((tr.x0, tr.y0, tr.x1, tr.y1, tr.width, layer_id(tr.layer)));
            }
        }
        if raw_segs.is_empty() {
            continue;
        }

        // Split any segment where another same-layer segment endpoint T-junctions onto its interior
        let mut segs: Vec<(f64, f64, f64, f64, f64, u8)> = Vec::with_capacity(raw_segs.len() + 4);
        for (i, &(x0, y0, x1, y1, w, lid)) in raw_segs.iter().enumerate() {
            let dx = x1 - x0;
            let dy = y1 - y0;
            let len = dx.hypot(dy);
            let mut splits: Vec<f64> = Vec::new();
            for (j, &(ox0, oy0, ox1, oy1, _, olid)) in raw_segs.iter().enumerate() {
                if i == j || olid != lid {
                    continue;
                }
                for (px, py) in [(ox0, oy0), (ox1, oy1)] {
                    let u = ((px - x0) * dx + (py - y0) * dy) / (len * len);
                    if u * len > 0.05 && (1.0 - u) * len > 0.05 {
                        let d = (px - (x0 + u * dx)).hypot(py - (y0 + u * dy));
                        if d < 0.06 && !splits.iter().any(|&s| (s - u).abs() * len < 0.05) {
                            splits.push(u);
                        }
                    }
                }
            }
            if splits.is_empty() {
                segs.push((x0, y0, x1, y1, w, lid));
            } else {
                crate::math::compact_sort_by(&mut splits, |a, b| {
                    a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal)
                });
                let mut prev = 0.0_f64;
                for u in splits {
                    segs.push((x0 + prev * dx, y0 + prev * dy, x0 + u * dx, y0 + u * dy, w, lid));
                    prev = u;
                }
                segs.push((x0 + prev * dx, y0 + prev * dy, x1, y1, w, lid));
            }
        }

        // Build spatial vertex list (x, y, layer_id) and flat undirected edge list (u, v, len, w, lid)
        let mut verts: Vec<(f64, f64, u8)> = Vec::new();
        let mut edges: Vec<(usize, usize, f64, f64, u8)> = Vec::new();
        let find_or_add = |x: f64, y: f64, lid: u8, verts: &mut Vec<(f64, f64, u8)>| -> usize {
            if let Some(idx) = verts
                .iter()
                .position(|&(vx, vy, vl)| vl == lid && (vx - x).hypot(vy - y) < 0.08)
            {
                idx
            } else {
                verts.push((x, y, lid));
                verts.len() - 1
            }
        };
        for &(x0, y0, x1, y1, w, lid) in &segs {
            let u = find_or_add(x0, y0, lid, &mut verts);
            let v = find_or_add(x1, y1, lid, &mut verts);
            if u != v {
                edges.push((u, v, (x1 - x0).hypot(y1 - y0), w, lid));
            }
        }

        // Link vertices across layers at vias of this net
        for via in &board.vias {
            if via.net_idx != ni {
                continue;
            }
            let mut near: Vec<usize> = Vec::new();
            for (vi, &(vx, vy, _)) in verts.iter().enumerate() {
                if (vx - via.x).hypot(vy - via.y) < 0.18 {
                    near.push(vi);
                }
            }
            for a in 0..near.len() {
                for b in (a + 1)..near.len() {
                    let (u, v) = (near[a], near[b]);
                    if !edges.iter().any(|e| (e.0 == u && e.1 == v) || (e.0 == v && e.1 == u)) {
                        edges.push((u, v, 0.0, 0.0, 255));
                    }
                }
            }
        }

        let mut deg = vec![0usize; verts.len()];
        for &(u, v, _, _, _) in &edges {
            deg[u] += 1;
            deg[v] += 1;
        }
        let next_from = |node: usize, prev: usize, edges: &[(usize, usize, f64, f64, u8)]| -> Option<(usize, f64, f64, u8)> {
            for &(u, v, l, w, lid) in edges {
                if u == node && v != prev {
                    return Some((v, l, w, lid));
                }
                if v == node && u != prev {
                    return Some((u, l, w, lid));
                }
            }
            None
        };

        // Identify vertices anchored to pads of this net
        let mut has_pad = vec![false; verts.len()];
        for pad in &board.pads {
            if pad.net_idx != Some(ni) {
                continue;
            }
            let reach = 0.5 * pad.w.max(pad.h) + 0.18;
            for (vi, &(vx, vy, vl)) in verts.iter().enumerate() {
                let layer_ok = pad.is_through_hole()
                    || (!pad.on_bottom && vl == 0)
                    || (pad.on_bottom && vl == 3);
                if layer_ok && (vx - pad.x).hypot(vy - pad.y) <= reach {
                    has_pad[vi] = true;
                }
            }
        }

        let hs = is_hs[ni];
        let eff_for = |w: f64, lid: u8| -> f64 {
            if lid == 1 || lid == 2 {
                er
            } else {
                microstrip_z0(w.max(0.05), h_mm, t_mm, er).er_eff
            }
        };

        // 1a. Dangling unterminated copper ends (`deg == 1 && !has_pad`)
        for start in 0..verts.len() {
            if deg[start] != 1 || has_pad[start] {
                continue;
            }
            let Some((mut cur, mut total_l, mut dom_w, mut dom_lid)) = next_from(start, usize::MAX, &edges) else {
                continue;
            };
            let mut prev = start;
            let mut steps = 0usize;
            while deg[cur] == 2 && !has_pad[cur] && steps < verts.len() {
                let Some((nb, el, ew, elid)) = next_from(cur, prev, &edges) else {
                    break;
                };
                if elid == 255 {
                    break;
                }
                total_l += el;
                if ew > 0.0 {
                    dom_w = ew;
                    dom_lid = elid;
                }
                prev = cur;
                cur = nb;
                steps += 1;
            }
            if total_l >= 0.25 {
                let lid = if dom_lid <= 3 { dom_lid } else { verts[start].2 };
                let eps = eff_for(dom_w.max(net.trace_width(&bspec.rules)), lid);
                let f_null = quarter_wave_null_ghz(total_l, eps);
                let exceeds = total_l > 1.0 || (hs && f_null < 5.0);
                out.push(StubAuditReport {
                    net_name: net.name.clone(),
                    kind: "trace_stub".to_string(),
                    layer: layer_name(lid).to_string(),
                    length_mm: total_l,
                    eps_eff: eps,
                    f_null_ghz: f_null,
                    x_mm: verts[start].0,
                    y_mm: verts[start].1,
                    exceeds_limit: exceeds,
                });
            }
        }

        // 1b. High-speed T-branch stubs (deg >= 3 junction on a high-speed net with 3+ leaf branches)
        if hs {
            for j in 0..verts.len() {
                if deg[j] < 3 {
                    continue;
                }
                let mut leaf_branches: Vec<(f64, f64, u8, f64, f64)> = Vec::new();
                for &(eu, ev, l0, w0, lid0) in &edges {
                    if lid0 == 255 || (eu != j && ev != j) {
                        continue;
                    }
                    let mut prev = j;
                    let mut cur = if eu == j { ev } else { eu };
                    let mut len_sum = l0;
                    let mut dom_w = w0;
                    let mut dom_lid = lid0;
                    let mut steps = 0usize;
                    while deg[cur] == 2 && !has_pad[cur] && steps < verts.len() {
                        let Some((nb, el, ew, elid)) = next_from(cur, prev, &edges) else {
                            break;
                        };
                        if elid == 255 {
                            break;
                        }
                        len_sum += el;
                        if ew > 0.0 {
                            dom_w = ew;
                            dom_lid = elid;
                        }
                        prev = cur;
                        cur = nb;
                        steps += 1;
                    }
                    if deg[cur] == 1 && has_pad[cur] {
                        leaf_branches.push((len_sum, dom_w, dom_lid, verts[cur].0, verts[cur].1));
                    }
                }
                if leaf_branches.len() >= 3 {
                    crate::math::compact_sort_by(&mut leaf_branches, |a, b| {
                        a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal)
                    });
                    // Shortest branch(es) beyond the 2 main trunk branches are T-branch stubs
                    let n_stubs = leaf_branches.len() - 2;
                    for &(sl, sw, slid, sx, sy) in leaf_branches.iter().take(n_stubs) {
                        if sl >= 0.5 {
                            let eps = eff_for(sw.max(net.trace_width(&bspec.rules)), slid);
                            let f_null = quarter_wave_null_ghz(sl, eps);
                            let exceeds = sl > 1.0 || f_null < 5.0;
                            out.push(StubAuditReport {
                                net_name: net.name.clone(),
                                kind: "t_branch".to_string(),
                                layer: layer_name(slid).to_string(),
                                length_mm: sl,
                                eps_eff: eps,
                                f_null_ghz: f_null,
                                x_mm: sx,
                                y_mm: sy,
                                exceeds_limit: exceeds,
                            });
                        }
                    }
                }
            }
        }
    }

    // 2. Multilayer via barrel stub audit (`layers >= 4`)
    if bspec.layers >= 4 {
        for via in &board.vias {
            if via.net_idx >= circuit.nets.len() || circuit.nets[via.net_idx].is_ground {
                continue;
            }
            let mut layer_mask = 0u8;
            for tr in &board.traces {
                if tr.net_idx != via.net_idx {
                    continue;
                }
                if (tr.x0 - via.x).hypot(tr.y0 - via.y) < 0.18
                    || (tr.x1 - via.x).hypot(tr.y1 - via.y) < 0.18
                {
                    layer_mask |= 1u8 << layer_id(tr.layer);
                }
            }
            for pad in &board.pads {
                if pad.net_idx == Some(via.net_idx)
                    && !pad.is_through_hole()
                    && (pad.x - via.x).hypot(pad.y - via.y) < 0.5 * pad.w.max(pad.h) + 0.18
                {
                    layer_mask |= 1u8 << if pad.on_bottom { 3 } else { 0 };
                }
            }
            if layer_mask.count_ones() < 2 {
                continue;
            }
            let mut z_min = bspec.thickness_mm;
            let mut z_max = 0.0_f64;
            for lid in 0..4u8 {
                if (layer_mask & (1u8 << lid)) != 0 {
                    let z = layer_z(lid);
                    z_min = z_min.min(z);
                    z_max = z_max.max(z);
                }
            }
            let stub_mm = z_min.max((bspec.thickness_mm - z_max).max(0.0));
            if stub_mm >= 0.25 {
                let f_null = quarter_wave_null_ghz(stub_mm, er);
                let hs = is_hs[via.net_idx];
                let exceeds = hs && (stub_mm > 1.0 || f_null < 5.0);
                out.push(StubAuditReport {
                    net_name: circuit.nets[via.net_idx].name.clone(),
                    kind: "via_stub".to_string(),
                    layer: "via".to_string(),
                    length_mm: stub_mm,
                    eps_eff: er,
                    f_null_ghz: f_null,
                    x_mm: via.x,
                    y_mm: via.y,
                    exceeds_limit: exceeds,
                });
            }
        }
    }

    crate::math::compact_sort_by(&mut out, |a, b| {
        b.exceeds_limit
            .cmp(&a.exceeds_limit)
            .then_with(|| b.length_mm.partial_cmp(&a.length_mm).unwrap_or(std::cmp::Ordering::Equal))
    });
    out.truncate(16);
    out
}

/// Detect same-layer parallel trace runs across distinct non-ground nets (excluding intra-pair diff pairs)
/// and evaluate 3W rule compliance & microstrip Near-End Crosstalk (`NEXT`).
fn analyze_parallel_crosstalk(
    circuit: &Circuit,
    board: &PcbBoard,
    h_mm: f64,
) -> Vec<CrosstalkPairReport> {
    // Accumulate (total_parallel_mm, min_center_spacing_mm, max_width_mm) per (net_lo, net_hi, layer)
    type PairKey = (usize, usize, u8);
    let mut acc: Vec<(PairKey, (f64, f64, f64))> = Vec::new();

    let layer_id = |l: CopperLayer| -> u8 {
        match l {
            CopperLayer::FCu => 0,
            CopperLayer::In1Cu => 1,
            CopperLayer::In2Cu => 2,
            CopperLayer::BCu => 3,
        }
    };

    let same_diff_pair = |na: usize, nb: usize| -> bool {
        matches!(
            (&circuit.nets[na].class, &circuit.nets[nb].class),
            (NetClass::DiffPair { pair: pa, .. }, NetClass::DiffPair { pair: pb, .. })
                if pa.eq_ignore_ascii_case(pb)
        )
    };

    let n_tr = board.traces.len();
    for i in 0..n_tr {
        let a = &board.traces[i];
        if a.net_idx >= circuit.nets.len() || circuit.nets[a.net_idx].is_ground {
            continue;
        }
        let ax = a.x1 - a.x0;
        let ay = a.y1 - a.y0;
        let la = ax.hypot(ay);
        if la < 0.8 {
            continue;
        }
        let uax = ax / la;
        let uay = ay / la;

        for b in board.traces.iter().skip(i + 1) {
            if a.layer != b.layer || a.net_idx == b.net_idx || b.net_idx >= circuit.nets.len() {
                continue;
            }
            if circuit.nets[b.net_idx].is_ground || same_diff_pair(a.net_idx, b.net_idx) {
                continue;
            }
            let bx = b.x1 - b.x0;
            let by = b.y1 - b.y0;
            let lb = bx.hypot(by);
            if lb < 0.8 {
                continue;
            }
            let cos_ang = (uax * (bx / lb) + uay * (by / lb)).abs();
            if cos_ang < 0.985 {
                continue;
            }

            // Project B's endpoints onto A's axis
            let t0 = (b.x0 - a.x0) * uax + (b.y0 - a.y0) * uay;
            let t1 = (b.x1 - a.x0) * uax + (b.y1 - a.y0) * uay;
            let ov = la.min(t0.max(t1)) - 0.0_f64.max(t0.min(t1));
            if ov <= 0.5 {
                continue;
            }

            // Perpendicular center-to-center spacing
            let d0 = ((b.x0 - a.x0) * uay - (b.y0 - a.y0) * uax).abs();
            let d1 = ((b.x1 - a.x0) * uay - (b.y1 - a.y0) * uax).abs();
            let spacing = 0.5 * (d0 + d1);
            let w_max = a.width.max(b.width);
            if spacing > (5.0 * w_max).max(2.5) {
                continue;
            }

            let (n_lo, n_hi) = if a.net_idx < b.net_idx {
                (a.net_idx, b.net_idx)
            } else {
                (b.net_idx, a.net_idx)
            };
            let key = (n_lo, n_hi, layer_id(a.layer));
            if let Some((_, entry)) = acc.iter_mut().find(|(k, _)| *k == key) {
                entry.0 += ov;
                entry.1 = entry.1.min(spacing);
                entry.2 = entry.2.max(w_max);
            } else {
                acc.push((key, (ov, spacing, w_max)));
            }
        }
    }

    let mut out = Vec::new();
    for ((n_lo, n_hi, lid), (par_len, spacing, w_max)) in acc {
        if par_len < 2.0 {
            continue;
        }
        let min_3w = 3.0 * w_max;
        let kb = microstrip_crosstalk_kb(spacing, h_mm);
        let len_factor = (par_len / 10.0).min(1.0);
        let crosstalk_pct = 25.0 * kb * len_factor;
        let violates_3w = spacing < min_3w - 1e-3;
        let layer_name = match lid {
            0 => "F.Cu",
            1 => "In1.Cu",
            2 => "In2.Cu",
            _ => "B.Cu",
        };
        out.push(CrosstalkPairReport {
            net_a: circuit.nets[n_lo].name.clone(),
            net_b: circuit.nets[n_hi].name.clone(),
            layer: layer_name.to_string(),
            parallel_length_mm: par_len,
            spacing_mm: spacing,
            min_3w_spacing_mm: min_3w,
            kb_ratio: kb,
            crosstalk_pct,
            violates_3w,
        });
    }
    crate::math::compact_sort_by(&mut out, |a, b| {
        b.crosstalk_pct
            .partial_cmp(&a.crosstalk_pct)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    out.truncate(12);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_hammerstad_jensen_50ohm_microstrip_accuracy() {
        // Classic FR-4 4-layer outer prepreg: er=4.4, h=0.20mm, t=0.035mm (1oz), w=0.35mm -> Z0 ≈ 50 Ohm
        let r = microstrip_z0(0.35, 0.20, 0.035, 4.4);
        assert!(
            (r.z0_ohm - 50.0).abs() < 3.0,
            "expected ~50 Ohm microstrip, got {:.2} Ohm",
            r.z0_ohm
        );
        assert!(r.er_eff > 3.0 && r.er_eff < 4.0);
        // Synthesize exact 50 Ohm width and verify roundtrip < 0.05 Ohm
        let w50 = synthesize_microstrip_width(50.0, 0.20, 0.035, 4.4);
        let r2 = microstrip_z0(w50, 0.20, 0.035, 4.4);
        assert!((r2.z0_ohm - 50.0).abs() < 0.05);
    }

    #[test]
    fn test_diff_microstrip_and_stripline_impedance() {
        // 4L FR-4 USB 90-Ohm differential pair: h=0.20mm, gap=0.20mm, t=0.035mm, er=4.4
        let w90 = synthesize_diff_width(90.0, 0.20, 0.20, 0.035, 4.4);
        let d = microstrip_diff(w90, 0.20, 0.20, 0.035, 4.4);
        assert!((d.z_diff_ohm - 90.0).abs() < 0.1);
        assert!(d.z_diff_ohm < 2.0 * d.z0_ohm, "edge coupling must reduce Zdiff below 2*Z0");

        // Stripline Z0 monotonic decrease with trace width
        let sl_narrow = stripline_z0(0.15, 1.0, 0.035, 4.4);
        let sl_wide = stripline_z0(0.45, 1.0, 0.035, 4.4);
        assert!(sl_narrow.z0_ohm > sl_wide.z0_ohm);
        let sl_diff = stripline_diff(0.20, 0.20, 1.0, 0.035, 4.4);
        assert!(sl_diff.z_diff_ohm < 2.0 * sl_diff.z0_ohm);
    }
}
