//! Strongly-typed circuit intermediate representation (IR) shared across simulation, layout, routing, and export.

use std::collections::BTreeMap;

use crate::library::ComponentSpec;
use crate::math::Rect;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MaskColor {
    Green,
    Black,
    Blue,
    Red,
    White,
}

impl MaskColor {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Green => "green",
            Self::Black => "black",
            Self::Blue => "blue",
            Self::Red => "red",
            Self::White => "white",
        }
    }
}

#[derive(Debug, Clone)]
pub struct DesignRules {
    pub trace_mm: f64,
    pub power_trace_mm: f64,
    pub diff_width_mm: f64,
    pub diff_gap_mm: f64,
    pub clearance_mm: f64,
    pub via_drill_mm: f64,
    pub via_size_mm: f64,
    pub edge_clearance_mm: f64,
}

impl Default for DesignRules {
    fn default() -> Self {
        Self {
            trace_mm: 0.25,
            power_trace_mm: 0.55,
            diff_width_mm: 0.25,
            diff_gap_mm: 0.20,
            clearance_mm: 0.20,
            via_drill_mm: 0.30,
            via_size_mm: 0.60,
            edge_clearance_mm: 0.50,
        }
    }
}

/// Rectangular board keepout zone (honored by placement, router, copper pour, DRC, and KiCad export).
#[derive(Debug, Clone)]
pub struct KeepoutZone {
    pub name: String,
    pub rect: Rect,
}

/// Internal mechanical board cutout / HV isolation slot (`cutout (x, y, w, h)`).
#[derive(Debug, Clone)]
pub struct BoardCutout {
    pub name: String,
    pub rect: Rect,
}

/// Mechanical PCB mounting hole (NPTH when `pad_mm` is `None`, or PTH/grounded boss when `pad_mm` is `Some`).
#[derive(Debug, Clone)]
pub struct MountingHole {
    pub x_mm: f64,
    pub y_mm: f64,
    pub drill_mm: f64,
    pub pad_mm: Option<f64>,
    pub net_name: Option<String>,
}

impl MountingHole {
    /// Mechanical keepout radius (covering screw head / annular ring + clearance).
    pub fn keepout_radius_mm(&self) -> f64 {
        let outer = self.pad_mm.unwrap_or(self.drill_mm + 1.2);
        outer.max(self.drill_mm) * 0.5 + 0.35
    }

    pub fn keepout_rect(&self) -> Rect {
        let d = self.keepout_radius_mm() * 2.0;
        Rect::from_center(self.x_mm, self.y_mm, d, d)
    }
}

/// Multi-net high-speed bus length-matching group (`length_match SPI (CLK, MOSI, MISO) tol=1.5mm`).
#[derive(Debug, Clone)]
pub struct LengthMatchGroup {
    pub name: String,
    pub nets: Vec<String>,
    pub tol_mm: f64,
}

#[derive(Debug, Clone)]
pub struct BoardSpec {
    pub name: String,
    pub width_mm: f64,
    pub height_mm: f64,
    pub layers: u8,
    pub mask: MaskColor,
    /// Total PCB laminate thickness in mm (default 1.6 mm).
    pub thickness_mm: f64,
    /// Substrate relative dielectric constant ε_r (FR-4 default 4.4).
    pub substrate_er: f64,
    /// Substrate dielectric loss tangent tan(δ) (FR-4 default 0.02).
    pub tan_delta: f64,
    /// Outer copper weight in oz/ft² (1.0 oz ≈ 0.035 mm).
    pub copper_oz: f64,
    /// Outer-to-inner prepreg height in mm for 4-layer stackups (default 0.20 mm).
    pub prepreg_mm: Option<f64>,
    /// Optional automatic GND stitching via grid pitch in mm (e.g. `stitch_gnd: 4.0mm`).
    pub stitch_gnd_mm: Option<f64>,
    /// Enable automatic DRC-safe GND thermal via arrays around high-power components.
    pub thermal_vias: bool,
    /// Board outline corner fillet radius in mm (`0.0` = sharp rectangle).
    pub corner_radius_mm: f64,
    pub mounting_holes: Vec<MountingHole>,
    pub keepouts: Vec<KeepoutZone>,
    pub cutouts: Vec<BoardCutout>,
    pub length_match_groups: Vec<LengthMatchGroup>,
    pub rules: DesignRules,
}

impl BoardSpec {
    /// Physical copper thickness in millimeters (`1 oz ≈ 0.035 mm`).
    pub fn copper_thickness_mm(&self) -> f64 {
        (self.copper_oz * 0.035).clamp(0.012, 0.28)
    }

    /// Dielectric height `h` beneath outer microstrip traces (F.Cu / B.Cu) in mm.
    pub fn outer_dielectric_h_mm(&self) -> f64 {
        if self.layers >= 4 {
            self.prepreg_mm.unwrap_or(0.20).clamp(0.05, self.thickness_mm * 0.45)
        } else {
            self.thickness_mm.clamp(0.2, 6.0)
        }
    }

    /// Total reference-plane spacing `b` for inner stripline layers on 4-layer stackups in mm.
    pub fn inner_dielectric_b_mm(&self) -> f64 {
        let h_out = self.outer_dielectric_h_mm();
        (self.thickness_mm - 2.0 * h_out).max(0.25)
    }
}

impl Default for BoardSpec {
    fn default() -> Self {
        Self {
            name: "Untitled Board".to_string(),
            width_mm: 50.0,
            height_mm: 35.0,
            layers: 2,
            mask: MaskColor::Green,
            thickness_mm: 1.6,
            substrate_er: 4.4,
            tan_delta: 0.02,
            copper_oz: 1.0,
            prepreg_mm: None,
            stitch_gnd_mm: None,
            thermal_vias: false,
            corner_radius_mm: 0.0,
            mounting_holes: Vec::new(),
            keepouts: Vec::new(),
            cutouts: Vec::new(),
            length_match_groups: Vec::new(),
            rules: DesignRules::default(),
        }
    }
}

/// Concrete component instance placed on the schematic and board.
#[derive(Debug, Clone)]
pub struct PartInstance {
    pub designator: String,
    pub spec: ComponentSpec,
    /// Human-readable value or part number (e.g., "10k", "100nF", "AMS1117-3.3").
    pub value_str: String,
    /// Parsed SI primary numeric value when applicable (Ohms, Farads, Henries, Amps, etc.).
    pub numeric_value: Option<f64>,
    /// Extra device physical parameters (e.g. `vout`, `vdrop`, `vf`, `gbw`, `beta`, `vth`).
    pub params: BTreeMap<String, f64>,
    /// Optional fixed PCB placement `(x_mm, y_mm, rot_deg)`.
    pub fixed_placement: Option<(f64, f64, f64)>,
    /// True if placed on the bottom side (`B.Cu` / `B.Fab`) for double-sided SMT assembly.
    pub on_bottom: bool,
}

impl PartInstance {
    pub fn param(&self, key: &str) -> Option<f64> {
        self.params.get(&key.to_ascii_lowercase()).copied()
    }
}

/// Electrical net class carrying physical routing constraints.
#[derive(Debug, Clone, PartialEq)]
pub enum NetClass {
    Signal,
    Power { width_mm: f64 },
    DiffPair { pair: String, width_mm: f64, gap_mm: f64 },
}

/// A single pin connection in a net `(part_index, pin_index)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PinRef {
    pub part_idx: usize,
    pub pin_idx: usize,
}

#[derive(Debug, Clone)]
pub struct Net {
    pub name: String,
    pub pins: Vec<PinRef>,
    pub class: NetClass,
    pub is_pour: bool,
    pub is_ground: bool,
    /// Optional target impedance in Ohms (`Z0` for single-ended, `Zdiff` for differential pair).
    pub target_impedance_ohm: Option<f64>,
}

impl Net {
    pub fn trace_width(&self, rules: &DesignRules) -> f64 {
        match &self.class {
            NetClass::Signal => rules.trace_mm,
            NetClass::Power { width_mm } => *width_mm,
            NetClass::DiffPair { width_mm, .. } => *width_mm,
        }
    }
}

/// Excitation waveform for an independent voltage or current source.
#[derive(Debug, Clone)]
pub enum Waveform {
    Dc(f64),
    Ac { dc: f64, mag: f64, phase_deg: f64 },
    Sin { offset: f64, amp: f64, freq_hz: f64, phase_deg: f64 },
    TwoTone { offset: f64, amp1: f64, f1_hz: f64, amp2: f64, f2_hz: f64 },
    Pulse {
        v1: f64,
        v2: f64,
        delay_s: f64,
        rise_s: f64,
        fall_s: f64,
        width_s: f64,
        period_s: f64,
    },
    Step { v1: f64, v2: f64, t_step_s: f64, rise_s: f64 },
    /// Arbitrary piecewise-linear `(time_s, value)` waveform sorted by time.
    Pwl(Vec<(f64, f64)>),
}

impl Waveform {
    pub fn dc_value(&self) -> f64 {
        match self {
            Self::Dc(v) => *v,
            Self::Ac { dc, .. } => *dc,
            Self::Sin { offset, .. } => *offset,
            Self::TwoTone { offset, .. } => *offset,
            Self::Pulse { v1, .. } => *v1,
            Self::Step { v2, .. } => *v2,
            Self::Pwl(pts) => pts.first().map(|p| p.1).unwrap_or(0.0),
        }
    }

    pub fn ac_phasor(&self) -> (f64, f64) {
        match self {
            Self::Ac { mag, phase_deg, .. } => (*mag, *phase_deg),
            _ => (0.0, 0.0),
        }
    }

    /// Evaluate instantaneous waveform value at time `t` (seconds).
    pub fn eval_at(&self, t: f64) -> f64 {
        match self {
            Self::Dc(v) => *v,
            Self::Ac { dc, .. } => *dc,
            Self::Sin {
                offset,
                amp,
                freq_hz,
                phase_deg,
            } => offset + amp * (2.0 * std::f64::consts::PI * freq_hz * t + phase_deg.to_radians()).sin(),
            Self::TwoTone {
                offset,
                amp1,
                f1_hz,
                amp2,
                f2_hz,
            } => {
                let tau = 2.0 * std::f64::consts::PI;
                offset + amp1 * (tau * f1_hz * t).sin() + amp2 * (tau * f2_hz * t).sin()
            }
            Self::Step {
                v1,
                v2,
                t_step_s,
                rise_s,
            } => {
                if t <= *t_step_s {
                    *v1
                } else if *rise_s > 0.0 && t < *t_step_s + *rise_s {
                    *v1 + (*v2 - *v1) * ((t - *t_step_s) / *rise_s)
                } else {
                    *v2
                }
            }
            Self::Pulse {
                v1,
                v2,
                delay_s,
                rise_s,
                fall_s,
                width_s,
                period_s,
            } => {
                if t < *delay_s {
                    return *v1;
                }
                let dt = if *period_s > 0.0 {
                    (t - *delay_s) % *period_s
                } else {
                    t - *delay_s
                };
                if dt < *rise_s && *rise_s > 0.0 {
                    *v1 + (*v2 - *v1) * (dt / *rise_s)
                } else if dt < *rise_s + *width_s {
                    *v2
                } else if dt < *rise_s + *width_s + *fall_s && *fall_s > 0.0 {
                    *v2 + (*v1 - *v2) * ((dt - *rise_s - *width_s) / *fall_s)
                } else {
                    *v1
                }
            }
            Self::Pwl(pts) => {
                if pts.is_empty() {
                    return 0.0;
                }
                if t <= pts[0].0 {
                    return pts[0].1;
                }
                for w in pts.windows(2) {
                    let (t0, v0) = w[0];
                    let (t1, v1) = w[1];
                    if t <= t1 {
                        let span = t1 - t0;
                        return if span > 1e-18 {
                            v0 + (v1 - v0) * ((t - t0) / span)
                        } else {
                            v1
                        };
                    }
                }
                pts[pts.len() - 1].1
            }
        }
    }

    /// Return the next exact piecewise waveform corner/transition time strictly greater than `t + 1e-13`.
    /// Used by the transient solver for SPICE breakpoint clamping across sharp PWM/Step/PWL edges.
    pub fn next_breakpoint(&self, t: f64) -> Option<f64> {
        let eps = 1e-13;
        match self {
            Self::Step { t_step_s, rise_s, .. } => {
                if *t_step_s > t + eps {
                    Some(*t_step_s)
                } else if *rise_s > 0.0 && *t_step_s + *rise_s > t + eps {
                    Some(*t_step_s + *rise_s)
                } else {
                    None
                }
            }
            Self::Pulse {
                delay_s,
                rise_s,
                fall_s,
                width_s,
                period_s,
                ..
            } => {
                if t + eps < *delay_s {
                    return Some(*delay_s);
                }
                let edges = [
                    0.0,
                    *rise_s,
                    *rise_s + *width_s,
                    *rise_s + *width_s + *fall_s,
                ];
                if *period_s > 0.0 {
                    let k = ((t - *delay_s) / *period_s).floor().max(0.0);
                    let base = *delay_s + k * *period_s;
                    for &e in &edges {
                        let cand = base + e;
                        if cand > t + eps {
                            return Some(cand);
                        }
                    }
                    Some(base + *period_s)
                } else {
                    for &e in &edges {
                        let cand = *delay_s + e;
                        if cand > t + eps {
                            return Some(cand);
                        }
                    }
                    None
                }
            }
            Self::Pwl(pts) => pts.iter().map(|&(tp, _)| tp).find(|&tp| tp > t + eps),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SourceKind {
    Voltage,
    Current,
}

#[derive(Debug, Clone)]
pub struct SourceSpec {
    pub name: String,
    pub kind: SourceKind,
    pub pos_net: String,
    pub neg_net: String,
    pub waveform: Waveform,
}

#[derive(Debug, Clone)]
pub enum AnalysisSpec {
    Op,
    DcSweep {
        source_name: String,
        start: f64,
        stop: f64,
        step: f64,
        probes: Vec<String>,
    },
    Ac {
        f_start: f64,
        f_stop: f64,
        points: usize,
        input_source: String,
        output_net: String,
        max_peak_db: Option<f64>,
    },
    Transient {
        t_start: f64,
        t_stop: f64,
        t_step: f64,
        uic: bool,
        probes: Vec<String>,
    },
    TempSweep {
        t_start_c: f64,
        t_stop_c: f64,
        step_c: f64,
        probes: Vec<String>,
    },
    MonteCarlo {
        runs: usize,
        tol_override: Option<f64>,
        seed: u64,
        probes: Vec<String>,
    },
    Noise {
        f_start: f64,
        f_stop: f64,
        points: usize,
        output_net: String,
        ref_signal_vrms: f64,
    },
    Fft {
        probes: Vec<String>,
        points: usize,
    },
    ParamSweep {
        target: String,
        start: f64,
        stop: f64,
        points: usize,
        log_scale: bool,
        probes: Vec<String>,
    },
    SParam {
        f_start: f64,
        f_stop: f64,
        points: usize,
        z0_ohm: f64,
        port1_net: String,
        port2_net: String,
    },
    WorstCaseCorner {
        t_min_c: f64,
        t_max_c: f64,
        tol_override: Option<f64>,
        probes: Vec<String>,
    },
    Stability {
        min_pm_deg: f64,
        min_gm_db: f64,
        max_peaking_db: f64,
        output_net: Option<String>,
    },
    Pdn {
        rail_net: String,
        z_target_ohm: f64,
        f_start: f64,
        f_stop: f64,
        points: usize,
    },
    /// Small-signal input (`is_input=true`) or output (`is_input=false`) impedance sweep `Z(f)`.
    Impedance {
        is_input: bool,
        node_net: String,
        f_start: f64,
        f_stop: f64,
        points: usize,
    },
    /// Power Supply Rejection Ratio sweep `PSRR(f) = -20*log10(|V_out / V_supply|)`.
    Psrr {
        supply_net: String,
        output_net: String,
        min_db: f64,
        f_start: f64,
        f_stop: f64,
        points: usize,
    },
    /// Adjoint-matrix DC sensitivity analysis (`.SENS V(OUT)`).
    Sensitivity {
        output_net: String,
    },
    /// Small-signal DC transfer function analysis (`.TF V(OUT) VIN` -> gain, Rin, Rout).
    TransferFunction {
        output_net: String,
        input_source: String,
    },
    /// Power conversion efficiency & component loss breakdown audit (`efficiency input(V_IN) load(RL) [min_eff=80] [window_pct=25]`).
    Efficiency {
        input_source: String,
        load_part: String,
        min_eff_pct: f64,
        window_pct: f64,
    },
    /// High-speed PRBS digital channel eye diagram margin analysis (`eye input(V_IN) output(VOUT) bitrate=100M [bits=24] [rise=0.5ns] [min_eye=50]`).
    Eye {
        input_source: String,
        output_net: String,
        bitrate_bps: f64,
        bits: usize,
        rise_s: f64,
        min_eye_pct: f64,
    },
    /// Power-up inrush current & I²t melting-integral audit (`inrush source(V_IN) [max_i=2.0] [max_i2t=0.05]`).
    Inrush {
        source_name: String,
        max_i_a: f64,
        max_i2t: Option<f64>,
    },
    /// AC power quality, true power factor & current THD audit (`power_quality source(V_IN) freq=50 [min_pf=0.85] [max_thd=20]`).
    PowerQuality {
        source_name: String,
        freq_hz: f64,
        min_pf: f64,
        max_thd_pct: f64,
    },
    /// Bidirectional SPICE <-> 2D board thermal PDE self-consistent electro-thermal co-simulation
    /// (`electro_thermal [max_iter=6] [tol=0.2] [runaway_c=135]`).
    ElectroThermal {
        max_iter: usize,
        tol_c: f64,
        runaway_c: f64,
    },
}

#[derive(Debug, Clone)]
pub enum SimAssertion {
    OpVoltageRange { net: String, min_v: f64, max_v: f64 },
    AcCutoffRange { net: String, min_hz: f64, max_hz: f64 },
    NoiseRmsRange { net: String, min_v: f64, max_v: f64 },
    FftThdMax { net: String, max_thd_pct: f64 },
    FftThdRange { net: String, min_thd_pct: f64, max_thd_pct: f64 },
    TranOvershootMax { net: String, max_pct: f64 },
    TranRiseTimeMax { net: String, max_s: f64 },
    TranSettlingTimeMax { net: String, max_s: f64 },
    InrushMax { source_name: String, max_i_a: f64 },
}

/// Mutual inductance coupling `M = k * sqrt(L1 * L2)` between two inductors (`|k| < 1`).
#[derive(Debug, Clone)]
pub struct CouplingSpec {
    pub name: String,
    pub l1: String,
    pub l2: String,
    pub k: f64,
}

/// Lossless 2-port transmission line (`tline T1 (IN, GND, OUT, GND) z0=50 td=2ns` or `tline T1 (IN, OUT) z0=50 td=2ns`).
#[derive(Debug, Clone)]
pub struct TLineSpec {
    pub name: String,
    pub port1_pos: String,
    pub port1_neg: String,
    pub port2_pos: String,
    pub port2_neg: String,
    pub z0_ohm: f64,
    pub td_s: f64,
    /// Optional total insertion loss in dB at 1 GHz (scales as sqrt(f / 1GHz) in AC MNA; `0.0` = lossless).
    pub loss_db: f64,
}

/// Linear dependent controlled source (`vcvs E1 (OUT, GND, INP, INN) gain=100` or `vccs G1 ... gm=10m`).
#[derive(Debug, Clone)]
pub struct ControlledSourceSpec {
    pub name: String,
    pub is_vcvs: bool,
    pub out_pos: String,
    pub out_neg: String,
    pub ctrl_pos: String,
    pub ctrl_neg: String,
    pub gain: f64,
}

/// Linear current-controlled dependent source (`cccs F1 (OUT, GND) ctrl=V1 gain=50` or `ccvs H1 ... rm=100`).
#[derive(Debug, Clone)]
pub struct CurrentControlledSourceSpec {
    pub name: String,
    pub is_ccvs: bool,
    pub out_pos: String,
    pub out_neg: String,
    pub ctrl_source: String,
    pub gain: f64,
}

/// Post-route physical trace back-annotation SI audit (`tline_net(NET) [max_overshoot=15] [rs=15] [rl=1M] [rise=0.25ns]`).
#[derive(Debug, Clone)]
pub struct TLineNetAuditSpec {
    pub net_name: String,
    pub max_overshoot_pct: f64,
    pub r_source_ohm: f64,
    pub r_load_ohm: f64,
    pub rise_s: f64,
}

#[derive(Debug, Clone, Default)]
pub struct SimSpec {
    pub sources: Vec<SourceSpec>,
    pub couplings: Vec<CouplingSpec>,
    pub tlines: Vec<TLineSpec>,
    pub controlled_sources: Vec<ControlledSourceSpec>,
    pub current_controlled_sources: Vec<CurrentControlledSourceSpec>,
    pub tline_nets: Vec<TLineNetAuditSpec>,
    pub analyses: Vec<AnalysisSpec>,
    pub assertions: Vec<SimAssertion>,
}

/// Complete compiled hardware circuit ready for simulation, rendering, layout, routing, and export.
#[derive(Debug, Clone)]
pub struct Circuit {
    pub board: BoardSpec,
    pub parts: Vec<PartInstance>,
    pub nets: Vec<Net>,
    pub sim: SimSpec,
}

impl Circuit {
    pub fn find_net(&self, name: &str) -> Option<(usize, &Net)> {
        self.nets
            .iter()
            .enumerate()
            .find(|(_, n)| n.name.eq_ignore_ascii_case(name))
    }

    pub fn find_part(&self, designator: &str) -> Option<(usize, &PartInstance)> {
        self.parts
            .iter()
            .enumerate()
            .find(|(_, p)| p.designator.eq_ignore_ascii_case(designator))
    }

    /// Look up which net index a given `(part_idx, pin_idx)` belongs to, if connected.
    pub fn pin_net(&self, part_idx: usize, pin_idx: usize) -> Option<usize> {
        self.nets
            .iter()
            .position(|net| net.pins.contains(&PinRef { part_idx, pin_idx }))
    }

    /// Return the index of the ground net (named GND/VSS/AGND/DGND/0), if present.
    pub fn ground_net_idx(&self) -> Option<usize> {
        self.nets.iter().position(|n| n.is_ground)
    }
}
