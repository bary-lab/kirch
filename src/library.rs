//! Built-in standard electronic component and IPC-7351 footprint library.

use crate::math::{Point, Rect};

/// Broad electrical & physical category of a component.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PartKind {
    Resistor,
    Capacitor,
    Inductor,
    Fuse,
    Diode,
    Schottky,
    Zener,
    Led,
    Npn,
    Pnp,
    Nmos,
    Pmos,
    OpAmp,
    Timer555,
    Ldo,
    Mcu,
    Sensor,
    Connector,
    TestPoint,
    Crystal,
    Switch,
    VSwitch,
}

impl PartKind {
    pub fn is_passive(self) -> bool {
        matches!(
            self,
            Self::Resistor | Self::Capacitor | Self::Inductor | Self::Fuse | Self::Crystal | Self::Switch
        )
    }

    pub fn is_ic_or_module(self) -> bool {
        matches!(self, Self::OpAmp | Self::Timer555 | Self::Ldo | Self::Mcu | Self::Sensor | Self::VSwitch)
    }
}

/// Pin electrical direction used by ERC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PinElecType {
    PowerIn,
    PowerOut,
    Ground,
    Input,
    Output,
    BiDir,
    Passive,
    NoConnect,
}

/// Physical pad geometry shape.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PadShape {
    Rect,
    RoundRect,
    Circle,
    Oval,
}

/// Preferred side of a schematic symbol for pin placement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SchSide {
    Left,
    Right,
    Top,
    Bottom,
}

/// Schematic symbol drawing style.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SymbolStyle {
    Resistor,
    Capacitor,
    CapacitorPol,
    Inductor,
    Fuse,
    Diode,
    Schottky,
    Zener,
    Led,
    Npn,
    Pnp,
    Nmos,
    Pmos,
    OpAmp,
    IcBox,
    Connector,
    Crystal,
    Switch,
}

/// Definition of a single pin/pad inside a component template.
#[derive(Debug, Clone)]
pub struct PinDef {
    pub number: String,
    pub name: String,
    pub aliases: Vec<String>,
    pub elec_type: PinElecType,
    /// Pad center offset relative to footprint origin (mm).
    pub pad_x: f64,
    pub pad_y: f64,
    pub pad_w: f64,
    pub pad_h: f64,
    pub pad_shape: PadShape,
    /// Drill diameter in mm (`None` for SMD top pad, `Some(d)` for plated through-hole).
    pub drill: Option<f64>,
    pub sch_side: SchSide,
}

impl PinDef {
    pub fn matches_name(&self, query: &str) -> bool {
        let q = query.trim();
        self.number.eq_ignore_ascii_case(q)
            || self.name.eq_ignore_ascii_case(q)
            || self.aliases.iter().any(|a| a.eq_ignore_ascii_case(q))
    }

    pub fn is_through_hole(&self) -> bool {
        self.drill.is_some()
    }
}

/// Complete template for a built-in component type (schematic symbol + IPC-7351 footprint + thermal specs).
#[derive(Debug, Clone)]
pub struct ComponentSpec {
    pub type_name: String,
    pub kind: PartKind,
    pub footprint_name: String,
    pub symbol: SymbolStyle,
    /// Silkscreen body outline width & height (mm).
    pub body_w: f64,
    pub body_h: f64,
    /// Placement courtyard width & height including pads & margin (mm).
    pub courtyard_w: f64,
    pub courtyard_h: f64,
    /// Package junction-to-ambient thermal resistance (°C/W) for temperature rise estimation.
    pub rtheta_ja: f64,
    /// Maximum continuous rated power dissipation (W).
    pub max_power_w: f64,
    pub pins: Vec<PinDef>,
}

impl ComponentSpec {
    pub fn find_pin(&self, pin_ref: &str) -> Option<(usize, &PinDef)> {
        self.pins
            .iter()
            .enumerate()
            .find(|(_, p)| p.matches_name(pin_ref))
    }

    /// Compute the rotated courtyard bounding box centered at `(cx, cy)` with `rot_deg`.
    pub fn courtyard_rect(&self, cx: f64, cy: f64, rot_deg: f64) -> Rect {
        let hw = self.courtyard_w * 0.5;
        let hh = self.courtyard_h * 0.5;
        let corners = [
            Point::new(-hw, -hh).rotate_deg(rot_deg),
            Point::new(hw, -hh).rotate_deg(rot_deg),
            Point::new(hw, hh).rotate_deg(rot_deg),
            Point::new(-hw, hh).rotate_deg(rot_deg),
        ];
        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for c in corners {
            min_x = min_x.min(cx + c.x);
            min_y = min_y.min(cy + c.y);
            max_x = max_x.max(cx + c.x);
            max_y = max_y.max(cy + c.y);
        }
        Rect {
            min_x,
            min_y,
            max_x,
            max_y,
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn pin(
    num: &str,
    name: &str,
    aliases: &[&str],
    elec_type: PinElecType,
    pad_x: f64,
    pad_y: f64,
    pad_w: f64,
    pad_h: f64,
    pad_shape: PadShape,
    drill: Option<f64>,
    sch_side: SchSide,
) -> PinDef {
    PinDef {
        number: num.to_string(),
        name: name.to_string(),
        aliases: aliases.iter().map(|s| (*s).to_string()).collect(),
        elec_type,
        pad_x,
        pad_y,
        pad_w,
        pad_h,
        pad_shape,
        drill,
        sch_side,
    }
}

#[allow(clippy::too_many_arguments)]
fn two_pin_smd(
    type_name: &str,
    kind: PartKind,
    fp: &str,
    symbol: SymbolStyle,
    pitch: f64,
    pw: f64,
    ph: f64,
    bw: f64,
    bh: f64,
    rtheta: f64,
    max_p: f64,
    p1: (&str, &[&str]),
    p2: (&str, &[&str]),
) -> ComponentSpec {
    let half = pitch * 0.5;
    let cw = (pitch + pw + 0.8).max(bw + 0.8);
    let ch = (ph + 0.8).max(bh + 0.8);
    ComponentSpec {
        type_name: type_name.to_string(),
        kind,
        footprint_name: fp.to_string(),
        symbol,
        body_w: bw,
        body_h: bh,
        courtyard_w: cw,
        courtyard_h: ch,
        rtheta_ja: rtheta,
        max_power_w: max_p,
        pins: vec![
            pin("1", p1.0, p1.1, PinElecType::Passive, -half, 0.0, pw, ph, PadShape::RoundRect, None, SchSide::Left),
            pin("2", p2.0, p2.1, PinElecType::Passive, half, 0.0, pw, ph, PadShape::RoundRect, None, SchSide::Right),
        ],
    }
}

/// Look up a built-in component specification by its DSL type name (case-insensitive, supports common aliases).
pub fn lookup_component(raw_type: &str) -> Option<ComponentSpec> {
    let key = raw_type.trim().to_ascii_lowercase();
    let spec = match key.as_str() {
        // ---- Resistors ----
        "res_0402" | "r_0402" => two_pin_smd(
            "res_0402", PartKind::Resistor, "R_0402_1005Metric", SymbolStyle::Resistor,
            1.0, 0.55, 0.6, 1.0, 0.5, 400.0, 0.0625,
            ("1", &["P", "A", "IN"]), ("2", &["N", "B", "OUT"]),
        ),
        "res_0603" | "r_0603" | "res" | "resistor" => two_pin_smd(
            "res_0603", PartKind::Resistor, "R_0603_1608Metric", SymbolStyle::Resistor,
            1.6, 0.8, 0.9, 1.6, 0.8, 300.0, 0.1,
            ("1", &["P", "A", "IN"]), ("2", &["N", "B", "OUT"]),
        ),
        "res_0805" | "r_0805" => two_pin_smd(
            "res_0805", PartKind::Resistor, "R_0805_2012Metric", SymbolStyle::Resistor,
            2.0, 1.0, 1.3, 2.0, 1.25, 220.0, 0.125,
            ("1", &["P", "A", "IN"]), ("2", &["N", "B", "OUT"]),
        ),
        "res_1206" | "r_1206" => two_pin_smd(
            "res_1206", PartKind::Resistor, "R_1206_3216Metric", SymbolStyle::Resistor,
            3.0, 1.2, 1.7, 3.2, 1.6, 160.0, 0.25,
            ("1", &["P", "A", "IN"]), ("2", &["N", "B", "OUT"]),
        ),

        // ---- Capacitors ----
        "cap_0402" | "c_0402" => two_pin_smd(
            "cap_0402", PartKind::Capacitor, "C_0402_1005Metric", SymbolStyle::Capacitor,
            1.0, 0.55, 0.6, 1.0, 0.5, 350.0, 0.05,
            ("1", &["P", "+", "POS"]), ("2", &["N", "-", "NEG"]),
        ),
        "cap_0603" | "c_0603" | "cap" | "capacitor" => two_pin_smd(
            "cap_0603", PartKind::Capacitor, "C_0603_1608Metric", SymbolStyle::Capacitor,
            1.6, 0.8, 0.9, 1.6, 0.8, 280.0, 0.1,
            ("1", &["P", "+", "POS"]), ("2", &["N", "-", "NEG"]),
        ),
        "cap_0805" | "c_0805" => two_pin_smd(
            "cap_0805", PartKind::Capacitor, "C_0805_2012Metric", SymbolStyle::Capacitor,
            2.0, 1.0, 1.3, 2.0, 1.25, 200.0, 0.15,
            ("1", &["P", "+", "POS"]), ("2", &["N", "-", "NEG"]),
        ),
        "cap_1206" | "c_1206" | "cap_pol_1206" => two_pin_smd(
            "cap_1206", PartKind::Capacitor, "C_1206_3216Metric", SymbolStyle::CapacitorPol,
            3.0, 1.2, 1.7, 3.2, 1.6, 150.0, 0.25,
            ("1", &["P", "+", "POS"]), ("2", &["N", "-", "NEG"]),
        ),
        "cap_elec_5mm" | "cap_elec" => ComponentSpec {
            type_name: "cap_elec_5mm".to_string(),
            kind: PartKind::Capacitor,
            footprint_name: "CP_Radial_D5.0mm_P2.00mm".to_string(),
            symbol: SymbolStyle::CapacitorPol,
            body_w: 5.0,
            body_h: 5.0,
            courtyard_w: 5.8,
            courtyard_h: 5.8,
            rtheta_ja: 120.0,
            max_power_w: 0.5,
            pins: vec![
                pin("1", "+", &["P", "POS"], PinElecType::Passive, -1.0, 0.0, 1.5, 1.5, PadShape::Rect, Some(0.8), SchSide::Left),
                pin("2", "-", &["N", "NEG"], PinElecType::Passive, 1.0, 0.0, 1.5, 1.5, PadShape::Circle, Some(0.8), SchSide::Right),
            ],
        },

        // ---- Inductors & Fuses ----
        "ind_0603" | "l_0603" => two_pin_smd(
            "ind_0603", PartKind::Inductor, "L_0603_1608Metric", SymbolStyle::Inductor,
            1.6, 0.8, 0.9, 1.6, 0.8, 250.0, 0.15,
            ("1", &["IN", "A"]), ("2", &["OUT", "B"]),
        ),
        "ind_0805" | "l_0805" | "ind" | "inductor" => two_pin_smd(
            "ind_0805", PartKind::Inductor, "L_0805_2012Metric", SymbolStyle::Inductor,
            2.0, 1.0, 1.3, 2.0, 1.25, 180.0, 0.25,
            ("1", &["IN", "A"]), ("2", &["OUT", "B"]),
        ),
        "ind_1210" | "l_1210" => two_pin_smd(
            "ind_1210", PartKind::Inductor, "L_1210_3225Metric", SymbolStyle::Inductor,
            3.0, 1.2, 2.5, 3.2, 2.5, 120.0, 0.5,
            ("1", &["IN", "A"]), ("2", &["OUT", "B"]),
        ),
        "fuse_0805" | "fuse" => two_pin_smd(
            "fuse_0805", PartKind::Fuse, "Fuse_0805_2012Metric", SymbolStyle::Fuse,
            2.0, 1.0, 1.3, 2.0, 1.25, 200.0, 0.25,
            ("1", &["IN"]), ("2", &["OUT"]),
        ),

        // ---- Diodes & LEDs ----
        "diode_sod123" | "diode" => two_pin_smd(
            "diode_sod123", PartKind::Diode, "D_SOD-123", SymbolStyle::Diode,
            3.2, 0.9, 1.1, 2.7, 1.6, 250.0, 0.5,
            ("A", &["1", "ANODE", "+"]), ("K", &["2", "C", "CATHODE", "-"]),
        ),
        "schottky_sod123" | "schottky" => two_pin_smd(
            "schottky_sod123", PartKind::Schottky, "D_SOD-123", SymbolStyle::Schottky,
            3.2, 0.9, 1.1, 2.7, 1.6, 230.0, 0.5,
            ("A", &["1", "ANODE", "+"]), ("K", &["2", "C", "CATHODE", "-"]),
        ),
        "zener_sod123" | "zener" => two_pin_smd(
            "zener_sod123", PartKind::Zener, "D_SOD-123", SymbolStyle::Zener,
            3.2, 0.9, 1.1, 2.7, 1.6, 250.0, 0.5,
            ("A", &["1", "ANODE"]), ("K", &["2", "C", "CATHODE"]),
        ),
        "led_0603" | "led" => two_pin_smd(
            "led_0603", PartKind::Led, "LED_0603_1608Metric", SymbolStyle::Led,
            1.6, 0.8, 0.9, 1.6, 0.8, 350.0, 0.08,
            ("A", &["1", "ANODE", "+"]), ("K", &["2", "C", "CATHODE", "-"]),
        ),
        "led_0805" => two_pin_smd(
            "led_0805", PartKind::Led, "LED_0805_2012Metric", SymbolStyle::Led,
            2.0, 1.0, 1.3, 2.0, 1.25, 280.0, 0.1,
            ("A", &["1", "ANODE", "+"]), ("K", &["2", "C", "CATHODE", "-"]),
        ),

        // ---- Transistors (SOT-23) ----
        "npn_sot23" | "npn" => ComponentSpec {
            type_name: "npn_sot23".to_string(),
            kind: PartKind::Npn,
            footprint_name: "SOT-23".to_string(),
            symbol: SymbolStyle::Npn,
            body_w: 2.9,
            body_h: 1.3,
            courtyard_w: 3.8,
            courtyard_h: 3.8,
            rtheta_ja: 350.0,
            max_power_w: 0.25,
            pins: vec![
                pin("1", "B", &["BASE"], PinElecType::Input, -0.95, 1.1, 0.7, 0.9, PadShape::RoundRect, None, SchSide::Left),
                pin("2", "E", &["EMITTER"], PinElecType::Passive, 0.95, 1.1, 0.7, 0.9, PadShape::RoundRect, None, SchSide::Bottom),
                pin("3", "C", &["COLLECTOR"], PinElecType::Passive, 0.0, -1.1, 0.7, 0.9, PadShape::RoundRect, None, SchSide::Top),
            ],
        },
        "pnp_sot23" | "pnp" => ComponentSpec {
            type_name: "pnp_sot23".to_string(),
            kind: PartKind::Pnp,
            footprint_name: "SOT-23".to_string(),
            symbol: SymbolStyle::Pnp,
            body_w: 2.9,
            body_h: 1.3,
            courtyard_w: 3.8,
            courtyard_h: 3.8,
            rtheta_ja: 350.0,
            max_power_w: 0.25,
            pins: vec![
                pin("1", "B", &["BASE"], PinElecType::Input, -0.95, 1.1, 0.7, 0.9, PadShape::RoundRect, None, SchSide::Left),
                pin("2", "E", &["EMITTER"], PinElecType::Passive, 0.95, 1.1, 0.7, 0.9, PadShape::RoundRect, None, SchSide::Top),
                pin("3", "C", &["COLLECTOR"], PinElecType::Passive, 0.0, -1.1, 0.7, 0.9, PadShape::RoundRect, None, SchSide::Bottom),
            ],
        },
        "nmos_sot23" | "nmos" => ComponentSpec {
            type_name: "nmos_sot23".to_string(),
            kind: PartKind::Nmos,
            footprint_name: "SOT-23".to_string(),
            symbol: SymbolStyle::Nmos,
            body_w: 2.9,
            body_h: 1.3,
            courtyard_w: 3.8,
            courtyard_h: 3.8,
            rtheta_ja: 350.0,
            max_power_w: 0.3,
            pins: vec![
                pin("1", "G", &["GATE"], PinElecType::Input, -0.95, 1.1, 0.7, 0.9, PadShape::RoundRect, None, SchSide::Left),
                pin("2", "S", &["SOURCE"], PinElecType::Passive, 0.95, 1.1, 0.7, 0.9, PadShape::RoundRect, None, SchSide::Bottom),
                pin("3", "D", &["DRAIN"], PinElecType::Passive, 0.0, -1.1, 0.7, 0.9, PadShape::RoundRect, None, SchSide::Top),
            ],
        },
        "pmos_sot23" | "pmos" => ComponentSpec {
            type_name: "pmos_sot23".to_string(),
            kind: PartKind::Pmos,
            footprint_name: "SOT-23".to_string(),
            symbol: SymbolStyle::Pmos,
            body_w: 2.9,
            body_h: 1.3,
            courtyard_w: 3.8,
            courtyard_h: 3.8,
            rtheta_ja: 350.0,
            max_power_w: 0.3,
            pins: vec![
                pin("1", "G", &["GATE"], PinElecType::Input, -0.95, 1.1, 0.7, 0.9, PadShape::RoundRect, None, SchSide::Left),
                pin("2", "S", &["SOURCE"], PinElecType::Passive, 0.95, 1.1, 0.7, 0.9, PadShape::RoundRect, None, SchSide::Top),
                pin("3", "D", &["DRAIN"], PinElecType::Passive, 0.0, -1.1, 0.7, 0.9, PadShape::RoundRect, None, SchSide::Bottom),
            ],
        },
        "mosfet_to252" | "dpak_nmos" => ComponentSpec {
            type_name: "mosfet_to252".to_string(),
            kind: PartKind::Nmos,
            footprint_name: "TO-252-2_DPAK".to_string(),
            symbol: SymbolStyle::Nmos,
            body_w: 6.6,
            body_h: 6.1,
            courtyard_w: 7.8,
            courtyard_h: 10.4,
            rtheta_ja: 50.0,
            max_power_w: 2.5,
            pins: vec![
                pin("1", "G", &["GATE"], PinElecType::Input, -2.28, 3.8, 1.3, 2.2, PadShape::RoundRect, None, SchSide::Left),
                pin("2", "D", &["DRAIN", "TAB"], PinElecType::Passive, 0.0, -2.6, 5.6, 5.4, PadShape::RoundRect, None, SchSide::Top),
                pin("3", "S", &["SOURCE"], PinElecType::Passive, 2.28, 3.8, 1.3, 2.2, PadShape::RoundRect, None, SchSide::Bottom),
            ],
        },

        // ---- Op-Amp (SOIC-8 standard pinout, e.g. TL071 / OPA134 / uA741) ----
        "opamp_soic8" | "opamp" => ComponentSpec {
            type_name: "opamp_soic8".to_string(),
            kind: PartKind::OpAmp,
            footprint_name: "SOIC-8_3.9x4.9mm_P1.27mm".to_string(),
            symbol: SymbolStyle::OpAmp,
            body_w: 3.9,
            body_h: 4.9,
            courtyard_w: 7.8,
            courtyard_h: 5.8,
            rtheta_ja: 120.0,
            max_power_w: 0.6,
            pins: vec![
                pin("1", "NULL1", &["NC1"], PinElecType::NoConnect, -2.7, -1.905, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Bottom),
                pin("2", "INM", &["IN-", "-", "INV"], PinElecType::Input, -2.7, -0.635, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Left),
                pin("3", "INP", &["IN+", "+", "NONINV"], PinElecType::Input, -2.7, 0.635, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Left),
                pin("4", "VEE", &["V-", "VSS", "GND"], PinElecType::PowerIn, -2.7, 1.905, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Bottom),
                pin("5", "NULL2", &["NC2"], PinElecType::NoConnect, 2.7, 1.905, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Bottom),
                pin("6", "OUT", &["VO", "Y"], PinElecType::Output, 2.7, 0.635, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Right),
                pin("7", "VCC", &["V+", "VDD"], PinElecType::PowerIn, 2.7, -0.635, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Top),
                pin("8", "NC", &["NC3"], PinElecType::NoConnect, 2.7, -1.905, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Top),
            ],
        },

        // ---- NE555 Timer (SOIC-8) ----
        "timer555_soic8" | "ne555" | "555" => ComponentSpec {
            type_name: "timer555_soic8".to_string(),
            kind: PartKind::Timer555,
            footprint_name: "SOIC-8_3.9x4.9mm_P1.27mm".to_string(),
            symbol: SymbolStyle::IcBox,
            body_w: 3.9,
            body_h: 4.9,
            courtyard_w: 7.8,
            courtyard_h: 5.8,
            rtheta_ja: 120.0,
            max_power_w: 0.6,
            pins: vec![
                pin("1", "GND", &["VSS"], PinElecType::Ground, -2.7, -1.905, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Bottom),
                pin("2", "TRIG", &["TR"], PinElecType::Input, -2.7, -0.635, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Left),
                pin("3", "OUT", &["Q"], PinElecType::Output, -2.7, 0.635, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Right),
                pin("4", "RST", &["RESET"], PinElecType::Input, -2.7, 1.905, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Top),
                pin("5", "CV", &["CTRL"], PinElecType::Passive, 2.7, 1.905, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Right),
                pin("6", "THRES", &["THR"], PinElecType::Input, 2.7, 0.635, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Left),
                pin("7", "DIS", &["DISCH"], PinElecType::Output, 2.7, -0.635, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Left),
                pin("8", "VCC", &["VDD"], PinElecType::PowerIn, 2.7, -1.905, 1.5, 0.62, PadShape::RoundRect, None, SchSide::Top),
            ],
        },

        // ---- LDO Voltage Regulators ----
        "ldo_sot223" | "ams1117" | "ldo" => ComponentSpec {
            type_name: "ldo_sot223".to_string(),
            kind: PartKind::Ldo,
            footprint_name: "SOT-223-3_TabPin2".to_string(),
            symbol: SymbolStyle::IcBox,
            body_w: 6.5,
            body_h: 3.5,
            courtyard_w: 7.8,
            courtyard_h: 8.4,
            rtheta_ja: 90.0,
            max_power_w: 1.0,
            pins: vec![
                pin("1", "GND", &["ADJ"], PinElecType::Ground, -2.3, 3.1, 1.1, 1.6, PadShape::RoundRect, None, SchSide::Bottom),
                pin("2", "OUT", &["VOUT"], PinElecType::PowerOut, 0.0, 3.1, 1.1, 1.6, PadShape::RoundRect, None, SchSide::Right),
                pin("3", "IN", &["VIN"], PinElecType::PowerIn, 2.3, 3.1, 1.1, 1.6, PadShape::RoundRect, None, SchSide::Left),
                pin("4", "TAB", &["OUT_TAB"], PinElecType::NoConnect, 0.0, -3.1, 3.4, 1.6, PadShape::RoundRect, None, SchSide::Top),
            ],
        },
        "ldo_sot23_5" => ComponentSpec {
            type_name: "ldo_sot23_5".to_string(),
            kind: PartKind::Ldo,
            footprint_name: "SOT-23-5".to_string(),
            symbol: SymbolStyle::IcBox,
            body_w: 2.9,
            body_h: 1.6,
            courtyard_w: 4.0,
            courtyard_h: 4.4,
            rtheta_ja: 220.0,
            max_power_w: 0.4,
            pins: vec![
                pin("1", "IN", &["VIN"], PinElecType::PowerIn, -0.95, 1.3, 0.55, 1.0, PadShape::RoundRect, None, SchSide::Left),
                pin("2", "GND", &["VSS"], PinElecType::Ground, 0.0, 1.3, 0.55, 1.0, PadShape::RoundRect, None, SchSide::Bottom),
                pin("3", "EN", &["SHDN"], PinElecType::Input, 0.95, 1.3, 0.55, 1.0, PadShape::RoundRect, None, SchSide::Left),
                pin("4", "NC", &["BYP"], PinElecType::NoConnect, 0.95, -1.3, 0.55, 1.0, PadShape::RoundRect, None, SchSide::Bottom),
                pin("5", "OUT", &["VOUT"], PinElecType::PowerOut, -0.95, -1.3, 0.55, 1.0, PadShape::RoundRect, None, SchSide::Right),
            ],
        },

        // ---- Crystal 3225 SMD ----
        "xtal_3225" | "crystal" | "xtal" => ComponentSpec {
            type_name: "xtal_3225".to_string(),
            kind: PartKind::Crystal,
            footprint_name: "Crystal_SMD_3225-4Pin_3.2x2.5mm".to_string(),
            symbol: SymbolStyle::Crystal,
            body_w: 3.2,
            body_h: 2.5,
            courtyard_w: 4.4,
            courtyard_h: 3.6,
            rtheta_ja: 200.0,
            max_power_w: 0.01,
            pins: vec![
                pin("1", "X1", &["IN", "XI"], PinElecType::Passive, -1.1, 0.85, 1.1, 0.9, PadShape::RoundRect, None, SchSide::Left),
                pin("2", "GND1", &["GND"], PinElecType::Ground, 1.1, 0.85, 1.1, 0.9, PadShape::RoundRect, None, SchSide::Bottom),
                pin("3", "X2", &["OUT", "XO"], PinElecType::Passive, 1.1, -0.85, 1.1, 0.9, PadShape::RoundRect, None, SchSide::Right),
                pin("4", "GND2", &["SHIELD"], PinElecType::NoConnect, -1.1, -0.85, 1.1, 0.9, PadShape::RoundRect, None, SchSide::Bottom),
            ],
        },

        // ---- Tactile Switch & Voltage-Controlled Switch ----
        "tact_sw" | "switch" | "button" => ComponentSpec {
            type_name: "tact_sw".to_string(),
            kind: PartKind::Switch,
            footprint_name: "SW_SPST_SMD_4.5x4.5mm".to_string(),
            symbol: SymbolStyle::Switch,
            body_w: 4.5,
            body_h: 4.5,
            courtyard_w: 7.4,
            courtyard_h: 5.6,
            rtheta_ja: 200.0,
            max_power_w: 0.05,
            pins: vec![
                pin("1", "A", &["IN"], PinElecType::Passive, -2.8, 0.0, 1.2, 1.4, PadShape::RoundRect, None, SchSide::Left),
                pin("2", "B", &["OUT"], PinElecType::Passive, 2.8, 0.0, 1.2, 1.4, PadShape::RoundRect, None, SchSide::Right),
            ],
        },
        "sw" | "vsw" | "vswitch" | "switch_vc" => ComponentSpec {
            type_name: "sw".to_string(),
            kind: PartKind::VSwitch,
            footprint_name: "SW_VC_4Pin_3.2x2.8mm".to_string(),
            symbol: SymbolStyle::IcBox,
            body_w: 3.2,
            body_h: 2.8,
            courtyard_w: 5.4,
            courtyard_h: 4.2,
            rtheta_ja: 90.0,
            max_power_w: 1.5,
            pins: vec![
                pin("1", "IN", &["D", "A", "P", "S1", "POS"], PinElecType::Passive, -1.6, -0.75, 0.9, 0.6, PadShape::RoundRect, None, SchSide::Left),
                pin("2", "OUT", &["S", "B", "N", "S2", "NEG"], PinElecType::Passive, 1.6, -0.75, 0.9, 0.6, PadShape::RoundRect, None, SchSide::Right),
                pin("3", "CTRL_P", &["CTRL", "G", "GATE", "CP", "VP"], PinElecType::Input, -1.6, 0.75, 0.9, 0.6, PadShape::RoundRect, None, SchSide::Top),
                pin("4", "CTRL_N", &["REF", "CN", "VN", "GND"], PinElecType::Input, 1.6, 0.75, 0.9, 0.6, PadShape::RoundRect, None, SchSide::Bottom),
            ],
        },

        // ---- I2C Sensor (8-pin SOIC/LGA breakout footprint, e.g. BME280 / SHT40) ----
        "i2c_sensor_lga8" | "i2c_sensor" | "bme280" => ComponentSpec {
            type_name: "i2c_sensor_lga8".to_string(),
            kind: PartKind::Sensor,
            footprint_name: "LGA-8_4.2x5.0mm_P1.27mm".to_string(),
            symbol: SymbolStyle::IcBox,
            body_w: 3.4,
            body_h: 4.6,
            courtyard_w: 6.8,
            courtyard_h: 5.6,
            rtheta_ja: 150.0,
            max_power_w: 0.05,
            pins: vec![
                pin("1", "VDD", &["VCC", "3V3"], PinElecType::PowerIn, -2.1, -1.905, 1.2, 0.65, PadShape::RoundRect, None, SchSide::Top),
                pin("2", "GND", &["VSS"], PinElecType::Ground, -2.1, -0.635, 1.2, 0.65, PadShape::RoundRect, None, SchSide::Bottom),
                pin("3", "SCL", &["SCK"], PinElecType::Input, -2.1, 0.635, 1.2, 0.65, PadShape::RoundRect, None, SchSide::Left),
                pin("4", "SDA", &["SDI"], PinElecType::BiDir, -2.1, 1.905, 1.2, 0.65, PadShape::RoundRect, None, SchSide::Left),
                pin("5", "ADDR", &["SDO"], PinElecType::Input, 2.1, 1.905, 1.2, 0.65, PadShape::RoundRect, None, SchSide::Right),
                pin("6", "CSB", &["CS"], PinElecType::Input, 2.1, 0.635, 1.2, 0.65, PadShape::RoundRect, None, SchSide::Right),
                pin("7", "INT", &["DRDY"], PinElecType::Output, 2.1, -0.635, 1.2, 0.65, PadShape::RoundRect, None, SchSide::Right),
                pin("8", "NC", &[], PinElecType::NoConnect, 2.1, -1.905, 1.2, 0.65, PadShape::RoundRect, None, SchSide::Right),
            ],
        },

        // ---- MCU Modules: RP2040 / ESP32 / STM32 ----
        "rp2040_mod" | "rp2040" => build_mcu_module(
            "rp2040_mod",
            "RP2040_Stamp_16Pin_P2.54mm",
            14.0,
            21.0,
            2.54,
            &[
                ("1", "VDD", &["VCC", "3V3", "V3V3"], PinElecType::PowerIn, SchSide::Top),
                ("2", "GND", &["VSS"], PinElecType::Ground, SchSide::Bottom),
                ("3", "XIN", &["OSC_IN"], PinElecType::Input, SchSide::Left),
                ("4", "XOUT", &["OSC_OUT"], PinElecType::Output, SchSide::Left),
                ("5", "RUN", &["RST", "RESET"], PinElecType::Input, SchSide::Left),
                ("6", "BOOT", &["BOOTSEL"], PinElecType::Input, SchSide::Left),
                ("7", "USB_DP", &["DP", "D+"], PinElecType::BiDir, SchSide::Left),
                ("8", "USB_DN", &["DN", "D-"], PinElecType::BiDir, SchSide::Left),
            ],
            &[
                ("9", "SDA", &["GP4", "I2C_SDA"], PinElecType::BiDir, SchSide::Right),
                ("10", "SCL", &["GP5", "I2C_SCL"], PinElecType::BiDir, SchSide::Right),
                ("11", "LED_IO", &["GP25", "STAT"], PinElecType::Output, SchSide::Right),
                ("12", "TX", &["GP0", "UART_TX"], PinElecType::Output, SchSide::Right),
                ("13", "RX", &["GP1", "UART_RX"], PinElecType::Input, SchSide::Right),
                ("14", "GPIO2", &["GP2"], PinElecType::BiDir, SchSide::Right),
                ("15", "GPIO3", &["GP3"], PinElecType::BiDir, SchSide::Right),
                ("16", "ADC0", &["GP26"], PinElecType::Input, SchSide::Right),
            ],
        ),
        "esp32_mod" | "esp32" => build_mcu_module(
            "esp32_mod",
            "ESP32_C3_Module_16Pin_P2.0mm",
            14.0,
            18.0,
            2.0,
            &[
                ("1", "VDD", &["VCC", "3V3", "V3V3"], PinElecType::PowerIn, SchSide::Top),
                ("2", "GND", &["VSS"], PinElecType::Ground, SchSide::Bottom),
                ("3", "EN", &["RST", "RESET"], PinElecType::Input, SchSide::Left),
                ("4", "BOOT", &["IO9"], PinElecType::Input, SchSide::Left),
                ("5", "USB_DP", &["IO19", "DP"], PinElecType::BiDir, SchSide::Left),
                ("6", "USB_DN", &["IO18", "DN"], PinElecType::BiDir, SchSide::Left),
                ("7", "IO0", &["ADC0"], PinElecType::BiDir, SchSide::Left),
                ("8", "IO1", &["ADC1"], PinElecType::BiDir, SchSide::Left),
            ],
            &[
                ("9", "SDA", &["IO4"], PinElecType::BiDir, SchSide::Right),
                ("10", "SCL", &["IO5"], PinElecType::BiDir, SchSide::Right),
                ("11", "LED_IO", &["IO8", "STAT"], PinElecType::Output, SchSide::Right),
                ("12", "TX", &["IO21"], PinElecType::Output, SchSide::Right),
                ("13", "RX", &["IO20"], PinElecType::Input, SchSide::Right),
                ("14", "IO6", &["SCLK"], PinElecType::BiDir, SchSide::Right),
                ("15", "IO7", &["MOSI"], PinElecType::BiDir, SchSide::Right),
                ("16", "IO10", &["CS"], PinElecType::BiDir, SchSide::Right),
            ],
        ),
        "bga_16" | "bga16" | "bga_4x4" => build_bga_16(),
        "qfn_32" | "qfn32" => build_qfn_32(),
        "stm32_lqfp32" | "stm32" => build_mcu_module(
            "stm32_lqfp32",
            "STM32_Module_16Pin_P2.0mm",
            12.0,
            18.0,
            2.0,
            &[
                ("1", "VDD", &["VCC", "3V3"], PinElecType::PowerIn, SchSide::Top),
                ("2", "GND", &["VSS"], PinElecType::Ground, SchSide::Bottom),
                ("3", "NRST", &["RST"], PinElecType::Input, SchSide::Left),
                ("4", "BOOT0", &["BOOT"], PinElecType::Input, SchSide::Left),
                ("5", "OSC_IN", &["XIN"], PinElecType::Input, SchSide::Left),
                ("6", "OSC_OUT", &["XOUT"], PinElecType::Output, SchSide::Left),
                ("7", "SWDIO", &[], PinElecType::BiDir, SchSide::Left),
                ("8", "SWCLK", &[], PinElecType::Input, SchSide::Left),
            ],
            &[
                ("9", "SDA", &["PB7"], PinElecType::BiDir, SchSide::Right),
                ("10", "SCL", &["PB6"], PinElecType::BiDir, SchSide::Right),
                ("11", "LED_IO", &["PA5"], PinElecType::Output, SchSide::Right),
                ("12", "TX", &["PA9"], PinElecType::Output, SchSide::Right),
                ("13", "RX", &["PA10"], PinElecType::Input, SchSide::Right),
                ("14", "PA0", &["ADC0"], PinElecType::BiDir, SchSide::Right),
                ("15", "PA1", &["ADC1"], PinElecType::BiDir, SchSide::Right),
                ("16", "PA2", &["ADC2"], PinElecType::BiDir, SchSide::Right),
            ],
        ),

        // ---- Connectors ----
        "usb_c_power" | "usb_c" | "usbc" => ComponentSpec {
            type_name: "usb_c_power".to_string(),
            kind: PartKind::Connector,
            footprint_name: "USB_C_Receptacle_HRO_TYPE-C-31-M-12".to_string(),
            symbol: SymbolStyle::Connector,
            body_w: 7.4,
            body_h: 9.0,
            courtyard_w: 9.2,
            courtyard_h: 10.6,
            rtheta_ja: 80.0,
            max_power_w: 15.0,
            pins: vec![
                pin("1", "VBUS", &["5V", "PWR"], PinElecType::PowerOut, 3.2, -3.125, 1.4, 0.8, PadShape::RoundRect, None, SchSide::Right),
                pin("2", "CC1", &[], PinElecType::Passive, 3.2, -1.875, 1.4, 0.8, PadShape::RoundRect, None, SchSide::Right),
                pin("3", "DP", &["D+"], PinElecType::BiDir, 3.2, -0.625, 1.4, 0.8, PadShape::RoundRect, None, SchSide::Right),
                pin("4", "DN", &["D-"], PinElecType::BiDir, 3.2, 0.625, 1.4, 0.8, PadShape::RoundRect, None, SchSide::Right),
                pin("5", "CC2", &[], PinElecType::Passive, 3.2, 1.875, 1.4, 0.8, PadShape::RoundRect, None, SchSide::Right),
                pin("6", "GND", &["VSS"], PinElecType::Ground, 3.2, 3.125, 1.4, 0.8, PadShape::RoundRect, None, SchSide::Right),
            ],
        },
        "audio_jack" | "jack_3v5" => ComponentSpec {
            type_name: "audio_jack".to_string(),
            kind: PartKind::Connector,
            footprint_name: "Jack_3.5mm_TRS_Horizontal".to_string(),
            symbol: SymbolStyle::Connector,
            body_w: 8.0,
            body_h: 6.0,
            courtyard_w: 9.4,
            courtyard_h: 7.6,
            rtheta_ja: 100.0,
            max_power_w: 1.0,
            pins: vec![
                pin("1", "TIP", &["SIG", "IN", "OUT", "L"], PinElecType::Passive, 2.5, -2.0, 1.7, 1.7, PadShape::Circle, Some(1.0), SchSide::Right),
                pin("2", "RING", &["R"], PinElecType::NoConnect, 2.5, 0.0, 1.7, 1.7, PadShape::Circle, Some(1.0), SchSide::Right),
                pin("3", "SLEEVE", &["GND"], PinElecType::Ground, 2.5, 2.0, 1.7, 1.7, PadShape::Circle, Some(1.0), SchSide::Right),
            ],
        },
        "header_1x2" | "conn_1x2" => build_header_1xn("header_1x2", 2),
        "header_1x3" | "conn_1x3" => build_header_1xn("header_1x3", 3),
        "header_1x4" | "conn_1x4" => build_header_1xn("header_1x4", 4),
        "header_1x6" | "conn_1x6" => build_header_1xn("header_1x6", 6),
        "header_2x4" | "conn_2x4" => build_header_2xn("header_2x4", 4),
        "tp_1mm" | "tp" | "testpoint" | "testpoint_1mm" => ComponentSpec {
            type_name: "tp_1mm".to_string(),
            kind: PartKind::TestPoint,
            footprint_name: "TestPoint_Pad_D1.0mm".to_string(),
            symbol: SymbolStyle::Connector,
            body_w: 1.0,
            body_h: 1.0,
            courtyard_w: 1.8,
            courtyard_h: 1.8,
            rtheta_ja: 100.0,
            max_power_w: 0.5,
            pins: vec![pin(
                "1",
                "TP",
                &["P", "PAD", "IN", "SIG"],
                PinElecType::Passive,
                0.0,
                0.0,
                1.0,
                1.0,
                PadShape::Circle,
                None,
                SchSide::Left,
            )],
        },
        _ => return None,
    };
    Some(spec)
}

#[allow(clippy::type_complexity)]
fn build_mcu_module(
    type_name: &str,
    footprint_name: &str,
    body_w: f64,
    body_h: f64,
    pitch: f64,
    left_pins: &[(&str, &str, &[&str], PinElecType, SchSide)],
    right_pins: &[(&str, &str, &[&str], PinElecType, SchSide)],
) -> ComponentSpec {
    let mut pins = Vec::new();
    let pad_x = body_w * 0.5;
    let pw = 1.8;
    let ph = (pitch * 0.52).min(1.25);

    let y0_l = -((left_pins.len() as f64 - 1.0) * pitch * 0.5);
    for (i, &(num, name, aliases, et, side)) in left_pins.iter().enumerate() {
        pins.push(pin(
            num,
            name,
            aliases,
            et,
            -pad_x,
            y0_l + (i as f64) * pitch,
            pw,
            ph,
            PadShape::RoundRect,
            None,
            side,
        ));
    }
    let y0_r = -((right_pins.len() as f64 - 1.0) * pitch * 0.5);
    for (i, &(num, name, aliases, et, side)) in right_pins.iter().enumerate() {
        pins.push(pin(
            num,
            name,
            aliases,
            et,
            pad_x,
            y0_r + (i as f64) * pitch,
            pw,
            ph,
            PadShape::RoundRect,
            None,
            side,
        ));
    }

    ComponentSpec {
        type_name: type_name.to_string(),
        kind: PartKind::Mcu,
        footprint_name: footprint_name.to_string(),
        symbol: SymbolStyle::IcBox,
        body_w,
        body_h,
        courtyard_w: body_w + pw + 1.4,
        courtyard_h: body_h + 1.4,
        rtheta_ja: 65.0,
        max_power_w: 0.8,
        pins,
    }
}

fn build_header_1xn(type_name: &str, n: usize) -> ComponentSpec {
    let pitch = 2.54;
    let y0 = -((n as f64 - 1.0) * pitch * 0.5);
    let mut pins = Vec::with_capacity(n);
    for i in 0..n {
        let num = (i + 1).to_string();
        let shape = if i == 0 { PadShape::Rect } else { PadShape::Circle };
        pins.push(PinDef {
            number: num.clone(),
            name: format!("P{}", i + 1),
            aliases: vec![num],
            elec_type: PinElecType::Passive,
            pad_x: 0.0,
            pad_y: y0 + (i as f64) * pitch,
            pad_w: 1.7,
            pad_h: 1.7,
            pad_shape: shape,
            drill: Some(1.0),
            sch_side: SchSide::Left,
        });
    }
    let bh = (n as f64) * pitch;
    ComponentSpec {
        type_name: type_name.to_string(),
        kind: PartKind::Connector,
        footprint_name: format!("PinHeader_1x{n:02}_P2.54mm_Vertical"),
        symbol: SymbolStyle::Connector,
        body_w: 2.54,
        body_h: bh,
        courtyard_w: 3.6,
        courtyard_h: bh + 1.0,
        rtheta_ja: 100.0,
        max_power_w: 2.0,
        pins,
    }
}

fn build_header_2xn(type_name: &str, rows: usize) -> ComponentSpec {
    let pitch = 2.54;
    let y0 = -((rows as f64 - 1.0) * pitch * 0.5);
    let mut pins = Vec::with_capacity(rows * 2);
    for r in 0..rows {
        let p_left = r * 2 + 1;
        let p_right = r * 2 + 2;
        pins.push(PinDef {
            number: p_left.to_string(),
            name: format!("P{p_left}"),
            aliases: vec![p_left.to_string()],
            elec_type: PinElecType::Passive,
            pad_x: -pitch * 0.5,
            pad_y: y0 + (r as f64) * pitch,
            pad_w: 1.7,
            pad_h: 1.7,
            pad_shape: if p_left == 1 { PadShape::Rect } else { PadShape::Circle },
            drill: Some(1.0),
            sch_side: SchSide::Left,
        });
        pins.push(PinDef {
            number: p_right.to_string(),
            name: format!("P{p_right}"),
            aliases: vec![p_right.to_string()],
            elec_type: PinElecType::Passive,
            pad_x: pitch * 0.5,
            pad_y: y0 + (r as f64) * pitch,
            pad_w: 1.7,
            pad_h: 1.7,
            pad_shape: PadShape::Circle,
            drill: Some(1.0),
            sch_side: SchSide::Right,
        });
    }
    let bh = (rows as f64) * pitch;
    ComponentSpec {
        type_name: type_name.to_string(),
        kind: PartKind::Connector,
        footprint_name: format!("PinHeader_2x{rows:02}_P2.54mm_Vertical"),
        symbol: SymbolStyle::Connector,
        body_w: 5.08,
        body_h: bh,
        courtyard_w: 6.2,
        courtyard_h: bh + 1.0,
        rtheta_ja: 100.0,
        max_power_w: 2.0,
        pins,
    }
}

/// 4x4 BGA-16 fine-pitch package (1.27mm ball pitch, 0.55mm balls, supports automatic dog-bone via fanout).
fn build_bga_16() -> ComponentSpec {
    let pitch = 1.27;
    let rows = ['A', 'B', 'C', 'D'];
    let mut pins = Vec::with_capacity(16);
    for (ri, &row_ch) in rows.iter().enumerate() {
        let py = (ri as f64 - 1.5) * pitch;
        for ci in 0..4usize {
            let px = (ci as f64 - 1.5) * pitch;
            let num = ri * 4 + ci + 1;
            let ball_name = format!("{row_ch}{}", ci + 1);
            let sch_side = if ci < 2 { SchSide::Left } else { SchSide::Right };
            let elec_type = if ball_name == "B2" || ball_name == "C3" {
                PinElecType::Ground
            } else if ball_name == "B3" {
                PinElecType::PowerIn
            } else {
                PinElecType::BiDir
            };
            pins.push(PinDef {
                number: ball_name.clone(),
                name: ball_name.clone(),
                aliases: vec![num.to_string(), format!("P{num}")],
                elec_type,
                pad_x: px,
                pad_y: py,
                pad_w: 0.55,
                pad_h: 0.55,
                pad_shape: PadShape::Circle,
                drill: None,
                sch_side,
            });
        }
    }
    ComponentSpec {
        type_name: "bga_16".to_string(),
        kind: PartKind::Mcu,
        footprint_name: "BGA-16_4x4_5.5x5.5mm_P1.27mm".to_string(),
        symbol: SymbolStyle::IcBox,
        body_w: 5.5,
        body_h: 5.5,
        courtyard_w: 6.5,
        courtyard_h: 6.5,
        rtheta_ja: 48.0,
        max_power_w: 1.5,
        pins,
    }
}

/// 32-pin QFN-32 package (8x8mm, 0.80mm pitch, 8 pads per side).
fn build_qfn_32() -> ComponentSpec {
    let pitch = 0.80;
    let offset = 4.00;
    let mut pins = Vec::with_capacity(32);
    for i in 0..8usize {
        let n = i + 1;
        pins.push(PinDef {
            number: n.to_string(),
            name: format!("P{n}"),
            aliases: vec![n.to_string()],
            elec_type: if n == 1 { PinElecType::PowerIn } else { PinElecType::BiDir },
            pad_x: -offset,
            pad_y: (i as f64 - 3.5) * pitch,
            pad_w: 0.85,
            pad_h: 0.42,
            pad_shape: PadShape::RoundRect,
            drill: None,
            sch_side: SchSide::Left,
        });
    }
    for i in 0..8usize {
        let n = 9 + i;
        pins.push(PinDef {
            number: n.to_string(),
            name: format!("P{n}"),
            aliases: vec![n.to_string()],
            elec_type: if n == 16 { PinElecType::Ground } else { PinElecType::BiDir },
            pad_x: (i as f64 - 3.5) * pitch,
            pad_y: offset,
            pad_w: 0.42,
            pad_h: 0.85,
            pad_shape: PadShape::RoundRect,
            drill: None,
            sch_side: SchSide::Bottom,
        });
    }
    for i in 0..8usize {
        let n = 17 + i;
        pins.push(PinDef {
            number: n.to_string(),
            name: format!("P{n}"),
            aliases: vec![n.to_string()],
            elec_type: PinElecType::BiDir,
            pad_x: offset,
            pad_y: (3.5 - i as f64) * pitch,
            pad_w: 0.85,
            pad_h: 0.42,
            pad_shape: PadShape::RoundRect,
            drill: None,
            sch_side: SchSide::Right,
        });
    }
    for i in 0..8usize {
        let n = 25 + i;
        pins.push(PinDef {
            number: n.to_string(),
            name: format!("P{n}"),
            aliases: vec![n.to_string()],
            elec_type: PinElecType::BiDir,
            pad_x: (3.5 - i as f64) * pitch,
            pad_y: -offset,
            pad_w: 0.42,
            pad_h: 0.85,
            pad_shape: PadShape::RoundRect,
            drill: None,
            sch_side: SchSide::Top,
        });
    }
    ComponentSpec {
        type_name: "qfn_32".to_string(),
        kind: PartKind::Mcu,
        footprint_name: "QFN-32_8x8mm_P0.80mm".to_string(),
        symbol: SymbolStyle::IcBox,
        body_w: 8.0,
        body_h: 8.0,
        courtyard_w: 9.4,
        courtyard_h: 9.4,
        rtheta_ja: 42.0,
        max_power_w: 1.8,
        pins,
    }
}

/// Return list of all canonical built-in component type names (for self-check and docs).
pub fn all_canonical_types() -> &'static [&'static str] {
    &[
        "res_0402",
        "res_0603",
        "res_0805",
        "res_1206",
        "cap_0402",
        "cap_0603",
        "cap_0805",
        "cap_1206",
        "cap_elec_5mm",
        "ind_0603",
        "ind_0805",
        "ind_1210",
        "fuse_0805",
        "diode_sod123",
        "schottky_sod123",
        "zener_sod123",
        "led_0603",
        "led_0805",
        "npn_sot23",
        "pnp_sot23",
        "nmos_sot23",
        "pmos_sot23",
        "mosfet_to252",
        "opamp_soic8",
        "timer555_soic8",
        "ldo_sot223",
        "ldo_sot23_5",
        "xtal_3225",
        "tact_sw",
        "sw",
        "i2c_sensor_lga8",
        "rp2040_mod",
        "esp32_mod",
        "stm32_lqfp32",
        "bga_16",
        "qfn_32",
        "usb_c_power",
        "audio_jack",
        "header_1x2",
        "header_1x3",
        "header_1x4",
        "header_1x6",
        "header_2x4",
        "tp_1mm",
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_all_library_footprints_have_safe_pad_clearance() {
        for &ty in all_canonical_types() {
            let spec = lookup_component(ty).unwrap_or_else(|| panic!("missing component {ty}"));
            assert!(!spec.pins.is_empty(), "{ty} has no pins");
            for (i, a) in spec.pins.iter().enumerate() {
                let ra = Rect::from_center(a.pad_x, a.pad_y, a.pad_w, a.pad_h);
                for b in spec.pins.iter().skip(i + 1) {
                    let rb = Rect::from_center(b.pad_x, b.pad_y, b.pad_w, b.pad_h);
                    let d = ra.dist_to_rect(rb);
                    assert!(
                        d >= 0.24,
                        "footprint {} ({}) pads {} and {} clearance {:.3}mm < 0.24mm",
                        spec.footprint_name,
                        ty,
                        a.name,
                        b.name,
                        d
                    );
                }
            }
        }
    }
}
