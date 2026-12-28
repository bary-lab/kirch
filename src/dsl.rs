//! Compact declarative `.kirch` hardware DSL parser and strongly-typed netlist compiler.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use crate::circuit::{
    AnalysisSpec, BoardCutout, BoardSpec, Circuit, ControlledSourceSpec, CouplingSpec,
    CurrentControlledSourceSpec, DesignRules, KeepoutZone, LengthMatchGroup, MaskColor,
    MountingHole, Net, NetClass, PartInstance, PinRef, SimAssertion, SimSpec, SourceKind,
    SourceSpec, TLineNetAuditSpec, TLineSpec, Waveform,
};
use crate::kicad_mod::load_kicad_mod;
use crate::library::lookup_component;
use crate::math::{Rect, StrIdxMap, StrMap, parse_eng_value};

#[inline(never)]
fn err_at(line: usize, col: usize, msg: &str) -> String {
    format!("line {line}:{col}: {msg}")
}

#[derive(Clone, PartialEq)]
enum TokKind {
    Ident(String),
    Str(String),
    LBrace,
    RBrace,
    LParen,
    RParen,
    Colon,
    Comma,
    Semi,
    Eq,
    Lt,
    Gt,
    At,
    Dot,
    DotDot,
    Eof,
}

impl TokKind {
    #[inline(never)]
    fn label(&self) -> &'static str {
        match self {
            Self::Ident(_) => "identifier",
            Self::Str(_) => "string",
            Self::LBrace => "'{'",
            Self::RBrace => "'}'",
            Self::LParen => "'('",
            Self::RParen => "')'",
            Self::Colon => "':'",
            Self::Comma => "','",
            Self::Semi => "';'",
            Self::Eq => "'='",
            Self::Lt => "'<'",
            Self::Gt => "'>'",
            Self::At => "'@'",
            Self::Dot => "'.'",
            Self::DotDot => "'..'",
            Self::Eof => "EOF",
        }
    }
}

#[derive(Clone)]
struct Token {
    kind: TokKind,
    line: usize,
    col: usize,
}

fn tokenize(src: &str) -> Result<Vec<Token>, String> {
    let mut tokens = Vec::new();
    let bytes = src.as_bytes();
    let n = bytes.len();
    let mut i = 0usize;
    let mut line = 1usize;
    let mut col = 1usize;

    while i < n {
        let b = bytes[i];
        // Whitespace
        if b == b' ' || b == b'\t' || b == b'\r' {
            i += 1;
            col += 1;
            continue;
        }
        if b == b'\n' {
            i += 1;
            line += 1;
            col = 1;
            continue;
        }
        // Comments: // or #
        if b == b'#' || (b == b'/' && i + 1 < n && bytes[i + 1] == b'/') {
            while i < n && bytes[i] != b'\n' {
                i += 1;
            }
            continue;
        }
        // Block comment /* ... */
        if b == b'/' && i + 1 < n && bytes[i + 1] == b'*' {
            i += 2;
            col += 2;
            while i + 1 < n && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                if bytes[i] == b'\n' {
                    line += 1;
                    col = 1;
                } else {
                    col += 1;
                }
                i += 1;
            }
            i = (i + 2).min(n);
            continue;
        }

        let start_col = col;
        match b {
            b'{' => {
                tokens.push(Token { kind: TokKind::LBrace, line, col: start_col });
                i += 1;
                col += 1;
            }
            b'}' => {
                tokens.push(Token { kind: TokKind::RBrace, line, col: start_col });
                i += 1;
                col += 1;
            }
            b'(' => {
                tokens.push(Token { kind: TokKind::LParen, line, col: start_col });
                i += 1;
                col += 1;
            }
            b')' => {
                tokens.push(Token { kind: TokKind::RParen, line, col: start_col });
                i += 1;
                col += 1;
            }
            b':' => {
                tokens.push(Token { kind: TokKind::Colon, line, col: start_col });
                i += 1;
                col += 1;
            }
            b',' => {
                tokens.push(Token { kind: TokKind::Comma, line, col: start_col });
                i += 1;
                col += 1;
            }
            b';' => {
                tokens.push(Token { kind: TokKind::Semi, line, col: start_col });
                i += 1;
                col += 1;
            }
            b'=' => {
                tokens.push(Token { kind: TokKind::Eq, line, col: start_col });
                i += 1;
                col += 1;
            }
            b'<' => {
                tokens.push(Token { kind: TokKind::Lt, line, col: start_col });
                i += 1;
                col += 1;
            }
            b'>' => {
                tokens.push(Token { kind: TokKind::Gt, line, col: start_col });
                i += 1;
                col += 1;
            }
            b'@' => {
                tokens.push(Token { kind: TokKind::At, line, col: start_col });
                i += 1;
                col += 1;
            }
            b'.' if i + 1 < n && bytes[i + 1] == b'.' => {
                tokens.push(Token { kind: TokKind::DotDot, line, col: start_col });
                i += 2;
                col += 2;
            }
            b'.' => {
                tokens.push(Token { kind: TokKind::Dot, line, col: start_col });
                i += 1;
                col += 1;
            }
            b'"' => {
                i += 1;
                col += 1;
                let mut s = String::new();
                let mut closed = false;
                while i < n {
                    let Some(ch) = src[i..].chars().next() else {
                        break;
                    };
                    i += ch.len_utf8();
                    col += 1;
                    if ch == '"' {
                        closed = true;
                        break;
                    } else if ch == '\\' && i < n {
                        let Some(esc) = src[i..].chars().next() else {
                            break;
                        };
                        i += esc.len_utf8();
                        col += 1;
                        match esc {
                            'n' => s.push('\n'),
                            't' => s.push('\t'),
                            '"' => s.push('"'),
                            '\\' => s.push('\\'),
                            other => s.push(other),
                        }
                    } else {
                        s.push(ch);
                    }
                }
                if !closed {
                    return Err(err_at(line, start_col, "unterminated string literal"));
                }
                tokens.push(Token { kind: TokKind::Str(s), line, col: start_col });
            }
            _ => {
                // Atom: identifier, number-with-unit (e.g. "4.7uF", "-3.3V", "AMS1117-3.3", "IN+", "IN-")
                let start = i;
                while i < n {
                    let Some(ch) = src[i..].chars().next() else {
                        break;
                    };
                    if ch.is_whitespace()
                        || matches!(ch, '{' | '}' | '(' | ')' | ':' | ',' | ';' | '=' | '<' | '>' | '@' | '"' | '#')
                    {
                        break;
                    }
                    // Break before `..` range operator
                    if ch == '.' && i + 1 < n && bytes[i + 1] == b'.' {
                        break;
                    }
                    // Break before `//` or `/*` comment
                    if ch == '/' && i + 1 < n && (bytes[i + 1] == b'/' || bytes[i + 1] == b'*') {
                        break;
                    }
                    // Allow `.` inside numbers like `3.3V` or part values like `AMS1117-3.3`,
                    // EXCEPT when preceded by an identifier and followed by a pin name (like `R1.1` or `U1.OUT`).
                    if ch == '.' {
                        let prefix = &src[start..i];
                        let is_num_prefix = !prefix.is_empty()
                            && prefix
                                .bytes()
                                .all(|c| c.is_ascii_digit() || c == b'-' || c == b'+');
                        let next_is_digit = i + 1 < n && bytes[i + 1].is_ascii_digit();
                        // Also allow dot inside part numbers like `AMS1117-3.3` where char before '.' is digit and after is digit
                        let prev_is_digit = i > start && bytes[i - 1].is_ascii_digit();
                        let has_dash = prefix.contains('-');
                        if !(is_num_prefix && next_is_digit) && !(has_dash && prev_is_digit && next_is_digit) {
                            break;
                        }
                    }
                    i += ch.len_utf8();
                    col += 1;
                }
                if i == start {
                    let bad = src[i..].chars().next().unwrap_or('?');
                    return Err(format!("line {line}:{start_col}: unexpected character '{bad}'"));
                }
                let word = src[start..i].to_string();
                tokens.push(Token { kind: TokKind::Ident(word), line, col: start_col });
            }
        }
    }

    tokens.push(Token { kind: TokKind::Eof, line, col });
    Ok(tokens)
}

struct Parser {
    tokens: Vec<Token>,
    pos: usize,
    base_dir: Option<PathBuf>,
}

impl Parser {
    fn new(tokens: Vec<Token>, base_dir: Option<PathBuf>) -> Self {
        Self {
            tokens,
            pos: 0,
            base_dir,
        }
    }

    fn peek(&self) -> &Token {
        &self.tokens[self.pos.min(self.tokens.len() - 1)]
    }

    fn peek_offset(&self, off: usize) -> &Token {
        &self.tokens[(self.pos + off).min(self.tokens.len() - 1)]
    }

    #[inline(never)]
    fn bump(&mut self) -> Token {
        let tok = self.peek().clone();
        if self.pos + 1 < self.tokens.len() {
            self.pos += 1;
        }
        tok
    }

    fn skip_semis(&mut self) {
        while matches!(self.peek().kind, TokKind::Semi) {
            self.bump();
        }
    }

    #[inline(never)]
    fn expect_tok(&mut self, expected: &TokKind) -> Result<Token, String> {
        let tok = self.peek().clone();
        if &tok.kind == expected {
            self.bump();
            Ok(tok)
        } else {
            Err(format!(
                "line {}:{}: expected {}, found {}",
                tok.line, tok.col, expected.label(), tok.kind.label()
            ))
        }
    }

    #[inline(never)]
    fn expect_atom(&mut self) -> Result<(String, usize, usize), String> {
        let tok = self.bump();
        match tok.kind {
            TokKind::Ident(s) | TokKind::Str(s) => Ok((s, tok.line, tok.col)),
            other => Err(format!(
                "line {}:{}: expected identifier or string, found {}",
                tok.line, tok.col, other.label()
            )),
        }
    }

    #[inline(never)]
    fn expect_eng(&mut self) -> Result<f64, String> {
        let (raw, line, col) = self.expect_atom()?;
        let v = parse_eng_value(&raw).map_err(|e| format!("line {line}:{col}: {e}"))?;
        if !v.is_finite() {
            return Err(format!("line {line}:{col}: non-finite numeric value '{raw}'"));
        }
        Ok(v)
    }

    fn parse_circuit(&mut self) -> Result<Circuit, String> {
        let mut board = BoardSpec::default();
        let mut parts: Vec<PartInstance> = Vec::new();
        let mut part_index = StrIdxMap::new();
        let mut raw_nets: Vec<RawNet> = Vec::new();
        let mut subckts: Vec<(String, SubcktDef)> = Vec::new();
        let mut top_uses: Vec<SubcktUse> = Vec::new();
        let mut sim = SimSpec::default();

        self.skip_semis();
        while !matches!(self.peek().kind, TokKind::Eof) {
            let (kw, line, col) = self.expect_atom()?;
            match kw.to_ascii_lowercase().as_str() {
                "board" => self.parse_board(&mut board)?,
                "subckt" | "module" => self.parse_subckt(&mut subckts)?,
                "use" => {
                    let u = self.parse_use_stmt(line, col)?;
                    top_uses.push(u);
                }
                "couple" => {
                    sim.couplings.push(self.parse_couple_stmt(line, col)?);
                }
                "tline" => {
                    sim.tlines.push(self.parse_tline_stmt(line, col)?);
                }
                "parts" => self.parse_parts(&mut parts, &mut part_index, &mut top_uses, &mut sim.couplings, None)?,
                "nets" => self.parse_nets(&mut raw_nets)?,
                "sim" => self.parse_sim(&mut sim)?,
                other => {
                    return Err(format!(
                        "line {line}:{col}: unknown top-level section '{other}' (expected board, subckt, parts, nets, sim)"
                    ));
                }
            }
            self.skip_semis();
        }

        // Expand hierarchical `use` subcircuit instances deterministically into flat parts & nets
        for u in &top_uses {
            expand_subckt_use(
                &subckts,
                u,
                "",
                None,
                None,
                &mut parts,
                &mut part_index,
                &mut raw_nets,
                0,
            )?;
        }

        if parts.is_empty() {
            return Err("circuit defines no parts".to_string());
        }

        // Resolve strongly-typed nets and validate all part.pin references
        let mut nets: Vec<Net> = Vec::new();
        let mut net_map = StrIdxMap::new();
        let mut pin_owner: Vec<(PinRef, String)> = Vec::new();

        for rn in raw_nets {
            let is_ground = is_ground_net_name(&rn.name);
            let net_idx = if let Some(&existing) = net_map.get(&rn.name) {
                if rn.is_pour {
                    nets[existing].is_pour = true;
                }
                if rn.class != NetClass::Signal {
                    nets[existing].class = rn.class.clone();
                }
                if rn.target_impedance_ohm.is_some() {
                    nets[existing].target_impedance_ohm = rn.target_impedance_ohm;
                }
                existing
            } else {
                let idx = nets.len();
                net_map.insert(rn.name.clone(), idx);
                nets.push(Net {
                    name: rn.name.clone(),
                    pins: Vec::new(),
                    class: rn.class.clone(),
                    is_pour: rn.is_pour || is_ground,
                    is_ground,
                    target_impedance_ohm: rn.target_impedance_ohm,
                });
                idx
            };

            for (part_des, pin_name, line, col) in rn.pin_refs {
                let Some(&p_idx) = part_index.get(&part_des.to_ascii_uppercase()) else {
                    return Err(format!(
                        "line {line}:{col}: net '{}' references unknown part '{part_des}'",
                        rn.name
                    ));
                };
                let part = &parts[p_idx];
                let Some((pin_idx, _)) = part.spec.find_pin(&pin_name) else {
                    let valid: Vec<String> = part
                        .spec
                        .pins
                        .iter()
                        .map(|p| format!("{}({})", p.name, p.number))
                        .collect();
                    return Err(format!(
                        "line {line}:{col}: part '{}' ({}) has no pin '{}'; valid pins: {}",
                        part.designator,
                        part.spec.type_name,
                        pin_name,
                        valid.join(", ")
                    ));
                };
                let pref = PinRef { part_idx: p_idx, pin_idx };
                if let Some((_, prev_net)) = pin_owner.iter().find(|(pr, _)| *pr == pref) {
                    if !prev_net.eq_ignore_ascii_case(&rn.name) {
                        return Err(format!(
                            "line {line}:{col}: pin '{}.{}' is connected to both net '{}' and net '{}'",
                            part.designator, pin_name, prev_net, rn.name
                        ));
                    }
                    continue;
                }
                pin_owner.push((pref, rn.name.clone()));
                nets[net_idx].pins.push(pref);
            }
        }

        // Ensure GND net exists if referenced by sim sources
        for src in &sim.sources {
            for net_name in [&src.pos_net, &src.neg_net] {
                if !nets.iter().any(|n| n.name.eq_ignore_ascii_case(net_name)) {
                    if is_ground_net_name(net_name) {
                        nets.push(Net {
                            name: net_name.clone(),
                            pins: Vec::new(),
                            class: NetClass::Signal,
                            is_pour: true,
                            is_ground: true,
                            target_impedance_ohm: None,
                        });
                    } else {
                        return Err(format!(
                            "simulation source '{}' references undefined net '{}'",
                            src.name, net_name
                        ));
                    }
                }
            }
        }

        Ok(Circuit {
            board,
            parts,
            nets,
            sim,
        })
    }

    fn parse_board(&mut self, board: &mut BoardSpec) -> Result<(), String> {
        if let TokKind::Str(name) = self.peek().kind.clone() {
            self.bump();
            board.name = name;
        } else if let TokKind::Ident(name) = self.peek().kind.clone()
            && !matches!(self.peek_offset(1).kind, TokKind::Colon)
        {
            self.bump();
            board.name = name;
        }
        self.expect_tok(&TokKind::LBrace)?;
        self.skip_semis();
        while !matches!(self.peek().kind, TokKind::RBrace | TokKind::Eof) {
            let (key, line, col) = self.expect_atom()?;
            match key.to_ascii_lowercase().as_str() {
                "name" => {
                    self.expect_tok(&TokKind::Colon)?;
                    let (v, _, _) = self.expect_atom()?;
                    board.name = v;
                }
                "size" => {
                    self.expect_tok(&TokKind::Colon)?;
                    let w = self.expect_eng()?;
                    let (sep, sline, scol) = self.expect_atom()?;
                    if !sep.eq_ignore_ascii_case("x") {
                        return Err(err_at(sline, scol, "expected 'x' in board size"));
                    }
                    let h = self.expect_eng()?;
                    if w <= 5.0 || h <= 5.0 {
                        return Err(format!("line {line}:{col}: board size {w}x{h}mm is too small"));
                    }
                    board.width_mm = w;
                    board.height_mm = h;
                }
                "layers" => {
                    self.expect_tok(&TokKind::Colon)?;
                    let v = self.expect_eng()? as u8;
                    if v != 2 && v != 4 {
                        return Err(format!("line {line}:{col}: supported layer counts are 2 or 4 (got {v})"));
                    }
                    board.layers = v;
                }
                "mask" => {
                    self.expect_tok(&TokKind::Colon)?;
                    let (v, vline, vcol) = self.expect_atom()?;
                    board.mask = match v.to_ascii_lowercase().as_str() {
                        "green" => MaskColor::Green,
                        "black" => MaskColor::Black,
                        "blue" => MaskColor::Blue,
                        "red" => MaskColor::Red,
                        "white" => MaskColor::White,
                        other => return Err(format!("line {vline}:{vcol}: unknown mask color '{other}'")),
                    };
                }
                "rules" => {
                    self.parse_rules(&mut board.rules)?;
                }
                "thickness" | "thickness_mm" => {
                    self.expect_tok(&TokKind::Colon)?;
                    let v = self.expect_eng()?;
                    if !(0.2..=6.0).contains(&v) {
                        return Err(format!("line {line}:{col}: board thickness {v}mm out of range (0.2..6.0mm)"));
                    }
                    board.thickness_mm = v;
                }
                "substrate_er" | "er" | "dk" => {
                    self.expect_tok(&TokKind::Colon)?;
                    let v = self.expect_eng()?;
                    if !(1.0..=30.0).contains(&v) {
                        return Err(format!("line {line}:{col}: substrate_er {v} out of range (1.0..30.0)"));
                    }
                    board.substrate_er = v;
                }
                "tan_delta" | "df" | "loss_tangent" => {
                    self.expect_tok(&TokKind::Colon)?;
                    let v = self.expect_eng()?;
                    if !(0.0..=0.5).contains(&v) {
                        return Err(format!("line {line}:{col}: tan_delta {v} out of range (0.0..0.5)"));
                    }
                    board.tan_delta = v;
                }
                "copper_oz" | "copper" => {
                    self.expect_tok(&TokKind::Colon)?;
                    let v = self.expect_eng()?;
                    if !(0.25..=6.0).contains(&v) {
                        return Err(format!("line {line}:{col}: copper_oz {v} out of range (0.25..6.0 oz)"));
                    }
                    board.copper_oz = v;
                }
                "prepreg" | "prepreg_mm" => {
                    self.expect_tok(&TokKind::Colon)?;
                    let v = self.expect_eng()?;
                    if !(0.05..=2.0).contains(&v) {
                        return Err(format!("line {line}:{col}: prepreg {v}mm out of range (0.05..2.0mm)"));
                    }
                    board.prepreg_mm = Some(v);
                }
                "stitch_gnd" | "gnd_stitch" => {
                    self.expect_tok(&TokKind::Colon)?;
                    let v = self.expect_eng()?;
                    if !(1.0..=50.0).contains(&v) {
                        return Err(format!("line {line}:{col}: stitch_gnd {v}mm out of range (1.0..50.0mm)"));
                    }
                    board.stitch_gnd_mm = Some(v);
                }
                "thermal_vias" | "thermal_via" => {
                    if matches!(self.peek().kind, TokKind::Colon | TokKind::Eq) {
                        self.bump();
                    }
                    let (v, _, _) = self.expect_atom()?;
                    board.thermal_vias = matches!(v.to_ascii_lowercase().as_str(), "true" | "on" | "yes" | "1");
                }
                "corner_radius" | "corner_r" | "radius" => {
                    if matches!(self.peek().kind, TokKind::Colon | TokKind::Eq) {
                        self.bump();
                    }
                    let v = self.expect_eng()?;
                    if !(0.0..=25.0).contains(&v) {
                        return Err(format!("line {line}:{col}: corner_radius {v}mm out of range (0..25mm)"));
                    }
                    board.corner_radius_mm = v;
                }
                "mounting_hole" | "mount_hole" => {
                    if matches!(self.peek().kind, TokKind::Colon) {
                        self.bump();
                    }
                    self.expect_tok(&TokKind::LParen)?;
                    let x_mm = self.expect_eng()?;
                    self.expect_tok(&TokKind::Comma)?;
                    let y_mm = self.expect_eng()?;
                    self.expect_tok(&TokKind::RParen)?;
                    let mut drill_mm = 3.2_f64;
                    let mut pad_mm: Option<f64> = None;
                    let mut net_name: Option<String> = None;
                    while matches!(self.peek_offset(1).kind, TokKind::Eq) {
                        let (k, _, _) = self.expect_atom()?;
                        self.expect_tok(&TokKind::Eq)?;
                        match k.to_ascii_lowercase().as_str() {
                            "drill" | "d" => drill_mm = self.expect_eng()?,
                            "pad" | "outer" => pad_mm = Some(self.expect_eng()?),
                            "net" => {
                                let (n, _, _) = self.expect_atom()?;
                                net_name = Some(n);
                            }
                            _ => {
                                let _ = self.expect_atom()?;
                            }
                        }
                        if matches!(self.peek().kind, TokKind::Comma) {
                            self.bump();
                        }
                    }
                    if !(0.5..=15.0).contains(&drill_mm) {
                        return Err(format!("line {line}:{col}: mounting_hole drill {drill_mm}mm out of range"));
                    }
                    if let Some(p) = pad_mm
                        && p < drill_mm + 0.4
                    {
                        return Err(format!("line {line}:{col}: mounting_hole pad {p}mm < drill+0.4mm"));
                    }
                    board.mounting_holes.push(MountingHole {
                        x_mm,
                        y_mm,
                        drill_mm,
                        pad_mm,
                        net_name,
                    });
                }
                "keepout" => {
                    // Optional colon or label, then `rect(x0, y0, x1, y1)`
                    if matches!(self.peek().kind, TokKind::Colon) {
                        self.bump();
                    }
                    let mut ko_name = format!("KO{}", board.keepouts.len() + 1);
                    if let TokKind::Str(s) = self.peek().kind.clone() {
                        self.bump();
                        ko_name = s;
                    }
                    let (shape_kw, sline, scol) = self.expect_atom()?;
                    if !shape_kw.eq_ignore_ascii_case("rect") {
                        return Err(format!("line {sline}:{scol}: expected 'rect(x0, y0, x1, y1)' in keepout, found '{shape_kw}'"));
                    }
                    self.expect_tok(&TokKind::LParen)?;
                    let x0 = self.expect_eng()?;
                    self.expect_tok(&TokKind::Comma)?;
                    let y0 = self.expect_eng()?;
                    self.expect_tok(&TokKind::Comma)?;
                    let x1 = self.expect_eng()?;
                    self.expect_tok(&TokKind::Comma)?;
                    let y1 = self.expect_eng()?;
                    self.expect_tok(&TokKind::RParen)?;
                    if (x1 - x0).abs() < 0.1 || (y1 - y0).abs() < 0.1 {
                        return Err(err_at(line, col, "keepout rect has degenerate zero area"));
                    }
                    board.keepouts.push(KeepoutZone {
                        name: ko_name,
                        rect: Rect::new(x0, y0, x1, y1),
                    });
                }
                "cutout" | "slot" => {
                    // `cutout ["NAME"] (x, y, w, h)` OR `cutout ["NAME"] rect(x0, y0, x1, y1)`
                    if matches!(self.peek().kind, TokKind::Colon) {
                        self.bump();
                    }
                    let mut c_name = format!("SLOT{}", board.cutouts.len() + 1);
                    if let TokKind::Str(s) = self.peek().kind.clone() {
                        self.bump();
                        c_name = s;
                    }
                    let is_rect_pts = self.eat_kw("rect");
                    self.expect_tok(&TokKind::LParen)?;
                    let a = self.expect_eng()?;
                    self.expect_tok(&TokKind::Comma)?;
                    let b = self.expect_eng()?;
                    self.expect_tok(&TokKind::Comma)?;
                    let c = self.expect_eng()?;
                    self.expect_tok(&TokKind::Comma)?;
                    let d = self.expect_eng()?;
                    self.expect_tok(&TokKind::RParen)?;
                    let rect = if is_rect_pts {
                        Rect::new(a, b, c, d)
                    } else {
                        if c < 0.3 || d < 0.3 {
                            return Err(format!("line {line}:{col}: cutout dimensions ({c}x{d}mm) must be >= 0.3mm"));
                        }
                        Rect::new(a, b, a + c, b + d)
                    };
                    if rect.width() < 0.3 || rect.height() < 0.3 {
                        return Err(err_at(line, col, "cutout has degenerate area"));
                    }
                    board.cutouts.push(BoardCutout { name: c_name, rect });
                }
                "length_match" | "bus_match" => {
                    if matches!(self.peek().kind, TokKind::Colon) {
                        self.bump();
                    }
                    let (grp_name, _, _) = self.expect_atom()?;
                    let nets = self.parse_name_list_parens()?;
                    if nets.len() < 2 {
                        return Err(format!(
                            "line {line}:{col}: length_match '{grp_name}' requires at least 2 nets"
                        ));
                    }
                    let mut tol_mm = 1.5_f64;
                    while let Some((k, v)) = self.try_kv_eng()? {
                        if matches!(k.as_str(), "tol" | "tolerance" | "max_skew" | "skew") {
                            tol_mm = v.max(0.05);
                        }
                        if matches!(self.peek().kind, TokKind::Comma) {
                            self.bump();
                        }
                    }
                    board.length_match_groups.push(LengthMatchGroup {
                        name: grp_name,
                        nets,
                        tol_mm,
                    });
                }
                other => {
                    return Err(format!("line {line}:{col}: unknown board property '{other}'"));
                }
            }
            self.skip_semis();
        }
        self.expect_tok(&TokKind::RBrace)?;
        Ok(())
    }

    fn parse_rules(&mut self, rules: &mut DesignRules) -> Result<(), String> {
        self.expect_tok(&TokKind::LBrace)?;
        self.skip_semis();
        while !matches!(self.peek().kind, TokKind::RBrace | TokKind::Eof) {
            let (key, line, col) = self.expect_atom()?;
            self.expect_tok(&TokKind::Colon)?;
            let val = self.expect_eng()?;
            match key.to_ascii_lowercase().as_str() {
                "trace" | "trace_width" => rules.trace_mm = val,
                "power_trace" | "power_width" => rules.power_trace_mm = val,
                "diff_width" => rules.diff_width_mm = val,
                "diff_gap" => rules.diff_gap_mm = val,
                "clearance" => rules.clearance_mm = val,
                "via_drill" => rules.via_drill_mm = val,
                "via_size" | "via_diameter" => rules.via_size_mm = val,
                "edge_clearance" => rules.edge_clearance_mm = val,
                other => return Err(format!("line {line}:{col}: unknown design rule '{other}'")),
            }
            self.skip_semis();
        }
        self.expect_tok(&TokKind::RBrace)?;
        Ok(())
    }

    fn parse_subckt(&mut self, subckts: &mut Vec<(String, SubcktDef)>) -> Result<(), String> {
        let (name, line, col) = self.expect_atom()?;
        let mut ports = Vec::new();
        let mut default_params = StrMap::new();
        if matches!(self.peek().kind, TokKind::LParen) {
            self.bump();
            while !matches!(self.peek().kind, TokKind::RParen | TokKind::Eof) {
                if matches!(self.peek_offset(1).kind, TokKind::Eq) {
                    let (pk, _, _) = self.expect_atom()?;
                    self.expect_tok(&TokKind::Eq)?;
                    let (pv, _, _) = self.expect_atom()?;
                    default_params.insert(pk.to_ascii_lowercase(), pv);
                } else {
                    let (port_name, _, _) = self.expect_atom()?;
                    ports.push(port_name);
                }
                if matches!(self.peek().kind, TokKind::Comma | TokKind::Semi) {
                    self.bump();
                } else {
                    break;
                }
            }
            self.expect_tok(&TokKind::RParen)?;
        }
        self.expect_tok(&TokKind::LBrace)?;
        self.skip_semis();

        let mut parts = Vec::new();
        let mut part_param_exprs = Vec::new();
        let mut part_index = StrIdxMap::new();
        let mut nets = Vec::new();
        let mut uses = Vec::new();

        while !matches!(self.peek().kind, TokKind::RBrace | TokKind::Eof) {
            let (kw, sline, scol) = self.expect_atom()?;
            match kw.to_ascii_lowercase().as_str() {
                "parts" => {
                    let mut dummy_couplings = Vec::new();
                    self.parse_parts(
                        &mut parts,
                        &mut part_index,
                        &mut uses,
                        &mut dummy_couplings,
                        Some(&mut part_param_exprs),
                    )?;
                }
                "nets" => self.parse_nets(&mut nets)?,
                "use" => uses.push(self.parse_use_stmt(sline, scol)?),
                other => {
                    return Err(format!(
                        "line {sline}:{scol}: unknown section '{other}' inside subckt '{name}'"
                    ));
                }
            }
            self.skip_semis();
        }
        self.expect_tok(&TokKind::RBrace)?;

        let key = name.to_ascii_lowercase();
        if subckts.iter().any(|(k, _)| k == &key) {
            return Err(format!("line {line}:{col}: duplicate subckt '{name}'"));
        }
        subckts.push((
            key,
            SubcktDef {
                ports,
                default_params,
                parts,
                part_param_exprs,
                nets,
                uses,
            },
        ));
        Ok(())
    }

    fn parse_use_stmt(&mut self, line: usize, col: usize) -> Result<SubcktUse, String> {
        // use S1: rc_stage(IN=VIN, OUT=N1, GND=GND) [@ (x, y)]
        let (inst_name, _, _) = self.expect_atom()?;
        self.expect_tok(&TokKind::Colon)?;
        let (subckt_name, _, _) = self.expect_atom()?;
        let port_map = if matches!(self.peek().kind, TokKind::LParen) {
            self.parse_kv_parens()?
        } else {
            StrMap::new()
        };
        let mut offset = None;
        if matches!(self.peek().kind, TokKind::At) {
            self.bump();
            self.expect_tok(&TokKind::LParen)?;
            let ox = self.expect_eng()?;
            self.expect_tok(&TokKind::Comma)?;
            let oy = self.expect_eng()?;
            self.expect_tok(&TokKind::RParen)?;
            offset = Some((ox, oy));
        }
        Ok(SubcktUse {
            inst_name,
            subckt_name,
            port_map,
            offset,
            line,
            col,
        })
    }

    fn parse_couple_stmt(&mut self, line: usize, col: usize) -> Result<CouplingSpec, String> {
        // couple K1 L1 L2 k=0.98  OR  couple K1 L1 L2 0.98
        let (name, _, _) = self.expect_atom()?;
        let (l1, _, _) = self.expect_atom()?;
        let (l2, _, _) = self.expect_atom()?;
        let k = if matches!(self.peek_offset(1).kind, TokKind::Eq) {
            let (kw, kline, kcol) = self.expect_atom()?;
            if !kw.eq_ignore_ascii_case("k") {
                return Err(err_at(kline, kcol, "expected 'k=<value>' in couple directive"));
            }
            self.expect_tok(&TokKind::Eq)?;
            self.expect_eng()?
        } else {
            self.expect_eng()?
        };
        if k.abs() >= 1.0 || k == 0.0 {
            return Err(format!(
                "line {line}:{col}: mutual coupling k={k} must satisfy 0 < |k| < 1"
            ));
        }
        Ok(CouplingSpec { name, l1, l2, k })
    }

    fn parse_parts(
        &mut self,
        parts: &mut Vec<PartInstance>,
        part_index: &mut StrIdxMap,
        uses: &mut Vec<SubcktUse>,
        couplings: &mut Vec<CouplingSpec>,
        mut part_param_exprs: Option<&mut Vec<StrMap>>,
    ) -> Result<(), String> {
        self.expect_tok(&TokKind::LBrace)?;
        self.skip_semis();
        while !matches!(self.peek().kind, TokKind::RBrace | TokKind::Eof) {
            let (designator, line, col) = self.expect_atom()?;
            if designator.eq_ignore_ascii_case("use") {
                uses.push(self.parse_use_stmt(line, col)?);
                self.skip_semis();
                continue;
            }
            if designator.eq_ignore_ascii_case("couple") {
                couplings.push(self.parse_couple_stmt(line, col)?);
                self.skip_semis();
                continue;
            }
            self.expect_tok(&TokKind::Colon)?;
            let (part_type, tline, tcol) = self.expect_atom()?;
            let spec = if part_type.eq_ignore_ascii_case("footprint")
                && matches!(self.peek().kind, TokKind::LParen)
            {
                self.bump();
                let (fp_raw, fline, fcol) = self.expect_atom()?;
                self.expect_tok(&TokKind::RParen)?;
                let mut fp_path = PathBuf::from(&fp_raw);
                if fp_path.is_relative()
                    && let Some(ref base) = self.base_dir
                {
                    let joined = base.join(&fp_path);
                    if joined.exists() {
                        fp_path = joined;
                    }
                }
                load_kicad_mod(&fp_path)
                    .map_err(|e| format!("line {fline}:{fcol}: {e}"))?
            } else {
                let Some(found) = lookup_component(&part_type) else {
                    return Err(format!(
                        "line {tline}:{tcol}: unknown component type '{part_type}'"
                    ));
                };
                found
            };

            let key_upper = designator.to_ascii_uppercase();
            if part_index.contains_key(&key_upper) {
                return Err(format!("line {line}:{col}: duplicate part designator '{designator}'"));
            }

            let mut value_str = spec.type_name.clone();
            let mut numeric_value: Option<f64> = None;
            let mut params = BTreeMap::new();
            let mut p_exprs = StrMap::new();
            let mut fixed_placement: Option<(f64, f64, f64)> = None;
            let mut on_bottom = false;

            if matches!(self.peek().kind, TokKind::Eq) {
                self.bump();
                let (val_tok, vline, vcol) = self.expect_atom()?;
                if val_tok.starts_with('$') && part_param_exprs.is_none() {
                    return Err(format!(
                        "line {vline}:{vcol}: parameter reference '{val_tok}' is only valid inside a subckt"
                    ));
                }
                if let Ok(v) = parse_eng_value(&val_tok) {
                    numeric_value = Some(v);
                }
                value_str = val_tok;
            }

            // Optional `(k=v, ...)` and `@ (x, y, rot)` in any order
            loop {
                if matches!(self.peek().kind, TokKind::LParen) {
                    self.bump();
                    while !matches!(self.peek().kind, TokKind::RParen | TokKind::Eof) {
                        let (pk, _, _) = self.expect_atom()?;
                        self.expect_tok(&TokKind::Eq)?;
                        let (raw_v, pline, pcol) = self.expect_atom()?;
                        if raw_v.starts_with('$') {
                            if part_param_exprs.is_none() {
                                return Err(format!(
                                    "line {pline}:{pcol}: parameter reference '{raw_v}' is only valid inside a subckt"
                                ));
                            }
                            p_exprs.insert(pk.to_ascii_lowercase(), raw_v);
                        } else {
                            let pv = parse_eng_value(&raw_v)
                                .map_err(|e| format!("line {pline}:{pcol}: {e}"))?;
                            if !pv.is_finite() {
                                return Err(format!(
                                    "line {pline}:{pcol}: non-finite numeric value '{raw_v}'"
                                ));
                            }
                            params.insert(pk.to_ascii_lowercase(), pv);
                        }
                        if matches!(self.peek().kind, TokKind::Comma) {
                            self.bump();
                        } else {
                            break;
                        }
                    }
                    self.expect_tok(&TokKind::RParen)?;
                } else if matches!(self.peek().kind, TokKind::At) {
                    self.bump();
                    if let TokKind::Ident(side) = self.peek().kind.clone() {
                        self.bump();
                        if matches!(side.to_ascii_lowercase().as_str(), "bottom" | "bot" | "back" | "b") {
                            on_bottom = true;
                        }
                    } else {
                        self.expect_tok(&TokKind::LParen)?;
                        let x = self.expect_eng()?;
                        self.expect_tok(&TokKind::Comma)?;
                        let y = self.expect_eng()?;
                        let rot = if matches!(self.peek().kind, TokKind::Comma) {
                            self.bump();
                            self.expect_eng()?
                        } else {
                            0.0
                        };
                        if matches!(self.peek().kind, TokKind::Comma) {
                            self.bump();
                            let (side, _, _) = self.expect_atom()?;
                            if matches!(side.to_ascii_lowercase().as_str(), "bottom" | "bot" | "back" | "b") {
                                on_bottom = true;
                            }
                        }
                        self.expect_tok(&TokKind::RParen)?;
                        fixed_placement = Some((x, y, rot));
                    }
                } else {
                    break;
                }
            }

            let idx = parts.len();
            part_index.insert(key_upper, idx);
            parts.push(PartInstance {
                designator,
                spec,
                value_str,
                numeric_value,
                params,
                fixed_placement,
                on_bottom,
            });
            if let Some(ref mut expr_list) = part_param_exprs {
                expr_list.push(p_exprs);
            }
            self.skip_semis();
        }
        self.expect_tok(&TokKind::RBrace)?;
        Ok(())
    }

    fn parse_nets(&mut self, raw_nets: &mut Vec<RawNet>) -> Result<(), String> {
        self.expect_tok(&TokKind::LBrace)?;
        self.skip_semis();
        while !matches!(self.peek().kind, TokKind::RBrace | TokKind::Eof) {
            let (name, _, _) = self.expect_atom()?;
            self.expect_tok(&TokKind::LBrace)?;
            let mut pin_refs = Vec::new();
            while !matches!(self.peek().kind, TokKind::RBrace | TokKind::Eof) {
                let (part_des, line, col) = self.expect_atom()?;
                self.expect_tok(&TokKind::Dot)?;
                let (pin_name, _, _) = self.expect_atom()?;
                pin_refs.push((part_des, pin_name, line, col));
                if matches!(self.peek().kind, TokKind::Comma | TokKind::Semi) {
                    self.bump();
                }
            }
            self.expect_tok(&TokKind::RBrace)?;

            let mut class = NetClass::Signal;
            let mut is_pour = false;
            let mut target_impedance_ohm: Option<f64> = None;

            while matches!(self.peek().kind, TokKind::At) {
                self.bump();
                let (attr, line, col) = self.expect_atom()?;
                match attr.to_ascii_lowercase().as_str() {
                    "pour" | "plane" | "gnd" => {
                        is_pour = true;
                    }
                    "power" | "pwr" => {
                        let mut width = 0.55;
                        if matches!(self.peek().kind, TokKind::LParen) {
                            let kv = self.parse_kv_parens()?;
                            if let Some(w) = kv.get("width").and_then(|s| parse_eng_value(s).ok()) {
                                width = w;
                            }
                        }
                        class = NetClass::Power { width_mm: width };
                    }
                    "diff" | "diffpair" | "diff_pair" => {
                        let mut pair = name.clone();
                        let mut width = 0.25;
                        let mut gap = 0.20;
                        if matches!(self.peek().kind, TokKind::LParen) {
                            let kv = self.parse_kv_parens()?;
                            if let Some(p) = kv.get("pair") {
                                pair = p.clone();
                            }
                            if let Some(w) = kv.get("width").and_then(|s| parse_eng_value(s).ok()) {
                                width = w;
                            }
                            if let Some(g) = kv.get("gap").and_then(|s| parse_eng_value(s).ok()) {
                                gap = g;
                            }
                            if let Some(z) = kv
                                .get("impedance")
                                .or_else(|| kv.get("zdiff"))
                                .or_else(|| kv.get("z0"))
                                .and_then(|s| parse_eng_value(s).ok())
                            {
                                target_impedance_ohm = Some(z);
                            }
                        }
                        class = NetClass::DiffPair {
                            pair,
                            width_mm: width,
                            gap_mm: gap,
                        };
                    }
                    "impedance" | "z0" => {
                        if matches!(self.peek().kind, TokKind::LParen) {
                            self.bump();
                            if matches!(self.peek_offset(1).kind, TokKind::Eq) {
                                while !matches!(self.peek().kind, TokKind::RParen | TokKind::Eof) {
                                    let (k, _, _) = self.expect_atom()?;
                                    self.expect_tok(&TokKind::Eq)?;
                                    let v = self.expect_eng()?;
                                    if matches!(k.to_ascii_lowercase().as_str(), "z0" | "impedance" | "target" | "zdiff") {
                                        target_impedance_ohm = Some(v);
                                    }
                                    if matches!(self.peek().kind, TokKind::Comma) {
                                        self.bump();
                                    } else {
                                        break;
                                    }
                                }
                            } else {
                                let v = self.expect_eng()?;
                                target_impedance_ohm = Some(v);
                            }
                            self.expect_tok(&TokKind::RParen)?;
                        }
                    }
                    other => {
                        return Err(format!("line {line}:{col}: unknown net attribute '@{other}'"));
                    }
                }
            }

            raw_nets.push(RawNet {
                name,
                pin_refs,
                class,
                is_pour,
                target_impedance_ohm,
            });
            self.skip_semis();
        }
        self.expect_tok(&TokKind::RBrace)?;
        Ok(())
    }

    #[inline(never)]
    fn eat_kw(&mut self, kws: &str) -> bool {
        if let TokKind::Ident(ref s) = self.peek().kind
            && kws.split('|').any(|k| s.eq_ignore_ascii_case(k))
        {
            self.bump();
            return true;
        }
        false
    }

    #[inline(never)]
    fn try_kv_eng(&mut self) -> Result<Option<(String, f64)>, String> {
        if matches!(self.peek_offset(1).kind, TokKind::Eq)
            && let TokKind::Ident(k) = self.peek().kind.clone()
        {
            self.bump();
            self.expect_tok(&TokKind::Eq)?;
            let v = self.expect_eng()?;
            return Ok(Some((k.to_ascii_lowercase(), v)));
        }
        Ok(None)
    }

    #[inline(never)]
    fn try_range_eng(&mut self) -> Result<Option<(f64, f64)>, String> {
        if matches!(self.peek().kind, TokKind::Ident(_))
            && matches!(self.peek_offset(1).kind, TokKind::DotDot)
        {
            let a = self.expect_eng()?;
            self.expect_tok(&TokKind::DotDot)?;
            let b = self.expect_eng()?;
            return Ok(Some((a, b)));
        }
        Ok(None)
    }

    #[inline(never)]
    fn parse_first_name_parens(&mut self) -> Result<Option<String>, String> {
        Ok(self.parse_name_list_parens()?.into_iter().next())
    }

    #[inline(never)]
    fn parse_tline_stmt(&mut self, line: usize, col: usize) -> Result<TLineSpec, String> {
        let (name, _, _) = self.expect_atom()?;
        let nodes = self.parse_name_list_parens()?;
        let (p1p, p1n, p2p, p2n) = match nodes.len() {
            2 => (nodes[0].clone(), "GND".to_string(), nodes[1].clone(), "GND".to_string()),
            4 => (nodes[0].clone(), nodes[1].clone(), nodes[2].clone(), nodes[3].clone()),
            other => {
                return Err(format!(
                    "line {line}:{col}: tline '{name}' expects 2 or 4 nodes, got {other}"
                ));
            }
        };
        let mut z0_ohm = 50.0_f64;
        let mut td_s = 1e-9_f64;
        let mut loss_db = 0.0_f64;
        while let Some((k, v)) = self.try_kv_eng()? {
            match k.as_str() {
                "z0" | "z" => z0_ohm = v.max(1.0),
                "td" | "delay" => td_s = v.max(1e-12),
                "loss_db" | "loss" | "atten" => loss_db = v.max(0.0),
                _ => {}
            }
            if matches!(self.peek().kind, TokKind::Comma) {
                self.bump();
            }
        }
        Ok(TLineSpec {
            name,
            port1_pos: p1p,
            port1_neg: p1n,
            port2_pos: p2p,
            port2_neg: p2n,
            z0_ohm,
            td_s,
            loss_db,
        })
    }

    #[inline(never)]
    fn parse_kv_parens(&mut self) -> Result<StrMap, String> {
        let mut map = StrMap::new();
        self.expect_tok(&TokKind::LParen)?;
        while !matches!(self.peek().kind, TokKind::RParen | TokKind::Eof) {
            let (k, _, _) = self.expect_atom()?;
            self.expect_tok(&TokKind::Eq)?;
            let (v, _, _) = self.expect_atom()?;
            map.insert(k.to_ascii_lowercase(), v);
            if matches!(self.peek().kind, TokKind::Comma | TokKind::Semi) {
                self.bump();
            } else {
                break;
            }
        }
        self.expect_tok(&TokKind::RParen)?;
        Ok(map)
    }

    fn parse_sim(&mut self, sim: &mut SimSpec) -> Result<(), String> {
        self.expect_tok(&TokKind::LBrace)?;
        self.skip_semis();
        while !matches!(self.peek().kind, TokKind::RBrace | TokKind::Eof) {
            let (kw, line, col) = self.expect_atom()?;
            match kw.to_ascii_lowercase().as_str() {
                "supply" | "vsource" => {
                    // supply NET = waveform(...)  OR  vsource NAME(POS, NEG) = waveform(...)
                    let (first, _, _) = self.expect_atom()?;
                    let (name, pos_net, neg_net) = if matches!(self.peek().kind, TokKind::LParen) {
                        self.bump();
                        let (p, _, _) = self.expect_atom()?;
                        self.expect_tok(&TokKind::Comma)?;
                        let (n, _, _) = self.expect_atom()?;
                        self.expect_tok(&TokKind::RParen)?;
                        (first, p, n)
                    } else {
                        (format!("V_{first}"), first, "GND".to_string())
                    };
                    self.expect_tok(&TokKind::Eq)?;
                    let waveform = self.parse_waveform()?;
                    sim.sources.push(SourceSpec {
                        name,
                        kind: SourceKind::Voltage,
                        pos_net,
                        neg_net,
                        waveform,
                    });
                }
                "isource" => {
                    let (name, _, _) = self.expect_atom()?;
                    self.expect_tok(&TokKind::LParen)?;
                    let (p, _, _) = self.expect_atom()?;
                    self.expect_tok(&TokKind::Comma)?;
                    let (n, _, _) = self.expect_atom()?;
                    self.expect_tok(&TokKind::RParen)?;
                    self.expect_tok(&TokKind::Eq)?;
                    let waveform = self.parse_waveform()?;
                    sim.sources.push(SourceSpec {
                        name,
                        kind: SourceKind::Current,
                        pos_net: p,
                        neg_net: n,
                        waveform,
                    });
                }
                "couple" => {
                    sim.couplings.push(self.parse_couple_stmt(line, col)?);
                }
                "tline" => {
                    sim.tlines.push(self.parse_tline_stmt(line, col)?);
                }
                "vcvs" | "vccs" => {
                    let is_vcvs = kw.eq_ignore_ascii_case("vcvs");
                    let (name, _, _) = self.expect_atom()?;
                    let nodes = self.parse_name_list_parens()?;
                    let (op, on, cp, cn) = match nodes.len() {
                        2 => (nodes[0].clone(), "GND".to_string(), nodes[1].clone(), "GND".to_string()),
                        4 => (nodes[0].clone(), nodes[1].clone(), nodes[2].clone(), nodes[3].clone()),
                        other => {
                            return Err(format!(
                                "line {line}:{col}: {kw} '{name}' expects 2 or 4 nodes, got {other}"
                            ));
                        }
                    };
                    let mut gain = if is_vcvs { 1.0_f64 } else { 1e-3_f64 };
                    if let Some((_, v)) = self.try_kv_eng()? {
                        gain = v;
                    } else if matches!(self.peek().kind, TokKind::Ident(_)) {
                        // Allow bare numeric value e.g. `vcvs E1 (OUT, GND, INP, INN) 100`
                        if let Ok(v) = self.expect_eng() {
                            gain = v;
                        }
                    }
                    sim.controlled_sources.push(ControlledSourceSpec {
                        name,
                        is_vcvs,
                        out_pos: op,
                        out_neg: on,
                        ctrl_pos: cp,
                        ctrl_neg: cn,
                        gain,
                    });
                }
                "cccs" | "ccvs" => {
                    // cccs F1 (OUT, GND) ctrl=V1 gain=50  |  ccvs H1 (OUT, GND) ctrl=V1 rm=100
                    let is_ccvs = kw.eq_ignore_ascii_case("ccvs");
                    let (name, _, _) = self.expect_atom()?;
                    let nodes = self.parse_name_list_parens()?;
                    let (op, on) = match nodes.len() {
                        1 => (nodes[0].clone(), "GND".to_string()),
                        2 => (nodes[0].clone(), nodes[1].clone()),
                        other => {
                            return Err(format!(
                                "line {line}:{col}: {kw} '{name}' expects 1 or 2 output nodes, got {other}"
                            ));
                        }
                    };
                    let mut ctrl_source = String::new();
                    let mut gain = 1.0_f64;
                    while matches!(self.peek_offset(1).kind, TokKind::Eq) {
                        let (k, _, _) = self.expect_atom()?;
                        self.expect_tok(&TokKind::Eq)?;
                        match k.to_ascii_lowercase().as_str() {
                            "ctrl" | "vctrl" | "src" | "sense" => {
                                ctrl_source = self.expect_atom()?.0;
                            }
                            _ => {
                                gain = self.expect_eng()?;
                            }
                        }
                        if matches!(self.peek().kind, TokKind::Comma) {
                            self.bump();
                        }
                    }
                    if ctrl_source.is_empty() {
                        return Err(format!("line {line}:{col}: {kw} '{name}' requires ctrl=<VSource>"));
                    }
                    sim.current_controlled_sources.push(CurrentControlledSourceSpec {
                        name,
                        is_ccvs,
                        out_pos: op,
                        out_neg: on,
                        ctrl_source,
                        gain,
                    });
                }
                "tline_net" | "post_route_si" => {
                    let net_name = if matches!(self.peek().kind, TokKind::LParen) {
                        self.parse_first_name_parens()?
                            .ok_or_else(|| err_at(line, col, "tline_net requires a net name"))?
                    } else {
                        self.expect_atom()?.0
                    };
                    let mut max_overshoot_pct = 15.0_f64;
                    let mut r_source_ohm = 15.0_f64;
                    let mut r_load_ohm = 1e6_f64;
                    let mut rise_s = 0.25e-9_f64;
                    while let Some((k, v)) = self.try_kv_eng()? {
                        match k.as_str() {
                            "max_overshoot" | "overshoot" | "max_os" => {
                                max_overshoot_pct = if v <= 1.0 && v > 0.0 { v * 100.0 } else { v }.max(0.5);
                            }
                            "rs" | "r_source" | "r_drv" => r_source_ohm = v.max(0.1),
                            "rl" | "r_load" => r_load_ohm = v.max(1.0),
                            "rise" | "tr" | "t_rise" => rise_s = v.max(1e-12),
                            _ => {}
                        }
                        if matches!(self.peek().kind, TokKind::Comma) {
                            self.bump();
                        }
                    }
                    sim.tline_nets.push(TLineNetAuditSpec {
                        net_name,
                        max_overshoot_pct,
                        r_source_ohm,
                        r_load_ohm,
                        rise_s,
                    });
                }
                "op" => {
                    sim.analyses.push(AnalysisSpec::Op);
                }
                "dc" => {
                    let (src_name, _, _) = self.expect_atom()?;
                    let start = self.expect_eng()?;
                    self.expect_tok(&TokKind::DotDot)?;
                    let stop = self.expect_eng()?;
                    let mut step = (stop - start).abs() / 50.0;
                    let mut probes = Vec::new();
                    loop {
                        if self.eat_kw("step") {
                            step = self.expect_eng()?;
                        } else if self.eat_kw("probe") {
                            probes = self.parse_name_list_parens()?;
                        } else {
                            break;
                        }
                    }
                    sim.analyses.push(AnalysisSpec::DcSweep {
                        source_name: src_name,
                        start,
                        stop,
                        step: step.max(1e-6),
                        probes,
                    });
                }
                "ac" => {
                    let f_start = self.expect_eng()?;
                    self.expect_tok(&TokKind::DotDot)?;
                    let f_stop = self.expect_eng()?;
                    let mut points = 120usize;
                    let mut input_source = String::new();
                    let mut output_net = String::new();
                    let mut max_peak_db: Option<f64> = None;
                    loop {
                        if let Some((k, v)) = self.try_kv_eng()? {
                            if matches!(k.as_str(), "max_peak" | "max_peaking" | "peak_limit") {
                                max_peak_db = Some(v.max(0.0));
                            }
                        } else if self.eat_kw("pts|points") {
                            points = self.expect_eng()? as usize;
                        } else if self.eat_kw("input|in") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                input_source = s;
                            }
                        } else if self.eat_kw("output|out|probe") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                output_net = s;
                            }
                        } else {
                            break;
                        }
                    }
                    if input_source.is_empty()
                        && let Some(first_src) = sim.sources.first()
                    {
                        input_source = first_src.name.clone();
                    }
                    sim.analyses.push(AnalysisSpec::Ac {
                        f_start,
                        f_stop,
                        points: points.clamp(10, 2000),
                        input_source,
                        output_net,
                        max_peak_db,
                    });
                }
                "tran" => {
                    let t_start = self.expect_eng()?;
                    self.expect_tok(&TokKind::DotDot)?;
                    let t_stop = self.expect_eng()?;
                    let mut t_step = (t_stop - t_start) / 200.0;
                    let mut uic = false;
                    let mut probes = Vec::new();
                    loop {
                        if self.eat_kw("step") {
                            t_step = self.expect_eng()?;
                        } else if self.eat_kw("uic") {
                            uic = true;
                        } else if self.eat_kw("probe") {
                            probes = self.parse_name_list_parens()?;
                        } else {
                            break;
                        }
                    }
                    sim.analyses.push(AnalysisSpec::Transient {
                        t_start,
                        t_stop,
                        t_step: t_step.max(1e-12),
                        uic,
                        probes,
                    });
                }
                "temp" => {
                    let t_start_c = self.expect_eng()?;
                    self.expect_tok(&TokKind::DotDot)?;
                    let t_stop_c = self.expect_eng()?;
                    let mut step_c = ((t_stop_c - t_start_c).abs() / 5.0).max(5.0);
                    let mut probes = Vec::new();
                    loop {
                        if self.eat_kw("step") {
                            step_c = self.expect_eng()?.abs().max(0.5);
                        } else if self.eat_kw("probe") {
                            probes = self.parse_name_list_parens()?;
                        } else {
                            break;
                        }
                    }
                    sim.analyses.push(AnalysisSpec::TempSweep {
                        t_start_c: t_start_c.clamp(-100.0, 250.0),
                        t_stop_c: t_stop_c.clamp(-100.0, 250.0),
                        step_c,
                        probes,
                    });
                }
                "mc" | "montecarlo" => {
                    let mut runs = 30usize;
                    let mut tol_override: Option<f64> = None;
                    let mut seed = 42u64;
                    let mut probes = Vec::new();
                    loop {
                        if let Some((k, v)) = self.try_kv_eng()? {
                            match k.as_str() {
                                "runs" | "n" => runs = (v.round() as usize).clamp(2, 500),
                                "tol" | "tolerance" => tol_override = Some(v.clamp(0.0001, 0.5)),
                                "seed" => seed = v.abs().round() as u64,
                                _ => {}
                            }
                        } else if self.eat_kw("probe") {
                            probes = self.parse_name_list_parens()?;
                        } else {
                            break;
                        }
                    }
                    sim.analyses.push(AnalysisSpec::MonteCarlo {
                        runs,
                        tol_override,
                        seed,
                        probes,
                    });
                }
                "corner" | "worst_case" | "wc" => {
                    // corner [temp=-40C..85C] [tol=5%] [probe(VOUT, ...)]
                    let mut t_min_c = -40.0_f64;
                    let mut t_max_c = 85.0_f64;
                    let mut tol_override: Option<f64> = None;
                    let mut probes = Vec::new();
                    loop {
                        if matches!(self.peek_offset(1).kind, TokKind::Eq)
                            && let TokKind::Ident(k) = self.peek().kind.clone()
                        {
                            self.bump();
                            self.expect_tok(&TokKind::Eq)?;
                            match k.to_ascii_lowercase().as_str() {
                                "temp" | "t" => {
                                    let a = self.expect_eng()?;
                                    let b = if matches!(self.peek().kind, TokKind::DotDot) {
                                        self.bump();
                                        self.expect_eng()?
                                    } else {
                                        a
                                    };
                                    t_min_c = a.min(b).clamp(-100.0, 250.0);
                                    t_max_c = a.max(b).clamp(-100.0, 250.0);
                                }
                                "tol" | "tolerance" => {
                                    tol_override = Some(self.expect_eng()?.clamp(0.0001, 0.5));
                                }
                                _ => {
                                    let _ = self.expect_eng()?;
                                }
                            }
                            continue;
                        }
                        if let TokKind::Ident(next_kw) = self.peek().kind.clone()
                            && matches!(next_kw.to_ascii_lowercase().as_str(), "probe" | "output" | "out")
                        {
                            self.bump();
                            probes = self.parse_name_list_parens()?;
                            continue;
                        }
                        if let Some((a, b)) = self.try_range_eng()? {
                            t_min_c = a.min(b).clamp(-100.0, 250.0);
                            t_max_c = a.max(b).clamp(-100.0, 250.0);
                            continue;
                        }
                        break;
                    }
                    sim.analyses.push(AnalysisSpec::WorstCaseCorner {
                        t_min_c,
                        t_max_c,
                        tol_override,
                        probes,
                    });
                }
                "stability" | "stab" => {
                    // stability [output(VOUT)] [min_pm=45] [min_gm=6] [max_peak=6]
                    let mut min_pm_deg = 45.0_f64;
                    let mut min_gm_db = 6.0_f64;
                    let mut max_peaking_db = 6.0_f64;
                    let mut output_net: Option<String> = None;
                    loop {
                        if let Some((k, v)) = self.try_kv_eng()? {
                            match k.as_str() {
                                "pm" | "min_pm" | "phase_margin" => min_pm_deg = v.clamp(0.0, 180.0),
                                "gm" | "min_gm" | "gain_margin" => min_gm_db = v.clamp(0.0, 60.0),
                                "peak" | "max_peak" | "peaking" => max_peaking_db = v.clamp(0.0, 40.0),
                                _ => {}
                            }
                        } else if self.eat_kw("output|out|probe") {
                            output_net = self.parse_first_name_parens()?;
                        } else {
                            break;
                        }
                    }
                    sim.analyses.push(AnalysisSpec::Stability {
                        min_pm_deg,
                        min_gm_db,
                        max_peaking_db,
                        output_net,
                    });
                }
                "pdn" => {
                    // pdn rail(V3V3) [z_target=0.25] [v_ripple=50mV i_step=0.2A] [f_start=1e3 f_stop=1e8] [points=60]
                    let mut rail_net = String::new();
                    let mut z_target_ohm: Option<f64> = None;
                    let mut v_ripple: Option<f64> = None;
                    let mut i_step: Option<f64> = None;
                    let mut f_start = 1e3_f64;
                    let mut f_stop = 1e8_f64;
                    let mut points = 80usize;
                    loop {
                        if let Some((k, v)) = self.try_kv_eng()? {
                            match k.as_str() {
                                "z_target" | "ztarget" | "target" => z_target_ohm = Some(v.max(1e-4)),
                                "v_ripple" | "vripple" | "dv" => v_ripple = Some(v.abs()),
                                "i_step" | "istep" | "di" => i_step = Some(v.abs()),
                                "f_start" | "fstart" => f_start = v.max(1.0),
                                "f_stop" | "fstop" => f_stop = v.max(10.0),
                                "points" | "pts" => points = (v.round() as usize).clamp(16, 2000),
                                _ => {}
                            }
                        } else if let Some((a, b)) = self.try_range_eng()? {
                            f_start = a.max(1.0);
                            f_stop = b.max(10.0);
                        } else if self.eat_kw("rail|net|probe|output") {
                            if let Some(r) = self.parse_first_name_parens()? {
                                rail_net = r;
                            }
                        } else if self.eat_kw("pts|points") {
                            points = (self.expect_eng()?.round() as usize).clamp(16, 2000);
                        } else {
                            break;
                        }
                    }
                    if rail_net.is_empty() {
                        return Err(err_at(line, col, "pdn analysis requires rail(NET)"));
                    }
                    let z_target = z_target_ohm.unwrap_or_else(|| match (v_ripple, i_step) {
                        (Some(dv), Some(di)) if di > 1e-9 => (dv / di).max(1e-4),
                        _ => 0.25,
                    });
                    sim.analyses.push(AnalysisSpec::Pdn {
                        rail_net,
                        z_target_ohm: z_target,
                        f_start,
                        f_stop: f_stop.max(f_start * 10.0),
                        points,
                    });
                }
                "noise" => {
                    let f_start = self.expect_eng()?;
                    self.expect_tok(&TokKind::DotDot)?;
                    let f_stop = self.expect_eng()?;
                    let mut points = 120usize;
                    let mut output_net = String::new();
                    let mut ref_signal_vrms = 1.0_f64;
                    loop {
                        if self.eat_kw("pts|points") {
                            points = self.expect_eng()? as usize;
                        } else if self.eat_kw("output|out|probe") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                output_net = s;
                            }
                        } else if self.eat_kw("ref|vref") {
                            self.expect_tok(&TokKind::LParen)?;
                            ref_signal_vrms = self.expect_eng()?.abs().max(1e-6);
                            self.expect_tok(&TokKind::RParen)?;
                        } else {
                            break;
                        }
                    }
                    if output_net.is_empty() {
                        return Err(err_at(line, col, "noise analysis requires output(NET)"));
                    }
                    sim.analyses.push(AnalysisSpec::Noise {
                        f_start,
                        f_stop,
                        points: points.clamp(16, 2000),
                        output_net,
                        ref_signal_vrms,
                    });
                }
                "fft" => {
                    let mut points = 1024usize;
                    let mut probes = Vec::new();
                    loop {
                        if self.eat_kw("pts|points") {
                            points = self.expect_eng()? as usize;
                        } else if self.eat_kw("probe|output|out") {
                            probes = self.parse_name_list_parens()?;
                        } else {
                            break;
                        }
                    }
                    sim.analyses.push(AnalysisSpec::Fft {
                        probes,
                        points: points.clamp(256, 4096),
                    });
                }
                "sweep" | "param_sweep" => {
                    // sweep R1 1k..10k pts 5 [log|lin] [probe(VOUT)]
                    let (mut target, _, _) = self.expect_atom()?;
                    if matches!(self.peek().kind, TokKind::Dot) {
                        self.bump();
                        let (sub, _, _) = self.expect_atom()?;
                        target = format!("{target}.{sub}");
                    }
                    let start = self.expect_eng()?;
                    self.expect_tok(&TokKind::DotDot)?;
                    let stop = self.expect_eng()?;
                    let mut points = 5usize;
                    let mut log_scale = false;
                    let mut probes = Vec::new();
                    loop {
                        if self.eat_kw("pts|points|steps") {
                            points = self.expect_eng()?.round() as usize;
                        } else if self.eat_kw("log|dec") {
                            log_scale = true;
                        } else if self.eat_kw("lin|linear") {
                            log_scale = false;
                        } else if self.eat_kw("probe|output|out") {
                            probes = self.parse_name_list_parens()?;
                        } else {
                            break;
                        }
                    }
                    if log_scale && (start <= 0.0 || stop <= 0.0) {
                        return Err(format!(
                            "line {line}:{col}: log param_sweep requires positive start/stop values"
                        ));
                    }
                    sim.analyses.push(AnalysisSpec::ParamSweep {
                        target,
                        start,
                        stop,
                        points: points.clamp(2, 100),
                        log_scale,
                        probes,
                    });
                }
                "sparam" | "sp" => {
                    // sparam 1kHz..100MHz pts 100 z0=50ohm port1(VIN) port2(VOUT)
                    let f_start = self.expect_eng()?;
                    self.expect_tok(&TokKind::DotDot)?;
                    let f_stop = self.expect_eng()?;
                    let mut points = 100usize;
                    let mut z0_ohm = 50.0_f64;
                    let mut port1_net = String::new();
                    let mut port2_net = String::new();
                    loop {
                        if let Some((k, v)) = self.try_kv_eng()? {
                            if matches!(k.as_str(), "z0" | "r0" | "zref") {
                                z0_ohm = v.max(1.0);
                            }
                        } else if self.eat_kw("pts|points") {
                            points = self.expect_eng()?.round() as usize;
                        } else if self.eat_kw("port1|p1|in|input") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                port1_net = s;
                            }
                        } else if self.eat_kw("port2|p2|out|output") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                port2_net = s;
                            }
                        } else {
                            break;
                        }
                    }
                    if port1_net.is_empty() || port2_net.is_empty() {
                        return Err(format!(
                            "line {line}:{col}: sparam analysis requires port1(NET1) and port2(NET2)"
                        ));
                    }
                    sim.analyses.push(AnalysisSpec::SParam {
                        f_start,
                        f_stop,
                        points: points.clamp(5, 2000),
                        z0_ohm,
                        port1_net,
                        port2_net,
                    });
                }
                "zin" | "zout" => {
                    let is_input = kw.eq_ignore_ascii_case("zin");
                    let mut node_net = String::new();
                    let mut f_start = 100.0_f64;
                    let mut f_stop = 10_000_000.0_f64;
                    let mut points = 40usize;
                    loop {
                        if let Some((k, v)) = self.try_kv_eng()? {
                            match k.as_str() {
                                "f_start" | "start" => f_start = v,
                                "f_stop" | "stop" => f_stop = v,
                                "points" | "pts" => points = v.round() as usize,
                                _ => {}
                            }
                        } else if self.eat_kw("node|net|port|output|input") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                node_net = s;
                            }
                        } else if self.eat_kw("pts|points") {
                            points = self.expect_eng()?.round() as usize;
                        } else {
                            break;
                        }
                    }
                    if node_net.is_empty() {
                        return Err(format!("line {line}:{col}: {kw} requires node(NET)"));
                    }
                    sim.analyses.push(AnalysisSpec::Impedance {
                        is_input,
                        node_net,
                        f_start,
                        f_stop,
                        points: points.clamp(4, 2000),
                    });
                }
                "psrr" => {
                    let mut supply_net = String::new();
                    let mut output_net = String::new();
                    let mut min_db = 40.0_f64;
                    let mut f_start = 100.0_f64;
                    let mut f_stop = 1_000_000.0_f64;
                    let mut points = 40usize;
                    loop {
                        if let Some((k, v)) = self.try_kv_eng()? {
                            match k.as_str() {
                                "min_db" | "min" | "spec" => min_db = v,
                                "f_start" | "start" => f_start = v,
                                "f_stop" | "stop" => f_stop = v,
                                "points" | "pts" => points = v.round() as usize,
                                _ => {}
                            }
                        } else if self.eat_kw("supply|rail|in|input") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                supply_net = s;
                            }
                        } else if self.eat_kw("output|out") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                output_net = s;
                            }
                        } else if self.eat_kw("pts|points") {
                            points = self.expect_eng()?.round() as usize;
                        } else {
                            break;
                        }
                    }
                    if supply_net.is_empty() || output_net.is_empty() {
                        return Err(err_at(line, col, "psrr requires supply(VCC) and output(VOUT)"));
                    }
                    sim.analyses.push(AnalysisSpec::Psrr {
                        supply_net,
                        output_net,
                        min_db,
                        f_start,
                        f_stop,
                        points: points.clamp(4, 2000),
                    });
                }
                "sens" | "sensitivity" => {
                    let mut output_net = String::new();
                    if self.eat_kw("output|out|probe|node|net")
                        || matches!(self.peek().kind, TokKind::LParen)
                    {
                        if let Some(s) = self.parse_first_name_parens()? {
                            output_net = s;
                        }
                    } else if let TokKind::Ident(s) = self.peek().kind.clone() {
                        self.bump();
                        output_net = s;
                    }
                    if output_net.is_empty() {
                        return Err(err_at(line, col, "sens requires output(NET)"));
                    }
                    sim.analyses.push(AnalysisSpec::Sensitivity { output_net });
                }
                "tf" | "transfer_function" => {
                    // tf output(VOUT) input(V_VIN)  OR  tf VOUT V_VIN
                    let mut output_net = String::new();
                    let mut input_source = String::new();
                    loop {
                        if self.eat_kw("output|out|probe|node") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                output_net = s;
                            }
                        } else if self.eat_kw("input|in|source|src") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                input_source = s;
                            }
                        } else if output_net.is_empty()
                            && let TokKind::Ident(s) = self.peek().kind.clone()
                        {
                            self.bump();
                            output_net = s;
                        } else if input_source.is_empty()
                            && let TokKind::Ident(s) = self.peek().kind.clone()
                        {
                            self.bump();
                            input_source = s;
                        } else {
                            break;
                        }
                    }
                    if output_net.is_empty() || input_source.is_empty() {
                        return Err(err_at(line, col, "tf requires output(NET) and input(SOURCE)"));
                    }
                    sim.analyses.push(AnalysisSpec::TransferFunction {
                        output_net,
                        input_source,
                    });
                }
                "efficiency" | "eff" => {
                    // efficiency input(V_IN) load(R_LOAD) [min_eff=80] [window_pct=25]
                    let mut input_source = String::new();
                    let mut load_part = String::new();
                    let mut min_eff_pct = 80.0_f64;
                    let mut window_pct = 25.0_f64;
                    loop {
                        if let Some((k, v)) = self.try_kv_eng()? {
                            match k.as_str() {
                                "min_eff" | "min" | "target" => min_eff_pct = v.clamp(1.0, 99.9),
                                "window_pct" | "window" => window_pct = v.clamp(5.0, 100.0),
                                _ => {}
                            }
                        } else if self.eat_kw("input|in|source|src") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                input_source = s;
                            }
                        } else if self.eat_kw("load|rload|out") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                load_part = s;
                            }
                        } else {
                            break;
                        }
                    }
                    if input_source.is_empty() || load_part.is_empty() {
                        return Err(err_at(line, col, "efficiency requires input(SRC) and load(PART)"));
                    }
                    sim.analyses.push(AnalysisSpec::Efficiency {
                        input_source,
                        load_part,
                        min_eff_pct,
                        window_pct,
                    });
                }
                "eye" => {
                    // eye input(V_IN) output(VOUT) bitrate=100M [bits=24] [rise=0.5ns] [min_eye=50]
                    let mut input_source = String::new();
                    let mut output_net = String::new();
                    let mut bitrate_bps = 100e6_f64;
                    let mut bits = 24usize;
                    let mut rise_s: Option<f64> = None;
                    let mut min_eye_pct = 50.0_f64;
                    loop {
                        if let Some((k, v)) = self.try_kv_eng()? {
                            match k.as_str() {
                                "bitrate" | "rate" | "bps" => bitrate_bps = v.max(1e3),
                                "bits" | "n" => bits = (v.round() as usize).clamp(8, 64),
                                "rise" | "tr" => rise_s = Some(v.max(1e-12)),
                                "min_eye" | "min" => min_eye_pct = v.clamp(1.0, 99.0),
                                _ => {}
                            }
                        } else if self.eat_kw("input|in|source|src") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                input_source = s;
                            }
                        } else if self.eat_kw("output|out|probe|node") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                output_net = s;
                            }
                        } else {
                            break;
                        }
                    }
                    if input_source.is_empty() || output_net.is_empty() {
                        return Err(err_at(line, col, "eye requires input(SRC) and output(NET)"));
                    }
                    let ui_s = 1.0 / bitrate_bps;
                    let rise = rise_s.unwrap_or(0.05 * ui_s).min(0.45 * ui_s);
                    sim.analyses.push(AnalysisSpec::Eye {
                        input_source,
                        output_net,
                        bitrate_bps,
                        bits,
                        rise_s: rise,
                        min_eye_pct,
                    });
                }
                "inrush" => {
                    // inrush [source(V_IN)] [max_i=2.0] [max_i2t=0.05]
                    let mut source_name = String::new();
                    let mut max_i_a = 2.0_f64;
                    let mut max_i2t: Option<f64> = None;
                    if matches!(self.peek().kind, TokKind::LParen)
                        && let Some(s) = self.parse_first_name_parens()?
                    {
                        source_name = s;
                    }
                    loop {
                        if let Some((k, v)) = self.try_kv_eng()? {
                            match k.as_str() {
                                "max_i" | "imax" | "limit" => max_i_a = v.max(1e-6),
                                "max_i2t" | "i2t" => max_i2t = Some(v.max(1e-12)),
                                _ => {}
                            }
                        } else if self.eat_kw("source|src|input|in|supply") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                source_name = s;
                            }
                        } else {
                            break;
                        }
                    }
                    if source_name.is_empty() {
                        return Err(err_at(line, col, "inrush requires source(V_SRC)"));
                    }
                    sim.analyses.push(AnalysisSpec::Inrush {
                        source_name,
                        max_i_a,
                        max_i2t,
                    });
                }
                "power_quality" | "pq" => {
                    // power_quality [source(V_IN)] [freq=50] [min_pf=0.85] [max_thd=20]
                    let mut source_name = String::new();
                    let mut freq_hz = 50.0_f64;
                    let mut min_pf = 0.85_f64;
                    let mut max_thd_pct = 20.0_f64;
                    if matches!(self.peek().kind, TokKind::LParen)
                        && let Some(s) = self.parse_first_name_parens()?
                    {
                        source_name = s;
                    }
                    loop {
                        if let Some((k, v)) = self.try_kv_eng()? {
                            match k.as_str() {
                                "freq" | "f" => freq_hz = v.max(0.1),
                                "min_pf" | "pf" => min_pf = v.clamp(0.0, 1.0),
                                "max_thd" | "thd" => max_thd_pct = v.clamp(0.1, 500.0),
                                _ => {}
                            }
                        } else if self.eat_kw("source|src|input|in|supply") {
                            if let Some(s) = self.parse_first_name_parens()? {
                                source_name = s;
                            }
                        } else {
                            break;
                        }
                    }
                    if source_name.is_empty() {
                        return Err(err_at(line, col, "power_quality requires source(V_SRC)"));
                    }
                    sim.analyses.push(AnalysisSpec::PowerQuality {
                        source_name,
                        freq_hz,
                        min_pf,
                        max_thd_pct,
                    });
                }
                "electro_thermal" | "electrothermal" | "etherm" => {
                    let mut max_iter = 6usize;
                    let mut tol_c = 0.2_f64;
                    let mut runaway_c = 135.0_f64;
                    while let Some((k, v)) = self.try_kv_eng()? {
                        match k.as_str() {
                            "max_iter" | "iters" | "iter" => max_iter = (v.round() as usize).clamp(2, 32),
                            "tol" | "tol_c" => tol_c = v.clamp(0.01, 10.0),
                            "runaway" | "runaway_c" | "max_temp" => runaway_c = v.clamp(50.0, 300.0),
                            _ => {}
                        }
                    }
                    sim.analyses.push(AnalysisSpec::ElectroThermal {
                        max_iter,
                        tol_c,
                        runaway_c,
                    });
                }
                "assert" => {
                    let (mode, mline, mcol) = self.expect_atom()?;
                    match mode.to_ascii_lowercase().as_str() {
                        "op" => {
                            let (fn_name, _, _) = self.expect_atom()?;
                            if !fn_name.eq_ignore_ascii_case("v") {
                                return Err(err_at(mline, mcol, "expected V(net) in assert op"));
                            }
                            let nets = self.parse_name_list_parens()?;
                            let net = nets
                                .first()
                                .ok_or_else(|| err_at(mline, mcol, "missing net name"))?
                                .clone();
                            let (in_kw, _, _) = self.expect_atom()?;
                            if !in_kw.eq_ignore_ascii_case("in") {
                                return Err(err_at(mline, mcol, "expected 'in' range in assert"));
                            }
                            let min_v = self.expect_eng()?;
                            self.expect_tok(&TokKind::DotDot)?;
                            let max_v = self.expect_eng()?;
                            sim.assertions
                                .push(SimAssertion::OpVoltageRange { net, min_v, max_v });
                        }
                        "ac" => {
                            let (fn_name, _, _) = self.expect_atom()?;
                            if !fn_name.eq_ignore_ascii_case("fc") {
                                return Err(err_at(mline, mcol, "expected fc(net) in assert ac"));
                            }
                            let nets = self.parse_name_list_parens()?;
                            let net = nets
                                .first()
                                .ok_or_else(|| err_at(mline, mcol, "missing net name"))?
                                .clone();
                            let (in_kw, _, _) = self.expect_atom()?;
                            if !in_kw.eq_ignore_ascii_case("in") {
                                return Err(err_at(mline, mcol, "expected 'in' range in assert"));
                            }
                            let min_hz = self.expect_eng()?;
                            self.expect_tok(&TokKind::DotDot)?;
                            let max_hz = self.expect_eng()?;
                            sim.assertions
                                .push(SimAssertion::AcCutoffRange { net, min_hz, max_hz });
                        }
                        "noise" => {
                            let (fn_name, _, _) = self.expect_atom()?;
                            if !fn_name.eq_ignore_ascii_case("rms") {
                                return Err(err_at(mline, mcol, "expected rms(net) in assert noise"));
                            }
                            let nets = self.parse_name_list_parens()?;
                            let net = nets
                                .first()
                                .ok_or_else(|| err_at(mline, mcol, "missing net name"))?
                                .clone();
                            let (in_kw, _, _) = self.expect_atom()?;
                            if !in_kw.eq_ignore_ascii_case("in") {
                                return Err(err_at(mline, mcol, "expected 'in' range in assert"));
                            }
                            let min_v = self.expect_eng()?;
                            self.expect_tok(&TokKind::DotDot)?;
                            let max_v = self.expect_eng()?;
                            sim.assertions
                                .push(SimAssertion::NoiseRmsRange { net, min_v, max_v });
                        }
                        "fft" => {
                            let (fn_name, _, _) = self.expect_atom()?;
                            if !fn_name.eq_ignore_ascii_case("thd") {
                                return Err(err_at(mline, mcol, "expected thd(net) in assert fft"));
                            }
                            let nets = self.parse_name_list_parens()?;
                            let net = nets
                                .first()
                                .ok_or_else(|| err_at(mline, mcol, "missing net name"))?
                                .clone();
                            if matches!(self.peek().kind, TokKind::Lt) {
                                self.bump();
                                let raw_max = self.expect_eng()?;
                                // parse_eng_value("1%") returns 0.01 -> convert ratio to percent
                                let max_thd_pct = raw_max * 100.0;
                                sim.assertions.push(SimAssertion::FftThdMax { net, max_thd_pct });
                            } else {
                                let (in_kw, _, _) = self.expect_atom()?;
                                if !in_kw.eq_ignore_ascii_case("in") {
                                    return Err(err_at(mline, mcol, "expected '<' or 'in' in assert fft"));
                                }
                                let min_thd_pct = self.expect_eng()? * 100.0;
                                self.expect_tok(&TokKind::DotDot)?;
                                let max_thd_pct = self.expect_eng()? * 100.0;
                                sim.assertions.push(SimAssertion::FftThdRange {
                                    net,
                                    min_thd_pct,
                                    max_thd_pct,
                                });
                            }
                        }
                        "tran" | "overshoot" | "rise_time" | "settling_time" => {
                            let metric = if mode.eq_ignore_ascii_case("tran") {
                                self.expect_atom()?.0
                            } else {
                                mode
                            };
                            let nets = self.parse_name_list_parens()?;
                            let net = nets
                                .first()
                                .ok_or_else(|| err_at(mline, mcol, "missing net name"))?
                                .clone();
                            self.expect_tok(&TokKind::Lt)?;
                            match metric.to_ascii_lowercase().as_str() {
                                "overshoot" | "os" => {
                                    let (raw, rline, rcol) = self.expect_atom()?;
                                    let val = parse_eng_value(&raw)
                                        .map_err(|e| format!("line {rline}:{rcol}: {e}"))?;
                                    let max_pct = if raw.ends_with('%') { val * 100.0 } else { val };
                                    sim.assertions
                                        .push(SimAssertion::TranOvershootMax { net, max_pct });
                                }
                                "rise_time" | "tr" => {
                                    let max_s = self.expect_eng()?;
                                    sim.assertions
                                        .push(SimAssertion::TranRiseTimeMax { net, max_s });
                                }
                                "settling_time" | "ts" => {
                                    let max_s = self.expect_eng()?;
                                    sim.assertions
                                        .push(SimAssertion::TranSettlingTimeMax { net, max_s });
                                }
                                other => {
                                    return Err(format!(
                                        "line {mline}:{mcol}: unknown tran assert metric '{other}'"
                                    ));
                                }
                            }
                        }
                        "inrush" => {
                            let nets = self.parse_name_list_parens()?;
                            let source_name = nets
                                .first()
                                .ok_or_else(|| err_at(mline, mcol, "missing source name in assert inrush"))?
                                .clone();
                            self.expect_tok(&TokKind::Lt)?;
                            let max_i_a = self.expect_eng()?.max(1e-6);
                            sim.assertions
                                .push(SimAssertion::InrushMax { source_name, max_i_a });
                        }
                        other => {
                            return Err(format!("line {mline}:{mcol}: unknown assert mode '{other}'"));
                        }
                    }
                }
                other => {
                    return Err(format!("line {line}:{col}: unknown sim directive '{other}'"));
                }
            }
            self.skip_semis();
        }
        self.expect_tok(&TokKind::RBrace)?;
        Ok(())
    }

    #[inline(never)]
    fn parse_name_list_parens(&mut self) -> Result<Vec<String>, String> {
        self.expect_tok(&TokKind::LParen)?;
        let mut out = Vec::new();
        while !matches!(self.peek().kind, TokKind::RParen | TokKind::Eof) {
            let (name, _, _) = self.expect_atom()?;
            if matches!(self.peek().kind, TokKind::LParen) {
                self.bump();
                let (inner, _, _) = self.expect_atom()?;
                self.expect_tok(&TokKind::RParen)?;
                out.push(format!("{name}({inner})"));
            } else {
                out.push(name);
            }
            if matches!(self.peek().kind, TokKind::Comma) {
                self.bump();
            } else {
                break;
            }
        }
        self.expect_tok(&TokKind::RParen)?;
        Ok(out)
    }

    #[inline(never)]
    fn parse_waveform(&mut self) -> Result<Waveform, String> {
        let (kind, line, col) = self.expect_atom()?;
        match kind.to_ascii_lowercase().as_str() {
            "dc" => {
                self.expect_tok(&TokKind::LParen)?;
                let v = self.expect_eng()?;
                self.expect_tok(&TokKind::RParen)?;
                Ok(Waveform::Dc(v))
            }
            "ac" => {
                let mut dc = 0.0;
                let mut mag = 1.0;
                let mut phase_deg = 0.0;
                self.expect_tok(&TokKind::LParen)?;
                let mut positional = 0usize;
                while !matches!(self.peek().kind, TokKind::RParen | TokKind::Eof) {
                    if matches!(self.peek_offset(1).kind, TokKind::Eq) {
                        let (k, _, _) = self.expect_atom()?;
                        self.expect_tok(&TokKind::Eq)?;
                        let v = self.expect_eng()?;
                        match k.to_ascii_lowercase().as_str() {
                            "dc" | "offset" => dc = v,
                            "mag" | "amp" => mag = v,
                            "phase" => phase_deg = v,
                            _ => {}
                        }
                    } else {
                        let v = self.expect_eng()?;
                        match positional {
                            0 => mag = v,
                            1 => phase_deg = v,
                            2 => dc = v,
                            _ => {}
                        }
                        positional += 1;
                    }
                    if matches!(self.peek().kind, TokKind::Comma) {
                        self.bump();
                    } else {
                        break;
                    }
                }
                self.expect_tok(&TokKind::RParen)?;
                Ok(Waveform::Ac { dc, mag, phase_deg })
            }
            "sin" => {
                let kv = self.parse_kv_parens()?;
                let offset = kv.get("offset").or(kv.get("dc")).and_then(|s| parse_eng_value(s).ok()).unwrap_or(0.0);
                let amp = kv.get("amp").and_then(|s| parse_eng_value(s).ok()).unwrap_or(1.0);
                let freq_hz = kv.get("freq").or(kv.get("f")).and_then(|s| parse_eng_value(s).ok()).unwrap_or(1000.0);
                let phase_deg = kv.get("phase").and_then(|s| parse_eng_value(s).ok()).unwrap_or(0.0);
                Ok(Waveform::Sin { offset, amp, freq_hz, phase_deg })
            }
            "twotone" | "sin_sum" => {
                let kv = self.parse_kv_parens()?;
                let offset = kv.get("offset").or(kv.get("dc")).and_then(|s| parse_eng_value(s).ok()).unwrap_or(0.0);
                let amp1 = kv.get("amp1").and_then(|s| parse_eng_value(s).ok()).unwrap_or(1.0);
                let f1_hz = kv.get("f1").and_then(|s| parse_eng_value(s).ok()).unwrap_or(400.0);
                let amp2 = kv.get("amp2").and_then(|s| parse_eng_value(s).ok()).unwrap_or(0.5);
                let f2_hz = kv.get("f2").and_then(|s| parse_eng_value(s).ok()).unwrap_or(15_000.0);
                Ok(Waveform::TwoTone { offset, amp1, f1_hz, amp2, f2_hz })
            }
            "step" => {
                let kv = self.parse_kv_parens()?;
                let v1 = kv.get("v1").and_then(|s| parse_eng_value(s).ok()).unwrap_or(0.0);
                let v2 = kv.get("v2").and_then(|s| parse_eng_value(s).ok()).unwrap_or(5.0);
                let t_step_s = kv.get("at").or(kv.get("delay")).and_then(|s| parse_eng_value(s).ok()).unwrap_or(0.0);
                let rise_s = kv.get("rise").and_then(|s| parse_eng_value(s).ok()).unwrap_or(1e-6);
                Ok(Waveform::Step { v1, v2, t_step_s, rise_s })
            }
            "pulse" => {
                let kv = self.parse_kv_parens()?;
                let v1 = kv.get("v1").and_then(|s| parse_eng_value(s).ok()).unwrap_or(0.0);
                let v2 = kv.get("v2").and_then(|s| parse_eng_value(s).ok()).unwrap_or(5.0);
                let delay_s = kv.get("delay").and_then(|s| parse_eng_value(s).ok()).unwrap_or(0.0);
                let rise_s = kv.get("rise").and_then(|s| parse_eng_value(s).ok()).unwrap_or(1e-6);
                let fall_s = kv.get("fall").and_then(|s| parse_eng_value(s).ok()).unwrap_or(1e-6);
                let width_s = kv.get("width").and_then(|s| parse_eng_value(s).ok()).unwrap_or(0.5e-3);
                let period_s = kv.get("period").and_then(|s| parse_eng_value(s).ok()).unwrap_or(1.0e-3);
                Ok(Waveform::Pulse {
                    v1,
                    v2,
                    delay_s,
                    rise_s,
                    fall_s,
                    width_s,
                    period_s,
                })
            }
            "pwl" => {
                // pwl((t0, v0), (t1, v1), ...)  OR  pwl(t0, v0, t1, v1, ...)
                self.expect_tok(&TokKind::LParen)?;
                let mut pts: Vec<(f64, f64)> = Vec::new();
                while !matches!(self.peek().kind, TokKind::RParen | TokKind::Eof) {
                    let (t, v) = if matches!(self.peek().kind, TokKind::LParen) {
                        self.bump();
                        let t_val = self.expect_eng()?;
                        self.expect_tok(&TokKind::Comma)?;
                        let v_val = self.expect_eng()?;
                        self.expect_tok(&TokKind::RParen)?;
                        (t_val, v_val)
                    } else {
                        let t_val = self.expect_eng()?;
                        self.expect_tok(&TokKind::Comma)?;
                        let v_val = self.expect_eng()?;
                        (t_val, v_val)
                    };
                    if let Some(&(prev_t, _)) = pts.last()
                        && t < prev_t
                    {
                        return Err(format!("line {line}:{col}: pwl timestamps must be non-decreasing ({t} < {prev_t})"));
                    }
                    pts.push((t, v));
                    if matches!(self.peek().kind, TokKind::Comma) {
                        self.bump();
                    } else {
                        break;
                    }
                }
                self.expect_tok(&TokKind::RParen)?;
                if pts.len() < 2 {
                    return Err(err_at(line, col, "pwl waveform requires at least 2 (time, value) points"));
                }
                Ok(Waveform::Pwl(pts))
            }
            other => {
                // Allow bare numeric DC shortcut e.g. `supply VIN = 5V`
                if let Ok(v) = parse_eng_value(other) {
                    Ok(Waveform::Dc(v))
                } else {
                    Err(format!("line {line}:{col}: unknown waveform '{other}'"))
                }
            }
        }
    }
}

#[derive(Clone)]
struct RawNet {
    name: String,
    pin_refs: Vec<(String, String, usize, usize)>,
    class: NetClass,
    is_pour: bool,
    target_impedance_ohm: Option<f64>,
}

struct SubcktDef {
    ports: Vec<String>,
    default_params: StrMap,
    parts: Vec<PartInstance>,
    part_param_exprs: Vec<StrMap>,
    nets: Vec<RawNet>,
    uses: Vec<SubcktUse>,
}

#[derive(Clone)]
struct SubcktUse {
    inst_name: String,
    subckt_name: String,
    port_map: StrMap,
    offset: Option<(f64, f64)>,
    line: usize,
    col: usize,
}

fn resolve_subckt_param_ref(
    raw: &str,
    params: &StrMap,
    subckt_name: &str,
    line: usize,
    col: usize,
) -> Result<String, String> {
    if let Some(pname) = raw.strip_prefix('$') {
        if pname.is_empty() {
            return Err(format!(
                "line {line}:{col}: empty parameter reference '$' in subckt '{subckt_name}'"
            ));
        }
        let key = pname.to_ascii_lowercase();
        params.get(&key).cloned().ok_or_else(|| {
            format!(
                "line {line}:{col}: undefined parameter '${pname}' in subckt '{subckt_name}'"
            )
        })
    } else {
        Ok(raw.to_string())
    }
}

#[allow(clippy::too_many_arguments)]
fn expand_subckt_use(
    subckts: &[(String, SubcktDef)],
    use_stmt: &SubcktUse,
    prefix: &str,
    parent_port_map: Option<&StrMap>,
    parent_params: Option<&StrMap>,
    out_parts: &mut Vec<PartInstance>,
    part_index: &mut StrIdxMap,
    out_nets: &mut Vec<RawNet>,
    depth: usize,
) -> Result<(), String> {
    if depth >= 8 {
        return Err(format!(
            "line {}:{}: subckt nesting depth limit exceeded at '{}'",
            use_stmt.line, use_stmt.col, use_stmt.subckt_name
        ));
    }
    let key = use_stmt.subckt_name.to_ascii_lowercase();
    let Some((_, def)) = subckts.iter().find(|(k, _)| k == &key) else {
        return Err(format!(
            "line {}:{}: unknown subckt '{}'",
            use_stmt.line, use_stmt.col, use_stmt.subckt_name
        ));
    };

    let inst_prefix = if prefix.is_empty() {
        use_stmt.inst_name.clone()
    } else {
        format!("{prefix}_{}", use_stmt.inst_name)
    };

    // Resolve port map & parameter overrides (validating unknown overrides)
    let mut resolved_ports = StrMap::new();
    let mut resolved_params = def.default_params.clone();
    let empty_params = StrMap::new();
    let p_params = parent_params.unwrap_or(&empty_params);

    for (pk, pv) in &use_stmt.port_map {
        let low = pk.to_ascii_lowercase();
        let is_port = def.ports.iter().any(|p| p.eq_ignore_ascii_case(&low));
        if is_port {
            let mapped = if let Some(pm) = parent_port_map {
                pm.get(&pv.to_ascii_lowercase()).cloned().unwrap_or_else(|| pv.clone())
            } else {
                pv.clone()
            };
            resolved_ports.insert(low, mapped);
        } else if def.default_params.contains_key(&low) {
            let val = resolve_subckt_param_ref(
                pv,
                p_params,
                &use_stmt.subckt_name,
                use_stmt.line,
                use_stmt.col,
            )?;
            resolved_params.insert(low, val);
        } else {
            return Err(format!(
                "line {}:{}: unknown port or parameter '{}' for subckt '{}'",
                use_stmt.line, use_stmt.col, pk, use_stmt.subckt_name
            ));
        }
    }

    // Emit flat hierarchical parts (`S1_R1`, `S1_C1`, ...) with `$param` substitution
    for (p_idx, p) in def.parts.iter().enumerate() {
        let mut cloned = p.clone();
        cloned.designator = format!("{inst_prefix}_{}", p.designator);

        if cloned.value_str.starts_with('$') {
            let sub_val = resolve_subckt_param_ref(
                &cloned.value_str,
                &resolved_params,
                &use_stmt.subckt_name,
                use_stmt.line,
                use_stmt.col,
            )?;
            cloned.numeric_value = parse_eng_value(&sub_val).ok().filter(|v| v.is_finite());
            cloned.value_str = sub_val;
        }

        if let Some(exprs) = def.part_param_exprs.get(p_idx) {
            for (k, raw_expr) in exprs {
                let sub_val = resolve_subckt_param_ref(
                    raw_expr,
                    &resolved_params,
                    &use_stmt.subckt_name,
                    use_stmt.line,
                    use_stmt.col,
                )?;
                let pv = parse_eng_value(&sub_val).map_err(|e| {
                    format!(
                        "line {}:{}: parameter '{}' resolved to '{}' for '{}.{}': {e}",
                        use_stmt.line, use_stmt.col, raw_expr, sub_val, cloned.designator, k
                    )
                })?;
                if !pv.is_finite() {
                    return Err(format!(
                        "line {}:{}: non-finite parameter value '{sub_val}' for '{}.{}'",
                        use_stmt.line, use_stmt.col, cloned.designator, k
                    ));
                }
                cloned.params.insert(k.clone(), pv);
            }
        }

        if let Some((ox, oy)) = use_stmt.offset {
            if let Some((px, py, rot)) = cloned.fixed_placement {
                cloned.fixed_placement = Some((px + ox, py + oy, rot));
            }
        } else {
            cloned.fixed_placement = None;
        }
        let upper = cloned.designator.to_ascii_uppercase();
        if part_index.contains_key(&upper) {
            return Err(format!(
                "line {}:{}: duplicate expanded designator '{}'",
                use_stmt.line, use_stmt.col, cloned.designator
            ));
        }
        let idx = out_parts.len();
        part_index.insert(upper, idx);
        out_parts.push(cloned);
    }

    // Emit flat nets mapping ports to caller nets and keeping internal nets instance-private
    for rn in &def.nets {
        let low = rn.name.to_ascii_lowercase();
        let is_port = def.ports.iter().any(|p| p.eq_ignore_ascii_case(&rn.name));
        let net_name = if let Some(ext) = resolved_ports.get(&low) {
            ext.clone()
        } else if !is_port && is_ground_net_name(&rn.name) {
            rn.name.clone()
        } else {
            format!("{inst_prefix}_{}", rn.name)
        };
        let pin_refs = rn
            .pin_refs
            .iter()
            .map(|(pdes, pin, l, c)| (format!("{inst_prefix}_{pdes}"), pin.clone(), *l, *c))
            .collect();
        out_nets.push(RawNet {
            name: net_name,
            pin_refs,
            class: rn.class.clone(),
            is_pour: rn.is_pour,
            target_impedance_ohm: rn.target_impedance_ohm,
        });
    }

    // Recursively expand nested `use` statements
    for child in &def.uses {
        expand_subckt_use(
            subckts,
            child,
            &inst_prefix,
            Some(&resolved_ports),
            Some(&resolved_params),
            out_parts,
            part_index,
            out_nets,
            depth + 1,
        )?;
    }

    Ok(())
}

pub fn is_ground_net_name(name: &str) -> bool {
    matches!(
        name.trim().to_ascii_uppercase().as_str(),
        "GND" | "VSS" | "AGND" | "DGND" | "0"
    )
}

/// Compile `.kirch` DSL source text into a strongly-typed `Circuit` IR (with optional base directory for relative `.kicad_mod` paths).
pub fn parse_kirch_with_base_dir(src: &str, base_dir: Option<&Path>) -> Result<Circuit, String> {
    let tokens = tokenize(src)?;
    let mut parser = Parser::new(tokens, base_dir.map(Path::to_path_buf));
    parser.parse_circuit()
}

/// Compile `.kirch` DSL source text into a strongly-typed `Circuit` IR.
pub fn parse_kirch(src: &str) -> Result<Circuit, String> {
    parse_kirch_with_base_dir(src, None)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_rc_filter_dsl() {
        let dsl = r#"
            board "RC Lowpass" {
                size: 40mm x 25mm
                layers: 2
                mask: green
                rules {
                    trace: 0.25mm
                    clearance: 0.2mm
                }
            }
            parts {
                R1: res_0603 = 1k
                C1: cap_0603 = 100nF
            }
            nets {
                VIN  { R1.1 }
                VOUT { R1.2, C1.1 }
                GND  { C1.2 } @pour
            }
            sim {
                supply VIN = ac(1V)
                ac 10Hz..1MHz pts 100 input(V_VIN) output(VOUT)
                assert ac fc(VOUT) in 1580Hz..1605Hz
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        assert_eq!(c.board.name, "RC Lowpass");
        assert_eq!(c.parts.len(), 2);
        assert!((c.parts[0].numeric_value.unwrap() - 1000.0).abs() < 1e-9);
        assert!((c.parts[1].numeric_value.unwrap() - 1e-7).abs() < 1e-16);
        assert_eq!(c.nets.len(), 3);
        assert!(c.find_net("GND").unwrap().1.is_ground);
        assert_eq!(c.sim.sources.len(), 1);
        assert_eq!(c.sim.analyses.len(), 1);
        assert_eq!(c.sim.assertions.len(), 1);
    }

    #[test]
    fn test_rejects_shorted_pin_and_unknown_pin() {
        let bad_short = r#"
            parts { R1: res_0603 = 1k }
            nets {
                A { R1.1 }
                B { R1.1 }
            }
        "#;
        assert!(parse_kirch(bad_short).is_err());

        let bad_pin = r#"
            parts { R1: res_0603 = 1k }
            nets {
                A { R1.NOPE }
            }
        "#;
        assert!(parse_kirch(bad_pin).is_err());
    }
}
