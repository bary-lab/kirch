//! Zero-dependency native KiCad `.kicad_mod` (v6/v7/v8/v9) S-Expression footprint importer.
//! Parses pads (SMD, THT, NPTH), drills, silkscreen/fab outlines, and courtyards into `ComponentSpec`.

use std::fs;
use std::path::Path;

use crate::library::{ComponentSpec, PadShape, PartKind, PinDef, PinElecType, SchSide, SymbolStyle};

const MAX_SEXPR_DEPTH: usize = 128;

#[derive(Debug, Clone)]
pub(crate) enum SExpr {
    Atom(String),
    List(Vec<SExpr>),
}

impl SExpr {
    pub(crate) fn as_atom(&self) -> Option<&str> {
        match self {
            SExpr::Atom(s) => Some(s.as_str()),
            SExpr::List(_) => None,
        }
    }

    pub(crate) fn as_list(&self) -> Option<&[SExpr]> {
        match self {
            SExpr::List(v) => Some(v.as_slice()),
            SExpr::Atom(_) => None,
        }
    }

    pub(crate) fn tag(&self) -> Option<&str> {
        self.as_list()?.first()?.as_atom()
    }

    pub(crate) fn find_child(&self, tag: &str) -> Option<&[SExpr]> {
        let items = self.as_list()?;
        for item in items.iter().skip(1) {
            if item.tag() == Some(tag) {
                return item.as_list();
            }
        }
        None
    }
}

/// Parse a KiCad S-Expression document into a root `SExpr` tree.
pub(crate) fn parse_sexpr(src: &str) -> Result<SExpr, String> {
    let tokens = tokenize_sexpr(src)?;
    if tokens.is_empty() {
        return Err("empty S-Expression document".to_string());
    }
    let mut pos = 0usize;
    parse_sexpr_node(&tokens, &mut pos, 0)
}

fn tokenize_sexpr(src: &str) -> Result<Vec<String>, String> {
    let mut tokens = Vec::new();
    let bytes = src.as_bytes();
    let n = bytes.len();
    let mut i = 0usize;

    while i < n {
        let b = bytes[i];
        if b.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        if b == b'(' {
            tokens.push("(".to_string());
            i += 1;
        } else if b == b')' {
            tokens.push(")".to_string());
            i += 1;
        } else if b == b'"' {
            i += 1;
            let mut s = String::new();
            let mut closed = false;
            while i < n {
                let Some(ch) = src[i..].chars().next() else {
                    break;
                };
                i += ch.len_utf8();
                if ch == '"' {
                    closed = true;
                    break;
                } else if ch == '\\' && i < n {
                    let Some(esc) = src[i..].chars().next() else {
                        break;
                    };
                    i += esc.len_utf8();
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
                return Err("unterminated string in .kicad_mod".to_string());
            }
            tokens.push(format!("\"{s}\""));
        } else {
            let start = i;
            while i < n && !bytes[i].is_ascii_whitespace() && bytes[i] != b'(' && bytes[i] != b')' {
                i += 1;
            }
            tokens.push(src[start..i].to_string());
        }
    }
    Ok(tokens)
}

fn parse_sexpr_node(tokens: &[String], pos: &mut usize, depth: usize) -> Result<SExpr, String> {
    if depth >= MAX_SEXPR_DEPTH {
        return Err("S-Expression nesting depth limit exceeded".to_string());
    }
    let Some(tok) = tokens.get(*pos) else {
        return Err("unexpected end of S-Expression".to_string());
    };
    if tok == "(" {
        *pos += 1;
        let mut items = Vec::new();
        while let Some(next) = tokens.get(*pos) {
            if next == ")" {
                *pos += 1;
                return Ok(SExpr::List(items));
            }
            items.push(parse_sexpr_node(tokens, pos, depth + 1)?);
        }
        Err("unclosed '(' in .kicad_mod".to_string())
    } else if tok == ")" {
        Err("unexpected ')' in .kicad_mod".to_string())
    } else {
        *pos += 1;
        let val = if tok.starts_with('"') && tok.ends_with('"') && tok.len() >= 2 {
            tok[1..tok.len() - 1].to_string()
        } else {
            tok.clone()
        };
        Ok(SExpr::Atom(val))
    }
}

pub(crate) fn parse_f64_item(list: &[SExpr], idx: usize) -> Option<f64> {
    list.get(idx)?.as_atom()?.parse::<f64>().ok().filter(|v| v.is_finite())
}

/// Parse a KiCad `.kicad_mod` S-Expression string into a `kirch` `ComponentSpec`.
pub fn parse_kicad_mod(src: &str) -> Result<ComponentSpec, String> {
    let tokens = tokenize_sexpr(src)?;
    if tokens.is_empty() {
        return Err("empty .kicad_mod file".to_string());
    }
    let mut pos = 0usize;
    let root = parse_sexpr_node(&tokens, &mut pos, 0)?;
    let Some(items) = root.as_list() else {
        return Err("expected root S-Expression list in .kicad_mod".to_string());
    };
    let root_tag = items.first().and_then(SExpr::as_atom).unwrap_or("");
    if root_tag != "footprint" && root_tag != "module" {
        return Err(format!(
            "expected '(footprint ...)' or '(module ...)' root, found '({root_tag} ...)'"
        ));
    }

    let fp_name = items
        .get(1)
        .and_then(SExpr::as_atom)
        .filter(|s| !s.is_empty())
        .unwrap_or("Custom_KiCad_Footprint")
        .to_string();

    let mut pins: Vec<PinDef> = Vec::new();
    let mut body_min_x = f64::INFINITY;
    let mut body_max_x = f64::NEG_INFINITY;
    let mut body_min_y = f64::INFINITY;
    let mut body_max_y = f64::NEG_INFINITY;
    let mut crtyd_min_x = f64::INFINITY;
    let mut crtyd_max_x = f64::NEG_INFINITY;
    let mut crtyd_min_y = f64::INFINITY;
    let mut crtyd_max_y = f64::NEG_INFINITY;

    let mut pad_min_x = f64::INFINITY;
    let mut pad_max_x = f64::NEG_INFINITY;
    let mut pad_min_y = f64::INFINITY;
    let mut pad_max_y = f64::NEG_INFINITY;

    let extend_bounds = |min_x: &mut f64, max_x: &mut f64, min_y: &mut f64, max_y: &mut f64, x: f64, y: f64| {
        *min_x = min_x.min(x);
        *max_x = max_x.max(x);
        *min_y = min_y.min(y);
        *max_y = max_y.max(y);
    };

    for child in items.iter().skip(2) {
        let Some(tag) = child.tag() else {
            continue;
        };
        let Some(cl) = child.as_list() else {
            continue;
        };
        match tag {
            "pad" => {
                // (pad "1" smd roundrect (at x y [rot]) (size w h) [(drill d)] ...)
                let pad_num = cl.get(1).and_then(SExpr::as_atom).unwrap_or("").to_string();
                let pad_type = cl.get(2).and_then(SExpr::as_atom).unwrap_or("smd");
                let pad_shape_str = cl.get(3).and_then(SExpr::as_atom).unwrap_or("rect");

                let (px, py, prot) = if let Some(at) = child.find_child("at") {
                    (
                        parse_f64_item(at, 1).unwrap_or(0.0),
                        parse_f64_item(at, 2).unwrap_or(0.0),
                        parse_f64_item(at, 3).unwrap_or(0.0),
                    )
                } else {
                    (0.0, 0.0, 0.0)
                };

                let (raw_w, raw_h) = if let Some(sz) = child.find_child("size") {
                    (
                        parse_f64_item(sz, 1).unwrap_or(1.0).max(0.1),
                        parse_f64_item(sz, 2).unwrap_or(1.0).max(0.1),
                    )
                } else {
                    (1.0, 1.0)
                };

                let rot_90 = ((prot.round() as i32).rem_euclid(180)) == 90;
                let (pw, ph) = if rot_90 { (raw_h, raw_w) } else { (raw_w, raw_h) };

                let drill = if pad_type == "thru_hole" || pad_type == "np_thru_hole" {
                    let d = child
                        .find_child("drill")
                        .and_then(|dr| {
                            // (drill 0.8) or (drill oval 0.8 1.2)
                            parse_f64_item(dr, 1).or_else(|| parse_f64_item(dr, 2))
                        })
                        .unwrap_or((pw.min(ph) * 0.6).max(0.3));
                    Some(d.max(0.15))
                } else {
                    None
                };

                extend_bounds(&mut pad_min_x, &mut pad_max_x, &mut pad_min_y, &mut pad_max_y, px - pw * 0.5, py - ph * 0.5);
                extend_bounds(&mut pad_min_x, &mut pad_max_x, &mut pad_min_y, &mut pad_max_y, px + pw * 0.5, py + ph * 0.5);

                // Non-plated mounting holes have empty pad numbers and aren't electrical pins
                if pad_type == "np_thru_hole" && pad_num.is_empty() {
                    continue;
                }

                let shape = match pad_shape_str {
                    "circle" => PadShape::Circle,
                    "roundrect" => PadShape::RoundRect,
                    "oval" => PadShape::Oval,
                    _ => PadShape::Rect,
                };
                let number = if pad_num.is_empty() {
                    format!("{}", pins.len() + 1)
                } else {
                    pad_num
                };
                let sch_side = if px < -0.05 {
                    SchSide::Left
                } else if px > 0.05 {
                    SchSide::Right
                } else if py < 0.0 {
                    SchSide::Top
                } else {
                    SchSide::Bottom
                };
                pins.push(PinDef {
                    name: format!("P{number}"),
                    aliases: vec![number.clone()],
                    number,
                    elec_type: PinElecType::Passive,
                    pad_x: px,
                    pad_y: py,
                    pad_w: pw,
                    pad_h: ph,
                    pad_shape: shape,
                    drill,
                    sch_side,
                });
            }
            "fp_rect" | "fp_line" => {
                let layer = child
                    .find_child("layer")
                    .and_then(|l| l.get(1))
                    .and_then(SExpr::as_atom)
                    .unwrap_or("");
                let start = child.find_child("start");
                let end = child.find_child("end");
                if let (Some(st), Some(en)) = (start, end)
                    && let (Some(x0), Some(y0), Some(x1), Some(y1)) = (
                        parse_f64_item(st, 1),
                        parse_f64_item(st, 2),
                        parse_f64_item(en, 1),
                        parse_f64_item(en, 2),
                    )
                {
                    if layer == "F.CrtYd" {
                        extend_bounds(&mut crtyd_min_x, &mut crtyd_max_x, &mut crtyd_min_y, &mut crtyd_max_y, x0, y0);
                        extend_bounds(&mut crtyd_min_x, &mut crtyd_max_x, &mut crtyd_min_y, &mut crtyd_max_y, x1, y1);
                    } else if layer == "F.SilkS" || layer == "F.Fab" {
                        extend_bounds(&mut body_min_x, &mut body_max_x, &mut body_min_y, &mut body_max_y, x0, y0);
                        extend_bounds(&mut body_min_x, &mut body_max_x, &mut body_min_y, &mut body_max_y, x1, y1);
                    }
                }
            }
            _ => {}
        }
    }

    if pins.is_empty() {
        return Err(format!("KiCad footprint '{fp_name}' contains no electrical pads"));
    }

    let pad_w_span = (pad_max_x - pad_min_x).max(1.0);
    let pad_h_span = (pad_max_y - pad_min_y).max(1.0);

    let (body_w, body_h) = if body_min_x.is_finite() && body_max_x > body_min_x {
        ((body_max_x - body_min_x).max(1.0), (body_max_y - body_min_y).max(1.0))
    } else {
        (pad_w_span, pad_h_span)
    };

    let (courtyard_w, courtyard_h) = if crtyd_min_x.is_finite() && crtyd_max_x > crtyd_min_x {
        (
            (crtyd_max_x - crtyd_min_x).max(pad_w_span + 0.4),
            (crtyd_max_y - crtyd_min_y).max(pad_h_span + 0.4),
        )
    } else {
        (body_w.max(pad_w_span) + 0.8, body_h.max(pad_h_span) + 0.8)
    };

    let (kind, symbol) = if pins.len() == 2 {
        (PartKind::Resistor, SymbolStyle::IcBox)
    } else if fp_name.to_ascii_lowercase().contains("conn")
        || fp_name.to_ascii_lowercase().contains("header")
        || fp_name.to_ascii_lowercase().contains("usb")
    {
        (PartKind::Connector, SymbolStyle::Connector)
    } else {
        (PartKind::Sensor, SymbolStyle::IcBox)
    };

    Ok(ComponentSpec {
        type_name: fp_name.clone(),
        kind,
        footprint_name: fp_name,
        symbol,
        body_w,
        body_h,
        courtyard_w,
        courtyard_h,
        rtheta_ja: 80.0,
        max_power_w: 0.5,
        pins,
    })
}

/// Load and parse a KiCad `.kicad_mod` file from disk.
pub fn load_kicad_mod(path: &Path) -> Result<ComponentSpec, String> {
    let content = fs::read_to_string(path)
        .map_err(|e| format!("failed to read KiCad footprint '{}': {e}", path.display()))?;
    parse_kicad_mod(&content)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_kicad_v8_smd_soic8_footprint() {
        let mod_src = r#"
(footprint "SOIC-8_3.9x4.9mm_P1.27mm"
  (version 20240108)
  (generator "pcbnew")
  (layer "F.Cu")
  (fp_rect (start -1.95 -2.45) (end 1.95 2.45) (stroke (width 0.12)) (layer "F.Fab"))
  (fp_rect (start -3.70 -2.75) (end 3.70 2.75) (stroke (width 0.05)) (layer "F.CrtYd"))
  (pad "1" smd roundrect (at -2.475 -1.905) (size 1.95 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "2" smd roundrect (at -2.475 -0.635) (size 1.95 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "3" smd roundrect (at -2.475 0.635) (size 1.95 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "4" smd roundrect (at -2.475 1.905) (size 1.95 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "5" smd roundrect (at 2.475 1.905) (size 1.95 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "6" smd roundrect (at 2.475 0.635) (size 1.95 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "7" smd roundrect (at 2.475 -0.635) (size 1.95 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
  (pad "8" smd roundrect (at 2.475 -1.905) (size 1.95 0.6) (layers "F.Cu" "F.Paste" "F.Mask"))
)
"#;
        let spec = parse_kicad_mod(mod_src).unwrap();
        assert_eq!(spec.footprint_name, "SOIC-8_3.9x4.9mm_P1.27mm");
        assert_eq!(spec.pins.len(), 8);
        assert!((spec.body_w - 3.9).abs() < 1e-6);
        assert!((spec.body_h - 4.9).abs() < 1e-6);
        assert!((spec.courtyard_w - 7.4).abs() < 1e-6);
        assert_eq!(spec.pins[0].pad_shape, PadShape::RoundRect);
        assert!(spec.pins[0].drill.is_none());
        assert_eq!(spec.pins[0].sch_side, SchSide::Left);
        assert_eq!(spec.pins[7].sch_side, SchSide::Right);
    }

    #[test]
    fn test_parse_kicad_tht_connector_with_npth() {
        let mod_src = r#"
(footprint "Conn_Custom_1x3_P2.54mm"
  (layer "F.Cu")
  (fp_line (start -1.5 -1.5) (end 6.5 -1.5) (layer "F.SilkS"))
  (fp_line (start -1.5 1.5) (end 6.5 1.5) (layer "F.SilkS"))
  (pad "1" thru_hole rect (at 0 0) (size 1.7 1.7) (drill 1.0) (layers "*.Cu" "*.Mask"))
  (pad "2" thru_hole oval (at 2.54 0 90) (size 1.7 2.2) (drill 1.0) (layers "*.Cu" "*.Mask"))
  (pad "3" thru_hole circle (at 5.08 0) (size 1.7 1.7) (drill 1.0) (layers "*.Cu" "*.Mask"))
  (pad "" np_thru_hole circle (at -2.0 0) (size 2.2 2.2) (drill 2.2) (layers "*.Cu" "*.Mask"))
)
"#;
        let spec = parse_kicad_mod(mod_src).unwrap();
        assert_eq!(spec.kind, PartKind::Connector);
        assert_eq!(spec.pins.len(), 3); // NPTH skipped as electrical pin
        assert_eq!(spec.pins[0].drill, Some(1.0));
        // Pin 2 rotated 90 deg -> w/h swapped
        assert!((spec.pins[1].pad_w - 2.2).abs() < 1e-6);
        assert!((spec.pins[1].pad_h - 1.7).abs() < 1e-6);
    }
}
