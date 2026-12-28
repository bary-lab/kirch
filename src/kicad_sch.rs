//! Zero-dependency native KiCad `.kicad_sch` (v7/v8/v9) S-Expression schematic importer.
//! Reuses the `kicad_mod` S-Expression parser to extract `lib_symbols`, `symbol` instances,
//! `wire` segments, `junction` points, and `label`/`global_label`/power-symbol net connectivity,
//! emitting clean compilable `.kirch` DSL.

use std::collections::BTreeMap;
use std::fmt::Write as FmtWrite;
use std::fs;
use std::path::Path;

use crate::kicad_mod::{SExpr, parse_f64_item, parse_sexpr};
use crate::library::{ComponentSpec, lookup_component};

const CONN_TOL_MM: f64 = 0.16;

#[derive(Debug, Clone)]
struct LibPin {
    number: String,
    name: String,
    x: f64,
    y: f64,
}

#[derive(Debug, Clone)]
pub struct ImportedPart {
    pub designator: String,
    pub kirch_type: String,
    pub value: String,
    pub lib_id: String,
    pub footprint: String,
    pub x_mm: f64,
    pub y_mm: f64,
    pub rot_deg: f64,
}

#[derive(Debug, Clone)]
pub struct ImportedNet {
    pub name: String,
    pub connections: Vec<(String, String)>,
}

#[derive(Debug, Clone)]
pub struct ImportedSchematic {
    pub title: String,
    pub parts: Vec<ImportedPart>,
    pub nets: Vec<ImportedNet>,
}

struct UnionFind {
    parent: Vec<usize>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            let p = self.parent[x];
            self.parent[x] = self.parent[p];
            x = p;
        }
        x
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            self.parent[rb] = ra;
        }
    }
}

fn dist2(ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    let dx = ax - bx;
    let dy = ay - by;
    dx * dx + dy * dy
}

fn point_to_seg_dist(px: f64, py: f64, x0: f64, y0: f64, x1: f64, y1: f64) -> f64 {
    let vx = x1 - x0;
    let vy = y1 - y0;
    let l2 = vx * vx + vy * vy;
    if l2 < 1e-12 {
        return dist2(px, py, x0, y0).sqrt();
    }
    let t = (((px - x0) * vx + (py - y0) * vy) / l2).clamp(0.0, 1.0);
    let qx = x0 + t * vx;
    let qy = y0 + t * vy;
    dist2(px, py, qx, qy).sqrt()
}

fn collect_lib_pins(node: &SExpr, out: &mut Vec<LibPin>) {
    let Some(items) = node.as_list() else {
        return;
    };
    let tag = items.first().and_then(SExpr::as_atom).unwrap_or("");
    if tag == "pin" {
        let (px, py) = node
            .find_child("at")
            .map(|at| {
                (
                    parse_f64_item(at, 1).unwrap_or(0.0),
                    parse_f64_item(at, 2).unwrap_or(0.0),
                )
            })
            .unwrap_or((0.0, 0.0));
        let name = node
            .find_child("name")
            .and_then(|l| l.get(1))
            .and_then(SExpr::as_atom)
            .unwrap_or("")
            .to_string();
        let number = node
            .find_child("number")
            .and_then(|l| l.get(1))
            .and_then(SExpr::as_atom)
            .unwrap_or("")
            .to_string();
        if !number.is_empty() || !name.is_empty() {
            out.push(LibPin {
                number: if number.is_empty() { name.clone() } else { number },
                name,
                x: px,
                y: py,
            });
        }
        return;
    }
    for child in items.iter().skip(1) {
        if matches!(child.tag(), Some("symbol" | "pin")) {
            collect_lib_pins(child, out);
        }
    }
}

fn extract_property(sym: &SExpr, prop_name: &str) -> Option<String> {
    let items = sym.as_list()?;
    for child in items.iter().skip(1) {
        if child.tag() == Some("property")
            && let Some(cl) = child.as_list()
            && let Some(k) = cl.get(1).and_then(SExpr::as_atom)
            && k.eq_ignore_ascii_case(prop_name)
        {
            return cl.get(2).and_then(SExpr::as_atom).map(str::to_string);
        }
    }
    None
}

fn transform_lib_pin(sx: f64, sy: f64, rot_deg: f64, mirror: Option<&str>, px: f64, py: f64) -> (f64, f64) {
    let (mx, my) = match mirror {
        Some("x") => (px, -py),
        Some("y") => (-px, py),
        _ => (px, py),
    };
    let rad = rot_deg.to_radians();
    let (sr, cr) = rad.sin_cos();
    let rx = mx * cr - my * sr;
    let ry = mx * sr + my * cr;
    // KiCad lib_symbols uses Y-up, schematic canvas uses Y-down
    (sx + rx, sy - ry)
}

fn strip_version_suffix(name: &str) -> &str {
    if let Some((base, suf)) = name.rsplit_once("_v")
        && !suf.is_empty()
        && suf.chars().all(|c| c.is_ascii_digit())
    {
        return base;
    }
    name
}

fn infer_kirch_type(lib_id: &str, footprint: &str, reference: &str, value: &str, pin_count: usize) -> String {
    // 1. Direct kirch:<type> match (including deduplicated `_vN` variants)
    if let Some(rest) = lib_id.strip_prefix("kirch:") {
        let base = strip_version_suffix(rest);
        if let Some(spec) = lookup_component(base) {
            return spec.type_name;
        }
    }

    let lid = lib_id.to_ascii_lowercase();
    let fp = footprint.to_ascii_lowercase();
    let val = value.to_ascii_lowercase();
    let r_upper = reference.to_ascii_uppercase();

    // 2. Footprint & library heuristics for real KiCad v7/v8/v9 schematics
    if fp.contains("usb_c") || lid.contains("usb_c") {
        return "usb_c_power".to_string();
    }
    if fp.contains("jack_3.5") || lid.contains("audiojack") {
        return "audio_jack".to_string();
    }
    if lid.contains("ne555") || val.contains("555") {
        return "timer555_soic8".to_string();
    }
    if lid.contains("amplifier_operational")
        || lid.contains("opamp")
        || val.contains("opa")
        || val.contains("lm358")
        || val.contains("tl07")
        || val.contains("ne5532")
    {
        return "opamp_soic8".to_string();
    }
    if lid.contains("regulator_linear")
        || val.contains("ams1117")
        || val.contains("ldo")
        || val.contains("ap2112")
    {
        return if fp.contains("sot-23-5") || pin_count >= 5 {
            "ldo_sot23_5".to_string()
        } else {
            "ldo_sot223".to_string()
        };
    }
    if lid.contains("rp2040") || val.contains("rp2040") {
        return "rp2040_mod".to_string();
    }
    if lid.contains("esp32") || val.contains("esp32") {
        return "esp32_mod".to_string();
    }
    if lid.contains("stm32") || val.contains("stm32") {
        return "stm32_lqfp32".to_string();
    }
    if lid.contains("bme280") || lid.contains("sht4") || lid.contains("sensor") {
        return "i2c_sensor_lga8".to_string();
    }
    if lid.contains("crystal") || r_upper.starts_with('Y') {
        return "xtal_3225".to_string();
    }
    if lid.contains("switch") || r_upper.starts_with("SW") {
        return if pin_count >= 4 {
            "sw".to_string()
        } else {
            "tact_sw".to_string()
        };
    }
    if lid.contains("fuse") || r_upper.starts_with('F') {
        return "fuse_0805".to_string();
    }
    if lid.contains("led") || r_upper.starts_with("LED") {
        return if fp.contains("0805") { "led_0805" } else { "led_0603" }.to_string();
    }
    if lid.contains("schottky") || val.contains("1n58") || val.contains("ss34") || val.contains("bat54") {
        return "schottky_sod123".to_string();
    }
    if lid.contains("zener") {
        return "zener_sod123".to_string();
    }
    if lid.contains(":d") || lid.ends_with("diode") || r_upper.starts_with('D') {
        return "diode_sod123".to_string();
    }
    if lid.contains("nmos") || lid.contains("q_nmos") {
        return if fp.contains("to-252") { "mosfet_to252" } else { "nmos_sot23" }.to_string();
    }
    if lid.contains("pmos") || lid.contains("q_pmos") {
        return "pmos_sot23".to_string();
    }
    if lid.contains("pnp") || lid.contains("q_pnp") {
        return "pnp_sot23".to_string();
    }
    if lid.contains("npn") || lid.contains("q_npn") || r_upper.starts_with('Q') {
        return "npn_sot23".to_string();
    }
    if lid.contains("conn") || lid.contains("header") || r_upper.starts_with('J') || r_upper.starts_with('P') {
        return match pin_count {
            0..=2 => "header_1x2",
            3 => "header_1x3",
            4 => "header_1x4",
            5..=6 => "header_1x6",
            _ => "header_2x4",
        }
        .to_string();
    }
    if lid.ends_with(":l") || lid.contains("inductor") || r_upper.starts_with('L') {
        return if fp.contains("1210") {
            "ind_1210"
        } else if fp.contains("0603") {
            "ind_0603"
        } else {
            "ind_0805"
        }
        .to_string();
    }
    if lid.ends_with(":c") || lid.contains("c_small") || lid.contains("capacitor") || r_upper.starts_with('C') {
        return if fp.contains("0402") {
            "cap_0402"
        } else if fp.contains("0805") {
            "cap_0805"
        } else if fp.contains("1206") {
            "cap_1206"
        } else if fp.contains("radial") || fp.contains("cp_") {
            "cap_elec_5mm"
        } else {
            "cap_0603"
        }
        .to_string();
    }
    if lid.ends_with(":r") || lid.contains("r_small") || lid.contains("resistor") || r_upper.starts_with('R') {
        return if fp.contains("0402") {
            "res_0402"
        } else if fp.contains("0805") {
            "res_0805"
        } else if fp.contains("1206") {
            "res_1206"
        } else {
            "res_0603"
        }
        .to_string();
    }

    // Fallback by pin count
    match pin_count {
        0..=2 => "res_0603".to_string(),
        3 => "ldo_sot223".to_string(),
        4 => "sw".to_string(),
        5..=8 => "i2c_sensor_lga8".to_string(),
        _ => "header_2x4".to_string(),
    }
}

fn sanitize_ident(raw: &str, fallback: &str) -> String {
    let trimmed = raw.trim();
    let normalized = if let Some(rest) = trimmed.strip_prefix('+') {
        format!("V{rest}")
    } else if let Some(rest) = trimmed.strip_prefix('-') {
        format!("VN{rest}")
    } else {
        trimmed.to_string()
    };
    let mut out = String::new();
    for ch in normalized.chars() {
        if ch.is_ascii_alphanumeric() || ch == '_' {
            out.push(ch);
        } else if matches!(ch, '.' | '-' | '/' | ' ') && !out.ends_with('_') {
            out.push('_');
        }
    }
    let out = out.trim_matches('_').to_string();
    if out.is_empty() {
        fallback.to_string()
    } else if out.as_bytes()[0].is_ascii_digit() {
        format!("N_{out}")
    } else {
        out
    }
}

fn map_pin_to_spec(spec: &ComponentSpec, number: &str, name: &str, fallback_idx: usize) -> String {
    if !name.is_empty()
        && let Some((_, p)) = spec.find_pin(name)
    {
        return p.name.clone();
    }
    if !number.is_empty()
        && let Some((_, p)) = spec.find_pin(number)
    {
        return p.name.clone();
    }
    spec.pins
        .get(fallback_idx)
        .or_else(|| spec.pins.first())
        .map(|p| p.name.clone())
        .unwrap_or_else(|| "1".to_string())
}

/// Parse a native KiCad v7/v8/v9 `.kicad_sch` S-Expression string into structured parts and nets.
pub fn parse_kicad_sch(src: &str) -> Result<ImportedSchematic, String> {
    let root = parse_sexpr(src)?;
    let Some(items) = root.as_list() else {
        return Err("expected root S-Expression list in .kicad_sch".to_string());
    };
    if items.first().and_then(SExpr::as_atom) != Some("kicad_sch") {
        return Err("expected '(kicad_sch ...)' root element".to_string());
    }

    let mut title = "Imported KiCad Schematic".to_string();
    if let Some(tb) = root.find_child("title_block") {
        for item in tb.iter().skip(1) {
            if item.tag() == Some("title")
                && let Some(t) = item.as_list().and_then(|l| l.get(1)).and_then(SExpr::as_atom)
                && !t.is_empty()
            {
                title = t.to_string();
            }
        }
    }

    // 1. Parse `lib_symbols` pin definitions
    let mut lib_pins: Vec<(String, Vec<LibPin>)> = Vec::new();
    if let Some(ls) = root.find_child("lib_symbols") {
        for sym in ls.iter().skip(1) {
            if sym.tag() == Some("symbol")
                && let Some(sl) = sym.as_list()
                && let Some(lib_id) = sl.get(1).and_then(SExpr::as_atom)
            {
                let mut pins = Vec::new();
                collect_lib_pins(sym, &mut pins);
                if let Some((_, existing)) = lib_pins.iter_mut().find(|(k, _)| k == lib_id) {
                    *existing = pins;
                } else {
                    lib_pins.push((lib_id.to_string(), pins));
                }
            }
        }
    }

    // 2. Collect wires, junctions, labels, and component/power symbol instances
    let mut wires: Vec<((f64, f64), (f64, f64))> = Vec::new();
    let mut junctions: Vec<(f64, f64)> = Vec::new();
    let mut labels: Vec<(String, f64, f64, bool)> = Vec::new();
    let mut parts: Vec<ImportedPart> = Vec::new();

    struct PlacedPin {
        part_idx: usize,
        pin_name: String,
        x: f64,
        y: f64,
    }
    let mut placed_pins: Vec<PlacedPin> = Vec::new();

    for child in items.iter().skip(1) {
        let Some(tag) = child.tag() else {
            continue;
        };
        let Some(cl) = child.as_list() else {
            continue;
        };
        match tag {
            "wire" => {
                if let Some(pts) = child.find_child("pts") {
                    let mut poly = Vec::new();
                    for p in pts.iter().skip(1) {
                        if p.tag() == Some("xy")
                            && let Some(pl) = p.as_list()
                            && let (Some(x), Some(y)) = (parse_f64_item(pl, 1), parse_f64_item(pl, 2))
                        {
                            poly.push((x, y));
                        }
                    }
                    for seg in poly.windows(2) {
                        wires.push((seg[0], seg[1]));
                    }
                }
            }
            "junction" => {
                if let Some(at) = child.find_child("at")
                    && let (Some(x), Some(y)) = (parse_f64_item(at, 1), parse_f64_item(at, 2))
                {
                    junctions.push((x, y));
                }
            }
            "label" | "global_label" | "hierarchical_label" => {
                let name = cl.get(1).and_then(SExpr::as_atom).unwrap_or("").to_string();
                if !name.is_empty()
                    && let Some(at) = child.find_child("at")
                    && let (Some(x), Some(y)) = (parse_f64_item(at, 1), parse_f64_item(at, 2))
                {
                    labels.push((name, x, y, tag != "label"));
                }
            }
            "symbol" => {
                let lib_id = child
                    .find_child("lib_id")
                    .and_then(|l| l.get(1))
                    .and_then(SExpr::as_atom)
                    .unwrap_or("")
                    .to_string();
                let (sx, sy, rot) = child
                    .find_child("at")
                    .map(|at| {
                        (
                            parse_f64_item(at, 1).unwrap_or(0.0),
                            parse_f64_item(at, 2).unwrap_or(0.0),
                            parse_f64_item(at, 3).unwrap_or(0.0),
                        )
                    })
                    .unwrap_or((0.0, 0.0, 0.0));
                let mirror = child
                    .find_child("mirror")
                    .and_then(|m| m.get(1))
                    .and_then(SExpr::as_atom);

                let reference = extract_property(child, "Reference").unwrap_or_default();
                let value = extract_property(child, "Value").unwrap_or_default();
                let footprint = extract_property(child, "Footprint").unwrap_or_default();

                // KiCad power symbols (e.g. `power:GND`, `#PWR01`) act as global net labels at their pin
                let is_power = lib_id.to_ascii_lowercase().starts_with("power:")
                    || reference.starts_with('#');
                if is_power {
                    let net_name = if !value.is_empty() {
                        value
                    } else {
                        lib_id.split(':').next_back().unwrap_or("GND").to_string()
                    };
                    if let Some((_, lp)) = lib_pins.iter().find(|(k, _)| k == &lib_id)
                        && !lp.is_empty()
                    {
                        for p in lp {
                            let (wx, wy) = transform_lib_pin(sx, sy, rot, mirror, p.x, p.y);
                            labels.push((net_name.clone(), wx, wy, true));
                        }
                    } else {
                        labels.push((net_name, sx, sy, true));
                    }
                    continue;
                }

                let des = if reference.is_empty() {
                    format!("U{}", parts.len() + 1)
                } else {
                    sanitize_ident(&reference, &format!("U{}", parts.len() + 1))
                };
                let sym_pins = lib_pins
                    .iter()
                    .find(|(k, _)| k == &lib_id)
                    .map(|(_, v)| v.clone())
                    .unwrap_or_default();
                let kirch_type = infer_kirch_type(&lib_id, &footprint, &des, &value, sym_pins.len());
                let spec = lookup_component(&kirch_type)
                    .or_else(|| lookup_component("res_0603"))
                    .ok_or_else(|| format!("internal error: fallback component missing for '{des}'"))?;

                let part_idx = parts.len();
                parts.push(ImportedPart {
                    designator: des,
                    kirch_type: spec.type_name.clone(),
                    value: if value.is_empty() {
                        spec.type_name.clone()
                    } else {
                        value
                    },
                    lib_id,
                    footprint,
                    x_mm: sx,
                    y_mm: sy,
                    rot_deg: rot,
                });

                for (p_ord, lp) in sym_pins.iter().enumerate() {
                    let (wx, wy) = transform_lib_pin(sx, sy, rot, mirror, lp.x, lp.y);
                    let mapped_pin = map_pin_to_spec(&spec, &lp.number, &lp.name, p_ord);
                    placed_pins.push(PlacedPin {
                        part_idx,
                        pin_name: mapped_pin,
                        x: wx,
                        y: wy,
                    });
                }
            }
            _ => {}
        }
    }

    if parts.is_empty() {
        return Err("no component symbols found in .kicad_sch".to_string());
    }

    // 3. Union-Find geometric net extraction
    let w_cnt = wires.len();
    let p_cnt = placed_pins.len();
    let l_cnt = labels.len();
    let mut uf = UnionFind::new(w_cnt + p_cnt + l_cnt);
    let tol2 = CONN_TOL_MM * CONN_TOL_MM;

    // 3a. Wire-to-wire endpoint connections
    for i in 0..w_cnt {
        let (a0, a1) = wires[i];
        for (j, &(b0, b1)) in wires.iter().enumerate().skip(i + 1) {
            if dist2(a0.0, a0.1, b0.0, b0.1) <= tol2
                || dist2(a0.0, a0.1, b1.0, b1.1) <= tol2
                || dist2(a1.0, a1.1, b0.0, b0.1) <= tol2
                || dist2(a1.0, a1.1, b1.0, b1.1) <= tol2
            {
                uf.union(i, j);
            }
        }
    }

    // 3b. Explicit junctions unite all touching wires & pins
    for &(jx, jy) in &junctions {
        let mut first_w: Option<usize> = None;
        for (wi, &(a, b)) in wires.iter().enumerate() {
            if point_to_seg_dist(jx, jy, a.0, a.1, b.0, b.1) <= CONN_TOL_MM {
                if let Some(fw) = first_w {
                    uf.union(fw, wi);
                } else {
                    first_w = Some(wi);
                }
            }
        }
    }

    // 3c. Symbol pins -> touching wire endpoints (or segment interior ONLY when an explicit junction is present)
    for (pi, pin) in placed_pins.iter().enumerate() {
        let p_id = w_cnt + pi;
        let has_junction = junctions
            .iter()
            .any(|&(jx, jy)| dist2(pin.x, pin.y, jx, jy) <= tol2);
        for (wi, &(a, b)) in wires.iter().enumerate() {
            let at_endpoint =
                dist2(pin.x, pin.y, a.0, a.1) <= tol2 || dist2(pin.x, pin.y, b.0, b.1) <= tol2;
            if at_endpoint || (has_junction && point_to_seg_dist(pin.x, pin.y, a.0, a.1, b.0, b.1) <= CONN_TOL_MM) {
                uf.union(p_id, wi);
            }
        }
    }

    // 3d. Pin-to-pin direct abutment
    for i in 0..p_cnt {
        for j in (i + 1)..p_cnt {
            if dist2(placed_pins[i].x, placed_pins[i].y, placed_pins[j].x, placed_pins[j].y) <= tol2 {
                uf.union(w_cnt + i, w_cnt + j);
            }
        }
    }

    // 3e. Labels -> touching wires or pins
    for (li, (_, lx, ly, _)) in labels.iter().enumerate() {
        let l_id = w_cnt + p_cnt + li;
        for (wi, &(a, b)) in wires.iter().enumerate() {
            if point_to_seg_dist(*lx, *ly, a.0, a.1, b.0, b.1) <= CONN_TOL_MM {
                uf.union(l_id, wi);
            }
        }
        for (pi, pin) in placed_pins.iter().enumerate() {
            if dist2(*lx, *ly, pin.x, pin.y) <= tol2 {
                uf.union(l_id, w_cnt + pi);
            }
        }
    }

    // 3f. Same-name labels connect across the sheet (KiCad global + local net naming semantics)
    let mut name_first_label: BTreeMap<String, usize> = BTreeMap::new();
    for (li, (lname, _, _, _)) in labels.iter().enumerate() {
        let key = sanitize_ident(lname, "NET").to_ascii_uppercase();
        let l_id = w_cnt + p_cnt + li;
        if let Some(&first_id) = name_first_label.get(&key) {
            uf.union(first_id, l_id);
        } else {
            name_first_label.insert(key, l_id);
        }
    }

    // 4. Assemble deduplicated nets keyed by Union-Find root
    let mut root_labels: Vec<(usize, Vec<(String, bool)>)> = Vec::new();
    for (li, (lname, _, _, is_global)) in labels.iter().enumerate() {
        let r = uf.find(w_cnt + p_cnt + li);
        let item = (sanitize_ident(lname, "NET"), *is_global);
        if let Some((_, list)) = root_labels.iter_mut().find(|(k, _)| *k == r) {
            list.push(item);
        } else {
            root_labels.push((r, vec![item]));
        }
    }

    let mut root_pins: Vec<(usize, Vec<(String, String)>)> = Vec::new();
    for (pi, pin) in placed_pins.iter().enumerate() {
        let r = uf.find(w_cnt + pi);
        let item = (parts[pin.part_idx].designator.clone(), pin.pin_name.clone());
        if let Some((_, list)) = root_pins.iter_mut().find(|(k, _)| *k == r) {
            if !list.contains(&item) {
                list.push(item);
            }
        } else {
            root_pins.push((r, vec![item]));
        }
    }
    crate::math::compact_sort_by(&mut root_pins, |a, b| a.0.cmp(&b.0));

    let mut used_names: Vec<String> = Vec::new();
    let mut auto_idx = 1usize;
    let mut nets: Vec<ImportedNet> = Vec::new();

    for (root_id, mut conns) in root_pins {
        if conns.is_empty() {
            continue;
        }
        crate::math::compact_sort(&mut conns);
        // Skip isolated single-pin nodes with no label
        let attached_labels = root_labels
            .iter()
            .find(|(k, _)| *k == root_id)
            .map(|(_, v)| v);
        if conns.len() < 2 && attached_labels.is_none() {
            continue;
        }

        let chosen = if let Some(lbls) = attached_labels {
            // Prefer GND, then global labels, then first alphabetical label
            if let Some((g, _)) = lbls.iter().find(|(n, _)| n.eq_ignore_ascii_case("GND")) {
                g.clone()
            } else if let Some((g, _)) = lbls.iter().find(|(_, is_g)| *is_g) {
                g.clone()
            } else {
                lbls[0].0.clone()
            }
        } else {
            let mut candidate = format!("NET_{auto_idx}");
            while used_names.iter().any(|u| u.eq_ignore_ascii_case(&candidate)) {
                auto_idx += 1;
                candidate = format!("NET_{auto_idx}");
            }
            auto_idx += 1;
            candidate
        };

        let mut unique_name = chosen;
        let mut dup = 2usize;
        while used_names.iter().any(|u| u.eq_ignore_ascii_case(&unique_name)) {
            unique_name = format!("{unique_name}_{dup}");
            dup += 1;
        }
        used_names.push(unique_name.to_ascii_uppercase());

        nets.push(ImportedNet {
            name: unique_name,
            connections: conns,
        });
    }

    Ok(ImportedSchematic { title, parts, nets })
}

fn format_dsl_value(raw: &str) -> String {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return "\"VAL\"".to_string();
    }
    let clean_ident = trimmed
        .chars()
        .all(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '.' | '-'));
    if clean_ident {
        trimmed.to_string()
    } else {
        format!("\"{}\"", trimmed.replace('\\', "\\\\").replace('"', "\\\""))
    }
}

/// Convert an `ImportedSchematic` into clean, directly compilable `.kirch` DSL source text.
pub fn imported_schematic_to_dsl(sch: &ImportedSchematic) -> String {
    let mut s = String::with_capacity(2048);
    let _ = writeln!(s, "// Auto-imported from KiCad .kicad_sch by kirch v{}", env!("CARGO_PKG_VERSION"));
    let _ = writeln!(
        s,
        "board \"{}\" {{",
        sch.title.replace('\\', "\\\\").replace('"', "\\\"")
    );
    let _ = writeln!(s, "  size: 60mm x 40mm");
    let _ = writeln!(s, "  layers: 2");
    let _ = writeln!(s, "  mask: green");
    let _ = writeln!(s, "}}\n");

    let _ = writeln!(s, "parts {{");
    for p in &sch.parts {
        let _ = writeln!(
            s,
            "  {}: {} = {}",
            p.designator,
            p.kirch_type,
            format_dsl_value(&p.value)
        );
    }
    let _ = writeln!(s, "}}\n");

    let _ = writeln!(s, "nets {{");
    for n in &sch.nets {
        let pins_str: Vec<String> = n
            .connections
            .iter()
            .map(|(d, pin)| format!("{d}.{pin}"))
            .collect();
        let attr = if n.name.eq_ignore_ascii_case("GND") || n.name.eq_ignore_ascii_case("VSS") {
            " @pour"
        } else {
            ""
        };
        let _ = writeln!(s, "  {} {{ {} }}{}", n.name, pins_str.join(", "), attr);
    }
    let _ = writeln!(s, "}}");
    s
}

/// Parse a `.kicad_sch` string and emit both structured data and compilable `.kirch` DSL.
pub fn import_kicad_sch_to_dsl(src: &str) -> Result<(ImportedSchematic, String), String> {
    let sch = parse_kicad_sch(src)?;
    let dsl = imported_schematic_to_dsl(&sch);
    Ok((sch, dsl))
}

/// Load a `.kicad_sch` file from disk and convert it to compilable `.kirch` DSL.
pub fn load_kicad_sch_file(path: &Path) -> Result<(ImportedSchematic, String), String> {
    let src = fs::read_to_string(path)
        .map_err(|e| format!("failed to read KiCad schematic {}: {e}", path.display()))?;
    import_kicad_sch_to_dsl(&src)
}
