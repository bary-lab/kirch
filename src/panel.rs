//! Industrial Multi-Board PCB Panelizer (`kirch panel`):
//! Tiles any routed PCB into an `M x N` manufacturing panel with breakaway rails,
//! 4 corner 2.0mm NPTH tooling holes, 3 asymmetric optical fiducials (1.0mm ENIG + 2.0mm mask),
//! V-score cut lines, panelized RS-274X Gerbers, Excellon `.drl`, aggregated BOM/CPL, PNG, and `--fab-zip`.

use std::collections::BTreeMap;
use std::fmt::Write as FmtWrite;
use std::fs;
use std::path::{Path, PathBuf};

use crate::canvas::{Canvas, Color, TextAlign};
use crate::circuit::{Circuit, MaskColor};
use crate::export::{generate_excellon_drill, validate_excellon_syntax, validate_gerber_syntax};
use crate::library::{PadShape, PartKind};
use crate::pcb::{CopperLayer, PcbBoard};
use crate::zip::write_files_to_zip;

#[derive(Debug, Clone)]
pub struct PanelConfig {
    pub cols: usize,
    pub rows: usize,
    /// Breakaway rail width on panel edges (mm, default 5.0 mm).
    pub rail_mm: f64,
    /// Inter-board spacing gap (mm, default 0.0 mm for V-score panels).
    pub gap_mm: f64,
    /// Emit V-score mechanical cut lines along rail edges & inter-board seams.
    pub vscore: bool,
}

impl Default for PanelConfig {
    fn default() -> Self {
        Self {
            cols: 2,
            rows: 2,
            rail_mm: 5.0,
            gap_mm: 0.0,
            vscore: true,
        }
    }
}

#[derive(Debug, Clone)]
pub struct PanelGeometry {
    pub cols: usize,
    pub rows: usize,
    pub unit_w_mm: f64,
    pub unit_h_mm: f64,
    pub rail_mm: f64,
    pub gap_mm: f64,
    pub panel_w_mm: f64,
    pub panel_h_mm: f64,
    /// `(x, y)` origin (top-left of each tiled board inside the panel).
    pub tile_origins: Vec<(usize, usize, f64, f64)>,
    /// 4 corner NPTH tooling holes `(x, y, drill_mm)`.
    pub tooling_holes: Vec<(f64, f64, f64)>,
    /// 3 asymmetric optical fiducials `(x, y, pad_diam_mm, mask_diam_mm)`.
    pub fiducials: Vec<(f64, f64, f64, f64)>,
    /// V-score cut lines `(x0, y0, x1, y1)`.
    pub vscore_lines: Vec<(f64, f64, f64, f64)>,
}

#[derive(Debug, Clone)]
pub struct PanelManifest {
    pub geometry: PanelGeometry,
    pub out_dir: PathBuf,
    pub gerber_files: Vec<PathBuf>,
    pub drill_file: PathBuf,
    pub bom_file: PathBuf,
    pub cpl_file: PathBuf,
    pub preview_png: PathBuf,
    pub fab_zip: Option<PathBuf>,
}

/// Compute panel dimensions, tile origins, 4 corner tooling holes, 3 asymmetric fiducials, and V-score lines.
pub fn compute_panel_geometry(board: &PcbBoard, cfg: &PanelConfig) -> Result<PanelGeometry, String> {
    if cfg.cols == 0 || cfg.rows == 0 || cfg.cols > 20 || cfg.rows > 20 {
        return Err(format!(
            "invalid panel grid {}x{} (must be 1..=20)",
            cfg.cols, cfg.rows
        ));
    }
    let rail = cfg.rail_mm.clamp(0.0, 25.0);
    let gap = cfg.gap_mm.clamp(0.0, 10.0);
    let uw = board.width_mm;
    let uh = board.height_mm;
    let panel_w = (cfg.cols as f64) * uw + ((cfg.cols - 1) as f64) * gap + 2.0 * rail;
    let panel_h = (cfg.rows as f64) * uh + ((cfg.rows - 1) as f64) * gap + 2.0 * rail;

    let mut tile_origins = Vec::with_capacity(cfg.cols * cfg.rows);
    for r in 0..cfg.rows {
        for c in 0..cfg.cols {
            let ox = rail + (c as f64) * (uw + gap);
            let oy = rail + (r as f64) * (uh + gap);
            tile_origins.push((c, r, ox, oy));
        }
    }

    // 4 corner 2.0mm NPTH tooling holes centered on the breakaway rails
    let th_off = (rail * 0.5).max(2.0);
    let tooling_holes = if rail >= 2.5 {
        vec![
            (th_off, th_off, 2.0),
            (panel_w - th_off, th_off, 2.0),
            (th_off, panel_h - th_off, 2.0),
            (panel_w - th_off, panel_h - th_off, 2.0),
        ]
    } else {
        Vec::new()
    };

    // 3 asymmetric optical fiducials (1.0mm ENIG pad + 2.0mm soldermask opening) for rotation-proof SMT alignment
    let fiducials = if rail >= 2.5 {
        let fy_top = rail * 0.5;
        let fy_bot = panel_h - rail * 0.5;
        let fx_left = (rail + 3.5).min(panel_w * 0.35);
        let fx_right = (panel_w - rail - 3.5).max(panel_w * 0.65);
        let fx_bot_asym = (rail + 7.5).min(panel_w * 0.45);
        vec![
            (fx_left, fy_top, 1.0, 2.0),
            (fx_right, fy_top, 1.0, 2.0),
            (fx_bot_asym, fy_bot, 1.0, 2.0),
        ]
    } else {
        Vec::new()
    };

    // V-score lines along rail-to-board edges and every internal seam between tiled boards
    let mut vscore_lines = Vec::new();
    if cfg.vscore {
        if rail > 0.0 {
            vscore_lines.push((0.0, rail, panel_w, rail));
            vscore_lines.push((0.0, panel_h - rail, panel_w, panel_h - rail));
            vscore_lines.push((rail, 0.0, rail, panel_h));
            vscore_lines.push((panel_w - rail, 0.0, panel_w - rail, panel_h));
        }
        for c in 1..cfg.cols {
            let x = rail + (c as f64) * uw + ((c as f64) - 0.5) * gap;
            vscore_lines.push((x, 0.0, x, panel_h));
        }
        for r in 1..cfg.rows {
            let y = rail + (r as f64) * uh + ((r as f64) - 0.5) * gap;
            vscore_lines.push((0.0, y, panel_w, y));
        }
    }

    Ok(PanelGeometry {
        cols: cfg.cols,
        rows: cfg.rows,
        unit_w_mm: uw,
        unit_h_mm: uh,
        rail_mm: rail,
        gap_mm: gap,
        panel_w_mm: panel_w,
        panel_h_mm: panel_h,
        tile_origins,
        tooling_holes,
        fiducials,
        vscore_lines,
    })
}

#[inline]
fn nm_coord(v_mm: f64) -> i64 {
    (v_mm * 1_000_000.0).round() as i64
}

fn gerber_hdr(function: &str, title: &str) -> String {
    let mut s = String::new();
    let _ = writeln!(s, "G04 Generated by kirch v{} Panelizer*", env!("CARGO_PKG_VERSION"));
    let _ = writeln!(s, "G04 Panel: {}*", title.replace('*', ""));
    let _ = writeln!(s, "%TF.GenerationSoftware,kirch,kirch,{}*%", env!("CARGO_PKG_VERSION"));
    let _ = writeln!(s, "%TF.FileFunction,{function}*%");
    let _ = writeln!(s, "%FSLAX46Y46*%");
    let _ = writeln!(s, "%MOMM*%");
    let _ = writeln!(s, "%LPD*%");
    s
}

#[derive(Clone, PartialEq, Eq, PartialOrd, Ord)]
enum ApKey {
    Circle(i64),
    Rect(i64, i64),
}

struct ApTbl {
    map: BTreeMap<ApKey, usize>,
    defs: Vec<(usize, ApKey)>,
    next: usize,
}

impl ApTbl {
    fn new() -> Self {
        Self { map: BTreeMap::new(), defs: Vec::new(), next: 10 }
    }
    fn circle(&mut self, d: f64) -> usize {
        self.add(ApKey::Circle((d * 1_000_000.0).round() as i64))
    }
    fn rect(&mut self, w: f64, h: f64) -> usize {
        self.add(ApKey::Rect((w * 1_000_000.0).round() as i64, (h * 1_000_000.0).round() as i64))
    }
    fn add(&mut self, k: ApKey) -> usize {
        if let Some(&id) = self.map.get(&k) {
            return id;
        }
        let id = self.next;
        self.next += 1;
        self.map.insert(k.clone(), id);
        self.defs.push((id, k));
        id
    }
    fn write(&self, out: &mut String) {
        for (id, k) in &self.defs {
            match k {
                ApKey::Circle(nm) => {
                    let _ = writeln!(out, "%ADD{id}C,{:.6}*%", (*nm as f64) * 1e-6);
                }
                ApKey::Rect(w, h) => {
                    let _ = writeln!(out, "%ADD{id}R,{:.6}X{:.6}*%", (*w as f64) * 1e-6, (*h as f64) * 1e-6);
                }
            }
        }
    }
}

fn build_panel_copper_gerber(
    circuit: &Circuit,
    board: &PcbBoard,
    geom: &PanelGeometry,
    layer: CopperLayer,
    fn_attr: &str,
) -> String {
    let mut ap = ApTbl::new();
    let mut body = String::with_capacity(16384);
    let mut cur: Option<usize> = None;
    let fy = |y: f64| geom.panel_h_mm - y;

    for &(_, _, ox, oy) in &geom.tile_origins {
        // Pour run-length polygons + thermal spokes
        if let Some(pour) = board.pours.iter().find(|p| p.layer == layer) {
            let res = pour.resolution_mm;
            for row in 0..pour.rows {
                let mut col = 0usize;
                while col < pour.cols {
                    if !pour.cells[row * pour.cols + col] {
                        col += 1;
                        continue;
                    }
                    let c0 = col;
                    while col < pour.cols && pour.cells[row * pour.cols + col] {
                        col += 1;
                    }
                    let x0 = nm_coord(ox + c0 as f64 * res);
                    let x1 = nm_coord(ox + col as f64 * res);
                    let yt = nm_coord(fy(oy + row as f64 * res));
                    let yb = nm_coord(fy(oy + (row + 1) as f64 * res));
                    let _ = writeln!(body, "G36*\nX{x0}Y{yb}D02*\nX{x1}Y{yb}D01*\nX{x1}Y{yt}D01*\nX{x0}Y{yt}D01*\nX{x0}Y{yb}D01*\nG37*");
                }
            }
            for sp in &pour.thermal_spokes {
                let aid = ap.circle(sp.width);
                if cur != Some(aid) {
                    let _ = writeln!(body, "D{aid}*");
                    cur = Some(aid);
                }
                let _ = writeln!(body, "X{}Y{}D02*\nX{}Y{}D01*", nm_coord(ox + sp.x0), nm_coord(fy(oy + sp.y0)), nm_coord(ox + sp.x1), nm_coord(fy(oy + sp.y1)));
            }
        }
        // Teardrops
        for td in &board.teardrops {
            if td.layer != layer {
                continue;
            }
            let _ = writeln!(body, "G36*");
            let _ = writeln!(body, "X{}Y{}D02*", nm_coord(ox + td.pts[0].0), nm_coord(fy(oy + td.pts[0].1)));
            for &(px, py) in td.pts.iter().skip(1) {
                let _ = writeln!(body, "X{}Y{}D01*", nm_coord(ox + px), nm_coord(fy(oy + py)));
            }
            let _ = writeln!(body, "X{}Y{}D01*\nG37*", nm_coord(ox + td.pts[0].0), nm_coord(fy(oy + td.pts[0].1)));
        }
        // Traces
        for tr in &board.traces {
            if tr.layer != layer {
                continue;
            }
            let aid = ap.circle(tr.width);
            if cur != Some(aid) {
                let _ = writeln!(body, "D{aid}*");
                cur = Some(aid);
            }
            let _ = writeln!(body, "X{}Y{}D02*\nX{}Y{}D01*", nm_coord(ox + tr.x0), nm_coord(fy(oy + tr.y0)), nm_coord(ox + tr.x1), nm_coord(fy(oy + tr.y1)));
        }
        // Vias
        for v in &board.vias {
            let aid = ap.circle(v.size);
            if cur != Some(aid) {
                let _ = writeln!(body, "D{aid}*");
                cur = Some(aid);
            }
            let _ = writeln!(body, "X{}Y{}D03*", nm_coord(ox + v.x), nm_coord(fy(oy + v.y)));
        }
        // Pads
        for pad in &board.pads {
            if !pad.on_layer(layer) {
                continue;
            }
            let aid = match pad.shape {
                PadShape::Circle => ap.circle(pad.w.max(pad.h)),
                _ => ap.rect(pad.w, pad.h),
            };
            if cur != Some(aid) {
                let _ = writeln!(body, "D{aid}*");
                cur = Some(aid);
            }
            let _ = writeln!(body, "X{}Y{}D03*", nm_coord(ox + pad.x), nm_coord(fy(oy + pad.y)));
        }
    }

    // Panel optical fiducial pads on top copper (F.Cu)
    if layer == CopperLayer::FCu {
        for &(fx, f_y, pad_d, _) in &geom.fiducials {
            let aid = ap.circle(pad_d);
            if cur != Some(aid) {
                let _ = writeln!(body, "D{aid}*");
                cur = Some(aid);
            }
            let _ = writeln!(body, "X{}Y{}D03*", nm_coord(fx), nm_coord(fy(f_y)));
        }
    }

    let mut out = gerber_hdr(fn_attr, &format!("{} {}x{} Panel", circuit.board.name, geom.cols, geom.rows));
    ap.write(&mut out);
    out.push_str("G01*\n");
    out.push_str(&body);
    out.push_str("M02*\n");
    out
}

fn build_panel_mask_gerber(
    circuit: &Circuit,
    board: &PcbBoard,
    geom: &PanelGeometry,
    layer: CopperLayer,
    fn_attr: &str,
) -> String {
    let mut ap = ApTbl::new();
    let mut body = String::new();
    let mut cur = None;
    let expand = 0.10;
    let fy = |y: f64| geom.panel_h_mm - y;

    for &(_, _, ox, oy) in &geom.tile_origins {
        for pad in &board.pads {
            if !pad.on_layer(layer) {
                continue;
            }
            let aid = match pad.shape {
                PadShape::Circle => ap.circle(pad.w.max(pad.h) + expand),
                _ => ap.rect(pad.w + expand, pad.h + expand),
            };
            if cur != Some(aid) {
                let _ = writeln!(body, "D{aid}*");
                cur = Some(aid);
            }
            let _ = writeln!(body, "X{}Y{}D03*", nm_coord(ox + pad.x), nm_coord(fy(oy + pad.y)));
        }
    }

    if layer == CopperLayer::FCu {
        for &(fx, f_y, _, mask_d) in &geom.fiducials {
            let aid = ap.circle(mask_d);
            if cur != Some(aid) {
                let _ = writeln!(body, "D{aid}*");
                cur = Some(aid);
            }
            let _ = writeln!(body, "X{}Y{}D03*", nm_coord(fx), nm_coord(fy(f_y)));
        }
    }

    let mut out = gerber_hdr(fn_attr, &circuit.board.name);
    ap.write(&mut out);
    out.push_str("G01*\n");
    out.push_str(&body);
    out.push_str("M02*\n");
    out
}

fn build_panel_silk_gerber(circuit: &Circuit, board: &PcbBoard, geom: &PanelGeometry) -> String {
    let mut ap = ApTbl::new();
    let line_ap = ap.circle(0.15);
    let mut body = format!("D{line_ap}*\n");
    let fy = |y: f64| geom.panel_h_mm - y;
    let mut emit = |x0: f64, y0: f64, x1: f64, y1: f64| {
        let _ = writeln!(body, "X{}Y{}D02*\nX{}Y{}D01*", nm_coord(x0), nm_coord(fy(y0)), nm_coord(x1), nm_coord(fy(y1)));
    };
    for &(_, _, ox, oy) in &geom.tile_origins {
        for pl in &board.placements {
            let br = pl.body_rect(circuit);
            emit(ox + br.min_x, oy + br.min_y, ox + br.max_x, oy + br.min_y);
            emit(ox + br.max_x, oy + br.min_y, ox + br.max_x, oy + br.max_y);
            emit(ox + br.max_x, oy + br.max_y, ox + br.min_x, oy + br.max_y);
            emit(ox + br.min_x, oy + br.max_y, ox + br.min_x, oy + br.min_y);
        }
    }
    let mut out = gerber_hdr("Legend,Top", &circuit.board.name);
    ap.write(&mut out);
    out.push_str("G01*\n");
    out.push_str(&body);
    out.push_str("M02*\n");
    out
}

fn build_panel_outline_gerber(circuit: &Circuit, geom: &PanelGeometry) -> String {
    let mut ap = ApTbl::new();
    let edge_ap = ap.circle(0.10);
    let mut out = gerber_hdr("Profile,NP", &circuit.board.name);
    ap.write(&mut out);
    out.push_str("G01*\n");
    let _ = writeln!(out, "D{edge_ap}*");
    let w = nm_coord(geom.panel_w_mm);
    let h = nm_coord(geom.panel_h_mm);
    let _ = writeln!(out, "X0Y0D02*\nX{w}Y0D01*\nX{w}Y{h}D01*\nX0Y{h}D01*\nX0Y0D01*");
    // Emit V-score lines on outline/mechanical layer as well so fabs immediately see cut lines
    for &(x0, y0, x1, y1) in &geom.vscore_lines {
        let _ = writeln!(
            out,
            "X{}Y{}D02*\nX{}Y{}D01*",
            nm_coord(x0),
            nm_coord(geom.panel_h_mm - y0),
            nm_coord(x1),
            nm_coord(geom.panel_h_mm - y1)
        );
    }
    out.push_str("M02*\n");
    out
}

fn build_panel_drill(board: &PcbBoard, geom: &PanelGeometry) -> String {
    // Build a synthetic tiled board with all vias, THT pads, and 4 corner 2.0mm NPTH tooling holes
    let mut tiled = board.clone();
    tiled.width_mm = geom.panel_w_mm;
    tiled.height_mm = geom.panel_h_mm;
    tiled.vias.clear();
    tiled.pads.clear();
    for &(_, _, ox, oy) in &geom.tile_origins {
        for v in &board.vias {
            let mut cv = v.clone();
            cv.x += ox;
            cv.y += oy;
            tiled.vias.push(cv);
        }
        for p in &board.pads {
            if p.drill.is_some() {
                let mut cp = p.clone();
                cp.x += ox;
                cp.y += oy;
                tiled.pads.push(cp);
            }
        }
    }
    for &(hx, hy, hd) in &geom.tooling_holes {
        tiled.vias.push(crate::pcb::Via {
            net_idx: 0,
            x: hx,
            y: hy,
            size: hd,
            drill: hd,
        });
    }
    generate_excellon_drill(&tiled)
}

fn build_panel_bom_csv(circuit: &Circuit, geom: &PanelGeometry) -> String {
    let mult = geom.cols * geom.rows;
    let mut groups: BTreeMap<(String, String, String), Vec<String>> = BTreeMap::new();
    for p in &circuit.parts {
        let key = (
            p.value_str.clone(),
            p.spec.footprint_name.clone(),
            p.spec.type_name.clone(),
        );
        for &(c, r, _, _) in &geom.tile_origins {
            groups
                .entry(key.clone())
                .or_default()
                .push(format!("P{}_{}_{}", c + 1, r + 1, p.designator));
        }
    }
    let mut out = String::from("Comment,Designator,Footprint,Quantity,PartType,PanelUnits\n");
    for ((val, fp, ptype), mut refs) in groups {
        refs.sort();
        let _ = writeln!(
            out,
            "\"{}\",\"{}\",\"{}\",{},\"{}\",{}",
            val,
            refs.join(","),
            fp,
            refs.len(),
            ptype,
            mult
        );
    }
    out
}

fn build_panel_cpl_csv(circuit: &Circuit, board: &PcbBoard, geom: &PanelGeometry) -> String {
    let mut out = String::from("Designator,Val,Package,Mid X,Mid Y,Rotation,Layer\n");
    for &(c, r, ox, oy) in &geom.tile_origins {
        for pl in &board.placements {
            let p = &circuit.parts[pl.part_idx];
            let px = ox + pl.x;
            let py = geom.panel_h_mm - (oy + pl.y);
            let _ = writeln!(
                out,
                "P{}_{}_{},\"{}\",\"{}\",{:.4}mm,{:.4}mm,{:.1},top",
                c + 1,
                r + 1,
                p.designator,
                p.value_str,
                p.spec.footprint_name,
                px,
                py,
                pl.rot_deg
            );
        }
    }
    out
}

fn render_panel_preview_png(
    circuit: &Circuit,
    board: &PcbBoard,
    geom: &PanelGeometry,
    path: &Path,
) -> Result<(), String> {
    let img_w = 1600u32;
    let img_h = 1080u32;
    let mut c = Canvas::new(img_w, img_h, Color::rgb(16, 20, 27));

    c.fill_rect(0.0, 0.0, img_w as f32, 62.0, Color::rgb(11, 15, 22));
    c.draw_line(0.0, 62.0, img_w as f32, 62.0, 1.5, Color::rgb(42, 54, 72));
    c.fill_rounded_rect(22.0, 15.0, 170.0, 32.0, 6.0, Color::rgb(28, 96, 138));
    c.draw_text("KIRCH PANEL", 107.0, 24.0, 13.5, 1.6, Color::rgb(245, 248, 252), TextAlign::Center);
    c.draw_text(
        &format!(
            "{}  —  {}x{} Panel ({:.1}x{:.1}mm, rail {:.1}mm, {} tooling, {} fiducials)",
            circuit.board.name,
            geom.cols,
            geom.rows,
            geom.panel_w_mm,
            geom.panel_h_mm,
            geom.rail_mm,
            geom.tooling_holes.len(),
            geom.fiducials.len()
        ),
        210.0,
        22.0,
        15.0,
        1.4,
        Color::rgb(232, 238, 246),
        TextAlign::Left,
    );

    let margin_x = 90.0_f64;
    let margin_top = 96.0_f64;
    let margin_bot = 74.0_f64;
    let avail_w = (img_w as f64) - margin_x * 2.0;
    let avail_h = (img_h as f64) - margin_top - margin_bot;
    let scale = (avail_w / geom.panel_w_mm).min(avail_h / geom.panel_h_mm);
    let dw = (geom.panel_w_mm * scale) as f32;
    let dh = (geom.panel_h_mm * scale) as f32;
    let ox = (((img_w as f64) - dw as f64) * 0.5) as f32;
    let oy = (margin_top + (avail_h - dh as f64) * 0.5) as f32;
    let sc = scale as f32;
    let tx = |x: f64| ox + (x * scale) as f32;
    let ty = |y: f64| oy + (y * scale) as f32;

    let (sub_col, pour_col, tr_col) = match circuit.board.mask {
        MaskColor::Green => (Color::rgb(13, 66, 36), Color::rgb(23, 102, 56), Color::rgb(46, 168, 92)),
        MaskColor::Black => (Color::rgb(20, 23, 28), Color::rgb(34, 40, 48), Color::rgb(64, 74, 88)),
        MaskColor::Blue => (Color::rgb(15, 42, 84), Color::rgb(24, 68, 128), Color::rgb(48, 118, 198)),
        MaskColor::Red => (Color::rgb(96, 20, 22), Color::rgb(138, 30, 34), Color::rgb(198, 56, 54)),
        MaskColor::White => (Color::rgb(220, 224, 230), Color::rgb(204, 210, 218), Color::rgb(178, 188, 200)),
    };
    let gold = Color::rgb(228, 188, 68);
    let drill = Color::rgb(12, 15, 20);

    // Panel substrate
    c.fill_rounded_rect(ox, oy, dw, dh, 0.8 * sc, sub_col);
    c.stroke_rounded_rect(ox, oy, dw, dh, 0.8 * sc, 2.0, Color::rgb(186, 178, 128));

    // Tiled boards
    for &(_, _, tox, toy) in &geom.tile_origins {
        c.fill_rect(
            tx(tox + 0.5),
            ty(toy + 0.5),
            ((geom.unit_w_mm - 1.0) * scale) as f32,
            ((geom.unit_h_mm - 1.0) * scale) as f32,
            pour_col,
        );
        for tr in &board.traces {
            if tr.layer == CopperLayer::FCu {
                c.draw_line(
                    tx(tox + tr.x0),
                    ty(toy + tr.y0),
                    tx(tox + tr.x1),
                    ty(toy + tr.y1),
                    ((tr.width as f32) * sc).max(1.2),
                    tr_col,
                );
            }
        }
        for pad in &board.pads {
            if !pad.on_layer(CopperLayer::FCu) {
                continue;
            }
            let px = tx(tox + pad.x);
            let py = ty(toy + pad.y);
            let pw = ((pad.w as f32) * sc).max(1.5);
            let ph = ((pad.h as f32) * sc).max(1.5);
            c.fill_rect(px - pw * 0.5, py - ph * 0.5, pw, ph, gold);
            if let Some(d) = pad.drill {
                c.fill_circle(px, py, ((d * 0.5) as f32 * sc).max(1.0), drill);
            }
        }
        for pl in &board.placements {
            let br = pl.body_rect(circuit);
            if circuit.parts[pl.part_idx].spec.kind.is_ic_or_module()
                || matches!(circuit.parts[pl.part_idx].spec.kind, PartKind::Connector)
            {
                c.stroke_rect(
                    tx(tox + br.min_x),
                    ty(toy + br.min_y),
                    (br.width() as f32) * sc,
                    (br.height() as f32) * sc,
                    1.0,
                    Color::rgba(242, 246, 250, 190),
                );
            }
        }
    }

    // 4 corner 2.0mm NPTH tooling holes
    for &(hx, hy, hd) in &geom.tooling_holes {
        c.fill_circle(tx(hx), ty(hy), (hd * 0.5) as f32 * sc, drill);
        c.stroke_circle(tx(hx), ty(hy), (hd * 0.5) as f32 * sc, 1.5, Color::rgb(196, 188, 138));
    }

    // 3 asymmetric optical fiducials (2.0mm mask opening + 1.0mm ENIG pad)
    for &(fx, f_y, pd, md) in &geom.fiducials {
        c.fill_circle(tx(fx), ty(f_y), (md * 0.5) as f32 * sc, sub_col);
        c.stroke_circle(tx(fx), ty(f_y), (md * 0.5) as f32 * sc, 1.2, Color::rgb(240, 210, 110));
        c.fill_circle(tx(fx), ty(f_y), (pd * 0.5) as f32 * sc, gold);
    }

    // V-score cut lines
    for &(x0, y0, x1, y1) in &geom.vscore_lines {
        c.draw_dashed_line(
            tx(x0),
            ty(y0),
            tx(x1),
            ty(y1),
            1.6,
            8.0,
            5.0,
            Color::rgba(56, 224, 248, 220),
        );
    }

    c.save_png(path)
}

/// Panelize a routed PCB and export full fab-ready Gerbers, Excellon `.drl`, BOM, CPL, PNG, and optional ZIP.
pub fn export_panel_manufacturing(
    circuit: &Circuit,
    board: &PcbBoard,
    cfg: &PanelConfig,
    out_dir: &Path,
    emit_fab_zip: bool,
) -> Result<PanelManifest, String> {
    let geom = compute_panel_geometry(board, cfg)?;
    let gerber_dir = out_dir.join("gerber");
    fs::create_dir_all(&gerber_dir).map_err(|e| format!("create panel gerber dir: {e}"))?;

    let mut slug = String::new();
    for ch in circuit.board.name.chars() {
        if ch.is_ascii_alphanumeric() {
            slug.push(ch.to_ascii_lowercase());
        } else if (ch == ' ' || ch == '-' || ch == '_') && !slug.ends_with('_') {
            slug.push('_');
        }
    }
    let slug = slug.trim_matches('_');
    let slug = if slug.is_empty() { "panel" } else { slug };
    let prefix = format!("{slug}_panel_{}x{}", geom.cols, geom.rows);

    let mut gerber_files = Vec::new();
    for layer in CopperLayer::stackup(board.layers) {
        let fn_attr = match layer {
            CopperLayer::FCu => "Copper,L1,Top",
            CopperLayer::BCu => if board.layers >= 4 { "Copper,L4,Bot" } else { "Copper,L2,Bot" },
            CopperLayer::In1Cu => "Copper,L2,Inr",
            CopperLayer::In2Cu => "Copper,L3,Inr",
        };
        let txt = build_panel_copper_gerber(circuit, board, &geom, layer, fn_attr);
        validate_gerber_syntax(&txt)?;
        let p = gerber_dir.join(format!("{prefix}-{}.{}", layer.kicad_name(), layer.gerber_ext()));
        fs::write(&p, txt).map_err(|e| format!("write {}: {e}", p.display()))?;
        gerber_files.push(p);
    }

    for (layer, name, ext, attr) in [
        (CopperLayer::FCu, "F.Mask", "gts", "Soldermask,Top"),
        (CopperLayer::BCu, "B.Mask", "gbs", "Soldermask,Bot"),
    ] {
        let txt = build_panel_mask_gerber(circuit, board, &geom, layer, attr);
        validate_gerber_syntax(&txt)?;
        let p = gerber_dir.join(format!("{prefix}-{name}.{ext}"));
        fs::write(&p, txt).map_err(|e| format!("write {}: {e}", p.display()))?;
        gerber_files.push(p);
    }

    {
        let txt = build_panel_silk_gerber(circuit, board, &geom);
        validate_gerber_syntax(&txt)?;
        let p = gerber_dir.join(format!("{prefix}-F.SilkS.gto"));
        fs::write(&p, txt).map_err(|e| format!("write {}: {e}", p.display()))?;
        gerber_files.push(p);
    }

    {
        let txt = build_panel_outline_gerber(circuit, &geom);
        validate_gerber_syntax(&txt)?;
        let p = gerber_dir.join(format!("{prefix}-Edge.Cuts.gm1"));
        fs::write(&p, txt).map_err(|e| format!("write {}: {e}", p.display()))?;
        gerber_files.push(p);
    }

    let drill_txt = build_panel_drill(board, &geom);
    validate_excellon_syntax(&drill_txt)?;
    let drill_file = gerber_dir.join(format!("{prefix}-PTH.drl"));
    fs::write(&drill_file, drill_txt).map_err(|e| format!("write panel drill: {e}"))?;

    let bom_file = out_dir.join(format!("{prefix}-BOM.csv"));
    fs::write(&bom_file, build_panel_bom_csv(circuit, &geom))
        .map_err(|e| format!("write panel BOM: {e}"))?;

    let cpl_file = out_dir.join(format!("{prefix}-CPL.csv"));
    fs::write(&cpl_file, build_panel_cpl_csv(circuit, board, &geom))
        .map_err(|e| format!("write panel CPL: {e}"))?;

    let preview_png = out_dir.join("panel_top.png");
    render_panel_preview_png(circuit, board, &geom, &preview_png)?;

    let fab_zip = if emit_fab_zip {
        let mut zfiles: Vec<&Path> = gerber_files.iter().map(PathBuf::as_path).collect();
        zfiles.push(drill_file.as_path());
        let zp = out_dir.join("panel_fab_gerber.zip");
        write_files_to_zip(&zfiles, &zp)?;
        Some(zp)
    } else {
        None
    };

    Ok(PanelManifest {
        geometry: geom,
        out_dir: out_dir.to_path_buf(),
        gerber_files,
        drill_file,
        bom_file,
        cpl_file,
        preview_png,
        fab_zip,
    })
}
