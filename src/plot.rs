//! Professional oscilloscope-style multi-channel Transient, dual-pane AC Bode, and DC Sweep PNG renderer.

use std::path::Path;

use crate::canvas::{Canvas, Color, TextAlign};
use crate::math::format_eng;
use crate::spice::{
    AcResult, DcSweepResult, EyeDiagramResult, FftResult, MonteCarloResult, NoiseResult, PdnResult,
    SParamResult, TransientResult,
};

const BG_OUTER: Color = Color::rgb(10, 15, 24);
const BG_PLOT: Color = Color::rgb(15, 22, 36);
const BG_CARD: Color = Color::rgb(18, 28, 44);
const BORDER_COL: Color = Color::rgb(42, 62, 92);
const GRID_MAJOR: Color = Color::rgb(31, 46, 70);
const GRID_MINOR: Color = Color::rgb(20, 31, 48);
const ZERO_LINE: Color = Color::rgb(58, 84, 118);
const TEXT_PRIMARY: Color = Color::rgb(232, 240, 250);
const TEXT_MUTED: Color = Color::rgb(148, 168, 196);

const CH_COLORS: [Color; 6] = [
    Color::rgb(255, 213, 79),  // CH1: Yellow
    Color::rgb(41, 182, 246),  // CH2: Cyan
    Color::rgb(102, 187, 106), // CH3: Green
    Color::rgb(255, 112, 67),  // CH4: Coral
    Color::rgb(186, 104, 200), // CH5: Violet
    Color::rgb(255, 241, 118), // CH6: Lime-Yellow
];

/// Compute human-friendly nice tick interval (1, 2, 2.5, 5 * 10^k) and rounded min/max bounds.
#[inline(never)]
fn nice_bounds(min_val: f64, max_val: f64, target_ticks: usize) -> (f64, f64, f64) {
    let mut lo = min_val;
    let mut hi = max_val;
    if !lo.is_finite() || !hi.is_finite() {
        return (-1.0, 1.0, 0.5);
    }
    if (hi - lo).abs() < 1e-9 {
        let pad = lo.abs().max(1.0) * 0.25;
        lo -= pad;
        hi += pad;
    } else {
        let pad = (hi - lo) * 0.08;
        lo -= pad;
        hi += pad;
    }
    let range = hi - lo;
    let rough = range / (target_ticks.max(2) as f64);
    let mag = 10.0_f64.powf(rough.log10().floor());
    let norm = rough / mag;
    let step_norm = if norm <= 1.0 {
        1.0
    } else if norm <= 2.0 {
        2.0
    } else if norm <= 2.5 {
        2.5
    } else if norm <= 5.0 {
        5.0
    } else {
        10.0
    };
    let step = step_norm * mag;
    let nice_lo = (lo / step).floor() * step;
    let nice_hi = (hi / step).ceil() * step;
    (nice_lo, nice_hi, step)
}

#[inline(never)]
fn format_tick(val: f64, unit: &str) -> String {
    if val.abs() < 1e-12 {
        return format!("0{unit}");
    }
    if unit == "dB" || unit == "dBV" || unit == "°" {
        if (val - val.round()).abs() < 1e-4 {
            format!("{:.0}{unit}", val)
        } else {
            format!("{:.1}{unit}", val)
        }
    } else {
        format_eng(val, unit)
    }
}

fn format_scope_v(val: f64) -> String {
    if !val.is_finite() || val.abs() < 1e-4 {
        "0V".to_string()
    } else {
        format_eng(val, "V")
    }
}

#[inline(never)]
fn draw_plot_header(
    c: &mut Canvas,
    w: u32,
    tag: &str,
    tag_col: Color,
    title: &str,
    right_badge: Option<(&str, Color)>,
) {
    c.fill_rect(0.0, 0.0, w as f32, 62.0, BG_CARD);
    c.draw_line(0.0, 62.0, w as f32, 62.0, 1.5, BORDER_COL);
    c.fill_rounded_rect(22.0, 16.0, 172.0, 30.0, 6.0, tag_col);
    c.draw_text(tag, 108.0, 24.0, 13.5, 1.8, TEXT_PRIMARY, TextAlign::Center);
    c.draw_text(title, 210.0, 22.0, 16.0, 1.6, TEXT_PRIMARY, TextAlign::Left);
    if let Some((badge, bcol)) = right_badge {
        let bw = Canvas::measure_text(badge, 12.0) + 26.0;
        let bx = (w as f32) - bw - 24.0;
        c.fill_rounded_rect(bx, 16.0, bw, 30.0, 6.0, BG_PLOT);
        c.stroke_rounded_rect(bx, 16.0, bw, 30.0, 6.0, 1.2, bcol);
        c.draw_text(badge, bx + bw * 0.5, 24.0, 12.0, 1.4, bcol, TextAlign::Center);
    }
}

#[inline(never)]
fn draw_plot_box(c: &mut Canvas, px: f32, py: f32, pw: f32, ph: f32) {
    c.fill_rounded_rect(px, py, pw, ph, 6.0, BG_PLOT);
    c.stroke_rounded_rect(px, py, pw, ph, 6.0, 1.5, BORDER_COL);
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn draw_log_x_grid(
    c: &mut Canvas,
    px: f32,
    pw: f32,
    panes: &[(f32, f32)],
    log_f0: f64,
    log_f1: f64,
    label_y: f32,
) {
    let span = (log_f1 - log_f0).max(1e-9);
    for dec in (log_f0.floor() as i32)..=(log_f1.ceil() as i32) {
        let base = 10.0_f64.powi(dec);
        for m in 1..=9 {
            let f = base * (m as f64);
            let lf = f.log10();
            if lf < log_f0 - 1e-6 || lf > log_f1 + 1e-6 {
                continue;
            }
            let sx = px + (((lf - log_f0) / span) as f32) * pw;
            let col = if m == 1 { GRID_MAJOR } else { GRID_MINOR };
            for &(py, ph) in panes {
                c.draw_line(sx, py + 1.0, sx, py + ph - 1.0, 1.0, col);
            }
            if m == 1 {
                c.draw_text(&format_eng(f, "Hz"), sx, label_y, 12.0, 1.3, TEXT_MUTED, TextAlign::Center);
            }
        }
    }
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn draw_log_y_grid(
    c: &mut Canvas,
    px: f32,
    py: f32,
    pw: f32,
    ph: f32,
    ly_lo: f64,
    ly_hi: f64,
    unit: &str,
) {
    let span = (ly_hi - ly_lo).max(1e-6);
    for dec in (ly_lo as i32)..=(ly_hi as i32) {
        let v = 10.0_f64.powi(dec);
        let sy = py + ph - (((dec as f64 - ly_lo) / span) as f32) * ph;
        c.draw_line(px + 1.0, sy, px + pw - 1.0, sy, 1.0, GRID_MAJOR);
        let lbl = if v >= 1.0 {
            format!("{v:.0}{unit}")
        } else {
            format!("{v:.3}{unit}")
        };
        c.draw_text(&lbl, px - 10.0, sy - 6.0, 12.0, 1.3, TEXT_MUTED, TextAlign::Right);
    }
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn draw_lin_x_grid(
    c: &mut Canvas,
    px: f32,
    py: f32,
    pw: f32,
    ph: f32,
    x_min: f64,
    x_max: f64,
    x_step: f64,
    start: f64,
    unit: &str,
) {
    let span = (x_max - x_min).max(1e-18);
    let mut tx = start;
    let mut guard = 0;
    while tx <= x_max + x_step * 1e-6 && guard < 40 {
        let sx = px + (((tx - x_min) / span) as f32) * pw;
        if sx >= px - 0.5 && sx <= px + pw + 0.5 {
            c.draw_line(sx, py + 1.0, sx, py + ph - 1.0, 1.0, GRID_MAJOR);
            c.draw_text(&format_tick(tx, unit), sx, py + ph + 14.0, 12.0, 1.3, TEXT_MUTED, TextAlign::Center);
        }
        tx += x_step;
        guard += 1;
    }
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn draw_lin_y_grid(
    c: &mut Canvas,
    px: f32,
    py: f32,
    pw: f32,
    ph: f32,
    y_min: f64,
    y_max: f64,
    y_step: f64,
    unit: &str,
    highlight_zero: bool,
) {
    let span = (y_max - y_min).max(1e-18);
    let mut ty = (y_min / y_step).ceil() * y_step;
    let mut guard = 0;
    while ty <= y_max + y_step * 1e-6 && guard < 40 {
        let sy = py + ph - (((ty - y_min) / span) as f32) * ph;
        if sy >= py - 0.5 && sy <= py + ph + 0.5 {
            let is_zero = highlight_zero && ty.abs() < y_step * 1e-3;
            c.draw_line(
                px + 1.0,
                sy,
                px + pw - 1.0,
                sy,
                if is_zero { 1.4 } else { 1.0 },
                if is_zero { ZERO_LINE } else { GRID_MAJOR },
            );
            c.draw_text(
                &format_tick(ty, unit),
                px - 12.0,
                sy - 6.0,
                12.0,
                1.3,
                if is_zero { TEXT_PRIMARY } else { TEXT_MUTED },
                TextAlign::Right,
            );
        }
        ty += y_step;
        guard += 1;
    }
}

#[inline(never)]
fn draw_glow_polyline(c: &mut Canvas, pts: &[(f32, f32)], col: Color, core_w: f32) {
    let glow = col.with_alpha(55);
    for w in pts.windows(2) {
        c.draw_line(w[0].0, w[0].1, w[1].0, w[1].1, 5.2, glow);
    }
    for w in pts.windows(2) {
        c.draw_line(w[0].0, w[0].1, w[1].0, w[1].1, core_w, col);
    }
}

/// Render a multi-channel Transient waveform PNG in professional digital oscilloscope style.
#[inline(never)]
pub fn render_transient_png(
    title: &str,
    tran: &TransientResult,
    path: &Path,
) -> Result<(), String> {
    let w = 1400u32;
    let h = 860u32;
    let mut c = Canvas::new(w, h, BG_OUTER);

    draw_plot_header(
        &mut c,
        w,
        "KIRCH SCOPE",
        Color::rgb(26, 78, 128),
        &format!("{title}  -  Transient Time-Domain"),
        None,
    );

    let px = 108.0_f32;
    let py = 86.0_f32;
    let pw = (w as f32) - px - 42.0;
    let ph = (h as f32) - py - 156.0;
    draw_plot_box(&mut c, px, py, pw, ph);

    if tran.time_s.len() < 2 || tran.traces.is_empty() {
        c.draw_text("No transient waveform samples", px + pw * 0.5, py + ph * 0.5, 18.0, 1.5, TEXT_MUTED, TextAlign::Center);
        return c.save_png(path);
    }

    let t_min = tran.time_s[0];
    let Some(&t_max) = tran.time_s.last() else {
        return c.save_png(path);
    };
    let mut y_min_raw = f64::INFINITY;
    let mut y_max_raw = f64::NEG_INFINITY;
    for vals in tran.traces.values() {
        for &v in vals {
            if v.is_finite() {
                y_min_raw = y_min_raw.min(v);
                y_max_raw = y_max_raw.max(v);
            }
        }
    }
    let (y_min, y_max, y_step) = nice_bounds(y_min_raw, y_max_raw, 8);
    let (_, _, t_step) = nice_bounds(t_min, t_max, 10);

    let map_x = |t: f64| -> f32 {
        px + (((t - t_min) / (t_max - t_min).max(1e-18)) as f32) * pw
    };
    let map_y = |v: f64| -> f32 {
        py + ph - (((v - y_min) / (y_max - y_min).max(1e-18)) as f32) * ph
    };

    draw_lin_x_grid(&mut c, px, py, pw, ph, t_min, t_max, t_step, (t_min / t_step).ceil() * t_step, "s");
    draw_lin_y_grid(&mut c, px, py, pw, ph, y_min, y_max, y_step, "V", true);

    // Axis titles
    c.draw_text("Time", px + pw * 0.5, py + ph + 36.0, 13.0, 1.4, TEXT_MUTED, TextAlign::Center);
    c.draw_text_rotated("Voltage (V)", 24.0, py + ph * 0.5, 13.0, 1.4, TEXT_MUTED, TextAlign::Center, -90.0);

    // Draw channel waveforms with phosphor glow halo + crisp core stroke
    let channels: Vec<(&String, &Vec<f64>)> = tran.traces.iter().collect();
    for (ci, (_, vals)) in channels.iter().enumerate() {
        let col = CH_COLORS[ci % CH_COLORS.len()];
        let n = tran.time_s.len().min(vals.len());
        let stride = (n / (pw as usize * 2)).max(1);
        let pts: Vec<(f32, f32)> = (0..n)
            .step_by(stride)
            .map(|i| (map_x(tran.time_s[i]), map_y(vals[i]).clamp(py, py + ph)))
            .collect();
        draw_glow_polyline(&mut c, &pts, col, 2.2);
    }

    // Legend in header right
    let mut lx = (w as f32) - 32.0;
    for (ci, (name, _)) in channels.iter().enumerate().rev() {
        let col = CH_COLORS[ci % CH_COLORS.len()];
        let label = format!("CH{} {}", ci + 1, name);
        let tw = Canvas::measure_text(&label, 13.0);
        let box_w = tw + 34.0;
        lx -= box_w;
        c.fill_rounded_rect(lx, 17.0, box_w, 28.0, 5.0, BG_CARD);
        c.stroke_rounded_rect(lx, 17.0, box_w, 28.0, 5.0, 1.0, col.with_alpha(150));
        c.draw_line(lx + 10.0, 31.0, lx + 22.0, 31.0, 3.0, col);
        c.draw_text(&label, lx + 28.0, 24.0, 13.0, 1.4, TEXT_PRIMARY, TextAlign::Left);
        lx -= 12.0;
    }

    // Bottom oscilloscope measurement bar
    let bar_y = py + ph + 62.0;
    let bar_h = 74.0;
    let n_ch = channels.len().max(1);
    let gap = 14.0_f32;
    let card_w = ((pw - gap * (n_ch as f32 - 1.0)) / (n_ch as f32)).min(420.0);

    for (ci, (name, _)) in channels.iter().enumerate() {
        let col = CH_COLORS[ci % CH_COLORS.len()];
        let cx = px + (ci as f32) * (card_w + gap);
        c.fill_rounded_rect(cx, bar_y, card_w, bar_h, 6.0, BG_CARD);
        c.fill_rect(cx, bar_y + 6.0, 4.0, bar_h - 12.0, col);
        c.stroke_rounded_rect(cx, bar_y, card_w, bar_h, 6.0, 1.0, BORDER_COL);

        let is_curr = name.starts_with("I(") || name.starts_with("i(");
        let ch_title = if is_curr {
            format!("CH{}  {name}", ci + 1)
        } else {
            format!("CH{}  V({name})", ci + 1)
        };
        c.draw_text(
            &ch_title,
            cx + 16.0,
            bar_y + 12.0,
            13.0,
            1.6,
            col,
            TextAlign::Left,
        );

        if let Some(st) = tran.stats.get(*name) {
            let fmt_val = |v: f64| -> String {
                if is_curr {
                    format_eng(v, "A")
                } else {
                    format_scope_v(v)
                }
            };
            let pk_lbl = if is_curr { "Ipp" } else { "Vpp" };
            let line1 = format!(
                "{pk_lbl} {}  Avg {}  RMS {}",
                fmt_val(st.vpp),
                fmt_val(st.avg),
                fmt_val(st.rms),
            );
            let line2 = format!(
                "Min {}  Max {}  Rpl {}",
                fmt_val(st.min),
                fmt_val(st.max),
                fmt_val(st.ripple_vpp),
            );
            c.draw_text(&line1, cx + 14.0, bar_y + 34.0, 10.8, 1.15, TEXT_PRIMARY, TextAlign::Left);
            c.draw_text(&line2, cx + 14.0, bar_y + 53.0, 10.8, 1.15, TEXT_MUTED, TextAlign::Left);
        }
    }

    c.save_png(path)
}

/// Render a dual-pane AC Bode plot (Magnitude dB top + Unwrapped Phase deg bottom) PNG.
#[inline(never)]
pub fn render_bode_png(title: &str, ac: &AcResult, path: &Path) -> Result<(), String> {
    let w = 1400u32;
    let h = 920u32;
    let mut c = Canvas::new(w, h, BG_OUTER);

    let badge = ac.cutoff_3db_hz.map(|fc| {
        let ph_str = ac
            .phase_at_cutoff_deg
            .map(|p| format!(" @ {p:.1}°"))
            .unwrap_or_default();
        format!("fc(-3dB) = {}{ph_str}", format_eng(fc, "Hz"))
    });
    draw_plot_header(
        &mut c,
        w,
        "KIRCH BODE",
        Color::rgb(26, 108, 86),
        &format!("{title}  -  AC Frequency Response V({}) / {}", ac.output_net, ac.input_source),
        badge.as_deref().map(|b| (b, CH_COLORS[0])),
    );

    if ac.freqs_hz.len() < 2 {
        return c.save_png(path);
    }

    let px = 108.0_f32;
    let pw = (w as f32) - px - 46.0;
    let mag_y = 86.0_f32;
    let mag_h = 380.0_f32;
    let ph_y = mag_y + mag_h + 44.0;
    let ph_h = 330.0_f32;

    draw_plot_box(&mut c, px, mag_y, pw, mag_h);
    draw_plot_box(&mut c, px, ph_y, pw, ph_h);

    let log_f0 = ac.freqs_hz[0].max(1e-3).log10();
    let Some(&last_f) = ac.freqs_hz.last() else {
        return c.save_png(path);
    };
    let log_f1 = last_f.max(1e-3).log10();
    let map_f = |f: f64| -> f32 {
        px + (((f.log10() - log_f0) / (log_f1 - log_f0).max(1e-9)) as f32) * pw
    };

    draw_log_x_grid(&mut c, px, pw, &[(mag_y, mag_h), (ph_y, ph_h)], log_f0, log_f1, ph_y + ph_h + 16.0);

    // Magnitude Y bounds (clamped to sensible dynamic range down to -80 dB)
    let mut m_max = f64::NEG_INFINITY;
    let mut m_min = f64::INFINITY;
    for &db in &ac.mag_db {
        m_max = m_max.max(db);
        m_min = m_min.min(db);
    }
    m_min = m_min.max(m_max - 80.0);
    let (db_lo, db_hi, db_step) = nice_bounds(m_min, m_max, 6);
    let map_db = |db: f64| -> f32 {
        let clamped = db.clamp(db_lo, db_hi);
        mag_y + mag_h - (((clamped - db_lo) / (db_hi - db_lo).max(1e-6)) as f32) * mag_h
    };

    draw_lin_y_grid(&mut c, px, mag_y, pw, mag_h, db_lo, db_hi, db_step, "dB", true);

    // Phase Y bounds (aligned to 45 deg ticks)
    let mut p_min = f64::INFINITY;
    let mut p_max = f64::NEG_INFINITY;
    for &ph in &ac.phase_deg {
        p_min = p_min.min(ph);
        p_max = p_max.max(ph);
    }
    let ph_lo = ((p_min / 45.0).floor() * 45.0).min(-45.0);
    let ph_hi = ((p_max / 45.0).ceil() * 45.0).max(0.0);
    let ph_step = if (ph_hi - ph_lo) > 225.0 { 90.0 } else { 45.0 };
    let map_ph = |ph: f64| -> f32 {
        let clamped = ph.clamp(ph_lo, ph_hi);
        ph_y + ph_h - (((clamped - ph_lo) / (ph_hi - ph_lo).max(1e-6)) as f32) * ph_h
    };

    draw_lin_y_grid(&mut c, px, ph_y, pw, ph_h, ph_lo, ph_hi, ph_step, "°", true);

    let mag_col = CH_COLORS[1];
    let mag_pts: Vec<(f32, f32)> = ac
        .freqs_hz
        .iter()
        .zip(ac.mag_db.iter())
        .map(|(&f, &m)| (map_f(f), map_db(m)))
        .collect();
    draw_glow_polyline(&mut c, &mag_pts, mag_col, 2.4);

    let ph_col = CH_COLORS[3];
    let ph_pts: Vec<(f32, f32)> = ac
        .freqs_hz
        .iter()
        .zip(ac.phase_deg.iter())
        .map(|(&f, &p)| (map_f(f), map_ph(p)))
        .collect();
    draw_glow_polyline(&mut c, &ph_pts, ph_col, 2.4);

    // Highlight -3 dB cutoff crosshair across both panes
    if let Some(fc) = ac.cutoff_3db_hz {
        let fx = map_f(fc);
        let y_3db = map_db(ac.passband_db - 3.0103);
        let mark_col = CH_COLORS[0];

        c.draw_dashed_line(px, y_3db, px + pw, y_3db, 1.3, 8.0, 6.0, mark_col.with_alpha(150));
        c.draw_dashed_line(fx, mag_y, fx, mag_y + mag_h, 1.3, 8.0, 6.0, mark_col.with_alpha(170));
        c.draw_dashed_line(fx, ph_y, fx, ph_y + ph_h, 1.3, 8.0, 6.0, mark_col.with_alpha(170));

        c.fill_circle(fx, y_3db, 6.0, mark_col);
        c.stroke_circle(fx, y_3db, 10.0, 1.5, mark_col.with_alpha(180));

        let label = format!("-3dB @ {}", format_eng(fc, "Hz"));
        let lx = if fx + 160.0 < px + pw { fx + 14.0 } else { fx - 14.0 };
        let align = if fx + 160.0 < px + pw { TextAlign::Left } else { TextAlign::Right };
        c.draw_text(&label, lx, (y_3db - 22.0).max(mag_y + 14.0), 13.0, 1.5, mark_col, align);

        if let Some(ph_fc) = ac.phase_at_cutoff_deg {
            let py_fc = map_ph(ph_fc);
            c.fill_circle(fx, py_fc, 5.5, mark_col);
            let plabel = format!("{:.1}°", ph_fc);
            c.draw_text(&plabel, lx, (py_fc - 18.0).max(ph_y + 14.0), 13.0, 1.5, mark_col, align);
        }
    }

    // Pane titles & axis labels
    c.draw_text("MAGNITUDE (dB)", px + 14.0, mag_y + 12.0, 12.5, 1.4, mag_col, TextAlign::Left);
    c.draw_text("PHASE (DEG)", px + 14.0, ph_y + 12.0, 12.5, 1.4, ph_col, TextAlign::Left);
    c.draw_text("Frequency (Hz, Log Scale)", px + pw * 0.5, ph_y + ph_h + 40.0, 13.5, 1.4, TEXT_MUTED, TextAlign::Center);
    c.draw_text_rotated("Gain (dB)", 26.0, mag_y + mag_h * 0.5, 13.0, 1.4, TEXT_MUTED, TextAlign::Center, -90.0);
    c.draw_text_rotated("Phase (deg)", 26.0, ph_y + ph_h * 0.5, 13.0, 1.4, TEXT_MUTED, TextAlign::Center, -90.0);

    c.save_png(path)
}

/// Render a DC transfer sweep PNG (e.g., LDO line regulation & dropout curve).
#[inline(never)]
pub fn render_dc_sweep_png(title: &str, dc: &DcSweepResult, path: &Path) -> Result<(), String> {
    let w = 1300u32;
    let h = 760u32;
    let mut c = Canvas::new(w, h, BG_OUTER);

    draw_plot_header(
        &mut c,
        w,
        "KIRCH DC",
        Color::rgb(108, 66, 26),
        &format!("{title}  -  DC Sweep ({})", dc.source_name),
        None,
    );

    let px = 104.0_f32;
    let py = 84.0_f32;
    let pw = (w as f32) - px - 44.0;
    let ph = (h as f32) - py - 84.0;
    draw_plot_box(&mut c, px, py, pw, ph);

    if dc.sweep_values.len() < 2 || dc.traces.is_empty() {
        return c.save_png(path);
    }

    let Some(&last_x) = dc.sweep_values.last() else {
        return c.save_png(path);
    };
    let x_min = dc.sweep_values[0].min(last_x);
    let x_max = dc.sweep_values[0].max(last_x);
    let mut y_min_raw = f64::INFINITY;
    let mut y_max_raw = f64::NEG_INFINITY;
    for vals in dc.traces.values() {
        for &v in vals {
            y_min_raw = y_min_raw.min(v);
            y_max_raw = y_max_raw.max(v);
        }
    }
    let (y_min, y_max, y_step) = nice_bounds(y_min_raw, y_max_raw, 8);
    let (_, _, x_step) = nice_bounds(x_min, x_max, 8);

    let map_x = |v: f64| -> f32 { px + (((v - x_min) / (x_max - x_min).max(1e-12)) as f32) * pw };
    let map_y = |v: f64| -> f32 { py + ph - (((v - y_min) / (y_max - y_min).max(1e-12)) as f32) * ph };

    draw_lin_x_grid(&mut c, px, py, pw, ph, x_min, x_max, x_step, (x_min / x_step).ceil() * x_step, "V");
    draw_lin_y_grid(&mut c, px, py, pw, ph, y_min, y_max, y_step, "V", false);

    for (ci, (name, vals)) in dc.traces.iter().enumerate() {
        let col = CH_COLORS[ci % CH_COLORS.len()];
        for i in 1..dc.sweep_values.len().min(vals.len()) {
            c.draw_line(
                map_x(dc.sweep_values[i - 1]),
                map_y(vals[i - 1]),
                map_x(dc.sweep_values[i]),
                map_y(vals[i]),
                2.5,
                col,
            );
        }
        let lx = px + 18.0 + (ci as f32) * 140.0;
        c.draw_line(lx, py + 22.0, lx + 18.0, py + 22.0, 3.0, col);
        c.draw_text(name, lx + 24.0, py + 16.0, 13.0, 1.4, TEXT_PRIMARY, TextAlign::Left);
    }

    c.draw_text(&format!("Sweep {} (V)", dc.source_name), px + pw * 0.5, py + ph + 40.0, 13.5, 1.4, TEXT_MUTED, TextAlign::Center);
    c.draw_text_rotated("Node Voltage (V)", 24.0, py + ph * 0.5, 13.0, 1.4, TEXT_MUTED, TextAlign::Center, -90.0);

    c.save_png(path)
}

/// Render dark-theme log-log SPICE Noise Spectral Density (`nV/sqrt(Hz)` vs `Hz`) PNG plot.
#[inline(never)]
pub fn render_noise_png(
    title: &str,
    noise: &NoiseResult,
    path: &Path,
) -> Result<(), String> {
    let w = 1400u32;
    let h = 820u32;
    let mut c = Canvas::new(w, h, BG_OUTER);

    let badge = format!("RMS = {:.3} uVrms  |  SNR = {:.1} dB", noise.total_rms_uv, noise.snr_db);
    draw_plot_header(
        &mut c,
        w,
        "KIRCH NOISE",
        Color::rgb(96, 36, 128),
        &format!("{title}  —  Output Noise PSD V({})", noise.output_net),
        Some((&badge, CH_COLORS[2])),
    );

    if noise.freqs_hz.len() < 2 {
        return c.save_png(path);
    }

    let px = 114.0_f32;
    let py = 86.0_f32;
    let pw = (w as f32) - px - 46.0;
    let ph = (h as f32) - py - 132.0;
    draw_plot_box(&mut c, px, py, pw, ph);

    let log_f0 = noise.freqs_hz[0].max(1e-3).log10();
    let Some(&last_f) = noise.freqs_hz.last() else {
        return c.save_png(path);
    };
    let log_f1 = last_f.max(1e-3).log10();

    let mut y_min = f64::INFINITY;
    let mut y_max = f64::NEG_INFINITY;
    for &nv in &noise.spot_nv_rt_hz {
        if nv.is_finite() && nv > 0.0 {
            let l = nv.log10();
            y_min = y_min.min(l);
            y_max = y_max.max(l);
        }
    }
    if !y_min.is_finite() || !y_max.is_finite() {
        y_min = -1.0;
        y_max = 2.0;
    }
    let ly_lo = (y_min - 0.25).floor();
    let ly_hi = (y_max + 0.25).ceil().max(ly_lo + 1.0);

    let map_f = |f: f64| -> f32 {
        px + (((f.max(1e-3).log10() - log_f0) / (log_f1 - log_f0).max(1e-9)) as f32) * pw
    };
    let map_y = |nv: f64| -> f32 {
        let l = nv.max(10.0_f64.powf(ly_lo)).log10().clamp(ly_lo, ly_hi);
        py + ph - (((l - ly_lo) / (ly_hi - ly_lo).max(1e-6)) as f32) * ph
    };

    draw_log_x_grid(&mut c, px, pw, &[(py, ph)], log_f0, log_f1, py + ph + 14.0);
    draw_log_y_grid(&mut c, px, py, pw, ph, ly_lo, ly_hi, "");

    let col = Color::rgb(198, 120, 255);
    let pts: Vec<(f32, f32)> = noise
        .freqs_hz
        .iter()
        .zip(noise.spot_nv_rt_hz.iter())
        .map(|(&f, &nv)| (map_f(f), map_y(nv)))
        .collect();
    draw_glow_polyline(&mut c, &pts, col, 2.4);

    c.draw_text("Noise Density (nV/rtHz, Log)", px + 14.0, py + 12.0, 12.5, 1.4, col, TextAlign::Left);
    c.draw_text(
        "Frequency (Hz, Log Scale)",
        px + pw * 0.5,
        py + ph + 38.0,
        13.0,
        1.4,
        TEXT_MUTED,
        TextAlign::Center,
    );

    let contrib_str: String = noise
        .top_contributors
        .iter()
        .take(4)
        .map(|(n, pct)| format!("{n}: {pct:.1}%"))
        .collect::<Vec<_>>()
        .join("   |   ");
    if !contrib_str.is_empty() {
        c.fill_rounded_rect(px, (h as f32) - 52.0, pw, 32.0, 6.0, BG_CARD);
        c.stroke_rounded_rect(px, (h as f32) - 52.0, pw, 32.0, 6.0, 1.0, BORDER_COL);
        c.draw_text(
            &format!("Top Noise Contributors:   {contrib_str}"),
            px + 16.0,
            (h as f32) - 42.0,
            12.5,
            1.3,
            TEXT_PRIMARY,
            TextAlign::Left,
        );
    }

    c.save_png(path)
}

/// Render dark-theme FFT Spectrum Analyzer PNG (`dBV` vs `Hz`, with `THD`, `SFDR`, `ENOB` readout).
#[inline(never)]
pub fn render_fft_png(title: &str, fft: &FftResult, path: &Path) -> Result<(), String> {
    let w = 1400u32;
    let h = 820u32;
    let mut c = Canvas::new(w, h, BG_OUTER);

    let badge = format!(
        "THD = {:.2}% ({:.1} dB)  |  SFDR = {:.1} dB  |  ENOB = {:.1} bit",
        fft.thd_pct, fft.thd_db, fft.sfdr_db, fft.enob_bits
    );
    draw_plot_header(
        &mut c,
        w,
        "KIRCH FFT",
        Color::rgb(16, 110, 136),
        &format!("{title}  —  FFT Spectrum V({})", fft.net_name),
        Some((&badge, CH_COLORS[0])),
    );

    if fft.freqs_hz.len() < 4 {
        return c.save_png(path);
    }

    let px = 112.0_f32;
    let py = 86.0_f32;
    let pw = (w as f32) - px - 46.0;
    let ph = (h as f32) - py - 120.0;
    draw_plot_box(&mut c, px, py, pw, ph);

    // Show up to max(10 * f0, 10% Nyquist) so fundamental + harmonics are clearly resolved
    let f_nyq = fft.freqs_hz[fft.freqs_hz.len() - 1];
    let f_max = (fft.fundamental_hz * 10.5).clamp(f_nyq * 0.08, f_nyq);
    let db_hi = fft
        .mag_dbv
        .iter()
        .skip(2)
        .copied()
        .fold(-40.0_f64, f64::max)
        .ceil()
        + 6.0;
    let db_lo = (db_hi - 110.0).max(-120.0);

    let map_x = |f: f64| -> f32 { px + ((f / f_max.max(1.0)).clamp(0.0, 1.0) as f32) * pw };
    let map_y = |db: f64| -> f32 {
        let cl = db.clamp(db_lo, db_hi);
        py + ph - (((cl - db_lo) / (db_hi - db_lo).max(1.0)) as f32) * ph
    };

    let (_, _, db_step) = nice_bounds(db_lo, db_hi, 6);
    draw_lin_y_grid(&mut c, px, py, pw, ph, db_lo, db_hi, db_step, "dBV", false);

    let (_, _, f_step) = nice_bounds(0.0, f_max, 8);
    draw_lin_x_grid(&mut c, px, py, pw, ph, 0.0, f_max, f_step, f_step, "Hz");

    // Plot spectrum curve
    let col = CH_COLORS[1];
    let pts: Vec<(f32, f32)> = fft
        .freqs_hz
        .iter()
        .zip(fft.mag_dbv.iter())
        .skip(1)
        .take_while(|&(&f, _)| f <= f_max)
        .map(|(&f, &db)| (map_x(f), map_y(db)))
        .collect();
    draw_glow_polyline(&mut c, &pts, col, 2.0);

    // Highlight fundamental marker
    if fft.fundamental_hz > 0.0 && fft.fundamental_hz <= f_max {
        let fx = map_x(fft.fundamental_hz);
        let fdb = 20.0 * fft.fundamental_v_peak.max(1e-12).log10();
        let fy = map_y(fdb);
        c.fill_circle(fx, fy, 5.5, CH_COLORS[0]);
        c.draw_text(
            &format!("f0 = {}", format_eng(fft.fundamental_hz, "Hz")),
            fx + 10.0,
            (fy - 14.0).max(py + 12.0),
            12.5,
            1.4,
            CH_COLORS[0],
            TextAlign::Left,
        );
    }

    c.draw_text(
        &format!(
            "Frequency (Hz, Linear)  |  Fs = {}  |  N = {} pts (Hann Window)",
            format_eng(fft.sample_rate_hz, "Hz"),
            fft.fft_points
        ),
        px + pw * 0.5,
        py + ph + 44.0,
        12.5,
        1.3,
        TEXT_MUTED,
        TextAlign::Center,
    );

    c.save_png(path)
}

/// Render dark-theme Log-Log PDN Impedance Spectrum PNG (`|Z_pdn(f)|` vs `Hz` with red dashed `Z_target` line & anti-resonance markers).
#[inline(never)]
pub fn render_pdn_png(title: &str, pdn: &PdnResult, path: &Path) -> Result<(), String> {
    let w = 1400u32;
    let h = 820u32;
    let mut c = Canvas::new(w, h, BG_OUTER);

    let badge = format!(
        "Zmin={:.3}Ω @ {} | Zmax={:.3}Ω @ {} | Ztgt={:.3}Ω [{}]",
        pdn.z_min_ohm,
        format_eng(pdn.f_min_hz, "Hz"),
        pdn.z_max_ohm,
        format_eng(pdn.f_max_hz, "Hz"),
        pdn.z_target_ohm,
        if pdn.exceeds_target { "OVER" } else { "PASS" }
    );
    let badge_col = if pdn.exceeds_target { Color::rgb(248, 81, 73) } else { CH_COLORS[2] };
    draw_plot_header(
        &mut c,
        w,
        "KIRCH PDN",
        Color::rgb(18, 94, 148),
        &format!("{title}  —  PDN Impedance |Z({})|", pdn.rail_net),
        Some((&badge, badge_col)),
    );

    let px = 112.0_f32;
    let py = 86.0_f32;
    let pw = (w as f32) - px - 42.0;
    let ph = (h as f32) - py - 86.0;
    draw_plot_box(&mut c, px, py, pw, ph);

    if pdn.points.len() < 2 {
        return c.save_png(path);
    }
    let log_f0 = pdn.points[0].freq_hz.max(1.0).log10();
    let Some(last_pt) = pdn.points.last() else {
        return c.save_png(path);
    };
    let log_f1 = last_pt.freq_hz.max(10.0).log10();

    let mut y_min = pdn.z_target_ohm.max(1e-4).log10();
    let mut y_max = y_min;
    for pt in &pdn.points {
        if pt.z_ohm.is_finite() && pt.z_ohm > 0.0 {
            let l = pt.z_ohm.log10();
            y_min = y_min.min(l);
            y_max = y_max.max(l);
        }
    }
    let ly_lo = (y_min - 0.3).floor();
    let ly_hi = (y_max + 0.3).ceil().max(ly_lo + 1.0);

    let map_f = |f: f64| -> f32 {
        px + (((f.max(1.0).log10() - log_f0) / (log_f1 - log_f0).max(1e-9)) as f32) * pw
    };
    let map_z = |z: f64| -> f32 {
        let l = z.max(10.0_f64.powf(ly_lo)).log10().clamp(ly_lo, ly_hi);
        py + ph - (((l - ly_lo) / (ly_hi - ly_lo).max(1e-6)) as f32) * ph
    };

    draw_log_x_grid(&mut c, px, pw, &[(py, ph)], log_f0, log_f1, py + ph + 14.0);
    draw_log_y_grid(&mut c, px, py, pw, ph, ly_lo, ly_hi, "Ω");

    let yt = map_z(pdn.z_target_ohm);
    let red = Color::rgb(248, 81, 73);
    c.draw_dashed_line(px + 2.0, yt, px + pw - 2.0, yt, 2.0, 10.0, 6.0, red);
    c.draw_text(
        &format!("Z_target = {:.3}Ω", pdn.z_target_ohm),
        px + pw - 12.0,
        (yt - 16.0).max(py + 12.0),
        12.0,
        1.4,
        red,
        TextAlign::Right,
    );

    let col = CH_COLORS[1];
    let pts: Vec<(f32, f32)> = pdn
        .points
        .iter()
        .map(|pt| (map_f(pt.freq_hz), map_z(pt.z_ohm)))
        .collect();
    draw_glow_polyline(&mut c, &pts, col, 2.4);

    // Annotate top anti-resonance peak(s)
    for &(fa, za) in pdn.anti_resonances.iter().take(2) {
        let ax = map_f(fa);
        let ay = map_z(za);
        c.fill_circle(ax, ay, 5.5, CH_COLORS[0]);
        c.draw_text(
            &format!("AR {:.3}Ω @ {}", za, format_eng(fa, "Hz")),
            ax + 8.0,
            (ay - 14.0).max(py + 14.0),
            12.0,
            1.4,
            CH_COLORS[0],
            TextAlign::Left,
        );
    }

    c.draw_text("Impedance |Z_PDN| (Ohms, Log)", px + 14.0, py + 12.0, 12.5, 1.4, col, TextAlign::Left);
    c.draw_text("Frequency (Hz, Log Scale)", px + pw * 0.5, py + ph + 38.0, 13.0, 1.4, TEXT_MUTED, TextAlign::Center);
    c.save_png(path)
}

/// Render a Monte Carlo distribution histogram PNG (`mc_hist.png`) with LSL/USL spec lines, mean marker, and Cpk/Yield badge.
#[inline(never)]
pub fn render_mc_hist_png(title: &str, mc: &MonteCarloResult, path: &Path) -> Result<(), String> {
    let (w, h) = (1280u32, 720u32);
    let mut c = Canvas::new(w, h, BG_OUTER);

    // Choose primary metric: first yield assertion if present, else first sampled channel
    let (metric, samples, lsl, usl, mean, yield_pct, cpk) = if let Some(ys) = mc.yields.first() {
        (ys.metric.clone(), ys.samples.as_slice(), ys.lsl, ys.usl, ys.mean, Some(ys.yield_pct), ys.cpk)
    } else if let Some((k, vals)) = mc.raw_samples.iter().next() {
        let m = mc.channels.get(k).map(|s| s.mean).unwrap_or(0.0);
        (format!("V({k})"), vals.as_slice(), None, None, m, None, None)
    } else {
        return c.save_png(path);
    };

    let unit = if metric.starts_with("fc(") { "Hz" } else { "V" };
    let badge = match (yield_pct, cpk) {
        (Some(yp), Some(cp)) => format!("Yield {yp:.1}% | Cpk {cp:.2} | N={}", mc.runs),
        _ => format!("N={} | tol {:.1}%", mc.runs, mc.tol_pct),
    };
    let ok = yield_pct.is_none_or(|y| y >= 99.0) && cpk.is_none_or(|cp| cp >= 1.33);
    let bcol = if ok { CH_COLORS[2] } else { Color::rgb(248, 81, 73) };
    draw_plot_header(
        &mut c,
        w,
        "KIRCH MC",
        Color::rgb(98, 56, 152),
        &format!("{title}  —  Monte Carlo Distribution {metric}"),
        Some((&badge, bcol)),
    );

    let px = 112.0_f32;
    let py = 86.0_f32;
    let pw = (w as f32) - px - 42.0;
    let ph = (h as f32) - py - 86.0;
    draw_plot_box(&mut c, px, py, pw, ph);
    if samples.is_empty() {
        return c.save_png(path);
    }

    let mut x_min = samples.iter().copied().fold(f64::INFINITY, f64::min);
    let mut x_max = samples.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if let Some(lo) = lsl { x_min = x_min.min(lo); }
    if let Some(hi) = usl { x_max = x_max.max(hi); }
    let (x_lo, x_hi, x_step) = nice_bounds(x_min, x_max, 8);

    let n_bins = 16usize;
    let mut bins = [0usize; 16];
    let span = (x_hi - x_lo).max(1e-12);
    for &v in samples {
        let idx = (((v - x_lo) / span) * (n_bins as f64)).floor().clamp(0.0, (n_bins - 1) as f64) as usize;
        bins[idx] += 1;
    }
    let max_cnt = bins.iter().copied().max().unwrap_or(1).max(1) as f64;
    let (_, y_hi, y_step) = nice_bounds(0.0, max_cnt * 1.12, 5);

    draw_lin_x_grid(&mut c, px, py, pw, ph, x_lo, x_hi, x_step, x_lo, unit);
    draw_lin_y_grid(&mut c, px, py, pw, ph, 0.0, y_hi, y_step, "", false);

    let map_x = |v: f64| -> f32 { px + (((v - x_lo) / span) as f32) * pw };
    let bar_w = pw / (n_bins as f32);
    for (bi, &cnt) in bins.iter().enumerate() {
        if cnt == 0 { continue; }
        let bx = px + (bi as f32) * bar_w + 2.0;
        let bh = ((cnt as f64 / y_hi.max(1.0)) as f32) * ph;
        let bin_mid = x_lo + ((bi as f64 + 0.5) / n_bins as f64) * span;
        let in_spec = lsl.is_none_or(|lo| bin_mid >= lo) && usl.is_none_or(|hi| bin_mid <= hi);
        let col = if in_spec { CH_COLORS[1] } else { Color::rgb(248, 81, 73) };
        c.fill_rect(bx, py + ph - bh, (bar_w - 4.0).max(2.0), bh, col);
    }

    let red = Color::rgb(248, 81, 73);
    for (lbl, lim) in [("LSL", lsl), ("USL", usl)] {
        if let Some(v) = lim {
            let sx = map_x(v);
            c.draw_dashed_line(sx, py + 2.0, sx, py + ph - 2.0, 2.0, 8.0, 5.0, red);
            c.draw_text(lbl, sx, py + 12.0, 11.5, 1.4, red, TextAlign::Center);
        }
    }
    let mx = map_x(mean);
    c.draw_dashed_line(mx, py + 2.0, mx, py + ph - 2.0, 2.0, 6.0, 4.0, CH_COLORS[0]);
    c.draw_text(&format!("Mean {}", format_eng(mean, unit)), mx + 6.0, py + 28.0, 11.5, 1.3, CH_COLORS[0], TextAlign::Left);
    c.draw_text("Sample Count", px + 14.0, py + 12.0, 12.0, 1.4, TEXT_MUTED, TextAlign::Left);
    c.draw_text(&format!("{metric} ({unit})"), px + pw * 0.5, py + ph + 38.0, 13.0, 1.4, TEXT_MUTED, TextAlign::Center);
    c.save_png(path)
}

/// Render an RF Smith Chart PNG (`smith_chart.png`) showing constant-resistance circles,
/// constant-reactance arcs, S11/S22 complex reflection trajectories, frequency endpoints & Rollett K badge.
#[inline(never)]
pub fn render_smith_chart_png(title: &str, sp: &SParamResult, path: &Path) -> Result<(), String> {
    let w = 820u32;
    let h = 760u32;
    let mut c = Canvas::new(w, h, BG_OUTER);

    let stab_lbl = if sp.unconditionally_stable { "STABLE" } else { "UNSTABLE" };
    let badge = format!(
        "Z0={:.0}Ω | Kmin={:.2} | |Δ|max={:.2} [{stab_lbl}]",
        sp.z0_ohm, sp.min_rollett_k, sp.max_delta_mag
    );
    let badge_col = if sp.unconditionally_stable {
        CH_COLORS[2]
    } else {
        Color::rgb(248, 81, 73)
    };
    draw_plot_header(
        &mut c,
        w,
        "RF SMITH CHART",
        Color::rgb(26, 98, 168),
        &format!("{title} ({} -> {})", sp.port1_net, sp.port2_net),
        Some((&badge, badge_col)),
    );

    let cx = 410.0_f32;
    let cy = 396.0_f32;
    let rad = 286.0_f32;
    let to_px = |u: f64, v: f64| -> (f32, f32) { (cx + (u as f32) * rad, cy - (v as f32) * rad) };

    c.fill_circle(cx, cy, rad, BG_PLOT);

    // Constant-resistance circles: center (r/(1+r), 0), radius 1/(1+r)
    for r in [0.2_f64, 0.5, 1.0, 2.0, 5.0] {
        let rc_x = cx + ((r / (1.0 + r)) as f32) * rad;
        let rr = (rad as f64 / (1.0 + r)) as f32;
        c.stroke_circle(rc_x, cy, rr, if (r - 1.0).abs() < 0.01 { 1.5 } else { 1.0 }, GRID_MAJOR);
        let (lx, ly) = to_px((r - 1.0) / (r + 1.0), 0.0);
        c.draw_text(&format!("{r:.1}"), lx + 2.0, ly + 6.0, 10.0, 1.1, TEXT_MUTED, TextAlign::Left);
    }

    // Constant-reactance arcs: center (1, 1/x), radius 1/|x|, clipped to unit disk |Gamma| <= 1
    for x in [-2.0_f64, -1.0, -0.5, 0.5, 1.0, 2.0] {
        let r_arc = 1.0 / x.abs();
        let a_cy = 1.0 / x;
        let steps = 96usize;
        let mut prev: Option<(f32, f32)> = None;
        for s in 0..=steps {
            let ang = (s as f64 / steps as f64) * std::f64::consts::TAU;
            let u = 1.0 + r_arc * ang.cos();
            let v = a_cy + r_arc * ang.sin();
            if u * u + v * v <= 1.002 {
                let p = to_px(u, v);
                if let Some(pp) = prev {
                    c.draw_line(pp.0, pp.1, p.0, p.1, 1.0, GRID_MAJOR);
                }
                prev = Some(p);
            } else {
                prev = None;
            }
        }
    }

    // Real axis & unit outer circle
    c.draw_line(cx - rad, cy, cx + rad, cy, 1.2, ZERO_LINE);
    c.stroke_circle(cx, cy, rad, 2.0, BORDER_COL);

    // S11 (Cyan) and S22 (Violet) trajectories
    let s11_pts: Vec<(f32, f32)> = sp.points.iter().map(|p| to_px(p.s11.0, p.s11.1)).collect();
    let s22_pts: Vec<(f32, f32)> = sp.points.iter().map(|p| to_px(p.s22.0, p.s22.1)).collect();
    draw_glow_polyline(&mut c, &s22_pts, CH_COLORS[4], 2.0);
    draw_glow_polyline(&mut c, &s11_pts, CH_COLORS[1], 2.5);
    if let (Some(&p0), Some(&p1)) = (s11_pts.first(), s11_pts.last()) {
        c.fill_circle(p0.0, p0.1, 5.0, CH_COLORS[2]);
        c.fill_circle(p1.0, p1.1, 5.0, CH_COLORS[3]);
    }

    // Legend & frequency endpoints footer
    let f0 = sp.points.first().map(|p| format_eng(p.freq_hz, "Hz")).unwrap_or_default();
    let f1 = sp.points.last().map(|p| format_eng(p.freq_hz, "Hz")).unwrap_or_default();
    c.draw_text(
        &format!("S11 (Cyan)  |  S22 (Violet)  |  Start(Green): {f0}  ->  Stop(Coral): {f1}  |  GD0={}", format_eng(sp.group_delay_low_s, "s")),
        cx,
        (h as f32) - 24.0,
        11.5,
        1.2,
        TEXT_MUTED,
        TextAlign::Center,
    );
    c.save_png(path)
}

/// Render a phosphor-style PRBS digital channel Eye Diagram PNG with center Eye Mask (`eye_diagram.png`).
#[inline(never)]
pub fn render_eye_diagram_png(title: &str, eye: &EyeDiagramResult, path: &Path) -> Result<(), String> {
    let (w, h) = (1200u32, 720u32);
    let mut c = Canvas::new(w, h, BG_OUTER);
    let badge = format!(
        "H:{:.1}% ({:.2}V) | W:{:.2}UI | Jpp:{:.0}ps",
        eye.eye_height_pct, eye.eye_height_v, eye.eye_width_ui, eye.jitter_pp_ps
    );
    let bcol = if eye.meets_spec { CH_COLORS[2] } else { CH_COLORS[3] };
    draw_plot_header(
        &mut c,
        w,
        "EYE DIAGRAM",
        Color::rgb(0, 131, 143),
        &format!("{title} — {} @ {}bps", eye.output_net, format_eng(eye.bitrate_bps, "")),
        Some((&badge, bcol)),
    );

    let (px, py, pw, ph) = (96.0_f32, 92.0_f32, 1068.0_f32, 540.0_f32);
    draw_plot_box(&mut c, px, py, pw, ph);

    let (y_lo, y_hi, y_step) = nice_bounds(eye.v_low, eye.v_high, 6);
    let y_span = (y_hi - y_lo).max(1e-6);
    let y_to_px = |v: f64| -> f32 { py + ph - (((v - y_lo) / y_span).clamp(0.0, 1.0) as f32) * ph };

    // Horizontal voltage grid & ticks
    let mut yv = y_lo;
    while yv <= y_hi + 0.25 * y_step {
        let sy = y_to_px(yv);
        c.draw_line(px, sy, px + pw, sy, 1.0, GRID_MAJOR);
        c.draw_text(&format_tick(yv, "V"), px - 10.0, sy - 5.0, 11.0, 1.2, TEXT_MUTED, TextAlign::Right);
        yv += y_step;
    }
    // Vertical UI grid (-0.75..+0.75 UI in 0.25 UI steps)
    for k in 0..=6 {
        let frac = (k as f32) / 6.0;
        let sx = px + frac * pw;
        c.draw_line(sx, py, sx, py + ph, 1.0, if k == 3 { ZERO_LINE } else { GRID_MAJOR });
        let ui_lbl = -0.75 + 0.25 * (k as f64);
        c.draw_text(&format!("{ui_lbl:+.2}UI"), sx, py + ph + 14.0, 11.0, 1.2, TEXT_MUTED, TextAlign::Center);
    }

    // Phosphor folded UI traces
    let spt = eye.samples_per_trace;
    if spt >= 2 {
        let n_tr = eye.folded_flat.len() / spt;
        let col_trace = Color::rgba(41, 212, 246, 155);
        for t in 0..n_tr {
            let row = &eye.folded_flat[t * spt..(t + 1) * spt];
            for k in 0..(spt - 1) {
                let x0 = px + (k as f32 / (spt - 1) as f32) * pw;
                let x1 = px + ((k + 1) as f32 / (spt - 1) as f32) * pw;
                c.draw_line(x0, y_to_px(row[k]), x1, y_to_px(row[k + 1]), 1.6, col_trace);
            }
        }
    }

    // Center hexagonal red Eye Mask scaled to `min_eye_pct`
    let v_mid = 0.5 * (eye.v_low + eye.v_high);
    let half_h = 0.5 * (eye.v_high - eye.v_low) * (eye.min_eye_pct / 100.0);
    let cx = px + 0.5 * pw;
    let dx_in = pw * 0.14;
    let dx_out = pw * 0.22;
    let ym = y_to_px(v_mid);
    let yt = y_to_px(v_mid + half_h);
    let yb = y_to_px(v_mid - half_h);
    let mask_pts = [
        (cx - dx_out, ym),
        (cx - dx_in, yt),
        (cx + dx_in, yt),
        (cx + dx_out, ym),
        (cx + dx_in, yb),
        (cx - dx_in, yb),
    ];
    let mcol = Color::rgb(248, 81, 73);
    for i in 0..mask_pts.len() {
        let p0 = mask_pts[i];
        let p1 = mask_pts[(i + 1) % mask_pts.len()];
        c.draw_line(p0.0, p0.1, p1.0, p1.1, 2.2, mcol);
    }

    c.draw_text(
        &format!(
            "PRBS-7 ({} UI) | Spec Mask: {:.0}% | Status: {}",
            eye.bits,
            eye.min_eye_pct,
            if eye.meets_spec { "PASS" } else { "FAIL (SI-EYE)" }
        ),
        cx,
        (h as f32) - 24.0,
        12.0,
        1.2,
        bcol,
        TextAlign::Center,
    );
    c.save_png(path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::parse_kirch;
    use crate::spice::run_all_simulations;

    #[test]
    fn test_render_bode_and_transient_png() {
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
                supply VIN = step(v1=0V, v2=5V, at=0.1ms, rise=5us)
                ac 10Hz..1MHz pts 80 input(V_VIN) output(VOUT)
                tran 0s..1ms step 10us uic probe(VIN, VOUT)
            }
        "#;
        let c = parse_kirch(dsl).unwrap();
        let rep = run_all_simulations(&c).unwrap();
        let tmp_dir = std::env::temp_dir().join("kirch_plot_test");
        let p_bode = tmp_dir.join("bode.png");
        let p_tran = tmp_dir.join("tran.png");
        render_bode_png("RC Test", &rep.ac[0], &p_bode).unwrap();
        render_transient_png("RC Test", &rep.transients[0], &p_tran).unwrap();
        assert!(std::fs::metadata(&p_bode).unwrap().len() > 2000);
        assert!(std::fs::metadata(&p_tran).unwrap().len() > 2000);
        let _ = std::fs::remove_dir_all(&tmp_dir);
    }
}
