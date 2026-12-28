//! Professional oscilloscope-style multi-channel Transient, dual-pane AC Bode, and DC Sweep PNG renderer.

use std::path::Path;

use crate::canvas::{Canvas, Color, TextAlign};
use crate::math::format_eng;
use crate::spice::{AcResult, DcSweepResult, FftResult, NoiseResult, PdnResult, TransientResult};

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

fn format_tick(val: f64, unit: &str) -> String {
    if val.abs() < 1e-12 {
        return format!("0{unit}");
    }
    if unit == "dB" || unit == "°" {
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

/// Render a multi-channel Transient waveform PNG in professional digital oscilloscope style.
pub fn render_transient_png(
    title: &str,
    tran: &TransientResult,
    path: &Path,
) -> Result<(), String> {
    let w = 1400u32;
    let h = 860u32;
    let mut c = Canvas::new(w, h, BG_OUTER);

    // Header bar
    c.fill_rect(0.0, 0.0, w as f32, 62.0, Color::rgb(14, 21, 34));
    c.draw_line(0.0, 62.0, w as f32, 62.0, 1.5, BORDER_COL);
    // Badge
    c.fill_rounded_rect(24.0, 16.0, 168.0, 30.0, 6.0, Color::rgb(26, 78, 128));
    c.draw_text("KIRCH SCOPE", 108.0, 24.0, 14.0, 1.8, TEXT_PRIMARY, TextAlign::Center);
    c.draw_text(
        &format!("{title}  -  Transient Time-Domain"),
        212.0,
        22.0,
        17.0,
        1.7,
        TEXT_PRIMARY,
        TextAlign::Left,
    );

    // Plot area rectangle
    let px = 108.0_f32;
    let py = 86.0_f32;
    let pw = (w as f32) - px - 42.0;
    let ph = (h as f32) - py - 156.0;

    c.fill_rounded_rect(px, py, pw, ph, 6.0, BG_PLOT);
    c.stroke_rounded_rect(px, py, pw, ph, 6.0, 1.5, BORDER_COL);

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

    // Vertical time gridlines
    let first_tx = (t_min / t_step).ceil() * t_step;
    let mut tx = first_tx;
    let mut guard = 0;
    while tx <= t_max + t_step * 1e-6 && guard < 40 {
        let sx = map_x(tx);
        if sx >= px - 0.5 && sx <= px + pw + 0.5 {
            c.draw_line(sx, py + 1.0, sx, py + ph - 1.0, 1.0, GRID_MAJOR);
            c.draw_text(
                &format_tick(tx, "s"),
                sx,
                py + ph + 14.0,
                12.0,
                1.3,
                TEXT_MUTED,
                TextAlign::Center,
            );
        }
        tx += t_step;
        guard += 1;
    }

    // Horizontal voltage gridlines
    let mut ty = y_min;
    guard = 0;
    while ty <= y_max + y_step * 1e-6 && guard < 40 {
        let sy = map_y(ty);
        if sy >= py - 0.5 && sy <= py + ph + 0.5 {
            let is_zero = ty.abs() < y_step * 1e-3;
            let col = if is_zero { ZERO_LINE } else { GRID_MAJOR };
            let lw = if is_zero { 1.4 } else { 1.0 };
            c.draw_line(px + 1.0, sy, px + pw - 1.0, sy, lw, col);
            c.draw_text(
                &format_tick(ty, "V"),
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

    // Axis titles
    c.draw_text("Time", px + pw * 0.5, py + ph + 36.0, 13.0, 1.4, TEXT_MUTED, TextAlign::Center);
    c.draw_text_rotated("Voltage (V)", 24.0, py + ph * 0.5, 13.0, 1.4, TEXT_MUTED, TextAlign::Center, -90.0);

    // Draw channel waveforms with phosphor glow halo + crisp core stroke
    let channels: Vec<(&String, &Vec<f64>)> = tran.traces.iter().collect();
    for (ci, (_, vals)) in channels.iter().enumerate() {
        let col = CH_COLORS[ci % CH_COLORS.len()];
        let glow = col.with_alpha(55);

        // Decimate slightly if huge point count while preserving peaks per pixel bucket
        let n = tran.time_s.len().min(vals.len());
        let stride = (n / (pw as usize * 2)).max(1);

        let mut prev_x = map_x(tran.time_s[0]);
        let mut prev_y = map_y(vals[0]).clamp(py, py + ph);
        let mut i = stride;
        while i < n {
            let nx = map_x(tran.time_s[i]);
            let ny = map_y(vals[i]).clamp(py, py + ph);
            c.draw_line(prev_x, prev_y, nx, ny, 5.2, glow);
            prev_x = nx;
            prev_y = ny;
            i += stride;
        }

        let mut prev_x = map_x(tran.time_s[0]);
        let mut prev_y = map_y(vals[0]).clamp(py, py + ph);
        let mut i = stride;
        while i < n {
            let nx = map_x(tran.time_s[i]);
            let ny = map_y(vals[i]).clamp(py, py + ph);
            c.draw_line(prev_x, prev_y, nx, ny, 2.2, col);
            prev_x = nx;
            prev_y = ny;
            i += stride;
        }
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
pub fn render_bode_png(title: &str, ac: &AcResult, path: &Path) -> Result<(), String> {
    let w = 1400u32;
    let h = 920u32;
    let mut c = Canvas::new(w, h, BG_OUTER);

    // Header
    c.fill_rect(0.0, 0.0, w as f32, 62.0, Color::rgb(14, 21, 34));
    c.draw_line(0.0, 62.0, w as f32, 62.0, 1.5, BORDER_COL);
    c.fill_rounded_rect(24.0, 16.0, 168.0, 30.0, 6.0, Color::rgb(26, 108, 86));
    c.draw_text("KIRCH BODE", 108.0, 24.0, 14.0, 1.8, TEXT_PRIMARY, TextAlign::Center);
    c.draw_text(
        &format!("{title}  -  AC Frequency Response V({}) / {}", ac.output_net, ac.input_source),
        212.0,
        22.0,
        16.0,
        1.6,
        TEXT_PRIMARY,
        TextAlign::Left,
    );

    // Right header badge with cutoff readout
    if let Some(fc) = ac.cutoff_3db_hz {
        let ph_str = ac
            .phase_at_cutoff_deg
            .map(|p| format!(" @ {:.1}°", p))
            .unwrap_or_default();
        let badge = format!("fc(-3dB) = {}{ph_str}", format_eng(fc, "Hz"));
        let bw = Canvas::measure_text(&badge, 13.0) + 28.0;
        let bx = (w as f32) - bw - 26.0;
        c.fill_rounded_rect(bx, 16.0, bw, 30.0, 6.0, BG_CARD);
        c.stroke_rounded_rect(bx, 16.0, bw, 30.0, 6.0, 1.2, CH_COLORS[0]);
        c.draw_text(&badge, bx + bw * 0.5, 24.0, 13.0, 1.5, CH_COLORS[0], TextAlign::Center);
    }

    if ac.freqs_hz.len() < 2 {
        return c.save_png(path);
    }

    let px = 108.0_f32;
    let pw = (w as f32) - px - 46.0;
    let mag_y = 86.0_f32;
    let mag_h = 380.0_f32;
    let ph_y = mag_y + mag_h + 44.0;
    let ph_h = 330.0_f32;

    c.fill_rounded_rect(px, mag_y, pw, mag_h, 6.0, BG_PLOT);
    c.stroke_rounded_rect(px, mag_y, pw, mag_h, 6.0, 1.5, BORDER_COL);
    c.fill_rounded_rect(px, ph_y, pw, ph_h, 6.0, BG_PLOT);
    c.stroke_rounded_rect(px, ph_y, pw, ph_h, 6.0, 1.5, BORDER_COL);

    let log_f0 = ac.freqs_hz[0].max(1e-3).log10();
    let Some(&last_f) = ac.freqs_hz.last() else {
        return c.save_png(path);
    };
    let log_f1 = last_f.max(1e-3).log10();
    let map_f = |f: f64| -> f32 {
        px + (((f.log10() - log_f0) / (log_f1 - log_f0).max(1e-9)) as f32) * pw
    };

    // Logarithmic decade gridlines (shared by both Magnitude & Phase panes)
    let dec_start = log_f0.floor() as i32;
    let dec_end = log_f1.ceil() as i32;
    for dec in dec_start..=dec_end {
        let base = 10.0_f64.powi(dec);
        for m in 1..=9 {
            let f = base * (m as f64);
            let lf = f.log10();
            if lf < log_f0 - 1e-6 || lf > log_f1 + 1e-6 {
                continue;
            }
            let sx = map_f(f);
            let col = if m == 1 { GRID_MAJOR } else { GRID_MINOR };
            c.draw_line(sx, mag_y + 1.0, sx, mag_y + mag_h - 1.0, 1.0, col);
            c.draw_line(sx, ph_y + 1.0, sx, ph_y + ph_h - 1.0, 1.0, col);
            if m == 1 {
                c.draw_text(
                    &format_eng(f, "Hz"),
                    sx,
                    ph_y + ph_h + 16.0,
                    12.0,
                    1.3,
                    TEXT_MUTED,
                    TextAlign::Center,
                );
            }
        }
    }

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

    let mut dby = db_lo;
    let mut guard = 0;
    while dby <= db_hi + db_step * 1e-6 && guard < 30 {
        let sy = map_db(dby);
        let is_zero = dby.abs() < 1e-4;
        c.draw_line(px + 1.0, sy, px + pw - 1.0, sy, if is_zero { 1.4 } else { 1.0 }, if is_zero { ZERO_LINE } else { GRID_MAJOR });
        c.draw_text(&format_tick(dby, "dB"), px - 12.0, sy - 6.0, 12.0, 1.3, TEXT_MUTED, TextAlign::Right);
        dby += db_step;
        guard += 1;
    }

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

    let mut phy = ph_lo;
    guard = 0;
    while phy <= ph_hi + 1e-4 && guard < 20 {
        let sy = map_ph(phy);
        let is_zero = phy.abs() < 1e-4;
        c.draw_line(px + 1.0, sy, px + pw - 1.0, sy, if is_zero { 1.4 } else { 1.0 }, if is_zero { ZERO_LINE } else { GRID_MAJOR });
        c.draw_text(&format_tick(phy, "°"), px - 12.0, sy - 6.0, 12.0, 1.3, TEXT_MUTED, TextAlign::Right);
        phy += ph_step;
        guard += 1;
    }

    // Draw Magnitude trace
    let mag_col = CH_COLORS[1]; // Cyan
    for i in 1..ac.freqs_hz.len() {
        let x0 = map_f(ac.freqs_hz[i - 1]);
        let y0 = map_db(ac.mag_db[i - 1]);
        let x1 = map_f(ac.freqs_hz[i]);
        let y1 = map_db(ac.mag_db[i]);
        c.draw_line(x0, y0, x1, y1, 5.5, mag_col.with_alpha(50));
    }
    for i in 1..ac.freqs_hz.len() {
        let x0 = map_f(ac.freqs_hz[i - 1]);
        let y0 = map_db(ac.mag_db[i - 1]);
        let x1 = map_f(ac.freqs_hz[i]);
        let y1 = map_db(ac.mag_db[i]);
        c.draw_line(x0, y0, x1, y1, 2.4, mag_col);
    }

    // Draw Phase trace
    let ph_col = CH_COLORS[3]; // Coral
    for i in 1..ac.freqs_hz.len() {
        let x0 = map_f(ac.freqs_hz[i - 1]);
        let y0 = map_ph(ac.phase_deg[i - 1]);
        let x1 = map_f(ac.freqs_hz[i]);
        let y1 = map_ph(ac.phase_deg[i]);
        c.draw_line(x0, y0, x1, y1, 5.5, ph_col.with_alpha(50));
    }
    for i in 1..ac.freqs_hz.len() {
        let x0 = map_f(ac.freqs_hz[i - 1]);
        let y0 = map_ph(ac.phase_deg[i - 1]);
        let x1 = map_f(ac.freqs_hz[i]);
        let y1 = map_ph(ac.phase_deg[i]);
        c.draw_line(x0, y0, x1, y1, 2.4, ph_col);
    }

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
pub fn render_dc_sweep_png(title: &str, dc: &DcSweepResult, path: &Path) -> Result<(), String> {
    let w = 1300u32;
    let h = 760u32;
    let mut c = Canvas::new(w, h, BG_OUTER);

    c.fill_rect(0.0, 0.0, w as f32, 60.0, Color::rgb(14, 21, 34));
    c.draw_line(0.0, 60.0, w as f32, 60.0, 1.5, BORDER_COL);
    c.fill_rounded_rect(24.0, 15.0, 150.0, 30.0, 6.0, Color::rgb(108, 66, 26));
    c.draw_text("KIRCH DC", 99.0, 23.0, 14.0, 1.8, TEXT_PRIMARY, TextAlign::Center);
    c.draw_text(
        &format!("{title}  -  DC Sweep ({})", dc.source_name),
        192.0,
        22.0,
        16.0,
        1.6,
        TEXT_PRIMARY,
        TextAlign::Left,
    );

    let px = 104.0_f32;
    let py = 84.0_f32;
    let pw = (w as f32) - px - 44.0;
    let ph = (h as f32) - py - 84.0;

    c.fill_rounded_rect(px, py, pw, ph, 6.0, BG_PLOT);
    c.stroke_rounded_rect(px, py, pw, ph, 6.0, 1.5, BORDER_COL);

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

    let mut tx = (x_min / x_step).ceil() * x_step;
    let mut guard = 0;
    while tx <= x_max + x_step * 1e-6 && guard < 30 {
        let sx = map_x(tx);
        c.draw_line(sx, py + 1.0, sx, py + ph - 1.0, 1.0, GRID_MAJOR);
        c.draw_text(&format_tick(tx, "V"), sx, py + ph + 14.0, 12.0, 1.3, TEXT_MUTED, TextAlign::Center);
        tx += x_step;
        guard += 1;
    }

    let mut ty = y_min;
    guard = 0;
    while ty <= y_max + y_step * 1e-6 && guard < 30 {
        let sy = map_y(ty);
        c.draw_line(px + 1.0, sy, px + pw - 1.0, sy, 1.0, GRID_MAJOR);
        c.draw_text(&format_tick(ty, "V"), px - 12.0, sy - 6.0, 12.0, 1.3, TEXT_MUTED, TextAlign::Right);
        ty += y_step;
        guard += 1;
    }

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
pub fn render_noise_png(
    title: &str,
    noise: &NoiseResult,
    path: &Path,
) -> Result<(), String> {
    let w = 1400u32;
    let h = 820u32;
    let mut c = Canvas::new(w, h, BG_OUTER);

    c.fill_rect(0.0, 0.0, w as f32, 62.0, BG_CARD);
    c.draw_line(0.0, 62.0, w as f32, 62.0, 1.5, BORDER_COL);
    c.fill_rounded_rect(22.0, 16.0, 186.0, 30.0, 6.0, Color::rgb(96, 36, 128));
    c.draw_text("KIRCH NOISE", 115.0, 24.0, 13.5, 1.8, TEXT_PRIMARY, TextAlign::Center);
    c.draw_text(
        &format!("{title}  —  Output Noise PSD V({})", noise.output_net),
        226.0,
        22.0,
        16.0,
        1.6,
        TEXT_PRIMARY,
        TextAlign::Left,
    );

    let badge = format!(
        "RMS = {:.3} uVrms  |  SNR = {:.1} dB",
        noise.total_rms_uv, noise.snr_db
    );
    let bw = Canvas::measure_text(&badge, 13.0) + 28.0;
    let bx = (w as f32) - bw - 26.0;
    c.fill_rounded_rect(bx, 16.0, bw, 30.0, 6.0, BG_CARD);
    c.stroke_rounded_rect(bx, 16.0, bw, 30.0, 6.0, 1.2, CH_COLORS[2]);
    c.draw_text(&badge, bx + bw * 0.5, 24.0, 13.0, 1.5, CH_COLORS[2], TextAlign::Center);

    if noise.freqs_hz.len() < 2 {
        return c.save_png(path);
    }

    let px = 114.0_f32;
    let py = 86.0_f32;
    let pw = (w as f32) - px - 46.0;
    let ph = (h as f32) - py - 132.0;

    c.fill_rounded_rect(px, py, pw, ph, 6.0, BG_PLOT);
    c.stroke_rounded_rect(px, py, pw, ph, 6.0, 1.5, BORDER_COL);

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

    for dec in (log_f0.floor() as i32)..=(log_f1.ceil() as i32) {
        let base = 10.0_f64.powi(dec);
        for m in 1..=9 {
            let f = base * (m as f64);
            let lf = f.log10();
            if lf < log_f0 - 1e-6 || lf > log_f1 + 1e-6 {
                continue;
            }
            let sx = map_f(f);
            let col = if m == 1 { GRID_MAJOR } else { GRID_MINOR };
            c.draw_line(sx, py + 1.0, sx, py + ph - 1.0, 1.0, col);
            if m == 1 {
                c.draw_text(&format_eng(f, "Hz"), sx, py + ph + 14.0, 12.0, 1.3, TEXT_MUTED, TextAlign::Center);
            }
        }
    }

    for dec in (ly_lo as i32)..=(ly_hi as i32) {
        let v = 10.0_f64.powi(dec);
        let sy = map_y(v);
        c.draw_line(px + 1.0, sy, px + pw - 1.0, sy, 1.0, GRID_MAJOR);
        let lbl = if v >= 1.0 { format!("{v:.0}") } else { format!("{v:.2}") };
        c.draw_text(&lbl, px - 12.0, sy - 6.0, 12.0, 1.3, TEXT_MUTED, TextAlign::Right);
    }

    let col = Color::rgb(198, 120, 255);
    for i in 1..noise.freqs_hz.len() {
        let x0 = map_f(noise.freqs_hz[i - 1]);
        let y0 = map_y(noise.spot_nv_rt_hz[i - 1]);
        let x1 = map_f(noise.freqs_hz[i]);
        let y1 = map_y(noise.spot_nv_rt_hz[i]);
        c.draw_line(x0, y0, x1, y1, 5.5, col.with_alpha(55));
    }
    for i in 1..noise.freqs_hz.len() {
        let x0 = map_f(noise.freqs_hz[i - 1]);
        let y0 = map_y(noise.spot_nv_rt_hz[i - 1]);
        let x1 = map_f(noise.freqs_hz[i]);
        let y1 = map_y(noise.spot_nv_rt_hz[i]);
        c.draw_line(x0, y0, x1, y1, 2.4, col);
    }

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
pub fn render_fft_png(title: &str, fft: &FftResult, path: &Path) -> Result<(), String> {
    let w = 1400u32;
    let h = 820u32;
    let mut c = Canvas::new(w, h, BG_OUTER);

    c.fill_rect(0.0, 0.0, w as f32, 62.0, BG_CARD);
    c.draw_line(0.0, 62.0, w as f32, 62.0, 1.5, BORDER_COL);
    c.fill_rounded_rect(22.0, 16.0, 164.0, 30.0, 6.0, Color::rgb(16, 110, 136));
    c.draw_text("KIRCH FFT", 104.0, 24.0, 13.5, 1.8, TEXT_PRIMARY, TextAlign::Center);
    c.draw_text(
        &format!("{title}  —  FFT Spectrum V({})", fft.net_name),
        204.0,
        22.0,
        16.0,
        1.6,
        TEXT_PRIMARY,
        TextAlign::Left,
    );

    let badge = format!(
        "THD = {:.2}% ({:.1} dB)  |  SFDR = {:.1} dB  |  ENOB = {:.1} bit",
        fft.thd_pct, fft.thd_db, fft.sfdr_db, fft.enob_bits
    );
    let bw = Canvas::measure_text(&badge, 12.5) + 28.0;
    let bx = (w as f32) - bw - 24.0;
    c.fill_rounded_rect(bx, 16.0, bw, 30.0, 6.0, BG_PLOT);
    c.stroke_rounded_rect(bx, 16.0, bw, 30.0, 6.0, 1.2, CH_COLORS[0]);
    c.draw_text(&badge, bx + bw * 0.5, 24.0, 12.5, 1.4, CH_COLORS[0], TextAlign::Center);

    if fft.freqs_hz.len() < 4 {
        return c.save_png(path);
    }

    let px = 112.0_f32;
    let py = 86.0_f32;
    let pw = (w as f32) - px - 46.0;
    let ph = (h as f32) - py - 120.0;

    c.fill_rounded_rect(px, py, pw, ph, 6.0, BG_PLOT);
    c.stroke_rounded_rect(px, py, pw, ph, 6.0, 1.5, BORDER_COL);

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

    // Horizontal dBV gridlines
    let (_, _, db_step) = nice_bounds(db_lo, db_hi, 6);
    let mut yv = (db_lo / db_step).ceil() * db_step;
    let mut guard = 0;
    while yv <= db_hi + 1e-4 && guard < 24 {
        let sy = map_y(yv);
        c.draw_line(px + 1.0, sy, px + pw - 1.0, sy, 1.0, GRID_MAJOR);
        c.draw_text(&format!("{yv:.0}dBV"), px - 10.0, sy - 6.0, 12.0, 1.2, TEXT_MUTED, TextAlign::Right);
        yv += db_step;
        guard += 1;
    }

    // Vertical frequency gridlines
    let (_, _, f_step) = nice_bounds(0.0, f_max, 8);
    let mut fv = f_step;
    guard = 0;
    while fv <= f_max + 1e-4 && guard < 24 {
        let sx = map_x(fv);
        c.draw_line(sx, py + 1.0, sx, py + ph - 1.0, 1.0, GRID_MAJOR);
        c.draw_text(&format_eng(fv, "Hz"), sx, py + ph + 14.0, 12.0, 1.3, TEXT_MUTED, TextAlign::Center);
        fv += f_step;
        guard += 1;
    }

    // Plot spectrum curve
    let col = CH_COLORS[1];
    let mut prev: Option<(f32, f32)> = None;
    for (&f, &db) in fft.freqs_hz.iter().zip(fft.mag_dbv.iter()).skip(1) {
        if f > f_max {
            break;
        }
        let x = map_x(f);
        let y = map_y(db);
        if let Some((x0, y0)) = prev {
            c.draw_line(x0, y0, x, y, 4.5, col.with_alpha(50));
            c.draw_line(x0, y0, x, y, 2.0, col);
        }
        prev = Some((x, y));
    }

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
pub fn render_pdn_png(title: &str, pdn: &PdnResult, path: &Path) -> Result<(), String> {
    let w = 1400u32;
    let h = 820u32;
    let mut c = Canvas::new(w, h, BG_OUTER);

    c.fill_rect(0.0, 0.0, w as f32, 62.0, BG_CARD);
    c.draw_line(0.0, 62.0, w as f32, 62.0, 1.5, BORDER_COL);
    c.fill_rounded_rect(22.0, 16.0, 164.0, 30.0, 6.0, Color::rgb(18, 94, 148));
    c.draw_text("KIRCH PDN", 104.0, 24.0, 13.5, 1.8, TEXT_PRIMARY, TextAlign::Center);
    c.draw_text(
        &format!("{title}  —  PDN Impedance |Z({})|", pdn.rail_net),
        204.0,
        22.0,
        16.0,
        1.6,
        TEXT_PRIMARY,
        TextAlign::Left,
    );

    let badge = format!(
        "Zmin={:.3}Ω @ {} | Zmax={:.3}Ω @ {} | Ztgt={:.3}Ω [{}]",
        pdn.z_min_ohm,
        format_eng(pdn.f_min_hz, "Hz"),
        pdn.z_max_ohm,
        format_eng(pdn.f_max_hz, "Hz"),
        pdn.z_target_ohm,
        if pdn.exceeds_target { "OVER" } else { "PASS" }
    );
    let badge_col = if pdn.exceeds_target {
        Color::rgb(248, 81, 73)
    } else {
        CH_COLORS[2]
    };
    let bw = Canvas::measure_text(&badge, 11.5) + 24.0;
    let bx = (w as f32) - bw - 22.0;
    c.fill_rounded_rect(bx, 16.0, bw, 30.0, 6.0, BG_PLOT);
    c.stroke_rounded_rect(bx, 16.0, bw, 30.0, 6.0, 1.2, badge_col);
    c.draw_text(&badge, bx + bw * 0.5, 24.0, 11.5, 1.3, badge_col, TextAlign::Center);

    let px = 112.0_f32;
    let py = 86.0_f32;
    let pw = (w as f32) - px - 42.0;
    let ph = (h as f32) - py - 86.0;
    c.fill_rounded_rect(px, py, pw, ph, 6.0, BG_PLOT);
    c.stroke_rounded_rect(px, py, pw, ph, 6.0, 1.2, BORDER_COL);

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

    for dec in (log_f0.floor() as i32)..=(log_f1.ceil() as i32) {
        let base = 10.0_f64.powi(dec);
        for m in 1..=9 {
            let f = base * (m as f64);
            let lf = f.log10();
            if lf < log_f0 - 1e-6 || lf > log_f1 + 1e-6 {
                continue;
            }
            let sx = map_f(f);
            c.draw_line(sx, py + 1.0, sx, py + ph - 1.0, 1.0, if m == 1 { GRID_MAJOR } else { GRID_MINOR });
            if m == 1 {
                c.draw_text(&format_eng(f, "Hz"), sx, py + ph + 14.0, 12.0, 1.3, TEXT_MUTED, TextAlign::Center);
            }
        }
    }
    for dec in (ly_lo as i32)..=(ly_hi as i32) {
        let v = 10.0_f64.powi(dec);
        let sy = map_z(v);
        c.draw_line(px + 1.0, sy, px + pw - 1.0, sy, 1.0, GRID_MAJOR);
        let lbl = if v >= 1.0 { format!("{v:.0}Ω") } else { format!("{v:.3}Ω") };
        c.draw_text(&lbl, px - 10.0, sy - 6.0, 12.0, 1.3, TEXT_MUTED, TextAlign::Right);
    }

    // Target impedance horizontal red dashed reference line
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

    // Impedance curve with glow
    let col = CH_COLORS[1];
    for i in 1..pdn.points.len() {
        let (x0, y0) = (map_f(pdn.points[i - 1].freq_hz), map_z(pdn.points[i - 1].z_ohm));
        let (x1, y1) = (map_f(pdn.points[i].freq_hz), map_z(pdn.points[i].z_ohm));
        c.draw_line(x0, y0, x1, y1, 5.2, col.with_alpha(55));
        c.draw_line(x0, y0, x1, y1, 2.4, col);
    }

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
