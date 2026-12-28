//! Core math primitives: complex numbers, 2D geometry, engineering units, and LU linear solvers.

use std::fmt;
use std::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

/// Ultra-compact `Vec`-backed string map avoiding `BTreeMap<String, String>` monomorphization bloat.
#[derive(Debug, Clone, Default)]
pub(crate) struct StrMap(Vec<(String, String)>);

impl StrMap {
    pub fn new() -> Self {
        Self(Vec::new())
    }

    #[inline(never)]
    pub fn insert(&mut self, k: String, v: String) {
        if let Some((_, val)) = self.0.iter_mut().find(|(ek, _)| ek == &k) {
            *val = v;
        } else {
            self.0.push((k, v));
        }
    }

    #[inline(never)]
    pub fn get(&self, k: &str) -> Option<&String> {
        self.0.iter().find(|(ek, _)| ek == k).map(|(_, v)| v)
    }

    pub fn contains_key(&self, k: &str) -> bool {
        self.get(k).is_some()
    }

    pub fn values(&self) -> impl Iterator<Item = &String> {
        self.0.iter().map(|(_, v)| v)
    }
}

impl<'a> IntoIterator for &'a StrMap {
    type Item = &'a (String, String);
    type IntoIter = std::slice::Iter<'a, (String, String)>;
    fn into_iter(self) -> Self::IntoIter {
        self.0.iter()
    }
}

/// Ultra-compact `Vec`-backed `String -> usize` map avoiding `BTreeMap<String, usize>` monomorphization bloat.
#[derive(Debug, Clone, Default)]
pub(crate) struct StrIdxMap(Vec<(String, usize)>);

impl StrIdxMap {
    pub fn new() -> Self {
        Self(Vec::new())
    }

    #[inline(never)]
    pub fn insert(&mut self, k: String, v: usize) {
        if let Some((_, val)) = self.0.iter_mut().find(|(ek, _)| ek == &k) {
            *val = v;
        } else {
            self.0.push((k, v));
        }
    }

    #[inline(never)]
    pub fn get(&self, k: &str) -> Option<&usize> {
        self.0.iter().find(|(ek, _)| ek == k).map(|(_, v)| v)
    }

    pub fn contains_key(&self, k: &str) -> bool {
        self.get(k).is_some()
    }

    #[inline(never)]
    pub fn get_or_insert(&mut self, k: String, default: usize) -> &mut usize {
        if let Some(pos) = self.0.iter().position(|(ek, _)| ek == &k) {
            return &mut self.0[pos].1;
        }
        self.0.push((k, default));
        let last = self.0.len() - 1;
        &mut self.0[last].1
    }
}

impl<'a> IntoIterator for &'a StrIdxMap {
    type Item = &'a (String, usize);
    type IntoIter = std::slice::Iter<'a, (String, usize)>;
    fn into_iter(self) -> Self::IntoIter {
        self.0.iter()
    }
}

impl FromIterator<(String, usize)> for StrIdxMap {
    fn from_iter<I: IntoIterator<Item = (String, usize)>>(iter: I) -> Self {
        let mut m = Self::new();
        for (k, v) in iter {
            m.insert(k, v);
        }
        m
    }
}

/// Double-precision complex number for AC frequency-domain circuit analysis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Complex64 {
    pub re: f64,
    pub im: f64,
}

impl Complex64 {
    pub const ZERO: Self = Self { re: 0.0, im: 0.0 };
    pub const ONE: Self = Self { re: 1.0, im: 0.0 };

    #[inline]
    pub const fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }

    #[inline]
    pub fn norm_sq(self) -> f64 {
        self.re * self.re + self.im * self.im
    }

    #[inline]
    pub fn abs(self) -> f64 {
        self.re.hypot(self.im)
    }

    #[inline]
    pub fn arg_rad(self) -> f64 {
        self.im.atan2(self.re)
    }

    #[inline]
    pub fn arg_deg(self) -> f64 {
        self.arg_rad().to_degrees()
    }

    #[inline]
    pub fn db(self) -> f64 {
        20.0 * self.abs().max(1e-30).log10()
    }
}

impl Add for Complex64 {
    type Output = Self;
    #[inline]
    fn add(self, rhs: Self) -> Self {
        Self::new(self.re + rhs.re, self.im + rhs.im)
    }
}

impl AddAssign for Complex64 {
    #[inline]
    fn add_assign(&mut self, rhs: Self) {
        self.re += rhs.re;
        self.im += rhs.im;
    }
}

impl Sub for Complex64 {
    type Output = Self;
    #[inline]
    fn sub(self, rhs: Self) -> Self {
        Self::new(self.re - rhs.re, self.im - rhs.im)
    }
}

impl SubAssign for Complex64 {
    #[inline]
    fn sub_assign(&mut self, rhs: Self) {
        self.re -= rhs.re;
        self.im -= rhs.im;
    }
}

impl Mul for Complex64 {
    type Output = Self;
    #[inline]
    fn mul(self, rhs: Self) -> Self {
        Self::new(
            self.re * rhs.re - self.im * rhs.im,
            self.re * rhs.im + self.im * rhs.re,
        )
    }
}

impl Div for Complex64 {
    type Output = Self;
    #[inline]
    fn div(self, rhs: Self) -> Self {
        // Smith's overflow-safe complex division
        if rhs.re.abs() >= rhs.im.abs() {
            let r = rhs.im / rhs.re;
            let denom = rhs.re + rhs.im * r;
            Self::new((self.re + self.im * r) / denom, (self.im - self.re * r) / denom)
        } else {
            let r = rhs.re / rhs.im;
            let denom = rhs.im + rhs.re * r;
            Self::new((self.re * r + self.im) / denom, (self.im * r - self.re) / denom)
        }
    }
}

impl Neg for Complex64 {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self {
        Self::new(-self.re, -self.im)
    }
}

/// 2D point in millimeters (for PCB) or schematic units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point {
    pub x: f64,
    pub y: f64,
}

impl Point {
    #[inline]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    #[inline]
    pub fn dist(self, other: Self) -> f64 {
        (self.x - other.x).hypot(self.y - other.y)
    }

    #[inline]
    pub fn rotate_deg(self, deg: f64) -> Self {
        let rad = deg.to_radians();
        let (s, c) = rad.sin_cos();
        Self::new(self.x * c - self.y * s, self.x * s + self.y * c)
    }

    #[inline]
    pub fn offset(self, dx: f64, dy: f64) -> Self {
        Self::new(self.x + dx, self.y + dy)
    }
}

/// Axis-aligned rectangle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rect {
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
}

impl Rect {
    #[inline]
    pub fn from_center(cx: f64, cy: f64, w: f64, h: f64) -> Self {
        Self {
            min_x: cx - w * 0.5,
            min_y: cy - h * 0.5,
            max_x: cx + w * 0.5,
            max_y: cy + h * 0.5,
        }
    }

    #[inline]
    pub fn new(x0: f64, y0: f64, x1: f64, y1: f64) -> Self {
        Self {
            min_x: x0.min(x1),
            min_y: y0.min(y1),
            max_x: x0.max(x1),
            max_y: y0.max(y1),
        }
    }

    #[inline]
    pub fn width(self) -> f64 {
        (self.max_x - self.min_x).max(0.0)
    }

    #[inline]
    pub fn height(self) -> f64 {
        (self.max_y - self.min_y).max(0.0)
    }

    #[inline]
    pub fn center(self) -> Point {
        Point::new((self.min_x + self.max_x) * 0.5, (self.min_y + self.max_y) * 0.5)
    }

    #[inline]
    pub fn expand(self, margin: f64) -> Self {
        Self {
            min_x: self.min_x - margin,
            min_y: self.min_y - margin,
            max_x: self.max_x + margin,
            max_y: self.max_y + margin,
        }
    }

    #[inline]
    pub fn intersects(self, other: Self) -> bool {
        self.min_x < other.max_x
            && self.max_x > other.min_x
            && self.min_y < other.max_y
            && self.max_y > other.min_y
    }

    #[inline]
    pub fn contains(self, p: Point) -> bool {
        p.x >= self.min_x && p.x <= self.max_x && p.y >= self.min_y && p.y <= self.max_y
    }

    /// Euclidean distance between two axis-aligned rectangles (0.0 if overlapping).
    pub fn dist_to_rect(self, other: Self) -> f64 {
        let dx = (self.min_x - other.max_x).max(other.min_x - self.max_x).max(0.0);
        let dy = (self.min_y - other.max_y).max(other.min_y - self.max_y).max(0.0);
        dx.hypot(dy)
    }

    /// Euclidean distance from a point to this rectangle (0.0 if inside).
    pub fn dist_to_point(self, p: Point) -> f64 {
        let dx = (self.min_x - p.x).max(p.x - self.max_x).max(0.0);
        let dy = (self.min_y - p.y).max(p.y - self.max_y).max(0.0);
        dx.hypot(dy)
    }
}

/// Shortest Euclidean distance from point `p` to segment `a`-`b`.
pub fn point_to_segment_dist(p: Point, a: Point, b: Point) -> f64 {
    let abx = b.x - a.x;
    let aby = b.y - a.y;
    let len_sq = abx * abx + aby * aby;
    if len_sq <= 1e-18 {
        return p.dist(a);
    }
    let t = (((p.x - a.x) * abx + (p.y - a.y) * aby) / len_sq).clamp(0.0, 1.0);
    let proj = Point::new(a.x + t * abx, a.y + t * aby);
    p.dist(proj)
}

fn orient2d(a: Point, b: Point, c: Point) -> f64 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

fn on_segment(a: Point, b: Point, p: Point) -> bool {
    p.x >= a.x.min(b.x) - 1e-12
        && p.x <= a.x.max(b.x) + 1e-12
        && p.y >= a.y.min(b.y) - 1e-12
        && p.y <= a.y.max(b.y) + 1e-12
}

/// Returns true if closed segments `a1-a2` and `b1-b2` intersect.
pub fn segments_intersect(a1: Point, a2: Point, b1: Point, b2: Point) -> bool {
    let d1 = orient2d(b1, b2, a1);
    let d2 = orient2d(b1, b2, a2);
    let d3 = orient2d(a1, a2, b1);
    let d4 = orient2d(a1, a2, b2);

    if ((d1 > 1e-12 && d2 < -1e-12) || (d1 < -1e-12 && d2 > 1e-12))
        && ((d3 > 1e-12 && d4 < -1e-12) || (d3 < -1e-12 && d4 > 1e-12))
    {
        return true;
    }
    if d1.abs() <= 1e-12 && on_segment(b1, b2, a1) {
        return true;
    }
    if d2.abs() <= 1e-12 && on_segment(b1, b2, a2) {
        return true;
    }
    if d3.abs() <= 1e-12 && on_segment(a1, a2, b1) {
        return true;
    }
    if d4.abs() <= 1e-12 && on_segment(a1, a2, b2) {
        return true;
    }
    false
}

/// Shortest Euclidean distance between two line segments `a1-a2` and `b1-b2`.
pub fn segment_to_segment_dist(a1: Point, a2: Point, b1: Point, b2: Point) -> f64 {
    if segments_intersect(a1, a2, b1, b2) {
        return 0.0;
    }
    point_to_segment_dist(a1, b1, b2)
        .min(point_to_segment_dist(a2, b1, b2))
        .min(point_to_segment_dist(b1, a1, a2))
        .min(point_to_segment_dist(b2, a1, a2))
}

/// Shortest Euclidean distance from segment `a-b` to axis-aligned rectangle `r`.
pub fn segment_to_rect_dist(a: Point, b: Point, r: Rect) -> f64 {
    if r.contains(a) || r.contains(b) {
        return 0.0;
    }
    let c0 = Point::new(r.min_x, r.min_y);
    let c1 = Point::new(r.max_x, r.min_y);
    let c2 = Point::new(r.max_x, r.max_y);
    let c3 = Point::new(r.min_x, r.max_y);
    segment_to_segment_dist(a, b, c0, c1)
        .min(segment_to_segment_dist(a, b, c1, c2))
        .min(segment_to_segment_dist(a, b, c2, c3))
        .min(segment_to_segment_dist(a, b, c3, c0))
}

/// Parse an engineering number with optional SI prefix and unit suffix.
/// Examples: "10k", "10kohm", "4.7uF", "100nF", "2.2mH", "1.5MHz", "500mA", "25.4mm", "90deg".
/// Returns the value scaled to the base SI unit (or millimeters for "mm" / "mil" -> mm).
pub fn parse_eng_value(raw: &str) -> Result<f64, String> {
    let s = raw.trim();
    if s.is_empty() {
        return Err("empty numeric value".to_string());
    }
    let bytes = s.as_bytes();
    let mut i = 0;
    if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
        i += 1;
    }
    let mut has_digit = false;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        has_digit = true;
        i += 1;
    }
    if i < bytes.len() && bytes[i] == b'.' {
        i += 1;
        while i < bytes.len() && bytes[i].is_ascii_digit() {
            has_digit = true;
            i += 1;
        }
    }
    // Optional scientific notation exponent (e.g. 1e-6, 2.5E3)
    let exp_start = i;
    if i < bytes.len() && (bytes[i] == b'e' || bytes[i] == b'E') {
        let mut j = i + 1;
        if j < bytes.len() && (bytes[j] == b'+' || bytes[j] == b'-') {
            j += 1;
        }
        let mut exp_digits = false;
        while j < bytes.len() && bytes[j].is_ascii_digit() {
            exp_digits = true;
            j += 1;
        }
        if exp_digits {
            i = j;
        } else {
            i = exp_start;
        }
    }
    if !has_digit {
        return Err(format!("invalid numeric literal '{raw}'"));
    }
    let num: f64 = s[..i]
        .parse()
        .map_err(|_| format!("failed to parse number in '{raw}'"))?;
    let suffix = s[i..].trim();
    if suffix.is_empty() {
        return Ok(num);
    }

    // Special physical/PCB units
    match suffix {
        "mm" => return Ok(num),
        "cm" => return Ok(num * 10.0),
        "mil" => return Ok(num * 0.0254),
        "in" => return Ok(num * 25.4),
        "deg" => return Ok(num),
        "rad" => return Ok(num.to_degrees()),
        "%" => return Ok(num * 0.01),
        "oz" | "OZ" => return Ok(num),
        "C" | "degC" | "°C" => return Ok(num),
        _ => {}
    }

    // Strip known base unit tails so only the SI prefix remains
    if suffix.len() >= 3 && suffix.as_bytes()[..3].eq_ignore_ascii_case(b"meg") {
        return Ok(num * 1e6);
    }
    if suffix.eq_ignore_ascii_case("ppm")
        || suffix.eq_ignore_ascii_case("ppm/c")
        || suffix.eq_ignore_ascii_case("ppm/k")
    {
        return Ok(num * 1e-6);
    }
    // Check base units without prefix first
    if matches!(
        suffix,
        "V" | "v" | "A" | "a" | "F" | "f" | "H" | "h" | "Hz" | "hz" | "s" | "W" | "w" | "ohm" | "Ohm" | "OHM" | "ohms" | "OHMS" | "Ω" | "R"
    ) {
        return Ok(num);
    }

    // Extract single-char SI prefix (handle 'µ' / 'μ' UTF-8)
    let mut chars = suffix.chars();
    let Some(first) = chars.next() else {
        return Ok(num);
    };
    let rest = chars.as_str();

    // Ensure rest is empty or a valid electrical unit
    let rest_valid = rest.is_empty()
        || matches!(rest, "Ω" | "ω")
        || ["v", "a", "f", "h", "hz", "s", "w", "ohm", "ohms", "r"]
            .iter()
            .any(|u| rest.eq_ignore_ascii_case(u));
    if !rest_valid {
        return Err(format!("unknown unit suffix '{suffix}' in '{raw}'"));
    }

    let scale = match first {
        'f' => 1e-15,
        'p' => 1e-12,
        'n' => 1e-9,
        'u' | 'µ' | 'μ' => 1e-6,
        'm' => 1e-3,
        'k' | 'K' => 1e3,
        'M' => 1e6,
        'G' => 1e9,
        'T' => 1e12,
        _ => return Err(format!("unknown SI prefix '{first}' in '{raw}'")),
    };
    Ok(num * scale)
}

/// Format an electrical value in compact engineering notation with unit.
pub fn format_eng(val: f64, unit: &str) -> String {
    if !val.is_finite() {
        return format!("NaN{unit}");
    }
    let abs = val.abs();
    if abs == 0.0 {
        return format!("0{unit}");
    }
    let (scale, prefix) = if abs >= 1e9 {
        (1e-9, "G")
    } else if abs >= 1e6 {
        (1e-6, "M")
    } else if abs >= 1e3 {
        (1e-3, "k")
    } else if abs >= 1.0 {
        (1.0, "")
    } else if abs >= 1e-3 {
        (1e3, "m")
    } else if abs >= 1e-6 {
        (1e6, "u")
    } else if abs >= 1e-9 {
        (1e9, "n")
    } else {
        (1e12, "p")
    };
    let scaled = val * scale;
    let text = if (scaled - scaled.round()).abs() < 1e-6 && scaled.abs() < 1000.0 {
        format!("{:.0}", scaled)
    } else if scaled.abs() >= 100.0 {
        format!("{:.1}", scaled)
    } else if scaled.abs() >= 10.0 {
        format!("{:.2}", scaled)
    } else {
        format!("{:.3}", scaled)
    };
    // Trim redundant trailing zeros after decimal point
    let trimmed = if text.contains('.') {
        text.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        text
    };
    format!("{trimmed}{prefix}{unit}")
}

/// Solve real dense linear system `A * x = b` via Gaussian elimination with scaled partial pivoting.
/// `a` is row-major `n x n`, `b` has length `n`.
pub fn solve_linear_real(n: usize, a: &[f64], b: &[f64]) -> Result<Vec<f64>, String> {
    if n == 0 {
        return Ok(Vec::new());
    }
    if a.len() != n * n || b.len() != n {
        return Err("linear system dimension mismatch".to_string());
    }
    let mut mat = a.to_vec();
    let mut rhs = b.to_vec();

    // Row equilibration scales
    let mut row_scale = vec![1.0_f64; n];
    for (i, rs) in row_scale.iter_mut().enumerate() {
        let mut max_val = 0.0_f64;
        let row = &mat[i * n..(i + 1) * n];
        for &v in row {
            max_val = max_val.max(v.abs());
        }
        if max_val < 1e-30 {
            return Err(format!("singular matrix: zero row {i}"));
        }
        *rs = 1.0 / max_val;
    }

    for k in 0..n {
        // Select pivot maximizing scaled magnitude
        let mut pivot_row = k;
        let mut best_score = 0.0_f64;
        for (i, &rs) in row_scale.iter().enumerate().skip(k) {
            let score = mat[i * n + k].abs() * rs;
            if score > best_score {
                best_score = score;
                pivot_row = i;
            }
        }
        if best_score < 1e-24 {
            return Err(format!("singular or ill-conditioned matrix at pivot {k}"));
        }
        if pivot_row != k {
            for j in k..n {
                mat.swap(k * n + j, pivot_row * n + j);
            }
            rhs.swap(k, pivot_row);
            row_scale.swap(k, pivot_row);
        }

        let pivot = mat[k * n + k];
        for i in (k + 1)..n {
            let factor = mat[i * n + k] / pivot;
            if factor == 0.0 {
                continue;
            }
            mat[i * n + k] = 0.0;
            for j in (k + 1)..n {
                mat[i * n + j] -= factor * mat[k * n + j];
            }
            rhs[i] -= factor * rhs[k];
        }
    }

    // Back substitution
    let mut x = vec![0.0_f64; n];
    for i in (0..n).rev() {
        let mut sum = rhs[i];
        for j in (i + 1)..n {
            sum -= mat[i * n + j] * x[j];
        }
        x[i] = sum / mat[i * n + i];
        if !x[i].is_finite() {
            return Err(format!("non-finite solution at index {i}"));
        }
    }
    Ok(x)
}

/// Solve complex dense linear system `A * x = b` via Gaussian elimination with scaled partial pivoting.
pub fn solve_linear_complex(n: usize, a: &[Complex64], b: &[Complex64]) -> Result<Vec<Complex64>, String> {
    if n == 0 {
        return Ok(Vec::new());
    }
    if a.len() != n * n || b.len() != n {
        return Err("complex linear system dimension mismatch".to_string());
    }
    let mut mat = a.to_vec();
    let mut rhs = b.to_vec();

    let mut row_scale = vec![1.0_f64; n];
    for (i, rs) in row_scale.iter_mut().enumerate() {
        let mut max_val = 0.0_f64;
        for &v in &mat[i * n..(i + 1) * n] {
            max_val = max_val.max(v.abs());
        }
        if max_val < 1e-30 {
            return Err(format!("singular complex matrix: zero row {i}"));
        }
        *rs = 1.0 / max_val;
    }

    for k in 0..n {
        let mut pivot_row = k;
        let mut best_score = 0.0_f64;
        for (i, &rs) in row_scale.iter().enumerate().skip(k) {
            let score = mat[i * n + k].abs() * rs;
            if score > best_score {
                best_score = score;
                pivot_row = i;
            }
        }
        if best_score < 1e-24 {
            return Err(format!("singular complex matrix at pivot {k}"));
        }
        if pivot_row != k {
            for j in k..n {
                mat.swap(k * n + j, pivot_row * n + j);
            }
            rhs.swap(k, pivot_row);
            row_scale.swap(k, pivot_row);
        }

        let pivot = mat[k * n + k];
        for i in (k + 1)..n {
            let factor = mat[i * n + k] / pivot;
            if factor.norm_sq() == 0.0 {
                continue;
            }
            mat[i * n + k] = Complex64::ZERO;
            for j in (k + 1)..n {
                let prod = factor * mat[k * n + j];
                mat[i * n + j] -= prod;
            }
            let rhs_prod = factor * rhs[k];
            rhs[i] -= rhs_prod;
        }
    }

    let mut x = vec![Complex64::ZERO; n];
    for i in (0..n).rev() {
        let mut sum = rhs[i];
        for j in (i + 1)..n {
            sum -= mat[i * n + j] * x[j];
        }
        x[i] = sum / mat[i * n + i];
        if !x[i].re.is_finite() || !x[i].im.is_finite() {
            return Err(format!("non-finite complex solution at index {i}"));
        }
    }
    Ok(x)
}

/// In-place iterative Radix-2 Cooley-Tukey Fast Fourier Transform (length must be a power of 2).
pub fn fft_radix2(buf: &mut [Complex64]) {
    let n = buf.len();
    if n <= 1 || !n.is_power_of_two() {
        return;
    }
    // Bit-reversal permutation
    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while (j & bit) != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            buf.swap(i, j);
        }
    }
    // Butterfly stages
    let mut len = 2usize;
    while len <= n {
        let half = len >> 1;
        let ang = -std::f64::consts::TAU / (len as f64);
        let wlen = Complex64::new(ang.cos(), ang.sin());
        let mut start = 0usize;
        while start < n {
            let mut w = Complex64::ONE;
            for k in 0..half {
                let u = buf[start + k];
                let v = buf[start + k + half] * w;
                buf[start + k] = u + v;
                buf[start + k + half] = u - v;
                w = w * wlen;
            }
            start += len;
        }
        len <<= 1;
    }
}

/// Compact, zero-allocation Shell sort avoiding `core::slice::sort` monomorphization bloat.
pub fn compact_sort_by<T, F>(slice: &mut [T], mut cmp: F)
where
    F: FnMut(&T, &T) -> std::cmp::Ordering,
{
    let n = slice.len();
    if n < 2 {
        return;
    }
    let mut gap = 1usize;
    while gap < n / 3 {
        gap = gap * 3 + 1;
    }
    while gap > 0 {
        for i in gap..n {
            let mut j = i;
            while j >= gap && cmp(&slice[j - gap], &slice[j]) == std::cmp::Ordering::Greater {
                slice.swap(j - gap, j);
                j -= gap;
            }
        }
        gap /= 3;
    }
}

/// Compact, zero-allocation ascending sort for `Ord` elements.
pub fn compact_sort<T: Ord>(slice: &mut [T]) {
    compact_sort_by(slice, Ord::cmp);
}

impl fmt::Display for Point {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "({:.3}mm, {:.3}mm)", self.x, self.y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_eng_values() {
        assert!((parse_eng_value("10k").unwrap() - 10_000.0).abs() < 1e-9);
        assert!((parse_eng_value("4.7uF").unwrap() - 4.7e-6).abs() < 1e-15);
        assert!((parse_eng_value("100nF").unwrap() - 1e-7).abs() < 1e-16);
        assert!((parse_eng_value("2.2mH").unwrap() - 2.2e-3).abs() < 1e-12);
        assert!((parse_eng_value("1.5MHz").unwrap() - 1.5e6).abs() < 1e-6);
        assert!((parse_eng_value("100mil").unwrap() - 2.54).abs() < 1e-9);
        assert_eq!(format_eng(10_000.0, "Ω"), "10kΩ");
        assert_eq!(format_eng(1e-7, "F"), "100nF");
    }

    #[test]
    fn test_linear_real_solver() {
        // 2x + y = 5, x + 3y = 10 => x = 1, y = 3
        let a = [2.0, 1.0, 1.0, 3.0];
        let b = [5.0, 10.0];
        let x = solve_linear_real(2, &a, &b).unwrap();
        assert!((x[0] - 1.0).abs() < 1e-12);
        assert!((x[1] - 3.0).abs() < 1e-12);
    }

    #[test]
    fn test_linear_complex_solver() {
        // (1 + j) z = 2 => z = 1 - j
        let a = [Complex64::new(1.0, 1.0)];
        let b = [Complex64::new(2.0, 0.0)];
        let x = solve_linear_complex(1, &a, &b).unwrap();
        assert!((x[0].re - 1.0).abs() < 1e-12);
        assert!((x[0].im + 1.0).abs() < 1e-12);
    }

    #[test]
    fn test_geometry_distances() {
        let d = segment_to_segment_dist(
            Point::new(0.0, 0.0),
            Point::new(10.0, 0.0),
            Point::new(0.0, 2.0),
            Point::new(10.0, 2.0),
        );
        assert!((d - 2.0).abs() < 1e-12);

        let d_cross = segment_to_segment_dist(
            Point::new(0.0, 0.0),
            Point::new(10.0, 10.0),
            Point::new(0.0, 10.0),
            Point::new(10.0, 0.0),
        );
        assert_eq!(d_cross, 0.0);

        let r = Rect::from_center(5.0, 5.0, 2.0, 2.0);
        let ds = segment_to_rect_dist(Point::new(0.0, 5.0), Point::new(2.0, 5.0), r);
        assert!((ds - 2.0).abs() < 1e-12);
    }
}
