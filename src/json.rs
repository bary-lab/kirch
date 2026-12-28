//! Zero-dependency RFC 8259 JSON parser and serializer for CLI output and MCP JSON-RPC.

use std::fmt::{self, Write as _};

#[derive(Debug, Clone, PartialEq)]
pub enum Json {
    Null,
    Bool(bool),
    Number(f64),
    Str(String),
    Array(Vec<Json>),
    Object(Vec<(String, Json)>),
}

impl Json {
    #[inline(never)]
    pub fn obj(entries: Vec<(&str, Json)>) -> Self {
        Self::Object(entries.into_iter().map(|(k, v)| (k.to_string(), v)).collect())
    }

    /// Ultra-compact object constructor taking pipe-delimited keys and a flat value vector
    /// (eliminates per-key `&str` pointer tables & `(&str, Json)` tuple bloat in `__TEXT`/`__DATA_CONST`).
    #[inline(never)]
    pub fn kv(keys: &str, vals: Vec<Json>) -> Self {
        Self::Object(
            keys.split('|')
                .zip(vals)
                .map(|(k, v)| (k.to_string(), v))
                .collect(),
        )
    }

    #[inline(never)]
    pub fn kv_push(out: &mut Vec<Json>, keys: &str, vals: Vec<Json>) {
        out.push(Self::kv(keys, vals));
    }

    #[inline(never)]
    pub fn str_arr(items: &[String]) -> Self {
        let mut out = Vec::with_capacity(items.len());
        for s in items {
            out.push(Self::Str(s.clone()));
        }
        Self::Array(out)
    }

    #[inline(never)]
    pub fn s(v: &str) -> Self {
        Self::Str(v.to_string())
    }

    pub fn str_val(s: impl Into<String>) -> Self {
        Self::Str(s.into())
    }

    #[inline(never)]
    pub fn get(&self, key: &str) -> Option<&Json> {
        match self {
            Json::Object(entries) => entries.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Json::Str(s) => Some(s.as_str()),
            _ => None,
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Json::Number(n) => Some(*n),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Json::Bool(b) => Some(*b),
            _ => None,
        }
    }

    #[inline(never)]
    pub fn to_compact_string(&self) -> String {
        let mut out = String::new();
        self.write_fmt_buf(&mut out, None, 0);
        out
    }

    #[inline(never)]
    pub fn to_pretty_string(&self) -> String {
        let mut out = String::new();
        self.write_fmt_buf(&mut out, Some(2), 0);
        out
    }

    #[inline(never)]
    fn write_fmt_buf(&self, out: &mut String, indent: Option<usize>, depth: usize) {
        match self {
            Json::Null => out.push_str("null"),
            Json::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
            Json::Number(n) => {
                if !n.is_finite() {
                    out.push_str("null");
                } else if (*n - n.trunc()).abs() == 0.0 && n.abs() < 1e15 {
                    let _ = write!(out, "{n:.0}");
                } else {
                    let _ = write!(out, "{n}");
                }
            }
            Json::Str(s) => write_escaped_str(out, s),
            Json::Array(items) => {
                if items.is_empty() {
                    out.push_str("[]");
                    return;
                }
                out.push('[');
                for (i, item) in items.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    if let Some(ind) = indent {
                        out.push('\n');
                        for _ in 0..((depth + 1) * ind) {
                            out.push(' ');
                        }
                    }
                    item.write_fmt_buf(out, indent, depth + 1);
                }
                if let Some(ind) = indent {
                    out.push('\n');
                    for _ in 0..(depth * ind) {
                        out.push(' ');
                    }
                }
                out.push(']');
            }
            Json::Object(entries) => {
                if entries.is_empty() {
                    out.push_str("{}");
                    return;
                }
                out.push('{');
                for (i, (k, v)) in entries.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    if let Some(ind) = indent {
                        out.push('\n');
                        for _ in 0..((depth + 1) * ind) {
                            out.push(' ');
                        }
                    }
                    write_escaped_str(out, k);
                    out.push(':');
                    if indent.is_some() {
                        out.push(' ');
                    }
                    v.write_fmt_buf(out, indent, depth + 1);
                }
                if let Some(ind) = indent {
                    out.push('\n');
                    for _ in 0..(depth * ind) {
                        out.push(' ');
                    }
                }
                out.push('}');
            }
        }
    }

    pub fn parse(input: &str) -> Result<Self, String> {
        let mut p = Parser::new(input);
        let val = p.parse_value()?;
        p.skip_ws();
        if p.pos < p.bytes.len() {
            return Err(format!("unexpected trailing content at byte {}", p.pos));
        }
        Ok(val)
    }
}

impl fmt::Display for Json {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.to_compact_string())
    }
}

fn write_escaped_str(out: &mut String, s: &str) {
    out.push('"');
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
}

const MAX_JSON_DEPTH: usize = 128;

struct Parser<'a> {
    src: &'a str,
    bytes: &'a [u8],
    pos: usize,
    depth: usize,
}

impl<'a> Parser<'a> {
    fn new(src: &'a str) -> Self {
        Self {
            src,
            bytes: src.as_bytes(),
            pos: 0,
            depth: 0,
        }
    }

    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len() && matches!(self.bytes[self.pos], b' ' | b'\t' | b'\r' | b'\n') {
            self.pos += 1;
        }
    }

    fn parse_value(&mut self) -> Result<Json, String> {
        self.skip_ws();
        if self.pos >= self.bytes.len() {
            return Err("unexpected end of JSON".to_string());
        }
        match self.bytes[self.pos] {
            b'n' => self.expect_lit("null", Json::Null),
            b't' => self.expect_lit("true", Json::Bool(true)),
            b'f' => self.expect_lit("false", Json::Bool(false)),
            b'"' => self.parse_string().map(Json::Str),
            b'[' => self.parse_array(),
            b'{' => self.parse_object(),
            b'-' | b'0'..=b'9' => self.parse_number(),
            c => Err(format!("unexpected byte '{}' at {}", c as char, self.pos)),
        }
    }

    fn expect_lit(&mut self, lit: &str, val: Json) -> Result<Json, String> {
        if self.src[self.pos..].starts_with(lit) {
            self.pos += lit.len();
            Ok(val)
        } else {
            Err(format!("expected '{lit}' at {}", self.pos))
        }
    }

    fn parse_string(&mut self) -> Result<String, String> {
        if self.bytes.get(self.pos) != Some(&b'"') {
            return Err(format!("expected '\"' at {}", self.pos));
        }
        self.pos += 1;
        let mut out = String::new();
        while self.pos < self.bytes.len() {
            let Some(ch) = self.src[self.pos..].chars().next() else {
                break;
            };
            self.pos += ch.len_utf8();
            match ch {
                '"' => return Ok(out),
                '\\' => {
                    if self.pos >= self.bytes.len() {
                        return Err("unterminated escape sequence".to_string());
                    }
                    let esc = self.bytes[self.pos];
                    self.pos += 1;
                    match esc {
                        b'"' => out.push('"'),
                        b'\\' => out.push('\\'),
                        b'/' => out.push('/'),
                        b'b' => out.push('\u{0008}'),
                        b'f' => out.push('\u{000C}'),
                        b'n' => out.push('\n'),
                        b'r' => out.push('\r'),
                        b't' => out.push('\t'),
                        b'u' => {
                            if self.pos + 4 > self.bytes.len() {
                                return Err("incomplete \\u escape".to_string());
                            }
                            let hex = &self.src[self.pos..self.pos + 4];
                            self.pos += 4;
                            let code = u32::from_str_radix(hex, 16)
                                .map_err(|_| format!("invalid hex '{hex}'"))?;
                            if let Some(c) = char::from_u32(code) {
                                out.push(c);
                            }
                        }
                        other => return Err(format!("invalid escape '\\{}'", other as char)),
                    }
                }
                c => out.push(c),
            }
        }
        Err("unterminated JSON string".to_string())
    }

    fn parse_number(&mut self) -> Result<Json, String> {
        let start = self.pos;
        if self.bytes.get(self.pos) == Some(&b'-') {
            self.pos += 1;
        }
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
            self.pos += 1;
        }
        if self.bytes.get(self.pos) == Some(&b'.') {
            self.pos += 1;
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
        }
        if matches!(self.bytes.get(self.pos), Some(b'e' | b'E')) {
            self.pos += 1;
            if matches!(self.bytes.get(self.pos), Some(b'+' | b'-')) {
                self.pos += 1;
            }
            while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                self.pos += 1;
            }
        }
        let n: f64 = self.src[start..self.pos]
            .parse()
            .map_err(|_| format!("invalid JSON number '{}'", &self.src[start..self.pos]))?;
        Ok(Json::Number(n))
    }

    fn parse_array(&mut self) -> Result<Json, String> {
        if self.depth >= MAX_JSON_DEPTH {
            return Err("JSON nesting depth limit exceeded".to_string());
        }
        self.depth += 1;
        self.pos += 1; // '['
        self.skip_ws();
        let mut items = Vec::new();
        if self.bytes.get(self.pos) == Some(&b']') {
            self.pos += 1;
            self.depth -= 1;
            return Ok(Json::Array(items));
        }
        loop {
            items.push(self.parse_value()?);
            self.skip_ws();
            match self.bytes.get(self.pos) {
                Some(&b',') => self.pos += 1,
                Some(&b']') => {
                    self.pos += 1;
                    self.depth -= 1;
                    return Ok(Json::Array(items));
                }
                _ => return Err(format!("expected ',' or ']' at {}", self.pos)),
            }
        }
    }

    fn parse_object(&mut self) -> Result<Json, String> {
        if self.depth >= MAX_JSON_DEPTH {
            return Err("JSON nesting depth limit exceeded".to_string());
        }
        self.depth += 1;
        self.pos += 1; // '{'
        self.skip_ws();
        let mut entries = Vec::new();
        if self.bytes.get(self.pos) == Some(&b'}') {
            self.pos += 1;
            self.depth -= 1;
            return Ok(Json::Object(entries));
        }
        loop {
            self.skip_ws();
            let key = self.parse_string()?;
            self.skip_ws();
            if self.bytes.get(self.pos) != Some(&b':') {
                return Err(format!("expected ':' at {}", self.pos));
            }
            self.pos += 1;
            let val = self.parse_value()?;
            entries.push((key, val));
            self.skip_ws();
            match self.bytes.get(self.pos) {
                Some(&b',') => self.pos += 1,
                Some(&b'}') => {
                    self.pos += 1;
                    self.depth -= 1;
                    return Ok(Json::Object(entries));
                }
                _ => return Err(format!("expected ',' or '}}' at {}", self.pos)),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_json_roundtrip() {
        let j = Json::obj(vec![
            ("jsonrpc", Json::str_val("2.0")),
            ("id", Json::Number(42.0)),
            ("ok", Json::Bool(true)),
            (
                "items",
                Json::Array(vec![Json::str_val("a\"b\nc"), Json::Null, Json::Number(-3.25)]),
            ),
        ]);
        let s = j.to_compact_string();
        let parsed = Json::parse(&s).unwrap();
        assert_eq!(j, parsed);
    }
}
