//! Hardened minimal RFC 8259 JSON parser & single-line serializer (zero serde bloat).
//! Enforces MAX_JSON_DEPTH (64) and MAX_PAYLOAD_BYTES (1 MiB).

use std::collections::BTreeMap;

use crate::guardrails::{CoreError, MAX_JSON_DEPTH, MAX_PAYLOAD_BYTES};

#[derive(Debug, Clone, PartialEq)]
pub enum Json {
    Null,
    Bool(bool),
    Num(f64),
    Int(i64),
    Str(String),
    Arr(Vec<Json>),
    Obj(BTreeMap<String, Json>),
}

impl Json {
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Json::Str(s) => Some(s.as_str()),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Json::Bool(b) => Some(*b),
            _ => None,
        }
    }

    pub fn as_i64(&self) -> Option<i64> {
        match self {
            Json::Int(i) => Some(*i),
            Json::Num(n) if n.is_finite() && n.fract() == 0.0 => {
                if *n >= (i64::MIN as f64) && *n < 9_223_372_036_854_775_808.0 {
                    Some(*n as i64)
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    pub fn as_arr(&self) -> Option<&[Json]> {
        match self {
            Json::Arr(v) => Some(v.as_slice()),
            _ => None,
        }
    }

    pub fn as_obj(&self) -> Option<&BTreeMap<String, Json>> {
        match self {
            Json::Obj(m) => Some(m),
            _ => None,
        }
    }

    pub fn get(&self, key: &str) -> Option<&Json> {
        self.as_obj()?.get(key)
    }

    #[inline(never)]
    pub fn to_json_line(&self) -> String {
        let mut out = String::with_capacity(256);
        self.write_into(&mut out);
        out
    }

    #[inline(never)]
    fn write_into(&self, out: &mut String) {
        match self {
            Json::Null => out.push_str("null"),
            Json::Bool(true) => out.push_str("true"),
            Json::Bool(false) => out.push_str("false"),
            Json::Int(i) => write_i64(out, *i),
            Json::Num(n) => {
                if n.is_finite() {
                    out.push_str(&n.to_string());
                } else {
                    out.push_str("null");
                }
            }
            Json::Str(s) => write_json_str(s, out),
            Json::Arr(xs) => {
                out.push('[');
                for (i, x) in xs.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    x.write_into(out);
                }
                out.push(']');
            }
            Json::Obj(m) => {
                out.push('{');
                for (i, (k, v)) in m.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    write_json_str(k, out);
                    out.push(':');
                    v.write_into(out);
                }
                out.push('}');
            }
        }
    }
}

#[inline(never)]
pub fn write_i64(out: &mut String, v: i64) {
    if v < 0 {
        out.push('-');
    }
    let mut n = v.unsigned_abs();
    if n == 0 {
        out.push('0');
        return;
    }
    let mut buf = [0u8; 20];
    let mut i = 0usize;
    while n > 0 {
        buf[i] = b'0' + (n % 10) as u8;
        n /= 10;
        i += 1;
    }
    while i > 0 {
        i -= 1;
        out.push(buf[i] as char);
    }
}

#[inline(never)]
pub fn write_json_str(s: &str, out: &mut String) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            '\u{08}' => out.push_str("\\b"),
            '\u{0C}' => out.push_str("\\f"),
            c if (c as u32) < 0x20 => {
                out.push_str(&format!("\\u{:04x}", c as u32));
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

#[inline(never)]
pub fn parse_json_with_limit(src: &str, max_bytes: usize) -> Result<Json, CoreError> {
    if src.len() > max_bytes {
        return Err(CoreError::fmt(format_args!(
            "JSON payload exceeds {} byte limit",
            max_bytes
        )));
    }
    let mut p = JsonParser {
        src,
        b: src.as_bytes(),
        i: 0,
        depth: 0,
    };
    p.skip_ws();
    let v = p.parse_val()?;
    p.skip_ws();
    if p.i != p.b.len() {
        return Err(CoreError::from_str("trailing data after JSON value"));
    }
    Ok(v)
}

#[inline(never)]
pub fn parse_json(src: &str) -> Result<Json, CoreError> {
    parse_json_with_limit(src, MAX_PAYLOAD_BYTES)
}

struct JsonParser<'a> {
    src: &'a str,
    b: &'a [u8],
    i: usize,
    depth: usize,
}

impl<'a> JsonParser<'a> {
    fn skip_ws(&mut self) {
        while self.i < self.b.len() && matches!(self.b[self.i], b' ' | b'\t' | b'\r' | b'\n') {
            self.i += 1;
        }
    }

    fn peek(&self) -> Option<u8> {
        self.b.get(self.i).copied()
    }

    fn parse_val(&mut self) -> Result<Json, CoreError> {
        self.skip_ws();
        let ch = self.peek().ok_or_else(|| CoreError::from_str("unexpected EOF in JSON"))?;
        match ch {
            b'"' => Ok(Json::Str(self.parse_string()?)),
            b'{' => self.parse_obj(),
            b'[' => self.parse_arr(),
            b't' => self.expect_lit(b"true", Json::Bool(true)),
            b'f' => self.expect_lit(b"false", Json::Bool(false)),
            b'n' => self.expect_lit(b"null", Json::Null),
            b'-' | b'0'..=b'9' => self.parse_num(),
            _ => Err(CoreError::fmt(format_args!("unexpected JSON char '{}'", ch as char))),
        }
    }

    fn expect_lit(&mut self, lit: &[u8], val: Json) -> Result<Json, CoreError> {
        if self.b[self.i..].starts_with(lit) {
            self.i += lit.len();
            Ok(val)
        } else {
            Err(CoreError::from_str("invalid JSON literal"))
        }
    }

    fn parse_obj(&mut self) -> Result<Json, CoreError> {
        self.depth += 1;
        if self.depth > MAX_JSON_DEPTH {
            return Err(CoreError::from_str("JSON nesting depth exceeds 64"));
        }
        self.i += 1; // '{'
        self.skip_ws();
        let mut map = BTreeMap::new();
        if self.peek() == Some(b'}') {
            self.i += 1;
            self.depth -= 1;
            return Ok(Json::Obj(map));
        }
        loop {
            self.skip_ws();
            if self.peek() != Some(b'"') {
                return Err(CoreError::from_str("expected string key in JSON object"));
            }
            let key = self.parse_string()?;
            self.skip_ws();
            if self.peek() != Some(b':') {
                return Err(CoreError::from_str("expected ':' in JSON object"));
            }
            self.i += 1;
            let val = self.parse_val()?;
            map.insert(key, val);
            self.skip_ws();
            match self.peek() {
                Some(b',') => self.i += 1,
                Some(b'}') => {
                    self.i += 1;
                    break;
                }
                _ => return Err(CoreError::from_str("expected ',' or '}' in JSON object")),
            }
        }
        self.depth -= 1;
        Ok(Json::Obj(map))
    }

    fn parse_arr(&mut self) -> Result<Json, CoreError> {
        self.depth += 1;
        if self.depth > MAX_JSON_DEPTH {
            return Err(CoreError::from_str("JSON nesting depth exceeds 64"));
        }
        self.i += 1; // '['
        self.skip_ws();
        let mut arr = Vec::new();
        if self.peek() == Some(b']') {
            self.i += 1;
            self.depth -= 1;
            return Ok(Json::Arr(arr));
        }
        loop {
            let val = self.parse_val()?;
            arr.push(val);
            self.skip_ws();
            match self.peek() {
                Some(b',') => self.i += 1,
                Some(b']') => {
                    self.i += 1;
                    break;
                }
                _ => return Err(CoreError::from_str("expected ',' or ']' in JSON array")),
            }
        }
        self.depth -= 1;
        Ok(Json::Arr(arr))
    }

    fn parse_string(&mut self) -> Result<String, CoreError> {
        self.i += 1; // '"'
        let mut s = String::new();
        while self.i < self.b.len() {
            let c = self.b[self.i];
            if c == b'"' {
                self.i += 1;
                return Ok(s);
            }
            if c < 0x20 {
                return Err(CoreError::from_str("unescaped control character in JSON string"));
            }
            if c == b'\\' {
                self.i += 1;
                let esc = *self.b.get(self.i).ok_or_else(|| CoreError::from_str("unterminated escape"))?;
                self.i += 1;
                match esc {
                    b'"' => s.push('"'),
                    b'\\' => s.push('\\'),
                    b'/' => s.push('/'),
                    b'b' => s.push('\u{08}'),
                    b'f' => s.push('\u{0C}'),
                    b'n' => s.push('\n'),
                    b'r' => s.push('\r'),
                    b't' => s.push('\t'),
                    b'u' => {
                        let code = self.parse_hex4()?;
                        if (0xD800..=0xDBFF).contains(&code) {
                            // High surrogate -> require low surrogate
                            if self.b[self.i..].starts_with(b"\\u") {
                                self.i += 2;
                                let low = self.parse_hex4()?;
                                if !(0xDC00..=0xDFFF).contains(&low) {
                                    return Err(CoreError::from_str("invalid UTF-16 surrogate pair"));
                                }
                                let cp = 0x10000
                                    + (((code as u32 - 0xD800) << 10) | (low as u32 - 0xDC00));
                                let ch = char::from_u32(cp)
                                    .ok_or_else(|| CoreError::from_str("invalid unicode scalar"))?;
                                s.push(ch);
                            } else {
                                return Err(CoreError::from_str("lone UTF-16 high surrogate"));
                            }
                        } else if (0xDC00..=0xDFFF).contains(&code) {
                            return Err(CoreError::from_str("lone UTF-16 low surrogate"));
                        } else {
                            let ch = char::from_u32(code as u32)
                                .ok_or_else(|| CoreError::from_str("invalid unicode scalar"))?;
                            s.push(ch);
                        }
                    }
                    _ => return Err(CoreError::from_str("invalid JSON escape sequence")),
                }
            } else if c < 0x80 {
                s.push(c as char);
                self.i += 1;
            } else {
                let ch = self.src[self.i..].chars().next().unwrap();
                s.push(ch);
                self.i += ch.len_utf8();
            }
        }
        Err(CoreError::from_str("unterminated JSON string"))
    }

    fn parse_hex4(&mut self) -> Result<u16, CoreError> {
        if self.i + 4 > self.b.len() {
            return Err(CoreError::from_str("truncated \\uXXXX escape"));
        }
        let raw = &self.b[self.i..self.i + 4];
        if !raw.iter().all(|b| b.is_ascii_hexdigit()) {
            return Err(CoreError::from_str("invalid hex in \\uXXXX"));
        }
        let hex = &self.src[self.i..self.i + 4];
        self.i += 4;
        u16::from_str_radix(hex, 16).map_err(|_| CoreError::from_str("invalid hex in \\uXXXX"))
    }

    fn parse_num(&mut self) -> Result<Json, CoreError> {
        let start = self.i;
        if self.peek() == Some(b'-') {
            self.i += 1;
        }
        match self.peek() {
            Some(b'0') => {
                self.i += 1;
                if matches!(self.peek(), Some(b'0'..=b'9')) {
                    return Err(CoreError::from_str("leading zero in JSON number"));
                }
            }
            Some(b'1'..=b'9') => {
                self.i += 1;
                while matches!(self.peek(), Some(b'0'..=b'9')) {
                    self.i += 1;
                }
            }
            _ => return Err(CoreError::from_str("invalid JSON number")),
        }
        let mut is_float = false;
        if self.peek() == Some(b'.') {
            is_float = true;
            self.i += 1;
            if !matches!(self.peek(), Some(b'0'..=b'9')) {
                return Err(CoreError::from_str("expected digit after decimal point"));
            }
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.i += 1;
            }
        }
        if matches!(self.peek(), Some(b'e' | b'E')) {
            is_float = true;
            self.i += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.i += 1;
            }
            if !matches!(self.peek(), Some(b'0'..=b'9')) {
                return Err(CoreError::from_str("expected digit in exponent"));
            }
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.i += 1;
            }
        }
        let text = &self.src[start..self.i];
        if !is_float {
            if let Ok(iv) = text.parse::<i64>() {
                return Ok(Json::Int(iv));
            }
        }
        let fv: f64 = text.parse().map_err(|_| CoreError::from_str("invalid JSON number"))?;
        if !fv.is_finite() {
            return Err(CoreError::from_str("non-finite JSON number"));
        }
        Ok(Json::Num(fv))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_string_linear_time_and_unicode() {
        // 256 KiB string with multibyte UTF-8 characters parses in linear time
        let mut big = String::with_capacity(260_000);
        big.push('"');
        for _ in 0..40_000 {
            big.push_str("10µF/Ω");
        }
        big.push('"');
        let v = parse_json(&big).expect("large UTF-8 string must parse cleanly");
        assert_eq!(v.as_str().unwrap().len(), 40_000 * "10µF/Ω".len());
    }

    #[test]
    fn test_parse_hex4_rejects_plus_sign() {
        assert!(parse_json(r#""\u+041""#).is_err());
        assert!(parse_json(r#""\u-041""#).is_err());
        assert_eq!(
            parse_json(r#""\u0041""#).unwrap().as_str(),
            Some("A")
        );
    }

    #[test]
    fn test_parse_num_rfc8259_strict() {
        for bad in ["01", "-01", "00", "1.", "-1.", ".5", "-.5", "-", "1e", "1e+", "1E-"] {
            assert!(
                parse_json(bad).is_err(),
                "expected RFC 8259 rejection for '{}'",
                bad
            );
        }
        assert_eq!(parse_json("0").unwrap(), Json::Int(0));
        assert_eq!(parse_json("-0").unwrap(), Json::Int(0));
        assert_eq!(parse_json("42").unwrap(), Json::Int(42));
        assert_eq!(parse_json("-123").unwrap(), Json::Int(-123));
        assert_eq!(parse_json("0.5").unwrap(), Json::Num(0.5));
        assert_eq!(parse_json("-0.25").unwrap(), Json::Num(-0.25));
        assert_eq!(parse_json("1e3").unwrap(), Json::Num(1000.0));
        assert_eq!(parse_json("1.5E-2").unwrap(), Json::Num(0.015));
    }

    #[test]
    fn test_parse_json_with_limit() {
        let s = r#"{"ok":true}"#;
        assert!(parse_json_with_limit(s, s.len()).is_ok());
        assert!(parse_json_with_limit(s, s.len() - 1).is_err());
        // Verify payload > 1 MiB parses when explicit 4 MiB cap is passed, while parse_json rejects it
        let mut over_1m = String::with_capacity(MAX_PAYLOAD_BYTES + 16);
        over_1m.push('"');
        for _ in 0..MAX_PAYLOAD_BYTES {
            over_1m.push('x');
        }
        over_1m.push('"');
        assert!(parse_json(&over_1m).is_err());
        let parsed = parse_json_with_limit(&over_1m, 4 * 1024 * 1024).unwrap();
        assert_eq!(parsed.as_str().unwrap().len(), MAX_PAYLOAD_BYTES);
    }
}
