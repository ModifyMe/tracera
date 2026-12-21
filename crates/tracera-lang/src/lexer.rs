//! Lexer for Tracera-Pipe (v3.1).
//! - Reserved keywords: `def`, `true`, `false`.
//! - Contextual identifiers: `for`, `in` (so `U1.in` works!).
//! - No leading-dot floats (`0.5` required), so `C1.1` always lexes as `[Ident("C1"), Dot, Num(1)]`.

use tracera_core::{CoreError, MAX_PAYLOAD_BYTES};

#[derive(Debug, Clone, PartialEq)]
pub enum TokenKind {
    Def,
    Bool(bool),
    Ident(String),
    Int(i64),
    Float(f64),
    Str(String),
    LParen,
    RParen,
    LBracket,
    RBracket,
    Comma,
    Dot,
    Pipe,
    Eq,
    Plus,
    Minus,
    Star,
    Slash,
    Percent,
    Semi,
    Newline,
    Eof,
}

impl TokenKind {
    pub fn kind_name(&self) -> &'static str {
        match self {
            TokenKind::Def => "'def'",
            TokenKind::Bool(_) => "bool",
            TokenKind::Ident(_) => "identifier",
            TokenKind::Int(_) => "integer",
            TokenKind::Float(_) => "float",
            TokenKind::Str(_) => "string",
            TokenKind::LParen => "'('",
            TokenKind::RParen => "')'",
            TokenKind::LBracket => "'['",
            TokenKind::RBracket => "']'",
            TokenKind::Comma => "','",
            TokenKind::Dot => "'.'",
            TokenKind::Pipe => "'|'",
            TokenKind::Eq => "'='",
            TokenKind::Plus => "'+'",
            TokenKind::Minus => "'-'",
            TokenKind::Star => "'*'",
            TokenKind::Slash => "'/'",
            TokenKind::Percent => "'%'",
            TokenKind::Semi => "';'",
            TokenKind::Newline => "newline",
            TokenKind::Eof => "end of file",
        }
    }
}

#[derive(Debug, Clone)]
pub struct Token {
    pub kind: TokenKind,
    pub line: usize,
    pub col: usize,
    pub start: usize,
    pub end: usize,
}

pub fn tokenize(src: &str) -> Result<Vec<Token>, CoreError> {
    if src.len() > MAX_PAYLOAD_BYTES {
        return Err(CoreError::fmt(format_args!(
            "script size {} bytes exceeds 1 MiB limit",
            src.len()
        )));
    }
    let bytes = src.as_bytes();
    let n = bytes.len();
    // Skip a leading UTF-8 BOM (0xEF 0xBB 0xBF) without shifting Token.start/end byte offsets
    // used by parser.rs to slice `def` sources out of the original `src`.
    let mut i = if src.starts_with('\u{FEFF}') { 3 } else { 0 };
    let mut line = 1usize;
    let mut col = 1usize;
    let mut out = Vec::with_capacity(src.len() / 4 + 16);

    while i < n {
        let b = bytes[i];
        // Horizontal whitespace
        if b == b' ' || b == b'\t' {
            i += 1;
            col += 1;
            continue;
        }
        // Comments
        if b == b'#' {
            while i < n && bytes[i] != b'\n' && bytes[i] != b'\r' {
                i += 1;
                col += 1;
            }
            continue;
        }
        // Newlines
        if b == b'\r' || b == b'\n' {
            let nl_start = i;
            let nl_line = line;
            let nl_col = col;
            if b == b'\r' && i + 1 < n && bytes[i + 1] == b'\n' {
                i += 2;
            } else {
                i += 1;
            }
            line += 1;
            col = 1;
            if !matches!(out.last().map(|t: &Token| &t.kind), Some(TokenKind::Newline)) {
                out.push(Token {
                    kind: TokenKind::Newline,
                    line: nl_line,
                    col: nl_col,
                    start: nl_start,
                    end: i,
                });
            }
            continue;
        }
        // Single-char punctuation
        let single = match b {
            b'(' => Some(TokenKind::LParen),
            b')' => Some(TokenKind::RParen),
            b'[' => Some(TokenKind::LBracket),
            b']' => Some(TokenKind::RBracket),
            b',' => Some(TokenKind::Comma),
            b'.' => Some(TokenKind::Dot),
            b'|' => Some(TokenKind::Pipe),
            b'=' => Some(TokenKind::Eq),
            b'+' => Some(TokenKind::Plus),
            b'-' => Some(TokenKind::Minus),
            b'*' => Some(TokenKind::Star),
            b'/' => Some(TokenKind::Slash),
            b'%' => Some(TokenKind::Percent),
            b';' => Some(TokenKind::Semi),
            _ => None,
        };
        if let Some(kind) = single {
            out.push(Token {
                kind,
                line,
                col,
                start: i,
                end: i + 1,
            });
            i += 1;
            col += 1;
            continue;
        }
        // String literal
        if b == b'"' || b == b'\'' {
            let quote = b;
            let start_byte = i;
            let start_line = line;
            let start_col = col;
            i += 1;
            col += 1;
            let mut s = String::new();
            let mut closed = false;
            while i < n {
                let c = bytes[i];
                if c == b'\n' || c == b'\r' {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: unterminated string literal",
                        start_line
                    )));
                }
                if c == quote {
                    i += 1;
                    col += 1;
                    closed = true;
                    break;
                }
                if c == b'\\' {
                    i += 1;
                    col += 1;
                    if i >= n {
                        return Err(CoreError::fmt(format_args!(
                            "line {}: unterminated escape sequence",
                            start_line
                        )));
                    }
                    let esc = match bytes[i] {
                        b'n' => '\n',
                        b'r' => '\r',
                        b't' => '\t',
                        b'"' => '"',
                        b'\'' => '\'',
                        b'\\' => '\\',
                        other => {
                            let ch = src[i..].chars().next().unwrap_or(other as char);
                            return Err(CoreError::fmt(format_args!(
                                "line {}: invalid escape '\\{}'",
                                start_line, ch
                            )))
                        }
                    };
                    s.push(esc);
                    i += 1;
                    col += 1;
                } else {
                    let ch = src[i..].chars().next().unwrap();
                    s.push(ch);
                    let clen = ch.len_utf8();
                    i += clen;
                    col += 1;
                }
            }
            if !closed {
                return Err(CoreError::fmt(format_args!(
                    "line {}: unterminated string literal",
                    start_line
                )));
            }
            out.push(Token {
                kind: TokenKind::Str(s),
                line: start_line,
                col: start_col,
                start: start_byte,
                end: i,
            });
            continue;
        }
        // Numbers: [0-9]+ ("." [0-9]+)? ([eE] [+-]? [0-9]+)?
        if b.is_ascii_digit() {
            let start = i;
            let start_col = col;
            let mut is_float = false;
            while i < n && bytes[i].is_ascii_digit() {
                i += 1;
                col += 1;
            }
            if i + 1 < n && bytes[i] == b'.' && bytes[i + 1].is_ascii_digit() {
                is_float = true;
                i += 1;
                col += 1;
                while i < n && bytes[i].is_ascii_digit() {
                    i += 1;
                    col += 1;
                }
            }
            if i < n && (bytes[i] == b'e' || bytes[i] == b'E') {
                is_float = true;
                let exp_start = i;
                i += 1;
                col += 1;
                if i < n && (bytes[i] == b'+' || bytes[i] == b'-') {
                    i += 1;
                    col += 1;
                }
                let digits_start = i;
                while i < n && bytes[i].is_ascii_digit() {
                    i += 1;
                    col += 1;
                }
                if i == digits_start {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: malformed exponent near '{}'",
                        line,
                        &src[exp_start..i]
                    )));
                }
            }
            let text = &src[start..i];
            if is_float {
                let v: f64 = text.parse().map_err(|_| {
                    CoreError::fmt(format_args!("line {}: invalid float '{}'", line, text))
                })?;
                if !v.is_finite() {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: non-finite float literal '{}'",
                        line, text
                    )));
                }
                out.push(Token {
                    kind: TokenKind::Float(v),
                    line,
                    col: start_col,
                    start,
                    end: i,
                });
            } else {
                let v: i64 = text.parse().map_err(|_| {
                    CoreError::fmt(format_args!("line {}: integer overflow '{}'", line, text))
                })?;
                out.push(Token {
                    kind: TokenKind::Int(v),
                    line,
                    col: start_col,
                    start,
                    end: i,
                });
            }
            continue;
        }
        // Identifiers & reserved keywords
        if b.is_ascii_alphabetic() || b == b'_' {
            let start = i;
            let start_col = col;
            while i < n && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
                i += 1;
                col += 1;
            }
            let word = &src[start..i];
            let kind = match word {
                "def" => TokenKind::Def,
                "true" => TokenKind::Bool(true),
                "false" => TokenKind::Bool(false),
                _ => TokenKind::Ident(word.to_string()),
            };
            out.push(Token {
                kind,
                line,
                col: start_col,
                start,
                end: i,
            });
            continue;
        }
        let ch = src[i..].chars().next().unwrap_or(b as char);
        return Err(CoreError::fmt(format_args!(
            "line {}:{}: unexpected character '{}'",
            line, col, ch
        )));
    }

    out.push(Token {
        kind: TokenKind::Eof,
        line,
        col,
        start: n,
        end: n,
    });
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_r4_lexer_strips_leading_utf8_bom_and_decodes_unicode_error() {
        // Leading UTF-8 BOM is ignored while preserving byte offsets for `def` slicing.
        let src = "\u{FEFF}def f() = 1\nR1 = res(\"0603\", \"10k\")";
        let toks = tokenize(src).unwrap();
        assert_eq!(toks[0].kind, TokenKind::Def);
        assert_eq!(toks[0].line, 1);
        assert_eq!(toks[0].col, 1);
        assert_eq!(&src[toks[0].start..toks[0].end], "def");

        // Unexpected non-ASCII character decodes full UTF-8 scalar instead of Latin-1 byte.
        let err = tokenize("R1 = §").unwrap_err().to_string();
        assert!(
            err.contains("'§'"),
            "expected decoded Unicode char '§' in error, got: {}",
            err
        );
        assert!(
            !err.contains("'Â'"),
            "must not print raw UTF-8 lead byte as Latin-1: {}",
            err
        );
        let bom_mid = tokenize("R1 = 1\u{FEFF}").unwrap_err().to_string();
        assert!(
            !bom_mid.contains("'ï'"),
            "mid-file BOM must not print raw 0xEF as Latin-1 'ï': {}",
            bom_mid
        );

        // Invalid non-ASCII string escape decodes full UTF-8 scalar instead of raw lead byte.
        let esc_err = tokenize("x = \"\\§\"").unwrap_err().to_string();
        assert!(
            esc_err.contains("'\\§'"),
            "expected decoded '\\§' in escape error, got: {}",
            esc_err
        );
        assert!(
            !esc_err.contains("'\\Â'"),
            "must not print raw UTF-8 lead byte in escape error: {}",
            esc_err
        );
    }
}
