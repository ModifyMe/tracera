//! Recursive-descent parser matching `grammar/tracera_pipe.gbnf` (v3.1) 1-to-1,
//! with hard AST nesting limit (64).

use tracera_core::{CoreError, MAX_AST_DEPTH};

const MAX_CHAIN_LEN: usize = 128;

use crate::ast::{Arg, BinOp, Expr, Param, Stmt, UnaryOp};
use crate::lexer::{tokenize, Token, TokenKind};

pub fn parse_script(src: &str) -> Result<Vec<Stmt>, CoreError> {
    let tokens = tokenize(src)?;
    let mut p = Parser {
        src,
        tokens,
        pos: 0,
        depth: 0,
    };
    p.parse_root()
}

struct Parser<'a> {
    src: &'a str,
    tokens: Vec<Token>,
    pos: usize,
    depth: usize,
}

impl<'a> Parser<'a> {
    fn peek(&self) -> &Token {
        &self.tokens[self.pos.min(self.tokens.len() - 1)]
    }

    fn peek_n(&self, offset: usize) -> &Token {
        let idx = (self.pos + offset).min(self.tokens.len() - 1);
        &self.tokens[idx]
    }

    fn advance(&mut self) -> Token {
        let tok = self.peek().clone();
        if self.pos + 1 < self.tokens.len() {
            self.pos += 1;
        }
        tok
    }

    fn skip_ws_nl(&mut self) {
        while matches!(self.peek().kind, TokenKind::Newline) {
            self.advance();
        }
    }

    fn skip_seps(&mut self) {
        while matches!(self.peek().kind, TokenKind::Newline | TokenKind::Semi) {
            self.advance();
        }
    }

    fn enter(&mut self, line: usize) -> Result<(), CoreError> {
        self.depth += 1;
        if self.depth > MAX_AST_DEPTH {
            return Err(CoreError::fmt(format_args!(
                "line {}: AST nesting depth exceeds limit ({})",
                line, MAX_AST_DEPTH
            )));
        }
        Ok(())
    }

    fn leave(&mut self) {
        self.depth = self.depth.saturating_sub(1);
    }

    fn expect(&mut self, expected: TokenKind, label: &str) -> Result<Token, CoreError> {
        let tok = self.peek().clone();
        if tok.kind == expected {
            self.advance();
            Ok(tok)
        } else {
            Err(CoreError::fmt(format_args!(
                "line {}: expected {}, got {}",
                tok.line,
                label,
                tok.kind.kind_name()
            )))
        }
    }

    fn parse_root(&mut self) -> Result<Vec<Stmt>, CoreError> {
        let mut stmts = Vec::new();
        self.skip_seps();
        while !matches!(self.peek().kind, TokenKind::Eof) {
            stmts.push(self.parse_stmt()?);
            if matches!(self.peek().kind, TokenKind::Eof) {
                break;
            }
            if !matches!(self.peek().kind, TokenKind::Newline | TokenKind::Semi) {
                let tok = self.peek();
                return Err(CoreError::fmt(format_args!(
                    "line {}: expected newline or ';' after statement, got {}",
                    tok.line,
                    tok.kind.kind_name()
                )));
            }
            self.skip_seps();
        }
        Ok(stmts)
    }

    fn parse_stmt(&mut self) -> Result<Stmt, CoreError> {
        let tok = self.peek().clone();
        match tok.kind {
            TokenKind::Def => self.parse_def(),
            TokenKind::Ident(ref name) if matches!(self.peek_n(1).kind, TokenKind::Eq) => {
                let name = name.clone();
                let line = tok.line;
                self.advance(); // ident
                self.advance(); // =
                self.skip_ws_nl();
                let expr = self.parse_expr()?;
                Ok(Stmt::Assign { name, expr, line })
            }
            _ => {
                let line = tok.line;
                let expr = self.parse_expr()?;
                Ok(Stmt::Expr { expr, line })
            }
        }
    }

    fn parse_def(&mut self) -> Result<Stmt, CoreError> {
        let def_tok = self.advance();
        let name = match self.advance().kind {
            TokenKind::Ident(s) => s,
            other => {
                return Err(CoreError::fmt(format_args!(
                    "line {}: expected function name after 'def', got {}",
                    def_tok.line,
                    other.kind_name()
                )))
            }
        };
        self.expect(TokenKind::LParen, "'('")?;
        self.skip_ws_nl();
        let mut params = Vec::new();
        while !matches!(self.peek().kind, TokenKind::RParen | TokenKind::Eof) {
            let pname = match self.advance().kind {
                TokenKind::Ident(s) => s,
                other => {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: expected parameter name, got {}",
                        self.peek().line,
                        other.kind_name()
                    )))
                }
            };
            let default = if matches!(self.peek().kind, TokenKind::Eq) {
                self.advance();
                self.skip_ws_nl();
                Some(self.parse_expr()?)
            } else {
                None
            };
            if params.iter().any(|p: &Param| p.name == pname) {
                return Err(CoreError::fmt(format_args!(
                    "line {}: duplicate parameter name '{}' in def '{}'",
                    def_tok.line, pname, name
                )));
            }
            params.push(Param {
                name: pname,
                default,
            });
            self.skip_ws_nl();
            if matches!(self.peek().kind, TokenKind::Comma) {
                self.advance();
                self.skip_ws_nl();
            } else {
                break;
            }
        }
        self.expect(TokenKind::RParen, "')'")?;
        self.expect(TokenKind::Eq, "'='")?;
        self.skip_ws_nl();
        let body = self.parse_expr()?;
        let end_byte = if self.pos > 0 {
            self.tokens[self.pos - 1].end
        } else {
            def_tok.end
        };
        let source = self.src[def_tok.start..end_byte].to_string();
        Ok(Stmt::Def {
            name,
            params,
            body,
            source,
            line: def_tok.line,
        })
    }

    fn parse_expr(&mut self) -> Result<Expr, CoreError> {
        let line = self.peek().line;
        self.enter(line)?;
        let mut lhs = self.parse_add()?;
        let mut chain_len = 0usize;
        loop {
            // Allow multi-line pipe continuation (`\n | op(...)`)
            let saved = self.pos;
            self.skip_ws_nl();
            if matches!(self.peek().kind, TokenKind::Pipe) {
                let pipe_tok = self.advance();
                chain_len += 1;
                if chain_len > MAX_CHAIN_LEN {
                    self.leave();
                    return Err(CoreError::fmt(format_args!(
                        "line {}: expression chain depth exceeds limit ({})",
                        pipe_tok.line, MAX_CHAIN_LEN
                    )));
                }
                self.skip_ws_nl();
                let op_name = match self.advance().kind {
                    TokenKind::Ident(s) => s,
                    other => {
                        self.leave();
                        return Err(CoreError::fmt(format_args!(
                            "line {}: expected pipe operator name after '|', got {}",
                            pipe_tok.line,
                            other.kind_name()
                        )));
                    }
                };
                if matches!(self.peek().kind, TokenKind::Eq) {
                    let line = self.peek().line;
                    self.leave();
                    return Err(CoreError::fmt(format_args!(
                        "line {}: expected '(' after pipe operator '{}', got '=' (use '| {}(...)' without '=')",
                        line, op_name, op_name
                    )));
                }
                self.expect(TokenKind::LParen, "'('")?;
                let args = self.parse_arg_list()?;
                self.expect(TokenKind::RParen, "')'")?;
                lhs = Expr::Pipe {
                    lhs: Box::new(lhs),
                    op_name,
                    args,
                    line: pipe_tok.line,
                };
            } else {
                self.pos = saved;
                break;
            }
        }
        self.leave();
        Ok(lhs)
    }

    fn parse_add(&mut self) -> Result<Expr, CoreError> {
        let mut lhs = self.parse_mul()?;
        let mut chain_len = 0usize;
        loop {
            let op = match self.peek().kind {
                TokenKind::Plus => BinOp::Add,
                TokenKind::Minus => BinOp::Sub,
                _ => break,
            };
            let tok = self.advance();
            chain_len += 1;
            if chain_len > MAX_CHAIN_LEN {
                return Err(CoreError::fmt(format_args!(
                    "line {}: expression chain depth exceeds limit ({})",
                    tok.line, MAX_CHAIN_LEN
                )));
            }
            let rhs = self.parse_mul()?;
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
                line: tok.line,
            };
        }
        Ok(lhs)
    }

    fn parse_mul(&mut self) -> Result<Expr, CoreError> {
        let mut lhs = self.parse_unary()?;
        let mut chain_len = 0usize;
        loop {
            let op = match self.peek().kind {
                TokenKind::Star => BinOp::Mul,
                TokenKind::Slash => BinOp::Div,
                TokenKind::Percent => BinOp::Mod,
                _ => break,
            };
            let tok = self.advance();
            chain_len += 1;
            if chain_len > MAX_CHAIN_LEN {
                return Err(CoreError::fmt(format_args!(
                    "line {}: expression chain depth exceeds limit ({})",
                    tok.line, MAX_CHAIN_LEN
                )));
            }
            let rhs = self.parse_unary()?;
            lhs = Expr::Binary {
                op,
                lhs: Box::new(lhs),
                rhs: Box::new(rhs),
                line: tok.line,
            };
        }
        Ok(lhs)
    }

    fn parse_unary(&mut self) -> Result<Expr, CoreError> {
        match self.peek().kind {
            TokenKind::Plus => {
                let tok = self.advance();
                self.enter(tok.line)?;
                let expr = self.parse_unary();
                self.leave();
                Ok(Expr::Unary {
                    op: UnaryOp::Plus,
                    expr: Box::new(expr?),
                    line: tok.line,
                })
            }
            TokenKind::Minus => {
                let tok = self.advance();
                self.enter(tok.line)?;
                let expr = self.parse_unary();
                self.leave();
                Ok(Expr::Unary {
                    op: UnaryOp::Neg,
                    expr: Box::new(expr?),
                    line: tok.line,
                })
            }
            _ => self.parse_postfix(),
        }
    }

    fn parse_postfix(&mut self) -> Result<Expr, CoreError> {
        let tok = self.peek().clone();
        // Literals cannot take postfix `.` or `[...]` (eliminates `1.2` ambiguity!)
        match tok.kind {
            TokenKind::Int(v) => {
                self.advance();
                return Ok(Expr::Int(v, tok.line));
            }
            TokenKind::Float(v) => {
                self.advance();
                return Ok(Expr::Float(v, tok.line));
            }
            TokenKind::Bool(b) => {
                self.advance();
                return Ok(Expr::Bool(b, tok.line));
            }
            TokenKind::Str(ref s) => {
                let s = s.clone();
                self.advance();
                return Ok(Expr::Str(s, tok.line));
            }
            _ => {}
        }

        let mut base = self.parse_ref_atom()?;
        let mut chain_len = 0usize;
        loop {
            match self.peek().kind {
                TokenKind::Dot => {
                    let dot = self.advance();
                    chain_len += 1;
                    if chain_len > MAX_CHAIN_LEN {
                        return Err(CoreError::fmt(format_args!(
                            "line {}: expression chain depth exceeds limit ({})",
                            dot.line, MAX_CHAIN_LEN
                        )));
                    }
                    let field = match self.advance().kind {
                        TokenKind::Ident(s) => s,
                        TokenKind::Int(n) => n.to_string(),
                        other => {
                            return Err(CoreError::fmt(format_args!(
                                "line {}: expected pin name or number after '.', got {}",
                                dot.line,
                                other.kind_name()
                            )))
                        }
                    };
                    base = Expr::Field {
                        base: Box::new(base),
                        field,
                        line: dot.line,
                    };
                }
                TokenKind::LBracket => {
                    let lb = self.advance();
                    chain_len += 1;
                    if chain_len > MAX_CHAIN_LEN {
                        return Err(CoreError::fmt(format_args!(
                            "line {}: expression chain depth exceeds limit ({})",
                            lb.line, MAX_CHAIN_LEN
                        )));
                    }
                    self.skip_ws_nl();
                    let index = self.parse_expr()?;
                    self.skip_ws_nl();
                    self.expect(TokenKind::RBracket, "']'")?;
                    base = Expr::Index {
                        base: Box::new(base),
                        index: Box::new(index),
                        line: lb.line,
                    };
                }
                _ => break,
            }
        }
        Ok(base)
    }

    fn parse_ref_atom(&mut self) -> Result<Expr, CoreError> {
        let tok = self.peek().clone();
        match tok.kind {
            TokenKind::Ident(ref name) => {
                let name = name.clone();
                self.advance();
                if matches!(self.peek().kind, TokenKind::LParen) {
                    self.advance();
                    let args = self.parse_arg_list()?;
                    self.expect(TokenKind::RParen, "')'")?;
                    Ok(Expr::Call {
                        name,
                        args,
                        line: tok.line,
                    })
                } else {
                    Ok(Expr::Ident(name, tok.line))
                }
            }
            TokenKind::LParen => {
                self.advance();
                self.skip_ws_nl();
                if matches!(self.peek().kind, TokenKind::RParen) {
                    self.advance();
                    return Ok(Expr::Tuple(Vec::new(), tok.line));
                }
                let first = self.parse_expr()?;
                self.skip_ws_nl();
                if matches!(self.peek().kind, TokenKind::Comma) {
                    let mut items = vec![first];
                    while matches!(self.peek().kind, TokenKind::Comma) {
                        self.advance();
                        self.skip_ws_nl();
                        if matches!(self.peek().kind, TokenKind::RParen) {
                            break;
                        }
                        items.push(self.parse_expr()?);
                        self.skip_ws_nl();
                    }
                    self.expect(TokenKind::RParen, "')'")?;
                    Ok(Expr::Tuple(items, tok.line))
                } else {
                    self.expect(TokenKind::RParen, "')'")?;
                    Ok(first)
                }
            }
            TokenKind::LBracket => {
                self.advance();
                self.skip_ws_nl();
                if matches!(self.peek().kind, TokenKind::RBracket) {
                    self.advance();
                    return Ok(Expr::List(Vec::new(), tok.line));
                }
                let first = self.parse_expr()?;
                self.skip_ws_nl();
                // Contextual list comprehension: `[expr for ident in expr]`
                if matches!(&self.peek().kind, TokenKind::Ident(s) if s == "for") {
                    self.advance(); // for
                    self.skip_ws_nl();
                    let var = match self.advance().kind {
                        TokenKind::Ident(s) => s,
                        other => {
                            return Err(CoreError::fmt(format_args!(
                                "line {}: expected loop variable after 'for', got {}",
                                tok.line,
                                other.kind_name()
                            )))
                        }
                    };
                    self.skip_ws_nl();
                    match &self.peek().kind {
                        TokenKind::Ident(s) if s == "in" => {
                            self.advance();
                        }
                        other => {
                            return Err(CoreError::fmt(format_args!(
                                "line {}: expected 'in' in list comprehension, got {}",
                                tok.line,
                                other.kind_name()
                            )))
                        }
                    }
                    self.skip_ws_nl();
                    let iter = self.parse_expr()?;
                    self.skip_ws_nl();
                    self.expect(TokenKind::RBracket, "']'")?;
                    return Ok(Expr::ListComp {
                        body: Box::new(first),
                        var,
                        iter: Box::new(iter),
                        line: tok.line,
                    });
                }
                let mut items = vec![first];
                while matches!(self.peek().kind, TokenKind::Comma) {
                    self.advance();
                    self.skip_ws_nl();
                    if matches!(self.peek().kind, TokenKind::RBracket) {
                        break;
                    }
                    items.push(self.parse_expr()?);
                    self.skip_ws_nl();
                }
                self.expect(TokenKind::RBracket, "']'")?;
                Ok(Expr::List(items, tok.line))
            }
            other => Err(CoreError::fmt(format_args!(
                "line {}: unexpected token {}",
                tok.line,
                other.kind_name()
            ))),
        }
    }

    fn parse_arg_list(&mut self) -> Result<Vec<Arg>, CoreError> {
        let mut args = Vec::new();
        self.skip_ws_nl();
        while !matches!(self.peek().kind, TokenKind::RParen | TokenKind::Eof) {
            let key = match (&self.peek().kind, &self.peek_n(1).kind) {
                (TokenKind::Ident(k), TokenKind::Eq) => {
                    let k = k.clone();
                    self.advance();
                    self.advance();
                    self.skip_ws_nl();
                    Some(k)
                }
                (TokenKind::Int(n), TokenKind::Eq) => {
                    let k = n.to_string();
                    self.advance();
                    self.advance();
                    self.skip_ws_nl();
                    Some(k)
                }
                _ => None,
            };
            let value = self.parse_expr()?;
            if let Some(ref k) = key {
                if args.iter().any(|a: &Arg| a.key.as_deref() == Some(k.as_str())) {
                    return Err(CoreError::fmt(format_args!(
                        "line {}: duplicate keyword argument '{}'",
                        value.line(),
                        k
                    )));
                }
            }
            args.push(Arg { key, value });
            self.skip_ws_nl();
            if matches!(self.peek().kind, TokenKind::Comma) {
                self.advance();
                self.skip_ws_nl();
            } else {
                break;
            }
        }
        Ok(args)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_both_reference_examples() {
        let s1 = include_str!("../../../examples/sensor_breakout.trc");
        let stmts1 = parse_script(s1).expect("sensor_breakout.trc must parse cleanly");
        assert!(stmts1.len() >= 10);

        let s2 = include_str!("../../../examples/usbc_uart_bridge.trc");
        let stmts2 = parse_script(s2).expect("usbc_uart_bridge.trc must parse cleanly");
        assert!(stmts2.len() >= 20);
    }

    #[test]
    fn test_pin_numeric_and_contextual_in() {
        let src = r#"
x = C1.1
y = U1.in
z = J1["3V3"]
w = U1["UD+"]
a = [d.K for d in LEDs]
"#;
        let stmts = parse_script(src).unwrap();
        assert_eq!(stmts.len(), 5);
    }

    #[test]
    fn test_def_verbatim_source_slice() {
        let src = "x = 1\ndef decap(target, gap=0.8) = cap(\"0603\", \"100nF\")\n  | near(target, gap=gap)\ny = 2\n";
        let stmts = parse_script(src).unwrap();
        assert_eq!(stmts.len(), 3);
        match &stmts[1] {
            Stmt::Def { name, source, .. } => {
                assert_eq!(name, "decap");
                assert_eq!(
                    source,
                    "def decap(target, gap=0.8) = cap(\"0603\", \"100nF\")\n  | near(target, gap=gap)"
                );
                // Re-parsing the verbatim slice must round-trip cleanly
                let reparsed = parse_script(source).unwrap();
                assert_eq!(reparsed.len(), 1);
            }
            other => panic!("expected Stmt::Def, got {:?}", other),
        }
    }

    #[test]
    fn test_reserved_words_parser_and_gbnf_parity() {
        // Parser rejects reserved keywords as identifiers / assignment targets
        for bad in [
            "def = 1",
            "true = 1",
            "false = 1",
            "def def(x) = x",
            "def true(x) = x",
            "def false(x) = x",
        ] {
            assert!(
                parse_script(bad).is_err(),
                "expected parse error for reserved keyword usage: {}",
                bad
            );
        }
        // Parser accepts non-reserved prefixes, suffixes, contextual keywords, and boolean literals
        for good in [
            "d = 1",
            "de = 1",
            "default = 1",
            "def_ = 1",
            "t = 1",
            "tr = 1",
            "tru = 1",
            "true_ = 1",
            "true1 = 1",
            "f = 1",
            "fa = 1",
            "fal = 1",
            "fals = 1",
            "false2 = 1",
            "false_ = 1",
            "e = 1",
            "for = 1",
            "in = 1",
            "a = true",
            "b = false",
        ] {
            assert!(
                parse_script(good).is_ok(),
                "expected clean parse for: {}",
                good
            );
        }

        // Verify grammar/tracera_pipe.gbnf directly matches lexer reserved-word set
        let gbnf = include_str!("../../../grammar/tracera_pipe.gbnf");
        assert!(
            gbnf.contains("literal        ::= number | string | \"true\" | \"false\""),
            "GBNF literal rule must include true and false"
        );
        assert!(
            gbnf.contains("[a-ceg-su-zA-Z_]"),
            "GBNF ident must exclude only d, f, t from id-start (including singleton 'e')"
        );

        // Exact simulation of the 3-branch GBNF ident trie from grammar/tracera_pipe.gbnf
        let is_id_cont = |b: u8| b.is_ascii_alphanumeric() || b == b'_';
        let gbnf_ident_matches = |s: &str| -> bool {
            let bs = s.as_bytes();
            if bs.is_empty() || !bs[1..].iter().all(|&c| is_id_cont(c)) {
                return false;
            }
            match bs[0] {
                b'a'..=b'c' | b'e' | b'g'..=b's' | b'u'..=b'z' | b'A'..=b'Z' | b'_' => true,
                b'd' => match bs.get(1) {
                    None => true,
                    Some(&b'e') => match bs.get(2) {
                        None => true,
                        Some(&b'f') => bs.len() >= 4,
                        Some(&c) => is_id_cont(c),
                    },
                    Some(&c) => is_id_cont(c),
                },
                b't' => match bs.get(1) {
                    None => true,
                    Some(&b'r') => match bs.get(2) {
                        None => true,
                        Some(&b'u') => match bs.get(3) {
                            None => true,
                            Some(&b'e') => bs.len() >= 5,
                            Some(&c) => is_id_cont(c),
                        },
                        Some(&c) => is_id_cont(c),
                    },
                    Some(&c) => is_id_cont(c),
                },
                b'f' => match bs.get(1) {
                    None => true,
                    Some(&b'a') => match bs.get(2) {
                        None => true,
                        Some(&b'l') => match bs.get(3) {
                            None => true,
                            Some(&b's') => match bs.get(4) {
                                None => true,
                                Some(&b'e') => bs.len() >= 6,
                                Some(&c) => is_id_cont(c),
                            },
                            Some(&c) => is_id_cont(c),
                        },
                        Some(&c) => is_id_cont(c),
                    },
                    Some(&c) => is_id_cont(c),
                },
                _ => false,
            }
        };

        // Cross-check GBNF trie 1-to-1 against lexer::tokenize on prefixes, substitutions, suffixes
        let mut samples: Vec<String> = vec![
            "def", "true", "false", "d", "de", "default", "def_", "def1", "t", "tr", "tru",
            "true_", "true1", "f", "fa", "fal", "fals", "false2", "false_", "for", "in", "e",
            "D1", "T1", "F1", "_x", "R10",
        ]
        .into_iter()
        .map(String::from)
        .collect();
        // Add all 1-char identifier substitutions of def, true, false
        for kw in ["def", "true", "false"] {
            for pos in 0..kw.len() {
                for ch in *b"aex0_Z" {
                    if pos == 0 && ch.is_ascii_digit() {
                        continue;
                    }
                    let mut b = kw.as_bytes().to_vec();
                    b[pos] = ch;
                    samples.push(String::from_utf8(b).unwrap());
                }
            }
        }
        for s in samples {
            let toks = crate::lexer::tokenize(&s).unwrap();
            let lexer_is_ident = matches!(toks.first().map(|t| &t.kind), Some(TokenKind::Ident(_)));
            assert_eq!(
                gbnf_ident_matches(&s),
                lexer_is_ident,
                "GBNF ident trie mismatch with lexer on '{}'",
                s
            );
        }
    }

    #[test]
    fn test_unary_recursion_depth_guard() {
        let deep = format!("x = {}1", "-".repeat(MAX_AST_DEPTH + 10));
        let err = parse_script(&deep).unwrap_err();
        assert!(
            err.msg.contains("AST nesting depth"),
            "expected AST depth error, got: {}",
            err.msg
        );
        // Shallow unary still parses cleanly
        assert!(parse_script("x = --+-1").is_ok());
    }

    #[test]
    fn test_r5_parser_iterative_chain_limits_and_duplicate_checks() {
        let chains = [
            format!("x = {}", vec!["1"; 500].join("+")),
            format!("x = {}", vec!["1"; 500].join("*")),
            format!("x = U1{}", ".a".repeat(500)),
            format!("x = U1{}", "[0]".repeat(500)),
            format!("x = R1{}", " | rot(0)".repeat(500)),
        ];
        for src in &chains {
            let err = parse_script(src).unwrap_err();
            assert!(
                err.msg.contains("expression chain depth exceeds limit (128)"),
                "expected chain depth error, got: {}",
                err.msg
            );
        }
        // Chains within limit still parse cleanly.
        assert!(parse_script(&format!("x = {}", vec!["1"; 128].join("+"))).is_ok());
        assert!(parse_script(&format!("x = R1{}", " | rot(0)".repeat(128))).is_ok());

        // Duplicate keyword argument & duplicate def parameter names rejected.
        let dup_kw = parse_script("R1 = res(\"0603\", \"10k\", value=\"1k\", value=\"2k\")").unwrap_err();
        assert!(dup_kw.msg.contains("duplicate keyword argument"), "got: {}", dup_kw.msg);
        let dup_param = parse_script("def f(x, x) = x").unwrap_err();
        assert!(dup_param.msg.contains("duplicate parameter name"), "got: {}", dup_param.msg);
    }
}
