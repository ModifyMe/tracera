//! AST for Tracera-Pipe (v3.1).

#[derive(Debug, Clone)]
pub struct Param {
    pub name: String,
    pub default: Option<Expr>,
}

#[derive(Debug, Clone)]
pub enum Stmt {
    Def {
        name: String,
        params: Vec<Param>,
        body: Expr,
        source: String,
        line: usize,
    },
    Assign {
        name: String,
        expr: Expr,
        line: usize,
    },
    Expr {
        expr: Expr,
        line: usize,
    },
}

#[derive(Debug, Clone)]
pub struct Arg {
    pub key: Option<String>,
    pub value: Expr,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
    Mod,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UnaryOp {
    Plus,
    Neg,
}

#[derive(Debug, Clone)]
pub enum Expr {
    Int(i64, usize),
    Float(f64, usize),
    Bool(bool, usize),
    Str(String, usize),
    Ident(String, usize),
    Tuple(Vec<Expr>, usize),
    List(Vec<Expr>, usize),
    ListComp {
        body: Box<Expr>,
        var: String,
        iter: Box<Expr>,
        line: usize,
    },
    Call {
        name: String,
        args: Vec<Arg>,
        line: usize,
    },
    Field {
        base: Box<Expr>,
        field: String,
        line: usize,
    },
    Index {
        base: Box<Expr>,
        index: Box<Expr>,
        line: usize,
    },
    Unary {
        op: UnaryOp,
        expr: Box<Expr>,
        line: usize,
    },
    Binary {
        op: BinOp,
        lhs: Box<Expr>,
        rhs: Box<Expr>,
        line: usize,
    },
    Pipe {
        lhs: Box<Expr>,
        op_name: String,
        args: Vec<Arg>,
        line: usize,
    },
}

impl Expr {
    pub fn line(&self) -> usize {
        match self {
            Expr::Int(_, l)
            | Expr::Float(_, l)
            | Expr::Bool(_, l)
            | Expr::Str(_, l)
            | Expr::Ident(_, l)
            | Expr::Tuple(_, l)
            | Expr::List(_, l)
            | Expr::ListComp { line: l, .. }
            | Expr::Call { line: l, .. }
            | Expr::Field { line: l, .. }
            | Expr::Index { line: l, .. }
            | Expr::Unary { line: l, .. }
            | Expr::Binary { line: l, .. }
            | Expr::Pipe { line: l, .. } => *l,
        }
    }
}
