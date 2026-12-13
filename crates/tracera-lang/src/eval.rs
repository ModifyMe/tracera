//! Evaluator for Tracera-Pipe (v3.1) with hard recursion/step/entity guardrails,
//! ComponentDraft vs CompRef semantics, Turn-2 mutations, and EvalHooks dispatch.

use std::collections::BTreeMap;
use std::sync::Arc;

use tracera_core::{
    deg_to_mdeg, fmt_nm_mm, imp_width_nm, ipc2152_width_nm, ipc2221_clearance_nm, mm_to_nm,
    norm_mdeg, polygon_area_2x, polygon_is_self_intersecting, rect_with_corner_radius_poly,
    refresh_auto_refdes, BoardOutline, BoardState, CardinalDir, Component, CopperOrigin, CoreError,
    DesignRules, DiffPair, EvalHooks, HoleType, Keepout, KeepoutLayers, KeepoutShape, Layer,
    MountType, Net, NetClass, PadRef, PadShape, PanelConfig, PanelStyle, PinType,
    PlacementConstraint, PlaneIntent, Pt, RectNm, RouteConfig, ScalarValue, SilkLabel, StackupKind,
    StitchConfig, TeardropConfig, TrackSegment, Via, MAX_BOARD_DIM_NM, MAX_COMPONENTS, MAX_CUTOUTS,
    MAX_DEF_RECURSION, MAX_EVAL_STEPS, MAX_LABELS, MAX_LABEL_CHARS, MAX_LIST_LEN, MAX_NETS,
    MAX_OUTLINE_VERTS, MAX_PADS, MAX_RIPUP, MAX_VIA_COST, MIN_BOARD_DIM_NM, MIN_RIPUP,
    MIN_VIA_COST, NM_PER_MIL, NM_PER_MM,
};
use tracera_fp::{
    ams1117, ch340c, configure_thermal_vias, custom_footprint, dfn, diode_pkg, dpak, fiducial,
    gullwing_ic, header, hole, jst_ph, jst_sh, lqfp, parse_kicad_mod, parse_kicad_netlist,
    parse_kicad_pcb_with_notes, qfn, screw_terminal, smd_chip, sot223, sot23, tact_switch,
    testpoint, usb_c, usblc6, xtal_3225, CustomPadSpec,
};

use crate::ast::{Arg, BinOp, Expr, Param, Stmt, UnaryOp};
use crate::parser::parse_script;
use crate::placer::{check_placement_cycles, legalize, resolve_placement};

#[derive(Debug, Clone, Default)]
pub struct EvalOutcome {
    pub moved: Vec<(String, i64)>,
    pub notes: Vec<String>,
    pub route_summary: Option<String>,
}

#[derive(Debug, Clone)]
struct UserDef {
    params: Vec<Param>,
    body: Expr,
}

#[derive(Debug, Clone)]
struct CustomPadDraft {
    spec: CustomPadSpec,
    mask_expansion_nm: Option<i64>,
    thermal_relief: Option<bool>,
    paste: Option<bool>,
}

#[derive(Debug, Clone)]
enum Val {
    Unit,
    Num(f64),
    Bool(bool),
    Str(String),
    Tuple(Vec<Val>),
    List(Vec<Val>),
    BoardRef,
    CompDraft {
        comp: Box<Component>,
        constraint: Option<PlacementConstraint>,
        custom_ref: Option<String>,
        unused_nc: bool,
    },
    CompRef(String),
    PadRefs(Vec<PadRef>),
    NetRef(String),
    CustomPad(CustomPadDraft),
    ViaWaypoint {
        pos: Pt,
        drill_nm: Option<i64>,
        od_nm: Option<i64>,
        tented_top: Option<bool>,
        tented_bottom: Option<bool>,
        to_layer: Option<Layer>,
    },
}

impl Val {
    fn as_num(&self, line: usize, ctx: &str) -> Result<f64, CoreError> {
        match *self {
            Val::Num(v) if v.is_finite() => Ok(v),
            _ => Err(CoreError::new(format!("line {}: expected number for {}", line, ctx))),
        }
    }

    fn as_int(&self, line: usize, ctx: &str) -> Result<i64, CoreError> {
        let v = self.as_num(line, ctx)?;
        if (v - v.round()).abs() > 1e-6 || v.abs() > 1e12 {
            return Err(CoreError::new(format!("line {}: expected integer for {}", line, ctx)));
        }
        Ok(v.round() as i64)
    }

    fn as_pos_usize(&self, line: usize, ctx: &str) -> Result<usize, CoreError> {
        let n = self.as_int(line, ctx)?;
        if n < 1 {
            return Err(CoreError::new(format!(
                "line {}: {} must be >= 1 (got {})",
                line, ctx, n
            )));
        }
        usize::try_from(n).map_err(|_| {
            CoreError::new(format!("line {}: {} out of range ({})", line, ctx, n))
        })
    }

    fn as_bool(&self, line: usize, ctx: &str) -> Result<bool, CoreError> {
        match *self {
            Val::Bool(b) => Ok(b),
            _ => Err(CoreError::new(format!("line {}: expected bool for {}", line, ctx))),
        }
    }

    fn as_str(&self, line: usize, ctx: &str) -> Result<&str, CoreError> {
        match self {
            Val::Str(s) => Ok(s.as_str()),
            _ => Err(CoreError::new(format!("line {}: expected string for {}", line, ctx))),
        }
    }

    fn as_pt_mm(&self, line: usize, ctx: &str) -> Result<Pt, CoreError> {
        match self {
            Val::Tuple(v) if v.len() == 2 => {
                let x = mm_to_nm(v[0].as_num(line, ctx)?)?;
                let y = mm_to_nm(v[1].as_num(line, ctx)?)?;
                Ok(Pt::new(x, y))
            }
            _ => Err(CoreError::new(format!("line {}: expected (x, y) tuple for {}", line, ctx))),
        }
    }

    fn to_scalar(&self) -> Option<ScalarValue> {
        match self {
            Val::Num(v) => Some(ScalarValue::Num(*v)),
            Val::Bool(b) => Some(ScalarValue::Bool(*b)),
            Val::Str(s) => Some(ScalarValue::Str(s.clone())),
            Val::CompRef(r) => Some(ScalarValue::CompRef(r.clone())),
            Val::PadRefs(ps) => Some(ScalarValue::PadRefs(ps.clone())),
            Val::Tuple(xs) => {
                let mut out = Vec::with_capacity(xs.len());
                for x in xs {
                    out.push(x.to_scalar()?);
                }
                Some(ScalarValue::Tuple(out))
            }
            Val::List(xs) => {
                let mut out = Vec::with_capacity(xs.len());
                for x in xs {
                    out.push(x.to_scalar()?);
                }
                Some(ScalarValue::List(out))
            }
            _ => None,
        }
    }

    fn from_scalar(s: &ScalarValue) -> Self {
        match s {
            ScalarValue::Num(v) => Val::Num(*v),
            ScalarValue::Bool(b) => Val::Bool(*b),
            ScalarValue::Str(x) => Val::Str(x.clone()),
            ScalarValue::CompRef(r) => Val::CompRef(r.clone()),
            ScalarValue::PadRefs(ps) => Val::PadRefs(ps.clone()),
            ScalarValue::Tuple(xs) => Val::Tuple(xs.iter().map(Self::from_scalar).collect()),
            ScalarValue::List(xs) => Val::List(xs.iter().map(Self::from_scalar).collect()),
        }
    }
}

pub fn eval_script(
    state: &mut BoardState,
    src: &str,
    hooks: &mut dyn EvalHooks,
) -> Result<EvalOutcome, CoreError> {
    let stmts = parse_script(src)?;
    // Rehydrate persisted `def` macros from BoardState.def_sources across Turn-2 evals
    let mut defs = BTreeMap::new();
    for (def_name, def_src) in state.def_sources.iter() {
        let parsed = parse_script(def_src)?;
        for s in parsed {
            if let Stmt::Def {
                name, params, body, ..
            } = s
            {
                defs.insert(
                    if name.is_empty() {
                        def_name.clone()
                    } else {
                        name
                    },
                    UserDef { params, body },
                );
            }
        }
    }
    let mut ctx = Evaluator {
        state,
        hooks,
        defs,
        locals: Vec::new(),
        steps: 0,
        rec_depth: 0,
        outcome: EvalOutcome::default(),
    };
    for stmt in stmts {
        ctx.exec_stmt(&stmt)?;
    }
    // Resolve any pending dirty placement constraints and refresh auto-refdes before exiting
    if ctx.state.outline.is_some() {
        if !ctx.state.placement_dirty.is_empty() {
            resolve_placement(ctx.state, false)?;
        }
        refresh_auto_refdes(ctx.state);
    }
    Ok(ctx.outcome)
}

struct Evaluator<'a> {
    state: &'a mut BoardState,
    hooks: &'a mut dyn EvalHooks,
    defs: BTreeMap<String, UserDef>,
    locals: Vec<BTreeMap<String, Val>>,
    steps: usize,
    rec_depth: usize,
    outcome: EvalOutcome,
}

impl<'a> Evaluator<'a> {
    fn tick(&mut self, line: usize) -> Result<(), CoreError> {
        self.steps += 1;
        if self.steps > MAX_EVAL_STEPS {
            return Err(CoreError::new(format!(
                "line {}: evaluation step limit ({}) exceeded",
                line, MAX_EVAL_STEPS
            )));
        }
        Ok(())
    }

    fn lookup_var(&self, name: &str) -> Option<Val> {
        for frame in self.locals.iter().rev() {
            if let Some(v) = frame.get(name) {
                return Some(v.clone());
            }
        }
        if self.state.components.contains_key(name) {
            return Some(Val::CompRef(name.to_string()));
        }
        if let Some(sv) = self.state.scalars.get(name) {
            return Some(Val::from_scalar(sv));
        }
        None
    }

    fn exec_stmt(&mut self, stmt: &Stmt) -> Result<(), CoreError> {
        match stmt {
            Stmt::Def {
                name,
                params,
                body,
                source,
                line,
            } => {
                if matches!(name.as_str(), "def" | "true" | "false") {
                    return Err(CoreError::new(format!(
                        "line {}: cannot shadow reserved keyword '{}'",
                        line, name
                    )));
                }
                self.defs.insert(
                    name.clone(),
                    UserDef {
                        params: params.clone(),
                        body: body.clone(),
                    },
                );
                Arc::make_mut(&mut self.state.def_sources).insert(name.clone(), source.clone());
                Ok(())
            }
            Stmt::Assign { name, expr, line } => {
                if matches!(name.as_str(), "def" | "true" | "false") {
                    return Err(CoreError::new(format!(
                        "line {}: cannot assign to reserved keyword '{}'",
                        line, name
                    )));
                }
                let val = self.eval_expr(expr)?;
                self.bind_name(name, val, *line)
            }
            Stmt::Expr { expr, line } => {
                let val = self.eval_expr(expr)?;
                if matches!(val, Val::CompDraft { .. }) {
                    return Err(CoreError::new(format!(
                        "line {}: unassigned component draft (assign to a refdes like `R1 = ...`)",
                        line
                    )));
                }
                Ok(())
            }
        }
    }

    fn bind_name(&mut self, name: &str, val: Val, line: usize) -> Result<(), CoreError> {
        match val {
            Val::CompDraft {
                comp,
                constraint,
                custom_ref,
                unused_nc,
            } => {
                let refdes = custom_ref.unwrap_or_else(|| name.to_string());
                self.commit_component(refdes.clone(), *comp, constraint, unused_nc, line)?;
                if name != refdes {
                    if !name.starts_with('_') {
                        Arc::make_mut(&mut self.state.scalars)
                            .insert(name.to_string(), ScalarValue::CompRef(refdes));
                    } else if let Some(frame) = self.locals.last_mut() {
                        frame.insert(name.to_string(), Val::CompRef(refdes));
                    } else {
                        self.locals
                            .push(BTreeMap::from([(name.to_string(), Val::CompRef(refdes))]));
                    }
                }
                Ok(())
            }
            Val::List(items) if items.iter().all(|v| matches!(v, Val::CompDraft { .. })) && !items.is_empty() => {
                let mut refs = Vec::with_capacity(items.len());
                for (idx, item) in items.into_iter().enumerate() {
                    if let Val::CompDraft {
                        comp,
                        constraint,
                        custom_ref,
                        unused_nc,
                    } = item
                    {
                        let refdes = custom_ref.unwrap_or_else(|| format!("{}_{}", name, idx));
                        self.commit_component(refdes.clone(), *comp, constraint, unused_nc, line)?;
                        refs.push(ScalarValue::CompRef(refdes));
                    }
                }
                let ref_list = ScalarValue::List(refs);
                if !name.starts_with('_') {
                    Arc::make_mut(&mut self.state.scalars).insert(name.to_string(), ref_list);
                } else {
                    let v = Val::from_scalar(&ref_list);
                    if let Some(frame) = self.locals.last_mut() {
                        frame.insert(name.to_string(), v);
                    } else {
                        self.locals.push(BTreeMap::from([(name.to_string(), v)]));
                    }
                }
                Ok(())
            }
            Val::CompRef(r) => {
                // Re-assignment `U1 = U1 | rot(90)` already mutated in place; alias `x = U1` persists CompRef
                if name != r {
                    if !name.starts_with('_') {
                        Arc::make_mut(&mut self.state.scalars)
                            .insert(name.to_string(), ScalarValue::CompRef(r));
                    } else if let Some(frame) = self.locals.last_mut() {
                        frame.insert(name.to_string(), Val::CompRef(r));
                    } else {
                        self.locals
                            .push(BTreeMap::from([(name.to_string(), Val::CompRef(r))]));
                    }
                }
                Ok(())
            }
            Val::Unit | Val::BoardRef | Val::NetRef(_) => Ok(()),
            other => {
                let sv = other.to_scalar().ok_or_else(|| {
                    CoreError::new(format!(
                        "line {}: cannot bind non-persistable value to '{}'",
                        line, name
                    ))
                })?;
                if !name.starts_with('_') {
                    Arc::make_mut(&mut self.state.scalars).insert(name.to_string(), sv);
                } else if let Some(frame) = self.locals.last_mut() {
                    frame.insert(name.to_string(), other);
                } else {
                    self.locals.push(BTreeMap::from([(name.to_string(), other)]));
                }
                Ok(())
            }
        }
    }

    fn commit_component(
        &mut self,
        refdes: String,
        mut comp: Component,
        constraint: Option<PlacementConstraint>,
        unused_nc: bool,
        line: usize,
    ) -> Result<(), CoreError> {
        if refdes.trim().is_empty() {
            return Err(CoreError::new(format!(
                "line {}: component refdes cannot be empty",
                line
            )));
        }
        if self.state.components.contains_key(&refdes) {
            return Err(CoreError::new(format!(
                "line {}: component '{}' already exists (use `remove({})` before replacing, or `{} | ...` to modify)",
                line, refdes, refdes, refdes
            )));
        }
        if self.state.components.len() >= MAX_COMPONENTS {
            return Err(CoreError::new(format!(
                "line {}: component limit ({}) exceeded",
                line, MAX_COMPONENTS
            )));
        }
        if self.state.total_pad_count() + comp.pads.len() > MAX_PADS {
            return Err(CoreError::new(format!(
                "line {}: pad limit ({}) exceeded",
                line, MAX_PADS
            )));
        }
        if unused_nc {
            // Mark any pad without a named alias as NC (nets added later also connect freely)
            let aliased: std::collections::BTreeSet<&str> = comp
                .pin_aliases
                .values()
                .flat_map(|v| v.iter().map(|s| s.as_str()))
                .collect();
            for p in &comp.pads {
                if !aliased.contains(p.id.as_str()) {
                    comp.nc_pads.insert(p.id.clone());
                }
            }
        }
        comp.refdes = refdes.clone();
        Arc::make_mut(&mut self.state.components).insert(refdes.clone(), comp);
        if let Some(c) = constraint {
            Arc::make_mut(&mut self.state.placement_dag).insert(refdes.clone(), c);
            check_placement_cycles(&self.state.placement_dag)?;
            Arc::make_mut(&mut self.state.placement_dirty).insert(refdes);
        }
        self.state.pours_dirty = true;
        Ok(())
    }

    fn eval_expr(&mut self, expr: &Expr) -> Result<Val, CoreError> {
        self.tick(expr.line())?;
        match expr {
            Expr::Int(v, _) => Ok(Val::Num(*v as f64)),
            Expr::Float(v, _) => Ok(Val::Num(*v)),
            Expr::Bool(b, _) => Ok(Val::Bool(*b)),
            Expr::Str(s, _) => Ok(Val::Str(s.clone())),
            Expr::Ident(name, line) => self.lookup_var(name).ok_or_else(|| {
                CoreError::new(format!("line {}: undefined identifier '{}'", line, name))
            }),
            Expr::Tuple(items, _) => {
                let mut out = Vec::with_capacity(items.len());
                for it in items {
                    out.push(self.eval_expr(it)?);
                }
                Ok(Val::Tuple(out))
            }
            Expr::List(items, line) => {
                if items.len() > MAX_LIST_LEN {
                    return Err(CoreError::new(format!(
                        "line {}: list length exceeds {}",
                        line, MAX_LIST_LEN
                    )));
                }
                let mut out = Vec::with_capacity(items.len());
                for it in items {
                    out.push(self.eval_expr(it)?);
                }
                Ok(Val::List(out))
            }
            Expr::ListComp {
                body,
                var,
                iter,
                line,
            } => {
                let iter_val = self.eval_expr(iter)?;
                let elems = match iter_val {
                    Val::List(xs) => xs,
                    _ => {
                        return Err(CoreError::new(format!(
                            "line {}: list comprehension iterable must be a list",
                            line
                        )))
                    }
                };
                if elems.len() > MAX_LIST_LEN {
                    return Err(CoreError::new(format!(
                        "line {}: comprehension exceeds {} items",
                        line, MAX_LIST_LEN
                    )));
                }
                let mut out = Vec::with_capacity(elems.len());
                for item in elems {
                    // Promote component refdes strings from `LEDs = [...]` into CompRef automatically
                    let bound = match &item {
                        Val::Str(s) if self.state.components.contains_key(s) => {
                            Val::CompRef(s.clone())
                        }
                        _ => item,
                    };
                    self.locals.push(BTreeMap::from([(var.clone(), bound)]));
                    let res = self.eval_expr(body);
                    self.locals.pop();
                    out.push(res?);
                }
                Ok(Val::List(out))
            }
            Expr::Unary { op, expr, line } => {
                let v = self.eval_expr(expr)?.as_num(*line, "unary operand")?;
                Ok(Val::Num(match op {
                    UnaryOp::Plus => v,
                    UnaryOp::Neg => -v,
                }))
            }
            Expr::Binary { op, lhs, rhs, line } => {
                let lv = self.eval_expr(lhs)?;
                let rv = self.eval_expr(rhs)?;
                if matches!(op, BinOp::Add) {
                    if let (Val::Str(a), Val::Str(b)) = (&lv, &rv) {
                        const MAX_STR_CONCAT_BYTES: usize = 65_536;
                        if a.len().saturating_add(b.len()) > MAX_STR_CONCAT_BYTES {
                            return Err(CoreError::new(format!(
                                "line {}: string concatenation exceeds {} byte limit",
                                line, MAX_STR_CONCAT_BYTES
                            )));
                        }
                        return Ok(Val::Str(format!("{}{}", a, b)));
                    }
                }
                let a = lv.as_num(*line, "lhs")?;
                let b = rv.as_num(*line, "rhs")?;
                let res = match op {
                    BinOp::Add => a + b,
                    BinOp::Sub => a - b,
                    BinOp::Mul => a * b,
                    BinOp::Div => {
                        if b == 0.0 {
                            return Err(CoreError::new(format!("line {}: division by zero", line)));
                        }
                        a / b
                    }
                    BinOp::Mod => {
                        if b == 0.0 {
                            return Err(CoreError::new(format!("line {}: modulo by zero", line)));
                        }
                        a % b
                    }
                };
                if !res.is_finite() {
                    return Err(CoreError::new(format!(
                        "line {}: arithmetic produced non-finite value",
                        line
                    )));
                }
                Ok(Val::Num(res))
            }
            Expr::Field { base, field, line } => {
                let bv = self.eval_expr(base)?;
                self.resolve_field(bv, field, *line)
            }
            Expr::Index { base, index, line } => {
                let bv = self.eval_expr(base)?;
                let iv = self.eval_expr(index)?;
                match (bv, iv) {
                    (Val::CompRef(refdes), Val::Str(pin)) => {
                        self.resolve_field(Val::CompRef(refdes), &pin, *line)
                    }
                    (Val::CompRef(refdes), Val::Num(n)) => {
                        let pin = (n.round() as i64).to_string();
                        self.resolve_field(Val::CompRef(refdes), &pin, *line)
                    }
                    (Val::List(xs), Val::Num(n)) => {
                        let idx = n.round() as isize;
                        if idx < 0 || (idx as usize) >= xs.len() {
                            return Err(CoreError::new(format!(
                                "line {}: list index {} out of bounds (len {})",
                                line,
                                idx,
                                xs.len()
                            )));
                        }
                        let item = xs[idx as usize].clone();
                        match item {
                            Val::Str(s) if self.state.components.contains_key(&s) => {
                                Ok(Val::CompRef(s))
                            }
                            other => Ok(other),
                        }
                    }
                    _ => Err(CoreError::new(format!("line {}: invalid index operation", line))),
                }
            }
            Expr::Call { name, args, line } => self.eval_call(name, args, *line),
            Expr::Pipe {
                lhs,
                op_name,
                args,
                line,
            } => {
                let target = self.eval_expr(lhs)?;
                self.eval_pipe(target, op_name, args, *line)
            }
        }
    }

    fn resolve_field(&self, bv: Val, field: &str, line: usize) -> Result<Val, CoreError> {
        let refdes = match bv {
            Val::CompRef(r) => r,
            Val::Str(s) if self.state.components.contains_key(&s) => s,
            _ => {
                return Err(CoreError::new(format!(
                    "line {}: cannot access '.{}' on non-component value",
                    line, field
                )))
            }
        };
        let comp = self.state.components.get(&refdes).ok_or_else(|| {
            CoreError::new(format!("line {}: unknown component '{}'", line, refdes))
        })?;
        let idxs = comp.resolve_pad_indices(field);
        if idxs.is_empty() {
            return Err(CoreError::new(format!(
                "line {}: component '{}' has no pin or alias '{}'",
                line, refdes, field
            )));
        }
        let pads = idxs
            .into_iter()
            .map(|i| PadRef::new(refdes.clone(), comp.pads[i].id.clone()))
            .collect();
        Ok(Val::PadRefs(pads))
    }

    fn eval_args(&mut self, args: &[Arg]) -> Result<(Vec<Val>, BTreeMap<String, Val>), CoreError> {
        let mut pos = Vec::new();
        let mut kw = BTreeMap::new();
        for a in args {
            let v = self.eval_expr(&a.value)?;
            if let Some(k) = &a.key {
                kw.insert(k.clone(), v);
            } else {
                pos.push(v);
            }
        }
        Ok((pos, kw))
    }

    #[inline(never)]
    fn call_user_def(
        &mut self,
        name: &str,
        def: &UserDef,
        args: &[Arg],
        line: usize,
    ) -> Result<Val, CoreError> {
        self.rec_depth += 1;
        if self.rec_depth > MAX_DEF_RECURSION {
            self.rec_depth -= 1;
            return Err(CoreError::new(format!(
                "line {}: recursion depth limit ({}) exceeded in '{}'",
                line, MAX_DEF_RECURSION, name
            )));
        }
        // Evaluate call arguments in the caller's scope before isolating callee locals
        let (pos, kw) = match self.eval_args(args) {
            Ok(v) => v,
            Err(e) => {
                self.rec_depth -= 1;
                return Err(e);
            }
        };
        if pos.len() > def.params.len() {
            self.rec_depth -= 1;
            return Err(CoreError::new(format!(
                "line {}: '{}' expects at most {} positional argument(s), got {}",
                line,
                name,
                def.params.len(),
                pos.len()
            )));
        }
        for k in kw.keys() {
            if !def.params.iter().any(|p| p.name == *k) {
                self.rec_depth -= 1;
                return Err(CoreError::new(format!(
                    "line {}: unknown keyword argument '{}' for '{}'",
                    line, k, name
                )));
            }
        }

        // Lexical scoping: isolate callee from outer caller frames (only globals + own frame visible)
        let saved_locals = std::mem::take(&mut self.locals);
        let mut frame = BTreeMap::new();
        for (idx, p) in def.params.iter().enumerate() {
            let v = if let Some(kv) = kw.get(&p.name) {
                if idx < pos.len() {
                    self.locals = saved_locals;
                    self.rec_depth -= 1;
                    return Err(CoreError::new(format!(
                        "line {}: '{}' got multiple values for argument '{}'",
                        line, name, p.name
                    )));
                }
                kv.clone()
            } else if idx < pos.len() {
                pos[idx].clone()
            } else if let Some(dexpr) = &p.default {
                match self.eval_expr(dexpr) {
                    Ok(dv) => dv,
                    Err(e) => {
                        self.locals = saved_locals;
                        self.rec_depth -= 1;
                        return Err(e);
                    }
                }
            } else {
                self.locals = saved_locals;
                self.rec_depth -= 1;
                return Err(CoreError::new(format!(
                    "line {}: missing argument '{}' for '{}'",
                    line, p.name, name
                )));
            };
            frame.insert(p.name.clone(), v);
        }
        self.locals.push(frame);
        let res = self.eval_expr(&def.body);
        self.locals = saved_locals;
        self.rec_depth -= 1;
        res
    }

    fn eval_call(&mut self, name: &str, args: &[Arg], line: usize) -> Result<Val, CoreError> {
        // Check user-defined `def` macro first (isolated stack frame for safe recursion)
        if let Some(def) = self.defs.get(name).cloned() {
            return self.call_user_def(name, &def, args, line);
        }
        self.eval_builtin_call(name, args, line)
    }

    #[inline(never)]
    fn eval_builtin_call(&mut self, name: &str, args: &[Arg], line: usize) -> Result<Val, CoreError> {

        let (pos, kw) = self.eval_args(args)?;
        match name {
            "mil" => {
                reject_unknown_kwargs(&kw, &[], "mil", line)?;
                let v = pos
                    .first()
                    .ok_or_else(|| CoreError::new(format!("line {}: mil(x) requires 1 arg", line)))?
                    .as_num(line, "mil")?;
                Ok(Val::Num(v * (NM_PER_MIL as f64) / (NM_PER_MM as f64)))
            }
            "str" => {
                reject_unknown_kwargs(&kw, &[], "str", line)?;
                if pos.len() != 1 {
                    return Err(CoreError::new(format!(
                        "line {}: str(x) requires exactly 1 positional argument",
                        line
                    )));
                }
                let s = match &pos[0] {
                    Val::Str(s) => s.clone(),
                    Val::Num(v) => {
                        if (*v - v.round()).abs() < 1e-9 && v.abs() < 1e15 {
                            format!("{}", v.round() as i64)
                        } else {
                            format!("{}", v)
                        }
                    }
                    Val::Bool(b) => {
                        if *b {
                            "true".to_string()
                        } else {
                            "false".to_string()
                        }
                    }
                    Val::CompRef(r) => r.clone(),
                    Val::NetRef(n) => n.clone(),
                    other => {
                        return Err(CoreError::new(format!(
                            "line {}: str() cannot format {:?}",
                            line, other
                        )))
                    }
                };
                Ok(Val::Str(s))
            }
            "ipc_width" => {
                reject_unknown_kwargs(&kw, &["current", "temp_rise", "oz", "copper_oz"], "ipc_width", line)?;
                let current = pos
                    .first()
                    .or_else(|| kw.get("current"))
                    .ok_or_else(|| {
                        CoreError::new(format!("line {}: ipc_width(current, ...) requires current (A)", line))
                    })?
                    .as_num(line, "current")?;
                let temp_rise = pos
                    .get(1)
                    .or_else(|| kw.get("temp_rise"))
                    .map(|v| v.as_num(line, "temp_rise"))
                    .transpose()?
                    .unwrap_or(10.0);
                let default_oz = self
                    .state
                    .outline
                    .as_ref()
                    .map(|o| o.copper_oz as i64)
                    .unwrap_or(1);
                let oz = pos
                    .get(2)
                    .or_else(|| kw.get("oz"))
                    .or_else(|| kw.get("copper_oz"))
                    .map(|v| v.as_int(line, "oz"))
                    .transpose()?
                    .unwrap_or(default_oz);
                if !(1..=4).contains(&oz) {
                    return Err(CoreError::new(format!(
                        "line {}: ipc_width oz must be in 1..=4",
                        line
                    )));
                }
                let nm = ipc2152_width_nm(current, oz as u8, temp_rise)?;
                Ok(Val::Num(nm as f64 / NM_PER_MM as f64))
            }
            "ipc_clearance" => {
                reject_unknown_kwargs(&kw, &["voltage", "coated"], "ipc_clearance", line)?;
                let voltage = pos
                    .first()
                    .or_else(|| kw.get("voltage"))
                    .ok_or_else(|| {
                        CoreError::new(format!(
                            "line {}: ipc_clearance(voltage, ...) requires voltage (V peak)",
                            line
                        ))
                    })?
                    .as_num(line, "voltage")?;
                let coated = pos
                    .get(1)
                    .or_else(|| kw.get("coated"))
                    .map(|v| v.as_bool(line, "coated"))
                    .transpose()?
                    .unwrap_or(false);
                let nm = ipc2221_clearance_nm(voltage, coated)?;
                Ok(Val::Num(nm as f64 / NM_PER_MM as f64))
            }
            "imp_width" => {
                reject_unknown_kwargs(&kw, &["z", "z_ohm", "diff", "stackup"], "imp_width", line)?;
                let z_ohm = pos
                    .first()
                    .or_else(|| kw.get("z"))
                    .or_else(|| kw.get("z_ohm"))
                    .ok_or_else(|| {
                        CoreError::new(format!(
                            "line {}: imp_width(z_ohm, diff=false) requires target impedance (ohm)",
                            line
                        ))
                    })?
                    .as_num(line, "z_ohm")?;
                let diff = pos
                    .get(1)
                    .or_else(|| kw.get("diff"))
                    .map(|v| v.as_bool(line, "diff"))
                    .transpose()?
                    .unwrap_or(false);
                let stackup = match kw.get("stackup").map(|v| v.as_str(line, "stackup")).transpose()? {
                    Some(s) => parse_stackup_kind(s, line)?,
                    None => self.state.stackup(),
                };
                let nm = imp_width_nm(stackup, z_ohm, diff)?;
                Ok(Val::Num(nm as f64 / NM_PER_MM as f64))
            }
            "teardrops" => {
                let cfg = parse_teardrop_cfg(&pos, &kw, line)?;
                if cfg.is_none() {
                    Arc::make_mut(&mut self.state.teardrops).clear();
                }
                self.state.teardrops_cfg = cfg;
                self.state.pours_dirty = true;
                Ok(Val::Unit)
            }
            "range" => {
                reject_unknown_kwargs(&kw, &[], "range", line)?;
                let (start, stop, step) = match pos.len() {
                    1 => (0, pos[0].as_int(line, "stop")?, 1),
                    2 => (pos[0].as_int(line, "start")?, pos[1].as_int(line, "stop")?, 1),
                    3 => (
                        pos[0].as_int(line, "start")?,
                        pos[1].as_int(line, "stop")?,
                        pos[2].as_int(line, "step")?,
                    ),
                    _ => {
                        return Err(CoreError::new(format!(
                            "line {}: range() expects 1..=3 integer args",
                            line
                        )))
                    }
                };
                if step == 0 {
                    return Err(CoreError::new(format!("line {}: range() step cannot be 0", line)));
                }
                let mut out = Vec::new();
                let mut cur = start;
                while (step > 0 && cur < stop) || (step < 0 && cur > stop) {
                    if out.len() >= MAX_LIST_LEN {
                        return Err(CoreError::new(format!(
                            "line {}: range() exceeds {} items",
                            line, MAX_LIST_LEN
                        )));
                    }
                    out.push(Val::Num(cur as f64));
                    cur += step;
                }
                Ok(Val::List(out))
            }
            "board" => {
                reject_unknown_kwargs(
                    &kw,
                    &[
                        "w",
                        "width",
                        "h",
                        "height",
                        "rules",
                        "layers",
                        "stackup",
                        "copper_oz",
                        "thickness",
                    ],
                    "board",
                    line,
                )?;
                let w = mm_to_nm(
                    pos.first()
                        .or_else(|| kw.get("w"))
                        .or_else(|| kw.get("width"))
                        .ok_or_else(|| CoreError::new(format!("line {}: board(w, h) requires width", line)))?
                        .as_num(line, "width")?,
                )?;
                let h = mm_to_nm(
                    pos.get(1)
                        .or_else(|| kw.get("h"))
                        .or_else(|| kw.get("height"))
                        .ok_or_else(|| CoreError::new(format!("line {}: board(w, h) requires height", line)))?
                        .as_num(line, "height")?,
                )?;
                if !(MIN_BOARD_DIM_NM..=MAX_BOARD_DIM_NM).contains(&w)
                    || !(MIN_BOARD_DIM_NM..=MAX_BOARD_DIM_NM).contains(&h)
                {
                    return Err(CoreError::new(format!(
                        "line {}: board dimensions must be within [2.0, 500.0] mm",
                        line
                    )));
                }
                let (rules_name, layer_count, stackup) =
                    resolve_board_stackup_and_rules(&kw, line)?;
                if layer_count < 4 && state_has_inner_layer_geometry(self.state) {
                    return Err(CoreError::new(format!(
                        "line {}: cannot downgrade 4-layer board to 2-layer while In1/In2 geometry exists",
                        line
                    )));
                }
                let copper_oz = kw
                    .get("copper_oz")
                    .map(|v| v.as_int(line, "copper_oz"))
                    .transpose()?
                    .unwrap_or(1);
                if !(1..=2).contains(&copper_oz) {
                    return Err(CoreError::new(format!(
                        "line {}: copper_oz must be 1 or 2",
                        line
                    )));
                }
                let thickness = kw
                    .get("thickness")
                    .map(|v| mm_to_nm(v.as_num(line, "thickness")?))
                    .transpose()?
                    .unwrap_or(BoardState::DEFAULT_THICKNESS_NM);
                if !(400_000..=3_200_000).contains(&thickness) {
                    return Err(CoreError::new(format!(
                        "line {}: thickness must be 0.4..=3.2 mm",
                        line
                    )));
                }
                let rules = DesignRules::from_preset(rules_name)?.with_copper_oz(copper_oz as u8);
                self.state.rules = Arc::new(rules);
                self.state.outline = Some(Arc::new(
                    BoardOutline::rect(w, h, thickness, copper_oz as u8)
                        .with_stackup(layer_count, stackup),
                ));
                // Turn-2 board resize dirties all DAG-placed components (center/edge/near/beside)
                let dag_keys: Vec<String> = self.state.placement_dag.keys().cloned().collect();
                Arc::make_mut(&mut self.state.placement_dirty).extend(dag_keys);
                self.state.pours_dirty = true;
                Ok(Val::BoardRef)
            }
            "board_poly" => {
                reject_unknown_kwargs(
                    &kw,
                    &["rules", "layers", "stackup", "copper_oz", "thickness"],
                    "board_poly",
                    line,
                )?;
                let pts_val = pos.first().ok_or_else(|| {
                    CoreError::new(format!("line {}: board_poly([(x,y), ...]) requires vertex list", line))
                })?;
                let list = match pts_val {
                    Val::List(xs) => xs,
                    _ => {
                        return Err(CoreError::new(format!(
                            "line {}: board_poly expects a list of (x, y) tuples",
                            line
                        )))
                    }
                };
                if list.len() < 3 || list.len() > MAX_OUTLINE_VERTS {
                    return Err(CoreError::new(format!(
                        "line {}: board_poly requires 3..={} vertices",
                        line, MAX_OUTLINE_VERTS
                    )));
                }
                let mut pts = Vec::with_capacity(list.len());
                for v in list {
                    pts.push(v.as_pt_mm(line, "board_poly vertex")?);
                }
                if polygon_area_2x(&pts) == 0 || polygon_is_self_intersecting(&pts) {
                    return Err(CoreError::new(format!(
                        "line {}: board_poly must be non-degenerate and non-self-intersecting",
                        line
                    )));
                }
                if polygon_area_2x(&pts) < 0 {
                    pts.reverse();
                }
                let bb = tracera_core::polygon_bbox(&pts);
                if !(MIN_BOARD_DIM_NM..=MAX_BOARD_DIM_NM).contains(&bb.width())
                    || !(MIN_BOARD_DIM_NM..=MAX_BOARD_DIM_NM).contains(&bb.height())
                {
                    return Err(CoreError::new(format!(
                        "line {}: board_poly bbox must be within [2.0, 500.0] mm",
                        line
                    )));
                }
                // Normalize origin so Edge.Cuts bbox bottom-left is (0, 0)
                for p in &mut pts {
                    p.x -= bb.min_x;
                    p.y -= bb.min_y;
                }
                let (rules_name, layer_count, stackup) =
                    resolve_board_stackup_and_rules(&kw, line)?;
                if layer_count < 4 && state_has_inner_layer_geometry(self.state) {
                    return Err(CoreError::new(format!(
                        "line {}: cannot downgrade 4-layer board to 2-layer while In1/In2 geometry exists",
                        line
                    )));
                }
                let copper_oz = kw
                    .get("copper_oz")
                    .map(|v| v.as_int(line, "copper_oz"))
                    .transpose()?
                    .unwrap_or(1);
                if !(1..=2).contains(&copper_oz) {
                    return Err(CoreError::new(format!(
                        "line {}: copper_oz must be 1 or 2",
                        line
                    )));
                }
                let thickness = kw
                    .get("thickness")
                    .map(|v| mm_to_nm(v.as_num(line, "thickness")?))
                    .transpose()?
                    .unwrap_or(BoardState::DEFAULT_THICKNESS_NM);
                if !(400_000..=3_200_000).contains(&thickness) {
                    return Err(CoreError::new(format!(
                        "line {}: thickness must be 0.4..=3.2 mm",
                        line
                    )));
                }
                let rules = DesignRules::from_preset(rules_name)?.with_copper_oz(copper_oz as u8);
                self.state.rules = Arc::new(rules);
                self.state.outline = Some(Arc::new(BoardOutline {
                    width_nm: bb.width(),
                    height_nm: bb.height(),
                    corner_radius_nm: 0,
                    outer: pts,
                    cutouts: Vec::new(),
                    thickness_nm: thickness,
                    copper_oz: copper_oz as u8,
                    layer_count,
                    stackup,
                    vscore_lines: Vec::new(),
                }));
                let dag_keys: Vec<String> = self.state.placement_dag.keys().cloned().collect();
                Arc::make_mut(&mut self.state.placement_dirty).extend(dag_keys);
                self.state.pours_dirty = true;
                Ok(Val::BoardRef)
            }
            // Passives
            "res" | "cap" | "ind" | "led" | "diode" => {
                reject_unknown_kwargs(&kw, &["pkg", "val", "value", "lcsc", "mpn", "dnp"], name, line)?;
                let pkg = pos
                    .first()
                    .or_else(|| kw.get("pkg"))
                    .ok_or_else(|| CoreError::new(format!("line {}: {}(pkg, val) requires package", line, name)))?
                    .as_str(line, "pkg")?;
                let val_str = pos
                    .get(1)
                    .or_else(|| kw.get("val"))
                    .or_else(|| kw.get("value"))
                    .map(|v| v.as_str(line, "value"))
                    .transpose()?
                    .unwrap_or("");
                let mut comp = if name == "diode"
                    && matches!(
                        pkg.to_ascii_uppercase().as_str(),
                        "SMA" | "SMB" | "SOD-323" | "SOD-123"
                    ) {
                    diode_pkg(pkg, val_str, &self.state.rules)?
                } else {
                    smd_chip(name, pkg, val_str, &self.state.rules)?
                };
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc: false,
                })
            }
            // ICs & Connectors
            "sot23" => {
                reject_unknown_kwargs(
                    &kw,
                    &["pins", "unused", "val", "value", "lcsc", "mpn", "dnp"],
                    "sot23",
                    line,
                )?;
                let n = pos
                    .first()
                    .or_else(|| kw.get("pins"))
                    .map(|v| v.as_pos_usize(line, "pins"))
                    .transpose()?
                    .unwrap_or(3);
                let mut comp = sot23(n, &self.state.rules)?;
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "sot223" => {
                reject_unknown_kwargs(
                    &kw,
                    &["unused", "val", "value", "lcsc", "mpn", "dnp"],
                    "sot223",
                    line,
                )?;
                let mut comp = sot223(&self.state.rules);
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "soic" | "ssop" | "tssop" => {
                reject_unknown_kwargs(
                    &kw,
                    &["pins", "pitch", "body_w", "unused", "val", "value", "lcsc", "mpn", "dnp"],
                    name,
                    line,
                )?;
                let n = pos
                    .first()
                    .or_else(|| kw.get("pins"))
                    .ok_or_else(|| CoreError::new(format!("line {}: {}(n) requires pin count", line, name)))?
                    .as_pos_usize(line, "pins")?;
                let def_pitch = if name == "soic" { 1.27 } else { 0.65 };
                let def_bw = if name == "soic" { 3.9 } else { 4.4 };
                let pitch = mm_to_nm(
                    kw.get("pitch")
                        .map(|v| v.as_num(line, "pitch"))
                        .transpose()?
                        .unwrap_or(def_pitch),
                )?;
                let bw = mm_to_nm(
                    kw.get("body_w")
                        .map(|v| v.as_num(line, "body_w"))
                        .transpose()?
                        .unwrap_or(def_bw),
                )?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                let mut comp = gullwing_ic(name, n, pitch, bw, &self.state.rules)?;
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "qfn" => {
                reject_unknown_kwargs(
                    &kw,
                    &["pins", "pitch", "body", "epad", "unused", "val", "value", "lcsc", "mpn", "dnp"],
                    "qfn",
                    line,
                )?;
                let n = pos
                    .first()
                    .or_else(|| kw.get("pins"))
                    .ok_or_else(|| CoreError::new(format!("line {}: qfn(n, ...) requires pin count", line)))?
                    .as_pos_usize(line, "pins")?;
                let pitch = mm_to_nm(
                    kw.get("pitch")
                        .map(|v| v.as_num(line, "pitch"))
                        .transpose()?
                        .unwrap_or(0.5),
                )?;
                let body = mm_to_nm(
                    kw.get("body")
                        .map(|v| v.as_num(line, "body"))
                        .transpose()?
                        .unwrap_or(3.0),
                )?;
                let epad = mm_to_nm(
                    kw.get("epad")
                        .map(|v| v.as_num(line, "epad"))
                        .transpose()?
                        .unwrap_or(0.0),
                )?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                let mut comp = qfn(n, pitch, body, epad, &self.state.rules)?;
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "dfn" => {
                reject_unknown_kwargs(
                    &kw,
                    &["pins", "pitch", "body", "epad", "unused", "val", "value", "lcsc", "mpn", "dnp"],
                    "dfn",
                    line,
                )?;
                let n = pos
                    .first()
                    .or_else(|| kw.get("pins"))
                    .ok_or_else(|| CoreError::new(format!("line {}: dfn(n, ...) requires pin count", line)))?
                    .as_pos_usize(line, "pins")?;
                let pitch = mm_to_nm(
                    kw.get("pitch")
                        .map(|v| v.as_num(line, "pitch"))
                        .transpose()?
                        .unwrap_or(0.5),
                )?;
                let (body_w, body_h) = match kw.get("body") {
                    Some(v) => parse_size_or_pair(v, line, "body")?,
                    None => (3_000_000, 3_000_000),
                };
                let (epad_w, epad_h) = match kw.get("epad") {
                    Some(v) => parse_size_or_pair(v, line, "epad")?,
                    None => (0, 0),
                };
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                let mut comp = dfn(n, pitch, body_w, body_h, epad_w, epad_h, &self.state.rules)?;
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "lqfp" => {
                reject_unknown_kwargs(
                    &kw,
                    &["pins", "pitch", "body", "unused", "val", "value", "lcsc", "mpn", "dnp"],
                    "lqfp",
                    line,
                )?;
                let n = pos
                    .first()
                    .or_else(|| kw.get("pins"))
                    .ok_or_else(|| CoreError::new(format!("line {}: lqfp(n, ...) requires pin count", line)))?
                    .as_pos_usize(line, "pins")?;
                let pitch = mm_to_nm(
                    kw.get("pitch")
                        .map(|v| v.as_num(line, "pitch"))
                        .transpose()?
                        .unwrap_or(0.5),
                )?;
                let body = mm_to_nm(
                    kw.get("body")
                        .map(|v| v.as_num(line, "body"))
                        .transpose()?
                        .unwrap_or(7.0),
                )?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                let mut comp = lqfp(n, pitch, body, &self.state.rules)?;
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "dpak" => {
                reject_unknown_kwargs(&kw, &["unused", "val", "value", "lcsc", "mpn", "dnp"], "dpak", line)?;
                let mut comp = dpak(&self.state.rules);
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "usblc6" => {
                reject_unknown_kwargs(&kw, &["unused", "val", "value", "lcsc", "mpn", "dnp"], "usblc6", line)?;
                let mut comp = usblc6(&self.state.rules);
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "xtal_3225" => {
                reject_unknown_kwargs(&kw, &["unused", "val", "value", "lcsc", "mpn", "dnp"], "xtal_3225", line)?;
                let mut comp = xtal_3225(&self.state.rules);
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "tact_switch" => {
                reject_unknown_kwargs(&kw, &["unused", "val", "value", "lcsc", "mpn", "dnp"], "tact_switch", line)?;
                let mut comp = tact_switch(&self.state.rules);
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "jst_ph" => {
                reject_unknown_kwargs(&kw, &["pins", "unused", "val", "value", "lcsc", "mpn", "dnp"], "jst_ph", line)?;
                let n = pos
                    .first()
                    .or_else(|| kw.get("pins"))
                    .map(|v| v.as_pos_usize(line, "pins"))
                    .transpose()?
                    .unwrap_or(2);
                let mut comp = jst_ph(n, &self.state.rules)?;
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "screw_terminal" => {
                reject_unknown_kwargs(&kw, &["pins", "pitch", "unused", "val", "value", "lcsc", "mpn", "dnp"], "screw_terminal", line)?;
                let n = pos
                    .first()
                    .or_else(|| kw.get("pins"))
                    .map(|v| v.as_pos_usize(line, "pins"))
                    .transpose()?
                    .unwrap_or(2);
                let pitch = mm_to_nm(
                    kw.get("pitch")
                        .map(|v| v.as_num(line, "pitch"))
                        .transpose()?
                        .unwrap_or(5.08),
                )?;
                let mut comp = screw_terminal(n, pitch, &self.state.rules)?;
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "kicad_mod" => {
                reject_unknown_kwargs(&kw, &["src", "unused", "val", "value", "lcsc", "mpn", "dnp"], "kicad_mod", line)?;
                let src = pos
                    .first()
                    .or_else(|| kw.get("src"))
                    .ok_or_else(|| CoreError::new(format!("line {}: kicad_mod(src) requires S-expr string", line)))?
                    .as_str(line, "src")?;
                let mut comp = parse_kicad_mod(src, &self.state.rules)?;
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "pad" => {
                reject_unknown_kwargs(
                    &kw,
                    &[
                        "id", "at", "size", "rot", "shape", "r", "radius", "hole", "plated",
                        "drill", "slot", "mask", "thermal", "paste",
                    ],
                    "pad",
                    line,
                )?;
                let id_val = pos.first().or_else(|| kw.get("id")).ok_or_else(|| {
                    CoreError::new(format!("line {}: pad(id, ...) requires pad id", line))
                })?;
                let id = match id_val {
                    Val::Str(s) => s.clone(),
                    Val::Num(n) => (n.round() as i64).to_string(),
                    _ => {
                        return Err(CoreError::new(format!(
                            "line {}: pad id must be string or integer",
                            line
                        )))
                    }
                };
                let at = kw
                    .get("at")
                    .or_else(|| pos.get(1))
                    .map(|v| v.as_pt_mm(line, "at"))
                    .transpose()?
                    .unwrap_or(Pt::new(0, 0));
                let size = kw
                    .get("size")
                    .or_else(|| pos.get(2))
                    .map(|v| parse_size_or_pair(v, line, "size"))
                    .transpose()?
                    .unwrap_or((0, 0));
                let rot_mdeg = deg_to_mdeg(
                    kw.get("rot")
                        .map(|v| v.as_num(line, "rot"))
                        .transpose()?
                        .unwrap_or(0.0),
                )?;
                let drill_nm = kw
                    .get("drill")
                    .map(|v| mm_to_nm(v.as_num(line, "drill")?))
                    .transpose()?
                    .unwrap_or(0);
                let slot_nm = kw
                    .get("slot")
                    .map(|v| parse_size_or_pair(v, line, "slot"))
                    .transpose()?;
                let hole_type = if let Some(h) = kw.get("hole") {
                    match h.as_str(line, "hole")? {
                        "none" | "smd" => HoleType::None,
                        "pth" | "thru_hole" => HoleType::Pth,
                        "npth" | "np_thru_hole" => HoleType::Npth,
                        other => {
                            return Err(CoreError::new(format!(
                                "line {}: unknown pad hole type '{}' (expected none|pth|npth)",
                                line, other
                            )))
                        }
                    }
                } else if let Some(pl) = kw.get("plated") {
                    if pl.as_bool(line, "plated")? {
                        HoleType::Pth
                    } else {
                        HoleType::Npth
                    }
                } else if drill_nm > 0 || slot_nm.is_some() {
                    HoleType::Pth
                } else {
                    HoleType::None
                };
                let shape_str = kw
                    .get("shape")
                    .map(|v| v.as_str(line, "shape"))
                    .transpose()?
                    .unwrap_or("rect");
                let shape = match shape_str {
                    "rect" => PadShape::Rect,
                    "circle" => PadShape::Circle,
                    "oval" | "obround" => PadShape::Obround,
                    "roundrect" => {
                        let r_nm = kw
                            .get("r")
                            .or_else(|| kw.get("radius"))
                            .map(|v| mm_to_nm(v.as_num(line, "radius")?))
                            .transpose()?
                            .unwrap_or_else(|| (size.0.min(size.1)) / 4);
                        PadShape::RoundedRect {
                            radius_nm: r_nm.max(0),
                        }
                    }
                    other => {
                        return Err(CoreError::new(format!(
                            "line {}: unknown pad shape '{}' (expected rect|roundrect|circle|oval)",
                            line, other
                        )))
                    }
                };
                let mask_expansion_nm = kw
                    .get("mask")
                    .map(|v| mm_to_nm(v.as_num(line, "mask")?))
                    .transpose()?;
                let thermal_relief = kw
                    .get("thermal")
                    .map(|v| v.as_bool(line, "thermal"))
                    .transpose()?;
                let paste = kw
                    .get("paste")
                    .map(|v| v.as_bool(line, "paste"))
                    .transpose()?;
                Ok(Val::CustomPad(CustomPadDraft {
                    spec: CustomPadSpec {
                        id,
                        pos: at,
                        size,
                        rot_mdeg,
                        shape,
                        hole_type,
                        drill_nm,
                        slot_nm,
                    },
                    mask_expansion_nm,
                    thermal_relief,
                    paste,
                }))
            }
            "custom_footprint" => {
                reject_unknown_kwargs(
                    &kw,
                    &[
                        "name",
                        "pads",
                        "body",
                        "courtyard",
                        "crtyd",
                        "mount",
                        "overhang",
                        "unused",
                        "val",
                        "value",
                        "lcsc",
                        "mpn",
                        "dnp",
                    ],
                    "custom_footprint",
                    line,
                )?;
                let fp_name = pos
                    .first()
                    .or_else(|| kw.get("name"))
                    .ok_or_else(|| {
                        CoreError::new(format!(
                            "line {}: custom_footprint(name, pads=[...]) requires name",
                            line
                        ))
                    })?
                    .as_str(line, "name")?;
                let pads_val = kw.get("pads").or_else(|| pos.get(1)).ok_or_else(|| {
                    CoreError::new(format!(
                        "line {}: custom_footprint requires pads=[pad(...), ...]",
                        line
                    ))
                })?;
                let Val::List(pad_vals) = pads_val else {
                    return Err(CoreError::new(format!(
                        "line {}: custom_footprint pads must be a list of pad(...)",
                        line
                    )));
                };
                let mut drafts = Vec::with_capacity(pad_vals.len());
                for pv in pad_vals {
                    match pv {
                        Val::CustomPad(d) => drafts.push(d.clone()),
                        _ => {
                            return Err(CoreError::new(format!(
                                "line {}: custom_footprint pads entries must be pad(...)",
                                line
                            )))
                        }
                    }
                }
                let specs: Vec<CustomPadSpec> = drafts.iter().map(|d| d.spec.clone()).collect();
                let body_rect = kw
                    .get("body")
                    .map(|v| parse_rect_mm(v, line, "body"))
                    .transpose()?;
                let mut comp =
                    custom_footprint(fp_name, specs, body_rect, Vec::new(), &self.state.rules)?;
                // Apply explicit per-pad overrides (mask margin, thermal relief, paste, NPTH size)
                for (pad, draft) in comp.pads.iter_mut().zip(drafts.iter()) {
                    if let Some(m) = draft.mask_expansion_nm {
                        pad.mask_expansion_nm = Some(match pad.mask_expansion_nm {
                            Some(clamped) => m.min(clamped),
                            None => m,
                        });
                    }
                    if let Some(tr) = draft.thermal_relief {
                        pad.thermal_relief = tr;
                    }
                    if let Some(has_paste) = draft.paste {
                        if !has_paste {
                            pad.paste_apertures.clear();
                        } else if pad.paste_apertures.is_empty()
                            && pad.hole_type == HoleType::None
                            && pad.size.0 > 0
                            && pad.size.1 > 0
                        {
                            pad.paste_apertures
                                .push(RectNm::from_center_size(Pt::new(0, 0), pad.size.0, pad.size.1));
                        }
                    }
                    if pad.hole_type == HoleType::Npth && draft.spec.size == (0, 0) {
                        pad.size = (0, 0);
                    }
                }
                if let Some(cv) = kw.get("courtyard").or_else(|| kw.get("crtyd")) {
                    comp.courtyard = parse_rect_mm(cv, line, "courtyard")?;
                }
                if let Some(mv) = kw.get("mount") {
                    comp.mount_type = match mv.as_str(line, "mount")? {
                        "smd" => MountType::Smd,
                        "tht" => MountType::Tht,
                        "mech" => MountType::Mech,
                        other => {
                            return Err(CoreError::new(format!(
                                "line {}: unknown mount type '{}' (expected smd|tht|mech)",
                                line, other
                            )))
                        }
                    };
                }
                if let Some(ov) = kw.get("overhang") {
                    comp.allow_edge_overhang = ov.as_bool(line, "overhang")?;
                }
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                let unused_nc =
                    kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "import_kicad" => {
                reject_unknown_kwargs(&kw, &["src", "rules"], "import_kicad", line)?;
                let src = pos
                    .first()
                    .or_else(|| kw.get("src"))
                    .ok_or_else(|| CoreError::new(format!("line {}: import_kicad(src) requires KiCad S-expr string", line)))?
                    .as_str(line, "src")?;
                let rules = if let Some(rv) = kw.get("rules") {
                    DesignRules::from_preset(rv.as_str(line, "rules")?)?
                } else {
                    self.state.rules.as_ref().clone()
                };
                let (parsed, notes) = parse_kicad_pcb_with_notes(src, &rules)?;
                *self.state = parsed;
                self.outcome.notes.extend(notes);
                Ok(Val::BoardRef)
            }
            "import_netlist" => {
                reject_unknown_kwargs(&kw, &["src", "strict"], "import_netlist", line)?;
                let src = pos
                    .first()
                    .or_else(|| kw.get("src"))
                    .ok_or_else(|| {
                        CoreError::new(format!(
                            "line {}: import_netlist(src) requires KiCad .net S-expr string",
                            line
                        ))
                    })?
                    .as_str(line, "src")?;
                let strict = kw
                    .get("strict")
                    .map(|v| v.as_bool(line, "strict"))
                    .transpose()?
                    .unwrap_or(false);
                let netlist = parse_kicad_netlist(src)?;

                // 1. Populate missing component metadata from netlist (non-destructive)
                {
                    let comps = Arc::make_mut(&mut self.state.components);
                    for nc in &netlist.components {
                        if let Some(comp) = comps.get_mut(&nc.refdes) {
                            if comp.value.is_empty() && !nc.value.is_empty() {
                                comp.value = nc.value.clone();
                            }
                            if comp.lcsc.is_none() && nc.lcsc.is_some() {
                                comp.lcsc = nc.lcsc.clone();
                            }
                            if comp.mpn.is_none() && nc.mpn.is_some() {
                                comp.mpn = nc.mpn.clone();
                            }
                            if nc.dnp {
                                comp.dnp = true;
                            }
                        }
                    }
                }

                // 2. Wire nets onto existing components by refdes + pin
                let mut warnings: Vec<String> = Vec::new();
                let mut wired_nets = 0usize;
                let mut nc_marks: Vec<(String, String)> = Vec::new();
                let mut resolved_nets: Vec<(String, Vec<PadRef>, bool)> = Vec::new();

                for nl_net in &netlist.nets {
                    let is_nc_net = nl_net.nodes.len() == 1
                        && (nl_net.name.starts_with("unconnected-")
                            || nl_net.nodes[0].pintype.as_deref() == Some("no_connect"));
                    if is_nc_net {
                        let node = &nl_net.nodes[0];
                        if let Some(comp) = self.state.components.get(&node.refdes) {
                            let mut idxs = comp.resolve_pad_indices(&node.pin);
                            if idxs.is_empty() {
                                if let Some(ref pf) = node.pinfunction {
                                    idxs = comp.resolve_pad_indices(pf);
                                }
                            }
                            for idx in idxs {
                                nc_marks.push((node.refdes.clone(), comp.pads[idx].id.clone()));
                            }
                        }
                        continue;
                    }

                    let mut pads: Vec<PadRef> = Vec::new();
                    let mut has_pwr_out = false;
                    for node in &nl_net.nodes {
                        if node.pintype.as_deref() == Some("power_out") {
                            has_pwr_out = true;
                        }
                        let Some(comp) = self.state.components.get(&node.refdes) else {
                            warnings.push(format!(
                                "import_netlist: net '{}' references missing component '{}'",
                                nl_net.name, node.refdes
                            ));
                            continue;
                        };
                        let mut idxs = comp.resolve_pad_indices(&node.pin);
                        if idxs.is_empty() {
                            if let Some(ref pf) = node.pinfunction {
                                idxs = comp.resolve_pad_indices(pf);
                            }
                        }
                        if idxs.is_empty() {
                            warnings.push(format!(
                                "import_netlist: net '{}' references missing pin '{}.{}'",
                                nl_net.name, node.refdes, node.pin
                            ));
                            continue;
                        }
                        for idx in idxs {
                            let pr = PadRef::new(node.refdes.clone(), comp.pads[idx].id.clone());
                            if !pads.contains(&pr) {
                                pads.push(pr);
                            }
                        }
                    }
                    if !pads.is_empty() {
                        resolved_nets.push((nl_net.name.clone(), pads, has_pwr_out));
                    }
                }

                if strict && !warnings.is_empty() {
                    return Err(CoreError::new(format!(
                        "line {}: {}",
                        line,
                        warnings.join("; ")
                    )));
                }

                if !nc_marks.is_empty() {
                    let comps = Arc::make_mut(&mut self.state.components);
                    for (refdes, pid) in nc_marks {
                        if let Some(comp) = comps.get_mut(&refdes) {
                            comp.nc_pads.insert(pid);
                        }
                    }
                }

                {
                    let nets = Arc::make_mut(&mut self.state.nets);
                    for (net_name, pads, has_pwr_out) in resolved_nets {
                        if !nets.contains_key(&net_name) && nets.len() >= MAX_NETS {
                            return Err(CoreError::new(format!(
                                "line {}: net limit ({}) exceeded during import_netlist()",
                                line, MAX_NETS
                            )));
                        }
                        let existing = nets.get(&net_name).cloned();
                        let net = Net {
                            name: net_name.clone(),
                            pads,
                            class: existing.as_ref().map(|n| n.class.clone()).unwrap_or_default(),
                            power_source: existing.map(|n| n.power_source).unwrap_or(false)
                                || has_pwr_out,
                        };
                        nets.insert(net_name, net);
                        wired_nets += 1;
                    }
                }

                self.state.pours_dirty = true;
                self.outcome.notes.push(format!(
                    "imported netlist: {} net(s), {} warning(s)",
                    wired_nets,
                    warnings.len()
                ));
                self.outcome.notes.extend(warnings);
                Ok(Val::Unit)
            }
            "header" => {
                reject_unknown_kwargs(
                    &kw,
                    &["rows", "cols", "pitch", "val", "value", "lcsc", "mpn", "dnp"],
                    "header",
                    line,
                )?;
                let rows = pos
                    .first()
                    .or_else(|| kw.get("rows"))
                    .ok_or_else(|| CoreError::new(format!("line {}: header(rows, cols) requires rows", line)))?
                    .as_pos_usize(line, "rows")?;
                let cols = pos
                    .get(1)
                    .or_else(|| kw.get("cols"))
                    .ok_or_else(|| CoreError::new(format!("line {}: header(rows, cols) requires cols", line)))?
                    .as_pos_usize(line, "cols")?;
                let pitch = mm_to_nm(
                    kw.get("pitch")
                        .map(|v| v.as_num(line, "pitch"))
                        .transpose()?
                        .unwrap_or(2.54),
                )?;
                let mut comp = header(rows, cols, pitch, &self.state.rules)?;
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc: false,
                })
            }
            "testpoint" => {
                reject_unknown_kwargs(&kw, &["dia", "val", "value"], "testpoint", line)?;
                let dia = mm_to_nm(
                    pos.first()
                        .or_else(|| kw.get("dia"))
                        .map(|v| v.as_num(line, "dia"))
                        .transpose()?
                        .unwrap_or(1.2),
                )?;
                let mut comp = testpoint(dia, &self.state.rules)?;
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc: false,
                })
            }
            "fiducial" => {
                reject_unknown_kwargs(&kw, &["at"], "fiducial", line)?;
                let mut constraint = None;
                if let Some(at_v) = kw.get("at") {
                    constraint = Some(PlacementConstraint::Fixed(at_v.as_pt_mm(line, "at")?));
                }
                Ok(Val::CompDraft {
                    comp: Box::new(fiducial(&self.state.rules)),
                    constraint,
                    custom_ref: None,
                    unused_nc: false,
                })
            }
            "hole" => {
                reject_unknown_kwargs(&kw, &["dia", "plated"], "hole", line)?;
                let dia = mm_to_nm(
                    pos.first()
                        .or_else(|| kw.get("dia"))
                        .ok_or_else(|| CoreError::new(format!("line {}: hole(dia) requires dia", line)))?
                        .as_num(line, "dia")?,
                )?;
                let plated = kw
                    .get("plated")
                    .map(|v| v.as_bool(line, "plated"))
                    .transpose()?
                    .unwrap_or(false);
                Ok(Val::CompDraft {
                    comp: Box::new(hole(dia, plated, &self.state.rules)?),
                    constraint: None,
                    custom_ref: None,
                    unused_nc: false,
                })
            }
            // 4 Datasheet-verified presets
            "usb_c" => {
                reject_unknown_kwargs(
                    &kw,
                    &["variant", "unused", "val", "value", "lcsc", "mpn", "dnp"],
                    "usb_c",
                    line,
                )?;
                let variant = pos
                    .first()
                    .or_else(|| kw.get("variant"))
                    .map(|v| v.as_str(line, "variant"))
                    .transpose()?
                    .unwrap_or("16p_m12");
                let mut comp = usb_c(variant, &self.state.rules)?;
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "jst_sh" => {
                reject_unknown_kwargs(
                    &kw,
                    &["pins", "unused", "val", "value", "lcsc", "mpn", "dnp"],
                    "jst_sh",
                    line,
                )?;
                let n = pos
                    .first()
                    .or_else(|| kw.get("pins"))
                    .map(|v| v.as_pos_usize(line, "pins"))
                    .transpose()?
                    .unwrap_or(4);
                let mut comp = jst_sh(n, &self.state.rules)?;
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "ch340c" => {
                reject_unknown_kwargs(
                    &kw,
                    &["unused", "val", "value", "lcsc", "mpn", "dnp"],
                    "ch340c",
                    line,
                )?;
                let mut comp = ch340c(&self.state.rules);
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            "ams1117" => {
                reject_unknown_kwargs(
                    &kw,
                    &["unused", "val", "value", "lcsc", "mpn", "dnp"],
                    "ams1117",
                    line,
                )?;
                let mut comp = ams1117(&self.state.rules);
                apply_common_comp_kwargs(&mut comp, &kw, line)?;
                let unused_nc = kw.get("unused").and_then(|v| v.as_str(line, "unused").ok()) == Some("nc");
                Ok(Val::CompDraft {
                    comp: Box::new(comp),
                    constraint: None,
                    custom_ref: None,
                    unused_nc,
                })
            }
            // Connectivity
            "net" | "net_add" | "net_remove" => {
                reject_unknown_kwargs(&kw, &[], name, line)?;
                let net_name = pos
                    .first()
                    .ok_or_else(|| CoreError::new(format!("line {}: {}(name, [...]) requires net name", line, name)))?
                    .as_str(line, "net name")?
                    .to_string();
                let list_val = pos.get(1).ok_or_else(|| {
                    CoreError::new(format!("line {}: {}(name, [...]) requires pad list", line, name))
                })?;
                let pads = flatten_pad_list(list_val, line)?;
                let nets = Arc::make_mut(&mut self.state.nets);
                if name == "net" {
                    if !nets.contains_key(&net_name) && nets.len() >= MAX_NETS {
                        return Err(CoreError::new(format!(
                            "line {}: net limit ({}) exceeded",
                            line, MAX_NETS
                        )));
                    }
                    let existing = nets.get(&net_name).cloned();
                    let net = Net {
                        name: net_name.clone(),
                        pads,
                        class: existing.as_ref().map(|n| n.class.clone()).unwrap_or_default(),
                        power_source: existing.map(|n| n.power_source).unwrap_or(false),
                    };
                    nets.insert(net_name.clone(), net);
                } else if name == "net_add" {
                    if !nets.contains_key(&net_name) && nets.len() >= MAX_NETS {
                        return Err(CoreError::new(format!(
                            "line {}: net limit ({}) exceeded",
                            line, MAX_NETS
                        )));
                    }
                    let entry = nets.entry(net_name.clone()).or_insert_with(|| Net {
                        name: net_name.clone(),
                        pads: Vec::new(),
                        class: NetClass::default(),
                        power_source: false,
                    });
                    for p in pads {
                        if !entry.pads.contains(&p) {
                            entry.pads.push(p);
                        }
                    }
                } else {
                    let Some(entry) = nets.get_mut(&net_name) else {
                        return Err(CoreError::new(format!(
                            "line {}: net_remove: unknown net '{}'",
                            line, net_name
                        )));
                    };
                    entry.pads.retain(|p| !pads.contains(p));
                }
                self.state.pours_dirty = true;
                Ok(Val::NetRef(net_name))
            }
            "diff_pair" => {
                reject_unknown_kwargs(&kw, &["max_skew"], "diff_pair", line)?;
                let np = pos
                    .first()
                    .ok_or_else(|| CoreError::new(format!("line {}: diff_pair(p, n) requires 2 net names", line)))?
                    .as_str(line, "net_p")?
                    .to_string();
                let nn = pos
                    .get(1)
                    .ok_or_else(|| CoreError::new(format!("line {}: diff_pair(p, n) requires 2 net names", line)))?
                    .as_str(line, "net_n")?
                    .to_string();
                let max_skew = mm_to_nm(
                    kw.get("max_skew")
                        .map(|v| v.as_num(line, "max_skew"))
                        .transpose()?
                        .unwrap_or(2.0),
                )?;
                if max_skew < 0 {
                    return Err(CoreError::new(format!(
                        "line {}: diff_pair max_skew must be >= 0",
                        line
                    )));
                }
                let dp = Arc::make_mut(&mut self.state.diff_pairs);
                dp.retain(|d| !(d.net_p == np && d.net_n == nn));
                dp.push(DiffPair {
                    net_p: np,
                    net_n: nn,
                    max_skew_nm: max_skew,
                });
                Ok(Val::Unit)
            }
            // Pours & routing
            "panelize" => {
                reject_unknown_kwargs(
                    &kw,
                    &["cols", "rows", "rail", "gap", "style"],
                    "panelize",
                    line,
                )?;
                let cols = pos
                    .first()
                    .or_else(|| kw.get("cols"))
                    .map(|v| v.as_pos_usize(line, "cols"))
                    .transpose()?
                    .unwrap_or(2);
                let rows = pos
                    .get(1)
                    .or_else(|| kw.get("rows"))
                    .map(|v| v.as_pos_usize(line, "rows"))
                    .transpose()?
                    .unwrap_or(2);
                if cols.saturating_mul(rows) > 64 {
                    return Err(CoreError::new(format!(
                        "line {}: panelize cols*rows ({}) exceeds limit (64)",
                        line,
                        cols.saturating_mul(rows)
                    )));
                }
                let style_str = kw
                    .get("style")
                    .map(|v| v.as_str(line, "style"))
                    .transpose()?
                    .unwrap_or("vscore");
                let style = match style_str.to_ascii_lowercase().as_str() {
                    "vscore" | "v-score" | "v_score" => PanelStyle::VScore,
                    "mousebite" | "mouse-bite" | "mouse_bite" | "mousebites" => {
                        PanelStyle::MouseBite
                    }
                    other => {
                        return Err(CoreError::new(format!(
                            "line {}: unknown panelize style '{}' (expected \"vscore\" or \"mousebite\")",
                            line, other
                        )))
                    }
                };
                let rail_mm = kw
                    .get("rail")
                    .map(|v| v.as_num(line, "rail"))
                    .transpose()?
                    .unwrap_or(5.0);
                if rail_mm < 0.0 {
                    return Err(CoreError::new(format!(
                        "line {}: panelize rail must be >= 0",
                        line
                    )));
                }
                let default_gap = match style {
                    PanelStyle::VScore => 0.0,
                    PanelStyle::MouseBite => 2.0,
                };
                let gap_mm = kw
                    .get("gap")
                    .map(|v| v.as_num(line, "gap"))
                    .transpose()?
                    .unwrap_or(default_gap);
                if gap_mm < 0.0 {
                    return Err(CoreError::new(format!(
                        "line {}: panelize gap must be >= 0",
                        line
                    )));
                }
                let rail_nm = mm_to_nm(rail_mm)?;
                let gap_nm = mm_to_nm(gap_mm)?;
                if style == PanelStyle::MouseBite && gap_nm < NM_PER_MM {
                    return Err(CoreError::new(format!(
                        "line {}: panelize style=\"mousebite\" requires gap >= 1.0 mm",
                        line
                    )));
                }
                self.state.panel = Some(PanelConfig {
                    cols,
                    rows,
                    rail_nm,
                    gap_nm,
                    style,
                });
                Ok(Val::Unit)
            }
            "pour" => {
                reject_unknown_kwargs(
                    &kw,
                    &["layer", "clearance", "clr", "thermal", "spoke_w", "rect"],
                    "pour",
                    line,
                )?;
                let net_name = pos
                    .first()
                    .ok_or_else(|| CoreError::new(format!("line {}: pour(net, ...) requires net name", line)))?
                    .as_str(line, "net")?
                    .to_string();
                if net_name.trim().is_empty() {
                    return Err(CoreError::new(format!(
                        "line {}: pour net name cannot be empty",
                        line
                    )));
                }
                let layer_str = kw
                    .get("layer")
                    .map(|v| v.as_str(line, "layer"))
                    .transpose()?
                    .unwrap_or("bottom");
                let layer = parse_board_layer(layer_str, self.state.layer_count(), line)?;
                let clearance = mm_to_nm(
                    kw.get("clearance")
                        .or_else(|| kw.get("clr"))
                        .map(|v| v.as_num(line, "clearance"))
                        .transpose()?
                        .unwrap_or(0.25),
                )?;
                if clearance <= 0 {
                    return Err(CoreError::new(format!(
                        "line {}: pour clearance must be > 0",
                        line
                    )));
                }
                let thermal = kw
                    .get("thermal")
                    .map(|v| v.as_bool(line, "thermal"))
                    .transpose()?
                    .unwrap_or(true);
                let spoke_w = mm_to_nm(
                    kw.get("spoke_w")
                        .map(|v| v.as_num(line, "spoke_w"))
                        .transpose()?
                        .unwrap_or(0.25),
                )?;
                if spoke_w <= 0 {
                    return Err(CoreError::new(format!(
                        "line {}: pour spoke_w must be > 0",
                        line
                    )));
                }
                let bounds = if let Some(rv) = kw.get("rect") {
                    match rv {
                        Val::Tuple(v) if v.len() == 4 => {
                            let x1 = mm_to_nm(v[0].as_num(line, "rect.x1")?)?;
                            let y1 = mm_to_nm(v[1].as_num(line, "rect.y1")?)?;
                            let x2 = mm_to_nm(v[2].as_num(line, "rect.x2")?)?;
                            let y2 = mm_to_nm(v[3].as_num(line, "rect.y2")?)?;
                            if x1 >= x2 || y1 >= y2 {
                                return Err(CoreError::new(format!(
                                    "line {}: pour rect=(x1, y1, x2, y2) requires x1 < x2 and y1 < y2",
                                    line
                                )));
                            }
                            Some(RectNm::new(x1, y1, x2, y2))
                        }
                        _ => {
                            return Err(CoreError::new(format!(
                                "line {}: pour rect must be a 4-tuple (x1, y1, x2, y2) in mm",
                                line
                            )))
                        }
                    }
                } else {
                    None
                };

                let min_clr_rule = self.state.rules.min_clearance_nm;
                let new_net_clr = self.state.net_clearance(&net_name);
                let existing_intents = self.state.plane_intents.as_ref().clone();
                for existing in existing_intents
                    .iter()
                    .filter(|p| p.layer == layer && p.net != net_name)
                {
                    match (bounds, existing.bounds) {
                        (Some(b_new), Some(b_ex)) => {
                            let req_sep = clearance
                                .max(existing.clearance_nm)
                                .max(min_clr_rule)
                                .max(new_net_clr)
                                .max(self.state.net_clearance(&existing.net));
                            let dx = (b_new.min_x - b_ex.max_x)
                                .max(b_ex.min_x - b_new.max_x)
                                .max(0) as i128;
                            let dy = (b_new.min_y - b_ex.max_y)
                                .max(b_ex.min_y - b_new.max_y)
                                .max(0) as i128;
                            let req2 = (req_sep as i128) * (req_sep as i128);
                            if dx * dx + dy * dy < req2 {
                                return Err(CoreError::new(format!(
                                    "line {}: bounded pour '{}' on layer '{}' overlaps or violates {}mm clearance with existing '{}' pour; separate rect bounds by >= {}mm or call unpour(\"{}\", layer=\"{}\")",
                                    line,
                                    net_name,
                                    layer.as_str(),
                                    fmt_nm_mm(req_sep, 3),
                                    existing.net,
                                    fmt_nm_mm(req_sep, 3),
                                    existing.net,
                                    layer.as_str()
                                )));
                            }
                        }
                        _ => {
                            return Err(CoreError::new(format!(
                                "line {}: layer '{}' already has a full-board pour for net '{}'; call unpour(\"{}\", layer=\"{}\") first or pour \"{}\" on layer=\"{}\" (or use disjoint rect=(x1,y1,x2,y2) split pours)",
                                line,
                                layer.as_str(),
                                existing.net,
                                existing.net,
                                layer.as_str(),
                                net_name,
                                layer.opposite().as_str()
                            )));
                        }
                    }
                }

                let intents = Arc::make_mut(&mut self.state.plane_intents);
                if bounds.is_none() {
                    intents.retain(|p| !(p.layer == layer && p.net == net_name));
                } else {
                    intents.retain(|p| {
                        !(p.layer == layer
                            && p.net == net_name
                            && (p.bounds.is_none() || p.bounds == bounds))
                    });
                }
                intents.push(PlaneIntent {
                    net: net_name,
                    layer,
                    clearance_nm: clearance,
                    thermal,
                    spoke_width_nm: spoke_w.max(self.state.rules.min_pour_width_nm),
                    bounds,
                });
                self.state.pours_dirty = true;
                Ok(Val::Unit)
            }
            "unpour" => {
                reject_unknown_kwargs(&kw, &["layer"], "unpour", line)?;
                let net_name = pos
                    .first()
                    .ok_or_else(|| CoreError::new(format!("line {}: unpour(net, layer=...) requires net", line)))?
                    .as_str(line, "net")?;
                let layer_str = pos
                    .get(1)
                    .or_else(|| kw.get("layer"))
                    .map(|v| v.as_str(line, "layer"))
                    .transpose()?
                    .unwrap_or("bottom");
                let layer = parse_board_layer(layer_str, self.state.layer_count(), line)?;
                Arc::make_mut(&mut self.state.plane_intents)
                    .retain(|p| !(p.layer == layer && p.net == net_name));
                Arc::make_mut(&mut self.state.pours)
                    .retain(|p| !(p.layer == layer && p.net == net_name));
                self.state.pours_dirty = true;
                Ok(Val::Unit)
            }
            "via" => {
                reject_unknown_kwargs(
                    &kw,
                    &["drill", "dia", "od", "tented", "tented_top", "tented_bottom", "to"],
                    "via",
                    line,
                )?;
                let x = mm_to_nm(
                    pos.first()
                        .ok_or_else(|| CoreError::new(format!("line {}: via(x, y) requires x, y", line)))?
                        .as_num(line, "x")?,
                )?;
                let y = mm_to_nm(
                    pos.get(1)
                        .ok_or_else(|| CoreError::new(format!("line {}: via(x, y) requires x, y", line)))?
                        .as_num(line, "y")?,
                )?;
                let drill_nm = kw
                    .get("drill")
                    .map(|v| mm_to_nm(v.as_num(line, "drill")?))
                    .transpose()?;
                let od_nm = kw
                    .get("dia")
                    .or_else(|| kw.get("od"))
                    .map(|v| mm_to_nm(v.as_num(line, "dia")?))
                    .transpose()?;
                let tented = kw
                    .get("tented")
                    .map(|v| v.as_bool(line, "tented"))
                    .transpose()?;
                let tented_top = kw
                    .get("tented_top")
                    .map(|v| v.as_bool(line, "tented_top"))
                    .transpose()?
                    .or(tented);
                let tented_bottom = kw
                    .get("tented_bottom")
                    .map(|v| v.as_bool(line, "tented_bottom"))
                    .transpose()?
                    .or(tented);
                let to_layer = kw
                    .get("to")
                    .map(|v| parse_board_layer(v.as_str(line, "to")?, self.state.layer_count(), line))
                    .transpose()?;
                Ok(Val::ViaWaypoint {
                    pos: Pt::new(x, y),
                    drill_nm,
                    od_nm,
                    tented_top,
                    tented_bottom,
                    to_layer,
                })
            }
            "route" => {
                reject_unknown_kwargs(
                    &kw,
                    &["layer", "width", "w", "tag", "lock", "pts"],
                    "route",
                    line,
                )?;
                if self.state.outline.is_none() {
                    return Err(CoreError::new(format!("line {}: board() required before route()", line)));
                }
                if !self.state.placement_dirty.is_empty() {
                    resolve_placement(self.state, false)?;
                }
                let net_name = pos
                    .first()
                    .ok_or_else(|| CoreError::new(format!("line {}: route(net, pts=[...]) requires net", line)))?
                    .as_str(line, "net")?
                    .to_string();
                let mut cur_layer = parse_board_layer(
                    kw.get("layer")
                        .map(|v| v.as_str(line, "layer"))
                        .transpose()?
                        .unwrap_or("top"),
                    self.state.layer_count(),
                    line,
                )?;
                let width = kw
                    .get("width")
                    .or_else(|| kw.get("w"))
                    .map(|v| mm_to_nm(v.as_num(line, "width")?))
                    .transpose()?
                    .unwrap_or_else(|| self.state.net_trace_width(&net_name));
                if width <= 0 {
                    return Err(CoreError::new(format!("line {}: route width must be > 0", line)));
                }
                let tag = kw
                    .get("tag")
                    .map(|v| v.as_str(line, "tag").map(String::from))
                    .transpose()?;
                let lock = kw
                    .get("lock")
                    .map(|v| v.as_bool(line, "lock"))
                    .transpose()?
                    .unwrap_or(true);
                let pts_val = kw.get("pts").or_else(|| pos.get(1)).ok_or_else(|| {
                    CoreError::new(format!("line {}: route() requires pts=[...]", line))
                })?;
                let list = match pts_val {
                    Val::List(xs) => xs,
                    _ => return Err(CoreError::new(format!("line {}: pts must be a list", line))),
                };
                // Idempotent upsert if tag is given
                if let Some(ref t) = tag {
                    Arc::make_mut(&mut self.state.tracks).retain(|seg| {
                        !(seg.net == net_name && seg.origin == CopperOrigin::Manual(Some(t.clone())))
                    });
                    Arc::make_mut(&mut self.state.vias).retain(|v| {
                        !(v.net == net_name && v.origin == CopperOrigin::Manual(Some(t.clone())))
                    });
                }
                let origin = CopperOrigin::Manual(tag);
                let (def_drill, def_od) = self.state.net_via_spec(&net_name);
                let mut prev: Option<Pt> = None;
                let mut new_tracks = Vec::new();
                let mut new_vias = Vec::new();
                for item in list {
                    match item {
                        Val::Tuple(_) => {
                            let pt = item.as_pt_mm(line, "route waypoint")?;
                            if let Some(a) = prev {
                                if a != pt {
                                    new_tracks.push(TrackSegment {
                                        layer: cur_layer,
                                        a,
                                        b: pt,
                                        width_nm: width,
                                        net: net_name.clone(),
                                        origin: origin.clone(),
                                        locked: lock,
                                    });
                                }
                            }
                            prev = Some(pt);
                        }
                        Val::PadRefs(prs) => {
                            let pr = prs.first().ok_or_else(|| {
                                CoreError::new(format!("line {}: empty pad ref in route()", line))
                            })?;
                            let (_, _, pt) = self.state.resolve_pad(pr).ok_or_else(|| {
                                CoreError::new(format!(
                                    "line {}: unresolved pad {}.{}",
                                    line, pr.refdes, pr.pad_id
                                ))
                            })?;
                            if let Some(a) = prev {
                                if a != pt {
                                    new_tracks.push(TrackSegment {
                                        layer: cur_layer,
                                        a,
                                        b: pt,
                                        width_nm: width,
                                        net: net_name.clone(),
                                        origin: origin.clone(),
                                        locked: lock,
                                    });
                                }
                            }
                            prev = Some(pt);
                        }
                        Val::ViaWaypoint {
                            pos: vpt,
                            drill_nm,
                            od_nm,
                            tented_top,
                            tented_bottom,
                            to_layer,
                        } => {
                            if let Some(a) = prev {
                                if a != *vpt {
                                    new_tracks.push(TrackSegment {
                                        layer: cur_layer,
                                        a,
                                        b: *vpt,
                                        width_nm: width,
                                        net: net_name.clone(),
                                        origin: origin.clone(),
                                        locked: lock,
                                    });
                                }
                            }
                            let drill = drill_nm.unwrap_or(def_drill);
                            let od = od_nm.unwrap_or(def_od);
                            if drill <= 0 || drill >= od {
                                return Err(CoreError::new(format!(
                                    "line {}: via drill must be > 0 and < dia",
                                    line
                                )));
                            }
                            new_vias.push(Via {
                                pos: *vpt,
                                drill_nm: drill,
                                outer_dia_nm: od,
                                net: net_name.clone(),
                                origin: origin.clone(),
                                tented_top: tented_top.unwrap_or(true),
                                tented_bottom: tented_bottom.unwrap_or(true),
                                locked: lock,
                            });
                            cur_layer = to_layer.unwrap_or_else(|| cur_layer.opposite());
                            prev = Some(*vpt);
                        }
                        _ => {
                            return Err(CoreError::new(format!(
                                "line {}: route pts must be (x,y), pad ref, or via(x,y)",
                                line
                            )))
                        }
                    }
                }
                Arc::make_mut(&mut self.state.tracks).extend(new_tracks);
                Arc::make_mut(&mut self.state.vias).extend(new_vias);
                self.state.pours_dirty = true;
                Ok(Val::Unit)
            }
            "unroute" => {
                reject_unknown_kwargs(&kw, &["net", "include_locked"], "unroute", line)?;
                let target_net = pos
                    .first()
                    .or_else(|| kw.get("net"))
                    .map(|v| v.as_str(line, "net").map(String::from))
                    .transpose()?;
                let include_locked = kw
                    .get("include_locked")
                    .map(|v| v.as_bool(line, "include_locked"))
                    .transpose()?
                    .unwrap_or(false);
                Arc::make_mut(&mut self.state.tracks).retain(|t| {
                    let net_match = target_net.as_deref().is_none_or(|n| t.net == n);
                    !(net_match && (include_locked || !t.locked))
                });
                Arc::make_mut(&mut self.state.vias).retain(|v| {
                    let net_match = target_net.as_deref().is_none_or(|n| v.net == n);
                    !(net_match && (include_locked || !v.locked))
                });
                Arc::make_mut(&mut self.state.teardrops).retain(|td| {
                    let net_match = target_net.as_deref().is_none_or(|n| td.net == n);
                    !net_match
                });
                self.state.pours_dirty = true;
                Ok(Val::Unit)
            }
            "remove" => {
                reject_unknown_kwargs(&kw, &[], "remove", line)?;
                let refdes = match pos.first() {
                    Some(Val::CompRef(r)) | Some(Val::Str(r)) => r.clone(),
                    _ => {
                        return Err(CoreError::new(format!(
                            "line {}: remove(refdes) requires a component or name",
                            line
                        )))
                    }
                };
                if self.state.outline.is_some() && !self.state.placement_dirty.is_empty() {
                    resolve_placement(self.state, false)?;
                }
                let Some(removed_comp) = Arc::make_mut(&mut self.state.components).remove(&refdes) else {
                    return Err(CoreError::new(format!(
                        "line {}: component '{}' does not exist",
                        line, refdes
                    )));
                };
                let removed_pad_pts: Vec<Pt> = removed_comp
                    .pads
                    .iter()
                    .map(|p| removed_comp.pad_world_pos(p))
                    .collect();

                Arc::make_mut(&mut self.state.placement_dag).remove(&refdes);
                Arc::make_mut(&mut self.state.placement_dirty).remove(&refdes);
                // Freeze any DAG children referencing `refdes` at their current resolved position
                let frozen_children: Vec<(String, Pt)> = self
                    .state
                    .placement_dag
                    .iter()
                    .filter(|(_, c)| c.dependencies().contains(&refdes.as_str()))
                    .filter_map(|(child, _)| {
                        self.state.components.get(child).map(|comp| (child.clone(), comp.pos))
                    })
                    .collect();
                for (child, pos_pt) in frozen_children {
                    Arc::make_mut(&mut self.state.placement_dag)
                        .insert(child, PlacementConstraint::Fixed(pos_pt));
                }
                // Prune pads from nets and collect affected/ghost nets
                let mut affected_nets = std::collections::BTreeSet::new();
                let mut ghost_nets = std::collections::BTreeSet::new();
                let mut singleton_nets = std::collections::BTreeSet::new();
                {
                    let nets = Arc::make_mut(&mut self.state.nets);
                    for (nname, net) in nets.iter_mut() {
                        let before = net.pads.len();
                        net.pads.retain(|p| p.refdes != refdes);
                        if net.pads.len() < before {
                            affected_nets.insert(nname.clone());
                            if net.pads.is_empty() {
                                ghost_nets.insert(nname.clone());
                            } else if net.pads.len() < 2 {
                                singleton_nets.insert(nname.clone());
                            }
                        }
                    }
                    for gn in &ghost_nets {
                        nets.remove(gn);
                    }
                }
                // Prune plane intents and diff pairs referencing ghost nets
                if !ghost_nets.is_empty() {
                    Arc::make_mut(&mut self.state.plane_intents)
                        .retain(|p| !ghost_nets.contains(&p.net));
                    Arc::make_mut(&mut self.state.diff_pairs)
                        .retain(|d| !ghost_nets.contains(&d.net_p) && !ghost_nets.contains(&d.net_n));
                }
                // Prune orphaned tracks and vias
                let touches_removed_pad = |pt: Pt| -> bool {
                    removed_pad_pts
                        .iter()
                        .any(|pp| (pt.x - pp.x).abs() <= 5_000 && (pt.y - pp.y).abs() <= 5_000)
                };
                Arc::make_mut(&mut self.state.tracks).retain(|t| {
                    if matches!(&t.origin, CopperOrigin::Thermal(r) if r == &refdes) {
                        return false;
                    }
                    if ghost_nets.contains(&t.net) {
                        return false;
                    }
                    if singleton_nets.contains(&t.net) && matches!(t.origin, CopperOrigin::Auto) {
                        return false;
                    }
                    if affected_nets.contains(&t.net)
                        && (touches_removed_pad(t.a) || touches_removed_pad(t.b))
                    {
                        return false;
                    }
                    true
                });
                Arc::make_mut(&mut self.state.vias).retain(|v| {
                    if matches!(&v.origin, CopperOrigin::Thermal(r) if r == &refdes) {
                        return false;
                    }
                    if ghost_nets.contains(&v.net) {
                        return false;
                    }
                    if singleton_nets.contains(&v.net) && matches!(v.origin, CopperOrigin::Auto) {
                        return false;
                    }
                    if affected_nets.contains(&v.net) && touches_removed_pad(v.pos) {
                        return false;
                    }
                    true
                });
                Arc::make_mut(&mut self.state.teardrops).retain(|td| {
                    !ghost_nets.contains(&td.net) && !affected_nets.contains(&td.net)
                });
                // Prune stale CompRef/PadRefs entries in scalars and locals
                {
                    let scalars = Arc::make_mut(&mut self.state.scalars);
                    let mut remove_keys = Vec::new();
                    for (k, sv) in scalars.iter_mut() {
                        if k == &refdes || prune_scalar_comp(sv, &refdes) {
                            remove_keys.push(k.clone());
                        }
                    }
                    for k in remove_keys {
                        scalars.remove(&k);
                    }
                }
                for frame in &mut self.locals {
                    frame.retain(|k, v| {
                        k != &refdes && !matches!(v, Val::CompRef(r) if r == &refdes)
                    });
                }
                // Remove auto-refdes silkscreen label
                Arc::make_mut(&mut self.state.labels)
                    .retain(|l| l.auto_refdes.as_deref() != Some(refdes.as_str()));
                self.state.pours_dirty = true;
                Ok(Val::Unit)
            }
            "keepout" => {
                reject_unknown_kwargs(
                    &kw,
                    &[
                        "w",
                        "width",
                        "h",
                        "height",
                        "dia",
                        "radius",
                        "at",
                        "layers",
                        "copper",
                        "vias",
                        "components",
                    ],
                    "keepout",
                    line,
                )?;
                let at = kw
                    .get("at")
                    .ok_or_else(|| CoreError::new(format!("line {}: keepout requires at=(x, y)", line)))?
                    .as_pt_mm(line, "at")?;
                let shape = if let Some(dv) = kw.get("dia") {
                    let dia = mm_to_nm(dv.as_num(line, "dia")?)?;
                    if dia <= 0 {
                        return Err(CoreError::new(format!("line {}: keepout dia must be > 0", line)));
                    }
                    KeepoutShape::Circle {
                        center: at,
                        radius_nm: dia / 2,
                    }
                } else if let Some(rv) = kw.get("radius") {
                    let rad = mm_to_nm(rv.as_num(line, "radius")?)?;
                    if rad <= 0 {
                        return Err(CoreError::new(format!("line {}: keepout radius must be > 0", line)));
                    }
                    KeepoutShape::Circle {
                        center: at,
                        radius_nm: rad,
                    }
                } else {
                    let w = mm_to_nm(
                        pos.first()
                            .or_else(|| kw.get("w"))
                            .or_else(|| kw.get("width"))
                            .ok_or_else(|| {
                                CoreError::new(format!("line {}: keepout(w, h, at=(x,y))", line))
                            })?
                            .as_num(line, "w")?,
                    )?;
                    let h = mm_to_nm(
                        pos.get(1)
                            .or_else(|| kw.get("h"))
                            .or_else(|| kw.get("height"))
                            .ok_or_else(|| {
                                CoreError::new(format!("line {}: keepout(w, h, at=(x,y))", line))
                            })?
                            .as_num(line, "h")?,
                    )?;
                    if w <= 0 || h <= 0 {
                        return Err(CoreError::new(format!(
                            "line {}: keepout width and height must be > 0",
                            line
                        )));
                    }
                    KeepoutShape::Rect(RectNm::from_center_size(at, w, h))
                };
                let layers = match kw.get("layers").map(|v| v.as_str(line, "layers")).transpose()? {
                    Some("top") | Some("F.Cu") => KeepoutLayers::Top,
                    Some("bottom") | Some("B.Cu") => KeepoutLayers::Bottom,
                    Some("in1") | Some("In1.Cu") => {
                        if self.state.layer_count() < 4 {
                            return Err(CoreError::new(format!(
                                "line {}: keepout layer 'in1' requires a 4-layer board",
                                line
                            )));
                        }
                        KeepoutLayers::In1
                    }
                    Some("in2") | Some("In2.Cu") => {
                        if self.state.layer_count() < 4 {
                            return Err(CoreError::new(format!(
                                "line {}: keepout layer 'in2' requires a 4-layer board",
                                line
                            )));
                        }
                        KeepoutLayers::In2
                    }
                    Some("both") | Some("all") | None => KeepoutLayers::Both,
                    Some(other) => {
                        return Err(CoreError::new(format!(
                            "line {}: unknown keepout layers '{}' (expected top|in1|in2|bottom|both|all)",
                            line, other
                        )))
                    }
                };
                let block_copper = kw
                    .get("copper")
                    .map(|v| v.as_bool(line, "copper"))
                    .transpose()?
                    .unwrap_or(true);
                let block_vias = kw
                    .get("vias")
                    .map(|v| v.as_bool(line, "vias"))
                    .transpose()?
                    .unwrap_or(true);
                let block_components = kw
                    .get("components")
                    .map(|v| v.as_bool(line, "components"))
                    .transpose()?
                    .unwrap_or(true);
                Arc::make_mut(&mut self.state.keepouts).push(Keepout {
                    label: "keepout".into(),
                    shape,
                    layers,
                    block_copper,
                    block_vias,
                    block_components,
                });
                self.state.pours_dirty = true;
                Ok(Val::Unit)
            }
            "legalize" => {
                reject_unknown_kwargs(&kw, &[], "legalize", line)?;
                let moved = legalize(self.state)?;
                refresh_auto_refdes(self.state);
                self.outcome.moved = moved;
                Ok(Val::Unit)
            }
            "autoroute" => {
                reject_unknown_kwargs(&kw, &["ripup", "via_cost", "grid", "nets"], "autoroute", line)?;
                if self.state.outline.is_none() {
                    return Err(CoreError::new(format!("line {}: board() required before autoroute()", line)));
                }
                if !self.state.placement_dirty.is_empty() {
                    resolve_placement(self.state, false)?;
                }
                let ripup = kw
                    .get("ripup")
                    .map(|v| v.as_int(line, "ripup"))
                    .transpose()?
                    .unwrap_or(25);
                if !(MIN_RIPUP as i64..=MAX_RIPUP as i64).contains(&ripup) {
                    return Err(CoreError::new(format!(
                        "line {}: ripup must be in {}..={}",
                        line, MIN_RIPUP, MAX_RIPUP
                    )));
                }
                let via_cost = kw
                    .get("via_cost")
                    .map(|v| v.as_num(line, "via_cost"))
                    .transpose()?
                    .unwrap_or(8.0);
                if !(MIN_VIA_COST..=MAX_VIA_COST).contains(&via_cost) {
                    return Err(CoreError::new(format!(
                        "line {}: via_cost must be in {}..={}",
                        line, MIN_VIA_COST, MAX_VIA_COST
                    )));
                }
                let grid_nm = mm_to_nm(
                    kw.get("grid")
                        .map(|v| v.as_num(line, "grid"))
                        .transpose()?
                        .unwrap_or(0.125),
                )?;
                if !(50_000..=500_000).contains(&grid_nm) {
                    return Err(CoreError::new(format!(
                        "line {}: routing grid must be 0.05..=0.50 mm",
                        line
                    )));
                }
                let nets = if let Some(Val::List(xs)) = kw.get("nets") {
                    let mut v = Vec::with_capacity(xs.len());
                    for x in xs {
                        v.push(x.as_str(line, "nets item")?.to_string());
                    }
                    Some(v)
                } else {
                    None
                };
                let summary = self.hooks.autoroute(
                    self.state,
                    RouteConfig {
                        ripup: ripup as usize,
                        via_cost,
                        grid_nm,
                        nets,
                    },
                )?;
                refresh_auto_refdes(self.state);
                self.outcome.route_summary = Some(summary);
                Ok(Val::Unit)
            }
            "stitch_vias" => {
                reject_unknown_kwargs(&kw, &["pitch"], "stitch_vias", line)?;
                let net = pos
                    .first()
                    .ok_or_else(|| CoreError::new(format!("line {}: stitch_vias(net, pitch=...) requires net", line)))?
                    .as_str(line, "net")?
                    .to_string();
                let pitch_nm = mm_to_nm(
                    kw.get("pitch")
                        .or_else(|| pos.get(1))
                        .map(|v| v.as_num(line, "pitch"))
                        .transpose()?
                        .unwrap_or(5.0),
                )?;
                if pitch_nm < 1_000_000 {
                    return Err(CoreError::new(format!(
                        "line {}: stitch_vias pitch must be >= 1.0 mm",
                        line
                    )));
                }
                if self.state.pours_dirty {
                    self.hooks.materialize_pours(self.state)?;
                }
                let count = self
                    .hooks
                    .stitch_vias(self.state, StitchConfig { net, pitch_nm })?;
                self.outcome
                    .notes
                    .push(format!("stitched {} vias", count));
                Ok(Val::Unit)
            }
            "label" => {
                reject_unknown_kwargs(&kw, &["at", "layer", "size", "rot"], "label", line)?;
                let text = pos
                    .first()
                    .ok_or_else(|| CoreError::new(format!("line {}: label(text, at=(x,y)) requires text", line)))?
                    .as_str(line, "text")?
                    .to_string();
                if text.chars().count() > MAX_LABEL_CHARS {
                    return Err(CoreError::new(format!(
                        "line {}: label exceeds {} chars",
                        line, MAX_LABEL_CHARS
                    )));
                }
                if self.state.labels.len() >= MAX_LABELS {
                    return Err(CoreError::new(format!(
                        "line {}: label limit ({}) exceeded",
                        line, MAX_LABELS
                    )));
                }
                let at = kw
                    .get("at")
                    .ok_or_else(|| CoreError::new(format!("line {}: label requires at=(x, y)", line)))?
                    .as_pt_mm(line, "at")?;
                let layer = parse_outer_layer(
                    kw.get("layer")
                        .map(|v| v.as_str(line, "layer"))
                        .transpose()?
                        .unwrap_or("top"),
                    line,
                    "label",
                )?;
                let size_nm = mm_to_nm(
                    kw.get("size")
                        .map(|v| v.as_num(line, "size"))
                        .transpose()?
                        .unwrap_or(1.0),
                )?;
                let rot_mdeg = deg_to_mdeg(
                    kw.get("rot")
                        .map(|v| v.as_num(line, "rot"))
                        .transpose()?
                        .unwrap_or(0.0),
                )?;
                let stroke_nm = self.state.rules.min_silk_width_nm;
                Arc::make_mut(&mut self.state.labels).push(SilkLabel {
                    text,
                    pos: at,
                    layer,
                    size_nm: size_nm.max(self.state.rules.min_silk_height_nm),
                    stroke_nm,
                    rot_mdeg,
                    auto_refdes: None,
                });
                Ok(Val::Unit)
            }
            "drc" | "erc" => {
                reject_unknown_kwargs(&kw, &[], name, line)?;
                if self.state.pours_dirty {
                    self.hooks.materialize_pours(self.state)?;
                }
                let rep = self.hooks.verify(self.state)?;
                self.outcome.notes.push(format!(
                    "ERC={} DRC={} UNROUTED={}",
                    rep.erc_count(),
                    rep.drc_count(),
                    rep.unrouted_count()
                ));
                Ok(Val::Unit)
            }
            other => Err(CoreError::new(format!(
                "line {}: unknown function '{}'",
                line, other
            ))),
        }
    }

    fn eval_pipe(
        &mut self,
        target: Val,
        op: &str,
        args: &[Arg],
        line: usize,
    ) -> Result<Val, CoreError> {
        let (pos, kw) = self.eval_args(args)?;
        match target {
            Val::BoardRef => {
                self.apply_board_pipe(op, &pos, &kw, line)?;
                Ok(Val::BoardRef)
            }
            Val::CompDraft {
                mut comp,
                mut constraint,
                mut custom_ref,
                unused_nc,
            } => {
                self.apply_comp_pipe(
                    &mut comp,
                    &mut constraint,
                    &mut custom_ref,
                    op,
                    &pos,
                    &kw,
                    line,
                )?;
                Ok(Val::CompDraft {
                    comp,
                    constraint,
                    custom_ref,
                    unused_nc,
                })
            }
            Val::CompRef(refdes) => {
                let mut comp = self
                    .state
                    .components
                    .get(&refdes)
                    .ok_or_else(|| CoreError::new(format!("line {}: unknown component '{}'", line, refdes)))?
                    .clone();
                let prev_pos = comp.pos;
                let prev_rot = comp.rot_mdeg;
                let prev_side = comp.side;
                let mut constraint = self.state.placement_dag.get(&refdes).cloned();
                let mut custom_ref = None;
                let prev_constraint = constraint.clone();
                self.apply_comp_pipe(
                    &mut comp,
                    &mut constraint,
                    &mut custom_ref,
                    op,
                    &pos,
                    &kw,
                    line,
                )?;
                // Allow Turn-2 auto-orient passive to re-evaluate when a passive's `near()` constraint changes
                if op == "near" && comp.pads.len() == 2 && !comp.locked {
                    comp.rot_mdeg = 0;
                }
                Arc::make_mut(&mut self.state.components).insert(refdes.clone(), comp.clone());
                let geometry_changed = constraint != prev_constraint
                    || comp.pos != prev_pos
                    || comp.rot_mdeg != prev_rot
                    || comp.side != prev_side
                    || matches!(
                        op,
                        "rot" | "flip" | "side" | "at" | "edge" | "near" | "beside" | "align"
                    );
                if constraint != prev_constraint {
                    if let Some(c) = constraint {
                        Arc::make_mut(&mut self.state.placement_dag).insert(refdes.clone(), c);
                        check_placement_cycles(&self.state.placement_dag)?;
                    }
                }
                if geometry_changed {
                    Arc::make_mut(&mut self.state.placement_dirty).insert(refdes.clone());
                }
                self.state.pours_dirty = true;
                if let Some(new_ref) = custom_ref {
                    if new_ref != refdes {
                        self.rename_component(&refdes, &new_ref, line)?;
                        return Ok(Val::CompRef(new_ref));
                    }
                }
                Ok(Val::CompRef(refdes))
            }
            Val::NetRef(net_name) => {
                self.apply_net_pipe(&net_name, op, &pos, &kw, line)?;
                Ok(Val::NetRef(net_name))
            }
            _ => Err(CoreError::new(format!(
                "line {}: cannot pipe '| {}(...)' onto this value",
                line, op
            ))),
        }
    }

    fn rename_component(
        &mut self,
        old_ref: &str,
        new_ref: &str,
        line: usize,
    ) -> Result<(), CoreError> {
        if new_ref.is_empty() {
            return Err(CoreError::new(format!(
                "line {}: ref() name cannot be empty",
                line
            )));
        }
        if self.state.components.contains_key(new_ref) {
            return Err(CoreError::new(format!(
                "line {}: cannot rename '{}' to '{}': target refdes already exists",
                line, old_ref, new_ref
            )));
        }
        let comps = Arc::make_mut(&mut self.state.components);
        let mut comp = comps.remove(old_ref).ok_or_else(|| {
            CoreError::new(format!("line {}: unknown component '{}'", line, old_ref))
        })?;
        comp.refdes = new_ref.to_string();
        comps.insert(new_ref.to_string(), comp);

        {
            let dag = Arc::make_mut(&mut self.state.placement_dag);
            if let Some(c) = dag.remove(old_ref) {
                dag.insert(new_ref.to_string(), c);
            }
            for c in dag.values_mut() {
                rename_constraint_refs(c, old_ref, new_ref);
            }
        }
        {
            let dirty = Arc::make_mut(&mut self.state.placement_dirty);
            if dirty.remove(old_ref) {
                dirty.insert(new_ref.to_string());
            }
        }
        for net in Arc::make_mut(&mut self.state.nets).values_mut() {
            for pr in &mut net.pads {
                if pr.refdes == old_ref {
                    pr.refdes = new_ref.to_string();
                }
            }
        }
        for label in Arc::make_mut(&mut self.state.labels).iter_mut() {
            if label.auto_refdes.as_deref() == Some(old_ref) {
                label.auto_refdes = Some(new_ref.to_string());
                label.text = new_ref.to_string();
            }
        }
        for tr in Arc::make_mut(&mut self.state.tracks).iter_mut() {
            if let CopperOrigin::Thermal(r) = &mut tr.origin {
                if r == old_ref {
                    *r = new_ref.to_string();
                }
            }
        }
        for via in Arc::make_mut(&mut self.state.vias).iter_mut() {
            if let CopperOrigin::Thermal(r) = &mut via.origin {
                if r == old_ref {
                    *r = new_ref.to_string();
                }
            }
        }
        for sv in Arc::make_mut(&mut self.state.scalars).values_mut() {
            rename_scalar_refs(sv, old_ref, new_ref);
        }
        for frame in &mut self.locals {
            for v in frame.values_mut() {
                rename_val_refs(v, old_ref, new_ref);
            }
        }
        self.state.pours_dirty = true;
        Ok(())
    }

    fn apply_board_pipe(
        &mut self,
        op: &str,
        pos: &[Val],
        kw: &BTreeMap<String, Val>,
        line: usize,
    ) -> Result<(), CoreError> {
        if self.state.outline.is_none() {
            return Err(CoreError::new(format!("line {}: no active board", line)));
        }
        if op == "teardrops" {
            let cfg = parse_teardrop_cfg(pos, kw, line)?;
            if cfg.is_none() {
                Arc::make_mut(&mut self.state.teardrops).clear();
            }
            self.state.teardrops_cfg = cfg;
            self.state.pours_dirty = true;
            return Ok(());
        }
        let outline_arc = self
            .state
            .outline
            .as_mut()
            .ok_or_else(|| CoreError::new(format!("line {}: no active board", line)))?;
        let outline = Arc::make_mut(outline_arc);
        match op {
            "corner_radius" => {
                reject_unknown_kwargs(kw, &["r", "radius"], "corner_radius", line)?;
                let r = mm_to_nm(
                    pos.first()
                        .or_else(|| kw.get("r"))
                        .or_else(|| kw.get("radius"))
                        .ok_or_else(|| CoreError::new(format!("line {}: corner_radius(r) requires radius", line)))?
                        .as_num(line, "radius")?,
                )?;
                if r < 0 || 2 * r > outline.width_nm.min(outline.height_nm) {
                    return Err(CoreError::new(format!(
                        "line {}: corner_radius must satisfy 0 <= 2*r <= min(w, h)",
                        line
                    )));
                }
                outline.corner_radius_nm = r;
                outline.outer = rect_with_corner_radius_poly(outline.width_nm, outline.height_nm, r);
                self.state.pours_dirty = true;
                Ok(())
            }
            "mount_holes" => {
                reject_unknown_kwargs(
                    kw,
                    &["dia", "head_dia", "inset", "plated", "corners"],
                    "mount_holes",
                    line,
                )?;
                let dia = mm_to_nm(
                    kw.get("dia")
                        .or_else(|| pos.first())
                        .map(|v| v.as_num(line, "dia"))
                        .transpose()?
                        .unwrap_or(3.2),
                )?;
                let head_dia = mm_to_nm(
                    kw.get("head_dia")
                        .map(|v| v.as_num(line, "head_dia"))
                        .transpose()?
                        .unwrap_or((dia as f64 / NM_PER_MM as f64) + 2.2),
                )?;
                let inset = mm_to_nm(
                    kw.get("inset")
                        .map(|v| v.as_num(line, "inset"))
                        .transpose()?
                        .unwrap_or(3.5),
                )?;
                if head_dia <= 0 || inset <= 0 {
                    return Err(CoreError::new(format!(
                        "line {}: mount_holes head_dia and inset must be > 0",
                        line
                    )));
                }
                let plated = kw
                    .get("plated")
                    .map(|v| v.as_bool(line, "plated"))
                    .transpose()?
                    .unwrap_or(false);
                let corners: Vec<String> = if let Some(Val::List(xs)) = kw.get("corners") {
                    let mut out = Vec::new();
                    for x in xs {
                        out.push(x.as_str(line, "corner")?.to_string());
                    }
                    out
                } else {
                    vec!["nw".into(), "ne".into(), "sw".into(), "se".into()]
                };
                let w = outline.width_nm;
                let h = outline.height_nm;
                let rules = self.state.rules.clone();
                for c in corners {
                    let pt = match c.as_str() {
                        "sw" => Pt::new(inset, inset),
                        "se" => Pt::new(w - inset, inset),
                        "nw" => Pt::new(inset, h - inset),
                        "ne" => Pt::new(w - inset, h - inset),
                        other => {
                            return Err(CoreError::new(format!(
                                "line {}: unknown corner '{}' (expected nw|ne|sw|se)",
                                line, other
                            )))
                        }
                    };
                    let mut hcomp = hole(dia, plated, &rules)?;
                    if self.state.components.len() >= MAX_COMPONENTS {
                        return Err(CoreError::new(format!(
                            "line {}: component limit ({}) exceeded",
                            line, MAX_COMPONENTS
                        )));
                    }
                    if self.state.total_pad_count() + hcomp.pads.len() > MAX_PADS {
                        return Err(CoreError::new(format!(
                            "line {}: pad limit ({}) exceeded",
                            line, MAX_PADS
                        )));
                    }
                    let mut idx = self.state.components.len() + 1;
                    let mut refdes = format!("H_{}_{}", c.to_uppercase(), idx);
                    while self.state.components.contains_key(&refdes) {
                        idx += 1;
                        refdes = format!("H_{}_{}", c.to_uppercase(), idx);
                    }
                    hcomp.refdes = refdes.clone();
                    hcomp.pos = pt;
                    hcomp.locked = true;
                    Arc::make_mut(&mut self.state.components).insert(refdes, hcomp);
                    // Auto-generate screw-head keepout (§5.2)
                    Arc::make_mut(&mut self.state.keepouts).push(Keepout {
                        label: format!("screw_{}", c),
                        shape: KeepoutShape::Circle {
                            center: pt,
                            radius_nm: head_dia / 2,
                        },
                        layers: KeepoutLayers::Both,
                        block_copper: !plated,
                        block_vias: true,
                        block_components: true,
                    });
                }
                self.state.pours_dirty = true;
                Ok(())
            }
            "cutout" => {
                reject_unknown_kwargs(kw, &["w", "width", "h", "height", "at"], "cutout", line)?;
                if outline.cutouts.len() >= MAX_CUTOUTS {
                    return Err(CoreError::new(format!(
                        "line {}: cutout limit ({}) exceeded",
                        line, MAX_CUTOUTS
                    )));
                }
                let cw = mm_to_nm(
                    pos.first()
                        .or_else(|| kw.get("w"))
                        .or_else(|| kw.get("width"))
                        .ok_or_else(|| CoreError::new(format!("line {}: cutout(w, h, at=(x,y))", line)))?
                        .as_num(line, "w")?,
                )?;
                let ch = mm_to_nm(
                    pos.get(1)
                        .or_else(|| kw.get("h"))
                        .or_else(|| kw.get("height"))
                        .ok_or_else(|| CoreError::new(format!("line {}: cutout(w, h, at=(x,y))", line)))?
                        .as_num(line, "h")?,
                )?;
                if cw < self.state.rules.min_cutout_width_nm
                    || ch < self.state.rules.min_cutout_width_nm
                {
                    return Err(CoreError::new(format!(
                        "line {}: cutout dimensions must be >= 1.0 mm",
                        line
                    )));
                }
                let at = kw
                    .get("at")
                    .ok_or_else(|| CoreError::new(format!("line {}: cutout requires at=(x,y)", line)))?
                    .as_pt_mm(line, "at")?;
                let r = RectNm::from_center_size(at, cw, ch);
                let bb = outline.bbox();
                if r.min_x <= bb.min_x
                    || r.max_x >= bb.max_x
                    || r.min_y <= bb.min_y
                    || r.max_y >= bb.max_y
                {
                    return Err(CoreError::new(format!(
                        "line {}: cutout must lie strictly inside board outline",
                        line
                    )));
                }
                outline.cutouts.push(vec![
                    Pt::new(r.min_x, r.min_y),
                    Pt::new(r.max_x, r.min_y),
                    Pt::new(r.max_x, r.max_y),
                    Pt::new(r.min_x, r.max_y),
                ]);
                self.state.pours_dirty = true;
                Ok(())
            }
            other => Err(CoreError::new(format!(
                "line {}: unknown board pipe operator '{}'",
                line, other
            ))),
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn apply_comp_pipe(
        &self,
        comp: &mut Component,
        constraint: &mut Option<PlacementConstraint>,
        custom_ref: &mut Option<String>,
        op: &str,
        pos: &[Val],
        kw: &BTreeMap<String, Val>,
        line: usize,
    ) -> Result<(), CoreError> {
        match op {
            "ref" => {
                reject_unknown_kwargs(kw, &[], "ref", line)?;
                let r = pos
                    .first()
                    .ok_or_else(|| CoreError::new(format!("line {}: ref(name) requires string", line)))?
                    .as_str(line, "ref")?
                    .to_string();
                if r.trim().is_empty() {
                    return Err(CoreError::new(format!(
                        "line {}: ref(name) cannot be empty",
                        line
                    )));
                }
                *custom_ref = Some(r);
                Ok(())
            }
            "value" => {
                reject_unknown_kwargs(kw, &[], "value", line)?;
                comp.value = pos
                    .first()
                    .ok_or_else(|| CoreError::new(format!("line {}: value(s) requires string", line)))?
                    .as_str(line, "value")?
                    .to_string();
                Ok(())
            }
            "lcsc" => {
                reject_unknown_kwargs(kw, &[], "lcsc", line)?;
                comp.lcsc = Some(
                    pos.first()
                        .ok_or_else(|| CoreError::new(format!("line {}: lcsc(s) requires string", line)))?
                        .as_str(line, "lcsc")?
                        .to_string(),
                );
                Ok(())
            }
            "mpn" => {
                reject_unknown_kwargs(kw, &[], "mpn", line)?;
                comp.mpn = Some(
                    pos.first()
                        .ok_or_else(|| CoreError::new(format!("line {}: mpn(s) requires string", line)))?
                        .as_str(line, "mpn")?
                        .to_string(),
                );
                Ok(())
            }
            "dnp" => {
                reject_unknown_kwargs(kw, &[], "dnp", line)?;
                comp.dnp = pos
                    .first()
                    .map(|v| v.as_bool(line, "dnp"))
                    .transpose()?
                    .unwrap_or(true);
                Ok(())
            }
            "lock" => {
                reject_unknown_kwargs(kw, &[], "lock", line)?;
                comp.locked = pos
                    .first()
                    .map(|v| v.as_bool(line, "lock"))
                    .transpose()?
                    .unwrap_or(true);
                Ok(())
            }
            "side" => {
                reject_unknown_kwargs(kw, &[], "side", line)?;
                let s = pos
                    .first()
                    .ok_or_else(|| CoreError::new(format!("line {}: side(\"top\"|\"bottom\")", line)))?
                    .as_str(line, "side")?;
                comp.side = parse_outer_layer(s, line, "side")?;
                Ok(())
            }
            "flip" => {
                reject_unknown_kwargs(kw, &[], "flip", line)?;
                comp.side = comp.side.opposite();
                Ok(())
            }
            "rot" => {
                reject_unknown_kwargs(kw, &[], "rot", line)?;
                let deg = pos
                    .first()
                    .ok_or_else(|| CoreError::new(format!("line {}: rot(deg) requires degrees", line)))?
                    .as_num(line, "rot")?;
                comp.rot_mdeg = norm_mdeg(comp.rot_mdeg + deg_to_mdeg(deg)?);
                Ok(())
            }
            "cpl_rot" => {
                reject_unknown_kwargs(kw, &[], "cpl_rot", line)?;
                let deg = pos
                    .first()
                    .ok_or_else(|| CoreError::new(format!("line {}: cpl_rot(deg) requires degrees", line)))?
                    .as_num(line, "cpl_rot")?;
                comp.cpl_rot_offset_mdeg = deg_to_mdeg(deg)?;
                Ok(())
            }
            "cpl_offset" => {
                reject_unknown_kwargs(kw, &[], "cpl_offset", line)?;
                let x = mm_to_nm(
                    pos.first()
                        .ok_or_else(|| CoreError::new(format!("line {}: cpl_offset(x, y)", line)))?
                        .as_num(line, "x")?,
                )?;
                let y = mm_to_nm(
                    pos.get(1)
                        .ok_or_else(|| CoreError::new(format!("line {}: cpl_offset(x, y)", line)))?
                        .as_num(line, "y")?,
                )?;
                comp.cpl_xy_offset_nm = Pt::new(x, y);
                Ok(())
            }
            "pins" => {
                for (pad_key, val) in kw {
                    let alias = val.as_str(line, "pin alias")?.to_string();
                    if !comp.pads.iter().any(|p| p.id == *pad_key) {
                        return Err(CoreError::new(format!(
                            "line {}: footprint '{}' has no physical pad '{}'",
                            line, comp.footprint_name, pad_key
                        )));
                    }
                    let entry = comp.pin_aliases.entry(alias).or_default();
                    if !entry.contains(pad_key) {
                        entry.push(pad_key.clone());
                    }
                }
                Ok(())
            }
            "pin_types" => {
                for (pin_key, val) in kw {
                    let pt = match val.as_str(line, "pin_type")? {
                        "passive" => PinType::Passive,
                        "in" => PinType::In,
                        "out" => PinType::Out,
                        "bidir" => PinType::Bidir,
                        "pwr_in" => PinType::PwrIn,
                        "pwr_out" => PinType::PwrOut,
                        "nc" => PinType::Nc,
                        other => {
                            return Err(CoreError::new(format!(
                                "line {}: unknown pin type '{}'",
                                line, other
                            )))
                        }
                    };
                    let idxs = comp.resolve_pad_indices(pin_key);
                    if idxs.is_empty() {
                        return Err(CoreError::new(format!(
                            "line {}: pin_types: footprint '{}' has no pin or alias '{}'",
                            line, comp.footprint_name, pin_key
                        )));
                    }
                    for i in idxs {
                        comp.pads[i].pin_type = pt;
                        if pt == PinType::Nc {
                            comp.nc_pads.insert(comp.pads[i].id.clone());
                        }
                    }
                }
                Ok(())
            }
            "nc" => {
                reject_unknown_kwargs(kw, &[], "nc", line)?;
                let list = match pos.first() {
                    Some(Val::List(xs)) => xs,
                    _ => {
                        return Err(CoreError::new(format!(
                            "line {}: nc([...]) expects a list of pin names/numbers",
                            line
                        )))
                    }
                };
                for item in list {
                    let key = match item {
                        Val::Str(s) => s.clone(),
                        Val::Num(n) => (n.round() as i64).to_string(),
                        _ => {
                            return Err(CoreError::new(format!(
                                "line {}: nc() items must be pin names or integers",
                                line
                            )))
                        }
                    };
                    let idxs = comp.resolve_pad_indices(&key);
                    if idxs.is_empty() {
                        return Err(CoreError::new(format!(
                            "line {}: nc() pin '{}' not found on '{}'",
                            line, key, comp.footprint_name
                        )));
                    }
                    for i in idxs {
                        comp.nc_pads.insert(comp.pads[i].id.clone());
                        comp.pads[i].pin_type = PinType::Nc;
                    }
                }
                Ok(())
            }
            "thermal_vias" => {
                reject_unknown_kwargs(kw, &["grid", "drill", "net"], "thermal_vias", line)?;
                let (rows, cols) = match kw.get("grid") {
                    Some(Val::Tuple(xs)) if xs.len() == 2 => (
                        xs[0].as_pos_usize(line, "grid rows")?,
                        xs[1].as_pos_usize(line, "grid cols")?,
                    ),
                    _ => (1, 1),
                };
                let drill = mm_to_nm(
                    kw.get("drill")
                        .map(|v| v.as_num(line, "drill"))
                        .transpose()?
                        .unwrap_or(0.3),
                )?;
                let net = kw
                    .get("net")
                    .map(|v| v.as_str(line, "net"))
                    .transpose()?
                    .unwrap_or("GND");
                configure_thermal_vias(comp, rows, cols, drill, net, &self.state.rules)?;
                Ok(())
            }
            "at" => {
                reject_unknown_kwargs(kw, &[], "at", line)?;
                if let Some(Val::Str(s)) = pos.first() {
                    if s == "center" {
                        *constraint = Some(PlacementConstraint::Center);
                        return Ok(());
                    }
                }
                let pt = if pos.len() == 2 {
                    Pt::new(
                        mm_to_nm(pos[0].as_num(line, "x")?)?,
                        mm_to_nm(pos[1].as_num(line, "y")?)?,
                    )
                } else if let Some(v) = pos.first() {
                    v.as_pt_mm(line, "at")?
                } else {
                    return Err(CoreError::new(format!(
                        "line {}: at(x, y) or at(\"center\") expected",
                        line
                    )));
                };
                comp.pos = pt;
                *constraint = Some(PlacementConstraint::Fixed(pt));
                Ok(())
            }
            "edge" => {
                reject_unknown_kwargs(kw, &["side", "inset", "offset"], "edge", line)?;
                let side_s = pos
                    .first()
                    .or_else(|| kw.get("side"))
                    .ok_or_else(|| CoreError::new(format!("line {}: edge(side, ...) requires side", line)))?
                    .as_str(line, "side")?;
                let side = CardinalDir::parse(side_s).ok_or_else(|| {
                    CoreError::new(format!("line {}: invalid edge side '{}'", line, side_s))
                })?;
                let inset = mm_to_nm(
                    kw.get("inset")
                        .map(|v| v.as_num(line, "inset"))
                        .transpose()?
                        .unwrap_or(0.0),
                )?;
                let offset = mm_to_nm(
                    kw.get("offset")
                        .map(|v| v.as_num(line, "offset"))
                        .transpose()?
                        .unwrap_or(0.0),
                )?;
                *constraint = Some(PlacementConstraint::Edge {
                    side,
                    inset_nm: inset,
                    offset_nm: offset,
                });
                Ok(())
            }
            "near" => {
                reject_unknown_kwargs(kw, &["gap", "dist", "side", "dir"], "near", line)?;
                let (target_ref, target_pad) = match pos.first() {
                    Some(Val::PadRefs(prs)) if !prs.is_empty() => {
                        (prs[0].refdes.clone(), Some(prs[0].pad_id.clone()))
                    }
                    Some(Val::CompRef(r)) => (r.clone(), None),
                    _ => {
                        return Err(CoreError::new(format!(
                            "line {}: near(target, gap=..., side=...) requires component or pad",
                            line
                        )))
                    }
                };
                let gap = mm_to_nm(
                    kw.get("gap")
                        .or_else(|| kw.get("dist"))
                        .or_else(|| pos.get(1))
                        .map(|v| v.as_num(line, "gap"))
                        .transpose()?
                        .unwrap_or(0.8),
                )?;
                let side = match kw
                    .get("side")
                    .or_else(|| kw.get("dir"))
                    .map(|v| v.as_str(line, "side"))
                    .transpose()?
                {
                    None | Some("auto") => None,
                    Some(s) => Some(CardinalDir::parse(s).ok_or_else(|| {
                        CoreError::new(format!("line {}: invalid side '{}'", line, s))
                    })?),
                };
                *constraint = Some(PlacementConstraint::Near {
                    target_ref,
                    target_pad,
                    gap_nm: gap,
                    side,
                });
                Ok(())
            }
            "beside" => {
                reject_unknown_kwargs(kw, &["gap", "dist", "dir", "side"], "beside", line)?;
                let target_ref = match pos.first() {
                    Some(Val::CompRef(r)) => r.clone(),
                    _ => {
                        return Err(CoreError::new(format!(
                            "line {}: beside(comp, gap=..., dir=...) requires component",
                            line
                        )))
                    }
                };
                let gap = mm_to_nm(
                    kw.get("gap")
                        .or_else(|| kw.get("dist"))
                        .or_else(|| pos.get(1))
                        .map(|v| v.as_num(line, "gap"))
                        .transpose()?
                        .unwrap_or(0.8),
                )?;
                let dir_s = kw
                    .get("dir")
                    .or_else(|| kw.get("side"))
                    .map(|v| v.as_str(line, "dir"))
                    .transpose()?
                    .unwrap_or("east");
                let dir = CardinalDir::parse(dir_s).ok_or_else(|| {
                    CoreError::new(format!("line {}: invalid dir '{}'", line, dir_s))
                })?;
                *constraint = Some(PlacementConstraint::Beside {
                    target_ref,
                    gap_nm: gap,
                    dir,
                });
                Ok(())
            }
            "align" => {
                reject_unknown_kwargs(kw, &["to"], "align", line)?;
                let axis = pos
                    .first()
                    .ok_or_else(|| CoreError::new(format!("line {}: align(\"x\"|\"y\", to=comp)", line)))?
                    .as_str(line, "axis")?;
                let axis_x = match axis {
                    "x" => true,
                    "y" => false,
                    _ => {
                        return Err(CoreError::new(format!(
                            "line {}: align axis must be \"x\" or \"y\"",
                            line
                        )))
                    }
                };
                let target_ref = match kw.get("to") {
                    Some(Val::CompRef(r)) => r.clone(),
                    _ => {
                        return Err(CoreError::new(format!(
                            "line {}: align() requires to=<component>",
                            line
                        )))
                    }
                };
                let base = constraint
                    .clone()
                    .unwrap_or(PlacementConstraint::Fixed(comp.pos));
                *constraint = Some(PlacementConstraint::Align {
                    axis_x,
                    target_ref,
                    base: Box::new(base),
                });
                Ok(())
            }
            other => Err(CoreError::new(format!(
                "line {}: unknown component pipe operator '{}'",
                line, other
            ))),
        }
    }

    fn apply_net_pipe(
        &mut self,
        net_name: &str,
        op: &str,
        pos: &[Val],
        kw: &BTreeMap<String, Val>,
        line: usize,
    ) -> Result<(), CoreError> {
        let rules = self.state.rules.clone();
        let copper_oz = self
            .state
            .outline
            .as_ref()
            .map(|o| o.copper_oz)
            .unwrap_or(1);
        let mut safety_note: Option<String> = None;
        {
            let nets = Arc::make_mut(&mut self.state.nets);
            let net = nets
                .get_mut(net_name)
                .ok_or_else(|| CoreError::new(format!("line {}: unknown net '{}'", line, net_name)))?;
            match op {
                "class" => {
                    reject_unknown_kwargs(
                        kw,
                        &[
                            "width",
                            "w",
                            "clearance",
                            "clr",
                            "via_drill",
                            "via_dia",
                            "via_od",
                            "current",
                            "temp_rise",
                            "voltage",
                            "coated",
                        ],
                        "class",
                        line,
                    )?;
                    let explicit_w = kw
                        .get("width")
                        .or_else(|| kw.get("w"))
                        .map(|v| {
                            let w = mm_to_nm(v.as_num(line, "width")?)?;
                            if w <= 0 {
                                return Err(CoreError::new(format!(
                                    "line {}: width must be > 0",
                                    line
                                )));
                            }
                            Ok(w)
                        })
                        .transpose()?;
                    let ipc_w = if let Some(v) = kw.get("current") {
                        let current_a = v.as_num(line, "current")?;
                        let temp_rise_c = kw
                            .get("temp_rise")
                            .map(|tr| tr.as_num(line, "temp_rise"))
                            .transpose()?
                            .unwrap_or(10.0);
                        Some(ipc2152_width_nm(current_a, copper_oz, temp_rise_c)?)
                    } else {
                        if let Some(tr) = kw.get("temp_rise") {
                            let _ = tr.as_num(line, "temp_rise")?;
                        }
                        None
                    };
                    if let Some(iw) = ipc_w {
                        let base = explicit_w
                            .unwrap_or(0)
                            .max(net.class.width_nm.unwrap_or(0))
                            .max(rules.min_trace_nm);
                        net.class.width_nm = Some(iw.max(base));
                    } else if let Some(ew) = explicit_w {
                        net.class.width_nm = Some(ew);
                    }

                    let explicit_c = kw
                        .get("clearance")
                        .or_else(|| kw.get("clr"))
                        .map(|v| {
                            let c = mm_to_nm(v.as_num(line, "clearance")?)?;
                            if c <= 0 {
                                return Err(CoreError::new(format!(
                                    "line {}: clearance must be > 0",
                                    line
                                )));
                            }
                            Ok(c)
                        })
                        .transpose()?;
                    let ipc_c = if let Some(v) = kw.get("voltage") {
                        let voltage_v = v.as_num(line, "voltage")?;
                        let coated = kw
                            .get("coated")
                            .map(|c| c.as_bool(line, "coated"))
                            .transpose()?
                            .unwrap_or(false);
                        let clr_nm = ipc2221_clearance_nm(voltage_v, coated)?;
                        if voltage_v > 30.0 && coated {
                            let v_i32 = voltage_v.round() as i32;
                            net.class.voltage_coated_warn_v = Some(v_i32);
                            safety_note = Some(format!(
                                "SAFETY: net '{}' uses IPC-2221 B4 coated clearance at {} V peak (requires permanent conformal coating, NOT standard soldermask)",
                                net_name, v_i32
                            ));
                        } else {
                            net.class.voltage_coated_warn_v = None;
                        }
                        Some(clr_nm)
                    } else {
                        if let Some(c) = kw.get("coated") {
                            let _ = c.as_bool(line, "coated")?;
                        }
                        None
                    };
                    if let Some(ic) = ipc_c {
                        let base = explicit_c
                            .unwrap_or(0)
                            .max(net.class.clearance_nm.unwrap_or(0))
                            .max(rules.min_clearance_nm);
                        net.class.clearance_nm = Some(ic.max(base));
                    } else if let Some(ec) = explicit_c {
                        net.class.clearance_nm = Some(ec);
                    }

                    let new_via_drill = kw
                        .get("via_drill")
                        .map(|v| {
                            let vd = mm_to_nm(v.as_num(line, "via_drill")?)?;
                            if vd <= 0 {
                                return Err(CoreError::new(format!(
                                    "line {}: via_drill must be > 0",
                                    line
                                )));
                            }
                            Ok(vd)
                        })
                        .transpose()?;
                    let new_via_od = kw
                        .get("via_dia")
                        .or_else(|| kw.get("via_od"))
                        .map(|v| {
                            let vo = mm_to_nm(v.as_num(line, "via_dia")?)?;
                            if vo <= 0 {
                                return Err(CoreError::new(format!(
                                    "line {}: via_dia must be > 0",
                                    line
                                )));
                            }
                            Ok(vo)
                        })
                        .transpose()?;
                    let eff_drill = new_via_drill.or(net.class.via_drill_nm);
                    let eff_od = new_via_od.or(net.class.via_od_nm);
                    if let (Some(d), Some(o)) = (eff_drill, eff_od) {
                        if d >= o {
                            return Err(CoreError::new(format!(
                                "line {}: via_drill ({}) must be < via_dia ({})",
                                line,
                                fmt_nm_mm(d, 3),
                                fmt_nm_mm(o, 3)
                            )));
                        }
                    }
                    if let Some(vd) = new_via_drill {
                        net.class.via_drill_nm = Some(vd);
                    }
                    if let Some(vo) = new_via_od {
                        net.class.via_od_nm = Some(vo);
                    }
                }
                "priority" => {
                    reject_unknown_kwargs(kw, &[], "priority", line)?;
                    let p = pos
                        .first()
                        .ok_or_else(|| CoreError::new(format!("line {}: priority(n) requires int", line)))?
                        .as_int(line, "priority")?;
                    net.class.priority = i32::try_from(p).map_err(|_| {
                        CoreError::new(format!("line {}: priority {} out of i32 range", line, p))
                    })?;
                }
                "power_source" => {
                    reject_unknown_kwargs(kw, &[], "power_source", line)?;
                    net.power_source = pos
                        .first()
                        .map(|v| v.as_bool(line, "power_source"))
                        .transpose()?
                        .unwrap_or(true);
                }
                other => {
                    return Err(CoreError::new(format!(
                        "line {}: unknown net pipe operator '{}'",
                        line, other
                    )))
                }
            }
        }
        if let Some(note) = safety_note {
            self.outcome.notes.push(note);
        }
        Ok(())
    }
}

fn reject_unknown_kwargs(
    kw: &BTreeMap<String, Val>,
    allowed: &[&str],
    fn_name: &str,
    line: usize,
) -> Result<(), CoreError> {
    for k in kw.keys() {
        if !allowed.contains(&k.as_str()) {
            return Err(CoreError::new(format!(
                "line {}: unknown keyword argument '{}' for {}() (allowed: {})",
                line,
                k,
                fn_name,
                if allowed.is_empty() {
                    "none".to_string()
                } else {
                    allowed.join(", ")
                }
            )));
        }
    }
    Ok(())
}

fn parse_size_or_pair(val: &Val, line: usize, ctx: &str) -> Result<(i64, i64), CoreError> {
    match val {
        Val::Num(_) => {
            let s = mm_to_nm(val.as_num(line, ctx)?)?;
            Ok((s, s))
        }
        Val::Tuple(xs) if xs.len() == 2 => {
            let w = mm_to_nm(xs[0].as_num(line, ctx)?)?;
            let h = mm_to_nm(xs[1].as_num(line, ctx)?)?;
            Ok((w, h))
        }
        _ => Err(CoreError::new(format!(
            "line {}: expected number or (w, h) tuple for {}",
            line, ctx
        ))),
    }
}

fn parse_rect_mm(val: &Val, line: usize, ctx: &str) -> Result<RectNm, CoreError> {
    match val {
        Val::Tuple(xs) if xs.len() == 2 => {
            let w = mm_to_nm(xs[0].as_num(line, ctx)?)?;
            let h = mm_to_nm(xs[1].as_num(line, ctx)?)?;
            Ok(RectNm::from_center_size(Pt::new(0, 0), w.abs(), h.abs()))
        }
        Val::Tuple(xs) if xs.len() == 4 => {
            let x0 = mm_to_nm(xs[0].as_num(line, ctx)?)?;
            let y0 = mm_to_nm(xs[1].as_num(line, ctx)?)?;
            let x1 = mm_to_nm(xs[2].as_num(line, ctx)?)?;
            let y1 = mm_to_nm(xs[3].as_num(line, ctx)?)?;
            Ok(RectNm::new(x0.min(x1), y0.min(y1), x0.max(x1), y0.max(y1)))
        }
        _ => Err(CoreError::new(format!(
            "line {}: expected (w, h) or (min_x, min_y, max_x, max_y) tuple for {}",
            line, ctx
        ))),
    }
}

fn apply_common_comp_kwargs(
    comp: &mut Component,
    kw: &BTreeMap<String, Val>,
    line: usize,
) -> Result<(), CoreError> {
    if let Some(v) = kw.get("value").or_else(|| kw.get("val")) {
        comp.value = v.as_str(line, "value")?.to_string();
    }
    if let Some(v) = kw.get("lcsc") {
        comp.lcsc = Some(v.as_str(line, "lcsc")?.to_string());
    }
    if let Some(v) = kw.get("mpn") {
        comp.mpn = Some(v.as_str(line, "mpn")?.to_string());
    }
    if let Some(v) = kw.get("dnp") {
        comp.dnp = v.as_bool(line, "dnp")?;
    }
    Ok(())
}

fn parse_teardrop_cfg(
    pos: &[Val],
    kw: &BTreeMap<String, Val>,
    line: usize,
) -> Result<Option<TeardropConfig>, CoreError> {
    reject_unknown_kwargs(kw, &["length", "width", "max_len"], "teardrops", line)?;
    if let Some(first) = pos.first() {
        let enabled = first.as_bool(line, "teardrops")?;
        if !enabled {
            return Ok(None);
        }
    }
    let length = kw
        .get("length")
        .map(|v| v.as_num(line, "length"))
        .transpose()?
        .unwrap_or(0.5);
    let width = kw
        .get("width")
        .map(|v| v.as_num(line, "width"))
        .transpose()?
        .unwrap_or(0.9);
    let max_len_mm = kw
        .get("max_len")
        .map(|v| v.as_num(line, "max_len"))
        .transpose()?
        .unwrap_or(1.0);
    if !(0.1..=2.0).contains(&length) {
        return Err(CoreError::new(format!(
            "line {}: teardrops length ratio must be in 0.1..=2.0",
            line
        )));
    }
    if !(0.3..=1.5).contains(&width) {
        return Err(CoreError::new(format!(
            "line {}: teardrops width ratio must be in 0.3..=1.5",
            line
        )));
    }
    let max_len_nm = mm_to_nm(max_len_mm)?;
    if !(100_000..=5_000_000).contains(&max_len_nm) {
        return Err(CoreError::new(format!(
            "line {}: teardrops max_len must be in 0.1..=5.0 mm",
            line
        )));
    }
    Ok(Some(TeardropConfig {
        length_ratio_pct: (length * 100.0).round() as u16,
        width_ratio_pct: (width * 100.0).round() as u16,
        max_len_nm,
    }))
}

fn rename_constraint_refs(c: &mut PlacementConstraint, old_ref: &str, new_ref: &str) {
    match c {
        PlacementConstraint::Near { target_ref, .. }
        | PlacementConstraint::Beside { target_ref, .. } => {
            if target_ref == old_ref {
                *target_ref = new_ref.to_string();
            }
        }
        PlacementConstraint::Align {
            target_ref, base, ..
        } => {
            if target_ref == old_ref {
                *target_ref = new_ref.to_string();
            }
            rename_constraint_refs(base, old_ref, new_ref);
        }
        PlacementConstraint::Fixed(_)
        | PlacementConstraint::Center
        | PlacementConstraint::Edge { .. } => {}
    }
}

fn rename_scalar_refs(sv: &mut ScalarValue, old_ref: &str, new_ref: &str) {
    match sv {
        ScalarValue::CompRef(r) => {
            if r == old_ref {
                *r = new_ref.to_string();
            }
        }
        ScalarValue::PadRefs(ps) => {
            for p in ps {
                if p.refdes == old_ref {
                    p.refdes = new_ref.to_string();
                }
            }
        }
        ScalarValue::Tuple(xs) | ScalarValue::List(xs) => {
            for x in xs {
                rename_scalar_refs(x, old_ref, new_ref);
            }
        }
        _ => {}
    }
}

fn rename_val_refs(v: &mut Val, old_ref: &str, new_ref: &str) {
    match v {
        Val::CompRef(r) => {
            if r == old_ref {
                *r = new_ref.to_string();
            }
        }
        Val::PadRefs(ps) => {
            for p in ps {
                if p.refdes == old_ref {
                    p.refdes = new_ref.to_string();
                }
            }
        }
        Val::Tuple(xs) | Val::List(xs) => {
            for x in xs {
                rename_val_refs(x, old_ref, new_ref);
            }
        }
        _ => {}
    }
}

/// Prune references to a removed component from a `ScalarValue`.
/// Returns `true` if the entire scalar binding should be removed.
fn prune_scalar_comp(sv: &mut ScalarValue, refdes: &str) -> bool {
    match sv {
        ScalarValue::CompRef(r) => r == refdes,
        ScalarValue::PadRefs(ps) => {
            ps.retain(|p| p.refdes != refdes);
            ps.is_empty()
        }
        ScalarValue::List(xs) => {
            xs.retain_mut(|x| !prune_scalar_comp(x, refdes));
            false
        }
        ScalarValue::Tuple(xs) => xs.iter_mut().any(|x| prune_scalar_comp(x, refdes)),
        _ => false,
    }
}

fn parse_stackup_kind(s: &str, line: usize) -> Result<StackupKind, CoreError> {
    match s {
        "7628" | "JLC04161H-7628" | "jlc04161h-7628" => Ok(StackupKind::Jlc04161h7628),
        "3313" | "JLC04161H-3313" | "jlc04161h-3313" => Ok(StackupKind::Jlc04161h3313),
        "2l" | "2L" | "standard_2l" => Ok(StackupKind::Standard2L),
        other => Err(CoreError::new(format!(
            "line {}: unknown stackup '{}' (expected \"7628\" or \"3313\")",
            line, other
        ))),
    }
}

fn state_has_inner_layer_geometry(state: &BoardState) -> bool {
    state.tracks.iter().any(|t| !t.layer.is_outer())
        || state.plane_intents.iter().any(|p| !p.layer.is_outer())
        || state.pours.iter().any(|p| !p.layer.is_outer())
        || state.teardrops.iter().any(|t| !t.layer.is_outer())
        || state
            .keepouts
            .iter()
            .any(|k| matches!(k.layers, KeepoutLayers::In1 | KeepoutLayers::In2))
}

fn resolve_board_stackup_and_rules(
    kw: &BTreeMap<String, Val>,
    line: usize,
) -> Result<(&str, u8, StackupKind), CoreError> {
    let rules_kw = kw
        .get("rules")
        .map(|v| v.as_str(line, "rules"))
        .transpose()?;
    let layers_kw = kw
        .get("layers")
        .map(|v| v.as_int(line, "layers"))
        .transpose()?;
    if let Some(l) = layers_kw {
        if l != 2 && l != 4 {
            return Err(CoreError::new(format!(
                "line {}: board layers must be 2 or 4 (got {})",
                line, l
            )));
        }
    }
    let stackup_kw = kw
        .get("stackup")
        .map(|v| parse_stackup_kind(v.as_str(line, "stackup")?, line))
        .transpose()?;
    let rules_is_4l = matches!(rules_kw, Some("jlcpcb_4l") | Some("jlcpcb_4l_3313"));
    let stackup_is_4l = matches!(
        stackup_kw,
        Some(StackupKind::Jlc04161h7628 | StackupKind::Jlc04161h3313)
    );

    let layer_count: u8 = if let Some(l) = layers_kw {
        if l == 2 && (rules_is_4l || stackup_is_4l) {
            return Err(CoreError::new(format!(
                "line {}: layers=2 conflicts with 4-layer rules/stackup",
                line
            )));
        }
        if l == 4 && stackup_kw == Some(StackupKind::Standard2L) {
            return Err(CoreError::new(format!(
                "line {}: layers=4 conflicts with 2-layer stackup",
                line
            )));
        }
        l as u8
    } else if rules_is_4l || stackup_is_4l {
        4
    } else {
        2
    };

    let stackup = if let Some(sk) = stackup_kw {
        sk
    } else if layer_count == 4 {
        if rules_kw == Some("jlcpcb_4l_3313") {
            StackupKind::Jlc04161h3313
        } else {
            StackupKind::Jlc04161h7628
        }
    } else {
        StackupKind::Standard2L
    };

    let rules_name = if let Some(r) = rules_kw {
        r
    } else if layer_count == 4 {
        if stackup == StackupKind::Jlc04161h3313 {
            "jlcpcb_4l_3313"
        } else {
            "jlcpcb_4l"
        }
    } else {
        "jlcpcb_2l"
    };

    Ok((rules_name, layer_count, stackup))
}

fn parse_board_layer(s: &str, layer_count: u8, line: usize) -> Result<Layer, CoreError> {
    match s {
        "top" | "F.Cu" => Ok(Layer::Top),
        "bottom" | "B.Cu" => Ok(Layer::Bottom),
        "in1" | "In1.Cu" => {
            if layer_count >= 4 {
                Ok(Layer::In1)
            } else {
                Err(CoreError::new(format!(
                    "line {}: layer '{}' requires a 4-layer board (layers=4 or rules=\"jlcpcb_4l\")",
                    line, s
                )))
            }
        }
        "in2" | "In2.Cu" => {
            if layer_count >= 4 {
                Ok(Layer::In2)
            } else {
                Err(CoreError::new(format!(
                    "line {}: layer '{}' requires a 4-layer board (layers=4 or rules=\"jlcpcb_4l\")",
                    line, s
                )))
            }
        }
        other => Err(CoreError::new(format!(
            "line {}: unknown layer '{}' (expected \"top\", \"in1\", \"in2\", or \"bottom\")",
            line, other
        ))),
    }
}

fn parse_outer_layer(s: &str, line: usize, ctx_name: &str) -> Result<Layer, CoreError> {
    match s {
        "top" | "F.Cu" => Ok(Layer::Top),
        "bottom" | "B.Cu" => Ok(Layer::Bottom),
        "in1" | "In1.Cu" | "in2" | "In2.Cu" => Err(CoreError::new(format!(
            "line {}: {}() only allows outer layers \"top\" or \"bottom\" (got '{}')",
            line, ctx_name, s
        ))),
        other => Err(CoreError::new(format!(
            "line {}: unknown layer '{}' for {}() (expected \"top\" or \"bottom\")",
            line, other, ctx_name
        ))),
    }
}

fn flatten_pad_list(val: &Val, line: usize) -> Result<Vec<PadRef>, CoreError> {
    let mut out = Vec::new();
    match val {
        Val::List(xs) => {
            for x in xs {
                match x {
                    Val::PadRefs(prs) => {
                        for p in prs {
                            if !out.contains(p) {
                                out.push(p.clone());
                            }
                        }
                    }
                    Val::List(_) => {
                        for p in flatten_pad_list(x, line)? {
                            if !out.contains(&p) {
                                out.push(p);
                            }
                        }
                    }
                    _ => {
                        return Err(CoreError::new(format!(
                            "line {}: net pad list items must be pad references (e.g. U1.VDD)",
                            line
                        )))
                    }
                }
            }
        }
        Val::PadRefs(prs) => out.extend(prs.iter().cloned()),
        _ => {
            return Err(CoreError::new(format!(
                "line {}: expected list of pad references",
                line
            )))
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use tracera_core::NoopHooks;

    #[test]
    fn test_eval_sensor_breakout_reference_board() {
        let src = include_str!("../../../examples/sensor_breakout.trc");
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        let out = eval_script(&mut state, src, &mut hooks).expect("sensor_breakout eval must succeed");
        assert!(state.outline.is_some());
        assert_eq!(state.nets.len(), 4);
        // U1.GND must expand to both pad "1" and pad "epad"!
        let gnd = &state.nets["GND"];
        assert!(gnd.pads.iter().any(|p| p.refdes == "U1" && p.pad_id == "1"));
        assert!(gnd.pads.iter().any(|p| p.refdes == "U1" && p.pad_id == "epad"));
        // 5 parts + 2 mounting holes = 7 components total
        assert_eq!(state.components.len(), 7);
        assert!(out.moved.is_empty(), "reference board should have zero initial courtyard overlaps: {:?}", out.moved);
    }

    #[test]
    fn test_eval_usbc_uart_bridge_reference_board() {
        let src = include_str!("../../../examples/usbc_uart_bridge.trc");
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(&mut state, src, &mut hooks).expect("usbc_uart_bridge eval must succeed");
        assert_eq!(state.nets.len(), 10);
        // J1.DP must expand to A6 + B6, plus U1["UD+"] = 3 pads
        assert_eq!(state.nets["USB_DP"].pads.len(), 3);
        assert_eq!(state.nets["USB_DN"].pads.len(), 3);
        // J1 (usb_c) on west edge must auto-rotate to 270 deg CCW
        assert_eq!(state.components["J1"].rot_mdeg, 270_000);
        assert_eq!(state.components["J1"].pos.x, 0);
    }

    #[test]
    fn test_guardrail_cycle_and_recursion() {
        let mut s = BoardState::new();
        let mut hooks = NoopHooks;
        let err = eval_script(
            &mut s,
            "board(20, 20)\nR1 = res(\"0603\", \"1k\") | at(5, 5)\nR2 = res(\"0603\", \"1k\") | beside(R1)\nR1 | beside(R2)\n",
            &mut hooks,
        )
        .unwrap_err();
        assert!(err.msg.contains("circular"), "got: {}", err.msg);

        let mut s2 = BoardState::new();
        let err2 = eval_script(&mut s2, "def f(x) = f(x + 1)\na = f(0)\n", &mut hooks).unwrap_err();
        assert!(err2.msg.contains("recursion"), "got: {}", err2.msg);
    }

    #[test]
    fn test_all_six_trc_boards_eval_cleanly() {
        let scripts = [
            ("sensor_breakout", include_str!("../../../examples/sensor_breakout.trc")),
            ("usbc_uart_bridge", include_str!("../../../examples/usbc_uart_bridge.trc")),
            ("ex01", include_str!("../../../exercises/ex01_blinky_indicator.trc")),
            ("ex02", include_str!("../../../exercises/ex02_usbc_ldo_psu.trc")),
            ("ex03", include_str!("../../../exercises/ex03_qwiic_i2c_eeprom.trc")),
            ("ex04", include_str!("../../../exercises/ex04_qfn24_mcu_mini.trc")),
        ];
        let mut hooks = NoopHooks;
        for (name, src) in scripts {
            let mut state = BoardState::new();
            eval_script(&mut state, src, &mut hooks)
                .unwrap_or_else(|e| panic!("{} failed: {}", name, e));
            assert!(state.placement_dirty.is_empty(), "{} left placement_dirty", name);
            // Auto-refdes must be populated for non-mech components and skip MountType::Mech
            for comp in state.components.values() {
                let has_label = state
                    .labels
                    .iter()
                    .any(|l| l.auto_refdes.as_deref() == Some(comp.refdes.as_str()));
                if comp.mount_type == tracera_core::MountType::Mech {
                    assert!(!has_label, "{}: mech part {} must not get auto_refdes", name, comp.refdes);
                } else {
                    assert!(has_label, "{}: part {} missing auto_refdes", name, comp.refdes);
                }
            }
        }
    }

    #[test]
    fn test_turn2_def_persistence_and_lexical_scoping() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        // Turn 1: define helper macros and a global scalar
        eval_script(
            &mut state,
            r#"
board(30, 20)
g = 10
def add_g(x, bonus=1) = x + g + bonus
def make_r(x, y, val="10k") = res("0603", val) | at(x, y)
def bad_dyn(x) = x + secret
def call_bad(secret) = bad_dyn(1)
"#,
            &mut hooks,
        )
        .unwrap();
        assert!(state.def_sources.contains_key("add_g"));
        assert!(state.def_sources.contains_key("make_r"));

        // Turn 2: call persisted defs
        eval_script(
            &mut state,
            r#"
R1 = make_r(8, 10)
R2 = make_r(16, 10, val="4.7k")
ans = add_g(5)
ans2 = add_g(5, bonus=2)
"#,
            &mut hooks,
        )
        .unwrap();
        assert_eq!(state.components["R1"].value, "10k");
        assert_eq!(state.components["R2"].value, "4.7k");
        assert_eq!(state.scalars.get("ans"), Some(&ScalarValue::Num(16.0)));
        assert_eq!(state.scalars.get("ans2"), Some(&ScalarValue::Num(17.0)));

        // Lexical scoping: callee MUST NOT capture caller parameter `secret`
        let err = eval_script(&mut state, "z = call_bad(99)\n", &mut hooks).unwrap_err();
        assert!(
            err.msg.contains("undefined identifier 'secret'"),
            "expected lexical scoping error, got: {}",
            err.msg
        );

        // Strict arg validation on user defs: unknown kwarg & extra positional rejected
        let err_kw = eval_script(&mut state, "a = add_g(1, bogus=2)\n", &mut hooks).unwrap_err();
        assert!(err_kw.msg.contains("unknown keyword argument"), "got: {}", err_kw.msg);
        let err_pos = eval_script(&mut state, "a = add_g(1, 2, 3)\n", &mut hooks).unwrap_err();
        assert!(err_pos.msg.contains("at most 2 positional"), "got: {}", err_pos.msg);
    }

    #[test]
    fn test_compref_and_padrefs_list_persistence_across_turns() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut state,
            r#"
board(30, 20)
D1 = led("0603", "red") | at(8, 10)
D2 = led("0603", "green") | at(16, 10)
LEDs = [D1, D2]
pwr = [D1.A, D2.A]
"#,
            &mut hooks,
        )
        .unwrap();
        // Ensure Turn-1 lists did NOT silently degrade to []
        assert_eq!(
            state.scalars.get("LEDs"),
            Some(&ScalarValue::List(vec![
                ScalarValue::CompRef("D1".into()),
                ScalarValue::CompRef("D2".into()),
            ]))
        );
        // Turn 2: consume persisted CompRef list and PadRefs list
        eval_script(
            &mut state,
            r#"
net("GND", [d.K for d in LEDs])
net("ANODES", pwr)
"#,
            &mut hooks,
        )
        .unwrap();
        assert_eq!(state.nets["GND"].pads.len(), 2);
        assert_eq!(state.nets["ANODES"].pads.len(), 2);
    }

    #[test]
    fn test_turn1_and_turn2_ref_rename_and_str_list_comp() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut state,
            r#"
board(40, 20)
x = res("0603", "1k") | ref("R10") | at(6, 10)
R2 = res("0603", "1k") | beside(x, gap=1.0, dir="east")
LEDs = [led("0603", "red") | ref("D" + str(i)) | at(6 + i * 5, 15) for i in range(4)]
net("SIG", [x.1, R2.1])
s_float = str(1.5)
s_bool = str(true)
"#,
            &mut hooks,
        )
        .unwrap();
        assert!(state.components.contains_key("R10"));
        assert!(!state.components.contains_key("x"));
        assert_eq!(state.scalars.get("x"), Some(&ScalarValue::CompRef("R10".into())));
        assert_eq!(state.scalars.get("s_float"), Some(&ScalarValue::Str("1.5".into())));
        assert_eq!(state.scalars.get("s_bool"), Some(&ScalarValue::Str("true".into())));
        for i in 0..4 {
            assert!(state.components.contains_key(&format!("D{}", i)));
        }
        assert!(state.nets["SIG"].pads.iter().any(|p| p.refdes == "R10" && p.pad_id == "1"));

        // Turn 2: rename R10 -> R20 and verify components, DAG, nets, labels, scalars update
        eval_script(&mut state, "R10 | ref(\"R20\")\n", &mut hooks).unwrap();
        assert!(!state.components.contains_key("R10"));
        assert!(state.components.contains_key("R20"));
        assert_eq!(state.scalars.get("x"), Some(&ScalarValue::CompRef("R20".into())));
        assert!(state.nets["SIG"].pads.iter().any(|p| p.refdes == "R20"));
        assert!(!state.nets["SIG"].pads.iter().any(|p| p.refdes == "R10"));
        match state.placement_dag.get("R2") {
            Some(PlacementConstraint::Beside { target_ref, .. }) => assert_eq!(target_ref, "R20"),
            other => panic!("expected updated Beside target_ref, got {:?}", other),
        }
        // Renaming onto an already existing refdes must fail
        let dup_err = eval_script(&mut state, "R20 | ref(\"R2\")\n", &mut hooks).unwrap_err();
        assert!(dup_err.msg.contains("already exists"), "got: {}", dup_err.msg);
    }

    #[test]
    fn test_dfn_6_and_10_two_sided_dsl() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut state,
            r#"
board(30, 20)
U1 = dfn(6, pitch=0.5, body=(2.0, 2.0), epad=(1.0, 1.4), value="HALL", lcsc="C99999") | at(8, 10)
U2 = dfn(10, pitch=0.5, body=3.0, epad=1.5) | at(20, 10)
"#,
            &mut hooks,
        )
        .unwrap();
        let u1 = &state.components["U1"];
        assert_eq!(u1.footprint_name, "DFN-6");
        assert_eq!(u1.pads.len(), 7); // 6 + epad
        assert_eq!(u1.value, "HALL");
        assert_eq!(u1.lcsc.as_deref(), Some("C99999"));
        assert!(u1.pads[0].pos.x < 0 && u1.pads[3].pos.x > 0);

        let u2 = &state.components["U2"];
        assert_eq!(u2.footprint_name, "DFN-10");
        assert_eq!(u2.pads.len(), 11); // 10 + epad
        assert!(u2.pads[..5].iter().all(|p| p.pos.x < 0));
        assert!(u2.pads[5..10].iter().all(|p| p.pos.x > 0));
    }

    #[test]
    fn test_ipc2152_ipc2221_class_and_builtins() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        let out = eval_script(
            &mut state,
            r#"
board(30, 20)
R1 = res("0805", "10k") | at(8, 10)
R2 = res("0805", "10k") | at(20, 10)
net("PWR_48V", [R1.1, R2.1]) | class(current=2.0, voltage=48)
net("COAT_48V", [R1.2, R2.2]) | class(voltage=48, coated=true)
w2a = ipc_width(2.0)
c48 = ipc_clearance(48)
c48_coat = ipc_clearance(48, coated=true)
"#,
            &mut hooks,
        )
        .unwrap();

        let pwr = &state.nets["PWR_48V"];
        assert_eq!(pwr.class.width_nm, Some(650_000));
        assert_eq!(pwr.class.clearance_nm, Some(600_000));
        assert_eq!(pwr.class.voltage_coated_warn_v, None);

        let coat = &state.nets["COAT_48V"];
        // IPC-2221 B4 at 48V is 0.13 mm, composed via .max() with rules.min_clearance_nm (0.15 mm)
        assert_eq!(coat.class.clearance_nm, Some(150_000));
        assert_eq!(coat.class.voltage_coated_warn_v, Some(48));
        assert!(
            out.notes.iter().any(|n| n.contains("SAFETY") && n.contains("COAT_48V")),
            "expected coated HV safety note, got: {:?}",
            out.notes
        );

        assert_eq!(state.scalars.get("w2a"), Some(&ScalarValue::Num(0.65)));
        assert_eq!(state.scalars.get("c48"), Some(&ScalarValue::Num(0.60)));
        assert_eq!(state.scalars.get("c48_coat"), Some(&ScalarValue::Num(0.13)));
    }

    #[test]
    fn test_teardrops_board_pipe_and_standalone() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut state,
            "board(25, 20) | teardrops(length=0.6, width=0.85, max_len=1.2)\n",
            &mut hooks,
        )
        .unwrap();
        assert_eq!(
            state.teardrops_cfg,
            Some(TeardropConfig {
                length_ratio_pct: 60,
                width_ratio_pct: 85,
                max_len_nm: 1_200_000,
            })
        );
        eval_script(&mut state, "teardrops(false)\n", &mut hooks).unwrap();
        assert_eq!(state.teardrops_cfg, None);
        eval_script(&mut state, "teardrops()\n", &mut hooks).unwrap();
        assert_eq!(state.teardrops_cfg, Some(TeardropConfig::default()));
    }

    #[test]
    fn test_multi_pour_same_layer_hard_error_and_unknown_kwargs() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut state,
            r#"
board(25, 20)
pour("GND", layer="bottom", clearance=0.25)
pour("GND", layer="bottom", clearance=0.30)
pour("3V3", layer="top", clearance=0.25)
"#,
            &mut hooks,
        )
        .unwrap();
        assert_eq!(state.plane_intents.len(), 2);
        assert_eq!(state.plane_intents[0].clearance_nm, 300_000);

        // 2nd different-net pour on same layer must hard-error with actionable hint
        let err = eval_script(&mut state, "pour(\"3V3\", layer=\"bottom\")\n", &mut hooks).unwrap_err();
        assert!(err.msg.contains("already has a full-board pour"), "got: {}", err.msg);
        assert!(err.msg.contains("unpour"), "got: {}", err.msg);

        // Unknown kwarg rejection across builtins & pipe stages
        for bad_kw in [
            "pour(\"GND\", spoke_width=0.3)",
            "board(20, 20, unknown_opt=1)",
            "R1 = res(\"0603\", \"1k\") | at(5, 5, bogus=1)",
            "R0 = res(\"0603\", \"1k\") | at(5, 5)\nR1 = res(\"0603\", \"1k\") | near(R0, distance=1.0)",
        ] {
            let mut s = BoardState::new();
            let e = eval_script(&mut s, bad_kw, &mut hooks).unwrap_err();
            assert!(
                e.msg.contains("unknown keyword argument"),
                "expected unknown kwarg rejection for '{}', got: {}",
                bad_kw,
                e.msg
            );
        }
    }

    #[test]
    fn test_turn2_dirty_tracking_auto_orient_and_remove_cleanup() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut state,
            r#"
board(30, 20)
U1 = qfn(16, pitch=0.5, body=3.0) | pins(1="VDD", 2="GND") | at("center")
C1 = cap("0603", "100nF") | near(U1.VDD, gap=1.0, side="west")
net("VDD", [U1.VDD, C1.1])
net("GND", [U1.GND, C1.2])
"#,
            &mut hooks,
        )
        .unwrap();
        // resolve_placement must have cleared placement_dirty without calling legalize()
        assert!(state.placement_dirty.is_empty());
        assert_eq!(state.components["C1"].rot_mdeg, 180_000);
        let c1_pos_before = state.components["C1"].pos;

        // Turn 2: changing C1's `near()` constraint re-evaluates auto-orient
        eval_script(&mut state, "C1 | near(U1.VDD, gap=1.0, side=\"north\")\n", &mut hooks).unwrap();
        assert!(state.placement_dirty.is_empty());
        assert_eq!(state.components["C1"].rot_mdeg, 90_000);
        assert_ne!(state.components["C1"].pos, c1_pos_before);

        // Turn 2: explicit `rot()` stays locked
        eval_script(&mut state, "C1 | rot(90)\n", &mut hooks).unwrap();
        assert_eq!(state.components["C1"].rot_mdeg, 180_000);

        // Turn 2: board resize dirties and re-solves center-anchored U1 and dependent C1
        eval_script(&mut state, "board(40, 30)\n", &mut hooks).unwrap();
        assert_eq!(state.components["U1"].pos, Pt::new(20_000_000, 15_000_000));

        // Turn 2: net_add sets pours_dirty
        state.pours_dirty = false;
        eval_script(&mut state, "net_add(\"VDD\", [C1.2])\n", &mut hooks).unwrap();
        assert!(state.pours_dirty);

        // Turn 2: remove cleans up ghost nets and scalars
        eval_script(
            &mut state,
            "R9 = res(\"0603\", \"1k\") | at(5, 5)\nref_r9 = R9\nnet(\"ONLY_R9\", [R9.1, R9.2])\n",
            &mut hooks,
        )
        .unwrap();
        assert!(state.nets.contains_key("ONLY_R9"));
        eval_script(&mut state, "remove(R9)\n", &mut hooks).unwrap();
        assert!(!state.components.contains_key("R9"));
        assert!(!state.nets.contains_key("ONLY_R9"));
        assert!(!state.scalars.contains_key("ref_r9"));
    }

    #[test]
    fn test_panelize_and_split_bounded_pours_dsl() {
        let mut state = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut state,
            r#"
board(30, 20)
pour("3V3", layer="top", rect=(1.0, 1.0, 14.0, 19.0), clearance=0.25, thermal=true)
pour("GND", layer="top", rect=(14.5, 1.0, 29.0, 19.0), clearance=0.25, thermal=true)
panelize(cols=2, rows=2, rail=5.0, gap=2.0, style="mousebite")
"#,
            &mut hooks,
        )
        .unwrap();
        assert_eq!(state.plane_intents.len(), 2);
        assert_eq!(
            state.plane_intents[0].bounds,
            Some(RectNm::new(1_000_000, 1_000_000, 14_000_000, 19_000_000))
        );
        assert_eq!(
            state.plane_intents[1].bounds,
            Some(RectNm::new(14_500_000, 1_000_000, 29_000_000, 19_000_000))
        );
        let p = state.panel.unwrap();
        assert_eq!(p.cols, 2);
        assert_eq!(p.rows, 2);
        assert_eq!(p.rail_nm, 5_000_000);
        assert_eq!(p.gap_nm, 2_000_000);
        assert_eq!(p.style, PanelStyle::MouseBite);

        // Overlapping or < clearance bounded pour on same layer must hard-error!
        let err = eval_script(
            &mut state,
            "pour(\"5V\", layer=\"top\", rect=(13.9, 1.0, 14.4, 19.0), clearance=0.25)\n",
            &mut hooks,
        )
        .unwrap_err();
        assert!(err.msg.contains("overlaps or violates"), "got: {}", err.msg);

        // Full-board pour on a layer that already has bounded different-net pours must hard-error!
        let err2 = eval_script(&mut state, "pour(\"5V\", layer=\"top\")\n", &mut hooks).unwrap_err();
        assert!(err2.msg.contains("already has a full-board pour"), "got: {}", err2.msg);

        // V-score panelize DSL
        eval_script(
            &mut state,
            "panelize(cols=3, rows=2, rail=5.0, style=\"vscore\")\n",
            &mut hooks,
        )
        .unwrap();
        let pv = state.panel.unwrap();
        assert_eq!(pv.cols, 3);
        assert_eq!(pv.rows, 2);
        assert_eq!(pv.gap_nm, 0);
        assert_eq!(pv.style, PanelStyle::VScore);
    }

    #[test]
    fn test_negative_count_casts_and_string_concat_oom_guard() {
        let mut hooks = NoopHooks;
        for bad in [
            "board(20, 20)\nU1 = sot23(-3) | at(10, 10)\n",
            "board(20, 20)\nU1 = soic(-8) | at(10, 10)\n",
            "board(20, 20)\nU1 = qfn(-16) | at(10, 10)\n",
            "board(20, 20)\nU1 = dfn(-8) | at(10, 10)\n",
            "board(20, 20)\nU1 = lqfp(-32) | at(10, 10)\n",
            "board(20, 20)\nJ1 = jst_ph(-2) | at(10, 10)\n",
            "board(20, 20)\nJ1 = screw_terminal(-2) | at(10, 10)\n",
            "board(20, 20)\nJ1 = header(-1, 2) | at(10, 10)\n",
            "board(20, 20)\nJ1 = header(1, -2) | at(10, 10)\n",
            "board(20, 20)\nJ1 = jst_sh(-4) | at(10, 10)\n",
            "board(20, 20)\nU1 = qfn(16, pitch=0.5, body=3.0, epad=1.6) | thermal_vias(grid=(-1, 2)) | at(10, 10)\n",
        ] {
            let mut st = BoardState::new();
            assert!(eval_script(&mut st, bad, &mut hooks).is_err(), "must reject: {}", bad);
        }

        // Exponential string doubling bomb must be stopped cleanly at 65_536 bytes
        let mut st = BoardState::new();
        let bomb = r#"
s = "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA"
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
s = s + s
"#;
        let err = eval_script(&mut st, bomb, &mut hooks).unwrap_err();
        assert!(err.msg.contains("65536"), "expected string limit error, got: {}", err.msg);
    }

    #[test]
    fn test_turn2_mutations_validations_and_asymmetric_via_tenting() {
        let mut st = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut st,
            r#"
board(40, 30, rules="jlcpcb_4l", layers=4, stackup="7628")
U1 = res("0603", "10k") | at(10, 15)
R1 = res("0603", "10k") | near(U1.2, gap=1.0, side="east")
net("GND", [U1.1, R1.1])
net("SIG", [U1.2, R1.2])
pour("GND", layer="in1")
route("GND", layer="in1", pts=[(10, 15), via(15, 15, tented_top=false, tented_bottom=true), (20, 15)])
"#,
            &mut hooks,
        )
        .unwrap();

        // Asymmetric via tenting preserved
        assert_eq!(st.vias.len(), 1);
        assert!(!st.vias[0].tented_top);
        assert!(st.vias[0].tented_bottom);

        // 4L -> 2L downgrade rejected while In1 geometry exists
        assert!(eval_script(&mut st, "board(40, 30, rules=\"jlcpcb_2l\")\n", &mut hooks).is_err());

        // Seed materialized pour and teardrop to verify unpour/unroute/remove cleanup
        Arc::make_mut(&mut st.pours).push(tracera_core::CopperPour {
            net: "GND".into(),
            layer: Layer::In1,
            clearance_nm: 250_000,
            shapes: vec![],
            spokes: vec![],
        });
        Arc::make_mut(&mut st.teardrops).push(tracera_core::Teardrop {
            layer: Layer::In1,
            net: "GND".into(),
            poly: [Pt::new(15_000_000, 15_000_000); 5],
        });
        Arc::make_mut(&mut st.teardrops).push(tracera_core::Teardrop {
            layer: Layer::Top,
            net: "SIG".into(),
            poly: [Pt::new(10_000_000, 15_000_000); 5],
        });

        // unpour clears both plane_intents AND materialized pours
        eval_script(&mut st, "unpour(\"GND\", layer=\"in1\")\n", &mut hooks).unwrap();
        assert!(st.plane_intents.is_empty());
        assert!(st.pours.is_empty());

        // unroute clears matching teardrops
        eval_script(&mut st, "unroute(\"GND\", include_locked=true)\n", &mut hooks).unwrap();
        assert_eq!(st.teardrops.len(), 1);
        assert_eq!(st.teardrops[0].net, "SIG");

        // Move U1 dirty, then remove(U1) in same turn -> R1 must resolve before being frozen & SIG teardrop pruned
        eval_script(&mut st, "U1 | at(25, 15)\nremove(U1)\n", &mut hooks).unwrap();
        assert!(st.teardrops.is_empty(), "remove must prune affected teardrops");
        assert!(
            st.components["R1"].pos.x > 25_000_000,
            "R1 must freeze at updated pos near moved U1 (25mm), got {:?}",
            st.components["R1"].pos
        );

        // Validation guards
        for bad in [
            "pour(\"\", layer=\"bottom\")\n",
            "pour(\"GND\", layer=\"bottom\", clearance=0)\n",
            "pour(\"GND\", layer=\"bottom\", spoke_w=-0.1)\n",
            "keepout(0, 5, at=(10, 10))\n",
            "keepout(5, -2, at=(10, 10))\n",
            "board(30, 30) | mount_holes(head_dia=0)\n",
            "board(30, 30) | mount_holes(inset=-1)\n",
            "net(\"A\", [R1.1]) | class(via_drill=0)\n",
            "net(\"A\", [R1.1]) | class(via_dia=-0.5)\n",
            "net(\"A\", [R1.1]) | class(via_drill=0.6, via_dia=0.5)\n",
            "net(\"A\", [R1.1]) | priority(5000000000)\n",
            "X1 = res(\"0603\", \"1k\") | ref(\"\") | at(5, 5)\n",
            "diff_pair(\"P\", \"N\", max_skew=-0.5)\n",
        ] {
            assert!(eval_script(&mut st, bad, &mut hooks).is_err(), "must reject: {}", bad);
        }

        // mount_holes collision-free refdes after remove
        eval_script(&mut st, "board(30, 30) | mount_holes(corners=[\"nw\"])\n", &mut hooks).unwrap();
        let count_before = st.components.len();
        eval_script(&mut st, "board(30, 30) | mount_holes(corners=[\"nw\"])\n", &mut hooks).unwrap();
        assert_eq!(st.components.len(), count_before + 1, "second mount_holes must not overwrite existing refdes");
    }

    #[test]
    fn test_placer_bottom_auto_orient_and_edge_explicit_rot() {
        let mut st = BoardState::new();
        let mut hooks = NoopHooks;
        eval_script(
            &mut st,
            r#"
board(40, 30)
U1 = res("0603", "10k") | at(20, 15)
R_BOT = res("0603", "10k") | side("bottom") | near(U1.2, gap=1.0, side="east")
net("SIG", [U1.2, R_BOT.1])
J_USB = usb_c("16p_m12") | edge("west", inset=0.0) | rot(90)
legalize()
"#,
            &mut hooks,
        )
        .unwrap();

        // On bottom side, R_BOT.1 (pad 0, local -X -> mirrored +X at rot=0) must be rotated 180°
        // so R_BOT.1 faces WEST toward U1.2 (closer to U1.2 than R_BOT.2 is!)
        let u1 = &st.components["U1"];
        let rbot = &st.components["R_BOT"];
        let u1_p2 = u1.pad_world_pos(&u1.pads[1]);
        let rbot_p1 = rbot.pad_world_pos(&rbot.pads[0]);
        let rbot_p2 = rbot.pad_world_pos(&rbot.pads[1]);
        let d1 = tracera_core::dist_sq128(u1_p2, rbot_p1);
        let d2 = tracera_core::dist_sq128(u1_p2, rbot_p2);
        assert!(d1 < d2, "bottom-side auto_orient_passive must put matching pad closer to target (d1={}, d2={})", d1, d2);

        // Explicit rot(90) on edge("west") overhanging usb_c must not be overwritten to 270°
        assert_eq!(st.components["J_USB"].rot_mdeg, 90_000);
    }

    #[test]
    fn test_all_eleven_boards_eval_and_decompile_cleanly() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap()
            .parent()
            .unwrap();
        let boards = [
            "examples/sensor_breakout.trc",
            "examples/usbc_uart_bridge.trc",
            "exercises/ex01_blinky_indicator.trc",
            "exercises/ex02_usbc_ldo_psu.trc",
            "exercises/ex03_qwiic_i2c_eeprom.trc",
            "exercises/ex04_qfn24_mcu_mini.trc",
            "exercises/ex05_usbc_pro_controller.trc",
            "exercises/ex06_4l_mixed_signal.trc",
            "exercises/ex07_4l_industrial_daq_lqfp32.trc",
            "exercises/ex08_2l_motor_driver_24v.trc",
            "exercises/ex09_4l_compact_imu_hub_3313.trc",
        ];
        for rel in boards {
            let src = std::fs::read_to_string(root.join(rel)).unwrap();
            let mut st = BoardState::new();
            let mut hooks = NoopHooks;
            eval_script(&mut st, &src, &mut hooks)
                .unwrap_or_else(|e| panic!("failed to eval {}: {}", rel, e));
            let dec = tracera_fp::decompile_board_to_trc(&st);
            let mut st2 = BoardState::new();
            eval_script(&mut st2, &dec, &mut hooks)
                .unwrap_or_else(|e| panic!("failed to re-eval decompiled {}: {}\n{}", rel, e, dec));
            assert_eq!(
                st.outline.as_ref().unwrap().layer_count,
                st2.outline.as_ref().unwrap().layer_count,
                "layer_count round-trip mismatch on {}",
                rel
            );
            assert_eq!(
                st.outline.as_ref().unwrap().stackup,
                st2.outline.as_ref().unwrap().stackup,
                "stackup round-trip mismatch on {}",
                rel
            );
        }
    }
}
