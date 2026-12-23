//! Deterministic step-by-step design trace recorder (`--trace`, `--trace-dir`, WASM `tracera_trace_json`).
//!
//! Lives outside [`BoardState`] so recording never affects board equality, Arc-CoW snapshots,
//! undo/rollback, or non-traced output bytes. All coordinates use exact integer nanometers (`i64`)
//! and angles use exact integer millidegrees (`i32`), reusing `board_ir_v1` serializers from
//! [`crate::ir_json`].

use std::collections::{BTreeMap, BTreeSet};

use crate::board::{BoardOutline, BoardState, Component, CopperPour, Layer, Net, TrackSegment, Via};
use crate::geom_exact::Pt;
use crate::ir_json::{
    board_to_ir_json_string, build_pad_to_net, write_component_fields, write_net_fields,
    write_outline, write_pour_shapes, write_pour_spokes, write_track, write_via, Jw,
};
use crate::json::write_json_str;
use crate::verify::{DrcViolation, VerifyReport};

/// Maximum events per eval before emitting `{"t":"cut"}` and skipping further `pass`/`rip`/`route` events.
pub const MAX_TRACE_EVENTS: usize = 200_000;
/// Maximum serialized bytes per eval (64 MiB) before emitting `{"t":"cut"}`.
pub const MAX_TRACE_BYTES: usize = 64 * 1024 * 1024;

/// Reason a component moved or rotated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MoveWhy {
    Place,
    EdgeClamp,
    Keepout,
    Legalize,
    Optimize,
}

impl MoveWhy {
    pub fn as_str(self) -> &'static str {
        match self {
            MoveWhy::Place => "place",
            MoveWhy::EdgeClamp => "edge_clamp",
            MoveWhy::Keepout => "keepout",
            MoveWhy::Legalize => "legalize",
            MoveWhy::Optimize => "optimize",
        }
    }
}

/// Reason a net was ripped up during routing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RipWhy {
    Conflict,
    Failed,
    Replaced,
}

impl RipWhy {
    pub fn as_str(self) -> &'static str {
        match self {
            RipWhy::Conflict => "conflict",
            RipWhy::Failed => "failed",
            RipWhy::Replaced => "replaced",
        }
    }
}

/// Stateful, bounded, deterministic trace recorder passed alongside `BoardState`.
#[derive(Debug, Clone)]
pub struct TraceRecorder {
    next_n: u64,
    rev: u64,
    current_line: Option<usize>,
    max_events: usize,
    max_bytes: usize,
    eval_events: usize,
    eval_bytes: usize,
    cut: bool,
    in_revision: bool,
    events: Vec<String>,
    // Mirror of last-emitted board state so multi-turn sessions emit deltas only
    // and final sync guarantees replay parity with `end.board`.
    emitted_outline: Option<BoardOutline>,
    emitted_parts: BTreeMap<String, Component>,
    emitted_nets: BTreeMap<String, Net>,
    emitted_commits: BTreeMap<String, (Vec<TrackSegment>, Vec<Via>)>,
    emitted_pours: BTreeMap<(Layer, String, i64), CopperPour>,
}

impl Default for TraceRecorder {
    fn default() -> Self {
        Self::new()
    }
}

impl TraceRecorder {
    pub fn new() -> Self {
        Self::with_limits(MAX_TRACE_EVENTS, MAX_TRACE_BYTES)
    }

    pub fn with_limits(max_events: usize, max_bytes: usize) -> Self {
        Self {
            next_n: 0,
            rev: 0,
            current_line: None,
            max_events,
            max_bytes,
            eval_events: 0,
            eval_bytes: 0,
            cut: false,
            in_revision: false,
            events: Vec::new(),
            emitted_outline: None,
            emitted_parts: BTreeMap::new(),
            emitted_nets: BTreeMap::new(),
            emitted_commits: BTreeMap::new(),
            emitted_pours: BTreeMap::new(),
        }
    }

    /// Current revision number (increments on each `begin`).
    pub fn rev(&self) -> u64 {
        self.rev
    }

    /// Number of events currently buffered.
    pub fn len(&self) -> usize {
        self.events.len()
    }

    pub fn is_empty(&self) -> bool {
        self.events.is_empty()
    }

    /// Whether the current eval hit the event/byte cap and emitted `{"t":"cut"}`.
    pub fn is_cut(&self) -> bool {
        self.cut
    }

    /// Whether a `begin` event is currently open without a matching `end`.
    pub fn in_revision(&self) -> bool {
        self.in_revision
    }

    /// Set the active DSL source line (1-indexed; `None` clears it).
    pub fn set_line(&mut self, line: Option<usize>) {
        self.current_line = line.filter(|&l| l > 0);
    }

    pub fn current_line(&self) -> Option<usize> {
        self.current_line
    }

    /// Return all buffered events as newline-delimited JSON (JSONL).
    #[inline(never)]
    pub fn to_jsonl(&self) -> String {
        let total: usize = self.events.iter().map(|s| s.len() + 1).sum();
        let mut out = String::with_capacity(total);
        for line in &self.events {
            out.push_str(line);
            out.push('\n');
        }
        out
    }

    /// Drain all currently buffered events as JSONL (keeping `next_n`, `rev`, and emitted mirror
    /// intact for subsequent calls in the same MCP session).
    #[inline(never)]
    pub fn drain_jsonl(&mut self) -> String {
        let out = self.to_jsonl();
        self.events.clear();
        out
    }

    /// Return all buffered events as a single JSON array (`[...]`) for WASM `tracera_trace_json`.
    #[inline(never)]
    pub fn to_json_array_string(&self) -> String {
        let total: usize = self.events.iter().map(|s| s.len() + 1).sum::<usize>() + 2;
        let mut out = String::with_capacity(total);
        out.push('[');
        for (i, line) in self.events.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push_str(line);
        }
        out.push(']');
        out
    }

    fn alloc_n(&mut self) -> u64 {
        let n = self.next_n;
        self.next_n = self.next_n.saturating_add(1);
        n
    }

    #[inline(never)]
    fn start_event(&mut self, t: &str, include_line: bool) -> Jw {
        let n = self.alloc_n();
        let mut w = Jw(String::with_capacity(128));
        w.raw("{");
        w.kv_i64(false, "n", n as i64);
        w.kv_str(true, "t", t);
        if include_line {
            if let Some(line) = self.current_line {
                w.kv_i64(true, "line", line as i64);
            }
        }
        w
    }

    #[inline(never)]
    fn push_event(&mut self, mut w: Jw) {
        w.raw("}");
        self.eval_events += 1;
        self.eval_bytes += w.0.len() + 1;
        self.events.push(w.0);
    }

    /// Check event/byte limits before emitting a droppable routing-search event (`pass`/`rip`/`route`/`unrouted`).
    /// Emits `{"n":...,"t":"cut"}` once when the limit is reached and returns `false` thereafter.
    #[inline(never)]
    fn allow_droppable(&mut self) -> bool {
        if self.cut {
            return false;
        }
        if self.eval_events >= self.max_events || self.eval_bytes >= self.max_bytes {
            self.cut = true;
            let w = self.start_event("cut", false);
            self.push_event(w);
            return false;
        }
        true
    }

    /// Start a new eval / transaction revision.
    #[inline(never)]
    pub fn emit_begin(&mut self, source: &str) {
        self.rev = self.rev.saturating_add(1);
        self.eval_events = 0;
        self.eval_bytes = 0;
        self.cut = false;
        self.in_revision = true;
        self.current_line = None;
        let rev = self.rev;
        let mut w = self.start_event("begin", false);
        w.kv_i64(true, "v", 1);
        w.kv_i64(true, "rev", rev as i64);
        w.kv_str(true, "source", source);
        self.push_event(w);
    }

    /// Emit `board` when the board outline/layers/thickness/cutouts are created or changed.
    #[inline(never)]
    pub fn emit_board(&mut self, state: &BoardState) {
        let Some(outline) = state.outline.as_deref() else {
            return;
        };
        if self.emitted_outline.as_ref() == Some(outline) {
            return;
        }
        self.emitted_outline = Some(outline.clone());
        let mut w = self.start_event("board", true);
        w.key(true, "outline");
        write_outline(&mut w, state);
        w.kv_i64(true, "layers", outline.layer_count as i64);
        w.kv_i64(true, "thickness_nm", outline.thickness_nm);
        w.key(true, "holes");
        w.raw("[");
        for (i, c) in outline.cutouts.iter().enumerate() {
            w.sep(i);
            w.pts(c);
        }
        w.raw("]");
        self.push_event(w);
    }

    /// Emit `board` clear event (`outline: null`) when a previously emitted board outline is removed
    /// (e.g. Turn-1 runtime error rollback or `tx(reset)`).
    #[inline(never)]
    fn emit_board_cleared(&mut self) {
        let mut w = self.start_event("board", true);
        w.raw(",\"outline\":null,\"layers\":0,\"thickness_nm\":0,\"holes\":[]");
        self.push_event(w);
        self.emitted_outline = None;
    }

    /// Emit `part` with full `board_ir_v1` Component fields when a part appears or structurally changes.
    #[inline(never)]
    pub fn emit_part(&mut self, c: &Component, state: &BoardState) {
        if self.emitted_parts.get(&c.refdes) == Some(c) {
            return;
        }
        self.emitted_parts.insert(c.refdes.clone(), c.clone());
        let pad_to_net = build_pad_to_net(state);
        let mut w = self.start_event("part", true);
        write_component_fields(&mut w, true, c, &pad_to_net);
        self.push_event(w);
    }

    /// Emit `move` when a part's position or rotation changes.
    #[inline(never)]
    pub fn emit_move(
        &mut self,
        refdes: &str,
        from: Pt,
        to: Pt,
        rot_from: i32,
        rot_to: i32,
        why: MoveWhy,
    ) {
        if from == to && rot_from == rot_to {
            return;
        }
        if let Some(prev) = self.emitted_parts.get_mut(refdes) {
            prev.pos = to;
            prev.rot_mdeg = rot_to;
        }
        let mut w = self.start_event("move", true);
        w.kv_str(true, "ref", refdes);
        w.kv_pt(true, "from", from);
        w.kv_pt(true, "to", to);
        w.kv_i64(true, "rot_from", rot_from as i64);
        w.kv_i64(true, "rot_to", rot_to as i64);
        w.kv_str(true, "why", why.as_str());
        self.push_event(w);
    }

    /// Emit `gone` when a part is removed.
    #[inline(never)]
    pub fn emit_gone(&mut self, refdes: &str) {
        self.emitted_parts.remove(refdes);
        let mut w = self.start_event("gone", true);
        w.kv_str(true, "ref", refdes);
        self.push_event(w);
    }

    /// Emit `net` when a net is created or changed.
    #[inline(never)]
    pub fn emit_net(&mut self, net: &Net) {
        if self.emitted_nets.get(&net.name) == Some(net) {
            return;
        }
        self.emitted_nets.insert(net.name.clone(), net.clone());
        let mut w = self.start_event("net", true);
        write_net_fields(&mut w, true, net);
        self.push_event(w);
    }

    /// Emit `pass` when a routing iteration begins.
    #[inline(never)]
    pub fn emit_pass(&mut self, phase: u8, iter: u32, nets: &[&str]) {
        if !self.allow_droppable() {
            return;
        }
        let mut w = self.start_event("pass", true);
        w.kv_i64(true, "phase", phase as i64);
        w.kv_i64(true, "iter", iter as i64);
        w.key(true, "nets");
        w.raw("[");
        for (i, n) in nets.iter().enumerate() {
            w.sep(i);
            write_json_str(n, &mut w.0);
        }
        w.raw("]");
        self.push_event(w);
    }

    /// Emit `rip` when a net is ripped up during routing.
    #[inline(never)]
    pub fn emit_rip(&mut self, net: &str, iter: u32, why: RipWhy) {
        if !self.allow_droppable() {
            return;
        }
        let mut w = self.start_event("rip", true);
        w.kv_str(true, "net", net);
        w.kv_i64(true, "iter", iter as i64);
        w.kv_str(true, "why", why.as_str());
        self.push_event(w);
    }

    /// Emit `route` for an attempted route of a net (including tries later ripped up or replaced).
    #[inline(never)]
    pub fn emit_route(
        &mut self,
        net: &str,
        iter: u32,
        tracks: &[TrackSegment],
        vias: &[Via],
        ok: bool,
    ) {
        if !self.allow_droppable() {
            return;
        }
        let mut w = self.start_event("route", true);
        w.kv_str(true, "net", net);
        w.kv_i64(true, "iter", iter as i64);
        w.key(true, "tracks");
        w.raw("[");
        for (i, t) in tracks.iter().enumerate() {
            w.sep(i);
            write_track(&mut w, t);
        }
        w.raw("]");
        w.key(true, "vias");
        w.raw("[");
        for (i, v) in vias.iter().enumerate() {
            w.sep(i);
            write_via(&mut w, v);
        }
        w.raw("]");
        w.kv_bool(true, "ok", ok);
        self.push_event(w);
    }

    /// Emit `commit` with a net's final copper (tracks + vias) after smoothing, meandering, teardrops, and heal.
    /// Always emitted even after `cut`.
    #[inline(never)]
    pub fn emit_commit(&mut self, net: &str, tracks: &[TrackSegment], vias: &[Via]) {
        let entry = (tracks.to_vec(), vias.to_vec());
        if self.emitted_commits.get(net) == Some(&entry) {
            return;
        }
        if tracks.is_empty() && vias.is_empty() {
            self.emitted_commits.remove(net);
        } else {
            self.emitted_commits.insert(net.to_string(), entry);
        }
        let mut w = self.start_event("commit", true);
        w.kv_str(true, "net", net);
        w.key(true, "tracks");
        w.raw("[");
        for (i, t) in tracks.iter().enumerate() {
            w.sep(i);
            write_track(&mut w, t);
        }
        w.raw("]");
        w.key(true, "vias");
        w.raw("[");
        for (i, v) in vias.iter().enumerate() {
            w.sep(i);
            write_via(&mut w, v);
        }
        w.raw("]");
        self.push_event(w);
    }

    /// Emit `unrouted` for an unrouted airwire connection that was given up.
    #[inline(never)]
    pub fn emit_unrouted(&mut self, net: &str, from: Pt, to: Pt) {
        if !self.allow_droppable() {
            return;
        }
        let mut w = self.start_event("unrouted", true);
        w.kv_str(true, "net", net);
        w.kv_pt(true, "from", from);
        w.kv_pt(true, "to", to);
        self.push_event(w);
    }

    /// Emit `pour` with polygons (with holes) and thermal spokes. Always emitted even after `cut`.
    #[inline(never)]
    pub fn emit_pour(&mut self, pour: &CopperPour) {
        let key = (pour.layer, pour.net.clone(), pour.clearance_nm);
        if self.emitted_pours.get(&key) == Some(pour) {
            return;
        }
        if pour.shapes.is_empty() && pour.spokes.is_empty() {
            if self.emitted_pours.remove(&key).is_none() {
                return;
            }
        } else {
            self.emitted_pours.insert(key, pour.clone());
        }
        let mut w = self.start_event("pour", true);
        w.kv_str(true, "layer", pour.layer.as_str());
        w.kv_str(true, "net", &pour.net);
        w.kv_i64(true, "clearance_nm", pour.clearance_nm);
        w.key(true, "polygons");
        write_pour_shapes(&mut w, &pour.shapes);
        w.key(true, "spokes");
        write_pour_spokes(&mut w, &pour.spokes);
        self.push_event(w);
    }

    /// Emit an empty `pour` clearing a previously emitted `(layer, net, clearance_nm)` pour.
    #[inline(never)]
    fn emit_pour_cleared(&mut self, layer: Layer, net: &str, clearance_nm: i64) {
        self.emitted_pours
            .remove(&(layer, net.to_string(), clearance_nm));
        let mut w = self.start_event("pour", true);
        w.kv_str(true, "layer", layer.as_str());
        w.kv_str(true, "net", net);
        w.kv_i64(true, "clearance_nm", clearance_nm);
        w.raw(",\"polygons\":[],\"spokes\":[]");
        self.push_event(w);
    }

    /// Emit `check` with all ERC, DRC, and lint findings (exact nm positions). Always emitted even after `cut`.
    #[inline(never)]
    pub fn emit_check(&mut self, report: &VerifyReport) {
        let mut w = self.start_event("check", false);
        w.key(true, "erc");
        write_violations(&mut w, &report.erc_errors);
        w.key(true, "drc");
        write_violations(&mut w, &report.drc_errors);
        w.key(true, "lint");
        write_violations(&mut w, &report.lint_warnings);
        self.push_event(w);
    }

    /// Emit `end` — always the final event of an eval or tx (including after errors). Always emitted even after `cut`.
    #[inline(never)]
    pub fn emit_end(&mut self, ok: bool, error: Option<&str>, ms: u64, state: &BoardState) {
        self.current_line = None;
        self.in_revision = false;
        let board_json = board_to_ir_json_string(state, false);
        let mut w = self.start_event("end", false);
        w.kv_bool(true, "ok", ok);
        w.kv_opt_str(true, "error", error);
        w.kv_i64(true, "ms", ms as i64);
        w.key(true, "board");
        w.raw(&board_json);
        self.push_event(w);
    }

    /// Synchronize any state differences between the recorder's last-emitted mirror and `state`
    /// (covering manual tracks/vias, stitch vias, Turn-2 edits, `import_kicad`, `tx(undo)`, and `tx(reset)`).
    ///
    /// Guarantees that replaying `part`, `move`, `gone`, `commit`, and `pour` reproduces `end.board`
    /// identically without re-emitting unchanged items from earlier revisions.
    #[inline(never)]
    pub fn sync_final_state(&mut self, state: &BoardState) {
        let saved_line = self.current_line;
        self.current_line = None;

        // 1. Board outline
        if state.outline.is_some() {
            self.emit_board(state);
        } else if self.emitted_outline.is_some() {
            self.emit_board_cleared();
        }

        // 2. Removed components -> `gone`
        let removed_refs: Vec<String> = self
            .emitted_parts
            .keys()
            .filter(|r| !state.components.contains_key(*r))
            .cloned()
            .collect();
        for r in removed_refs {
            self.emit_gone(&r);
        }

        // 3. Added, structurally changed, or moved components -> `part` or `move`
        for (refdes, comp) in state.components.iter() {
            match self.emitted_parts.get(refdes).cloned() {
                None => self.emit_part(comp, state),
                Some(prev) => {
                    if prev == *comp {
                        continue;
                    }
                    let mut prev_moved = prev.clone();
                    prev_moved.pos = comp.pos;
                    prev_moved.rot_mdeg = comp.rot_mdeg;
                    if prev_moved == *comp {
                        self.emit_move(
                            refdes,
                            prev.pos,
                            comp.pos,
                            prev.rot_mdeg,
                            comp.rot_mdeg,
                            MoveWhy::Place,
                        );
                    } else {
                        self.emit_part(comp, state);
                    }
                }
            }
        }

        // 4. Added or modified nets -> `net`
        let removed_nets: Vec<String> = self
            .emitted_nets
            .keys()
            .filter(|n| !state.nets.contains_key(*n))
            .cloned()
            .collect();
        for rn in removed_nets {
            self.emitted_nets.remove(&rn);
        }
        for net in state.nets.values() {
            self.emit_net(net);
        }

        // 5. Final per-net tracks & vias -> `commit` (only for nets that changed!)
        let mut by_net: BTreeMap<String, (Vec<TrackSegment>, Vec<Via>)> = BTreeMap::new();
        for t in state.tracks.iter() {
            by_net.entry(t.net.clone()).or_default().0.push(t.clone());
        }
        for v in state.vias.iter() {
            by_net.entry(v.net.clone()).or_default().1.push(v.clone());
        }
        let mut all_commit_nets: BTreeSet<String> = self.emitted_commits.keys().cloned().collect();
        all_commit_nets.extend(by_net.keys().cloned());
        for net in all_commit_nets {
            match by_net.get(&net) {
                Some((trks, vias)) => self.emit_commit(&net, trks, vias),
                None => self.emit_commit(&net, &[], &[]),
            }
        }

        // 6. Final pours -> `pour` (only for (layer, net, clearance_nm) pours that changed or were cleared!)
        let mut cur_pours: BTreeMap<(Layer, String, i64), CopperPour> = BTreeMap::new();
        for p in state.pours.iter() {
            let key = (p.layer, p.net.clone(), p.clearance_nm);
            match cur_pours.get_mut(&key) {
                Some(existing) => {
                    existing.shapes.extend(p.shapes.iter().cloned());
                    existing.spokes.extend(p.spokes.iter().cloned());
                }
                None => {
                    cur_pours.insert(key, p.clone());
                }
            }
        }
        let cleared_pours: Vec<(Layer, String, i64)> = self
            .emitted_pours
            .keys()
            .filter(|k| !cur_pours.contains_key(*k))
            .cloned()
            .collect();
        for (layer, net, clearance_nm) in cleared_pours {
            self.emit_pour_cleared(layer, &net, clearance_nm);
        }
        for p in cur_pours.values() {
            self.emit_pour(p);
        }

        self.current_line = saved_line;
    }
}

#[inline(never)]
fn write_violations(w: &mut Jw, viols: &[DrcViolation]) {
    w.raw("[");
    for (i, v) in viols.iter().enumerate() {
        w.sep(i);
        w.raw("{");
        w.kv_str(false, "severity", v.severity.as_str());
        w.kv_str(true, "kind", v.kind.as_str());
        w.kv_str(true, "message", &v.message);
        w.kv_opt_str(true, "layer", v.layer.map(|l| l.as_str()));
        w.key(true, "pos");
        match v.pos {
            Some(p) => w.pt(p),
            None => w.raw("null"),
        }
        w.kv_opt_str(true, "refdes", v.refdes.as_deref());
        w.kv_opt_str(true, "pad_id", v.pad_id.as_deref());
        w.kv_opt_str(true, "net", v.net.as_deref());
        w.kv_opt_str(true, "hint", v.hint.as_deref());
        w.raw("}");
    }
    w.raw("]");
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::BoardState;
    use crate::json::parse_json;

    #[test]
    fn test_trace_cut_cap_suppresses_route_rip_but_keeps_commit_pour_check_end() {
        let mut tr = TraceRecorder::with_limits(4, 64 * 1024);
        tr.emit_begin("board(20, 15)");
        tr.set_line(Some(1));
        for i in 1..=10 {
            tr.emit_pass(1, i, &["SIG"]);
            tr.emit_rip("SIG", i, RipWhy::Conflict);
            tr.emit_route("SIG", i, &[], &[], false);
        }
        assert!(tr.is_cut(), "recorder must trigger cut when max_events hit");
        let st = BoardState::new();
        tr.emit_commit("SIG", &[], &[]);
        tr.emit_pour(&CopperPour {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000,
            shapes: vec![crate::board::PourShape {
                outer: vec![
                    Pt::new(0, 0),
                    Pt::new(1_000_000, 0),
                    Pt::new(1_000_000, 1_000_000),
                ],
                holes: Vec::new(),
            }],
            spokes: Vec::new(),
        });
        tr.emit_check(&VerifyReport::default());
        tr.emit_end(true, None, 1, &st);

        let jsonl = tr.to_jsonl();
        let types: Vec<String> = jsonl
            .lines()
            .map(|l| {
                let j = parse_json(l).expect("valid JSON line");
                j.get("t").unwrap().as_str().unwrap().to_string()
            })
            .collect();
        assert_eq!(types.first().map(|s| s.as_str()), Some("begin"));
        assert_eq!(types.iter().filter(|t| *t == "cut").count(), 1);
        assert!(types.contains(&"pour".to_string()));
        assert!(types.contains(&"check".to_string()));
        assert_eq!(types.last().map(|s| s.as_str()), Some("end"));
        // Verify monotonically increasing n from 0
        for (idx, line) in jsonl.lines().enumerate() {
            let j = parse_json(line).unwrap();
            assert_eq!(j.get("n").unwrap().as_i64().unwrap(), idx as i64);
        }
    }

    #[test]
    fn test_sync_final_state_emits_board_clear_on_outline_removal() {
        use std::sync::Arc;
        let mut tr = TraceRecorder::new();
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(20_000_000, 15_000_000, 1_600_000, 1)));

        tr.emit_begin("board(20, 15)");
        tr.emit_board(&st);
        tr.emit_end(true, None, 1, &st);
        let _ = tr.drain_jsonl();

        // Simulate Turn-1 rollback or tx(reset) where outline becomes None
        let empty = BoardState::new();
        tr.emit_begin("tx:reset");
        tr.sync_final_state(&empty);
        tr.emit_end(true, None, 0, &empty);
        let reset_jsonl = tr.drain_jsonl();

        let evs: Vec<_> = reset_jsonl
            .lines()
            .map(|l| parse_json(l).expect("valid json"))
            .collect();
        let board_ev = evs
            .iter()
            .find(|e| e.get("t").and_then(|v| v.as_str()) == Some("board"))
            .expect("expected board clear event on outline removal");
        assert_eq!(board_ev.get("outline"), Some(&crate::json::Json::Null));
        assert_eq!(board_ev.get("layers").unwrap().as_i64(), Some(0));
        assert_eq!(board_ev.get("thickness_nm").unwrap().as_i64(), Some(0));
        assert_eq!(board_ev.get("holes").unwrap().as_arr().unwrap().len(), 0);

        // Calling sync_final_state again on empty state must NOT re-emit board clear
        tr.emit_begin("tx:reset");
        tr.sync_final_state(&empty);
        tr.emit_end(true, None, 0, &empty);
        let second_jsonl = tr.drain_jsonl();
        assert!(
            !second_jsonl.contains("\"t\":\"board\""),
            "must not double-emit board clear: {}",
            second_jsonl
        );
    }

    #[test]
    fn test_split_pours_different_clearances_and_no_double_empty_pour() {
        use std::sync::Arc;
        use crate::board::PourShape;

        let shape_a = PourShape {
            outer: vec![
                Pt::new(0, 0),
                Pt::new(5_000_000, 0),
                Pt::new(5_000_000, 5_000_000),
            ],
            holes: Vec::new(),
        };
        let shape_b = PourShape {
            outer: vec![
                Pt::new(10_000_000, 0),
                Pt::new(15_000_000, 0),
                Pt::new(15_000_000, 5_000_000),
            ],
            holes: Vec::new(),
        };
        let p_200 = CopperPour {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 200_000,
            shapes: vec![shape_a],
            spokes: Vec::new(),
        };
        let p_500 = CopperPour {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 500_000,
            shapes: vec![shape_b],
            spokes: Vec::new(),
        };
        let p_empty = CopperPour {
            net: "VCC".into(),
            layer: Layer::Top,
            clearance_nm: 250_000,
            shapes: Vec::new(),
            spokes: Vec::new(),
        };

        let mut st = BoardState::new();
        st.pours = Arc::new(vec![p_200.clone(), p_500.clone(), p_empty.clone()]);

        let mut tr = TraceRecorder::new();
        tr.emit_begin("pours");
        // Emitting an empty pour that was never previously emitted should be skipped
        tr.emit_pour(&p_empty);
        tr.sync_final_state(&st);
        tr.emit_end(true, None, 1, &st);

        let evs: Vec<_> = tr
            .drain_jsonl()
            .lines()
            .map(|l| parse_json(l).unwrap())
            .collect();
        let pour_evs: Vec<_> = evs
            .iter()
            .filter(|e| e.get("t").and_then(|v| v.as_str()) == Some("pour"))
            .collect();
        // Both distinct clearances on (Bottom, GND) are preserved; empty VCC pour is not emitted
        assert_eq!(pour_evs.len(), 2, "expected 2 pour events, got {:?}", pour_evs);
        let clearances: Vec<i64> = pour_evs
            .iter()
            .map(|e| e.get("clearance_nm").unwrap().as_i64().unwrap())
            .collect();
        assert_eq!(clearances, vec![200_000, 500_000]);

        // Clearing p_500 only emits a single clear event for clearance 500_000 (not 200_000)
        // and subsequent sync_final_state does not double-emit the clear
        let p_500_empty = CopperPour {
            shapes: Vec::new(),
            spokes: Vec::new(),
            ..p_500.clone()
        };
        st.pours = Arc::new(vec![p_200.clone(), p_500_empty.clone()]);
        tr.emit_begin("clear_500");
        tr.emit_pour(&p_500_empty);
        tr.sync_final_state(&st);
        tr.emit_end(true, None, 1, &st);
        let evs2: Vec<_> = tr
            .drain_jsonl()
            .lines()
            .map(|l| parse_json(l).unwrap())
            .collect();
        let pour_evs2: Vec<_> = evs2
            .iter()
            .filter(|e| e.get("t").and_then(|v| v.as_str()) == Some("pour"))
            .collect();
        assert_eq!(
            pour_evs2.len(),
            1,
            "empty pour clear must be emitted exactly once: {:?}",
            pour_evs2
        );
        assert_eq!(
            pour_evs2[0].get("clearance_nm").unwrap().as_i64(),
            Some(500_000)
        );
        assert_eq!(
            pour_evs2[0].get("polygons").unwrap().as_arr().unwrap().len(),
            0
        );
    }
}
