//! Canonical exact-integer `board_ir_v1` JSON bridge for Tier 2/3 plugins (`v2.0`).
//!
//! All spatial coordinates are serialized/parsed in exact integer nanometers (`i64`)
//! and rotations in exact integer millidegrees (`i32`) for deterministic cross-language interop.

use std::collections::{BTreeMap, BTreeSet};

use crate::board::{
    validate_model3d_path, BoardState, Component, CopperOrigin, HoleType, KeepoutLayers,
    KeepoutShape, Layer, LocalThermalVia, Model3dRef, MountType, Pad, PadShape, PanelConfig,
    PinType, SilkPrimitive, Via,
};
use crate::geom_exact::{norm_mdeg, Pt, RectNm};
use crate::guardrails::{CoreError, MAX_COORD_NM, MAX_THERMAL_VIAS_PER_PART};
use crate::json::{parse_json_with_limit, write_i64, write_json_str, Json};
use crate::panel::expand_panel;
use crate::verify::{DrcViolation, Severity, ViolationKind};

const MAX_SPEC_PADS: usize = 1_024;
const MAX_SPEC_SILK: usize = 512;
const MAX_SPEC_PIN_ALIASES: usize = 512;
const MAX_SPEC_STR_CHARS: usize = 128;
const MAX_DIM_NM: i64 = 200_000_000; // 200 mm
const MAX_VIOLATION_TEXT_CHARS: usize = 256;

// ---------------------------------------------------------------------------
// Zero-Allocation Streaming JSON Writer
// ---------------------------------------------------------------------------

pub(crate) struct Jw(pub(crate) String);

impl Jw {
    #[inline(never)]
    pub(crate) fn raw(&mut self, s: &str) {
        self.0.push_str(s);
    }

    #[inline(never)]
    pub(crate) fn sep(&mut self, i: usize) {
        if i > 0 {
            self.0.push(',');
        }
    }

    #[inline(never)]
    pub(crate) fn key(&mut self, comma: bool, k: &str) {
        if comma {
            self.0.push(',');
        }
        self.0.push('"');
        self.0.push_str(k);
        self.0.push_str("\":");
    }

    #[inline(never)]
    pub(crate) fn kv_i64(&mut self, comma: bool, k: &str, v: i64) {
        self.key(comma, k);
        write_i64(&mut self.0, v);
    }

    #[inline(never)]
    pub(crate) fn kv_opt_i64(&mut self, comma: bool, k: &str, v: Option<i64>) {
        self.key(comma, k);
        match v {
            Some(n) => write_i64(&mut self.0, n),
            None => self.0.push_str("null"),
        }
    }

    #[inline(never)]
    pub(crate) fn kv_bool(&mut self, comma: bool, k: &str, v: bool) {
        self.key(comma, k);
        self.0.push_str(if v { "true" } else { "false" });
    }

    #[inline(never)]
    pub(crate) fn kv_str(&mut self, comma: bool, k: &str, v: &str) {
        self.key(comma, k);
        write_json_str(v, &mut self.0);
    }

    #[inline(never)]
    pub(crate) fn kv_opt_str(&mut self, comma: bool, k: &str, v: Option<&str>) {
        self.key(comma, k);
        match v {
            Some(s) => write_json_str(s, &mut self.0),
            None => self.0.push_str("null"),
        }
    }

    #[inline(never)]
    pub(crate) fn pt(&mut self, p: Pt) {
        self.0.push('[');
        write_i64(&mut self.0, p.x);
        self.0.push(',');
        write_i64(&mut self.0, p.y);
        self.0.push(']');
    }

    #[inline(never)]
    pub(crate) fn kv_pt(&mut self, comma: bool, k: &str, p: Pt) {
        self.key(comma, k);
        self.pt(p);
    }

    #[inline(never)]
    pub(crate) fn pts(&mut self, pts: &[Pt]) {
        self.0.push('[');
        for (i, &p) in pts.iter().enumerate() {
            if i > 0 {
                self.0.push(',');
            }
            self.pt(p);
        }
        self.0.push(']');
    }

    #[inline(never)]
    pub(crate) fn rect(&mut self, r: RectNm) {
        self.0.push('[');
        write_i64(&mut self.0, r.min_x);
        self.0.push(',');
        write_i64(&mut self.0, r.min_y);
        self.0.push(',');
        write_i64(&mut self.0, r.max_x);
        self.0.push(',');
        write_i64(&mut self.0, r.max_y);
        self.0.push(']');
    }

    #[inline(never)]
    pub(crate) fn kv_rect(&mut self, comma: bool, k: &str, r: RectNm) {
        self.key(comma, k);
        self.rect(r);
    }
}

fn mount_str(m: MountType) -> &'static str {
    match m {
        MountType::Smd => "smd",
        MountType::Tht => "tht",
        MountType::Mech => "mech",
    }
}

fn hole_str(h: HoleType) -> &'static str {
    match h {
        HoleType::None => "none",
        HoleType::Pth => "pth",
        HoleType::Npth => "npth",
    }
}

fn pin_type_str(p: PinType) -> &'static str {
    match p {
        PinType::Passive => "passive",
        PinType::In => "in",
        PinType::Out => "out",
        PinType::Bidir => "bidir",
        PinType::PwrIn => "pwr_in",
        PinType::PwrOut => "pwr_out",
        PinType::Nc => "nc",
    }
}

fn keepout_layers_str(kl: KeepoutLayers) -> &'static str {
    match kl {
        KeepoutLayers::Top => "top",
        KeepoutLayers::In1 => "in1",
        KeepoutLayers::In2 => "in2",
        KeepoutLayers::In3 => "in3",
        KeepoutLayers::In4 => "in4",
        KeepoutLayers::In5 => "in5",
        KeepoutLayers::In6 => "in6",
        KeepoutLayers::Bottom => "bottom",
        KeepoutLayers::Both => "both",
        KeepoutLayers::Mask(_) => "mask",
    }
}

#[inline(never)]
fn write_origin(w: &mut Jw, o: &CopperOrigin) {
    match o {
        CopperOrigin::Manual(_) => write_json_str("manual", &mut w.0),
        CopperOrigin::Auto => write_json_str("auto", &mut w.0),
        CopperOrigin::Thermal(r) => {
            let tag = format!("thermal:{}", r);
            write_json_str(&tag, &mut w.0);
        }
        CopperOrigin::Stitch => write_json_str("stitch", &mut w.0),
        CopperOrigin::Plugin => write_json_str("plugin", &mut w.0),
    }
}

#[inline(never)]
pub(crate) fn write_outline(w: &mut Jw, state: &BoardState) {
    let Some(o) = state.outline.as_ref() else {
        w.raw("null");
        return;
    };
    w.raw("{");
    w.kv_i64(false, "width_nm", o.width_nm);
    w.kv_i64(true, "height_nm", o.height_nm);
    w.kv_i64(true, "corner_radius_nm", o.corner_radius_nm);
    w.kv_i64(true, "thickness_nm", o.thickness_nm);
    w.kv_i64(true, "copper_oz", o.copper_oz as i64);
    w.kv_i64(true, "layer_count", o.layer_count as i64);
    w.kv_str(true, "stackup", o.stackup.as_str());
    w.key(true, "dielectrics");
    w.raw("[");
    for (i, d) in o.stackup.dielectrics().iter().enumerate() {
        w.sep(i);
        w.raw("{");
        w.kv_i64(false, "thickness_nm", d.thickness_nm);
        w.kv_i64(true, "er_x100", d.er_x100 as i64);
        w.kv_bool(true, "is_core", d.is_core);
        w.raw("}");
    }
    w.raw("]");
    w.key(true, "outer");
    w.pts(&o.outer);
    w.key(true, "cutouts");
    w.raw("[");
    for (i, c) in o.cutouts.iter().enumerate() {
        w.sep(i);
        w.pts(c);
    }
    w.raw("]");
    w.key(true, "vscore_lines");
    w.raw("[");
    for (i, &(a, b)) in o.vscore_lines.iter().enumerate() {
        w.sep(i);
        w.raw("[");
        w.pt(a);
        w.raw(",");
        w.pt(b);
        w.raw("]");
    }
    w.raw("]}");
}

#[inline(never)]
fn write_rules(w: &mut Jw, state: &BoardState) {
    let r = &state.rules;
    w.raw("{");
    w.kv_str(false, "name", &r.name);
    w.kv_i64(true, "min_trace_nm", r.min_trace_nm);
    w.kv_i64(true, "min_clearance_nm", r.min_clearance_nm);
    w.kv_i64(true, "min_via_drill_nm", r.min_via_drill_nm);
    w.kv_i64(true, "min_via_od_nm", r.min_via_od_nm);
    w.kv_i64(true, "min_via_annular_nm", r.min_via_annular_nm);
    w.kv_i64(true, "min_tht_annular_nm", r.min_tht_annular_nm);
    w.kv_i64(true, "min_pth_to_copper_nm", r.min_pth_to_copper_nm);
    w.kv_i64(true, "min_npth_to_copper_nm", r.min_npth_to_copper_nm);
    w.kv_i64(
        true,
        "min_drill_to_drill_diff_nm",
        r.min_drill_to_drill_diff_nm,
    );
    w.kv_i64(
        true,
        "min_drill_to_drill_same_nm",
        r.min_drill_to_drill_same_nm,
    );
    w.kv_i64(true, "min_copper_to_edge_nm", r.min_copper_to_edge_nm);
    w.kv_i64(true, "min_mask_bridge_nm", r.min_mask_bridge_nm);
    w.kv_i64(true, "warn_mask_bridge_nm", r.warn_mask_bridge_nm);
    w.kv_i64(true, "mask_expansion_nm", r.mask_expansion_nm);
    w.kv_i64(true, "min_pour_width_nm", r.min_pour_width_nm);
    w.kv_i64(true, "min_slot_width_nm", r.min_slot_width_nm);
    w.kv_i64(true, "min_cutout_width_nm", r.min_cutout_width_nm);
    w.kv_i64(true, "min_silk_width_nm", r.min_silk_width_nm);
    w.kv_i64(true, "min_silk_height_nm", r.min_silk_height_nm);
    w.kv_i64(true, "min_silk_to_mask_nm", r.min_silk_to_mask_nm);
    w.kv_i64(true, "min_microvia_drill_nm", r.min_microvia_drill_nm);
    w.kv_i64(true, "min_microvia_od_nm", r.min_microvia_od_nm);
    w.kv_i64(true, "min_microvia_annular_nm", r.min_microvia_annular_nm);
    w.kv_i64(
        true,
        "min_microvia_drill_to_drill_nm",
        r.min_microvia_drill_to_drill_nm,
    );
    w.kv_i64(
        true,
        "max_microvia_aspect_pct",
        r.max_microvia_aspect_pct as i64,
    );
    w.kv_bool(true, "allow_stacked_microvias", r.allow_stacked_microvias);
    w.raw("}");
}

#[inline(never)]
fn write_panel(w: &mut Jw, panel: Option<PanelConfig>) {
    let Some(p) = panel else {
        w.raw("null");
        return;
    };
    w.raw("{");
    w.kv_i64(false, "cols", p.cols as i64);
    w.kv_i64(true, "rows", p.rows as i64);
    w.kv_i64(true, "rail_nm", p.rail_nm);
    w.kv_i64(true, "gap_nm", p.gap_nm);
    w.kv_str(true, "style", p.style.as_str());
    w.raw("}");
}

#[inline(never)]
pub(crate) fn write_component_fields(
    w: &mut Jw,
    leading_comma: bool,
    c: &Component,
    pad_to_net: &[((&str, &str), &str)],
) {
    w.kv_str(leading_comma, "refdes", &c.refdes);
    w.kv_str(true, "footprint_name", &c.footprint_name);
    w.kv_str(true, "value", &c.value);
    w.kv_opt_str(true, "lcsc", c.lcsc.as_deref());
    w.kv_opt_str(true, "mpn", c.mpn.as_deref());
    w.kv_opt_i64(true, "voltage_rating_mv", c.voltage_rating_mv);
    w.kv_opt_i64(true, "power_rating_mw", c.power_rating_mw);
    w.kv_opt_str(true, "sch_group", c.sch_group.as_deref());
    w.kv_str(true, "mount_type", mount_str(c.mount_type));
    w.kv_bool(true, "dnp", c.dnp);
    w.kv_str(true, "side", c.side.as_str());
    w.kv_pt(true, "pos", c.pos);
    w.kv_i64(true, "rot_mdeg", c.rot_mdeg as i64);
    w.kv_bool(true, "locked", c.locked);
    w.kv_bool(true, "allow_edge_overhang", c.allow_edge_overhang);
    w.kv_pt(true, "edge_datum_local", c.edge_datum_local);
    w.kv_i64(true, "cpl_rot_offset_mdeg", c.cpl_rot_offset_mdeg as i64);
    w.kv_pt(true, "cpl_xy_offset_nm", c.cpl_xy_offset_nm);
    w.kv_opt_i64(true, "height_nm", c.height_nm);
    w.key(true, "model3d");
    match &c.model3d {
        Some(m) => {
            w.raw("{");
            w.kv_str(false, "path", &m.path);
            w.key(true, "offset_nm");
            w.raw("[");
            write_i64(&mut w.0, m.offset_nm.0);
            w.raw(",");
            write_i64(&mut w.0, m.offset_nm.1);
            w.raw(",");
            write_i64(&mut w.0, m.offset_nm.2);
            w.raw("]");
            w.key(true, "rot_mdeg");
            w.raw("[");
            write_i64(&mut w.0, m.rot_mdeg.0 as i64);
            w.raw(",");
            write_i64(&mut w.0, m.rot_mdeg.1 as i64);
            w.raw(",");
            write_i64(&mut w.0, m.rot_mdeg.2 as i64);
            w.raw("]}");
        }
        None => w.raw("null"),
    }
    w.kv_rect(true, "courtyard", c.courtyard);
    if !c.courtyard_extra.is_empty() {
        w.key(true, "courtyard_extra");
        w.raw("[");
        for (i, r) in c.courtyard_extra.iter().enumerate() {
            w.sep(i);
            w.rect(*r);
        }
        w.raw("]");
    }
    w.kv_rect(true, "body", c.body);

    w.key(true, "pads");
    w.raw("[");
    for (i, p) in c.pads.iter().enumerate() {
        w.sep(i);
        w.raw("{");
        w.kv_str(false, "id", &p.id);
        w.kv_pt(true, "pos", p.pos);
        w.kv_pt(true, "world_pos", c.pad_world_pos(p));
        w.kv_pt(true, "size", Pt::new(p.size.0, p.size.1));
        w.kv_i64(true, "rot_mdeg", p.rot_mdeg as i64);
        w.kv_i64(true, "world_rot_mdeg", c.pad_world_rot(p) as i64);
        let (shape_name, radius_nm) = match p.shape {
            PadShape::Rect => ("rect", 0),
            PadShape::RoundedRect { radius_nm } => ("rounded_rect", radius_nm),
            PadShape::Circle => ("circle", 0),
            PadShape::Obround => ("obround", 0),
        };
        w.kv_str(true, "shape", shape_name);
        w.kv_i64(true, "radius_nm", radius_nm);
        w.kv_str(true, "hole_type", hole_str(p.hole_type));
        w.kv_i64(true, "drill_nm", p.drill_nm);
        w.key(true, "slot_nm");
        match p.slot_nm {
            Some((sx, sy)) => w.pt(Pt::new(sx, sy)),
            None => w.raw("null"),
        }
        w.kv_opt_i64(true, "mask_expansion_nm", p.mask_expansion_nm);
        w.key(true, "paste_apertures");
        w.raw("[");
        for (j, &r) in p.paste_apertures.iter().enumerate() {
            w.sep(j);
            w.rect(r);
        }
        w.raw("]");
        w.kv_str(true, "pin_type", pin_type_str(p.pin_type));
        w.kv_bool(true, "thermal_relief", p.thermal_relief);
        w.kv_bool(true, "fine_pitch", p.fine_pitch);
        let net = pad_to_net
            .binary_search_by_key(&(c.refdes.as_str(), p.id.as_str()), |e| e.0)
            .ok()
            .map(|idx| pad_to_net[idx].1);
        w.kv_opt_str(true, "net", net);
        w.raw("}");
    }
    w.raw("]");

    w.key(true, "pin_aliases");
    w.raw("{");
    for (i, (k, vs)) in c.pin_aliases.iter().enumerate() {
        w.sep(i);
        write_json_str(k, &mut w.0);
        w.raw(":[");
        for (j, s) in vs.iter().enumerate() {
            w.sep(j);
            write_json_str(s, &mut w.0);
        }
        w.raw("]");
    }
    w.raw("}");

    w.key(true, "nc_pads");
    w.raw("[");
    for (i, s) in c.nc_pads.iter().enumerate() {
        w.sep(i);
        write_json_str(s, &mut w.0);
    }
    w.raw("]");

    w.key(true, "silk");
    w.raw("[");
    for (i, s) in c.silk.iter().enumerate() {
        w.sep(i);
        w.raw("{");
        match *s {
            SilkPrimitive::Line { a, b, width_nm } => {
                w.kv_str(false, "kind", "line");
                w.kv_pt(true, "a", a);
                w.kv_pt(true, "b", b);
                w.kv_i64(true, "width_nm", width_nm);
            }
            SilkPrimitive::Circle {
                center,
                radius_nm,
                width_nm,
                filled,
            } => {
                w.kv_str(false, "kind", "circle");
                w.kv_pt(true, "center", center);
                w.kv_i64(true, "radius_nm", radius_nm);
                w.kv_i64(true, "width_nm", width_nm);
                w.kv_bool(true, "filled", filled);
            }
        }
        w.raw("}");
    }
    w.raw("]");

    w.key(true, "thermal_vias");
    w.raw("[");
    for (i, tv) in c.thermal_vias.iter().enumerate() {
        w.sep(i);
        w.raw("{");
        w.kv_pt(false, "local_pos", tv.local_pos);
        w.kv_i64(true, "drill_nm", tv.drill_nm);
        w.kv_i64(true, "outer_dia_nm", tv.outer_dia_nm);
        w.kv_str(true, "net", &tv.net);
        w.kv_bool(true, "tented_top", tv.tented_top);
        w.kv_bool(true, "tented_bottom", tv.tented_bottom);
        w.raw("}");
    }
    w.raw("]");
}

#[inline(never)]
pub(crate) fn write_component(w: &mut Jw, c: &Component, pad_to_net: &[((&str, &str), &str)]) {
    w.raw("{");
    write_component_fields(w, false, c, pad_to_net);
    w.raw("}");
}

#[inline(never)]
pub(crate) fn write_via(w: &mut Jw, v: &Via) {
    w.raw("{");
    w.kv_pt(false, "pos", v.pos);
    w.kv_i64(true, "drill_nm", v.drill_nm);
    w.kv_i64(true, "outer_dia_nm", v.outer_dia_nm);
    w.kv_str(true, "net", &v.net);
    w.key(true, "origin");
    write_origin(w, &v.origin);
    w.kv_bool(true, "tented_top", v.tented_top);
    w.kv_bool(true, "tented_bottom", v.tented_bottom);
    w.kv_bool(true, "locked", v.locked);
    w.kv_str(true, "start_layer", v.start_layer.as_str());
    w.kv_str(true, "end_layer", v.end_layer.as_str());
    w.kv_str(true, "kind", v.kind.as_str());
    w.kv_bool(true, "filled_capped", v.filled_capped);
    w.raw("}");
}

#[inline(never)]
pub(crate) fn write_track(w: &mut Jw, t: &crate::board::TrackSegment) {
    w.raw("{");
    w.kv_str(false, "layer", t.layer.as_str());
    w.kv_pt(true, "a", t.a);
    w.kv_pt(true, "b", t.b);
    w.kv_i64(true, "width_nm", t.width_nm);
    w.kv_str(true, "net", &t.net);
    w.key(true, "origin");
    write_origin(w, &t.origin);
    w.kv_bool(true, "locked", t.locked);
    w.raw("}");
}

#[inline(never)]
pub(crate) fn write_net_fields(w: &mut Jw, leading_comma: bool, n: &crate::board::Net) {
    w.kv_str(leading_comma, "name", &n.name);
    w.kv_bool(true, "power_source", n.power_source);
    w.key(true, "pads");
    w.raw("[");
    for (j, pr) in n.pads.iter().enumerate() {
        w.sep(j);
        w.raw("{");
        w.kv_str(false, "refdes", &pr.refdes);
        w.kv_str(true, "pad_id", &pr.pad_id);
        w.raw("}");
    }
    w.raw("]");
    w.key(true, "class");
    w.raw("{");
    w.kv_opt_i64(false, "width_nm", n.class.width_nm);
    w.kv_opt_i64(true, "clearance_nm", n.class.clearance_nm);
    w.kv_opt_i64(true, "via_drill_nm", n.class.via_drill_nm);
    w.kv_opt_i64(true, "via_od_nm", n.class.via_od_nm);
    w.kv_i64(true, "priority", n.class.priority as i64);
    w.kv_opt_i64(
        true,
        "voltage_coated_warn_v",
        n.class.voltage_coated_warn_v.map(|v| v as i64),
    );
    w.kv_opt_i64(true, "voltage_mv", n.class.voltage_mv);
    w.kv_opt_i64(true, "current_ma", n.class.current_ma);
    w.raw("}");
}

#[inline(never)]
pub(crate) fn write_pour_shapes(w: &mut Jw, shapes: &[crate::board::PourShape]) {
    w.raw("[");
    for (j, s) in shapes.iter().enumerate() {
        w.sep(j);
        w.raw("{");
        w.key(false, "outer");
        w.pts(&s.outer);
        w.key(true, "holes");
        w.raw("[");
        for (k, h) in s.holes.iter().enumerate() {
            w.sep(k);
            w.pts(h);
        }
        w.raw("]}");
    }
    w.raw("]");
}

#[inline(never)]
pub(crate) fn write_pour_spokes(w: &mut Jw, spokes: &[crate::board::ThermalSpoke]) {
    w.raw("[");
    for (j, sp) in spokes.iter().enumerate() {
        w.sep(j);
        w.raw("{");
        w.kv_str(false, "layer", sp.layer.as_str());
        w.kv_pt(true, "a", sp.a);
        w.kv_pt(true, "b", sp.b);
        w.kv_i64(true, "width_nm", sp.width_nm);
        w.kv_str(true, "net", &sp.net);
        w.raw("}");
    }
    w.raw("]");
}

#[inline(never)]
pub(crate) fn build_pad_to_net(st: &BoardState) -> Vec<((&str, &str), &str)> {
    let mut pad_to_net: Vec<((&str, &str), &str)> = Vec::new();
    for net in st.nets.values() {
        for pr in &net.pads {
            let key = (pr.refdes.as_str(), pr.pad_id.as_str());
            if let Err(idx) = pad_to_net.binary_search_by_key(&key, |e| e.0) {
                let mut i = pad_to_net.len();
                pad_to_net.push((key, net.name.as_str()));
                while i > idx {
                    pad_to_net.swap(i - 1, i);
                    i -= 1;
                }
            }
        }
    }
    pad_to_net
}

/// Stream `BoardState` directly into a canonical deterministic single-line `board_ir_v1` JSON string
/// (zero intermediate `BTreeMap<String, Json>` tree allocation).
///
/// When `expand_panel_if_present` is `true` and `state.panel.is_some()`, expands the panel via
/// `expand_panel(state)` while preserving the top-level `"panel"` configuration metadata and
/// `outline.vscore_lines`.
#[inline(never)]
pub fn board_to_ir_json_string(state: &BoardState, expand_panel_if_present: bool) -> String {
    let orig_panel = state.panel;
    let expanded_owned;
    let st: &BoardState = if expand_panel_if_present && orig_panel.is_some() {
        match expand_panel(state) {
            Ok(exp) => {
                expanded_owned = exp;
                &expanded_owned
            }
            Err(_) => state,
        }
    } else {
        state
    };

    let lc = st.layer_count();
    let pad_to_net = build_pad_to_net(st);

    let mut w = Jw(String::with_capacity(4096));
    w.raw("{");
    w.kv_i64(false, "ir_version", 1);

    w.key(true, "outline");
    write_outline(&mut w, st);

    w.key(true, "rules");
    write_rules(&mut w, st);

    w.key(true, "panel");
    write_panel(&mut w, orig_panel);

    w.key(true, "components");
    w.raw("[");
    for (i, c) in st.components.values().enumerate() {
        w.sep(i);
        write_component(&mut w, c, &pad_to_net);
    }
    w.raw("]");

    w.key(true, "nets");
    w.raw("[");
    for (i, n) in st.nets.values().enumerate() {
        w.sep(i);
        w.raw("{");
        write_net_fields(&mut w, false, n);
        w.raw("}");
    }
    w.raw("]");

    w.key(true, "diff_pairs");
    w.raw("[");
    for (i, dp) in st.diff_pairs.iter().enumerate() {
        w.sep(i);
        w.raw("{");
        w.kv_str(false, "net_p", &dp.net_p);
        w.kv_str(true, "net_n", &dp.net_n);
        w.kv_i64(true, "max_skew_nm", dp.max_skew_nm);
        w.kv_opt_i64(true, "gap_nm", dp.gap_nm);
        w.kv_opt_i64(true, "impedance_ohm", dp.impedance_ohm.map(|z| z as i64));
        w.raw("}");
    }
    w.raw("]");

    w.key(true, "plane_intents");
    w.raw("[");
    for (i, pi) in st.plane_intents.iter().enumerate() {
        w.sep(i);
        w.raw("{");
        w.kv_str(false, "net", &pi.net);
        w.kv_str(true, "layer", pi.layer.as_str());
        w.kv_i64(true, "clearance_nm", pi.clearance_nm);
        w.kv_bool(true, "thermal", pi.thermal);
        w.kv_i64(true, "spoke_width_nm", pi.spoke_width_nm);
        w.key(true, "bounds");
        match pi.bounds {
            Some(r) => w.rect(r),
            None => w.raw("null"),
        }
        w.raw("}");
    }
    w.raw("]");

    w.key(true, "tracks");
    w.raw("[");
    for (i, t) in st.tracks.iter().enumerate() {
        w.sep(i);
        write_track(&mut w, t);
    }
    w.raw("]");

    w.key(true, "vias");
    w.raw("[");
    for (i, v) in st.vias.iter().enumerate() {
        w.sep(i);
        write_via(&mut w, v);
    }
    w.raw("]");

    w.key(true, "all_vias");
    w.raw("[");
    let mut first_all_via = true;
    for v in st.vias.iter() {
        if !first_all_via {
            w.raw(",");
        }
        first_all_via = false;
        write_via(&mut w, v);
    }
    for c in st.components.values() {
        for tv in c.world_thermal_vias() {
            if !first_all_via {
                w.raw(",");
            }
            first_all_via = false;
            write_via(&mut w, &tv);
        }
    }
    w.raw("]");

    w.key(true, "pours");
    w.raw("[");
    for (i, p) in st.pours.iter().enumerate() {
        w.sep(i);
        w.raw("{");
        w.kv_str(false, "net", &p.net);
        w.kv_str(true, "layer", p.layer.as_str());
        w.kv_i64(true, "clearance_nm", p.clearance_nm);
        w.key(true, "shapes");
        write_pour_shapes(&mut w, &p.shapes);
        w.key(true, "spokes");
        write_pour_spokes(&mut w, &p.spokes);
        w.raw("}");
    }
    w.raw("]");

    w.key(true, "teardrops");
    w.raw("[");
    for (i, td) in st.teardrops.iter().enumerate() {
        w.sep(i);
        w.raw("{");
        w.kv_str(false, "layer", td.layer.as_str());
        w.kv_str(true, "net", &td.net);
        w.key(true, "poly");
        w.pts(&td.poly);
        w.raw("}");
    }
    w.raw("]");

    w.key(true, "keepouts");
    w.raw("[");
    for (i, k) in st.keepouts.iter().enumerate() {
        w.sep(i);
        w.raw("{");
        w.kv_str(false, "label", &k.label);
        w.key(true, "shape");
        w.raw("{");
        match k.shape {
            KeepoutShape::Rect(r) => {
                w.kv_str(false, "kind", "rect");
                w.kv_rect(true, "rect", r);
            }
            KeepoutShape::Circle { center, radius_nm } => {
                w.kv_str(false, "kind", "circle");
                w.kv_pt(true, "center", center);
                w.kv_i64(true, "radius_nm", radius_nm);
            }
        }
        w.raw("}");
        w.kv_str(true, "layers", keepout_layers_str(k.layers));
        w.kv_i64(true, "layer_mask", k.layers.layer_mask(lc) as i64);
        w.kv_bool(true, "block_copper", k.block_copper);
        w.kv_bool(true, "block_vias", k.block_vias);
        w.kv_bool(true, "block_components", k.block_components);
        w.raw("}");
    }
    w.raw("]");

    w.key(true, "labels");
    w.raw("[");
    for (i, l) in st.labels.iter().enumerate() {
        w.sep(i);
        w.raw("{");
        w.kv_str(false, "text", &l.text);
        w.kv_pt(true, "pos", l.pos);
        w.kv_str(true, "layer", l.layer.as_str());
        w.kv_i64(true, "size_nm", l.size_nm);
        w.kv_i64(true, "stroke_nm", l.stroke_nm);
        w.kv_i64(true, "rot_mdeg", l.rot_mdeg as i64);
        w.kv_opt_str(true, "auto_refdes", l.auto_refdes.as_deref());
        w.raw("}");
    }
    w.raw("]}");

    w.0
}

/// Serialize `BoardState` into the canonical exact-integer-nm `board_ir_v1` JSON object.
#[inline(never)]
pub fn board_to_ir_json(state: &BoardState) -> Json {
    let s = board_to_ir_json_string(state, false);
    parse_json_with_limit(&s, 16 * 1024 * 1024)
        .expect("board_to_ir_json_string must emit valid RFC 8259 JSON")
}

// ---------------------------------------------------------------------------
// Plugin JSON -> Core Type Parsers (Strict Guardrail Validation)
// ---------------------------------------------------------------------------

#[inline(never)]
fn err_str(msg: &str) -> CoreError {
    CoreError::new(msg)
}

#[inline(never)]
fn err_fmt(args: std::fmt::Arguments<'_>) -> CoreError {
    CoreError::new(std::fmt::format(args))
}

#[inline(never)]
fn req_obj<'a>(v: &'a Json, msg: &str) -> Result<&'a BTreeMap<String, Json>, CoreError> {
    v.as_obj().ok_or_else(|| CoreError::new(msg))
}

#[inline(never)]
fn req_arr<'a>(v: &'a Json, msg: &str) -> Result<&'a [Json], CoreError> {
    v.as_arr().ok_or_else(|| CoreError::new(msg))
}

#[inline(never)]
fn req_field<'a>(
    obj: &'a BTreeMap<String, Json>,
    key: &str,
    ctx: &str,
) -> Result<&'a Json, CoreError> {
    obj.get(key)
        .ok_or_else(|| err_fmt(format_args!("{} missing '{}'", ctx, key)))
}

#[inline(never)]
fn parse_exact_int(v: &Json, field: &str) -> Result<i64, CoreError> {
    match *v {
        Json::Int(n) => Ok(n),
        _ => Err(err_fmt(format_args!(
            "'{}' must be an exact integer",
            field
        ))),
    }
}

#[inline(never)]
fn parse_coord(v: &Json, field: &str) -> Result<i64, CoreError> {
    let n = parse_exact_int(v, field)?;
    if !(-MAX_COORD_NM..=MAX_COORD_NM).contains(&n) {
        return Err(err_fmt(format_args!(
            "'{}' value {} exceeds MAX_COORD_NM ({})",
            field, n, MAX_COORD_NM
        )));
    }
    Ok(n)
}

#[inline(never)]
fn parse_nonneg_coord(v: &Json, field: &str) -> Result<i64, CoreError> {
    let n = parse_coord(v, field)?;
    if n < 0 {
        return Err(err_fmt(format_args!("'{}' must be >= 0", field)));
    }
    Ok(n)
}

#[inline(never)]
fn parse_dim_nm(v: &Json, field: &str, allow_zero: bool) -> Result<i64, CoreError> {
    let n = parse_exact_int(v, field)?;
    let min_v = if allow_zero { 0 } else { 1 };
    if !(min_v..=MAX_DIM_NM).contains(&n) {
        return Err(err_fmt(format_args!(
            "'{}' value {} must be in {}..={}",
            field, n, min_v, MAX_DIM_NM
        )));
    }
    Ok(n)
}

#[inline(never)]
fn parse_pt(v: &Json, field: &str) -> Result<Pt, CoreError> {
    if let Some(arr) = v.as_arr() {
        if arr.len() != 2 {
            return Err(err_fmt(format_args!(
                "'{}' must be a 2-element [x, y] array",
                field
            )));
        }
        return Ok(Pt::new(
            parse_coord(&arr[0], field)?,
            parse_coord(&arr[1], field)?,
        ));
    }
    if let Some(obj) = v.as_obj() {
        let x = obj
            .get("x")
            .ok_or_else(|| err_fmt(format_args!("'{}' missing 'x'", field)))?;
        let y = obj
            .get("y")
            .ok_or_else(|| err_fmt(format_args!("'{}' missing 'y'", field)))?;
        return Ok(Pt::new(parse_coord(x, field)?, parse_coord(y, field)?));
    }
    Err(err_fmt(format_args!(
        "'{}' must be [x, y] or {{\"x\":..,\"y\":..}}",
        field
    )))
}

#[inline(never)]
fn parse_rect(v: &Json, field: &str) -> Result<RectNm, CoreError> {
    let arr = v
        .as_arr()
        .ok_or_else(|| err_fmt(format_args!("'{}' must be [min_x, min_y, max_x, max_y]", field)))?;
    if arr.len() != 4 {
        return Err(err_fmt(format_args!(
            "'{}' must have 4 elements [min_x, min_y, max_x, max_y]",
            field
        )));
    }
    let min_x = parse_coord(&arr[0], field)?;
    let min_y = parse_coord(&arr[1], field)?;
    let max_x = parse_coord(&arr[2], field)?;
    let max_y = parse_coord(&arr[3], field)?;
    if min_x > max_x || min_y > max_y {
        return Err(err_fmt(format_args!("'{}' has inverted bounds", field)));
    }
    Ok(RectNm::new(min_x, min_y, max_x, max_y))
}

#[inline(never)]
fn check_str_len(s: &str, key: &str, max_chars: usize) -> Result<(), CoreError> {
    if s.chars().count() > max_chars {
        return Err(err_fmt(format_args!(
            "'{}' exceeds max length {} chars",
            key, max_chars
        )));
    }
    Ok(())
}

#[inline(never)]
fn opt_str_field(
    obj: &BTreeMap<String, Json>,
    key: &str,
    max_chars: usize,
) -> Result<Option<String>, CoreError> {
    match obj.get(key) {
        None | Some(Json::Null) => Ok(None),
        Some(Json::Str(s)) => {
            check_str_len(s, key, max_chars)?;
            Ok(Some(s.clone()))
        }
        Some(_) => Err(err_fmt(format_args!("'{}' must be a string or null", key))),
    }
}

#[inline(never)]
fn opt_bool_field(obj: &BTreeMap<String, Json>, key: &str, default: bool) -> Result<bool, CoreError> {
    match obj.get(key) {
        None | Some(Json::Null) => Ok(default),
        Some(Json::Bool(b)) => Ok(*b),
        Some(_) => Err(err_fmt(format_args!("'{}' must be a boolean", key))),
    }
}

#[inline(never)]
fn opt_mdeg_field(obj: &BTreeMap<String, Json>, key: &str) -> Result<i32, CoreError> {
    match obj.get(key) {
        None | Some(Json::Null) => Ok(0),
        Some(v) => {
            let n = parse_exact_int(v, key)?;
            if !(-360_000_000..=360_000_000).contains(&n) {
                return Err(err_fmt(format_args!("'{}' out of range", key)));
            }
            Ok(norm_mdeg((n % 360_000) as i32))
        }
    }
}

#[inline(never)]
fn sanitize_plugin_text(s: &str, max_chars: usize) -> String {
    let mut out = String::with_capacity(s.len().min(max_chars));
    let mut count = 0usize;
    for c in s.chars() {
        if (c as u32) < 0x20 || c == '\x7f' {
            continue;
        }
        if count >= max_chars {
            break;
        }
        out.push(c);
        count += 1;
    }
    out
}

/// Strictly parse and validate a `Component` from a plugin `part/resolve` `ComponentSpec` JSON value.
#[inline(never)]
pub fn component_from_spec_json(val: &Json) -> Result<Component, CoreError> {
    let obj = req_obj(val, "component spec must be a JSON object")?;

    let refdes = sanitize_plugin_text(
        &opt_str_field(obj, "refdes", MAX_SPEC_STR_CHARS)?.unwrap_or_default(),
        MAX_SPEC_STR_CHARS,
    );
    let raw_footprint_name = opt_str_field(obj, "footprint_name", MAX_SPEC_STR_CHARS)?
        .or(opt_str_field(obj, "footprint", MAX_SPEC_STR_CHARS)?)
        .ok_or_else(|| err_str("component spec missing 'footprint_name'"))?;
    let footprint_name = sanitize_plugin_text(&raw_footprint_name, MAX_SPEC_STR_CHARS);
    if footprint_name.trim().is_empty() {
        return Err(err_str("component 'footprint_name' must be non-empty"));
    }
    let value = sanitize_plugin_text(
        &opt_str_field(obj, "value", MAX_SPEC_STR_CHARS)?.unwrap_or_default(),
        MAX_SPEC_STR_CHARS,
    );
    let lcsc = opt_str_field(obj, "lcsc", MAX_SPEC_STR_CHARS)?
        .map(|s| sanitize_plugin_text(&s, MAX_SPEC_STR_CHARS));
    let mpn = opt_str_field(obj, "mpn", MAX_SPEC_STR_CHARS)?
        .map(|s| sanitize_plugin_text(&s, MAX_SPEC_STR_CHARS));
    let sch_group = opt_str_field(obj, "sch_group", MAX_SPEC_STR_CHARS)?
        .map(|s| sanitize_plugin_text(&s, MAX_SPEC_STR_CHARS));

    let voltage_rating_mv = match obj.get("voltage_rating_mv") {
        None | Some(Json::Null) => None,
        Some(v) => {
            let mv = parse_exact_int(v, "voltage_rating_mv")?;
            if mv <= 0 || mv > 10_000_000 {
                return Err(err_str("'voltage_rating_mv' out of range"));
            }
            Some(mv)
        }
    };
    let power_rating_mw = match obj.get("power_rating_mw") {
        None | Some(Json::Null) => None,
        Some(v) => {
            let mw = parse_exact_int(v, "power_rating_mw")?;
            if mw <= 0 || mw > 10_000_000 {
                return Err(err_str("'power_rating_mw' out of range"));
            }
            Some(mw)
        }
    };
    let height_nm = match obj.get("height_nm") {
        None | Some(Json::Null) => None,
        Some(v) => Some(parse_dim_nm(v, "height_nm", true)?),
    };
    let model3d = match obj.get("model3d") {
        None | Some(Json::Null) => None,
        Some(v) => {
            let mo = req_obj(v, "'model3d' must be an object or null")?;
            let path = opt_str_field(mo, "path", 256)?
                .ok_or_else(|| err_str("model3d missing 'path'"))?;
            validate_model3d_path(&path)?;
            let offset_nm = match mo.get("offset_nm") {
                None | Some(Json::Null) => (0, 0, 0),
                Some(ov) => {
                    let arr = req_arr(ov, "model3d.offset_nm must be [x, y, z]")?;
                    if arr.len() != 3 {
                        return Err(err_str("model3d.offset_nm must have 3 elements"));
                    }
                    (
                        parse_coord(&arr[0], "model3d.offset_nm[0]")?,
                        parse_coord(&arr[1], "model3d.offset_nm[1]")?,
                        parse_coord(&arr[2], "model3d.offset_nm[2]")?,
                    )
                }
            };
            let rot_mdeg = match mo.get("rot_mdeg") {
                None | Some(Json::Null) => (0, 0, 0),
                Some(rv) => {
                    let arr = req_arr(rv, "model3d.rot_mdeg must be [rx, ry, rz]")?;
                    if arr.len() != 3 {
                        return Err(err_str("model3d.rot_mdeg must have 3 elements"));
                    }
                    let mut out = [0i32; 3];
                    for (idx, item) in arr.iter().enumerate() {
                        let n = parse_exact_int(item, "model3d.rot_mdeg")?;
                        if !(-360_000_000..=360_000_000).contains(&n) {
                            return Err(err_str("model3d.rot_mdeg out of range"));
                        }
                        out[idx] = norm_mdeg((n % 360_000) as i32);
                    }
                    (out[0], out[1], out[2])
                }
            };
            Some(Model3dRef {
                path,
                offset_nm,
                rot_mdeg,
            })
        }
    };

    let side = match opt_str_field(obj, "side", 16)?.as_deref() {
        None | Some("top") | Some("F.Cu") => Layer::Top,
        Some("bottom") | Some("B.Cu") => Layer::Bottom,
        Some(other) => {
            return Err(err_fmt(format_args!(
                "invalid component side '{}' (expected 'top' or 'bottom')",
                other
            )));
        }
    };
    let pos = match obj.get("pos") {
        None | Some(Json::Null) => Pt::new(0, 0),
        Some(v) => parse_pt(v, "pos")?,
    };
    let rot_mdeg = opt_mdeg_field(obj, "rot_mdeg")?;
    let locked = opt_bool_field(obj, "locked", false)?;
    let dnp = opt_bool_field(obj, "dnp", false)?;
    let allow_edge_overhang = opt_bool_field(obj, "allow_edge_overhang", false)?;
    let edge_datum_local = match obj.get("edge_datum_local") {
        None | Some(Json::Null) => Pt::new(0, 0),
        Some(v) => parse_pt(v, "edge_datum_local")?,
    };
    let cpl_rot_offset_mdeg = opt_mdeg_field(obj, "cpl_rot_offset_mdeg")?;
    let cpl_xy_offset_nm = match obj.get("cpl_xy_offset_nm") {
        None | Some(Json::Null) => Pt::new(0, 0),
        Some(v) => parse_pt(v, "cpl_xy_offset_nm")?,
    };

    let pads_arr = req_arr(
        req_field(obj, "pads", "component spec")?,
        "component spec missing 'pads' array",
    )?;
    if pads_arr.is_empty() || pads_arr.len() > MAX_SPEC_PADS {
        return Err(err_fmt(format_args!(
            "component pad count {} must be in 1..={}",
            pads_arr.len(),
            MAX_SPEC_PADS
        )));
    }

    let mut pads: Vec<Pad> = Vec::with_capacity(pads_arr.len());
    let mut pad_bbox: Option<RectNm> = None;
    for (pi, pv) in pads_arr.iter().enumerate() {
        let po = pv
            .as_obj()
            .ok_or_else(|| err_fmt(format_args!("pad[{}] must be an object", pi)))?;
        let id = opt_str_field(po, "id", MAX_SPEC_STR_CHARS)?
            .ok_or_else(|| err_fmt(format_args!("pad[{}] missing 'id'", pi)))?;
        if id.trim().is_empty() {
            return Err(err_fmt(format_args!("pad[{}] 'id' must be non-empty", pi)));
        }
        if pads.iter().any(|p| p.id == id) {
            return Err(err_fmt(format_args!("duplicate pad id '{}'", id)));
        }
        let p_pos = parse_pt(
            po.get("pos")
                .ok_or_else(|| err_fmt(format_args!("pad '{}' missing 'pos'", id)))?,
            "pad.pos",
        )?;
        let sz_arr = po
            .get("size")
            .and_then(Json::as_arr)
            .ok_or_else(|| err_fmt(format_args!("pad '{}' missing 'size' [w, h]", id)))?;
        if sz_arr.len() != 2 {
            return Err(err_fmt(format_args!("pad '{}' 'size' must be [w, h]", id)));
        }
        let sw = parse_dim_nm(&sz_arr[0], "pad.size[0]", false)?;
        let sh = parse_dim_nm(&sz_arr[1], "pad.size[1]", false)?;
        let p_rot = opt_mdeg_field(po, "rot_mdeg")?;

        let shape = match opt_str_field(po, "shape", 24)?.as_deref() {
            None | Some("rect") => PadShape::Rect,
            Some("circle") => PadShape::Circle,
            Some("obround") => PadShape::Obround,
            Some("rounded_rect") => {
                let r_val = po
                    .get("radius_nm")
                    .or_else(|| po.get("corner_radius_nm"))
                    .ok_or_else(|| {
                        err_fmt(format_args!("pad '{}' rounded_rect missing radius_nm", id))
                    })?;
                let r = parse_nonneg_coord(r_val, "pad.radius_nm")?;
                let max_r = sw.min(sh) / 2;
                if r > max_r {
                    return Err(err_fmt(format_args!(
                        "pad '{}' radius_nm {} exceeds half min dim {}",
                        id, r, max_r
                    )));
                }
                PadShape::RoundedRect { radius_nm: r }
            }
            Some(other) => {
                return Err(err_fmt(format_args!(
                    "pad '{}' unknown shape '{}'",
                    id, other
                )));
            }
        };

        let drill_nm = match po.get("drill_nm") {
            None | Some(Json::Null) => 0,
            Some(v) => parse_dim_nm(v, "pad.drill_nm", true)?,
        };
        let slot_nm = match po.get("slot_nm") {
            None | Some(Json::Null) => None,
            Some(v) => {
                let sa = req_arr(v, "pad.slot_nm must be [sx, sy]")?;
                if sa.len() != 2 {
                    return Err(err_str("pad.slot_nm must be [sx, sy]"));
                }
                let sx = parse_dim_nm(&sa[0], "pad.slot_nm[0]", false)?;
                let sy = parse_dim_nm(&sa[1], "pad.slot_nm[1]", false)?;
                Some((sx, sy))
            }
        };
        let hole_type = match opt_str_field(po, "hole_type", 16)?.as_deref() {
            None => {
                if drill_nm > 0 || slot_nm.is_some() {
                    HoleType::Pth
                } else {
                    HoleType::None
                }
            }
            Some("none") => HoleType::None,
            Some("pth") => HoleType::Pth,
            Some("npth") => HoleType::Npth,
            Some(other) => {
                return Err(err_fmt(format_args!(
                    "pad '{}' unknown hole_type '{}'",
                    id, other
                )));
            }
        };
        if hole_type == HoleType::None && (drill_nm > 0 || slot_nm.is_some()) {
            return Err(err_fmt(format_args!(
                "pad '{}' has hole_type 'none' but non-zero drill/slot",
                id
            )));
        }
        let mask_expansion_nm = match po.get("mask_expansion_nm") {
            None | Some(Json::Null) => None,
            Some(v) => Some(parse_coord(v, "pad.mask_expansion_nm")?),
        };
        let mut paste_apertures = Vec::new();
        if let Some(pa_val) = po.get("paste_apertures") {
            if !matches!(pa_val, Json::Null) {
                let pa_arr = req_arr(pa_val, "pad.paste_apertures must be an array")?;
                if pa_arr.len() > 64 {
                    return Err(err_str("pad.paste_apertures exceeds 64"));
                }
                for r in pa_arr {
                    paste_apertures.push(parse_rect(r, "pad.paste_apertures[]")?);
                }
            }
        }
        let pin_type = match opt_str_field(po, "pin_type", 16)?.as_deref() {
            None | Some("passive") => PinType::Passive,
            Some("in") => PinType::In,
            Some("out") => PinType::Out,
            Some("bidir") => PinType::Bidir,
            Some("pwr_in") => PinType::PwrIn,
            Some("pwr_out") => PinType::PwrOut,
            Some("nc") => PinType::Nc,
            Some(other) => {
                return Err(err_fmt(format_args!(
                    "pad '{}' unknown pin_type '{}'",
                    id, other
                )));
            }
        };
        let thermal_relief = opt_bool_field(po, "thermal_relief", true)?;
        let fine_pitch = opt_bool_field(po, "fine_pitch", false)?;

        let pr = RectNm::new(
            p_pos.x - sw / 2,
            p_pos.y - sh / 2,
            p_pos.x + sw / 2,
            p_pos.y + sh / 2,
        );
        pad_bbox = Some(match pad_bbox {
            None => pr,
            Some(acc) => acc.union(&pr),
        });

        pads.push(Pad {
            id,
            pos: p_pos,
            size: (sw, sh),
            rot_mdeg: p_rot,
            shape,
            hole_type,
            drill_nm,
            slot_nm,
            mask_expansion_nm,
            paste_apertures,
            pin_type,
            thermal_relief,
            fine_pitch,
        });
    }

    let mount_type = match opt_str_field(obj, "mount_type", 16)?.as_deref() {
        Some("smd") => MountType::Smd,
        Some("tht") => MountType::Tht,
        Some("mech") => MountType::Mech,
        None => {
            if pads.iter().any(|p| p.hole_type != HoleType::None) {
                MountType::Tht
            } else {
                MountType::Smd
            }
        }
        Some(other) => {
            return Err(err_fmt(format_args!("unknown mount_type '{}'", other)));
        }
    };

    let body = match obj.get("body") {
        None | Some(Json::Null) => pad_bbox.unwrap_or_else(|| RectNm::new(0, 0, 0, 0)),
        Some(v) => parse_rect(v, "body")?,
    };
    let courtyard = match obj.get("courtyard") {
        None | Some(Json::Null) => RectNm::new(
            body.min_x - 250_000,
            body.min_y - 250_000,
            body.max_x + 250_000,
            body.max_y + 250_000,
        ),
        Some(v) => parse_rect(v, "courtyard")?,
    };
    let mut courtyard_extra = Vec::new();
    if let Some(v) = obj.get("courtyard_extra").filter(|v| !matches!(v, Json::Null)) {
        let arr = req_arr(v, "'courtyard_extra' must be an array")?;
        if arr.len() > 64 {
            return Err(CoreError::from_str("'courtyard_extra' exceeds 64 rects"));
        }
        for r in arr {
            courtyard_extra.push(parse_rect(r, "courtyard_extra")?);
        }
    }

    let mut pin_aliases: BTreeMap<String, Vec<String>> = BTreeMap::new();
    if let Some(pa_val) = obj.get("pin_aliases") {
        if !matches!(pa_val, Json::Null) {
            let pa_obj = req_obj(pa_val, "'pin_aliases' must be an object")?;
            if pa_obj.len() > MAX_SPEC_PIN_ALIASES {
                return Err(err_fmt(format_args!(
                    "'pin_aliases' count {} exceeds {}",
                    pa_obj.len(),
                    MAX_SPEC_PIN_ALIASES
                )));
            }
            for (alias, target) in pa_obj {
                check_str_len(alias, "pin_aliases key", MAX_SPEC_STR_CHARS)?;
                match target {
                    Json::Str(s) => {
                        check_str_len(s, "pin_aliases value", MAX_SPEC_STR_CHARS)?;
                        pin_aliases.insert(alias.clone(), vec![s.clone()]);
                    }
                    Json::Arr(xs) => {
                        if xs.len() > MAX_SPEC_PADS {
                            return Err(err_str("pin_aliases target list exceeds pad limit"));
                        }
                        let mut ids = Vec::with_capacity(xs.len());
                        for x in xs {
                            let s = x
                                .as_str()
                                .ok_or_else(|| err_str("pin_aliases entries must be strings"))?;
                            check_str_len(s, "pin_aliases value", MAX_SPEC_STR_CHARS)?;
                            ids.push(s.to_string());
                        }
                        pin_aliases.insert(alias.clone(), ids);
                    }
                    _ => {
                        return Err(err_str("pin_aliases values must be string or string[]"));
                    }
                }
            }
        }
    }

    let mut nc_pads = BTreeSet::new();
    if let Some(nc_val) = obj.get("nc_pads") {
        if !matches!(nc_val, Json::Null) {
            let arr = req_arr(nc_val, "'nc_pads' must be an array")?;
            if arr.len() > MAX_SPEC_PADS {
                return Err(err_str("'nc_pads' exceeds pad limit"));
            }
            for item in arr {
                let s = item
                    .as_str()
                    .ok_or_else(|| err_str("'nc_pads' entries must be strings"))?;
                check_str_len(s, "nc_pads", MAX_SPEC_STR_CHARS)?;
                nc_pads.insert(s.to_string());
            }
        }
    }

    let mut silk = Vec::new();
    if let Some(silk_val) = obj.get("silk") {
        if !matches!(silk_val, Json::Null) {
            let arr = req_arr(silk_val, "'silk' must be an array")?;
            if arr.len() > MAX_SPEC_SILK {
                return Err(err_fmt(format_args!(
                    "'silk' primitive count {} exceeds {}",
                    arr.len(),
                    MAX_SPEC_SILK
                )));
            }
            for item in arr {
                let so = req_obj(item, "silk item must be an object")?;
                match opt_str_field(so, "kind", 16)?.as_deref() {
                    Some("line") => {
                        let a = parse_pt(req_field(so, "a", "silk line")?, "silk.a")?;
                        let b = parse_pt(req_field(so, "b", "silk line")?, "silk.b")?;
                        let width_nm = parse_dim_nm(
                            req_field(so, "width_nm", "silk line")?,
                            "silk.width_nm",
                            false,
                        )?;
                        silk.push(SilkPrimitive::Line { a, b, width_nm });
                    }
                    Some("circle") => {
                        let center = parse_pt(req_field(so, "center", "silk circle")?, "silk.center")?;
                        let radius_nm = parse_dim_nm(
                            req_field(so, "radius_nm", "silk circle")?,
                            "silk.radius_nm",
                            false,
                        )?;
                        let width_nm = parse_dim_nm(
                            req_field(so, "width_nm", "silk circle")?,
                            "silk.width_nm",
                            true,
                        )?;
                        let filled = opt_bool_field(so, "filled", false)?;
                        silk.push(SilkPrimitive::Circle {
                            center,
                            radius_nm,
                            width_nm,
                            filled,
                        });
                    }
                    other => {
                        return Err(err_fmt(format_args!(
                            "unknown silk kind '{}'",
                            other.unwrap_or("<missing>")
                        )));
                    }
                }
            }
        }
    }

    let mut thermal_vias = Vec::new();
    if let Some(tv_val) = obj.get("thermal_vias") {
        if !matches!(tv_val, Json::Null) {
            let arr = req_arr(tv_val, "'thermal_vias' must be an array")?;
            if arr.len() > MAX_THERMAL_VIAS_PER_PART {
                return Err(err_fmt(format_args!(
                    "'thermal_vias' count {} exceeds {}",
                    arr.len(),
                    MAX_THERMAL_VIAS_PER_PART
                )));
            }
            for item in arr {
                let to = req_obj(item, "thermal_via item must be an object")?;
                let local_pos = parse_pt(
                    req_field(to, "local_pos", "thermal_via")?,
                    "thermal_via.local_pos",
                )?;
                let drill_nm = parse_dim_nm(
                    req_field(to, "drill_nm", "thermal_via")?,
                    "thermal_via.drill_nm",
                    false,
                )?;
                let outer_dia_nm = parse_dim_nm(
                    req_field(to, "outer_dia_nm", "thermal_via")?,
                    "thermal_via.outer_dia_nm",
                    false,
                )?;
                if outer_dia_nm < drill_nm {
                    return Err(err_str("thermal_via requires 0 < drill_nm <= outer_dia_nm"));
                }
                let net =
                    opt_str_field(to, "net", MAX_SPEC_STR_CHARS)?.unwrap_or_else(|| "GND".to_string());
                let tented_top = opt_bool_field(to, "tented_top", true)?;
                let tented_bottom = opt_bool_field(to, "tented_bottom", true)?;
                thermal_vias.push(LocalThermalVia {
                    local_pos,
                    drill_nm,
                    outer_dia_nm,
                    net,
                    tented_top,
                    tented_bottom,
                });
            }
        }
    }

    let mut internal_groups: Vec<Vec<String>> = Vec::new();
    if let Some(ig_val) = obj.get("internal_groups") {
        if !matches!(ig_val, Json::Null) {
            let arr = ig_val
                .as_arr()
                .ok_or_else(|| CoreError::from_str("component spec 'internal_groups' must be an array"))?;
            for g in arr {
                let garr = g.as_arr().ok_or_else(|| {
                    CoreError::from_str("component spec 'internal_groups' entry must be an array of pad IDs")
                })?;
                let mut ids = Vec::with_capacity(garr.len());
                for item in garr {
                    let s = item.as_str().ok_or_else(|| {
                        CoreError::from_str("component spec 'internal_groups' pad ID must be a string")
                    })?;
                    ids.push(s.to_string());
                }
                if ids.len() >= 2 {
                    internal_groups.push(ids);
                }
            }
        }
    }

    Ok(Component {
        refdes,
        footprint_name,
        value,
        lcsc,
        mpn,
        voltage_rating_mv,
        power_rating_mw,
        sch_group,
        mount_type,
        dnp,
        side,
        pos,
        rot_mdeg,
        locked,
        allow_edge_overhang,
        edge_datum_local,
        cpl_rot_offset_mdeg,
        cpl_xy_offset_nm,
        height_nm,
        model3d,
        courtyard,
        body,
        pads,
        pin_aliases,
        nc_pads,
        internal_groups,
        waived_checks: BTreeSet::new(),
        silk,
        courtyard_extra,
        thermal_vias,
    })
}

/// Strictly parse and validate a `DrcViolation` returned by a `DrcPlugin` JSON response.
#[inline(never)]
pub fn violation_from_plugin_json(plugin_name: &str, val: &Json) -> Result<DrcViolation, CoreError> {
    let obj = val
        .as_obj()
        .ok_or_else(|| CoreError::from_str("plugin DRC violation must be a JSON object"))?;

    let severity = match opt_str_field(obj, "severity", 16)?
        .map(|s| s.to_ascii_lowercase())
        .as_deref()
    {
        None | Some("error") | Some("err") => Severity::Error,
        Some("warning") | Some("warn") => Severity::Warning,
        Some(other) => {
            return Err(err_fmt(format_args!(
                "plugin '{}' invalid violation severity '{}' (expected 'error' or 'warning')",
                plugin_name, other
            )));
        }
    };
    let raw_msg = match obj.get("message") {
        Some(Json::Str(s)) => s.as_str(),
        _ => {
            return Err(err_fmt(format_args!(
                "plugin '{}' violation missing 'message'",
                plugin_name
            )));
        }
    };
    let message = sanitize_plugin_text(raw_msg, MAX_VIOLATION_TEXT_CHARS);
    if message.trim().is_empty() {
        return Err(err_fmt(format_args!(
            "plugin '{}' violation 'message' must be non-empty",
            plugin_name
        )));
    }
    let raw_code = match obj.get("code") {
        None | Some(Json::Null) => None,
        Some(Json::Str(s)) => Some(sanitize_plugin_text(s, MAX_SPEC_STR_CHARS)),
        Some(_) => {
            return Err(err_fmt(format_args!(
                "plugin '{}' violation 'code' must be a string or null",
                plugin_name
            )));
        }
    };
    let plugin_code = match raw_code {
        Some(c) if !c.trim().is_empty() => {
            if c.starts_with(plugin_name) && c.as_bytes().get(plugin_name.len()) == Some(&b':') {
                c
            } else {
                format!("{}:{}", plugin_name, c)
            }
        }
        _ => plugin_name.to_string(),
    };
    let layer = match opt_str_field(obj, "layer", 16)? {
        None => None,
        Some(s) => Some(Layer::from_str_name(&s).ok_or_else(|| {
            err_fmt(format_args!("plugin '{}' invalid layer '{}'", plugin_name, s))
        })?),
    };
    let pos = match obj.get("pos") {
        None | Some(Json::Null) => None,
        Some(v) => Some(parse_pt(v, "violation.pos")?),
    };
    let hint = match obj.get("hint") {
        None | Some(Json::Null) => None,
        Some(Json::Str(s)) => {
            let clean = sanitize_plugin_text(s, MAX_VIOLATION_TEXT_CHARS);
            if clean.is_empty() {
                None
            } else {
                Some(clean)
            }
        }
        Some(_) => {
            return Err(err_fmt(format_args!(
                "plugin '{}' violation 'hint' must be a string or null",
                plugin_name
            )));
        }
    };
    let refdes = opt_str_field(obj, "refdes", 64)?.map(|s| sanitize_plugin_text(&s, 64));
    let pad_id = opt_str_field(obj, "pad_id", 64)?.map(|s| sanitize_plugin_text(&s, 64));
    let net = opt_str_field(obj, "net", MAX_SPEC_STR_CHARS)?
        .map(|s| sanitize_plugin_text(&s, MAX_SPEC_STR_CHARS));

    Ok(DrcViolation {
        severity,
        kind: ViolationKind::Plugin,
        layer,
        pos,
        message,
        hint,
        refdes,
        pad_id,
        net,
        plugin_code: Some(plugin_code),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::{
        BoardOutline, DiffPair, Keepout, Net, NetClass, PadRef, PanelStyle, PlaneIntent,
        StackupKind, TrackSegment, Via, ViaKind,
    };
    use crate::json::parse_json;
    use std::sync::Arc;

    #[test]
    fn test_board_to_ir_json_6l_via_spans_all_vias_and_panel_expand() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(
            BoardOutline::rect(50_000_000, 40_000_000, 1_600_000, 1)
                .with_stackup(6, StackupKind::Jlc06161h3313),
        ));
        st.panel = Some(PanelConfig {
            cols: 2,
            rows: 1,
            rail_nm: 5_000_000,
            gap_nm: 0,
            style: PanelStyle::VScore,
        });
        let mut comp = Component {
            refdes: "U1".into(),
            footprint_name: "QFN16".into(),
            value: "IC".into(),
            lcsc: Some("C12345".into()),
            mpn: Some("TEST_IC".into()),
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Smd,
            dnp: false,
            side: Layer::Top,
            pos: Pt::new(15_000_000, 15_000_000),
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: Some(900_000),
            model3d: Some(Model3dRef {
                path: "${KICAD8_3DMODEL_DIR}/Package_DFN_QFN.3dshapes/QFN-16.step".into(),
                offset_nm: (100_000, -200_000, 50_000),
                rot_mdeg: (0, 0, 90_000),
            }),
            courtyard: RectNm::new(-2_000_000, -2_000_000, 2_000_000, 2_000_000),
            body: RectNm::new(-1_500_000, -1_500_000, 1_500_000, 1_500_000),
            pads: vec![Pad {
                id: "1".into(),
                pos: Pt::new(-1_000_000, 0),
                size: (400_000, 250_000),
                rot_mdeg: 0,
                shape: PadShape::RoundedRect { radius_nm: 50_000 },
                hole_type: HoleType::None,
                drill_nm: 0,
                slot_nm: None,
                mask_expansion_nm: Some(50_000),
                paste_apertures: vec![],
                pin_type: PinType::In,
                thermal_relief: true,
                fine_pitch: false,
            }],
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: vec![],
            courtyard_extra: Vec::new(),
            thermal_vias: vec![LocalThermalVia {
                local_pos: Pt::new(0, 0),
                drill_nm: 200_000,
                outer_dia_nm: 450_000,
                net: "GND".into(),
                tented_top: true,
                tented_bottom: true,
            }],
        };
        Arc::make_mut(&mut st.components).insert("U1".into(), comp.clone());
        comp.refdes = "U2_BOT".into();
        comp.side = Layer::Bottom;
        let bot_tvs = comp.world_thermal_vias();
        assert_eq!(bot_tvs[0].start_layer, Layer::Bottom);
        assert_eq!(bot_tvs[0].end_layer, Layer::Top);

        let mut v = Via::through(
            Pt::new(10_000_000, 20_000_000),
            100_000,
            250_000,
            "SIG".into(),
            CopperOrigin::Plugin,
        );
        v.start_layer = Layer::Top;
        v.end_layer = Layer::In1;
        v.kind = ViaKind::Micro;
        v.filled_capped = true;
        Arc::make_mut(&mut st.vias).push(v);
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::In3,
            a: Pt::new(1_000_000, 2_000_000),
            b: Pt::new(3_000_000, 4_000_000),
            width_nm: 150_000,
            net: "SIG".into(),
            origin: CopperOrigin::Plugin,
            locked: false,
        });
        Arc::make_mut(&mut st.diff_pairs).push(DiffPair {
            net_p: "DP".into(),
            net_n: "DN".into(),
            max_skew_nm: 250_000,
            gap_nm: Some(150_000),
            impedance_ohm: Some(90),
        });
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::In1,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 250_000,
            bounds: None,
            polygon: Vec::new(),
        });
        Arc::make_mut(&mut st.keepouts).push(Keepout {
            label: "KO1".into(),
            shape: KeepoutShape::Rect(RectNm::new(0, 0, 5_000_000, 5_000_000)),
            layers: KeepoutLayers::Mask(0b0001_0100),
            block_copper: true,
            block_vias: true,
            block_components: false,
            block_pour: true,
            owner_ref: None,
        });
        Arc::make_mut(&mut st.nets).insert(
            "SIG".into(),
            Net {
                name: "SIG".into(),
                pads: vec![PadRef::new("U1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );

        let streamed = board_to_ir_json_string(&st, false);
        assert_eq!(streamed, board_to_ir_json_string(&st, false)); // deterministic
        let reparsed = parse_json(&streamed).expect("board_ir_v1 must serialize to valid RFC 8259 JSON");
        assert_eq!(reparsed, board_to_ir_json(&st));
        assert_eq!(reparsed.get("ir_version").and_then(Json::as_i64), Some(1));
        let ol = reparsed.get("outline").unwrap();
        assert_eq!(ol.get("layer_count").and_then(Json::as_i64), Some(6));
        assert_eq!(ol.get("stackup").and_then(Json::as_str), Some("6l_3313"));
        assert_eq!(ol.get("dielectrics").and_then(Json::as_arr).unwrap().len(), 5);
        assert_eq!(
            reparsed
                .get("rules")
                .unwrap()
                .get("min_microvia_drill_to_drill_nm")
                .and_then(Json::as_i64),
            Some(200_000)
        );
        // Pad net and radius_nm + component model3d + diff_pair gap_nm/impedance_ohm
        let comp0 = &reparsed.get("components").and_then(Json::as_arr).unwrap()[0];
        let m3d = comp0.get("model3d").unwrap();
        assert_eq!(
            m3d.get("path").and_then(Json::as_str),
            Some("${KICAD8_3DMODEL_DIR}/Package_DFN_QFN.3dshapes/QFN-16.step")
        );
        assert_eq!(
            m3d.get("offset_nm").and_then(Json::as_arr).unwrap()[2].as_i64(),
            Some(50_000)
        );
        assert_eq!(
            m3d.get("rot_mdeg").and_then(Json::as_arr).unwrap()[2].as_i64(),
            Some(90_000)
        );
        let dp0 = &reparsed.get("diff_pairs").and_then(Json::as_arr).unwrap()[0];
        assert_eq!(dp0.get("gap_nm").and_then(Json::as_i64), Some(150_000));
        assert_eq!(dp0.get("impedance_ohm").and_then(Json::as_i64), Some(90));
        let pad0 = &comp0
            .get("pads")
            .and_then(Json::as_arr)
            .unwrap()[0];
        assert_eq!(pad0.get("net").and_then(Json::as_str), Some("SIG"));
        assert_eq!(pad0.get("radius_nm").and_then(Json::as_i64), Some(50_000));

        // Regular vias vs all_vias (with thermal:<ref>)
        let vias = reparsed.get("vias").and_then(Json::as_arr).unwrap();
        let all_vias = reparsed.get("all_vias").and_then(Json::as_arr).unwrap();
        assert_eq!(vias.len(), 1);
        assert_eq!(all_vias.len(), 2);
        assert_eq!(vias[0].get("start_layer").and_then(Json::as_str), Some("top"));
        assert_eq!(vias[0].get("end_layer").and_then(Json::as_str), Some("in1"));
        assert_eq!(vias[0].get("kind").and_then(Json::as_str), Some("micro"));
        assert_eq!(vias[0].get("filled_capped").and_then(Json::as_bool), Some(true));
        assert_eq!(vias[0].get("origin").and_then(Json::as_str), Some("plugin"));
        assert_eq!(all_vias[1].get("origin").and_then(Json::as_str), Some("thermal:U1"));
        let tr0 = &reparsed.get("tracks").and_then(Json::as_arr).unwrap()[0];
        assert_eq!(tr0.get("layer").and_then(Json::as_str), Some("in3"));

        // Panel-expanded mode expands 2x1 board while preserving panel config + vscore_lines
        let exp_str = board_to_ir_json_string(&st, true);
        let exp_j = parse_json(&exp_str).unwrap();
        assert_eq!(
            exp_j.get("panel").unwrap().get("cols").and_then(Json::as_i64),
            Some(2)
        );
        let exp_ol = exp_j.get("outline").unwrap();
        assert_eq!(exp_ol.get("width_nm").and_then(Json::as_i64), Some(110_000_000));
        assert!(!exp_ol
            .get("vscore_lines")
            .and_then(Json::as_arr)
            .unwrap()
            .is_empty());
    }

    #[test]
    fn test_component_from_spec_json_valid_and_guardrails() {
        let spec = parse_json(
            r#"{
                "refdes": "U1",
                "footprint_name": "BGA_2x2",
                "value": "TEST_IC",
                "lcsc": "C14663",
                "mpn": "STM32F103",
                "height_nm": 1200000,
                "model3d": {"path": "models/bga_2x2.step", "offset_nm": [0, 0, 100000], "rot_mdeg": [0, 0, 180000]},
                "cpl_rot_offset_mdeg": 90000,
                "body": [-1000000, -1000000, 1000000, 1000000],
                "courtyard": [-1250000, -1250000, 1250000, 1250000],
                "pads": [
                    {"id": "A1", "pos": [-400000, 400000], "size": [300000, 300000], "shape": "circle", "pin_type": "pwr_in"},
                    {"id": "A2", "pos": [400000, 400000], "size": [300000, 400000], "shape": "rounded_rect", "radius_nm": 50000},
                    {"id": "H1", "pos": [0, -400000], "size": [1000000, 1000000], "hole_type": "pth", "drill_nm": 500000, "slot_nm": [500000, 900000]}
                ],
                "pin_aliases": {"VCC": ["A1"], "SDA": "A2"},
                "silk": [{"kind": "line", "a": [-1000000, 1000000], "b": [1000000, 1000000], "width_nm": 150000}]
            }"#,
        )
        .unwrap();
        let c = component_from_spec_json(&spec).expect("valid component spec must parse");
        assert_eq!(c.footprint_name, "BGA_2x2");
        assert_eq!(c.height_nm, Some(1_200_000));
        assert_eq!(
            c.model3d,
            Some(Model3dRef {
                path: "models/bga_2x2.step".into(),
                offset_nm: (0, 0, 100_000),
                rot_mdeg: (0, 0, 180_000),
            })
        );
        assert_eq!(c.lcsc.as_deref(), Some("C14663"));
        assert_eq!(c.mpn.as_deref(), Some("STM32F103"));
        assert_eq!(c.cpl_rot_offset_mdeg, 90_000);
        assert_eq!(c.pads.len(), 3);
        assert_eq!(c.pads[2].slot_nm, Some((500_000, 900_000)));
        assert_eq!(c.pin_aliases["SDA"], vec!["A2"]);

        // Reject out-of-bounds coord, float (even 10.0), empty pads, duplicate pad ID, zero/huge size,
        // oversized radius, inverted body, huge height_nm, >128-char string
        for bad_json in [
            r#"{"footprint_name":"X","pads":[]}"#,
            r#"{"footprint_name":"X","pads":[{"id":"1","pos":[2000000000,0],"size":[100000,100000]}]}"#,
            r#"{"footprint_name":"X","pads":[{"id":"1","pos":[10.5,0],"size":[100000,100000]}]}"#,
            r#"{"footprint_name":"X","pads":[{"id":"1","pos":[10.0,0],"size":[100000,100000]}]}"#,
            r#"{"footprint_name":"X","pads":[{"id":"1","pos":[0,0],"size":[100000,100000]},{"id":"1","pos":[200000,0],"size":[100000,100000]}]}"#,
            r#"{"footprint_name":"X","pads":[{"id":" ","pos":[0,0],"size":[100000,100000]}]}"#,
            r#"{"footprint_name":"X","pads":[{"id":"1","pos":[0,0],"size":[0,100000]}]}"#,
            r#"{"footprint_name":"X","pads":[{"id":"1","pos":[0,0],"size":[200000001,100000]}]}"#,
            r#"{"footprint_name":"X","pads":[{"id":"1","pos":[0,0],"size":[200000,200000],"shape":"rounded_rect","radius_nm":150000}]}"#,
            r#"{"footprint_name":"X","body":[100,0,-100,100],"pads":[{"id":"1","pos":[0,0],"size":[100000,100000]}]}"#,
            r#"{"footprint_name":"X","height_nm":200000001,"pads":[{"id":"1","pos":[0,0],"size":[100000,100000]}]}"#,
            r#"{"footprint_name":"X","model3d":{"path":""},"pads":[{"id":"1","pos":[0,0],"size":[100000,100000]}]}"#,
            r#"{"footprint_name":"X","model3d":{"path":"bad(paren).step"},"pads":[{"id":"1","pos":[0,0],"size":[100000,100000]}]}"#,
            r#"{"footprint_name":"X","model3d":{"path":"ok.step","offset_nm":[0,0]},"pads":[{"id":"1","pos":[0,0],"size":[100000,100000]}]}"#,
        ] {
            let parsed = parse_json(bad_json).unwrap();
            assert!(
                component_from_spec_json(&parsed).is_err(),
                "expected rejection for {}",
                bad_json
            );
        }

        // Reject > 1024 pads
        let mut many_pads = Vec::with_capacity(MAX_SPEC_PADS + 1);
        for i in 0..=MAX_SPEC_PADS {
            many_pads.push(
                parse_json(&format!(
                    r#"{{"id":"P{}","pos":[0,0],"size":[100000,100000]}}"#,
                    i
                ))
                .unwrap(),
            );
        }
        let mut too_many = BTreeMap::new();
        too_many.insert("footprint_name".to_string(), Json::Str("BIG".to_string()));
        too_many.insert("pads".to_string(), Json::Arr(many_pads));
        assert!(component_from_spec_json(&Json::Obj(too_many)).is_err());

        // Reject > 512 silk primitives
        let mut too_many_silk = BTreeMap::new();
        too_many_silk.insert("footprint_name".to_string(), Json::Str("SILK".to_string()));
        too_many_silk.insert(
            "pads".to_string(),
            parse_json(r#"[{"id":"1","pos":[0,0],"size":[100000,100000]}]"#).unwrap(),
        );
        let silk_item =
            parse_json(r#"{"kind":"line","a":[0,0],"b":[100000,0],"width_nm":150000}"#).unwrap();
        too_many_silk.insert("silk".to_string(), Json::Arr(vec![silk_item; MAX_SPEC_SILK + 1]));
        assert!(component_from_spec_json(&Json::Obj(too_many_silk)).is_err());

        // Reject > 128-char string
        let long_str = "A".repeat(129);
        let mut bad_str = BTreeMap::new();
        bad_str.insert("footprint_name".to_string(), Json::Str(long_str));
        bad_str.insert(
            "pads".to_string(),
            parse_json(r#"[{"id":"1","pos":[0,0],"size":[100000,100000]}]"#).unwrap(),
        );
        assert!(component_from_spec_json(&Json::Obj(bad_str)).is_err());
    }

    #[test]
    fn test_violation_from_plugin_json() {
        let long_msg = format!("Alert\u{0007}\n\t{}", "x".repeat(300));
        let long_hint = format!("Fix\u{001b}{}", "y".repeat(300));
        let mut obj = BTreeMap::new();
        obj.insert("severity".into(), Json::Str("warning".into()));
        obj.insert("kind".into(), Json::Str("DrcClearance".into())); // MUST be ignored -> Plugin
        obj.insert("code".into(), Json::Str("MASK_SLIVER".into()));
        obj.insert("message".into(), Json::Str(long_msg));
        obj.insert("layer".into(), Json::Str("top".into()));
        obj.insert("pos".into(), parse_json("[12000000, 8000000]").unwrap());
        obj.insert("hint".into(), Json::Str(long_hint));
        obj.insert("refdes".into(), Json::Str("U1".into()));
        obj.insert("pad_id".into(), Json::Str("3".into()));
        obj.insert("net".into(), Json::Str("SDA".into()));

        let v = violation_from_plugin_json("mfg-dfm", &Json::Obj(obj)).unwrap();
        assert_eq!(v.severity, Severity::Warning);
        assert_eq!(v.kind, ViolationKind::Plugin);
        assert_eq!(v.plugin_code.as_deref(), Some("mfg-dfm:MASK_SLIVER"));
        assert_eq!(v.layer, Some(Layer::Top));
        assert_eq!(v.pos, Some(Pt::new(12_000_000, 8_000_000)));
        assert_eq!(v.message.chars().count(), 256);
        assert!(v.message.chars().all(|c| (c as u32) >= 0x20));
        assert_eq!(v.hint.as_deref().unwrap().chars().count(), 256);
        assert!(v.hint.as_deref().unwrap().chars().all(|c| (c as u32) >= 0x20));
        assert_eq!(v.refdes.as_deref(), Some("U1"));
        assert_eq!(v.pad_id.as_deref(), Some("3"));
        assert_eq!(v.net.as_deref(), Some("SDA"));

        // Reject bad severity and out-of-bounds pos
        let bad = parse_json(r#"{"severity":"fatal","message":"boom"}"#).unwrap();
        assert!(violation_from_plugin_json("mfg-dfm", &bad).is_err());
        let bad_pos = parse_json(r#"{"message":"boom","pos":[2000000000,0]}"#).unwrap();
        assert!(violation_from_plugin_json("mfg-dfm", &bad_pos).is_err());
    }

    #[test]
    fn test_r5_component_from_spec_strips_control_and_del_chars() {
        let mut obj = BTreeMap::new();
        obj.insert("refdes".into(), Json::Str("U\x071\x7f".into()));
        obj.insert("footprint_name".into(), Json::Str("QFN\x1b-16\n\x7f".into()));
        obj.insert("value".into(), Json::Str("10\r\tk\x01\x7f".into()));
        obj.insert("lcsc".into(), Json::Str("C12\x0034\x7f".into()));
        obj.insert("mpn".into(), Json::Str("MPN\x08-1\x7f".into()));
        obj.insert("sch_group".into(), Json::Str("PWR\x0c_A\x7f".into()));
        obj.insert(
            "pads".into(),
            parse_json(r#"[{"id":"1","pos":[0,0],"size":[500000,500000]}]"#).unwrap(),
        );
        let c = component_from_spec_json(&Json::Obj(obj)).unwrap();
        assert_eq!(c.refdes, "U1");
        assert_eq!(c.footprint_name, "QFN-16");
        assert_eq!(c.value, "10k");
        assert_eq!(c.lcsc.as_deref(), Some("C1234"));
        assert_eq!(c.mpn.as_deref(), Some("MPN-1"));
        assert_eq!(c.sch_group.as_deref(), Some("PWR_A"));

        // All-control footprint_name becomes empty and is rejected.
        let mut bad = BTreeMap::new();
        bad.insert("footprint_name".into(), Json::Str("\x01\x1b\x7f".into()));
        bad.insert(
            "pads".into(),
            parse_json(r#"[{"id":"1","pos":[0,0],"size":[500000,500000]}]"#).unwrap(),
        );
        assert!(component_from_spec_json(&Json::Obj(bad)).is_err());
    }
}
