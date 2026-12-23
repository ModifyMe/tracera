use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};

use tracera_core::json::{parse_json_with_limit, Json};
use tracera_core::{local_to_board, norm_mdeg, Pt};
use tracera_mcp::{ExportTarget, RenderView, Session};

const JSON_LIMIT: usize = 64 * 1024 * 1024;
const COPPER_Z_OFFSET_NM: i64 = 35_000;

static TMP_COUNTER: AtomicU64 = AtomicU64::new(0);

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(prefix: &str) -> Self {
        let id = TMP_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "tracera_accept_{}_{}_{}",
            prefix,
            std::process::id(),
            id
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("create temp dir");
        Self { path: dir }
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn tracera_bin() -> &'static str {
    env!("CARGO_BIN_EXE_tracera")
}

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .expect("canonicalize workspace root")
}

fn discover_trc_files(dir: &Path) -> Vec<PathBuf> {
    let mut files: Vec<PathBuf> = fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("failed to read {}: {}", dir.display(), e))
        .filter_map(|entry| {
            let p = entry.ok()?.path();
            if p.is_file() && p.extension().and_then(|s| s.to_str()) == Some("trc") {
                Some(p)
            } else {
                None
            }
        })
        .collect();
    files.sort();
    files
}

fn j_str<'a>(obj: &'a Json, key: &str) -> &'a str {
    obj.get(key)
        .and_then(|v| v.as_str())
        .unwrap_or_else(|| panic!("missing string key '{}' in {:?}", key, obj))
}

fn j_i64(obj: &Json, key: &str) -> i64 {
    obj.get(key)
        .and_then(|v| v.as_i64())
        .unwrap_or_else(|| panic!("missing i64 key '{}' in {:?}", key, obj))
}

fn j_bool(obj: &Json, key: &str) -> bool {
    obj.get(key)
        .and_then(|v| v.as_bool())
        .unwrap_or_else(|| panic!("missing bool key '{}' in {:?}", key, obj))
}

fn j_num(val: &Json) -> f64 {
    match val {
        Json::Num(n) => *n,
        Json::Int(i) => *i as f64,
        other => panic!("expected JSON number, got {:?}", other),
    }
}

fn j_pt(obj: &Json, key: &str) -> [i64; 2] {
    let arr = obj
        .get(key)
        .and_then(|v| v.as_arr())
        .unwrap_or_else(|| panic!("missing point array '{}' in {:?}", key, obj));
    assert_eq!(arr.len(), 2, "point '{}' must have 2 elements", key);
    [
        arr[0].as_i64().expect("pt[0] i64"),
        arr[1].as_i64().expect("pt[1] i64"),
    ]
}

fn parse_jsonl(content: &str) -> Vec<Json> {
    let mut events = Vec::new();
    for (idx, line) in content.lines().enumerate() {
        assert!(
            !line.trim().is_empty(),
            "unexpected blank line {} in JSONL",
            idx
        );
        let val = parse_json_with_limit(line, JSON_LIMIT)
            .unwrap_or_else(|e| panic!("invalid JSON on line {}: {}", idx, e.msg));
        events.push(val);
    }
    events
}

#[derive(Debug, Clone, PartialEq)]
struct PadLocalSpec {
    id: String,
    pos: [i64; 2],
    size: [i64; 2],
    rot_mdeg: i32,
    shape: String,
    radius_nm: i64,
    hole_type: String,
    drill_nm: i64,
    slot_nm: Json,
    mask_expansion_nm: Json,
    paste_apertures: Json,
    pin_type: String,
    thermal_relief: bool,
    fine_pitch: bool,
}

impl PadLocalSpec {
    fn from_json(p: &Json) -> Self {
        Self {
            id: j_str(p, "id").to_string(),
            pos: j_pt(p, "pos"),
            size: j_pt(p, "size"),
            rot_mdeg: j_i64(p, "rot_mdeg") as i32,
            shape: j_str(p, "shape").to_string(),
            radius_nm: j_i64(p, "radius_nm"),
            hole_type: j_str(p, "hole_type").to_string(),
            drill_nm: j_i64(p, "drill_nm"),
            slot_nm: p.get("slot_nm").cloned().unwrap_or(Json::Null),
            mask_expansion_nm: p.get("mask_expansion_nm").cloned().unwrap_or(Json::Null),
            paste_apertures: p
                .get("paste_apertures")
                .cloned()
                .unwrap_or_else(|| Json::Arr(Vec::new())),
            pin_type: j_str(p, "pin_type").to_string(),
            thermal_relief: j_bool(p, "thermal_relief"),
            fine_pitch: j_bool(p, "fine_pitch"),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
struct ReplayedComponent {
    refdes: String,
    footprint_name: String,
    value: String,
    side: String,
    pos: [i64; 2],
    rot_mdeg: i32,
    pads: Vec<PadLocalSpec>,
}

impl ReplayedComponent {
    fn from_json(c: &Json) -> Self {
        let pads = c
            .get("pads")
            .and_then(|v| v.as_arr())
            .expect("component.pads array")
            .iter()
            .map(PadLocalSpec::from_json)
            .collect();
        Self {
            refdes: j_str(c, "refdes").to_string(),
            footprint_name: j_str(c, "footprint_name").to_string(),
            value: j_str(c, "value").to_string(),
            side: j_str(c, "side").to_string(),
            pos: j_pt(c, "pos"),
            rot_mdeg: j_i64(c, "rot_mdeg") as i32,
            pads,
        }
    }

    fn expected_pad_world_pos(&self, pad: &PadLocalSpec) -> [i64; 2] {
        let w = local_to_board(
            Pt::new(pad.pos[0], pad.pos[1]),
            Pt::new(self.pos[0], self.pos[1]),
            self.rot_mdeg,
            self.side == "bottom",
        );
        [w.x, w.y]
    }

    fn expected_pad_world_rot(&self, pad: &PadLocalSpec) -> i32 {
        let r = if self.side == "bottom" {
            self.rot_mdeg - pad.rot_mdeg
        } else {
            self.rot_mdeg + pad.rot_mdeg
        };
        norm_mdeg(r)
    }
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
struct TrackKey {
    net: String,
    layer: String,
    width_nm: i64,
    a: [i64; 2],
    b: [i64; 2],
    origin: String,
    locked: bool,
}

impl TrackKey {
    fn from_json(t: &Json) -> Self {
        Self {
            net: j_str(t, "net").to_string(),
            layer: j_str(t, "layer").to_string(),
            width_nm: j_i64(t, "width_nm"),
            a: j_pt(t, "a"),
            b: j_pt(t, "b"),
            origin: j_str(t, "origin").to_string(),
            locked: j_bool(t, "locked"),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
struct ViaKey {
    net: String,
    pos: [i64; 2],
    drill_nm: i64,
    outer_dia_nm: i64,
    start_layer: String,
    end_layer: String,
    kind: String,
    origin: String,
    tented_top: bool,
    tented_bottom: bool,
    locked: bool,
    filled_capped: bool,
}

impl ViaKey {
    fn from_json(v: &Json) -> Self {
        Self {
            net: j_str(v, "net").to_string(),
            pos: j_pt(v, "pos"),
            drill_nm: j_i64(v, "drill_nm"),
            outer_dia_nm: j_i64(v, "outer_dia_nm"),
            start_layer: j_str(v, "start_layer").to_string(),
            end_layer: j_str(v, "end_layer").to_string(),
            kind: j_str(v, "kind").to_string(),
            origin: j_str(v, "origin").to_string(),
            tented_top: j_bool(v, "tented_top"),
            tented_bottom: j_bool(v, "tented_bottom"),
            locked: j_bool(v, "locked"),
            filled_capped: j_bool(v, "filled_capped"),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
struct ReplayedPour {
    layer: String,
    net: String,
    clearance_nm: i64,
    shapes: Vec<Json>,
    spokes: Vec<Json>,
}

#[derive(Default)]
struct ReplayedBoard {
    components: BTreeMap<String, ReplayedComponent>,
    tracks_by_net: BTreeMap<String, Vec<TrackKey>>,
    vias_by_net: BTreeMap<String, Vec<ViaKey>>,
    pours: BTreeMap<(String, String), ReplayedPour>,
}

impl ReplayedBoard {
    fn apply_event(&mut self, ev: &Json, ctx: &str) {
        match j_str(ev, "t") {
            "part" => {
                let comp = ReplayedComponent::from_json(ev);
                self.components.insert(comp.refdes.clone(), comp);
            }
            "move" => {
                let refdes = j_str(ev, "ref");
                let from = j_pt(ev, "from");
                let to = j_pt(ev, "to");
                let rot_from = j_i64(ev, "rot_from") as i32;
                let rot_to = j_i64(ev, "rot_to") as i32;
                let comp = self.components.get_mut(refdes).unwrap_or_else(|| {
                    panic!(
                        "{}: move event references unknown component '{}' (n={})",
                        ctx,
                        refdes,
                        j_i64(ev, "n")
                    )
                });
                assert_eq!(
                    comp.pos, from,
                    "{}: move.from mismatch for '{}' at n={}",
                    ctx,
                    refdes,
                    j_i64(ev, "n")
                );
                assert_eq!(
                    comp.rot_mdeg, rot_from,
                    "{}: move.rot_from mismatch for '{}' at n={}",
                    ctx,
                    refdes,
                    j_i64(ev, "n")
                );
                comp.pos = to;
                comp.rot_mdeg = rot_to;
            }
            "gone" => {
                let refdes = j_str(ev, "ref");
                let removed = self.components.remove(refdes);
                assert!(
                    removed.is_some(),
                    "{}: gone event references unknown component '{}' at n={}",
                    ctx,
                    refdes,
                    j_i64(ev, "n")
                );
            }
            "commit" => {
                let net = j_str(ev, "net").to_string();
                let tracks: Vec<TrackKey> = ev
                    .get("tracks")
                    .and_then(|v| v.as_arr())
                    .expect("commit.tracks array")
                    .iter()
                    .map(TrackKey::from_json)
                    .collect();
                let vias: Vec<ViaKey> = ev
                    .get("vias")
                    .and_then(|v| v.as_arr())
                    .expect("commit.vias array")
                    .iter()
                    .map(ViaKey::from_json)
                    .collect();
                for t in &tracks {
                    assert_eq!(t.net, net, "{}: commit track net mismatch", ctx);
                }
                for v in &vias {
                    assert_eq!(v.net, net, "{}: commit via net mismatch", ctx);
                }
                if tracks.is_empty() && vias.is_empty() {
                    self.tracks_by_net.remove(&net);
                    self.vias_by_net.remove(&net);
                } else {
                    self.tracks_by_net.insert(net.clone(), tracks);
                    self.vias_by_net.insert(net, vias);
                }
            }
            "pour" => {
                let layer = j_str(ev, "layer").to_string();
                let net = j_str(ev, "net").to_string();
                let clearance_nm = j_i64(ev, "clearance_nm");
                let shapes = ev
                    .get("polygons")
                    .and_then(|v| v.as_arr())
                    .expect("pour.polygons array")
                    .to_vec();
                let spokes = ev
                    .get("spokes")
                    .and_then(|v| v.as_arr())
                    .expect("pour.spokes array")
                    .to_vec();
                let key = (layer.clone(), net.clone());
                if shapes.is_empty() && spokes.is_empty() {
                    self.pours.remove(&key);
                } else {
                    self.pours.insert(
                        key,
                        ReplayedPour {
                            layer,
                            net,
                            clearance_nm,
                            shapes,
                            spokes,
                        },
                    );
                }
            }
            _ => {}
        }
    }

    fn assert_matches_end_board(&self, end_board: &Json, ctx: &str) {
        // 1. Components
        let end_comps_arr = end_board
            .get("components")
            .and_then(|v| v.as_arr())
            .expect("end.board.components array");
        let mut end_comps: BTreeMap<String, (&Json, ReplayedComponent)> = BTreeMap::new();
        for c in end_comps_arr {
            let parsed = ReplayedComponent::from_json(c);
            let prev = end_comps.insert(parsed.refdes.clone(), (c, parsed));
            assert!(prev.is_none(), "{}: duplicate component in end.board", ctx);
        }

        let replayed_refs: BTreeSet<&String> = self.components.keys().collect();
        let end_refs: BTreeSet<&String> = end_comps.keys().collect();
        assert_eq!(
            replayed_refs, end_refs,
            "{}: component refdes set mismatch between replay and end.board",
            ctx
        );

        for (refdes, rcomp) in &self.components {
            let (raw_end_c, ecomp) = &end_comps[refdes];
            assert_eq!(
                rcomp, ecomp,
                "{}: component '{}' mismatch between replay and end.board",
                ctx, refdes
            );
            // Also verify derived pad world_pos and world_rot_mdeg match after any moves!
            let raw_pads = raw_end_c
                .get("pads")
                .and_then(|v| v.as_arr())
                .expect("end component pads");
            for (pad_spec, raw_pad) in rcomp.pads.iter().zip(raw_pads.iter()) {
                assert_eq!(
                    rcomp.expected_pad_world_pos(pad_spec),
                    j_pt(raw_pad, "world_pos"),
                    "{}: component '{}' pad '{}' world_pos mismatch",
                    ctx,
                    refdes,
                    pad_spec.id
                );
                assert_eq!(
                    rcomp.expected_pad_world_rot(pad_spec),
                    j_i64(raw_pad, "world_rot_mdeg") as i32,
                    "{}: component '{}' pad '{}' world_rot_mdeg mismatch",
                    ctx,
                    refdes,
                    pad_spec.id
                );
            }
        }

        // 2. Tracks (exact multiset)
        let mut replayed_tracks: Vec<TrackKey> = self
            .tracks_by_net
            .values()
            .flat_map(|v| v.iter().cloned())
            .collect();
        replayed_tracks.sort();

        let mut end_tracks: Vec<TrackKey> = end_board
            .get("tracks")
            .and_then(|v| v.as_arr())
            .expect("end.board.tracks array")
            .iter()
            .map(TrackKey::from_json)
            .collect();
        end_tracks.sort();

        assert_eq!(
            replayed_tracks, end_tracks,
            "{}: tracks mismatch between replay and end.board",
            ctx
        );

        // 3. Vias (exact multiset against end.board.vias)
        let mut replayed_vias: Vec<ViaKey> = self
            .vias_by_net
            .values()
            .flat_map(|v| v.iter().cloned())
            .collect();
        replayed_vias.sort();

        let mut end_vias: Vec<ViaKey> = end_board
            .get("vias")
            .and_then(|v| v.as_arr())
            .expect("end.board.vias array")
            .iter()
            .map(ViaKey::from_json)
            .collect();
        end_vias.sort();

        assert_eq!(
            replayed_vias, end_vias,
            "{}: vias mismatch between replay and end.board",
            ctx
        );

        // 4. Pours (grouped by (layer, net) matching TraceRecorder::sync_final_state)
        let mut end_pours: BTreeMap<(String, String), ReplayedPour> = BTreeMap::new();
        for p in end_board
            .get("pours")
            .and_then(|v| v.as_arr())
            .expect("end.board.pours array")
        {
            let layer = j_str(p, "layer").to_string();
            let net = j_str(p, "net").to_string();
            let clearance_nm = j_i64(p, "clearance_nm");
            let shapes = p
                .get("shapes")
                .and_then(|v| v.as_arr())
                .expect("end pour.shapes")
                .to_vec();
            let spokes = p
                .get("spokes")
                .and_then(|v| v.as_arr())
                .expect("end pour.spokes")
                .to_vec();
            if shapes.is_empty() && spokes.is_empty() {
                continue;
            }
            let key = (layer.clone(), net.clone());
            match end_pours.get_mut(&key) {
                Some(existing) => {
                    existing.shapes.extend(shapes);
                    existing.spokes.extend(spokes);
                }
                None => {
                    end_pours.insert(
                        key,
                        ReplayedPour {
                            layer,
                            net,
                            clearance_nm,
                            shapes,
                            spokes,
                        },
                    );
                }
            }
        }

        assert_eq!(
            self.pours, end_pours,
            "{}: pours mismatch between replay and end.board",
            ctx
        );
    }
}

fn normalize_end_ms_in_jsonl(jsonl: &str) -> String {
    let mut lines: Vec<String> = jsonl.lines().map(String::from).collect();
    assert!(!lines.is_empty(), "JSONL cannot be empty");
    let last = lines.last_mut().unwrap();
    let needle = ",\"ms\":";
    let idx = last
        .find(needle)
        .expect("end event must contain ,\"ms\": field");
    let after_key = idx + needle.len();
    let end_digits = last[after_key..]
        .find(|c: char| !c.is_ascii_digit())
        .map(|off| after_key + off)
        .expect("expected delimiter after end.ms");
    assert!(end_digits > after_key, "end.ms must have digits");
    last.replace_range(after_key..end_digits, "0");
    let mut out = lines.join("\n");
    if jsonl.ends_with('\n') {
        out.push('\n');
    }
    out
}

#[test]
fn test_replay_invariant_across_all_exercises_and_examples() {
    let root = workspace_root();
    let mut boards = discover_trc_files(&root.join("exercises"));
    boards.extend(discover_trc_files(&root.join("examples")));
    assert!(
        boards.len() >= 11,
        "expected at least 11 boards across exercises/ and examples/, found {}",
        boards.len()
    );

    let tmp = TempDir::new("replay_all");

    for board_path in &boards {
        let name = board_path
            .file_name()
            .and_then(|s| s.to_str())
            .expect("board filename");
        let trace_path = tmp.path().join(format!("{}.jsonl", name));
        let out = Command::new(tracera_bin())
            .args([
                "eval",
                "--trace",
                trace_path.to_str().unwrap(),
                board_path.to_str().unwrap(),
            ])
            .output()
            .expect("spawn tracera eval");
        assert!(
            out.status.success(),
            "tracera eval failed on {}: stdout={} stderr={}",
            name,
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );

        let content = fs::read_to_string(&trace_path)
            .unwrap_or_else(|e| panic!("failed to read trace for {}: {}", name, e));
        let events = parse_jsonl(&content);
        assert!(
            events.len() >= 2,
            "{}: trace must have at least begin and end",
            name
        );

        // Monotonic n = 0..events.len()
        for (idx, ev) in events.iter().enumerate() {
            assert_eq!(
                j_i64(ev, "n"),
                idx as i64,
                "{}: non-monotonic n at line {}",
                name,
                idx
            );
        }

        // First event = begin(v=1, rev=1)
        let first = &events[0];
        assert_eq!(j_str(first, "t"), "begin", "{}: first event must be begin", name);
        assert_eq!(j_i64(first, "v"), 1, "{}: begin.v must be 1", name);
        assert_eq!(j_i64(first, "rev"), 1, "{}: begin.rev must be 1", name);

        // Last event = end(ok=true, board present)
        let last = events.last().unwrap();
        assert_eq!(j_str(last, "t"), "end", "{}: last event must be end", name);
        assert!(j_bool(last, "ok"), "{}: end.ok must be true", name);
        assert_eq!(
            last.get("error"),
            Some(&Json::Null),
            "{}: end.error must be null on success",
            name
        );
        let end_board = last.get("board").expect("end.board must be present");
        assert_eq!(j_i64(end_board, "ir_version"), 1);

        // Replay all events and verify exact parity with end.board
        let mut replayed = ReplayedBoard::default();
        for ev in &events {
            replayed.apply_event(ev, name);
        }
        replayed.assert_matches_end_board(end_board, name);
    }
}

#[test]
fn test_real_ripup_and_reroute_in_exercises() {
    let root = workspace_root();
    let exercises = discover_trc_files(&root.join("exercises"));
    assert!(
        !exercises.is_empty(),
        "expected exercises/*.trc to be non-empty"
    );

    let tmp = TempDir::new("ripup");
    let mut observed: Vec<String> = Vec::new();

    for ex_path in &exercises {
        let name = ex_path.file_name().unwrap().to_str().unwrap().to_string();
        let trace_path = tmp.path().join(format!("{}.jsonl", name));
        let out = Command::new(tracera_bin())
            .args([
                "eval",
                "--trace",
                trace_path.to_str().unwrap(),
                ex_path.to_str().unwrap(),
            ])
            .output()
            .expect("spawn tracera eval");
        assert!(out.status.success(), "eval failed on {}", name);

        let content = fs::read_to_string(&trace_path).expect("read trace");
        let events = parse_jsonl(&content);

        let mut rip_counts: BTreeMap<String, usize> = BTreeMap::new();
        let mut route_counts: BTreeMap<String, usize> = BTreeMap::new();
        let mut total_rips = 0usize;
        let mut total_routes = 0usize;

        for ev in &events {
            match j_str(ev, "t") {
                "rip" => {
                    total_rips += 1;
                    *rip_counts.entry(j_str(ev, "net").to_string()).or_default() += 1;
                }
                "route" => {
                    total_routes += 1;
                    *route_counts.entry(j_str(ev, "net").to_string()).or_default() += 1;
                }
                _ => {}
            }
        }

        let mut rerouted_nets = Vec::new();
        for (net, rips) in &rip_counts {
            let routes = route_counts.get(net).copied().unwrap_or(0);
            if *rips >= 1 && routes >= 2 {
                rerouted_nets.push((net.clone(), *rips, routes));
            }
        }
        if !rerouted_nets.is_empty() {
            println!(
                "Rip-up & reroute observed in {}: total_rips={}, total_routes={}, nets={:?}",
                name, total_rips, total_routes, rerouted_nets
            );
            observed.push(name);
        }
    }

    assert!(
        !observed.is_empty(),
        "expected at least one exercise in exercises/*.trc to emit >= 1 rip event and >= 2 route events for that same net"
    );
}

#[test]
fn test_byte_identical_outputs_with_vs_without_trace() {
    let root = workspace_root();
    let board = root.join("exercises/ex05_usbc_pro_controller.trc");
    let tmp = TempDir::new("byte_identical");
    let dir_plain = tmp.path().join("plain");
    let dir_traced = tmp.path().join("traced");
    fs::create_dir_all(&dir_plain).unwrap();
    fs::create_dir_all(&dir_traced).unwrap();

    let trace_file = tmp.path().join("ex05.jsonl");

    // 1. Standard exports: gerbers (.zip), kicad (.kicad_pcb), legacy gltf (.gltf), svg (--draw)
    let out_plain = Command::new(tracera_bin())
        .args([
            "eval",
            "--out",
            dir_plain.join("board_gerbers.zip").to_str().unwrap(),
            "--kicad",
            dir_plain.join("board.kicad_pcb").to_str().unwrap(),
            "--gltf",
            dir_plain.join("board.gltf").to_str().unwrap(),
            "--draw",
            dir_plain.join("blueprint.svg").to_str().unwrap(),
            board.to_str().unwrap(),
        ])
        .output()
        .expect("run plain eval");
    assert!(
        out_plain.status.success(),
        "plain eval failed: {}",
        String::from_utf8_lossy(&out_plain.stderr)
    );

    let out_traced = Command::new(tracera_bin())
        .args([
            "eval",
            "--out",
            dir_traced.join("board_gerbers.zip").to_str().unwrap(),
            "--kicad",
            dir_traced.join("board.kicad_pcb").to_str().unwrap(),
            "--gltf",
            dir_traced.join("board.gltf").to_str().unwrap(),
            "--draw",
            dir_traced.join("blueprint.svg").to_str().unwrap(),
            "--trace",
            trace_file.to_str().unwrap(),
            board.to_str().unwrap(),
        ])
        .output()
        .expect("run traced eval");
    assert!(
        out_traced.status.success(),
        "traced eval failed: {}",
        String::from_utf8_lossy(&out_traced.stderr)
    );
    assert!(trace_file.exists(), "trace file must be created");

    for fname in [
        "board_gerbers.zip",
        "board.kicad_pcb",
        "board.gltf",
        "blueprint.svg",
    ] {
        let a = fs::read(dir_plain.join(fname))
            .unwrap_or_else(|e| panic!("read plain {}: {}", fname, e));
        let b = fs::read(dir_traced.join(fname))
            .unwrap_or_else(|e| panic!("read traced {}: {}", fname, e));
        assert!(!a.is_empty(), "{} must be non-empty", fname);
        assert_eq!(
            a, b,
            "{} must be 100% byte-for-byte identical with vs without --trace",
            fname
        );
    }

    // 2. Also verify --gltf --gltf-parts is 100% byte-for-byte identical with vs without --trace
    let trace_file_parts = tmp.path().join("ex05_parts.jsonl");
    let out_plain_parts = Command::new(tracera_bin())
        .args([
            "eval",
            "--gltf",
            dir_plain.join("board_parts.gltf").to_str().unwrap(),
            "--gltf-parts",
            board.to_str().unwrap(),
        ])
        .output()
        .expect("run plain --gltf-parts eval");
    assert!(out_plain_parts.status.success());

    let out_traced_parts = Command::new(tracera_bin())
        .args([
            "eval",
            "--gltf",
            dir_traced.join("board_parts.gltf").to_str().unwrap(),
            "--gltf-parts",
            "--trace",
            trace_file_parts.to_str().unwrap(),
            board.to_str().unwrap(),
        ])
        .output()
        .expect("run traced --gltf-parts eval");
    assert!(out_traced_parts.status.success());

    let gp_a = fs::read(dir_plain.join("board_parts.gltf")).expect("read plain parts gltf");
    let gp_b = fs::read(dir_traced.join("board_parts.gltf")).expect("read traced parts gltf");
    assert!(!gp_a.is_empty());
    assert_eq!(
        gp_a, gp_b,
        "--gltf --gltf-parts must be 100% byte-for-byte identical with vs without --trace"
    );
}

#[test]
fn test_trace_determinism_byte_identical_after_ms_normalization() {
    let root = workspace_root();
    let board = root.join("exercises/ex05_usbc_pro_controller.trc");
    let tmp = TempDir::new("determinism");
    let t1 = tmp.path().join("run1.jsonl");
    let t2 = tmp.path().join("run2.jsonl");

    for path in [&t1, &t2] {
        let out = Command::new(tracera_bin())
            .args([
                "eval",
                "--trace",
                path.to_str().unwrap(),
                board.to_str().unwrap(),
            ])
            .output()
            .expect("spawn tracera eval");
        assert!(out.status.success());
    }

    let raw1 = fs::read_to_string(&t1).expect("read run1");
    let raw2 = fs::read_to_string(&t2).expect("read run2");
    let norm1 = normalize_end_ms_in_jsonl(&raw1);
    let norm2 = normalize_end_ms_in_jsonl(&raw2);

    assert_eq!(
        norm1.as_bytes(),
        norm2.as_bytes(),
        "two --trace runs on ex05 must be 100% byte-for-byte identical after normalizing end.ms to 0"
    );
}

#[test]
fn test_error_script_trace() {
    let tmp = TempDir::new("error_trace");
    let bad_trc = tmp.path().join("bad.trc");
    let trace_path = tmp.path().join("bad.jsonl");
    fs::write(
        &bad_trc,
        "board(20, 20)\nR1 = res(\"0603\", \"10k\") | at(8, 10)\nnonexistent_op(42)\n",
    )
    .expect("write bad.trc");

    let out = Command::new(tracera_bin())
        .args([
            "eval",
            "--trace",
            trace_path.to_str().unwrap(),
            bad_trc.to_str().unwrap(),
        ])
        .output()
        .expect("spawn tracera eval on bad script");

    assert!(
        !out.status.success(),
        "CLI must exit with non-zero status on eval error"
    );
    assert!(
        trace_path.exists(),
        "trace file must still be written on eval error"
    );

    let content = fs::read_to_string(&trace_path).expect("read error trace");
    let events = parse_jsonl(&content);
    assert!(events.len() >= 2, "error trace must have begin and end");
    for (idx, ev) in events.iter().enumerate() {
        assert_eq!(j_i64(ev, "n"), idx as i64);
    }
    assert_eq!(j_str(&events[0], "t"), "begin");
    assert_eq!(j_i64(&events[0], "v"), 1);
    assert_eq!(j_i64(&events[0], "rev"), 1);

    let last = events.last().unwrap();
    assert_eq!(j_str(last, "t"), "end");
    assert!(!j_bool(last, "ok"), "end.ok must be false on error");
    let err_msg = j_str(last, "error");
    assert!(
        !err_msg.trim().is_empty(),
        "end.error must be a non-empty string"
    );
    assert_eq!(j_i64(last.get("board").expect("end.board"), "ir_version"), 1);
}

#[test]
fn test_mcp_multi_turn_session_trace_flushing_deltas_and_undo() {
    let tmp = TempDir::new("mcp_trace");
    let trace_dir = tmp.path().join("traces");
    let work_dir = tmp.path().join("work");
    fs::create_dir_all(&work_dir).unwrap();

    let mut child = Command::new(tracera_bin())
        .args([
            "mcp",
            "--root",
            work_dir.to_str().unwrap(),
            "--trace-dir",
            trace_dir.to_str().unwrap(),
        ])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn tracera mcp");

    let mut stdin = child.stdin.take().expect("child stdin");
    let stdout = child.stdout.take().expect("child stdout");
    let mut reader = BufReader::new(stdout);

    fn send_and_recv(
        stdin: &mut std::process::ChildStdin,
        reader: &mut BufReader<std::process::ChildStdout>,
        req: &str,
    ) -> Json {
        writeln!(stdin, "{}", req).expect("write jsonrpc request");
        stdin.flush().expect("flush stdin");
        let mut resp_line = String::new();
        let n = reader
            .read_line(&mut resp_line)
            .expect("read jsonrpc response");
        assert!(n > 0, "unexpected EOF from tracera mcp");
        parse_json_with_limit(resp_line.trim_end(), JSON_LIMIT).expect("valid jsonrpc response")
    }

    // 1. initialize
    let init_resp = send_and_recv(
        &mut stdin,
        &mut reader,
        r#"{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05","capabilities":{},"clientInfo":{"name":"acceptance","version":"1.0"}}}"#,
    );
    assert!(
        init_resp.get("result").is_some() && init_resp.get("error").is_none(),
        "initialize failed: {:?}",
        init_resp
    );

    // 2. notifications/initialized (notification -> no response)
    writeln!(
        stdin,
        r#"{{"jsonrpc":"2.0","method":"notifications/initialized","params":{{}}}}"#
    )
    .expect("write initialized notification");
    stdin.flush().expect("flush notification");

    // 3. tools/list -> assert strictly 4 tools
    let list_resp = send_and_recv(
        &mut stdin,
        &mut reader,
        r#"{"jsonrpc":"2.0","id":2,"method":"tools/list","params":{}}"#,
    );
    let tools = list_resp
        .get("result")
        .and_then(|r| r.get("tools"))
        .and_then(|t| t.as_arr())
        .expect("tools/list result.tools array");
    assert_eq!(tools.len(), 4, "MCP server must expose strictly 4 tools");
    let tool_names: BTreeSet<&str> = tools.iter().map(|t| j_str(t, "name")).collect();
    assert_eq!(
        tool_names,
        BTreeSet::from(["eval", "inspect", "tx", "export"])
    );

    let find_single_trace_file = || -> PathBuf {
        let files: Vec<PathBuf> = fs::read_dir(&trace_dir)
            .expect("read trace_dir")
            .filter_map(|e| {
                let p = e.ok()?.path();
                if p.extension().and_then(|s| s.to_str()) == Some("jsonl") {
                    Some(p)
                } else {
                    None
                }
            })
            .collect();
        assert_eq!(
            files.len(),
            1,
            "expected strictly ONE .jsonl session file in --trace-dir, found {:?}",
            files
        );
        files[0].clone()
    };

    // 4. Rev 1: eval with R1, R2, C1
    let rev1_code = concat!(
        "board(30, 20)\n",
        "R1 = res(\"0603\", \"10k\") | at(6, 10)\n",
        "R2 = res(\"0603\", \"10k\") | at(15, 10)\n",
        "C1 = cap(\"0603\", \"100nF\") | at(24, 10)\n",
        "net(\"SIG\", [R1.1, R2.1, C1.1])\n",
        "net(\"GND\", [R1.2, R2.2, C1.2])\n",
        "autoroute()\n",
    );
    let rev1_req = Json::Obj(BTreeMap::from([
        ("jsonrpc".into(), Json::Str("2.0".into())),
        ("id".into(), Json::Int(3)),
        ("method".into(), Json::Str("tools/call".into())),
        (
            "params".into(),
            Json::Obj(BTreeMap::from([
                ("name".into(), Json::Str("eval".into())),
                (
                    "arguments".into(),
                    Json::Obj(BTreeMap::from([
                        ("code".into(), Json::Str(rev1_code.into())),
                        ("strict".into(), Json::Bool(false)),
                    ])),
                ),
            ])),
        ),
    ]));
    let rev1_resp = send_and_recv(&mut stdin, &mut reader, &rev1_req.to_json_line());
    assert!(
        !j_bool(rev1_resp.get("result").unwrap(), "isError"),
        "Rev 1 eval failed: {:?}",
        rev1_resp
    );

    // Immediately inspect trace_dir BEFORE sending Rev 2 -> must already be flushed!
    let session_file = find_single_trace_file();
    let rev1_events = parse_jsonl(&fs::read_to_string(&session_file).expect("read rev1 trace"));
    assert!(rev1_events.len() >= 5);
    for (idx, ev) in rev1_events.iter().enumerate() {
        assert_eq!(j_i64(ev, "n"), idx as i64);
    }
    assert_eq!(j_str(&rev1_events[0], "t"), "begin");
    assert_eq!(j_i64(&rev1_events[0], "rev"), 1);
    let rev1_last = rev1_events.last().unwrap();
    assert_eq!(j_str(rev1_last, "t"), "end");
    assert!(j_bool(rev1_last, "ok"));
    let rev1_board = rev1_last.get("board").unwrap().clone();
    let rev1_len = rev1_events.len();

    // 5. Rev 2: incremental MCP edit — keep R1 and C1 untouched; update R2's value and add R3
    let rev2_code = concat!(
        "R2 | value(\"4.7k\")\n",
        "R3 = res(\"0603\", \"1k\") | at(15, 15)\n",
        "net(\"SIG\", [R1.1, R2.1, C1.1, R3.1])\n",
        "net(\"GND\", [R1.2, R2.2, C1.2, R3.2])\n",
        "autoroute()\n",
    );
    let rev2_req = Json::Obj(BTreeMap::from([
        ("jsonrpc".into(), Json::Str("2.0".into())),
        ("id".into(), Json::Int(4)),
        ("method".into(), Json::Str("tools/call".into())),
        (
            "params".into(),
            Json::Obj(BTreeMap::from([
                ("name".into(), Json::Str("eval".into())),
                (
                    "arguments".into(),
                    Json::Obj(BTreeMap::from([
                        ("code".into(), Json::Str(rev2_code.into())),
                        ("strict".into(), Json::Bool(false)),
                    ])),
                ),
            ])),
        ),
    ]));
    let rev2_resp = send_and_recv(&mut stdin, &mut reader, &rev2_req.to_json_line());
    assert!(
        !j_bool(rev2_resp.get("result").unwrap(), "isError"),
        "Rev 2 eval failed: {:?}",
        rev2_resp
    );

    // Immediately inspect the SAME session file before sending undo
    assert_eq!(find_single_trace_file(), session_file);
    let rev2_all = parse_jsonl(&fs::read_to_string(&session_file).expect("read rev2 trace"));
    assert!(rev2_all.len() > rev1_len, "Rev 2 must append events");
    for (idx, ev) in rev2_all.iter().enumerate() {
        assert_eq!(j_i64(ev, "n"), idx as i64);
    }

    let rev2_slice = &rev2_all[rev1_len..];
    assert_eq!(j_str(&rev2_slice[0], "t"), "begin");
    assert_eq!(j_i64(&rev2_slice[0], "rev"), 2);
    assert_eq!(j_str(rev2_slice.last().unwrap(), "t"), "end");
    assert!(j_bool(rev2_slice.last().unwrap(), "ok"));

    // Verify Rev 2 emits ONLY the delta: unchanged R1 and C1 must NOT be re-emitted as part/move!
    let rev2_part_refs: Vec<&str> = rev2_slice
        .iter()
        .filter(|e| j_str(e, "t") == "part")
        .map(|e| j_str(e, "refdes"))
        .collect();
    assert!(
        !rev2_part_refs.contains(&"R1"),
        "Rev 2 must NOT re-emit unchanged R1 as part event; got {:?}",
        rev2_part_refs
    );
    assert!(
        !rev2_part_refs.contains(&"C1"),
        "Rev 2 must NOT re-emit unchanged C1 as part event; got {:?}",
        rev2_part_refs
    );
    assert!(
        rev2_part_refs.contains(&"R2") && rev2_part_refs.contains(&"R3"),
        "Rev 2 must emit changed R2 and new R3 as part events; got {:?}",
        rev2_part_refs
    );
    let rev2_move_refs: Vec<&str> = rev2_slice
        .iter()
        .filter(|e| j_str(e, "t") == "move")
        .map(|e| j_str(e, "ref"))
        .collect();
    assert!(
        !rev2_move_refs.contains(&"R1") && !rev2_move_refs.contains(&"C1"),
        "Rev 2 must NOT emit move for unchanged R1/C1; got {:?}",
        rev2_move_refs
    );

    let rev2_len = rev2_all.len();

    // 6. Rev 3: tx(action="undo") -> restores Rev 1
    let undo_req = Json::Obj(BTreeMap::from([
        ("jsonrpc".into(), Json::Str("2.0".into())),
        ("id".into(), Json::Int(5)),
        ("method".into(), Json::Str("tools/call".into())),
        (
            "params".into(),
            Json::Obj(BTreeMap::from([
                ("name".into(), Json::Str("tx".into())),
                (
                    "arguments".into(),
                    Json::Obj(BTreeMap::from([("action".into(), Json::Str("undo".into()))])),
                ),
            ])),
        ),
    ]));
    let undo_resp = send_and_recv(&mut stdin, &mut reader, &undo_req.to_json_line());
    assert!(
        !j_bool(undo_resp.get("result").unwrap(), "isError"),
        "Rev 3 tx(undo) failed: {:?}",
        undo_resp
    );

    // Inspect the SAME session file immediately
    assert_eq!(find_single_trace_file(), session_file);
    let rev3_all = parse_jsonl(&fs::read_to_string(&session_file).expect("read rev3 trace"));
    assert!(rev3_all.len() > rev2_len, "Rev 3 undo must append events");
    for (idx, ev) in rev3_all.iter().enumerate() {
        assert_eq!(j_i64(ev, "n"), idx as i64);
    }
    let rev3_slice = &rev3_all[rev2_len..];
    assert_eq!(j_str(&rev3_slice[0], "t"), "begin");
    assert_eq!(j_i64(&rev3_slice[0], "rev"), 3);
    let rev3_last = rev3_slice.last().unwrap();
    assert_eq!(j_str(rev3_last, "t"), "end");
    assert!(j_bool(rev3_last, "ok"));

    // Verify R3 was removed via `gone` in Rev 3
    let rev3_gone: Vec<&str> = rev3_slice
        .iter()
        .filter(|e| j_str(e, "t") == "gone")
        .map(|e| j_str(e, "ref"))
        .collect();
    assert!(
        rev3_gone.contains(&"R3"),
        "Rev 3 undo must emit gone for R3; got {:?}",
        rev3_gone
    );

    // Replay the FULL multi-turn session (Rev 1 -> Rev 2 -> Rev 3) from start to finish!
    let mut replayed = ReplayedBoard::default();
    for ev in &rev3_all {
        replayed.apply_event(ev, "mcp_multi_turn");
    }
    let rev3_board = rev3_last.get("board").unwrap();
    replayed.assert_matches_end_board(rev3_board, "mcp_multi_turn_rev3");

    // Rev 3's end.board after undo must match Rev 1's end.board!
    assert_eq!(
        rev3_board, &rev1_board,
        "Rev 3 end.board after tx(undo) must match Rev 1 end.board"
    );

    // Clean shutdown
    drop(stdin);
    let status = child.wait().expect("wait tracera mcp");
    assert!(status.success(), "tracera mcp exited with {}", status);
}

fn assert_gltf_parts_matches_board_ir(
    gltf: &Json,
    board: &Json,
    expected_copper_layers: &[&str],
    ctx: &str,
) {
    let nodes = gltf
        .get("nodes")
        .and_then(|v| v.as_arr())
        .expect("gltf.nodes array");
    let materials = gltf
        .get("materials")
        .and_then(|v| v.as_arr())
        .expect("gltf.materials array");
    assert_eq!(
        materials.len(),
        8,
        "{}: --gltf-parts must emit 8 PBR materials",
        ctx
    );

    let mut node_by_name: BTreeMap<String, &Json> = BTreeMap::new();
    for nd in nodes {
        let name = j_str(nd, "name").to_string();
        assert!(
            node_by_name.insert(name.clone(), nd).is_none(),
            "{}: duplicate glTF node name '{}'",
            ctx,
            name
        );
    }

    let mut expected_structural: BTreeSet<String> = BTreeSet::from([
        "Board_FR4".to_string(),
        "SolderMask_top".to_string(),
        "SolderMask_bottom".to_string(),
        "Silkscreen_top".to_string(),
        "Silkscreen_bottom".to_string(),
    ]);
    for cl in expected_copper_layers {
        expected_structural.insert(format!("Copper_{}", cl));
    }

    for req in &expected_structural {
        assert!(
            node_by_name.contains_key(req),
            "{}: missing structural node '{}'",
            ctx,
            req
        );
    }
    assert!(
        node_by_name["Board_FR4"].get("mesh").is_some(),
        "{}: Board_FR4 must have a mesh",
        ctx
    );
    for cl in expected_copper_layers {
        let cname = format!("Copper_{}", cl);
        assert!(
            node_by_name[&cname].get("mesh").is_some(),
            "{}: {} must have a mesh",
            ctx,
            cname
        );
    }

    // 1-to-1 correspondence between non-structural nodes and end.board.components by refdes
    let comps = board
        .get("components")
        .and_then(|v| v.as_arr())
        .expect("board.components array");
    let comp_refs: BTreeSet<String> = comps
        .iter()
        .map(|c| j_str(c, "refdes").to_string())
        .collect();
    let part_node_names: BTreeSet<String> = node_by_name
        .keys()
        .filter(|k| !expected_structural.contains(*k))
        .cloned()
        .collect();
    assert_eq!(
        part_node_names, comp_refs,
        "{}: glTF part nodes must match board.components 1-to-1 by refdes",
        ctx
    );

    let thickness_nm = j_i64(board.get("outline").expect("board.outline"), "thickness_nm");
    let half_t = thickness_nm / 2;
    let z_top_cu = half_t + COPPER_Z_OFFSET_NM;
    let z_bot_cu = -half_t - COPPER_Z_OFFSET_NM;

    for c in comps {
        let refdes = j_str(c, "refdes");
        let side = j_str(c, "side");
        let is_bot = side == "bottom";
        let pos = j_pt(c, "pos");
        let rot_mdeg = j_i64(c, "rot_mdeg") as i32;

        let nd = node_by_name[refdes];
        let tr = nd
            .get("translation")
            .and_then(|v| v.as_arr())
            .unwrap_or_else(|| panic!("{}: part '{}' missing translation", ctx, refdes));
        assert_eq!(tr.len(), 3);
        let rot = nd
            .get("rotation")
            .and_then(|v| v.as_arr())
            .unwrap_or_else(|| panic!("{}: part '{}' missing rotation", ctx, refdes));
        assert_eq!(rot.len(), 4);

        let z_surf = if is_bot { z_bot_cu } else { z_top_cu };
        let exp_t = [
            (pos[0] as f64) * 1e-9,
            (pos[1] as f64) * 1e-9,
            (z_surf as f64) * 1e-9,
        ];
        for k in 0..3 {
            let got = j_num(&tr[k]);
            assert!(
                (got - exp_t[k]).abs() < 1e-5,
                "{}: '{}' translation[{}] mismatch: got={} expected={}",
                ctx,
                refdes,
                k,
                got,
                exp_t[k]
            );
        }

        let half_rad = (rot_mdeg as f64) * std::f64::consts::PI / 360_000.0;
        let s = half_rad.sin();
        let cs = half_rad.cos();
        let exp_q = if is_bot {
            [-s, cs, 0.0, 0.0]
        } else {
            [0.0, 0.0, s, cs]
        };
        for k in 0..4 {
            let got = j_num(&rot[k]);
            assert!(
                (got - exp_q[k]).abs() < 1e-5,
                "{}: '{}' rotation[{}] mismatch (side={}, rot_mdeg={}): got={} expected={}",
                ctx,
                refdes,
                k,
                side,
                rot_mdeg,
                got,
                exp_q[k]
            );
        }
    }
}

#[test]
fn test_gltf_legacy_unchanged_and_gltf_parts_parity() {
    let root = workspace_root();
    let ex06 = root.join("exercises/ex06_4l_mixed_signal.trc");
    let tmp = TempDir::new("gltf_parts");

    // 1. Legacy `--gltf` (WITHOUT `--gltf-parts`): single `Board` node, byte-identical to direct export_gltf via Session
    let legacy_cli_path = tmp.path().join("ex06_legacy_cli.gltf");
    let out = Command::new(tracera_bin())
        .args([
            "eval",
            "--gltf",
            legacy_cli_path.to_str().unwrap(),
            ex06.to_str().unwrap(),
        ])
        .output()
        .expect("run legacy --gltf");
    assert!(out.status.success());

    let legacy_cli_bytes = fs::read(&legacy_cli_path).expect("read legacy cli gltf");
    let legacy_doc = parse_json_with_limit(
        std::str::from_utf8(&legacy_cli_bytes).expect("utf8 gltf"),
        JSON_LIMIT,
    )
    .expect("parse legacy gltf");
    let legacy_nodes = legacy_doc.get("nodes").unwrap().as_arr().unwrap();
    assert_eq!(legacy_nodes.len(), 1, "legacy glTF must have 1 node");
    assert_eq!(j_str(&legacy_nodes[0], "name"), "Board");
    assert_eq!(j_i64(&legacy_nodes[0], "mesh"), 0);
    assert_eq!(
        legacy_doc.get("materials").unwrap().as_arr().unwrap().len(),
        6
    );
    assert_eq!(
        legacy_doc.get("meshes").unwrap().as_arr().unwrap().len(),
        1
    );

    // Compare byte-for-byte against direct Session export_gltf
    let legacy_direct_path = tmp.path().join("ex06_legacy_direct.gltf");
    let ex06_src = fs::read_to_string(&ex06).expect("read ex06");
    let mut sess = Session::new(None);
    sess.eval_targets_with_rules(
        &ex06_src,
        None,
        true,
        &[ExportTarget::auto(legacy_direct_path.to_str().unwrap())],
        RenderView::Both,
    )
    .expect("session eval ex06 legacy gltf");
    let legacy_direct_bytes = fs::read(&legacy_direct_path).expect("read direct legacy gltf");
    assert_eq!(
        legacy_cli_bytes, legacy_direct_bytes,
        "CLI --gltf without --gltf-parts must match export_gltf byte-for-byte"
    );

    // 2a. `--gltf --gltf-parts --trace` on 4-layer `exercises/ex06_4l_mixed_signal.trc`
    let ex06_parts_gltf = tmp.path().join("ex06_parts.gltf");
    let ex06_trace = tmp.path().join("ex06_parts.jsonl");
    let out = Command::new(tracera_bin())
        .args([
            "eval",
            "--gltf",
            ex06_parts_gltf.to_str().unwrap(),
            "--gltf-parts",
            "--trace",
            ex06_trace.to_str().unwrap(),
            ex06.to_str().unwrap(),
        ])
        .output()
        .expect("run ex06 --gltf-parts");
    assert!(
        out.status.success(),
        "ex06 --gltf-parts failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );

    let ex06_gltf_doc = parse_json_with_limit(
        &fs::read_to_string(&ex06_parts_gltf).expect("read ex06 parts gltf"),
        JSON_LIMIT,
    )
    .expect("parse ex06 parts gltf");
    let ex06_events = parse_jsonl(&fs::read_to_string(&ex06_trace).expect("read ex06 trace"));
    let ex06_board = ex06_events.last().unwrap().get("board").unwrap();

    assert_gltf_parts_matches_board_ir(
        &ex06_gltf_doc,
        ex06_board,
        &["top", "in1", "in2", "bottom"],
        "ex06_4l_mixed_signal",
    );

    // Check mesh deduplication on ex06: identical 0603 resistors share one mesh; identical 0603 caps share one mesh
    let ex06_nodes: BTreeMap<String, &Json> = ex06_gltf_doc
        .get("nodes")
        .unwrap()
        .as_arr()
        .unwrap()
        .iter()
        .map(|n| (j_str(n, "name").to_string(), n))
        .collect();
    let m_r1 = j_i64(ex06_nodes["R1"], "mesh");
    let m_r2 = j_i64(ex06_nodes["R2"], "mesh");
    let m_r3 = j_i64(ex06_nodes["R3"], "mesh");
    let m_r4 = j_i64(ex06_nodes["R4"], "mesh");
    assert_eq!(m_r1, m_r2, "0603 resistors R1 & R2 must share one glTF mesh");
    assert_eq!(m_r1, m_r3, "0603 resistors R1 & R3 (rotated) must share one glTF mesh");
    assert_eq!(m_r1, m_r4, "0603 resistors R1 & R4 (rotated) must share one glTF mesh");

    let m_c3 = j_i64(ex06_nodes["C3"], "mesh");
    let m_c4 = j_i64(ex06_nodes["C4"], "mesh");
    let m_c5 = j_i64(ex06_nodes["C5"], "mesh");
    assert_eq!(m_c3, m_c4, "0603 caps C3 & C4 must share one glTF mesh");
    assert_eq!(m_c3, m_c5, "0603 caps C3 & C5 must share one glTF mesh");
    assert_ne!(
        m_r1, m_c3,
        "0603 resistor (charcoal) and 0603 cap (tan) must have distinct meshes"
    );

    // 2b. Custom script with BOTH top & bottom rotated components (top 0°, 90°, 45°; bottom 0°, 90°)
    let custom_trc = tmp.path().join("top_bottom_rot.trc");
    fs::write(
        &custom_trc,
        concat!(
            "board(40, 30, thickness=1.6)\n",
            "R1 = res(\"0603\", \"10k\") | at(8, 10) | rot(0)\n",
            "R2 = res(\"0603\", \"10k\") | at(16, 10) | rot(90)\n",
            "R3 = res(\"0603\", \"10k\") | at(24, 10) | rot(45)\n",
            "R4 = res(\"0603\", \"10k\") | side(\"bottom\") | at(12, 20) | rot(0)\n",
            "R5 = res(\"0603\", \"10k\") | side(\"bottom\") | at(22, 20) | rot(90)\n",
            "C1 = cap(\"0603\", \"100nF\") | at(32, 10) | rot(0)\n",
            "C2 = cap(\"0603\", \"100nF\") | side(\"bottom\") | at(32, 20) | rot(45)\n",
            "net(\"N1\", [R1.1, R2.1, R3.1, R4.1, R5.1, C1.1, C2.1])\n",
            "net(\"GND\", [R1.2, R2.2, R3.2, R4.2, R5.2, C1.2, C2.2])\n",
            "pour(\"GND\", layer=\"bottom\")\n",
            "autoroute()\n",
        ),
    )
    .expect("write custom top/bottom script");

    let custom_gltf = tmp.path().join("custom_parts.gltf");
    let custom_trace = tmp.path().join("custom_parts.jsonl");
    let out = Command::new(tracera_bin())
        .args([
            "eval",
            "--gltf",
            custom_gltf.to_str().unwrap(),
            "--gltf-parts",
            "--trace",
            custom_trace.to_str().unwrap(),
            custom_trc.to_str().unwrap(),
        ])
        .output()
        .expect("run custom --gltf-parts");
    assert!(
        out.status.success(),
        "custom --gltf-parts failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );

    let custom_gltf_doc = parse_json_with_limit(
        &fs::read_to_string(&custom_gltf).expect("read custom gltf"),
        JSON_LIMIT,
    )
    .expect("parse custom gltf");
    let custom_events = parse_jsonl(&fs::read_to_string(&custom_trace).expect("read custom trace"));
    let custom_board = custom_events.last().unwrap().get("board").unwrap();

    assert_gltf_parts_matches_board_ir(
        &custom_gltf_doc,
        custom_board,
        &["top", "bottom"],
        "custom_top_bottom_rotated",
    );

    // All 5 0603 resistors (both top & bottom, all angles) must share ONE mesh; both 0603 caps share ONE mesh
    let custom_nodes: BTreeMap<String, &Json> = custom_gltf_doc
        .get("nodes")
        .unwrap()
        .as_arr()
        .unwrap()
        .iter()
        .map(|n| (j_str(n, "name").to_string(), n))
        .collect();
    let r_mesh = j_i64(custom_nodes["R1"], "mesh");
    for r in ["R2", "R3", "R4", "R5"] {
        assert_eq!(
            j_i64(custom_nodes[r], "mesh"),
            r_mesh,
            "{} must share identical 0603 resistor mesh with R1 across top/bottom & rotations",
            r
        );
    }
    let c_mesh = j_i64(custom_nodes["C1"], "mesh");
    assert_eq!(
        j_i64(custom_nodes["C2"], "mesh"),
        c_mesh,
        "bottom C2 must share identical 0603 cap mesh with top C1"
    );
    assert_ne!(r_mesh, c_mesh);
}
