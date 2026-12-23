use std::fs;
use std::path::PathBuf;

use tracera_export::{
    export_bom_csv, export_cpl_csv, export_excellon_npth, export_excellon_pth, export_gerber_set,
    export_gerber_zip, export_kicad_pcb, export_kicad_pro,
};
use tracera_mcp::{EvalStatus, RenderView, Session};

#[test]
fn test_sensor_breakout_e2e_zero_drc_and_deterministic_fab_exports() {
    let src = include_str!("../../../examples/sensor_breakout.trc");
    let mut s1 = Session::new(None);
    let r1 = s1.eval(src, true, &[], RenderView::Both).unwrap();
    assert_eq!(r1.status, EvalStatus::Ok, "ERC={:?} DRC={:?} UNROUTED={:?}", r1.report.erc_errors, r1.report.drc_errors, r1.report.airwires);
    assert_eq!(r1.report.erc_count(), 0);
    assert_eq!(r1.report.drc_count(), 0);
    assert_eq!(r1.report.unrouted_count(), 0);

    // Byte-for-byte determinism check on Gerber ZIP!
    let zip1 = export_gerber_zip(&s1.state, "sensor").unwrap();
    let mut s2 = Session::new(None);
    s2.eval(src, true, &[], RenderView::Both).unwrap();
    let zip2 = export_gerber_zip(&s2.state, "sensor").unwrap();
    assert_eq!(zip1, zip2, "Gerber ZIP must be byte-for-byte deterministic");
    assert!(zip1.starts_with(b"PK\x03\x04"));

    // Verify Gerber X2 headers & %LPD/%LPC pours
    let gerbers = export_gerber_set(&s1.state, "sensor").unwrap();
    assert_eq!(gerbers.len(), 9);
    let gbl = &gerbers.iter().find(|(n, _)| n == "sensor.GBL").unwrap().1;
    assert!(gbl.contains("%TF.FileFunction,Copper,L2,Bot*%"));
    assert!(gbl.contains("%FSLAX46Y46*%"));
    assert!(gbl.contains("%LPD*%"));
    assert!(gbl.contains("G36*"));
    let gko = &gerbers.iter().find(|(n, _)| n == "sensor.GKO").unwrap().1;
    assert!(gko.contains("%TF.FileFunction,Profile,NP*%"));

    // Verify Excellon explicit decimal (NO TZ!)
    let pth = export_excellon_pth(&s1.state).unwrap();
    assert!(pth.contains(";FILE_FORMAT=3:3"));
    assert!(!pth.contains("METRIC,TZ"));
    assert!(pth.contains("T01C0.300"));

    // Verify BOM grouping (R1,R2 grouped with qty=2; J1 DNP excluded!)
    let bom = export_bom_csv(&s1.state).unwrap();
    assert!(bom.contains("\"R1,R2\""), "BOM should group R1,R2: {}", bom);
    assert!(!bom.contains("J1"), "DNP header J1 must be excluded from BOM");

    // Verify KiCad 8 export
    let kpcb = export_kicad_pcb(&s1.state).unwrap();
    assert!(kpcb.contains("(version 20240108)"));
    assert!(kpcb.contains("(31 \"B.Cu\" signal)"));
    assert!(kpcb.contains("(net 0 \"\")"));
    let kpro = export_kicad_pro(&s1.state);
    assert!(kpro.contains("\"min_track_width\": 0.1500"));
}

#[test]
fn test_usbc_uart_bridge_e2e_zero_drc_slots_and_cpl() {
    let src = include_str!("../../../examples/usbc_uart_bridge.trc");
    let mut s = Session::new(None);
    let r = s.eval(src, true, &[], RenderView::Both).unwrap();
    assert_eq!(
        r.status,
        EvalStatus::Ok,
        "ERC={:?} DRC={:?} UNROUTED={:?}",
        r.report.erc_errors,
        r.report.drc_errors,
        r.report.airwires
    );

    // Verify G85 plated shield slots in PTH.drl & 0.65mm NPTH pegs in NPTH.drl
    let pth = export_excellon_pth(&s.state).unwrap();
    assert!(pth.contains("G85"), "USB-C C165948 must emit G85 plated slots:\n{}", pth);
    let npth = export_excellon_npth(&s.state).unwrap();
    assert!(npth.contains("0.650"), "USB-C C165948 must emit 0.650mm NPTH pegs:\n{}", npth);

    // Verify CPL excludes DNP J2 & mounting holes, includes C165948 J1 on Top
    let cpl = export_cpl_csv(&s.state).unwrap();
    assert!(cpl.contains("J1,"), "CPL must include USB-C J1:\n{}", cpl);
    assert!(!cpl.contains("J2,"), "CPL must exclude DNP THT J2:\n{}", cpl);
    assert!(!cpl.contains("H_"), "CPL must exclude mechanical holes:\n{}", cpl);

    // Verify KiCad 8 `(drill oval ...)` for plated slots
    let kpcb = export_kicad_pcb(&s.state).unwrap();
    assert!(kpcb.contains("(drill oval 0.6000"), "KiCad 8 must emit (drill oval ...)");
}

#[test]
fn test_two_tier_strict_sandbox_and_tx_undo() {
    let tmp_dir = PathBuf::from(format!("/tmp/tracera_test_{}", std::process::id()));
    let _ = fs::remove_dir_all(&tmp_dir);
    fs::create_dir_all(&tmp_dir).unwrap();

    let mut s = Session::new(Some(tmp_dir.clone()));

    // Deliberately unrouted board (no autoroute): strict=true MUST write preview.png AND refuse board.zip!
    let bad = r#"
board(20, 20)
R1 = res("0603", "1k") | at(6, 10)
R2 = res("0603", "1k") | at(14, 10)
net("SIG", [R1.1, R2.1])
net("GND", [R1.2, R2.2])
"#;
    let res = s
        .eval(
            bad,
            true,
            &["debug.png".to_string(), "bad.zip".to_string()],
            RenderView::Layers,
        )
        .unwrap();
    assert_eq!(res.status, EvalStatus::FailVerify);
    assert_eq!(res.exports.wrote, vec!["debug.png".to_string()]);
    assert_eq!(res.exports.refused, vec!["bad.zip".to_string()]);
    assert!(tmp_dir.join("debug.png").exists());
    assert!(!tmp_dir.join("bad.zip").exists());

    // Path traversal outside sandbox MUST be refused!
    let trav = s.export_paths(&["../escape.png".to_string()], RenderView::Top, false, None);
    assert!(trav.is_err());

    // Turn 2: autoroute fixes it, checkpoint + undo works cleanly
    s.tx("checkpoint", Some("before_route")).unwrap();
    let res2 = s
        .eval("autoroute()", true, &["good.zip".to_string()], RenderView::Both)
        .unwrap();
    assert_eq!(res2.status, EvalStatus::Ok);
    assert!(tmp_dir.join("good.zip").exists());

    s.tx("rollback", Some("before_route")).unwrap();
    assert!(s.state.tracks.is_empty());

    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn test_v21_delta_sync_stale_and_true_export_rollback() {
    let tmp_dir = PathBuf::from(format!("/tmp/tracera_test_v21_{}", std::process::id()));
    let _ = fs::remove_dir_all(&tmp_dir);
    fs::create_dir_all(&tmp_dir).unwrap();

    let mut s = Session::new(Some(tmp_dir.clone()));
    let t1 = s
        .eval(
            r#"
board(25, 20) | corner_radius(1.5)
R1 = res("0603", "1k") | at(8, 10)
R2 = res("0603", "1k") | at(16, 10)
net("SIG", [R1.1, R2.1])
net("GND", [R1.2, R2.2])
pour("GND", layer="bottom")
autoroute()
"#,
            true,
            &["out.zip".to_string()],
            RenderView::Both,
        )
        .unwrap();
    assert_eq!(t1.status, EvalStatus::Ok);
    assert!(s.stale_exports().is_empty());

    // Turn 2 edit triggers delta + sync: stale(out.zip)
    let t2 = s
        .eval(
            r#"R3 = res("0603", "10k") | at(12, 15); net_add("SIG", [R3.1]); net_add("GND", [R3.2]); autoroute()"#,
            true,
            &[],
            RenderView::Both,
        )
        .unwrap();
    assert!(t2.delta.is_turn2);
    assert_eq!(t2.delta.d_parts, 1);
    let summary = s.format_eval_summary(&t2, false);
    assert!(summary.contains("delta:"), "missing delta: {}", summary);
    assert!(summary.contains("sync: stale(out.zip)"), "missing stale: {}", summary);

    // Export failure MUST truly roll back state (R4 must NOT remain!)
    let err = s.eval(
        r#"R4 = res("0603", "4.7k") | at(20, 15)"#,
        true,
        &["../escape.zip".to_string()],
        RenderView::Both,
    );
    assert!(err.is_err());
    assert!(!s.state.components.contains_key("R4"));

    // inspect_json returns clean valid JSON
    let json = s.inspect_json().unwrap();
    assert!(json.contains("\"clean\":true"));
    assert!(json.contains("\"stale_exports\":[\"out.zip\"]"));

    let _ = fs::remove_dir_all(&tmp_dir);
}

#[test]
fn test_v21_dfn_teardrops_ipc2152_e2e_exports() {
    let src = r#"
board(30, 20) | corner_radius(2.0) | teardrops()
J1 = header(1, 3) | pins(1="VIN", 2="GND", 3="OUT") | dnp() | edge("west", inset=3.0)
U1 = dfn(8, pitch=0.5, body=3.0, epad=1.6, unused="nc") | pins(1="VIN", 2="GND", 5="OUT", epad="GND") | thermal_vias(grid=(1,1), drill=0.3, net="GND") | at("center")
C1 = cap("1206", "10uF_50V") | lcsc("C13585") | near(U1.VIN, gap=1.2, side="north")
R1 = res("0603", "10k") | lcsc("C25804") | near(U1.OUT, gap=1.2, side="east")
net("VIN", [J1.VIN, U1.VIN, C1.1]) | class(current=2.0, voltage=24) | power_source()
net("OUT", [U1.OUT, R1.1, J1.OUT]) | class(current=1.0)
net("GND", [J1.GND, U1.GND, C1.2, R1.2])
pour("GND", layer="bottom")
legalize()
autoroute()
"#;
    let mut s = Session::new(None);
    let r = s.eval(src, true, &[], RenderView::Both).unwrap();
    assert_eq!(r.status, EvalStatus::Ok, "ERC={:?} DRC={:?}", r.report.erc_errors, r.report.drc_errors);
    assert!(!s.state.teardrops.is_empty(), "teardrops should be materialized on vias");

    let kpcb = export_kicad_pcb(&s.state).unwrap();
    assert!(kpcb.contains("(curve_points 0)"));
    assert!(kpcb.contains("(island_removal_mode 0)"));
    assert!(kpcb.contains("(zone_connect 2)"));
    assert!(!kpcb.contains("(curved_edges"));
    assert!(!kpcb.contains("(tenting"));

    let kpro = export_kicad_pro(&s.state);
    assert!(kpro.contains("\"via_diameter\""));
    assert!(kpro.contains("\"netclass_patterns\""));
}

#[test]
fn test_v21_usbc_and_ex04_zero_skew_and_zero_acid_traps() {
    for (name, src) in [
        ("usbc_uart_bridge", include_str!("../../../examples/usbc_uart_bridge.trc")),
        ("ex02_usbc_ldo_psu", include_str!("../../../exercises/ex02_usbc_ldo_psu.trc")),
        ("ex03_qwiic_i2c_eeprom", include_str!("../../../exercises/ex03_qwiic_i2c_eeprom.trc")),
        ("ex04_qfn24_mcu_mini", include_str!("../../../exercises/ex04_qfn24_mcu_mini.trc")),
    ] {
        let mut s = Session::new(None);
        let r = s.eval(src, true, &[], RenderView::Both).unwrap();
        assert_eq!(r.status, EvalStatus::Ok, "{} failed verify", name);
        let acid_traps: Vec<_> = r
            .report
            .lint_warnings
            .iter()
            .filter(|w| w.kind == tracera_core::ViolationKind::LintAcidTrap)
            .collect();
        assert!(acid_traps.is_empty(), "{} had acid traps: {:?}", name, acid_traps);
        let skews: Vec<_> = r
            .report
            .lint_warnings
            .iter()
            .filter(|w| w.kind == tracera_core::ViolationKind::LintDiffPairSkew)
            .collect();
        assert!(skews.is_empty(), "{} had diff_pair skew: {:?}", name, skews);
    }
}

#[test]
fn test_kicad_pcb_oracle_roundtrip_and_violation_detection() {
    // 1. Round-trip ALL major reference/exercise boards through KiCad 8 export -> parse_kicad_pcb -> DRC/ERC/PNG oracle!
    for (name, src) in [
        ("sensor_breakout", include_str!("../../../examples/sensor_breakout.trc")),
        ("usbc_uart_bridge", include_str!("../../../examples/usbc_uart_bridge.trc")),
        ("ex02_usbc_ldo_psu", include_str!("../../../exercises/ex02_usbc_ldo_psu.trc")),
        ("ex04_qfn24_mcu_mini", include_str!("../../../exercises/ex04_qfn24_mcu_mini.trc")),
        ("ex05_usbc_pro_controller", include_str!("../../../exercises/ex05_usbc_pro_controller.trc")),
    ] {
        let mut s_orig = Session::new(None);
        let r_orig = s_orig.eval(src, true, &[], RenderView::Both).unwrap();
        assert_eq!(r_orig.status, EvalStatus::Ok, "{} original failed", name);

        let kpcb = export_kicad_pcb(&s_orig.state).unwrap();
        let kpro = export_kicad_pro(&s_orig.state);

        let mut s_oracle = Session::new(None);
        let r_rt = s_oracle
            .eval_kicad_with_rules(&kpcb, Some(&kpro), None, true, &[], RenderView::Both)
            .unwrap();
        assert_eq!(
            r_rt.status,
            EvalStatus::Ok,
            "{} KiCad round-trip failed: ERC={:?} DRC={:?} UNROUTED={:?}",
            name,
            r_rt.report.erc_errors,
            r_rt.report.drc_errors,
            r_rt.report.airwires
        );
        // Zero-GPU PNG render on imported KiCad board must succeed!
        let png = tracera_render::render_png(&s_oracle.state, Some(&r_rt.report), RenderView::Both)
            .unwrap();
        assert!(png.starts_with(&[0x89, b'P', b'N', b'G']));
    }

    // 2. Deliberately defective external KiCad board: clearance short + edge violation + unrouted airwire
    let defective_kicad = r#"
(kicad_pcb (version 20240108) (generator "pcbnew")
  (general (thickness 1.6))
  (net 0 "")
  (net 1 "A")
  (net 2 "B")
  (gr_rect (start 100 100) (end 120 120) (layer "Edge.Cuts"))
  (footprint "R_0603" (layer "F.Cu") (at 105 110 0)
    (property "Reference" "R1" (at 0 -1.5 0) (layer "F.SilkS"))
    (pad "1" smd rect (at -0.8 0 0) (size 0.8 0.9) (layers "F.Cu" "F.Mask") (net 1 "A"))
    (pad "2" smd rect (at 0.8 0 0) (size 0.8 0.9) (layers "F.Cu" "F.Mask") (net 2 "B"))
  )
  (footprint "R_0603" (layer "F.Cu") (at 115 110 0)
    (property "Reference" "R2" (at 0 -1.5 0) (layer "F.SilkS"))
    (pad "1" smd rect (at -0.8 0 0) (size 0.8 0.9) (layers "F.Cu" "F.Mask") (net 1 "A"))
    (pad "2" smd rect (at 0.8 0 0) (size 0.8 0.9) (layers "F.Cu" "F.Mask") (net 2 "B"))
  )
  ; Net A routed, Net B unrouted; Net A track runs 0.05mm from board edge AND shorts right into Net B track!
  (segment (start 104.2 110) (end 104.2 100.15) (width 0.2) (layer "F.Cu") (net 1))
  (segment (start 104.2 100.15) (end 114.2 100.15) (width 0.2) (layer "F.Cu") (net 1))
  (segment (start 114.2 100.15) (end 114.2 110) (width 0.2) (layer "F.Cu") (net 1))
  (segment (start 105.8 110) (end 104.2 105) (width 0.2) (layer "F.Cu") (net 2))
)
"#;
    let mut s_bad = Session::new(None);
    let r_bad = s_bad.eval(defective_kicad, false, &[], RenderView::Layers).unwrap();
    assert_eq!(r_bad.status, EvalStatus::FailVerify);
    assert!(r_bad.report.drc_count() >= 2, "expected edge + clearance DRC errors: {:?}", r_bad.report.drc_errors);
    assert!(r_bad.report.unrouted_count() >= 1, "expected unrouted airwire on net B");
}

/// `autoroute(incremental=true)`: an unlocked manual 3V3 ring on BOTH layers walls off the SDA
/// pull-up pad R1.2 (no via-in-pad escape either), so a normal autoroute leaves SDA unrouted.
/// The incremental pass must keep every other net's copper bit-identical, rip up ONLY the
/// blocking 3V3 and finish ERC=0 DRC=0 UNROUTED=0. On an already-clean board it is a no-op.
#[test]
fn test_incremental_autoroute_rips_up_only_the_blocking_net() {
    let ex03 = include_str!("../../../exercises/ex03_qwiic_i2c_eeprom.trc");
    let ring = "(21.53, 11.82), (23.07, 11.82), (23.07, 10.18), (21.53, 10.18)";
    let wall = format!(
        "route(\"3V3\", layer=\"top\", width=0.35, pts=[R1.1, (21.53, 11.0), {ring}, (21.53, 11.0), R1.1, (20.7, 12.7), via(20.7, 12.7, to=\"bottom\"), {ring}, (21.53, 11.82)], lock=false)\n"
    );
    let base_src = ex03.replace("autoroute(ripup=25, via_cost=8)\n", &(wall + "autoroute(ripup=25, via_cost=8)\n"));
    assert_ne!(base_src, ex03);
    let inc_src = base_src.replace("label(\"QWIIC", "autoroute(incremental=true)\nlabel(\"QWIIC");

    let mut sb = Session::new(None);
    let rb = sb.eval(&base_src, false, &[], RenderView::Layers).unwrap();
    assert_eq!(rb.report.drc_count(), 0, "{:?}", rb.report.drc_errors);
    let walled: Vec<_> = rb.report.airwires.iter().map(|a| a.net.as_str()).collect();
    assert_eq!(walled, ["SDA"], "the ring must wall off SDA: {:?}", rb.outcome.route_summary);

    let mut si = Session::new(None);
    let ri = si.eval(&inc_src, true, &[], RenderView::Layers).unwrap();
    let summary = ri.outcome.route_summary.clone().unwrap_or_default();
    assert_eq!(
        ri.status,
        EvalStatus::Ok,
        "{summary}: ERC={:?} DRC={:?} UNROUTED={:?}",
        ri.report.erc_errors,
        ri.report.drc_errors,
        ri.report.airwires
    );
    assert_eq!((ri.report.erc_count(), ri.report.drc_count(), ri.report.unrouted_count()), (0, 0, 0));
    assert!(summary.contains("[SDA]") && summary.contains("ripped up 3V3;"), "{summary}");

    // Untouched nets keep their exact copper; the manual 3V3 ring is gone.
    for net in ["GND", "SCL"] {
        let trk = |st: &tracera_core::BoardState| st.tracks.iter().filter(|t| t.net == net).cloned().collect::<Vec<_>>();
        let via = |st: &tracera_core::BoardState| st.vias.iter().filter(|v| v.net == net).cloned().collect::<Vec<_>>();
        assert!(!trk(&sb.state).is_empty(), "{net}");
        assert_eq!(trk(&sb.state), trk(&si.state), "{net} tracks changed");
        assert_eq!(via(&sb.state), via(&si.state), "{net} vias changed");
    }
    assert!(!si.state.tracks.iter().any(|t| t.net == "3V3" && matches!(t.origin, tracera_core::CopperOrigin::Manual(_))));
    assert!(si.state.tracks.iter().any(|t| t.net == "SDA"));

    // Fully routed board: nothing to do, copper untouched.
    let mut s0 = Session::new(None);
    s0.eval(ex03, true, &[], RenderView::Layers).unwrap();
    let mut s1 = Session::new(None);
    let r1 = s1
        .eval(&ex03.replace("label(\"QWIIC", "autoroute(incremental=true)\nlabel(\"QWIIC"), true, &[], RenderView::Layers)
        .unwrap();
    assert!(r1.outcome.route_summary.as_deref().unwrap_or("").starts_with("incremental: nothing to route"));
    assert_eq!(s0.state.tracks, s1.state.tracks);
    assert_eq!(s0.state.vias, s1.state.vias);
}

/// Dense single-row fine-pitch connector bus: 12 signals from a 16-pin 0.5 mm FPC, fully
/// reversed on the way to a TSSOP-24 on 2L, route monotonically (axis-ordered) to 0 unrouted
/// (the name-ordered legacy pass left 2 unrouted).
#[test]
fn test_fine_pitch_fpc_bus_routes_monotonically_on_2l() {
    let mut s = Session::new(None);
    let r = s.eval(include_str!("data/fpc12_bus_reversed.trc"), true, &[], RenderView::Layers).unwrap();
    assert_eq!(
        r.status,
        EvalStatus::Ok,
        "{:?}: ERC={:?} DRC={:?} UNROUTED={:?}",
        r.outcome.route_summary,
        r.report.erc_errors,
        r.report.drc_errors,
        r.report.airwires
    );
    for k in 0..12 {
        assert!(s.state.tracks.iter().any(|t| t.net == format!("D{k}")), "D{k} not routed");
    }
}

/// 2L split-plane pocket heal: a locked 3V3 ring on F.Cu cuts C1's GND pad and its top-pour
/// island off from the rest of the top GND; the post-pour heal drops one DRC-clear stitching
/// via inside that pocket down to the bottom GND plane -> ERC=0 DRC=0 UNROUTED=0.
#[test]
fn test_isolated_gnd_pocket_is_stitched_to_opposite_plane() {
    let mut s = Session::new(None);
    let r = s.eval(include_str!("data/gnd_pocket.trc"), true, &[], RenderView::Layers).unwrap();
    assert_eq!(
        (r.report.erc_count(), r.report.drc_count(), r.report.unrouted_count()),
        (0, 0, 0),
        "{:?}: ERC={:?} DRC={:?} UNROUTED={:?}",
        r.outcome.route_summary,
        r.report.erc_errors,
        r.report.drc_errors,
        r.report.airwires
    );
    let inside = |p: tracera_core::Pt| (13_200_000..17_400_000).contains(&p.x) && (6_100_000..9_900_000).contains(&p.y);
    assert!(
        s.state.vias.iter().any(|v| v.net == "GND" && inside(v.pos)),
        "expected a GND via inside the 3V3 ring: {:?}",
        s.state.vias
    );
}

/// Review regressions for the pocket heal / incremental / zone-fill paths:
/// - a heal via must never cut ANOTHER net's plane (4L: VREF strip on In1 under the GND pocket;
///   the pocket stays unhealed rather than splitting VREF);
/// - more than 8 pockets of one net all heal;
/// - `autoroute(incremental=true)` keeps `stitch_vias()` copper of the nets it reroutes;
/// - overlapping same-net bounded pours each get their own fill in their own KiCad zone.
#[test]
fn test_heal_incremental_and_zone_fill_review_regressions() {
    let eval = |src: &str| {
        let mut s = Session::new(None);
        let r = s.eval(src, false, &[], RenderView::Layers).unwrap();
        (s, r)
    };
    let (s, r) = eval(include_str!("data/heal_vs_foreign_plane.trc"));
    assert_eq!(r.report.drc_count(), 0, "{:?}", r.report.drc_errors);
    assert!(r.report.airwires.iter().all(|a| a.net == "GND"), "VREF plane was cut: {:?}", r.report.airwires);
    assert_eq!(tracera_drc::net_connected_components(&s.state, "VREF").0, 1);

    let (_, r) = eval(include_str!("data/many_gnd_pockets.trc"));
    assert_eq!(
        (r.report.drc_count(), r.report.unrouted_count()),
        (0, 0),
        "{:?} {:?}",
        r.report.drc_errors,
        r.report.airwires
    );

    let (s, r) = eval(include_str!("data/incremental_keeps_stitch.trc"));
    assert_eq!(r.status, EvalStatus::Ok, "{:?} {:?}", r.outcome.route_summary, r.report.airwires);
    let stitch: Vec<_> = s.state.vias.iter().filter(|v| v.origin == tracera_core::CopperOrigin::Stitch).collect();
    assert_eq!(stitch.len(), 11, "stitch vias lost: {:?}", s.state.vias);
    assert!(stitch.iter().all(|v| !v.locked), "temporary pin leaked");

    let (s, _) = eval(include_str!("data/overlapping_gnd_zones.trc"));
    let pcb = export_kicad_pcb(&s.state).unwrap();
    let zones: Vec<&str> = pcb.split("\n  (zone (net ").skip(1).filter(|z| z.contains("\"GND\"")).collect();
    assert_eq!(zones.len(), 2);
    let xs = |txt: &str, tag: &str| -> Vec<f64> {
        txt.lines()
            .filter(|l| l.contains(tag))
            .flat_map(|l| l.split("(xy ").skip(1).map(|t| t.split(' ').next().unwrap().parse::<f64>().unwrap()).collect::<Vec<_>>())
            .collect()
    };
    for z in zones {
        let outline = xs(z, "(polygon (pts");
        let fill = xs(z, "(filled_polygon");
        assert!(!fill.is_empty(), "zone left unfilled: {}", &z[..80]);
        let (lo, hi) = outline.iter().fold((f64::MAX, f64::MIN), |(a, b), &x| (a.min(x), b.max(x)));
        assert!(fill.iter().all(|&x| x >= lo - 1e-6 && x <= hi + 1e-6), "fill outside its zone [{lo}, {hi}]");
    }
}

/// KiCad export emits Tracera's materialized pours as pre-filled `(filled_polygon ...)` blocks
/// (shapes ∪ thermal spokes, holes keyholed) at exact nm with the sheet Y-flip, on outer and
/// inner layers; a re-import reads the same copper back without re-materializing.
#[test]
fn test_kicad_export_prefilled_zone_polygons_exact_and_roundtrip() {
    use tracera_core::{polygon_area_2x, DesignRules, Layer};
    let mm = |nm: i64| {
        let s = tracera_core::fmt_nm_mm(nm, 6);
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    };
    for (name, src, layers) in [
        ("ex02", include_str!("../../../exercises/ex02_usbc_ldo_psu.trc"), &[Layer::Top, Layer::Bottom][..]),
        ("ex06", include_str!("../../../exercises/ex06_4l_mixed_signal.trc"), &[Layer::In1, Layer::In2, Layer::Bottom][..]),
    ] {
        let mut s = Session::new(None);
        let r = s.eval(src, true, &[], RenderView::Layers).unwrap();
        assert_eq!(r.status, EvalStatus::Ok, "{}", name);
        let st = &s.state;
        assert!(!st.pours_dirty);
        let pcb = export_kicad_pcb(st).unwrap();
        let max_y = st.outline.as_ref().unwrap().bbox().max_y;
        for &layer in layers {
            let pours: Vec<_> = st.pours.iter().filter(|p| p.layer == layer).collect();
            assert!(!pours.is_empty(), "{} {:?}", name, layer);
            let tag = format!("(filled_polygon (layer \"{}\") (pts", layer.kicad_name());
            let lines: Vec<&str> = pcb.lines().filter(|l| l.contains(&tag)).collect();
            let regions: Vec<_> = pours.iter().flat_map(|p| tracera_route::pour_fill_regions(p)).collect();
            assert_eq!(lines.len(), regions.len(), "{} {:?}: one filled_polygon per copper region", name, layer);
            // Every outer vertex of every region appears verbatim (exact nm, Y flipped).
            for (reg, line) in regions.iter().zip(&lines) {
                for p in &reg.outer {
                    let xy = format!("(xy {} {})", mm(100_000_000 + p.x), mm(100_000_000 + (max_y - p.y)));
                    assert!(line.contains(&xy), "{} {:?}: {} missing", name, layer, xy);
                }
            }
        }
        assert_eq!(pcb.matches("(fill yes").count(), st.plane_intents.len(), "{}", name);
        assert_eq!(pcb.matches("(filled_areas_thickness no)").count(), st.plane_intents.len(), "{}", name);

        // Round-trip: the importer takes the fills as-is (no re-materialization) and the copper
        // area per net & layer is bit-identical (slits are zero-width).
        let rt = tracera_fp::parse_kicad_pcb(&pcb, &DesignRules::jlcpcb_2l()).unwrap();
        assert!(!rt.pours_dirty, "{}: zones must import as filled", name);
        let area = |shapes: &[tracera_core::PourShape]| -> i128 {
            shapes
                .iter()
                .map(|sh| polygon_area_2x(&sh.outer).abs() - sh.holes.iter().map(|h| polygon_area_2x(h).abs()).sum::<i128>())
                .sum()
        };
        let bb = st.outline.as_ref().unwrap().bbox();
        for p in st.pours.iter() {
            let regions = tracera_route::pour_fill_regions(p);
            let want = area(&regions);
            let got: i128 = rt.pours.iter().filter(|q| q.net == p.net && q.layer == p.layer).map(|q| area(&q.shapes)).sum();
            // A keyhole slit ending mid-way along a diagonal edge rounds to the nm grid (as KiCad's
            // own fracture does): at most a 1 nm sliver along an edge per hole.
            let n_holes: usize = regions.iter().map(|r| r.holes.len()).sum();
            let tol = 2 * n_holes as i128 * (bb.width() + bb.height()) as i128;
            assert!((got - want).abs() <= tol, "{} {} {:?}: {} vs {} (tol {})", name, p.net, p.layer, got, want, tol);
        }
        // ... and the importer reads the emitted polygons back bit-exactly.
        for &layer in layers {
            let tag = format!("(filled_polygon (layer \"{}\") (pts", layer.kicad_name());
            let emitted: i128 = pcb
                .lines()
                .filter(|l| l.contains(&tag))
                .map(|l| {
                    let pts: Vec<tracera_core::Pt> = l
                        .split("(xy ")
                        .skip(1)
                        .map(|t| {
                            let mut it = t.split([' ', ')']);
                            let mut nm = || (it.next().unwrap().parse::<f64>().unwrap() * 1e6).round() as i64;
                            let (x, y) = (nm(), nm());
                            tracera_core::Pt::new(x - 100_000_000, max_y - (y - 100_000_000))
                        })
                        .collect();
                    polygon_area_2x(&pts).abs()
                })
                .sum();
            let got: i128 = rt.pours.iter().filter(|q| q.layer == layer).map(|q| area(&q.shapes)).sum();
            assert_eq!(got, emitted, "{} {:?}", name, layer);
        }
    }
}

/// Regression (Fix 4): an ESP32-S3-WROOM-1-sized module with the real KiCad "T" courtyard
/// (48 mm antenna keep-out wings vs a 19.5 mm stem), EPAD thermal vias, silk / Cmts.User
/// keep-out art and a stray opposite-side courtyard, plus top parts beside the stem and
/// bottom parts underneath, must survive kicad_pcb -> decompile -> eval -> verify_board with
/// zero DrcCourtyardOverlap (was 38 false positives on the real drone board).
#[test]
fn test_kicad_esp32_t_courtyard_roundtrip_has_no_false_courtyard_overlaps() {
    use tracera_core::{BoardState, DesignRules, Layer, NoopHooks, ViolationKind};

    let cap = |r: &str, side: &str, x: f64, y: f64, n1: &str, n2: &str, stray: &str| {
        let s = if side == "B" { "B" } else { "F" };
        format!(
            r#"  (footprint "Capacitor_SMD:C_0603_1608Metric" (layer "{s}.Cu") (at {x} {y})
    (property "Reference" "{r}" (at 0 -1.4) (layer "{s}.SilkS") (effects (font (size 0.8 0.8) (thickness 0.12))))
    (property "Value" "100n" (at 0 1.4) (layer "{s}.Fab"))
    (attr smd)
    (fp_rect (start -1.48 -0.73) (end 1.48 0.73) (stroke (width 0.05) (type solid)) (fill none) (layer "{s}.CrtYd"))
    (fp_rect (start -0.8 -0.4) (end 0.8 0.4) (stroke (width 0.1) (type solid)) (fill none) (layer "{s}.Fab"))
    {stray}
    (pad "1" smd roundrect (at -0.775 0) (size 0.9 0.95) (roundrect_rratio 0.25) (layers "{s}.Cu" "{s}.Paste" "{s}.Mask") (net 0 "{n1}"))
    (pad "2" smd roundrect (at 0.775 0) (size 0.9 0.95) (roundrect_rratio 0.25) (layers "{s}.Cu" "{s}.Paste" "{s}.Mask") (net 0 "{n2}"))
  )
"#
        )
    };
    let mut crtyd = String::new();
    for (a, b) in [
        ((24.0, -6.75), (24.0, -27.75)),
        ((24.0, -27.75), (-24.0, -27.75)),
        ((9.75, -6.75), (24.0, -6.75)),
        ((9.75, -6.75), (9.75, 13.45)),
        ((-9.75, 13.45), (9.75, 13.45)),
        ((-9.75, 13.45), (-9.75, -6.75)),
        ((-24.0, -6.75), (-9.75, -6.75)),
        ((-24.0, -27.75), (-24.0, -6.75)),
    ] {
        crtyd.push_str(&format!(
            "    (fp_line (start {} {}) (end {} {}) (stroke (width 0.05) (type solid)) (layer \"F.CrtYd\"))\n",
            a.0, a.1, b.0, b.1
        ));
    }
    let mut u1_pads = String::new();
    for i in 0..8 {
        let y = -5.26 + 1.27 * i as f64;
        u1_pads.push_str(&format!(
            "    (pad \"{}\" smd rect (at -8.75 {y:.2}) (size 1.5 0.9) (layers \"F.Cu\" \"F.Paste\" \"F.Mask\") (net 0 \"{}\"))\n    (pad \"{}\" smd rect (at 8.75 {y:.2}) (size 1.5 0.9) (layers \"F.Cu\" \"F.Paste\" \"F.Mask\") (net 0 \"{}\"))\n",
            i + 1, if i == 0 { "GND" } else { "" }, 40 - i, if i == 0 { "SIG" } else { "" }
        ));
    }
    let pcb = format!(
        r#"(kicad_pcb (version 20240108) (generator "pcbnew")
  (general (thickness 1.6))
  (net 0 "")
  (gr_rect (start 100 100) (end 170 170) (layer "Edge.Cuts"))
  (footprint "RF_Module:ESP32-S3-WROOM-1" (layer "F.Cu") (at 135 140)
    (property "Reference" "U1" (at -10.5 11.4 90) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
    (property "Value" "ESP32-S3-WROOM-1" (at 0 14.6) (layer "F.Fab"))
    (attr smd)
    (fp_line (start -30 -29) (end 30 -29) (stroke (width 0.12) (type solid)) (layer "F.SilkS"))
    (fp_line (start -9.2 12.9) (end 9.2 12.9) (stroke (width 0.12) (type solid)) (layer "F.SilkS"))
    (fp_rect (start -32 -40) (end 32 25) (stroke (width 0.1) (type solid)) (fill none) (layer "Cmts.User"))
    (fp_line (start -40 -20) (end 40 -20) (stroke (width 0.1) (type solid)) (layer "Dwgs.User"))
    (fp_rect (start -20 -5) (end 20 30) (stroke (width 0.05) (type solid)) (fill none) (layer "B.CrtYd"))
{crtyd}    (fp_rect (start -9 -12.75) (end 9 12.75) (stroke (width 0.1) (type solid)) (fill none) (layer "F.Fab"))
{u1_pads}    (pad "41" smd rect (at -1.5 2.46) (size 3.9 3.9) (layers "F.Cu" "F.Paste" "F.Mask") (net 0 "GND"))
    (pad "41" thru_hole circle (at -2.2 1.76) (size 0.45 0.45) (drill 0.2) (layers "*.Cu" "F.Mask") (net 0 "GND"))
    (pad "41" thru_hole circle (at -0.8 3.16) (size 0.45 0.45) (drill 0.2) (layers "*.Cu" "F.Mask") (net 0 "GND"))
  )
{c1}{c2}{r1}{r2})
"#,
        // Top parts beside the stem: inside the old 48 mm bbox, outside the real courtyard.
        c1 = cap("C1", "F", 147.0, 145.0, "SIG", "GND", ""),
        c2 = cap("C2", "F", 123.0, 148.0, "GND", "", ""),
        // Bottom parts directly underneath U1; R2 carries a stray 12 mm F.CrtYd that must be
        // ignored (only its own B.CrtYd counts).
        r1 = cap("R1", "B", 135.0, 146.0, "BOT", "GND", ""),
        r2 = cap(
            "R2",
            "B",
            135.0,
            138.0,
            "BOT",
            "GND",
            r#"(fp_rect (start -6 -6) (end 6 10) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd"))"#
        ),
    );

    let rules = DesignRules::jlcpcb_2l();
    let st = tracera_fp::parse_kicad_pcb(&pcb, &rules).unwrap();
    let u1 = &st.components["U1"];
    let w = u1.courtyard.max_x - u1.courtyard.min_x;
    let h = u1.courtyard.max_y - u1.courtyard.min_y;
    assert_eq!((w, h), (19_500_000, 41_200_000), "stem + antenna strip, not the 48 mm wings: {:?}", u1.courtyard);
    assert!(!u1.occupies_both_sides(), "0.2 mm EPAD thermal vias must not make U1 two-sided");
    let r2 = &st.components["R2"];
    assert_eq!(r2.side, Layer::Bottom);
    assert_eq!(r2.courtyard.max_x - r2.courtyard.min_x, 2_960_000, "stray F.CrtYd leaked into bottom part");

    let dec = tracera_fp::decompile_board_to_trc(&st);
    assert!(dec.contains("R1 = ") && dec.matches("side(\"bottom\")").count() >= 2, "{}", dec);
    let mut st_rt = BoardState::new();
    tracera_lang::eval_script(&mut st_rt, &dec, &mut NoopHooks).unwrap_or_else(|e| panic!("{}\n{}", e.msg, dec));
    assert_eq!(st_rt.components["R1"].side, Layer::Bottom);
    assert_eq!(st_rt.components["R2"].side, Layer::Bottom);
    assert_eq!(st_rt.components["U1"].courtyard, u1.courtyard);

    for (tag, s) in [("import", &st), ("roundtrip", &st_rt)] {
        let rep = tracera_drc::verify_board(s);
        let cy: Vec<_> = rep
            .drc_errors
            .iter()
            .filter(|v| v.kind == ViolationKind::DrcCourtyardOverlap)
            .map(|v| v.message.clone())
            .collect();
        assert!(cy.is_empty(), "{}: false courtyard overlaps: {:?}", tag, cy);
    }

    // The 48 mm antenna wings are kept as two extra courtyard pieces of U1 itself (no board-level
    // keep-outs): a part placed in a wing is still flagged after import, decompile -> eval and a
    // KiCad export -> re-import, and the pieces move with the part.
    assert!(st.keepouts.is_empty(), "{:?}", st.keepouts);
    assert_eq!(u1.courtyard_extra.len(), 2, "{:?}", u1.courtyard_extra);
    let pcb_w = pcb.replacen(
        "  (footprint \"RF_Module",
        &(cap("C3", "F", 152.0, 125.0, "", "", "") + "  (footprint \"RF_Module"),
        1,
    );
    let st_w = tracera_fp::parse_kicad_pcb(&pcb_w, &rules).unwrap();
    let mut st_wrt = BoardState::new();
    tracera_lang::eval_script(&mut st_wrt, &tracera_fp::decompile_board_to_trc(&st_w), &mut NoopHooks)
        .unwrap();
    let st_wk = tracera_fp::parse_kicad_pcb(&export_kicad_pcb(&st_wrt).unwrap(), &rules).unwrap();
    for s in [&st_wrt, &st_wk] {
        assert_eq!(s.components["U1"].courtyard, u1.courtyard);
        assert_eq!(s.components["U1"].courtyard_extra, u1.courtyard_extra);
    }
    let cy_of = |s: &BoardState| -> Vec<String> {
        tracera_drc::verify_board(s)
            .drc_errors
            .into_iter()
            .filter(|v| v.kind == ViolationKind::DrcCourtyardOverlap)
            .map(|v| v.message)
            .collect()
    };
    for (tag, s) in [("import", &st_w), ("roundtrip", &st_wrt), ("kicad", &st_wk)] {
        assert_eq!(cy_of(s), vec!["courtyard overlap between C3 and U1".to_string()], "{}", tag);
    }
    let mut moved = st_wrt.clone();
    // 20 mm west: the right wing slides off C3 and the stem lands on C2.
    std::sync::Arc::make_mut(&mut moved.components).get_mut("U1").unwrap().pos.x -= 20_000_000;
    assert_eq!(cy_of(&moved), vec!["courtyard overlap between C2 and U1".to_string()], "pieces must move with U1");

    // Via-size exemption edges: drill 0 (malformed) and non-SMD parts still claim both sides.
    let mut u = st.components["U1"].clone();
    for p in u.pads.iter_mut().filter(|p| p.hole_type == tracera_core::HoleType::Pth) {
        p.drill_nm = 0;
    }
    assert!(u.occupies_both_sides(), "drill 0 must not count as a via");
    let mut u = st.components["U1"].clone();
    u.mount_type = tracera_core::MountType::Mech;
    assert!(u.occupies_both_sides(), "only SMD parts get the via-size exemption");
}

/// Review regression: fine-pitch neck fanout is a fallback, so a QFN board that already routes with
/// legacy escapes must not grow neck-driven vias inside neighbouring pads.
#[test]
fn test_qfn_board_keeps_legacy_escapes_without_via_in_pad() {
    let src = include_str!("../../../exercises/ex04_qfn24_mcu_mini.trc");
    let mut s = Session::new(None);
    let r = s.eval(src, true, &[], RenderView::Both).unwrap();
    assert_eq!(r.report.drc_count() + r.report.unrouted_count(), 0);
    let vip: Vec<_> = r
        .report
        .lint_warnings
        .iter()
        .filter(|v| v.kind == tracera_core::ViolationKind::LintViaInPad)
        .map(|v| v.message.clone())
        .collect();
    assert!(vip.is_empty(), "{:?}", vip);
}
