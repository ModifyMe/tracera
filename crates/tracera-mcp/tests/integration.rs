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
    let pth = export_excellon_pth(&s1.state);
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
    let pth = export_excellon_pth(&s.state);
    assert!(pth.contains("G85"), "USB-C C165948 must emit G85 plated slots:\n{}", pth);
    let npth = export_excellon_npth(&s.state);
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
C1 = cap("0805", "10uF") | lcsc("C15850") | near(U1.VIN, gap=1.2, side="north")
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
