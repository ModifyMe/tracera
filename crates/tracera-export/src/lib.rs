//! Direct-to-fab Gerber X2/RS-274X, Excellon 2 (G85), JLCPCB BOM/CPL CSV,
//! KiCad 8 (.kicad_pcb + .kicad_pro + .kicad_sch), SPICE3 (.cir), and byte-for-byte
//! deterministic ZIP bundle (§6).

pub mod assembly;
pub mod excellon;
pub mod gerber;
pub mod kicad;
pub mod kicad_sch;
pub mod model3d;
pub mod spice;
pub mod zip;

pub use assembly::{export_bom_csv, export_cpl_csv};
pub use excellon::{
    export_excellon_npth, export_excellon_pth, export_excellon_span_files, has_npth_drills,
};
pub use gerber::export_gerber_set;
pub use kicad::{export_kicad_pcb, export_kicad_pro};
pub use kicad_sch::export_kicad_sch;
pub use model3d::{export_gltf, export_gltf_parts, export_step};
pub use spice::export_spice;
pub use tracera_core::expand_panel;
pub use zip::export_gerber_zip;

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{BTreeMap, BTreeSet};
    use std::sync::Arc;
    use tracera_core::{
        BoardOutline, BoardState, Component, CopperOrigin, HoleType, Keepout, KeepoutLayers,
        KeepoutShape, Layer, MountType, Net, NetClass, Pad, PadRef, PadShape, PinType,
        PlaneIntent, Pt, RectNm, SilkLabel, SilkPrimitive, Teardrop, TeardropConfig, TrackSegment,
        Via, NM_PER_MM,
    };

    fn make_pad(id: &str, pos: Pt, w: i64, h: i64, shape: PadShape) -> Pad {
        Pad {
            id: id.to_string(),
            pos,
            size: (w, h),
            rot_mdeg: 0,
            shape,
            hole_type: HoleType::None,
            drill_nm: 0,
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures: vec![RectNm::from_center_size(Pt::new(0, 0), w, h)],
            pin_type: PinType::Passive,
            thermal_relief: true,
            fine_pitch: false,
        }
    }

    fn make_comp(
        refdes: &str,
        fp: &str,
        mount_type: MountType,
        side: Layer,
        pos: Pt,
        rot_mdeg: i32,
        pads: Vec<Pad>,
    ) -> Component {
        Component {
            refdes: refdes.to_string(),
            footprint_name: fp.to_string(),
            value: "10k".to_string(),
            lcsc: Some("C12345".to_string()),
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type,
            dnp: false,
            side,
            pos,
            rot_mdeg,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::from_center_size(Pt::new(0, 0), 3 * NM_PER_MM, 2 * NM_PER_MM),
            body: RectNm::from_center_size(Pt::new(0, 0), 2 * NM_PER_MM, NM_PER_MM),
            pads,
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: vec![],
            courtyard_extra: Vec::new(),
            thermal_vias: vec![],
        }
    }

    fn base_board(w_mm: i64, h_mm: i64) -> BoardState {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            w_mm * NM_PER_MM,
            h_mm * NM_PER_MM,
            1_600_000,
            1,
        )));
        st
    }

    #[test]
    fn test_gerber_headers_polarity_g01_aper_func_and_teardrops() {
        let mut st = base_board(25, 20);
        let mut comps = BTreeMap::new();

        // Top SMD resistor
        let r1 = make_comp(
            "R1",
            "0603",
            MountType::Smd,
            Layer::Top,
            Pt::new(8 * NM_PER_MM, 10 * NM_PER_MM),
            0,
            vec![make_pad(
                "1",
                Pt::new(-750_000, 0),
                800_000,
                900_000,
                PadShape::Rect,
            )],
        );
        comps.insert("R1".into(), r1);

        // PTH header pin
        let mut pth_pad = make_pad("1", Pt::new(0, 0), 1_700_000, 1_700_000, PadShape::Circle);
        pth_pad.hole_type = HoleType::Pth;
        pth_pad.drill_nm = 1_000_000;
        pth_pad.paste_apertures.clear();
        let j1 = make_comp(
            "J1",
            "Header_1x1",
            MountType::Tht,
            Layer::Top,
            Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            0,
            vec![pth_pad],
        );
        comps.insert("J1".into(), j1);

        // Fiducial
        let mut fid_pad = make_pad("1", Pt::new(0, 0), NM_PER_MM, NM_PER_MM, PadShape::Circle);
        fid_pad.paste_apertures.clear();
        fid_pad.mask_expansion_nm = Some(500_000);
        let f1 = make_comp(
            "F1",
            "Fiducial_1mm",
            MountType::Mech,
            Layer::Top,
            Pt::new(5 * NM_PER_MM, 5 * NM_PER_MM),
            0,
            vec![fid_pad],
        );
        comps.insert("F1".into(), f1);
        st.components = Arc::new(comps);

        st.tracks = Arc::new(vec![TrackSegment {
            layer: Layer::Top,
            a: Pt::new(8 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            width_nm: 250_000,
            net: "SIG".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        }]);
        st.vias = Arc::new(vec![Via {
            pos: Pt::new(12 * NM_PER_MM, 10 * NM_PER_MM),
            drill_nm: 300_000,
            outer_dia_nm: 600_000,
            net: "SIG".into(),
            origin: CopperOrigin::Auto,
            tented_top: false,
            tented_bottom: true,
            locked: false,
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: tracera_core::ViaKind::Through,
            filled_capped: false,
        }]);
        st.teardrops = Arc::new(vec![Teardrop {
            layer: Layer::Top,
            net: "SIG".into(),
            poly: [
                Pt::new(12_000_000, 10_300_000),
                Pt::new(12_000_000, 9_700_000),
                Pt::new(12_600_000, 9_875_000),
                Pt::new(12_600_000, 10_125_000),
                Pt::new(12_000_000, 10_300_000),
            ],
        }]);

        let files: BTreeMap<String, String> =
            export_gerber_set(&st, "board").unwrap().into_iter().collect();
        assert_eq!(files.len(), 9);

        // Mandatory G01* on every Gerber file
        for (name, content) in &files {
            assert!(content.contains("\nG01*\n"), "missing G01* in {}", name);
        }

        // Soldermask layers: Negative polarity
        assert!(files["board.GTS"].contains("%TF.FilePolarity,Negative*%"));
        assert!(!files["board.GTS"].contains("%TF.FilePolarity,Positive*%"));
        assert!(files["board.GBS"].contains("%TF.FilePolarity,Negative*%"));

        // Outline (.GKO): NO FilePolarity, HAS Profile AperFunction
        assert!(!files["board.GKO"].contains("%TF.FilePolarity"));
        assert!(files["board.GKO"].contains("%TF.FileFunction,Profile,NP*%"));
        assert!(files["board.GKO"].contains("%TA.AperFunction,Profile*%"));

        // Top copper: Positive, all expected AperFunctions, and teardrop G36/G37 under %LPD*%
        let gtl = &files["board.GTL"];
        assert!(gtl.contains("%TF.FilePolarity,Positive*%"));
        assert!(gtl.contains("%TA.AperFunction,Conductor*%"));
        assert!(gtl.contains("%TA.AperFunction,ViaPad*%"));
        assert!(gtl.contains("%TA.AperFunction,SMDPad,CuDef*%"));
        assert!(gtl.contains("%TA.AperFunction,ComponentPad*%"));
        assert!(gtl.contains("%TA.AperFunction,FiducialPad,Local*%"));
        assert!(gtl.contains("G04 Drilled-Junction Teardrops*"));
        assert!(gtl.contains("G36*\nX12000000Y10300000D02*"));
        assert!(gtl.contains("G37*"));
    }

    #[test]
    fn test_gerber_literal_macros_trr_tob_trt_and_predispatch() {
        let mut st = base_board(30, 30);
        let mut pads = Vec::new();

        // 1. Degenerate RoundedRect r == 0 -> Rect (no TRR)
        pads.push(make_pad(
            "p_r0",
            Pt::new(-10 * NM_PER_MM, 0),
            1_000_000,
            600_000,
            PadShape::RoundedRect { radius_nm: 0 },
        ));
        // 2. Degenerate RoundedRect 2r >= w && 2r >= h -> Circle
        pads.push(make_pad(
            "p_circ",
            Pt::new(-8 * NM_PER_MM, 0),
            800_000,
            800_000,
            PadShape::RoundedRect { radius_nm: 500_000 },
        ));
        // 3. Degenerate RoundedRect 2r >= min(w,h) at 0 deg -> Obround %ADD..O
        pads.push(make_pad(
            "p_obr0",
            Pt::new(-6 * NM_PER_MM, 0),
            1_200_000,
            500_000,
            PadShape::RoundedRect { radius_nm: 250_000 },
        ));
        // 4. 90-deg rotated RoundedRect -> swapped (w,h), rot=0, %AMTRR
        let mut p_rr90 = make_pad(
            "p_rr90",
            Pt::new(-4 * NM_PER_MM, 0),
            1_000_000,
            500_000,
            PadShape::RoundedRect { radius_nm: 100_000 },
        );
        p_rr90.rot_mdeg = 90_000;
        pads.push(p_rr90);
        // 5. 45-deg rotated RoundedRect -> %AMTRR with 6-dec pre-rotated Prim 1
        let mut p_rr45 = make_pad(
            "p_rr45",
            Pt::new(-2 * NM_PER_MM, 0),
            1_000_000,
            600_000,
            PadShape::RoundedRect { radius_nm: 100_000 },
        );
        p_rr45.rot_mdeg = 45_000;
        pads.push(p_rr45);
        // 6. 45-deg rotated Obround with w > h -> %AMTOB with Prim 20 rot=0
        let mut p_ob_wh = make_pad(
            "p_ob_wh",
            Pt::new(2 * NM_PER_MM, 0),
            1_200_000,
            400_000,
            PadShape::Obround,
        );
        p_ob_wh.rot_mdeg = 45_000;
        pads.push(p_ob_wh);
        // 7. 45-deg rotated Obround with h > w -> %AMTOB with Prim 20 rot=0 (perpendicular endpoints)
        let mut p_ob_hw = make_pad(
            "p_ob_hw",
            Pt::new(6 * NM_PER_MM, 0),
            400_000,
            1_200_000,
            PadShape::Obround,
        );
        p_ob_hw.rot_mdeg = 45_000;
        pads.push(p_ob_hw);
        // 8. 30-deg rotated Rect -> %AMTRT
        let mut p_rotrect = make_pad(
            "p_rotrect",
            Pt::new(10 * NM_PER_MM, 0),
            1_000_000,
            500_000,
            PadShape::Rect,
        );
        p_rotrect.rot_mdeg = 30_000;
        pads.push(p_rotrect);

        let mut comps = BTreeMap::new();
        comps.insert(
            "U1".into(),
            make_comp(
                "U1",
                "TestPads",
                MountType::Smd,
                Layer::Top,
                Pt::new(15 * NM_PER_MM, 15 * NM_PER_MM),
                0,
                pads,
            ),
        );
        st.components = Arc::new(comps);

        let files: BTreeMap<String, String> =
            export_gerber_set(&st, "board").unwrap().into_iter().collect();
        let gtl = &files["board.GTL"];

        // Zero $ macro variables, zero legacy %AMROUNDRECT / %AMRRECT
        assert!(!gtl.contains('$'), "Gerber must contain zero $ macro vars:\n{}", gtl);
        assert!(!gtl.contains("%AMROUNDRECT"));
        assert!(!gtl.contains("%AMRRECT"));

        // Degenerate dispatches emitted standard apertures
        assert!(gtl.contains("R,1.0000X0.6000*%"));
        assert!(gtl.contains("C,0.8000*%"));
        assert!(gtl.contains("O,1.2000X0.5000*%"));

        // 90-deg RoundedRect swapped (1.0, 0.5) -> (0.5, 1.0) at angle 0
        assert!(gtl.contains("21,1,0.300000,1.000000,0,0,0*"));
        assert!(gtl.contains("21,1,0.500000,0.800000,0,0,0*"));

        // Verify ALL Prim 1 lines have exactly 4 params (5 comma-separated tokens) and NO rotation arg
        let mut prim1_count = 0usize;
        let mut prim20_lines = Vec::new();
        for line in gtl.lines() {
            if line.starts_with("1,1,") {
                let body = line.trim_end_matches('%').trim_end_matches('*');
                let fields: Vec<&str> = body.split(',').collect();
                assert_eq!(
                    fields.len(),
                    5,
                    "Prim 1 must have exactly 4 params (no rotation arg): {}",
                    line
                );
                prim1_count += 1;
            }
            if line.starts_with("20,1,") {
                let body = line.trim_end_matches('%').trim_end_matches('*');
                let fields: Vec<&str> = body.split(',').collect();
                assert_eq!(fields.len(), 8, "Prim 20 must have 7 params: {}", line);
                assert_eq!(
                    fields[7], "0",
                    "Prim 20 rotation (7th param) MUST be 0 on pre-rotated obround: {}",
                    line
                );
                prim20_lines.push(line.to_string());
            }
        }
        // Two TRR (4 Prim 1 each) + two TOB (2 Prim 1 each) = 12 Prim 1 lines
        assert_eq!(prim1_count, 12);
        // Two TOB macros: one for w>h (endpoints (-0.282843,-0.282843)->(0.282843,0.282843))
        // and one for h>w (endpoints (0.282843,-0.282843)->(-0.282843,0.282843))
        assert_eq!(prim20_lines.len(), 2);
        assert_ne!(
            prim20_lines[0], prim20_lines[1],
            "w>h and h>w rotated obrounds must have distinct perpendicular endpoints"
        );
        assert!(gtl.contains("%AMTRR"));
        assert!(gtl.contains("%AMTOB"));
        assert!(gtl.contains("%AMTRT"));
    }

    #[test]
    fn test_gerber_paste_rotates_offset_apertures_and_small_board_no_panic() {
        // 1. Rotated pad with offset paste aperture
        let mut st = base_board(20, 20);
        let mut pad = make_pad("1", Pt::new(0, 0), 2_000_000, 1_000_000, PadShape::Rect);
        pad.rot_mdeg = 90_000;
        pad.paste_apertures = vec![RectNm::from_center_size(
            Pt::new(1_000_000, 0),
            600_000,
            600_000,
        )];
        let mut comps = BTreeMap::new();
        comps.insert(
            "U1".into(),
            make_comp(
                "U1",
                "RotPaste",
                MountType::Smd,
                Layer::Top,
                Pt::new(5 * NM_PER_MM, 5 * NM_PER_MM),
                0,
                vec![pad],
            ),
        );
        st.components = Arc::new(comps);

        let files: BTreeMap<String, String> =
            export_gerber_set(&st, "board").unwrap().into_iter().collect();
        // Offset (+1mm, 0) rotated +90 deg -> (0, +1mm), world pos = (5mm, 6mm)
        assert!(
            files["board.GTP"].contains("X5000000Y6000000D03*"),
            "rotated paste aperture center misaligned:\n{}",
            files["board.GTP"]
        );

        // 2. Narrow 2.0 x 2.0 mm board (< 3 mm) must NOT panic in export_silk and must emit refdes strokes
        let mut small = base_board(2, 2);
        let mut scomps = BTreeMap::new();
        scomps.insert(
            "R1".into(),
            make_comp(
                "R1",
                "0402",
                MountType::Smd,
                Layer::Top,
                Pt::new(NM_PER_MM, NM_PER_MM),
                0,
                vec![make_pad("1", Pt::new(0, 0), 500_000, 500_000, PadShape::Rect)],
            ),
        );
        small.components = Arc::new(scomps);
        let sfiles: BTreeMap<String, String> =
            export_gerber_set(&small, "tiny").unwrap().into_iter().collect();
        assert!(sfiles["tiny.GTO"].contains("D01*"), "expected auto-refdes silk strokes");
    }

    #[test]
    fn test_cpl_bottom_rotation_group_math() {
        let mut st = base_board(30, 30);
        let mut comps = BTreeMap::new();

        let b0 = make_comp(
            "U1",
            "SOT-23",
            MountType::Smd,
            Layer::Bottom,
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            0,
            vec![],
        );
        let b90 = make_comp(
            "U2",
            "SOT-23",
            MountType::Smd,
            Layer::Bottom,
            Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            90_000,
            vec![],
        );
        let mut b90_off = make_comp(
            "U3",
            "SOT-23",
            MountType::Smd,
            Layer::Bottom,
            Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            90_000,
            vec![],
        );
        b90_off.cpl_rot_offset_mdeg = 90_000;
        let t90 = make_comp(
            "U4",
            "SOT-23",
            MountType::Smd,
            Layer::Top,
            Pt::new(25 * NM_PER_MM, 10 * NM_PER_MM),
            90_000,
            vec![],
        );

        comps.insert("U1".into(), b0);
        comps.insert("U2".into(), b90);
        comps.insert("U3".into(), b90_off);
        comps.insert("U4".into(), t90);
        st.components = Arc::new(comps);

        let cpl = export_cpl_csv(&st).unwrap();
        assert!(cpl.contains("U1,10.000mm,10.000mm,Bottom,0\n"), "cpl:\n{}", cpl);
        assert!(cpl.contains("U2,15.000mm,10.000mm,Bottom,270\n"), "cpl:\n{}", cpl);
        assert!(cpl.contains("U3,20.000mm,10.000mm,Bottom,0\n"), "cpl:\n{}", cpl);
        assert!(cpl.contains("U4,25.000mm,10.000mm,Top,90\n"), "cpl:\n{}", cpl);
    }

    #[test]
    fn test_excellon_horizontal_rotated_slots_g05_and_zip_empty_npth() {
        let mut st = base_board(30, 20);
        // Horizontal slot (sx=1.6mm > sy=0.6mm) with pad.rot_mdeg=90 -> becomes vertical (0, +-0.5mm)
        let mut slot_pad = make_pad("SH1", Pt::new(0, 0), 2_200_000, 1_200_000, PadShape::Obround);
        slot_pad.hole_type = HoleType::Pth;
        slot_pad.drill_nm = 600_000;
        slot_pad.slot_nm = Some((1_600_000, 600_000));
        slot_pad.rot_mdeg = 90_000;
        slot_pad.paste_apertures.clear();

        // Also a round PTH hole using same tool diameter (0.6mm) to verify G05 after G85
        let mut rnd_pad = make_pad("P1", Pt::new(4 * NM_PER_MM, 0), 1_200_000, 1_200_000, PadShape::Circle);
        rnd_pad.hole_type = HoleType::Pth;
        rnd_pad.drill_nm = 600_000;
        rnd_pad.paste_apertures.clear();

        let mut comps = BTreeMap::new();
        comps.insert(
            "J1".into(),
            make_comp(
                "J1",
                "USB-C",
                MountType::Tht,
                Layer::Top,
                Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
                0,
                vec![slot_pad, rnd_pad],
            ),
        );
        st.components = Arc::new(comps);

        let pth = export_excellon_pth(&st).unwrap();
        // Tool dia = 0.600 mm, endpoints (10.000, 9.500) -> (10.000, 10.500)
        assert!(pth.contains("T01C0.600"), "pth:\n{}", pth);
        assert!(
            pth.contains("X10.000Y9.500G85X10.000Y10.500\nG05\n"),
            "missing exact G85 + G05:\n{}",
            pth
        );
        assert!(!has_npth_drills(&st).unwrap());

        // ZIP omits -NPTH.drl when no NPTH drills exist
        let zip1 = export_gerber_zip(&st, "board").unwrap();
        let zip2 = export_gerber_zip(&st, "board").unwrap();
        assert_eq!(zip1, zip2, "ZIP must be byte-for-byte deterministic");
        let zip_str = String::from_utf8_lossy(&zip1);
        assert!(zip_str.contains("board-PTH.drl"));
        assert!(!zip_str.contains("board-NPTH.drl"));

        // Adding an NPTH drill includes board-NPTH.drl
        let mut npth_pad = make_pad("H1", Pt::new(0, 0), 0, 0, PadShape::Circle);
        npth_pad.hole_type = HoleType::Npth;
        npth_pad.drill_nm = 3_200_000;
        npth_pad.paste_apertures.clear();
        Arc::make_mut(&mut st.components).insert(
            "H_M3".into(),
            make_comp(
                "H_M3",
                "MountingHole_M3",
                MountType::Mech,
                Layer::Top,
                Pt::new(3 * NM_PER_MM, 3 * NM_PER_MM),
                0,
                vec![npth_pad],
            ),
        );
        assert!(has_npth_drills(&st).unwrap());
        let zip3 = export_gerber_zip(&st, "board").unwrap();
        assert!(String::from_utf8_lossy(&zip3).contains("board-NPTH.drl"));
    }

    #[test]
    fn test_kicad8_full_v21_compliance() {
        let mut st = base_board(40, 30);

        // QFN with solid ePad + 2x2 segmented paste + Pin-1 filled circle + non-thermal PTH shield + thermal PTH pin
        let mut epad = make_pad("epad", Pt::new(0, 0), 3_000_000, 3_000_000, PadShape::Rect);
        epad.thermal_relief = false;
        epad.paste_apertures = vec![
            RectNm::from_center_size(Pt::new(-700_000, -700_000), 1_000_000, 1_000_000),
            RectNm::from_center_size(Pt::new(700_000, -700_000), 1_000_000, 1_000_000),
            RectNm::from_center_size(Pt::new(-700_000, 700_000), 1_000_000, 1_000_000),
            RectNm::from_center_size(Pt::new(700_000, 700_000), 1_000_000, 1_000_000),
        ];
        let mut sh_pth = make_pad("SH1", Pt::new(3_000_000, 0), 1_600_000, 1_600_000, PadShape::Circle);
        sh_pth.hole_type = HoleType::Pth;
        sh_pth.drill_nm = 800_000;
        sh_pth.thermal_relief = false;
        sh_pth.paste_apertures.clear();
        let mut th_pth = make_pad("TH1", Pt::new(-3_000_000, 0), 1_600_000, 1_600_000, PadShape::Circle);
        th_pth.hole_type = HoleType::Pth;
        th_pth.drill_nm = 800_000;
        th_pth.thermal_relief = true;
        th_pth.paste_apertures.clear();

        let mut u1 = make_comp(
            "U1",
            "QFN-24",
            MountType::Smd,
            Layer::Top,
            Pt::new(20 * NM_PER_MM, 15 * NM_PER_MM),
            0,
            vec![epad, sh_pth, th_pth],
        );
        u1.silk.push(SilkPrimitive::Circle {
            center: Pt::new(-2_000_000, 2_000_000),
            radius_nm: 250_000,
            width_nm: 150_000,
            filled: true,
        });
        u1.silk.push(SilkPrimitive::Circle {
            center: Pt::new(2_000_000, 2_000_000),
            radius_nm: 300_000,
            width_nm: 150_000,
            filled: false,
        });

        let r_bot = make_comp(
            "R1",
            "0603",
            MountType::Smd,
            Layer::Bottom,
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            90_000,
            vec![make_pad("1", Pt::new(0, 0), 800_000, 900_000, PadShape::Rect)],
        );

        let mut comps = BTreeMap::new();
        comps.insert("U1".into(), u1);
        comps.insert("R1".into(), r_bot);
        st.components = Arc::new(comps);

        // Nets: GND + custom HV net class
        let mut nets = BTreeMap::new();
        nets.insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![
                    PadRef::new("U1", "epad"),
                    PadRef::new("U1", "SH1"),
                    PadRef::new("U1", "TH1"),
                ],
                class: NetClass::default(),
                power_source: false,
            },
        );
        nets.insert(
            "HV_BUS".into(),
            Net {
                name: "HV_BUS".into(),
                pads: vec![PadRef::new("R1", "1")],
                class: NetClass {
                    width_nm: Some(650_000),
                    clearance_nm: Some(1_250_000),
                    via_drill_nm: Some(400_000),
                    via_od_nm: Some(800_000),
                    priority: 5,
                    voltage_coated_warn_v: None,
                    voltage_mv: None,
                    current_ma: None,
                },
                power_source: true,
            },
        );
        st.nets = Arc::new(nets);

        // Vias: one untented, one fully tented
        st.vias = Arc::new(vec![
            Via {
                pos: Pt::new(12 * NM_PER_MM, 15 * NM_PER_MM),
                drill_nm: 300_000,
                outer_dia_nm: 600_000,
                net: "GND".into(),
                origin: CopperOrigin::Auto,
                tented_top: false,
                tented_bottom: false,
                locked: false,
                start_layer: Layer::Top,
                end_layer: Layer::Bottom,
                kind: tracera_core::ViaKind::Through,
                filled_capped: false,
            },
            Via {
                pos: Pt::new(14 * NM_PER_MM, 15 * NM_PER_MM),
                drill_nm: 300_000,
                outer_dia_nm: 600_000,
                net: "GND".into(),
                origin: CopperOrigin::Auto,
                tented_top: true,
                tented_bottom: true,
                locked: false,
                start_layer: Layer::Top,
                end_layer: Layer::Bottom,
                kind: tracera_core::ViaKind::Through,
                filled_capped: false,
            },
        ]);

        st.teardrops_cfg = Some(TeardropConfig::default());
        let mk_td = |c: Pt| Teardrop {
            layer: Layer::Top,
            net: "GND".into(),
            poly: [
                c,
                Pt::new(c.x, c.y - 250_000),
                Pt::new(c.x + 600_000, c.y - 100_000),
                Pt::new(c.x + 600_000, c.y + 100_000),
                Pt::new(c.x, c.y + 250_000),
            ],
        };
        st.teardrops = Arc::new(vec![
            mk_td(Pt::new(23 * NM_PER_MM, 15 * NM_PER_MM)), // U1.SH1
            mk_td(Pt::new(12 * NM_PER_MM, 15 * NM_PER_MM)), // via 0
            mk_td(Pt::new(14 * NM_PER_MM, 15 * NM_PER_MM)), // via 1
        ]);

        // Zones: one thermal, one solid
        st.plane_intents = Arc::new(vec![
            PlaneIntent {
                net: "GND".into(),
                layer: Layer::Bottom,
                clearance_nm: 250_000,
                thermal: true,
                spoke_width_nm: 300_000,
                bounds: None,
            polygon: Vec::new(),
        },
            PlaneIntent {
                net: "GND".into(),
                layer: Layer::Top,
                clearance_nm: 300_000,
                thermal: false,
                spoke_width_nm: 300_000,
                bounds: None,
            polygon: Vec::new(),
        },
        ]);

        // Keepout
        st.keepouts = Arc::new(vec![Keepout {
            label: "ANT_KO".into(),
            shape: KeepoutShape::Rect(RectNm::new(0, 0, 5 * NM_PER_MM, 5 * NM_PER_MM)),
            layers: KeepoutLayers::Both,
            block_copper: true,
            block_vias: true,
            block_components: false,
            block_pour: true,
            owner_ref: None,
        }]);

        // User label + hoisted auto_refdes labels
        st.labels = Arc::new(vec![SilkLabel {
            text: "REV 2.1".into(),
            pos: Pt::new(30 * NM_PER_MM, 5 * NM_PER_MM),
            layer: Layer::Top,
            size_nm: 1_000_000,
            stroke_nm: 150_000,
            rot_mdeg: 0,
            auto_refdes: None,
        }]);
        tracera_core::refresh_auto_refdes(&mut st);

        let pcb = export_kicad_pcb(&st).unwrap();
        // Forbidden KiCad 9 / broken tokens must NEVER appear
        assert!(!pcb.contains("curved_edges"), "curved_edges is a KiCad 8 parse error!");
        assert!(!pcb.contains("(tenting"), "(tenting ...) is KiCad 9 only!");
        assert!(!pcb.contains("(priority 1)"), "never emit priority-1 zone teardrops!");

        // Required KiCad 8.0 tokens
        assert!(pcb.contains("(layer \"F.CrtYd\")"));
        assert!(pcb.contains("(layer \"B.CrtYd\")"));
        assert!(pcb.contains("(fp_rect "));
        assert!(pcb.contains("(fp_circle "));
        assert!(pcb.contains("(fill solid)"));
        assert!(pcb.contains("(fill none)"));
        // Segmented ePad paste: main pad omits F.Paste, emits 4 paste-only sub-pads + (zone_connect 2)
        assert!(pcb.contains("(pad \"epad\" smd rect "));
        assert!(pcb.contains("(zone_connect 2)"));
        assert_eq!(pcb.matches("(pad \"\" smd rect ").count(), 4);
        // Zone fill & connect_pads
        assert!(pcb.contains("(island_removal_mode 0)"));
        assert!(pcb.contains("(connect_pads (clearance 0.2500))"));
        assert!(pcb.contains("(connect_pads yes (clearance 0.3000))"));
        // Keepout rule area
        assert!(pcb.contains("(keepout (tracks not_allowed) (vias not_allowed) (pads not_allowed) (copperpour not_allowed) (footprints allowed))"));
        // Native KiCad 8.0 teardrops with (curve_points 0) on non-thermal PTH pad + 2 vias = 3 occurrences
        let td_tok = "(teardrops (best_length_ratio 0.5) (max_length 1) (best_width_ratio 0.9) (max_width 2) (curve_points 0) (filter_ratio 0.9) (enabled yes) (allow_two_segments yes) (prefer_zone_connections yes))";
        assert_eq!(pcb.matches(td_tok).count(), 3, "expected teardrops on 1 non-thermal PTH + 2 vias");
        // Untented via mask gr_circle (1 untented via -> 1 F.Mask + 1 B.Mask)
        assert_eq!(pcb.matches("(layer \"F.Mask\")").count(), 1);
        assert_eq!(pcb.matches("(layer \"B.Mask\")").count(), 1);
        // No duplicate gr_text for auto_refdes; only user "REV 2.1" emitted as gr_text
        assert_eq!(pcb.matches("(gr_text ").count(), 1);
        assert!(pcb.contains("(gr_text \"REV 2.1\""));

        // .kicad_pro schema v3 net_settings
        let pro = export_kicad_pro(&st);
        assert!(pro.contains("\"version\": 3"));
        assert!(pro.contains("\"via_diameter\": 0.8000"));
        assert!(!pro.contains("\"via_dia\""), "must use via_diameter, never via_dia");
        assert!(pro.contains("\"netclass_assignments\": {}"));
        assert!(pro.contains("\"netclass_patterns\": ["));
        assert!(pro.contains("\"netclass\": \"Tracera_HV_BUS\""));
        assert!(pro.contains("\"pattern\": \"HV_BUS\""));
    }

    #[test]
    fn test_gerber_negative_mask_expansion_and_punctuation_glyphs() {
        let mut st = base_board(20, 20);
        Arc::make_mut(&mut st.rules).mask_expansion_nm = -250_000;

        // Pad whose mask shrinks <= 0 (skipped), and pad whose rounded corner clamps to 0
        let mut p_vanish = make_pad(
            "1",
            Pt::new(-2 * NM_PER_MM, 0),
            400_000,
            400_000,
            PadShape::RoundedRect { radius_nm: 100_000 },
        );
        p_vanish.mask_expansion_nm = Some(-250_000);
        let mut p_clamp = make_pad(
            "2",
            Pt::new(2 * NM_PER_MM, 0),
            600_000,
            600_000,
            PadShape::RoundedRect { radius_nm: 50_000 },
        );
        p_clamp.mask_expansion_nm = Some(-100_000);

        let mut comps = BTreeMap::new();
        comps.insert(
            "R1".into(),
            make_comp(
                "R1",
                "0402",
                MountType::Smd,
                Layer::Top,
                Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
                0,
                vec![p_vanish, p_clamp],
            ),
        );
        st.components = Arc::new(comps);
        st.vias = Arc::new(vec![Via {
            pos: Pt::new(5 * NM_PER_MM, 5 * NM_PER_MM),
            drill_nm: 200_000,
            outer_dia_nm: 400_000,
            net: "N1".into(),
            origin: CopperOrigin::Auto,
            tented_top: false,
            tented_bottom: false,
            locked: false,
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: tracera_core::ViaKind::Through,
            filled_capped: false,
        }]);
        st.labels = Arc::new(vec![SilkLabel {
            text: ",:#()".into(),
            pos: Pt::new(10 * NM_PER_MM, 16 * NM_PER_MM),
            layer: Layer::Top,
            size_nm: 1_200_000,
            stroke_nm: 150_000,
            rot_mdeg: 0,
            auto_refdes: None,
        }]);

        let files: BTreeMap<String, String> =
            export_gerber_set(&st, "board").unwrap().into_iter().collect();
        let gts = &files["board.GTS"];
        // Via (400k - 500k <= 0) and p_vanish (400k - 500k <= 0) omitted; p_clamp emits 0.4000X0.4000
        assert!(gts.contains("R,0.4000X0.4000*%"), "gts:\n{}", gts);
        assert!(!gts.contains("ViaPad"), "negative-diameter via mask must be skipped:\n{}", gts);
        for line in gts.lines() {
            if line.starts_with("%ADD") {
                assert!(!line.contains('-'), "illegal negative aperture in GTS: {}", line);
                assert!(!line.contains(",0.0000"), "illegal zero aperture in GTS: {}", line);
            }
        }

        // Verify punctuation glyphs `,:#()` are distinct from `?` fallback
        let mut st_q = base_board(20, 20);
        st_q.labels = Arc::new(vec![SilkLabel {
            text: "?????".into(),
            pos: Pt::new(10 * NM_PER_MM, 16 * NM_PER_MM),
            layer: Layer::Top,
            size_nm: 1_200_000,
            stroke_nm: 150_000,
            rot_mdeg: 0,
            auto_refdes: None,
        }]);
        let gto_punct = &files["board.GTO"];
        let gto_q = &export_gerber_set(&st_q, "board")
            .unwrap()
            .into_iter()
            .collect::<BTreeMap<_, _>>()["board.GTO"];
        assert_ne!(gto_punct, gto_q, "punctuation glyphs must not fall back to '?'");
        assert!(gto_punct.contains("D01*"));
    }

    #[test]
    fn test_excellon_x2_file_function_2l_and_4l_pth_npth() {
        let mut st2 = base_board(20, 20);
        let pth2 = export_excellon_pth(&st2).unwrap();
        let npth2 = export_excellon_npth(&st2).unwrap();
        assert!(pth2.contains(";#@! TF.FileFunction,Plated,1,2,PTH\n"), "pth2:\n{}", pth2);
        assert!(npth2.contains(";#@! TF.FileFunction,NonPlated,1,2,NPTH\n"), "npth2:\n{}", npth2);

        let mut ol4 = BoardOutline::rect(20 * NM_PER_MM, 20 * NM_PER_MM, 1_600_000, 1);
        ol4.layer_count = 4;
        ol4.stackup = tracera_core::StackupKind::Jlc04161h7628;
        st2.outline = Some(Arc::new(ol4));
        let pth4 = export_excellon_pth(&st2).unwrap();
        let npth4 = export_excellon_npth(&st2).unwrap();
        assert!(pth4.contains(";#@! TF.FileFunction,Plated,1,4,PTH\n"), "pth4:\n{}", pth4);
        assert!(npth4.contains(";#@! TF.FileFunction,NonPlated,1,4,NPTH\n"), "npth4:\n{}", npth4);
    }

    #[test]
    fn test_kicad8_layers_npth_size_dnp_4l_stackup_and_zone_clip() {
        // 4L 0.8mm board with Standard2L fallback -> should default to Jlc04161h7628 and derive core = 0.259mm
        let mut outline = BoardOutline::rect(30 * NM_PER_MM, 20 * NM_PER_MM, 800_000, 1);
        outline.layer_count = 4;
        outline.stackup = tracera_core::StackupKind::Standard2L;
        outline.vscore_lines.push((Pt::new(15 * NM_PER_MM, 0), Pt::new(15 * NM_PER_MM, 20 * NM_PER_MM)));

        let mut st = BoardState::new();
        st.outline = Some(Arc::new(outline));
        Arc::make_mut(&mut st.rules).mask_expansion_nm = -350_000;

        // NPTH round hole with size (0,0) and NPTH slot with size (0,0)
        let mut npth_round = make_pad("H1", Pt::new(0, 0), 0, 0, PadShape::Circle);
        npth_round.hole_type = HoleType::Npth;
        npth_round.drill_nm = 3_200_000;
        npth_round.paste_apertures.clear();

        let mut npth_slot = make_pad("H2", Pt::new(5 * NM_PER_MM, 0), 0, 0, PadShape::Obround);
        npth_slot.hole_type = HoleType::Npth;
        npth_slot.drill_nm = 1_000_000;
        npth_slot.slot_nm = Some((2_400_000, 1_000_000));
        npth_slot.paste_apertures.clear();

        // DNP SMD component with both normal pad and segmented custom paste pad
        let mut dnp_epad = make_pad("ep", Pt::new(0, 0), 3_000_000, 3_000_000, PadShape::Rect);
        dnp_epad.paste_apertures = vec![
            RectNm::from_center_size(Pt::new(-600_000, 0), 800_000, 800_000),
            RectNm::from_center_size(Pt::new(600_000, 0), 800_000, 800_000),
        ];
        let mut u_dnp = make_comp(
            "U_DNP",
            "QFN-16",
            MountType::Smd,
            Layer::Top,
            Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            0,
            vec![
                make_pad("1", Pt::new(-2 * NM_PER_MM, 0), 600_000, 600_000, PadShape::Rect),
                dnp_epad,
            ],
        );
        u_dnp.dnp = true;

        let mut comps = BTreeMap::new();
        comps.insert(
            "H_M3".into(),
            make_comp(
                "H_M3",
                "MountingHole_M3",
                MountType::Mech,
                Layer::Top,
                Pt::new(4 * NM_PER_MM, 4 * NM_PER_MM),
                0,
                vec![npth_round, npth_slot],
            ),
        );
        comps.insert("U_DNP".into(), u_dnp);
        st.components = Arc::new(comps);

        // Untented via with negative mask_r = 300k - 350k = -50k <= 0 -> must emit 0 gr_circle
        st.vias = Arc::new(vec![Via {
            pos: Pt::new(12 * NM_PER_MM, 10 * NM_PER_MM),
            drill_nm: 300_000,
            outer_dia_nm: 600_000,
            net: "GND".into(),
            origin: CopperOrigin::Auto,
            tented_top: false,
            tented_bottom: false,
            locked: false,
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: tracera_core::ViaKind::Through,
            filled_capped: false,
        }]);

        // One degenerate zero-area bounded zone (touching only x == 0 edge) + one valid zone
        st.plane_intents = Arc::new(vec![
            PlaneIntent {
                net: "GND".into(),
                layer: Layer::Bottom,
                clearance_nm: 250_000,
                thermal: true,
                spoke_width_nm: 300_000,
                bounds: Some(RectNm::new(-5 * NM_PER_MM, 0, 0, 20 * NM_PER_MM)),
            polygon: Vec::new(),
        },
            PlaneIntent {
                net: "GND".into(),
                layer: Layer::In1,
                clearance_nm: 250_000,
                thermal: true,
                spoke_width_nm: 300_000,
                bounds: Some(RectNm::new(0, 0, 15 * NM_PER_MM, 20 * NM_PER_MM)),
            polygon: Vec::new(),
        },
        ]);

        let pcb = export_kicad_pcb(&st).unwrap();
        // KiCad 8 canonical technical layer IDs
        assert!(pcb.contains("    (34 \"B.Paste\" user)\n"));
        assert!(pcb.contains("    (35 \"F.Paste\" user)\n"));
        assert!(pcb.contains("    (36 \"B.SilkS\" user)\n"));
        assert!(pcb.contains("    (37 \"F.SilkS\" user)\n"));
        assert!(pcb.contains("    (38 \"B.Mask\" user)\n"));
        assert!(pcb.contains("    (39 \"F.Mask\" user)\n"));
        assert!(pcb.contains("    (40 \"User.Drawings\" user)\n"));

        // 4L 0.8mm stackup fallback to 7628 (prepreg 0.2104, derived core 0.259)
        assert!(pcb.contains("(thickness 0.2104) (material \"FR4\") (epsilon_r 4.6)"), "pcb:\n{}", pcb);
        assert!(pcb.contains("(type \"core\") (thickness 0.259)"), "pcb:\n{}", pcb);

        // NPTH non-zero sizes
        assert!(!pcb.contains("(size 0.0000 0.0000)"), "NPTH pad must never emit 0x0 size");
        assert!(pcb.contains("(pad \"H1\" np_thru_hole circle (at 0.0000 0.0000 0) (size 3.2000 3.2000)"));
        assert!(pcb.contains("(pad \"H2\" np_thru_hole oval (at 5.0000 0.0000 0) (size 2.4000 1.0000)"));

        // DNP footprint emits (attr smd dnp), omits F.Paste, and emits 0 paste-only sub-pads
        assert!(pcb.contains("    (attr smd dnp)\n"));
        assert!(!pcb.contains("\"F.Paste\" \"F.Mask\""));
        assert_eq!(pcb.matches("(pad \"\" smd rect ").count(), 0);

        // Negative via mask radius -> 0 gr_circle on F.Mask/B.Mask
        assert_eq!(pcb.matches("(gr_circle ").count(), 0);

        // Degenerate zero-area zone skipped; only 1 valid zone emitted
        assert_eq!(pcb.matches("  (zone (net ").count(), 1);
    }

    #[test]
    fn test_gltf_step_empty_guards_dnp_exclusion_and_exact_min_max() {
        // 1. Degenerate zero-area outline with no components -> glTF & STEP both return Err
        let mut empty = BoardState::new();
        let mut empty_ol = BoardOutline::rect(10 * NM_PER_MM, 10 * NM_PER_MM, 1_600_000, 1);
        empty_ol.outer = vec![Pt::new(0, 0), Pt::new(10 * NM_PER_MM, 0), Pt::new(5 * NM_PER_MM, 0)];
        empty.outline = Some(Arc::new(empty_ol));
        assert!(export_gltf(&empty).is_err(), "empty glTF mesh must return Err");
        assert!(export_step(&empty).is_err(), "empty STEP B-Rep must return Err");

        // 2. Valid board with non-roundable nm coordinate, degenerate cutout, and DNP component
        let mut st = BoardState::new();
        let mut outline = BoardOutline::rect(12_345_678, 9_876_543, 1_600_000, 1);
        // Zero-area collinear cutout (must be safely skipped in both glTF and STEP)
        outline.cutouts.push(vec![
            Pt::new(2 * NM_PER_MM, 2 * NM_PER_MM),
            Pt::new(4 * NM_PER_MM, 2 * NM_PER_MM),
            Pt::new(3 * NM_PER_MM, 2 * NM_PER_MM),
        ]);
        st.outline = Some(Arc::new(outline));

        let mut dnp_comp = make_comp(
            "R_DNP",
            "0603",
            MountType::Smd,
            Layer::Top,
            Pt::new(5 * NM_PER_MM, 5 * NM_PER_MM),
            0,
            vec![],
        );
        dnp_comp.dnp = true;
        let pop_comp = make_comp(
            "R_POP",
            "0603",
            MountType::Smd,
            Layer::Top,
            Pt::new(8 * NM_PER_MM, 5 * NM_PER_MM),
            0,
            vec![],
        );
        let mut comps = BTreeMap::new();
        comps.insert("R_DNP".into(), dnp_comp);
        comps.insert("R_POP".into(), pop_comp);
        st.components = Arc::new(comps);

        let gltf = export_gltf(&st).unwrap();
        // Exact shortest round-trip f32 max X must equal ((12_345_678e-9) as f32) bit-for-bit
        let expected_max_x = (12_345_678_f64 * 1e-9) as f32;
        assert!(
            gltf.contains(&format!("{}", expected_max_x)),
            "glTF POSITION max X must match exact f32 {}: \n{}",
            expected_max_x,
            &gltf[..gltf.len().min(2000)]
        );
        assert!(!gltf.contains("-0,") && !gltf.contains("-0]"), "glTF must never emit -0");

        let step = export_step(&st).unwrap();
        assert!(step.contains("R_POP_0603"), "populated component must appear in STEP");
        assert!(!step.contains("R_DNP"), "DNP component must NOT be extruded in STEP");
        assert!(!step.contains("NaN") && !step.contains("inf"));
    }

    #[test]
    fn test_assembly_natural_sort_panelized_and_rotation_360_wrap() {
        let mut st = base_board(40, 20);
        let mut comps = BTreeMap::new();
        for (rd, rot) in [
            ("P1x1_R10", 359_960),
            ("P1x1_R2", 359_999),
            ("P10x1_R1", 359_940),
            ("P2x1_R1", 45_500),
            ("R10", 0),
            ("R2", 90_000),
        ] {
            comps.insert(
                rd.into(),
                make_comp(
                    rd,
                    "0603",
                    MountType::Smd,
                    Layer::Top,
                    Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
                    rot,
                    vec![],
                ),
            );
        }
        st.components = Arc::new(comps);

        let bom = export_bom_csv(&st).unwrap();
        assert!(
            bom.contains("\"P1x1_R2,P1x1_R10,P2x1_R1,P10x1_R1,R2,R10\""),
            "BOM natural sort order mismatch:\n{}",
            bom
        );

        let cpl = export_cpl_csv(&st).unwrap();
        let lines: Vec<&str> = cpl.lines().skip(1).collect();
        let order: Vec<&str> = lines.iter().map(|l| l.split(',').next().unwrap()).collect();
        assert_eq!(order, vec!["P1x1_R2", "P1x1_R10", "P2x1_R1", "P10x1_R1", "R2", "R10"]);
        assert!(!cpl.contains(",360.0\n") && !cpl.contains(",360\n"), "CPL must never emit 360:\n{}", cpl);
        assert!(cpl.contains("P1x1_R2,10.000mm,10.000mm,Top,0\n"), "cpl:\n{}", cpl);
        assert!(cpl.contains("P1x1_R10,10.000mm,10.000mm,Top,0\n"), "cpl:\n{}", cpl);
        assert!(cpl.contains("P10x1_R1,10.000mm,10.000mm,Top,359.9\n"), "cpl:\n{}", cpl);
        assert!(cpl.contains("P2x1_R1,10.000mm,10.000mm,Top,45.5\n"), "cpl:\n{}", cpl);
    }

    #[test]
    fn test_kicad_sch_pcb_uuid_parity_and_phase1_cpl_guard() {
        // 1. Phase-1 circuit (outline: None): CPL returns Err; BOM, kicad_sch, SPICE all succeed!
        let mut st = BoardState::new();
        let mut comps = BTreeMap::new();
        comps.insert(
            "R1".into(),
            make_comp(
                "R1",
                "RES_0603",
                MountType::Smd,
                Layer::Top,
                Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
                0,
                vec![
                    make_pad("1", Pt::new(-750_000, 0), 800_000, 900_000, PadShape::Rect),
                    make_pad("2", Pt::new(750_000, 0), 800_000, 900_000, PadShape::Rect),
                ],
            ),
        );
        comps.insert(
            "J_USB".into(),
            make_comp(
                "J_USB",
                "USB_C_Receptacle_16P",
                MountType::Smd,
                Layer::Top,
                Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
                0,
                vec![
                    make_pad("A4", Pt::new(0, 500_000), 600_000, 900_000, PadShape::Rect),
                    make_pad("A1", Pt::new(0, -500_000), 600_000, 900_000, PadShape::Rect),
                ],
            ),
        );
        st.components = Arc::new(comps);

        let mut nets = BTreeMap::new();
        nets.insert(
            "VBUS".into(),
            Net {
                name: "VBUS".into(),
                pads: vec![PadRef::new("J_USB", "A4"), PadRef::new("R1", "1")],
                class: NetClass::default(),
                power_source: true,
            },
        );
        nets.insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![PadRef::new("J_USB", "A1"), PadRef::new("R1", "2")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        st.nets = Arc::new(nets);

        let cpl_err = export_cpl_csv(&st).expect_err("CPL must fail without board(...)");
        assert!(cpl_err.to_string().contains("board(...) required"));
        assert!(export_bom_csv(&st).is_ok());
        assert!(export_kicad_sch(&st).is_ok());
        assert!(export_spice(&st).is_ok());

        // 2. Phase-2 PCB: exact (path "/<sym_uuid>") <-> (uuid "<sym_uuid>") parity across .kicad_pcb and .kicad_sch!
        st.outline = Some(Arc::new(BoardOutline::rect(
            30 * NM_PER_MM,
            20 * NM_PER_MM,
            1_600_000,
            1,
        )));
        let pcb = export_kicad_pcb(&st).unwrap();
        let sch = export_kicad_sch(&st).unwrap();
        for refdes in ["R1", "J_USB"] {
            let sym_uuid = tracera_core::det_uuid(&format!("fp:{}", refdes));
            assert!(
                pcb.contains(&format!("    (path \"/{}\")\n", sym_uuid)),
                "missing (path \"/{}\") for {} in .kicad_pcb",
                sym_uuid,
                refdes
            );
            assert!(
                sch.contains(&format!("(uuid \"{}\")", sym_uuid)),
                "missing (uuid \"{}\") for {} in .kicad_sch",
                sym_uuid,
                refdes
            );
        }
        assert!(pcb.contains("(footprint \"tracera:USB_C_Receptacle_16P\""));
        assert!(sch.contains("(property \"Footprint\" \"tracera:USB_C_Receptacle_16P\""));
    }

    #[test]
    fn test_kicad8_schematic_parity_refmap_value_board_only_pegs_and_global_label() {
        let mut st = base_board(30, 20);
        let mut comps = BTreeMap::new();

        // Non-digit refdes + empty value + NPTH alignment peg on non-board_only connector
        let mut peg = make_pad("PEG1", Pt::new(-2 * NM_PER_MM, 0), 0, 0, PadShape::Circle);
        peg.hole_type = HoleType::Npth;
        peg.drill_nm = 650_000;
        peg.paste_apertures.clear();
        let mut j_usb = make_comp(
            "J_USB",
            "usb_c_16p_m12",
            MountType::Smd,
            Layer::Top,
            Pt::new(8 * NM_PER_MM, 10 * NM_PER_MM),
            0,
            vec![
                make_pad("A6", Pt::new(0, 0), 600_000, 900_000, PadShape::Rect),
                peg,
            ],
        );
        j_usb.value.clear(); // empty -> must fall back to footprint_name in BOTH .kicad_pcb and .kicad_sch!
        comps.insert("J_USB".into(), j_usb);

        // Second schematic part wired to SIG so global_label is emitted
        let r1 = make_comp(
            "R1",
            "RES_0603",
            MountType::Smd,
            Layer::Top,
            Pt::new(18 * NM_PER_MM, 10 * NM_PER_MM),
            0,
            vec![
                make_pad("1", Pt::new(-750_000, 0), 800_000, 900_000, PadShape::Rect),
                make_pad("2", Pt::new(750_000, 0), 800_000, 900_000, PadShape::Rect),
            ],
        );
        comps.insert("R1".into(), r1);

        // Pure-NPTH mounting hole -> board_only, keeps "H1" pad number
        let mut h1 = make_pad("H1", Pt::new(0, 0), 0, 0, PadShape::Circle);
        h1.hole_type = HoleType::Npth;
        h1.drill_nm = 3_200_000;
        h1.paste_apertures.clear();
        comps.insert(
            "MH".into(),
            make_comp(
                "MH",
                "MountingHole_M3",
                MountType::Mech,
                Layer::Top,
                Pt::new(3 * NM_PER_MM, 3 * NM_PER_MM),
                0,
                vec![h1],
            ),
        );

        // Unwired Mech fiducial with DNP -> (attr board_only dnp)
        let mut fid_pad = make_pad("1", Pt::new(0, 0), NM_PER_MM, NM_PER_MM, PadShape::Circle);
        fid_pad.paste_apertures.clear();
        let mut fid = make_comp(
            "FID1",
            "Fiducial_1mm",
            MountType::Mech,
            Layer::Top,
            Pt::new(26 * NM_PER_MM, 16 * NM_PER_MM),
            0,
            vec![fid_pad],
        );
        fid.dnp = true;
        comps.insert("FID1".into(), fid);
        st.components = Arc::new(comps);

        let mut nets = BTreeMap::new();
        nets.insert(
            "SIG".into(),
            Net {
                name: "SIG".into(),
                pads: vec![PadRef::new("J_USB", "A6"), PadRef::new("R1", "1")],
                class: NetClass::default(),
                power_source: false,
            },
        );
        st.nets = Arc::new(nets);
        tracera_core::refresh_auto_refdes(&mut st);

        let pcb = export_kicad_pcb(&st).unwrap();
        let sch = export_kicad_sch(&st).unwrap();

        // 1. kicad_ref_map parity (J_USB -> J_USB1 + hidden Tracera_Ref "J_USB")
        assert!(pcb.contains("(property \"Reference\" \"J_USB1\""));
        assert!(pcb.contains("(property \"Tracera_Ref\" \"J_USB\""));
        assert!(sch.contains("(property \"Reference\" \"J_USB1\""));
        assert!(sch.contains("(property \"Tracera_Ref\" \"J_USB\""));

        // 2. Empty comp.value falls back to footprint_name in BOTH .kicad_pcb and .kicad_sch
        assert!(pcb.contains("(property \"Value\" \"usb_c_16p_m12\""));
        assert!(sch.contains("(property \"Value\" \"usb_c_16p_m12\""));

        // 3. board_only attrs & NPTH peg pad number "" on non-board_only vs "H1" on board_only
        assert!(pcb.contains("    (attr smd)\n"));
        assert!(pcb.contains("    (attr board_only)\n"));
        assert!(pcb.contains("    (attr board_only dnp)\n"));
        assert!(pcb.contains("(pad \"\" np_thru_hole circle"), "non-board_only NPTH peg must use empty pad num:\n{}", pcb);
        assert!(!pcb.contains("(pad \"PEG1\""), "PEG1 must be emitted as \"\" to avoid extra_pad");
        assert!(pcb.contains("(pad \"H1\" np_thru_hole circle"), "board_only hole keeps H1");

        // 4. global_label in .kicad_sch for slash-free net names
        assert!(sch.contains("(global_label \"SIG\" (shape bidirectional)"));
        assert!(!sch.contains("  (label \""));
        assert!(!sch.contains("Intersheetrefs"));
    }

    #[test]
    fn test_6l_8l_blind_buried_microvia_gerber_excellon_zip_kicad_and_model3d() {
        use tracera_core::{StackupKind, ViaKind};

        // 6L board (non-1.6mm thickness = 1.2mm to test proportional core scaling)
        let mut ol6 = BoardOutline::rect(30 * NM_PER_MM, 20 * NM_PER_MM, 1_200_000, 1);
        ol6.layer_count = 6;
        ol6.stackup = StackupKind::Jlc06161h3313;
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(ol6));
        st.rules = Arc::new(tracera_core::DesignRules::jlcpcb_6l());

        // BGA circular pad with single square paste aperture (must flash Circle in .GTP!) + custom height_nm
        let mut bga_pad = make_pad("A1", Pt::new(0, 0), 300_000, 300_000, PadShape::Circle);
        bga_pad.paste_apertures = vec![RectNm::from_center_size(Pt::new(0, 0), 280_000, 280_000)];
        let mut u_bga = make_comp(
            "U1",
            "BGA-16",
            MountType::Smd,
            Layer::Top,
            Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            0,
            vec![bga_pad],
        );
        u_bga.height_nm = Some(5_500_000);
        let mut comps = BTreeMap::new();
        comps.insert("U1".into(), u_bga);
        st.components = Arc::new(comps);

        let v_thru = Via::through(
            Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
            200_000,
            450_000,
            "GND".into(),
            CopperOrigin::Auto,
        );
        let v_micro = Via {
            pos: Pt::new(10 * NM_PER_MM, 12 * NM_PER_MM),
            drill_nm: 100_000,
            outer_dia_nm: 250_000,
            net: "SIG".into(),
            origin: CopperOrigin::Auto,
            tented_top: false,
            tented_bottom: false,
            locked: false,
            start_layer: Layer::Top,
            end_layer: Layer::In1,
            kind: ViaKind::Micro,
            filled_capped: true,
        };
        let v_buried = Via {
            pos: Pt::new(15 * NM_PER_MM, 12 * NM_PER_MM),
            drill_nm: 150_000,
            outer_dia_nm: 350_000,
            net: "SIG".into(),
            origin: CopperOrigin::Auto,
            tented_top: false,
            tented_bottom: false,
            locked: false,
            start_layer: Layer::In4, // intentionally reversed to test phys_pos sorting!
            end_layer: Layer::In1,
            kind: ViaKind::Buried,
            filled_capped: false,
        };
        let v_blind_bot = Via {
            pos: Pt::new(20 * NM_PER_MM, 12 * NM_PER_MM),
            drill_nm: 150_000,
            outer_dia_nm: 350_000,
            net: "SIG".into(),
            origin: CopperOrigin::Auto,
            tented_top: false,
            tented_bottom: false,
            locked: false,
            start_layer: Layer::Bottom, // reversed: Bottom -> In4 must sort to In4.Cu -> B.Cu
            end_layer: Layer::In4,
            kind: ViaKind::Blind,
            filled_capped: false,
        };
        st.vias = Arc::new(vec![v_thru, v_micro.clone(), v_buried.clone(), v_blind_bot.clone()]);

        // 1. 6L Gerber set (13 files), span-gated copper & mask, circular BGA paste
        let files6: BTreeMap<String, String> =
            export_gerber_set(&st, "b6").unwrap().into_iter().collect();
        assert_eq!(files6.len(), 13);
        assert!(files6.contains_key("b6.G3L") && files6.contains_key("b6.G4L"));
        // Top copper has through (5mm) + micro (10mm), NOT buried (15mm) or bot-blind (20mm)
        assert!(files6["b6.GTL"].contains("X5000000Y10000000D03*"));
        assert!(files6["b6.GTL"].contains("X10000000Y12000000D03*"));
        assert!(!files6["b6.GTL"].contains("X15000000Y12000000D03*"));
        assert!(!files6["b6.GTL"].contains("X20000000Y12000000D03*"));
        // G1L (In1) has through + micro + buried, NOT bot-blind
        assert!(files6["b6.G1L"].contains("X10000000Y12000000D03*"));
        assert!(files6["b6.G1L"].contains("X15000000Y12000000D03*"));
        assert!(!files6["b6.G1L"].contains("X20000000Y12000000D03*"));
        // GBL (Bottom) has through + bot-blind, NOT micro or buried
        assert!(files6["b6.GBL"].contains("X20000000Y12000000D03*"));
        assert!(!files6["b6.GBL"].contains("X10000000Y12000000D03*"));
        assert!(!files6["b6.GBL"].contains("X15000000Y12000000D03*"));
        // Mask openings gated by span: buried via NEVER appears in GTS or GBS; micro only in GTS; bot-blind only in GBS
        assert!(files6["b6.GTS"].contains("X10000000Y12000000D03*"));
        assert!(!files6["b6.GTS"].contains("X15000000Y12000000D03*"));
        assert!(!files6["b6.GTS"].contains("X20000000Y12000000D03*"));
        assert!(files6["b6.GBS"].contains("X20000000Y12000000D03*"));
        assert!(!files6["b6.GBS"].contains("X10000000Y12000000D03*"));
        assert!(!files6["b6.GBS"].contains("X15000000Y12000000D03*"));
        // Circular BGA paste flashes Circle aperture, not Rect
        assert!(files6["b6.GTP"].contains("C,0.2800*%"), "gtp:\n{}", files6["b6.GTP"]);
        assert!(!files6["b6.GTP"].contains("R,0.2800X0.2800*%"));

        // 2. Excellon per-span drill files + ZIP bundling
        let drls: BTreeMap<String, String> =
            export_excellon_span_files(&st, "b6").unwrap().into_iter().collect();
        assert_eq!(drls.len(), 4);
        assert!(drls["b6-PTH.drl"].contains(";#@! TF.FileFunction,Plated,1,6,PTH\n"));
        assert!(drls["b6-L1_L2.drl"].contains(";#@! TF.FileFunction,Plated,1,2,Blind\n"));
        assert!(drls["b6-L2_L5.drl"].contains(";#@! TF.FileFunction,Plated,2,5,Buried\n"));
        assert!(drls["b6-L5_L6.drl"].contains(";#@! TF.FileFunction,Plated,5,6,Blind\n"));
        let zip_bytes = export_gerber_zip(&st, "b6").unwrap();
        let zip_txt = String::from_utf8_lossy(&zip_bytes);
        for name in ["b6-PTH.drl", "b6-L1_L2.drl", "b6-L2_L5.drl", "b6-L5_L6.drl"] {
            assert!(zip_txt.contains(name), "missing {} in ZIP", name);
        }
        // Omit empty -PTH.drl when ONLY blind/buried vias exist
        let mut st_no_thru = st.clone();
        st_no_thru.vias = Arc::new(vec![v_micro, v_buried]);
        let drls_no_thru: BTreeMap<String, String> =
            export_excellon_span_files(&st_no_thru, "b6").unwrap().into_iter().collect();
        assert!(!drls_no_thru.contains_key("b6-PTH.drl"));
        assert!(drls_no_thru.contains_key("b6-L1_L2.drl"));
        assert!(drls_no_thru.contains_key("b6-L2_L5.drl"));

        // 3. KiCad 8 6L layers, dynamic stackup, blind/micro vias (NEVER `buried`!), and .kicad_pro rules
        let pcb6 = export_kicad_pcb(&st).unwrap();
        assert!(pcb6.contains("    (3 \"In3.Cu\" signal)\n"));
        assert!(pcb6.contains("    (4 \"In4.Cu\" signal)\n"));
        assert!(pcb6.contains("(layer \"dielectric 5\" (type \"prepreg\")"));
        assert!(pcb6.contains("  (via micro (at 110.0000 108.0000) (size 0.2500) (drill 0.1000) (layers \"F.Cu\" \"In1.Cu\")"));
        assert!(pcb6.contains("  (via blind (at 115.0000 108.0000) (size 0.3500) (drill 0.1500) (layers \"In1.Cu\" \"In4.Cu\")"));
        assert!(pcb6.contains("  (via blind (at 120.0000 108.0000) (size 0.3500) (drill 0.1500) (layers \"In4.Cu\" \"B.Cu\")"));
        assert!(!pcb6.contains("(via buried"), "KiCad 8 uses (via blind ...) for buried vias, NEVER buried!");
        // Untented mask gr_circles: 1 F.Mask (micro) + 1 B.Mask (bot-blind); buried emits 0
        assert_eq!(pcb6.matches("(layer \"F.Mask\")").count(), 1);
        assert_eq!(pcb6.matches("(layer \"B.Mask\")").count(), 1);

        let pro6 = export_kicad_pro(&st);
        assert!(pro6.contains("\"allow_blind_buried_vias\": true"));
        assert!(pro6.contains("\"allow_microvias\": true"));
        assert!(pro6.contains("\"min_microvia_diameter\": 0.2000"));
        assert!(pro6.contains("\"min_microvia_drill\": 0.1000"));

        // 4. model3d honors comp.height_nm = 5.5mm (top z = half_t(0.6mm) + 5.5mm = 6.1mm in STEP)
        let step6 = export_step(&st).unwrap();
        assert!(step6.contains(",6.1)"), "STEP must honor comp.height_nm=5.5mm (z1=6.1mm)");
        let gltf6 = export_gltf(&st).unwrap();
        assert!(gltf6.contains("\"version\": \"2.0\""));

        // 5. 8L board -> 15 Gerber files + In5.Cu/In6.Cu in KiCad
        let mut ol8 = BoardOutline::rect(30 * NM_PER_MM, 20 * NM_PER_MM, 1_600_000, 1);
        ol8.layer_count = 8;
        ol8.stackup = StackupKind::Jlc08161h3313;
        let mut st8 = BoardState::new();
        st8.outline = Some(Arc::new(ol8));
        let files8: BTreeMap<String, String> =
            export_gerber_set(&st8, "b8").unwrap().into_iter().collect();
        assert_eq!(files8.len(), 15);
        assert!(files8.contains_key("b8.G5L") && files8.contains_key("b8.G6L"));
        let pcb8 = export_kicad_pcb(&st8).unwrap();
        assert!(pcb8.contains("    (5 \"In5.Cu\" signal)\n"));
        assert!(pcb8.contains("    (6 \"In6.Cu\" signal)\n"));
        let pro8 = export_kicad_pro(&st8);
        assert!(pro8.contains("\"allow_blind_buried_vias\": false"));
        assert!(pro8.contains("\"allow_microvias\": false"));
    }

    #[test]
    fn test_gerber_silkscreen_physical_clipping_preserves_0402_and_pin1() {
        let mut st = base_board(20, 20);
        // Add a central cutout [14..18] x [14..18]
        Arc::make_mut(st.outline.as_mut().unwrap()).cutouts.push(vec![
            Pt::new(14 * NM_PER_MM, 14 * NM_PER_MM),
            Pt::new(18 * NM_PER_MM, 14 * NM_PER_MM),
            Pt::new(18 * NM_PER_MM, 18 * NM_PER_MM),
            Pt::new(14 * NM_PER_MM, 18 * NM_PER_MM),
        ]);

        // 1. 0402-like component with silk tick 0.285mm above pad copper (0.160mm outside mask edge,
        //    closer than min_silk_to_mask_nm + half_w = 0.225mm if wrongly inflated, must be PRESERVED!)
        //    plus a clean Pin-1 dot (preserved) and a colliding Pin-1 dot on top of pad (dropped)
        //    and a line crossing directly across pad 1 (clipped cleanly into 2 sub-segments!).
        let p1 = make_pad("1", Pt::new(-500_000, 0), 550_000, 600_000, PadShape::Rect);
        let p2 = make_pad("2", Pt::new(500_000, 0), 550_000, 600_000, PadShape::Rect);
        let mut r1 = make_comp(
            "R1",
            "RES_0402",
            MountType::Smd,
            Layer::Top,
            Pt::new(6 * NM_PER_MM, 10 * NM_PER_MM),
            0,
            vec![p1, p2],
        );
        // 0402 top tick: y = 300k + 285k = 585k, x in [-150k, 150k] (len 300k, mask top is 350k, half_w=75k -> 350+75=425k < 585k!)
        r1.silk.push(SilkPrimitive::Line {
            a: Pt::new(-150_000, 585_000),
            b: Pt::new(150_000, 585_000),
            width_nm: 150_000,
        });
        // Line crossing straight through both pads horizontally (x in [-2mm, +2mm], y = 0)
        r1.silk.push(SilkPrimitive::Line {
            a: Pt::new(-2 * NM_PER_MM, 0),
            b: Pt::new(2 * NM_PER_MM, 0),
            width_nm: 150_000,
        });
        // Clean Pin-1 filled circle at (-1.5mm, 1.0mm) -> preserved as D03*
        r1.silk.push(SilkPrimitive::Circle {
            center: Pt::new(-1_500_000, 1_000_000),
            radius_nm: 200_000,
            width_nm: 150_000,
            filled: true,
        });
        // Colliding Pin-1 filled circle right on pad 1 (-500k, 0) -> dropped!
        r1.silk.push(SilkPrimitive::Circle {
            center: Pt::new(-500_000, 0),
            radius_nm: 200_000,
            width_nm: 150_000,
            filled: true,
        });

        // 2. 45-degree rotated long pad (2.0 x 0.4 mm) at (12mm, 6mm):
        //    AABB is ~1.7x1.7mm, so point (+0.7mm, -0.7mm) is INSIDE AABB but cleanly OUTSIDE the exact
        //    rotated rounded-rect! A silk segment there MUST be preserved (proving exact oriented math, not AABB!).
        let mut p_rot = make_pad("1", Pt::new(0, 0), 2_000_000, 400_000, PadShape::Rect);
        p_rot.rot_mdeg = 45_000;
        let mut u_rot = make_comp(
            "U2",
            "ROT_TEST",
            MountType::Smd,
            Layer::Top,
            Pt::new(12 * NM_PER_MM, 6 * NM_PER_MM),
            0,
            vec![p_rot],
        );
        u_rot.silk.push(SilkPrimitive::Line {
            a: Pt::new(500_000, -900_000),
            b: Pt::new(900_000, -500_000),
            width_nm: 150_000,
        });
        // Line extending outside board edge and through cutout
        u_rot.silk.push(SilkPrimitive::Line {
            a: Pt::new(4 * NM_PER_MM, 10 * NM_PER_MM), // world (16, 16) inside cutout!
            b: Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM), // world (22, 16) outside board!
            width_nm: 150_000,
        });

        let mut comps = BTreeMap::new();
        comps.insert("R1".into(), r1);
        comps.insert("U2".into(), u_rot);
        st.components = Arc::new(comps);

        let files: BTreeMap<String, String> =
            export_gerber_set(&st, "clip").unwrap().into_iter().collect();
        let gto = &files["clip.GTO"];

        // 0402 top tick preserved verbatim: world (5.85mm, 10.585mm) -> (6.15mm, 10.585mm)
        assert!(
            gto.contains("X5850000Y10585000D02*\nX6150000Y10585000D01*"),
            "0402 tick must be preserved verbatim:\n{}",
            gto
        );
        // Clean Pin-1 dot preserved at world (4.5mm, 11.0mm); colliding dot at (5.5mm, 10.0mm) dropped!
        assert!(gto.contains("X4500000Y11000000D03*"), "clean Pin-1 dot must be preserved:\n{}", gto);
        assert!(!gto.contains("X5500000Y10000000D03*"), "colliding Pin-1 dot must be dropped:\n{}", gto);
        // Crossing line clipped: left stub ends at 5.100mm (5.5mm - 0.275 - 0.050 - 0.075 = 5.100mm),
        // right stub starts at 6.900mm (6.5mm + 0.400 = 6.900mm)!
        assert!(
            gto.contains("X4000000Y10000000D02*\nX5100000Y10000000D01*"),
            "crossing silk must be clipped cleanly to left mask+half_w boundary:\n{}",
            gto
        );
        assert!(
            gto.contains("X6900000Y10000000D02*\nX8000000Y10000000D01*"),
            "crossing silk must be clipped cleanly to right mask+half_w boundary:\n{}",
            gto
        );
        // Rotated pad AABB-corner segment preserved verbatim: world (12.5, 5.1) -> (12.9, 5.5)
        assert!(
            gto.contains("X12500000Y5100000D02*\nX12900000Y5500000D01*"),
            "exact oriented roundrect must not AABB-overclip rotated pad corner:\n{}",
            gto
        );
        // Line from cutout (16,16) to outside board (22,16) clipped to [18.075, 19.925]
        assert!(
            gto.contains("X18075000Y16000000D02*\nX19925000Y16000000D01*"),
            "cutout + board outline inset clipping failed:\n{}",
            gto
        );
        // Zero degenerate a == b D01* strokes anywhere in GTO
        let lines: Vec<&str> = gto.lines().collect();
        for w in lines.windows(2) {
            if w[0].ends_with("D02*") && w[1].ends_with("D01*") {
                assert_ne!(
                    &w[0][..w[0].len() - 4],
                    &w[1][..w[1].len() - 4],
                    "zero-length D01* emitted: {} -> {}",
                    w[0],
                    w[1]
                );
            }
        }
    }

    #[test]
    fn test_hardening_r1_a6_zone_poly_and_a7_excellon_pro_cpl() {
        // 1. Non-rectangular PlaneIntent.polygon exported verbatim in KiCad .kicad_pcb
        let mut st = base_board(20, 20);
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: vec![],
                class: NetClass::default(),
                power_source: false,
            },
        );
        Arc::make_mut(&mut st.plane_intents).push(PlaneIntent {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 250_000,
            thermal: true,
            spoke_width_nm: 300_000,
            bounds: Some(RectNm::new(NM_PER_MM, NM_PER_MM, 19 * NM_PER_MM, 19 * NM_PER_MM)),
            polygon: vec![
                Pt::new(NM_PER_MM, NM_PER_MM),
                Pt::new(10 * NM_PER_MM, NM_PER_MM),
                Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
                Pt::new(19 * NM_PER_MM, 10 * NM_PER_MM),
                Pt::new(19 * NM_PER_MM, 19 * NM_PER_MM),
                Pt::new(NM_PER_MM, 19 * NM_PER_MM),
            ],
        });
        let pcb = export_kicad_pcb(&st).unwrap();
        let zline = pcb.lines().find(|l| l.contains("(polygon (pts")).unwrap();
        assert_eq!(zline.matches("(xy ").count(), 6, "L-shaped zone polygon must preserve 6 vertices: {zline}");

        // 2. .kicad_pro emits min_drill_to_drill_same_nm for min_hole_to_hole
        //    (KiCad 8 applies min_hole_to_hole to same-net parallel via clusters too!)
        let mut r = (*st.rules).clone();
        r.min_drill_to_drill_same_nm = 250_000;
        r.min_drill_to_drill_diff_nm = 500_000;
        st.rules = Arc::new(r);
        let pro = export_kicad_pro(&st);
        assert!(
            pro.contains("\"min_hole_to_hole\": 0.2500"),
            "min_hole_to_hole must use same-net drill clearance for KiCad 8:\n{pro}"
        );

        // 3. Excellon propagates expand_panel errors instead of swallowing .ok()
        let mut st_bad_panel = BoardState::new(); // missing outline + panel set -> expand_panel returns Err
        st_bad_panel.panel = Some(tracera_core::PanelConfig {
            cols: 2,
            rows: 2,
            rail_nm: 5 * NM_PER_MM,
            gap_nm: 0,
            style: tracera_core::PanelStyle::VScore,
        });
        assert!(export_excellon_pth(&st_bad_panel).is_err());
        assert!(export_excellon_npth(&st_bad_panel).is_err());
        assert!(export_excellon_span_files(&st_bad_panel, "b").is_err());
        assert!(has_npth_drills(&st_bad_panel).is_err());
    }

    #[test]
    fn test_r2_b3_slotted_npth_shape_and_panel_vscore_gvs_layer() {
        // 1. Slotted NPTH pads with PadShape::Rect / RoundedRect must emit oval (or circle if w == l)
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(30 * NM_PER_MM, 20 * NM_PER_MM, 1_600_000, 1)));
        let mut rect_slot = make_pad("S1", Pt::new(0, 0), 2_400_000, 1_000_000, PadShape::Rect);
        rect_slot.hole_type = HoleType::Npth;
        rect_slot.drill_nm = 1_000_000;
        rect_slot.slot_nm = Some((2_400_000, 1_000_000));
        rect_slot.paste_apertures.clear();

        let mut eq_slot = make_pad(
            "S2",
            Pt::new(5 * NM_PER_MM, 0),
            1_200_000,
            1_200_000,
            PadShape::RoundedRect { radius_nm: 200_000 },
        );
        eq_slot.hole_type = HoleType::Npth;
        eq_slot.drill_nm = 1_200_000;
        eq_slot.slot_nm = Some((1_200_000, 1_200_000));
        eq_slot.paste_apertures.clear();

        Arc::make_mut(&mut st.components).insert(
            "H_SLOT".into(),
            make_comp(
                "H_SLOT",
                "Slot_NPTH",
                MountType::Mech,
                Layer::Top,
                Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
                0,
                vec![rect_slot, eq_slot],
            ),
        );

        let pcb = export_kicad_pcb(&st).unwrap();
        assert!(
            pcb.contains("(pad \"S1\" np_thru_hole oval (at 0.0000 0.0000 0) (size 2.4000 1.0000) (drill oval 2.4000 1.0000)"),
            "Rect slotted NPTH must emit oval:\n{pcb}"
        );
        assert!(
            pcb.contains("(pad \"S2\" np_thru_hole circle (at 5.0000 0.0000 0) (size 1.2000 1.2000) (drill oval 1.2000 1.2000)"),
            "Equal-dim slotted NPTH must emit circle without roundrect_rratio:\n{pcb}"
        );
        assert!(
            !pcb.contains("roundrect_rratio"),
            "Slotted NPTH overridden to circle/oval must not emit roundrect_rratio:\n{pcb}"
        );

        // 2. Non-panel board emits NO .GVS file
        let plain_files: BTreeMap<String, String> =
            export_gerber_set(&st, "board").unwrap().into_iter().collect();
        assert!(!plain_files.contains_key("board.GVS"));

        // 3. V-score panel keeps .GKO strictly for profile/cutouts and emits V-score lines in .GVS
        st.panel = Some(tracera_core::PanelConfig {
            cols: 2,
            rows: 2,
            rail_nm: 5 * NM_PER_MM,
            gap_nm: 0,
            style: tracera_core::PanelStyle::VScore,
        });
        let panel_files: BTreeMap<String, String> =
            export_gerber_set(&st, "panel").unwrap().into_iter().collect();
        let gko = panel_files.get("panel.GKO").expect("panel.GKO missing");
        let gvs = panel_files.get("panel.GVS").expect("panel.GVS missing for V-score panel");
        assert!(gko.contains("%TF.FileFunction,Profile,NP*%"));
        assert!(
            !gko.contains("V-Score"),
            ".GKO must not mix V-score strokes into Profile,NP:\n{gko}"
        );
        assert!(
            gvs.contains("%TF.FileFunction,Other,V-Score*%"),
            ".GVS missing Other,V-Score FileFunction:\n{gvs}"
        );
        assert!(gvs.contains("D02*") && gvs.contains("D01*"), ".GVS missing V-score strokes:\n{gvs}");
        // Verify export_gerber_zip includes panel.GVS
        let zip_bytes = export_gerber_zip(&st, "panel").unwrap();
        assert!(
            zip_bytes.windows(b"panel.GVS".len()).any(|w| w == b"panel.GVS"),
            "export_gerber_zip must include panel.GVS"
        );
    }

    #[test]
    fn test_r3_b3_kicad_teardrops_clamping_and_accepted_only() {
        let mut st = base_board(30, 20);
        // Two vias on GND: only via 0 has an accepted teardrop in state.teardrops
        st.vias = Arc::new(vec![
            Via::through(Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM), 300_000, 600_000, "GND".into(), CopperOrigin::Auto),
            Via::through(Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM), 300_000, 600_000, "GND".into(), CopperOrigin::Auto),
        ]);
        Arc::make_mut(&mut st.nets).insert(
            "GND".into(),
            Net {
                name: "GND".into(),
                pads: Vec::new(),
                class: NetClass::default(),
                power_source: false,
            },
        );
        // Out-of-range ratios: width=150 (>100 -> 100 -> 1), length=10 (<20 -> 20 -> 0.2)
        st.teardrops_cfg = Some(TeardropConfig {
            length_ratio_pct: 10,
            width_ratio_pct: 150,
            max_len_nm: NM_PER_MM,
        });
        st.teardrops = Arc::new(vec![Teardrop {
            layer: Layer::Top,
            net: "GND".into(),
            poly: [
                Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
                Pt::new(10 * NM_PER_MM, 9_750_000),
                Pt::new(10_600_000, 9_900_000),
                Pt::new(10_600_000, 10_100_000),
                Pt::new(10 * NM_PER_MM, 10_250_000),
            ],
        }]);
        let pcb = export_kicad_pcb(&st).unwrap();
        assert_eq!(
            pcb.matches("(teardrops ").count(),
            1,
            "only via 0 (with accepted teardrop in state.teardrops) may emit (teardrops ...):\n{pcb}"
        );
        assert!(
            pcb.contains("(best_length_ratio 0.2)") && pcb.contains("(best_width_ratio 1)"),
            "ratios must be clamped to length 20..=200 (0.2) and width 55..=100 (1):\n{pcb}"
        );
        // Also test upper length clamp (500 -> 200 -> 2) and lower width clamp (10 -> 55 -> 0.55)
        st.teardrops_cfg = Some(TeardropConfig {
            length_ratio_pct: 500,
            width_ratio_pct: 10,
            max_len_nm: NM_PER_MM,
        });
        let pcb2 = export_kicad_pcb(&st).unwrap();
        assert!(
            pcb2.contains("(best_length_ratio 2)") && pcb2.contains("(best_width_ratio 0.55)"),
            "ratios must clamp to length 2 and width 0.55:\n{pcb2}"
        );
    }
}
