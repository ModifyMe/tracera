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
pub use excellon::{export_excellon_npth, export_excellon_pth, has_npth_drills};
pub use gerber::export_gerber_set;
pub use kicad::{export_kicad_pcb, export_kicad_pro};
pub use kicad_sch::export_kicad_sch;
pub use model3d::{export_gltf, export_step};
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
            courtyard: RectNm::from_center_size(Pt::new(0, 0), 3 * NM_PER_MM, 2 * NM_PER_MM),
            body: RectNm::from_center_size(Pt::new(0, 0), 2 * NM_PER_MM, NM_PER_MM),
            pads,
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            silk: vec![],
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

        let pth = export_excellon_pth(&st);
        // Tool dia = 0.600 mm, endpoints (10.000, 9.500) -> (10.000, 10.500)
        assert!(pth.contains("T01C0.600"), "pth:\n{}", pth);
        assert!(
            pth.contains("X10.000Y9.500G85X10.000Y10.500\nG05\n"),
            "missing exact G85 + G05:\n{}",
            pth
        );
        assert!(!has_npth_drills(&st));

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
        assert!(has_npth_drills(&st));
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
            },
        ]);

        st.teardrops_cfg = Some(TeardropConfig::default());

        // Zones: one thermal, one solid
        st.plane_intents = Arc::new(vec![
            PlaneIntent {
                net: "GND".into(),
                layer: Layer::Bottom,
                clearance_nm: 250_000,
                thermal: true,
                spoke_width_nm: 300_000,
                bounds: None,
            },
            PlaneIntent {
                net: "GND".into(),
                layer: Layer::Top,
                clearance_nm: 300_000,
                thermal: false,
                spoke_width_nm: 300_000,
                bounds: None,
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
        let pth2 = export_excellon_pth(&st2);
        let npth2 = export_excellon_npth(&st2);
        assert!(pth2.contains(";#@! TF.FileFunction,Plated,1,2,PTH\n"), "pth2:\n{}", pth2);
        assert!(npth2.contains(";#@! TF.FileFunction,NonPlated,1,2,NPTH\n"), "npth2:\n{}", npth2);

        let mut ol4 = BoardOutline::rect(20 * NM_PER_MM, 20 * NM_PER_MM, 1_600_000, 1);
        ol4.layer_count = 4;
        ol4.stackup = tracera_core::StackupKind::Jlc04161h7628;
        st2.outline = Some(Arc::new(ol4));
        let pth4 = export_excellon_pth(&st2);
        let npth4 = export_excellon_npth(&st2);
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
            },
            PlaneIntent {
                net: "GND".into(),
                layer: Layer::In1,
                clearance_nm: 250_000,
                thermal: true,
                spoke_width_nm: 300_000,
                bounds: Some(RectNm::new(0, 0, 15 * NM_PER_MM, 20 * NM_PER_MM)),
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
}
