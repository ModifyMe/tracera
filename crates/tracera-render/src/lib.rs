pub mod font;
pub mod png;
pub mod svg;

pub use png::{render_png, RenderView};
pub use svg::render_svg;

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{BTreeMap, BTreeSet};
    use std::sync::Arc;
    use tracera_core::{
        Airwire, BoardOutline, BoardState, Component, CopperOrigin, CopperPour, DrcViolation,
        HoleType, Keepout, KeepoutLayers, KeepoutShape, Layer, MountType, Pad, PadShape, PinType,
        PourShape, Pt, RectNm, Severity, SilkLabel, SilkPrimitive, Teardrop, ThermalSpoke,
        TrackSegment, VerifyReport, Via, ViolationKind, NM_PER_MM,
    };

    const PNG_MAGIC: &[u8; 8] = b"\x89PNG\r\n\x1a\n";

    fn png_dims(bytes: &[u8]) -> (u32, u32) {
        assert!(bytes.len() > 24);
        assert_eq!(&bytes[..8], PNG_MAGIC, "invalid PNG magic header");
        assert_eq!(&bytes[12..16], b"IHDR");
        let w = u32::from_be_bytes([bytes[16], bytes[17], bytes[18], bytes[19]]);
        let h = u32::from_be_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]);
        (w, h)
    }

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
        mount_type: MountType,
        side: Layer,
        pos: Pt,
        pads: Vec<Pad>,
    ) -> Component {
        Component {
            refdes: refdes.to_string(),
            footprint_name: "0402".to_string(),
            value: "10k".to_string(),
            lcsc: Some("C11702".to_string()),
            mpn: None,
            mount_type,
            dnp: false,
            side,
            pos,
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            courtyard: RectNm::from_center_size(Pt::new(0, 0), 2 * NM_PER_MM, NM_PER_MM),
            body: RectNm::from_center_size(Pt::new(0, 0), 1_200_000, 600_000),
            pads,
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            silk: vec![],
            thermal_vias: vec![],
        }
    }

    #[test]
    fn test_png_narrow_2mm_board_no_panic() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            2 * NM_PER_MM,
            2 * NM_PER_MM,
            1_600_000,
            1,
        )));
        let mut comps = BTreeMap::new();
        comps.insert(
            "R1".into(),
            make_comp(
                "R1",
                MountType::Smd,
                Layer::Top,
                Pt::new(NM_PER_MM, NM_PER_MM),
                vec![make_pad("1", Pt::new(0, 0), 400_000, 400_000, PadShape::Rect)],
            ),
        );
        st.components = Arc::new(comps);

        for view in [
            RenderView::Top,
            RenderView::Bottom,
            RenderView::Both,
            RenderView::Layers,
        ] {
            let png = render_png(&st, None, view).unwrap();
            let (w, h) = png_dims(&png);
            assert!(w >= 64 && h >= 64, "tiny PNG dims {:?} for {:?}", (w, h), view);
        }
    }

    #[test]
    fn test_png_both_and_layers_full_features() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            30 * NM_PER_MM,
            20 * NM_PER_MM,
            1_600_000,
            1,
        )));

        let mut slot_pad = make_pad("SH1", Pt::new(0, 0), 2_200_000, 1_200_000, PadShape::Obround);
        slot_pad.hole_type = HoleType::Pth;
        slot_pad.drill_nm = 600_000;
        slot_pad.slot_nm = Some((1_600_000, 600_000));
        slot_pad.rot_mdeg = 45_000;
        slot_pad.paste_apertures.clear();

        let mut comps = BTreeMap::new();
        comps.insert(
            "J1".into(),
            make_comp(
                "J1",
                MountType::Tht,
                Layer::Top,
                Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
                vec![slot_pad],
            ),
        );
        st.components = Arc::new(comps);

        st.tracks = Arc::new(vec![TrackSegment {
            layer: Layer::Top,
            a: Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            width_nm: 250_000,
            net: "GND".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        }]);
        st.vias = Arc::new(vec![Via {
            pos: Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            drill_nm: 300_000,
            outer_dia_nm: 600_000,
            net: "GND".into(),
            origin: CopperOrigin::Auto,
            tented_top: false,
            tented_bottom: true,
            locked: false,
        }]);
        st.teardrops = Arc::new(vec![Teardrop {
            layer: Layer::Top,
            net: "GND".into(),
            poly: [
                Pt::new(20_000_000, 10_300_000),
                Pt::new(20_000_000, 9_700_000),
                Pt::new(19_400_000, 9_875_000),
                Pt::new(19_400_000, 10_125_000),
                Pt::new(20_000_000, 10_300_000),
            ],
        }]);
        st.keepouts = Arc::new(vec![Keepout {
            label: "KO1".into(),
            shape: KeepoutShape::Rect(RectNm::new(
                22 * NM_PER_MM,
                2 * NM_PER_MM,
                28 * NM_PER_MM,
                8 * NM_PER_MM,
            )),
            layers: KeepoutLayers::Both,
            block_copper: true,
            block_vias: true,
            block_components: false,
        }]);

        let rep = VerifyReport {
            drc_errors: vec![DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::DrcClearance,
                layer: Some(Layer::Top),
                pos: Some(Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM)),
                message: "test clearance".into(),
                hint: None,
            }],
            erc_errors: vec![],
            lint_warnings: vec![],
            airwires: vec![Airwire {
                net: "SIG".into(),
                a: Pt::new(5 * NM_PER_MM, 5 * NM_PER_MM),
                b: Pt::new(25 * NM_PER_MM, 15 * NM_PER_MM),
            }],
        };

        let top_png = render_png(&st, Some(&rep), RenderView::Top).unwrap();
        let both_png = render_png(&st, Some(&rep), RenderView::Both).unwrap();
        let layers_png = render_png(&st, Some(&rep), RenderView::Layers).unwrap();

        let (tw, th) = png_dims(&top_png);
        let (bw, bh) = png_dims(&both_png);
        let (lw, lh) = png_dims(&layers_png);

        assert_eq!(bw, tw * 2 + 12, "Both view width must be 2*panel + 12px gap");
        assert!(bh > th, "Both view height must include TOP / BOTTOM (MIRRORED) header bar");
        assert_eq!((lw, lh), (tw, th));
    }

    #[test]
    fn test_svg_pours_vias_teardrops_pin1_slots_labels_and_drill_table() {
        let mut st = BoardState::new();
        st.outline = Some(Arc::new(BoardOutline::rect(
            40 * NM_PER_MM,
            30 * NM_PER_MM,
            1_600_000,
            1,
        )));

        let mut comps = BTreeMap::new();
        let mut slot_pad = make_pad("SH1", Pt::new(0, 0), 2_200_000, 1_200_000, PadShape::Obround);
        slot_pad.hole_type = HoleType::Pth;
        slot_pad.drill_nm = 600_000;
        slot_pad.slot_nm = Some((1_600_000, 600_000));
        slot_pad.paste_apertures.clear();
        let mut u1 = make_comp(
            "U1",
            MountType::Smd,
            Layer::Top,
            Pt::new(15 * NM_PER_MM, 15 * NM_PER_MM),
            vec![slot_pad],
        );
        u1.silk.push(SilkPrimitive::Circle {
            center: Pt::new(-1_000_000, 1_000_000),
            radius_nm: 250_000,
            width_nm: 150_000,
            filled: true,
        });
        u1.silk.push(SilkPrimitive::Circle {
            center: Pt::new(1_000_000, 1_000_000),
            radius_nm: 300_000,
            width_nm: 150_000,
            filled: false,
        });
        comps.insert("U1".into(), u1);

        // NPTH mounting hole
        let mut npth = make_pad("H1", Pt::new(0, 0), 0, 0, PadShape::Circle);
        npth.hole_type = HoleType::Npth;
        npth.drill_nm = 3_200_000;
        npth.paste_apertures.clear();
        comps.insert(
            "H_M3".into(),
            make_comp(
                "H_M3",
                MountType::Mech,
                Layer::Top,
                Pt::new(3 * NM_PER_MM, 3 * NM_PER_MM),
                vec![npth],
            ),
        );

        // Add 24 resistors so total non-mech parts = 25 (> 20!)
        for i in 1..=24 {
            let rd = format!("R{:02}", i);
            comps.insert(
                rd.clone(),
                make_comp(
                    &rd,
                    MountType::Smd,
                    Layer::Top,
                    Pt::new(((i % 6) as i64 * 4 + 8) * NM_PER_MM, ((i / 6) as i64 * 4 + 6) * NM_PER_MM),
                    vec![make_pad("1", Pt::new(0, 0), 500_000, 500_000, PadShape::Rect)],
                ),
            );
        }
        st.components = Arc::new(comps);

        st.pours = Arc::new(vec![CopperPour {
            net: "GND".into(),
            layer: Layer::Bottom,
            clearance_nm: 250_000,
            shapes: vec![PourShape {
                outer: vec![
                    Pt::new(NM_PER_MM, NM_PER_MM),
                    Pt::new(39 * NM_PER_MM, NM_PER_MM),
                    Pt::new(39 * NM_PER_MM, 29 * NM_PER_MM),
                    Pt::new(NM_PER_MM, 29 * NM_PER_MM),
                ],
                holes: vec![vec![
                    Pt::new(10 * NM_PER_MM, 10 * NM_PER_MM),
                    Pt::new(12 * NM_PER_MM, 10 * NM_PER_MM),
                    Pt::new(12 * NM_PER_MM, 12 * NM_PER_MM),
                    Pt::new(10 * NM_PER_MM, 12 * NM_PER_MM),
                ]],
            }],
            spokes: vec![ThermalSpoke {
                layer: Layer::Bottom,
                a: Pt::new(11 * NM_PER_MM, 11 * NM_PER_MM),
                b: Pt::new(12 * NM_PER_MM, 11 * NM_PER_MM),
                width_nm: 300_000,
                net: "GND".into(),
            }],
        }]);
        st.vias = Arc::new(vec![Via {
            pos: Pt::new(25 * NM_PER_MM, 15 * NM_PER_MM),
            drill_nm: 300_000,
            outer_dia_nm: 600_000,
            net: "GND".into(),
            origin: CopperOrigin::Auto,
            tented_top: false,
            tented_bottom: false,
            locked: false,
        }]);
        st.teardrops = Arc::new(vec![Teardrop {
            layer: Layer::Top,
            net: "GND".into(),
            poly: [
                Pt::new(25_000_000, 15_300_000),
                Pt::new(25_000_000, 14_700_000),
                Pt::new(25_600_000, 14_875_000),
                Pt::new(25_600_000, 15_125_000),
                Pt::new(25_000_000, 15_300_000),
            ],
        }]);
        st.labels = Arc::new(vec![SilkLabel {
            text: "BOARD_REV".into(),
            pos: Pt::new(20 * NM_PER_MM, 27 * NM_PER_MM),
            layer: Layer::Top,
            size_nm: 1_000_000,
            stroke_nm: 150_000,
            rot_mdeg: 0,
            auto_refdes: None,
        }]);

        let svg = render_svg(&st, None).unwrap();
        assert!(svg.starts_with("<svg "));
        assert!(svg.contains("fill-rule=\"evenodd\""), "SVG must render pours with evenodd");
        assert!(svg.contains("fill=\"#34d399\""), "SVG must render vias");
        assert!(svg.contains("fill=\"#e44c48\" opacity=\"0.85\""), "SVG must render teardrops");
        assert!(svg.contains("fill=\"#f8fafc\""), "SVG must render filled Pin-1 circle");
        assert!(svg.contains("fill=\"none\" stroke=\"#f8fafc\""), "SVG must render unfilled silk circle");
        assert!(svg.contains("BOARD_REV"), "SVG must render user silkscreen labels");
        assert!(svg.contains("DRILLS"), "SVG must contain drill summary table");
        assert!(svg.contains("0.30mm PTH"), "drill table must include via PTH drill");
        assert!(svg.contains("0.60mm PTH SLOT"), "drill table must include plated slot");
        assert!(svg.contains("3.20mm NPTH"), "drill table must include NPTH hole");
        assert!(svg.contains("R24"), "SVG must lift old 20-part truncation (25 parts should all show)");
    }

    #[test]
    fn test_png_negative_mask_expansion_4l_vscore_and_legend_and_svg_4l() {
        let mut outline = BoardOutline::rect(40 * NM_PER_MM, 30 * NM_PER_MM, 1_600_000, 1);
        outline.layer_count = 4;
        outline.stackup = tracera_core::StackupKind::Jlc04161h7628;
        let mut st_no_vs = BoardState::new();
        st_no_vs.outline = Some(Arc::new(outline.clone()));
        Arc::make_mut(&mut st_no_vs.rules).mask_expansion_nm = -350_000;

        let mut p_neg = make_pad(
            "1",
            Pt::new(0, 0),
            400_000,
            400_000,
            PadShape::RoundedRect { radius_nm: 100_000 },
        );
        p_neg.mask_expansion_nm = Some(-250_000);
        let mut comps = BTreeMap::new();
        comps.insert(
            "R1".into(),
            make_comp(
                "R1",
                MountType::Smd,
                Layer::Top,
                Pt::new(10 * NM_PER_MM, 15 * NM_PER_MM),
                vec![p_neg],
            ),
        );
        st_no_vs.components = Arc::new(comps);
        st_no_vs.vias = Arc::new(vec![Via {
            pos: Pt::new(20 * NM_PER_MM, 15 * NM_PER_MM),
            drill_nm: 300_000,
            outer_dia_nm: 600_000,
            net: "GND".into(),
            origin: CopperOrigin::Auto,
            tented_top: false,
            tented_bottom: false,
            locked: false,
        }]);

        // Negative mask expansion must NOT panic on Top/Bottom/Both
        for view in [RenderView::Top, RenderView::Bottom, RenderView::Both] {
            let png = render_png(&st_no_vs, None, view).unwrap();
            let (w, h) = png_dims(&png);
            assert!(w >= 64 && h >= 64);
        }

        // V-score lines must render on In1 and In2 inner layers
        let in1_plain = render_png(&st_no_vs, None, RenderView::In1).unwrap();
        let in2_plain = render_png(&st_no_vs, None, RenderView::In2).unwrap();

        outline
            .vscore_lines
            .push((Pt::new(20 * NM_PER_MM, 0), Pt::new(20 * NM_PER_MM, 30 * NM_PER_MM)));
        let mut st_vs = st_no_vs.clone();
        st_vs.outline = Some(Arc::new(outline));
        let in1_vs = render_png(&st_vs, None, RenderView::In1).unwrap();
        let in2_vs = render_png(&st_vs, None, RenderView::In2).unwrap();
        assert_ne!(in1_plain, in1_vs, "V-score line must be rendered on In1");
        assert_ne!(in2_plain, in2_vs, "V-score line must be rendered on In2");

        // 4L Layers view must render IN1/IN2 swatches in legend (distinct from 2L legend)
        let layers_4l = render_png(&st_no_vs, None, RenderView::Layers).unwrap();
        let mut st_2l = st_no_vs.clone();
        st_2l.outline = Some(Arc::new(BoardOutline::rect(
            40 * NM_PER_MM,
            30 * NM_PER_MM,
            1_600_000,
            1,
        )));
        let layers_2l = render_png(&st_2l, None, RenderView::Layers).unwrap();
        assert_ne!(layers_4l, layers_2l, "4L Layers legend must include IN1 & IN2 entries");

        // SVG on 4L board must label 4L in title and stack summary (never hardcoded 2L)
        let svg_4l = render_svg(&st_vs, None).unwrap();
        assert!(svg_4l.contains("(4L "), "SVG title must show 4L:\n{}", &svg_4l[..400]);
        assert!(svg_4l.contains("Stack: 4L "), "SVG summary must show Stack: 4L");
        assert!(!svg_4l.contains("(2L ") && !svg_4l.contains("Stack: 2L "));
    }
}
