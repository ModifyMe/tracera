pub mod font;
pub mod png;
pub mod schematic_png;
pub mod schematic_svg;
pub mod svg;

pub use png::{render_png, RenderView};
pub use schematic_png::render_schematic_png;
pub use schematic_svg::render_schematic_svg;
pub use svg::{render_svg, render_svg_view};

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
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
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
            height_nm: None,
            model3d: None,
            courtyard: RectNm::from_center_size(Pt::new(0, 0), 2 * NM_PER_MM, NM_PER_MM),
            body: RectNm::from_center_size(Pt::new(0, 0), 1_200_000, 600_000),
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
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: tracera_core::ViaKind::Through,
            filled_capped: false,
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
            block_pour: true,
            owner_ref: None,
        }]);

        let rep = VerifyReport {
            drc_errors: vec![DrcViolation {
                severity: Severity::Error,
                kind: ViolationKind::DrcClearance,
                layer: Some(Layer::Top),
                pos: Some(Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM)),
                message: "test clearance".into(),
                hint: None,
                refdes: None,
                pad_id: None,
                net: None,
                plugin_code: None,
            }],
            airwires: vec![Airwire {
                net: "SIG".into(),
                a: Pt::new(5 * NM_PER_MM, 5 * NM_PER_MM),
                b: Pt::new(25 * NM_PER_MM, 15 * NM_PER_MM),
            }],
            ..Default::default()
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
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: tracera_core::ViaKind::Through,
            filled_capped: false,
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
            start_layer: Layer::Top,
            end_layer: Layer::Bottom,
            kind: tracera_core::ViaKind::Through,
            filled_capped: false,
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

    #[test]
    fn test_6l_8l_render_views_in3_to_in6_layers_overlay_and_svg_via_spans() {
        use tracera_core::{StackupKind, ViaKind};

        // RenderView::parse accepts in3..in6 and In3.Cu..In6.Cu
        assert_eq!(RenderView::parse("in3").unwrap(), RenderView::In3);
        assert_eq!(RenderView::parse("In3.Cu").unwrap(), RenderView::In3);
        assert_eq!(RenderView::parse("in4").unwrap(), RenderView::In4);
        assert_eq!(RenderView::parse("in5").unwrap(), RenderView::In5);
        assert_eq!(RenderView::parse("in6").unwrap(), RenderView::In6);
        assert_eq!(RenderView::parse("In6.Cu").unwrap(), RenderView::In6);

        let mut ol8 = BoardOutline::rect(30 * NM_PER_MM, 20 * NM_PER_MM, 1_600_000, 1);
        ol8.layer_count = 8;
        ol8.stackup = StackupKind::Jlc08161h3313;
        let mut st8 = BoardState::new();
        st8.outline = Some(Arc::new(ol8));

        // Tracks on every inner layer In1..In6
        st8.tracks = Arc::new(vec![
            TrackSegment {
                layer: Layer::In1,
                a: Pt::new(4 * NM_PER_MM, 4 * NM_PER_MM),
                b: Pt::new(26 * NM_PER_MM, 4 * NM_PER_MM),
                width_nm: 250_000,
                net: "N1".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::In3,
                a: Pt::new(4 * NM_PER_MM, 8 * NM_PER_MM),
                b: Pt::new(26 * NM_PER_MM, 8 * NM_PER_MM),
                width_nm: 250_000,
                net: "N3".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::In4,
                a: Pt::new(4 * NM_PER_MM, 10 * NM_PER_MM),
                b: Pt::new(26 * NM_PER_MM, 10 * NM_PER_MM),
                width_nm: 250_000,
                net: "N4".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::In5,
                a: Pt::new(4 * NM_PER_MM, 12 * NM_PER_MM),
                b: Pt::new(26 * NM_PER_MM, 12 * NM_PER_MM),
                width_nm: 250_000,
                net: "N5".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
            TrackSegment {
                layer: Layer::In6,
                a: Pt::new(4 * NM_PER_MM, 14 * NM_PER_MM),
                b: Pt::new(26 * NM_PER_MM, 14 * NM_PER_MM),
                width_nm: 250_000,
                net: "N6".into(),
                origin: CopperOrigin::Auto,
                locked: false,
            },
        ]);

        // Realistic Top view before vs after adding a buried In3..In4 via MUST be identical (span-gated!)
        let top_before = render_png(&st8, None, RenderView::Top).unwrap();
        let in3_before = render_png(&st8, None, RenderView::In3).unwrap();
        let buried = Via {
            pos: Pt::new(15 * NM_PER_MM, 10 * NM_PER_MM),
            drill_nm: 200_000,
            outer_dia_nm: 500_000,
            net: "N3".into(),
            origin: CopperOrigin::Auto,
            tented_top: false,
            tented_bottom: false,
            locked: false,
            start_layer: Layer::In3,
            end_layer: Layer::In4,
            kind: ViaKind::Buried,
            filled_capped: false,
        };
        st8.vias = Arc::new(vec![buried]);
        let top_after_buried = render_png(&st8, None, RenderView::Top).unwrap();
        let in3_after_buried = render_png(&st8, None, RenderView::In3).unwrap();
        assert_eq!(top_before, top_after_buried, "buried In3..In4 via must not draw on Top view");
        assert_ne!(in3_before, in3_after_buried, "buried In3..In4 via must draw on In3 view");

        // All In3..In6 views & Layers overlay render cleanly with distinct output
        let in4_png = render_png(&st8, None, RenderView::In4).unwrap();
        let in5_png = render_png(&st8, None, RenderView::In5).unwrap();
        let in6_png = render_png(&st8, None, RenderView::In6).unwrap();
        let layers_8l = render_png(&st8, None, RenderView::Layers).unwrap();
        for p in [&in3_after_buried, &in4_png, &in5_png, &in6_png, &layers_8l] {
            let (w, h) = png_dims(p);
            assert!(w >= 64 && h >= 64);
        }
        assert_ne!(in3_after_buried, in5_png);
        assert_ne!(in4_png, in6_png);

        // SVG renders 8L title + all distinct inner layer colors
        let svg8 = render_svg(&st8, None).unwrap();
        assert!(svg8.contains("(8L "));
        assert!(svg8.contains("Stack: 8L "));
        assert!(svg8.contains("#c084fc"), "missing In3 violet track color");
        assert!(svg8.contains("#f472b6"), "missing In4 rose track color");
        assert!(svg8.contains("#a3e635"), "missing In5 lime track color");
        assert!(svg8.contains("#7dd3fc"), "missing In6 sky track color");
    }

    fn make_sch_comp(
        refdes: &str,
        fp: &str,
        val: &str,
        lcsc: Option<&str>,
        pads: Vec<(&str, PinType)>,
        aliases: &[(&str, &str)],
    ) -> Component {
        let mut pad_vec = Vec::new();
        for (i, (pid, pt)) in pads.into_iter().enumerate() {
            let mut p = make_pad(pid, Pt::new((i as i64) * NM_PER_MM, 0), 500_000, 500_000, PadShape::Rect);
            p.pin_type = pt;
            pad_vec.push(p);
        }
        let mut comp = make_comp(refdes, MountType::Smd, Layer::Top, Pt::new(0, 0), pad_vec);
        comp.footprint_name = fp.to_string();
        comp.value = val.to_string();
        comp.lcsc = lcsc.map(|s| s.to_string());
        for &(alias, pid) in aliases {
            comp.pin_aliases.insert(alias.to_string(), vec![pid.to_string()]);
        }
        comp
    }

    fn add_test_net(
        st: &mut BoardState,
        name: &str,
        pads: &[(&str, &str)],
        pwr: bool,
        v_mv: Option<i64>,
        i_ma: Option<i64>,
    ) {
        let nets = Arc::make_mut(&mut st.nets);
        let entry = nets.entry(name.to_string()).or_insert_with(|| tracera_core::Net {
            name: name.to_string(),
            pads: vec![],
            class: tracera_core::NetClass::default(),
            power_source: pwr,
        });
        entry.power_source |= pwr;
        if v_mv.is_some() {
            entry.class.voltage_mv = v_mv;
        }
        if i_ma.is_some() {
            entry.class.current_ma = i_ma;
        }
        for &(r, p) in pads {
            entry.pads.push(tracera_core::PadRef {
                refdes: r.to_string(),
                pad_id: p.to_string(),
            });
        }
    }

    fn build_rich_phase1_circuit() -> BoardState {
        let mut st = BoardState::new();
        // Phase-1 circuit-only: outline is intentionally None!
        assert!(st.outline.is_none());

        let mut comps = BTreeMap::new();
        // Regulator U_REG (AMS1117-3.3)
        comps.insert(
            "U_REG".into(),
            make_sch_comp(
                "U_REG",
                "SOT-223_AMS1117",
                "AMS1117-3.3",
                Some("C6186"),
                vec![
                    ("1", PinType::PwrIn),
                    ("2", PinType::PwrOut),
                    ("3", PinType::PwrIn),
                    ("4", PinType::PwrOut),
                ],
                &[("GND", "1"), ("VOUT", "2"), ("VIN", "3"), ("TAB", "4")],
            ),
        );
        // MCU with differential pair, I2C, crystal, LED, switch, NC pin
        let mut u1 = make_sch_comp(
            "U1",
            "QFN-32",
            "STM32G0B1",
            Some("C529332"),
            vec![
                ("1", PinType::PwrIn),
                ("2", PinType::PwrIn),
                ("3", PinType::Bidir),
                ("4", PinType::Bidir),
                ("5", PinType::In),
                ("6", PinType::Out),
                ("7", PinType::Out),
                ("8", PinType::In),
                ("9", PinType::Nc),
            ],
            &[
                ("VDD", "1"),
                ("GND", "2"),
                ("USB_DP", "3"),
                ("USB_DN", "4"),
                ("OSC_IN", "5"),
                ("OSC_OUT", "6"),
                ("LED_DRV", "7"),
                ("NRST", "8"),
                ("NC_PIN", "9"),
            ],
        );
        u1.nc_pads.insert("9".into());
        comps.insert("U1".into(), u1);

        // Input connector J_PWR (24V + GND)
        comps.insert(
            "J_PWR".into(),
            make_sch_comp(
                "J_PWR",
                "HEADER_2P",
                "PWR_IN <24V&3A>",
                None,
                vec![("1", PinType::PwrOut), ("2", PinType::Passive)],
                &[("VIN", "1"), ("GND", "2")],
            ),
        );
        // Series protection diode D1
        comps.insert(
            "D1".into(),
            make_sch_comp(
                "D1",
                "DIODE_SOD123",
                "SS34",
                Some("C8678"),
                vec![("1", PinType::Passive), ("2", PinType::Passive)],
                &[("A", "1"), ("K", "2")],
            ),
        );
        // Output filter inductor L1
        comps.insert(
            "L1".into(),
            make_sch_comp(
                "L1",
                "IND_0805",
                "10uH",
                Some("C1046"),
                vec![("1", PinType::Passive), ("2", PinType::Passive)],
                &[],
            ),
        );
        // Decoupling cap C1 (with voltage rating)
        let mut c1 = make_sch_comp(
            "C1",
            "CAP_0603",
            "10uF",
            Some("C15850"),
            vec![("1", PinType::Passive), ("2", PinType::Passive)],
            &[],
        );
        c1.voltage_rating_mv = Some(50_000);
        comps.insert("C1".into(), c1);
        // DNP resistor R_DNP
        let mut r_dnp = make_sch_comp(
            "R_DNP",
            "RES_0402",
            "0R",
            None,
            vec![("1", PinType::Passive), ("2", PinType::Passive)],
            &[],
        );
        r_dnp.dnp = true;
        comps.insert("R_DNP".into(), r_dnp);
        // LED + current-limit resistor
        comps.insert(
            "R_LED".into(),
            make_sch_comp(
                "R_LED",
                "RES_0402",
                "1k",
                Some("C11702"),
                vec![("1", PinType::Passive), ("2", PinType::Passive)],
                &[],
            ),
        );
        comps.insert(
            "D_LED".into(),
            make_sch_comp(
                "D_LED",
                "LED_0603",
                "GREEN",
                Some("C72043"),
                vec![("1", PinType::Passive), ("2", PinType::Passive)],
                &[("A", "1"), ("K", "2")],
            ),
        );
        // Crystal Y1 + load caps
        comps.insert(
            "Y1".into(),
            make_sch_comp(
                "Y1",
                "Crystal_SMD_3225",
                "16MHz",
                Some("C13738"),
                vec![
                    ("1", PinType::Passive),
                    ("2", PinType::Passive),
                    ("3", PinType::Passive),
                    ("4", PinType::Passive),
                ],
                &[("X1", "1"), ("GND1", "2"), ("X2", "3"), ("GND2", "4")],
            ),
        );
        comps.insert(
            "C_X1".into(),
            make_sch_comp(
                "C_X1",
                "CAP_0402",
                "18pF",
                None,
                vec![("1", PinType::Passive), ("2", PinType::Passive)],
                &[],
            ),
        );
        comps.insert(
            "C_X2".into(),
            make_sch_comp(
                "C_X2",
                "CAP_0402",
                "18pF",
                None,
                vec![("1", PinType::Passive), ("2", PinType::Passive)],
                &[],
            ),
        );
        // Tact switch + pull-up
        comps.insert(
            "SW_RST".into(),
            make_sch_comp(
                "SW_RST",
                "SW_TACT_4P",
                "RESET",
                None,
                vec![("1", PinType::Passive), ("2", PinType::Passive)],
                &[],
            ),
        );
        comps.insert(
            "R_RST".into(),
            make_sch_comp(
                "R_RST",
                "RES_0402",
                "10k",
                Some("C25744"),
                vec![("1", PinType::Passive), ("2", PinType::Passive)],
                &[],
            ),
        );
        // TestPoint
        comps.insert(
            "TP1".into(),
            make_sch_comp(
                "TP1",
                "TESTPOINT_1MM",
                "TP_3V3",
                None,
                vec![("1", PinType::Passive)],
                &[],
            ),
        );
        // USB connector with diff pair pins
        comps.insert(
            "J_DATA".into(),
            make_sch_comp(
                "J_DATA",
                "HEADER_3P",
                "USB_HDR",
                None,
                vec![
                    ("1", PinType::Bidir),
                    ("2", PinType::Bidir),
                    ("3", PinType::Passive),
                ],
                &[("DP", "1"), ("DN", "2"), ("GND", "3")],
            ),
        );
        st.components = Arc::new(comps);

        add_test_net(&mut st, "VMOT_24V", &[("J_PWR", "1"), ("D1", "1")], true, Some(24_000), Some(3_000));
        add_test_net(&mut st, "5V", &[("D1", "2"), ("U_REG", "3")], true, Some(5_000), None);
        add_test_net(
            &mut st,
            "3V3",
            &[
                ("U_REG", "2"),
                ("U_REG", "4"),
                ("U1", "1"),
                ("C1", "1"),
                ("R_RST", "1"),
                ("L1", "1"),
                ("TP1", "1"),
            ],
            true,
            Some(3_300),
            None,
        );
        add_test_net(&mut st, "3V3_FILT", &[("L1", "2"), ("R_DNP", "1")], false, None, None);
        add_test_net(&mut st, "LED_MID", &[("R_LED", "2"), ("D_LED", "1")], false, None, None);
        add_test_net(&mut st, "LED_DRV", &[("U1", "7"), ("R_LED", "1")], false, None, None);
        add_test_net(&mut st, "NRST", &[("U1", "8"), ("R_RST", "2"), ("SW_RST", "1")], false, None, None);
        add_test_net(&mut st, "OSC_IN", &[("U1", "5"), ("Y1", "1"), ("C_X1", "1")], false, None, None);
        add_test_net(&mut st, "OSC_OUT", &[("U1", "6"), ("Y1", "3"), ("C_X2", "1")], false, None, None);
        add_test_net(&mut st, "USB_DP", &[("U1", "3"), ("J_DATA", "1")], false, None, None);
        add_test_net(&mut st, "USB_DN", &[("U1", "4"), ("J_DATA", "2")], false, None, None);
        add_test_net(
            &mut st,
            "GND",
            &[
                ("J_PWR", "2"),
                ("U_REG", "1"),
                ("U1", "2"),
                ("C1", "2"),
                ("R_DNP", "2"),
                ("D_LED", "2"),
                ("Y1", "2"),
                ("Y1", "4"),
                ("C_X1", "2"),
                ("C_X2", "2"),
                ("SW_RST", "2"),
                ("J_DATA", "3"),
            ],
            false,
            None,
            None,
        );
        Arc::make_mut(&mut st.diff_pairs).push(tracera_core::DiffPair {
            net_p: "USB_DP".into(),
            net_n: "USB_DN".into(),
            max_skew_nm: 500_000,
            gap_nm: None,
            impedance_ohm: None,
        });
        Arc::make_mut(&mut st.labels).push(SilkLabel {
            text: "TEST <BOARD> & \"REV\"".into(),
            pos: Pt::new(0, 0),
            layer: Layer::Top,
            size_nm: NM_PER_MM,
            stroke_nm: 150_000,
            rot_mdeg: 0,
            auto_refdes: None,
        });
        st
    }

    #[test]
    fn test_schematic_phase1_shortcircuit_svg_png_and_xml_escape() {
        assert_eq!(RenderView::parse("schematic").unwrap(), RenderView::Schematic);
        assert_eq!(RenderView::parse("sch").unwrap(), RenderView::Schematic);

        let st = build_rich_phase1_circuit();
        // Board views still require outline
        assert!(render_png(&st, None, RenderView::Top).is_err());
        assert!(render_svg(&st, None).is_err());

        // Schematic views short-circuit BEFORE outline check!
        let svg = render_svg_view(&st, None, RenderView::Schematic).unwrap();
        let svg_direct = render_schematic_svg(&st, None).unwrap();
        assert_eq!(svg, svg_direct, "render_svg_view(Schematic) must match render_schematic_svg");
        assert!(svg.starts_with("<svg "));
        assert!(svg.contains("#FDFDFB"), "must use engineering drafting paper background");
        assert!(svg.contains("#0F766E"), "must render emerald green wires");
        assert!(svg.contains("#2563EB"), "must render blue NC marker");
        assert!(svg.contains("PHASE 1 · CIRCUIT"), "Phase-1 badge must appear");
        assert!(svg.contains("ERC=0 LINT=0"), "clean circuit must show green ERC=0 LINT=0 stamp");
        assert!(svg.contains("[DNP]"), "DNP part must show [DNP] tag");
        assert!(svg.contains("90Ω DIFF"), "diff pair micro-badge must appear");
        assert!(svg.contains("C15850"), "LCSC code must appear");
        assert!(svg.contains("10uF 50V"), "voltage rating must appear with value");
        // Verify XML escaping (no raw injection in title or value)
        assert!(!svg.contains("<BOARD>"), "raw <BOARD> must be XML-escaped");
        assert!(svg.contains("&lt;BOARD&gt;"), "XML-escaped title must appear");
        assert!(svg.contains("&lt;24V&amp;3A&gt;"), "XML-escaped value must appear");
        // Verify inductor arc path & zone border ticks
        assert!(svg.contains("<path d=\"M"), "inductor semicircular arcs must render");
        assert!(svg.contains(">A</text>") && svg.contains(">H</text>"), "A..H zone ticks must render");
        assert!(svg.contains(">1</text>") && svg.contains(">6</text>"), "1..6 zone ticks must render");

        // Schematic PNG at 8.0 px/mm (capped <= MAX_PNG_SCHEMATIC_DIM)
        let png = render_png(&st, None, RenderView::Schematic).unwrap();
        let png2 = render_schematic_png(&st, None).unwrap();
        assert_eq!(png, png2, "schematic PNG must be deterministic and identical via render_png");
        let (pw, ph) = png_dims(&png);
        assert!(
            (2000..=tracera_core::MAX_PNG_SCHEMATIC_DIM).contains(&pw),
            "unexpected PNG width {}",
            pw
        );
        assert!(
            (1400..=tracera_core::MAX_PNG_SCHEMATIC_DIM).contains(&ph),
            "unexpected PNG height {}",
            ph
        );
    }

    #[test]
    fn test_schematic_erc_lint_callout_rings_and_phase2_4l_badge() {
        let mut st = build_rich_phase1_circuit();
        let mut outline = BoardOutline::rect(50 * NM_PER_MM, 40 * NM_PER_MM, 1_600_000, 1);
        outline.layer_count = 4;
        st.outline = Some(Arc::new(outline));

        let rep = VerifyReport {
            erc_errors: vec![DrcViolation::erc(
                ViolationKind::CircuitPowerDomainShort,
                "Short on 3V3 pin",
                None,
            )
            .with_target(Some("U1".into()), Some("1".into()), Some("3V3".into()))],
            lint_warnings: vec![DrcViolation::lint(
                ViolationKind::CircuitLedCurrentLimit,
                "Check LED resistor on D_LED",
                None,
                None,
            )
            .with_target(Some("D_LED".into()), Some("1".into()), Some("LED_MID".into()))],
            ..Default::default()
        };

        let svg_pass = render_schematic_svg(&st, None).unwrap();
        let svg_fail = render_schematic_svg(&st, Some(&rep)).unwrap();
        assert!(svg_pass.contains("PHASE 2 · 4L PCB"), "Phase-2 4L badge must appear");
        assert!(svg_fail.contains("FAIL ERC=1"), "FAIL stamp must appear when ERC > 0");
        assert!(svg_fail.contains(">ERC</text>"), "red ERC callout badge must render");
        assert!(svg_fail.contains(">LINT</text>"), "amber LINT callout badge must render");
        assert!(svg_fail.contains("[ERR] Short on 3V3 pin"), "top diagnostics must render");

        let png_pass = render_schematic_png(&st, None).unwrap();
        let png_fail = render_schematic_png(&st, Some(&rep)).unwrap();
        assert_ne!(png_pass, png_fail, "ERC/Lint callout rings & FAIL stamp must visibly change PNG");
    }

    #[test]
    fn test_schematic_png_a2_dimension_cap() {
        let st = BoardState::new();
        let mut sheet = tracera_core::build_schematic(&st, None);
        sheet.paper = tracera_core::SheetPaper::A2;
        let (w_steps, h_steps) = tracera_core::SheetPaper::A2.dims_steps();
        sheet.width_steps = w_steps;
        sheet.height_steps = h_steps;
        let png = crate::schematic_png::render_sheet_png(&sheet, "PHASE 1 · CIRCUIT");
        let (w, h) = png_dims(&png);
        assert_eq!(w, tracera_core::MAX_PNG_SCHEMATIC_DIM, "A2 schematic PNG must cap at 3360 px");
        assert!(
            (2300..=2400).contains(&h),
            "A2 aspect ratio height expected ~2369 px, got {}",
            h
        );
    }

    #[test]
    fn test_r3_b2_schematic_svg_sanitizes_xml_control_bytes_and_r3_b3_svg_views() {
        // 1. XML 1.0 illegal control bytes sanitized in schematic SVG
        let mut st_sch = build_rich_phase1_circuit();
        Arc::make_mut(&mut st_sch.components)
            .values_mut()
            .next()
            .unwrap()
            .value = "10k\x00\x01\x0B\x1F".into();
        let sch_svg = render_schematic_svg(&st_sch, None).unwrap();
        assert!(
            !sch_svg
                .chars()
                .any(|c| c < '\x20' && !matches!(c, '\t' | '\n' | '\r')),
            "schematic SVG must contain zero XML 1.0 illegal control bytes"
        );

        // 2. render_svg_view honors Top, Bottom (mirrored X), Both, Layers, and In1..In2
        let mut st = BoardState::new();
        let mut ol = BoardOutline::rect(40 * NM_PER_MM, 25 * NM_PER_MM, 1_600_000, 1);
        ol.layer_count = 4;
        ol.stackup = tracera_core::StackupKind::Jlc04161h7628;
        st.outline = Some(Arc::new(ol));
        let mk_r = |refdes: &str, side: Layer, pos: Pt| Component {
            refdes: refdes.into(),
            footprint_name: "0603".into(),
            value: "10k".into(),
            lcsc: None,
            mpn: None,
            voltage_rating_mv: None,
            power_rating_mw: None,
            sch_group: None,
            mount_type: MountType::Smd,
            dnp: false,
            side,
            pos,
            rot_mdeg: 0,
            locked: false,
            allow_edge_overhang: false,
            edge_datum_local: Pt::new(0, 0),
            cpl_rot_offset_mdeg: 0,
            cpl_xy_offset_nm: Pt::new(0, 0),
            height_nm: None,
            model3d: None,
            courtyard: RectNm::from_center_size(Pt::new(0, 0), 2 * NM_PER_MM, NM_PER_MM),
            body: RectNm::from_center_size(Pt::new(0, 0), 1_600_000, 800_000),
            pads: vec![Pad {
                id: "1".into(),
                pos: Pt::new(0, 0),
                size: (800_000, 900_000),
                rot_mdeg: 0,
                shape: PadShape::Rect,
                hole_type: HoleType::None,
                drill_nm: 0,
                slot_nm: None,
                mask_expansion_nm: None,
                paste_apertures: Vec::new(),
                pin_type: PinType::Passive,
                thermal_relief: true,
                fine_pitch: false,
            }],
            pin_aliases: BTreeMap::new(),
            nc_pads: BTreeSet::new(),
            internal_groups: Vec::new(),
            waived_checks: std::collections::BTreeSet::new(),
            silk: vec![SilkPrimitive::Line {
                a: Pt::new(-500_000, 500_000),
                b: Pt::new(500_000, 500_000),
                width_nm: 150_000,
            }],
            courtyard_extra: Vec::new(),
            thermal_vias: Vec::new(),
        };
        Arc::make_mut(&mut st.components).insert("R_TOP".into(), mk_r("R_TOP", Layer::Top, Pt::new(8 * NM_PER_MM, 12 * NM_PER_MM)));
        Arc::make_mut(&mut st.components).insert("R_BOT".into(), mk_r("R_BOT", Layer::Bottom, Pt::new(8 * NM_PER_MM, 12 * NM_PER_MM)));
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Top,
            a: Pt::new(5 * NM_PER_MM, 5 * NM_PER_MM),
            b: Pt::new(15 * NM_PER_MM, 5 * NM_PER_MM),
            width_nm: 250_000,
            net: "N1".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::In1,
            a: Pt::new(5 * NM_PER_MM, 10 * NM_PER_MM),
            b: Pt::new(20 * NM_PER_MM, 10 * NM_PER_MM),
            width_nm: 250_000,
            net: "N2".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });
        Arc::make_mut(&mut st.tracks).push(TrackSegment {
            layer: Layer::Bottom,
            a: Pt::new(5 * NM_PER_MM, 15 * NM_PER_MM),
            b: Pt::new(20 * NM_PER_MM, 15 * NM_PER_MM),
            width_nm: 250_000,
            net: "N3".into(),
            origin: CopperOrigin::Auto,
            locked: false,
        });

        let svg_top = render_svg_view(&st, None, RenderView::Top).unwrap();
        let svg_bot = render_svg_view(&st, None, RenderView::Bottom).unwrap();
        let svg_both = render_svg_view(&st, None, RenderView::Both).unwrap();
        let svg_layers = render_svg_view(&st, None, RenderView::Layers).unwrap();
        let svg_in1 = render_svg_view(&st, None, RenderView::In1).unwrap();

        // Views must be genuinely distinct!
        assert_ne!(svg_top, svg_bot);
        assert_ne!(svg_top, svg_layers);
        assert_ne!(svg_both, svg_layers);
        assert_ne!(svg_in1, svg_top);

        // Top shows top track (#e44c48) and omits bottom track (#3b82f6) & In1 (#2dd4bf)
        assert!(svg_top.contains("stroke=\"#e44c48\""));
        assert!(!svg_top.contains("stroke=\"#3b82f6\""));
        assert!(!svg_top.contains("stroke=\"#2dd4bf\""));
        // Bottom shows bottom track (#3b82f6) & BOTTOM (MIRRORED), omits top track (#e44c48)
        assert!(svg_bot.contains("BOTTOM (MIRRORED)"));
        assert!(svg_bot.contains("stroke=\"#3b82f6\""));
        assert!(!svg_bot.contains("stroke=\"#e44c48\""));
        // Both renders side-by-side TOP and BOTTOM (MIRRORED) panels
        assert!(svg_both.contains(">TOP</text>") && svg_both.contains(">BOTTOM (MIRRORED)</text>"));
        // In1 renders In1.Cu track (#2dd4bf) and omits top/bottom tracks
        assert!(svg_in1.contains("In1.Cu") && svg_in1.contains("stroke=\"#2dd4bf\""));
        assert!(!svg_in1.contains("stroke=\"#e44c48\"") && !svg_in1.contains("stroke=\"#3b82f6\""));
        // Combined Layers view distinguishes bottom pads (#60a5fa) & bottom silk (#93c5fd) from top pads (#e2c066) & top silk (#f8fafc)
        assert!(svg_layers.contains("fill=\"#e2c066\"") && svg_layers.contains("fill=\"#60a5fa\""));
        assert!(svg_layers.contains("stroke=\"#f8fafc\"") && svg_layers.contains("stroke=\"#93c5fd\""));
    }
}
