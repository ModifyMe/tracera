//! 4 Datasheet-Verified Part Presets for v1.0 (§5.1):
//! 1. usb_c("16p_m12") — Hroparts TYPE-C-31-M-12 (LCSC C165948)
//! 2. jst_sh(4)        — Qwiic / STEMMA QT 1.0 mm 4-pin
//! 3. ch340c()         — WCH CH340C SOIC-16 (LCSC C84681)
//! 4. ams1117()        — AMS1117-3.3 SOT-223 (LCSC C6186)

use std::collections::{BTreeMap, BTreeSet};

use tracera_core::{
    Component, CoreError, DesignRules, HoleType, Layer, MountType, Pad, PadShape, PinType, Pt,
    RectNm, SilkPrimitive, NM_PER_UM,
};

use crate::parametric::{
    apply_adaptive_mask_clamping, base_component, gullwing_ic, rect_outline_silk, silk_bbox,
    smd_pad, sot223, sot23, tht_pad,
};

const SILK_W: i64 = 150 * NM_PER_UM;

/// Hroparts TYPE-C-31-M-12 (LCSC C165948) 16-pin USB-C receptacle.
/// Local orientation: mouth points SOUTH (-Y), PCB-edge datum at y = 0.
/// No copper keepout under plastic body so F.Cu can bridge DN/VBUS cleanly.
pub fn usb_c(variant: &str, rules: &DesignRules) -> Result<Component, CoreError> {
    if variant != "16p_m12" {
        return Err(CoreError::fmt(format_args!(
            "unknown usb_c variant '{}' (supported in v1.0: \"16p_m12\")",
            variant
        )));
    }
    let mut pads = Vec::new();
    // KiCad USB_C_Receptacle_HRO_TYPE-C-31-M-12 geometry (mouth pointing -Y, PCB-edge datum at y = 0):
    // Signal pad row at y = 6.30 mm keeps front shield slot bottom copper at y = 0.405 mm (>= 0.35 mm edge margin).
    let pad_y = 6_300_000;
    let pad_h = 1_150_000;

    let mut add_smd = |id: &str, x: i64, w: i64, fine: bool, pt: PinType| {
        pads.push(Pad {
            id: id.into(),
            pos: Pt::new(x, pad_y),
            size: (w, pad_h),
            rot_mdeg: 0,
            shape: PadShape::RoundedRect { radius_nm: 60_000 },
            hole_type: HoleType::None,
            drill_nm: 0,
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures: vec![RectNm::from_center_size(Pt::new(0, 0), w, pad_h)],
            pin_type: pt,
            // Power/GND pads (A1B12/B1A12/A4B9/B4A9) sit tightly between SH3/SH4 and fine-pitch signal pads,
            // so solid zone connect avoids starved_thermal (<2 spokes) on top-layer GND pours in KiCad 8.
            thermal_relief: pt != PinType::PwrOut,
            fine_pitch: fine,
        });
    };

    // Exact HRO TYPE-C-31-M-12 pad layout (mouth pointing south, left-to-right):
    add_smd("A1B12", -3_200_000, 600_000, false, PinType::PwrOut);
    add_smd("A4B9", -2_400_000, 550_000, false, PinType::PwrOut);
    add_smd("B8", -1_750_000, 280_000, true, PinType::Bidir);
    add_smd("A5", -1_250_000, 280_000, true, PinType::Bidir);
    add_smd("B7", -750_000, 280_000, true, PinType::Bidir);
    add_smd("A6", -250_000, 280_000, true, PinType::Bidir);
    add_smd("A7", 250_000, 280_000, true, PinType::Bidir);
    add_smd("B6", 750_000, 280_000, true, PinType::Bidir);
    add_smd("A8", 1_250_000, 280_000, true, PinType::Bidir);
    add_smd("B5", 1_750_000, 280_000, true, PinType::Bidir);
    add_smd("B4A9", 2_400_000, 550_000, false, PinType::PwrOut);
    add_smd("B1A12", 3_200_000, 600_000, false, PinType::PwrOut);

    // 4x plated shield slots matching KiCad USB_C_Receptacle_HRO_TYPE-C-31-M-12:
    // - Front slots (SH1/SH2): 5.095 mm toward mouth from signal pads (y = 1.205 mm), 0.60 x 1.20 mm slot,
    //   1.00 x 1.60 mm copper pad (0.20 mm annular ring/side; bottom copper at y = 0.405 mm >= 0.35 mm edge margin)
    // - Rear slots  (SH3/SH4): 0.915 mm toward mouth from signal pads (y = 5.385 mm), 0.60 x 1.70 mm slot,
    //   1.00 x 2.10 mm copper pad (0.20 mm annular ring/side; 0.32 mm gap to A1B12/B1A12)
    let add_slot = |pads: &mut Vec<Pad>, id: &str, x: i64, y: i64, sl_w: i64, sl_l: i64| {
        pads.push(Pad {
            id: id.into(),
            pos: Pt::new(x, y),
            size: (sl_w + 400_000, sl_l + 400_000),
            rot_mdeg: 0,
            shape: PadShape::Obround,
            hole_type: HoleType::Pth,
            drill_nm: sl_w,
            slot_nm: Some((sl_w, sl_l)),
            mask_expansion_nm: None,
            paste_apertures: Vec::new(),
            pin_type: PinType::Passive,
            thermal_relief: false,
            fine_pitch: false,
        });
    };
    add_slot(&mut pads, "SH1", -4_320_000, pad_y - 5_095_000, 600_000, 1_200_000);
    add_slot(&mut pads, "SH2", 4_320_000, pad_y - 5_095_000, 600_000, 1_200_000);
    add_slot(&mut pads, "SH3", -4_320_000, pad_y - 915_000, 600_000, 1_700_000);
    add_slot(&mut pads, "SH4", 4_320_000, pad_y - 915_000, 600_000, 1_700_000);

    // 2x NPTH plastic alignment pegs (0.65 mm dia at x = +/-2.89 mm, 1.445 mm toward mouth from signal pads)
    for (id, x) in [("PEG1", -2_890_000), ("PEG2", 2_890_000)] {
        pads.push(Pad {
            id: id.into(),
            pos: Pt::new(x, pad_y - 1_445_000),
            size: (650_000, 650_000),
            rot_mdeg: 0,
            shape: PadShape::Circle,
            hole_type: HoleType::Npth,
            drill_nm: 650_000,
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures: Vec::new(),
            pin_type: PinType::Nc,
            thermal_relief: false,
            fine_pitch: false,
        });
    }

    apply_adaptive_mask_clamping(&mut pads, rules);

    let mut aliases = BTreeMap::new();
    aliases.insert("GND".into(), vec!["A1B12".into(), "B1A12".into()]);
    aliases.insert("VBUS".into(), vec!["A4B9".into(), "B4A9".into()]);
    aliases.insert("DP".into(), vec!["A6".into(), "B6".into()]);
    aliases.insert("DN".into(), vec!["A7".into(), "B7".into()]);
    aliases.insert("DM".into(), vec!["A7".into(), "B7".into()]);
    aliases.insert("CC1".into(), vec!["A5".into()]);
    aliases.insert("CC2".into(), vec!["B5".into()]);
    aliases.insert("SBU1".into(), vec!["A8".into()]);
    aliases.insert("SBU2".into(), vec!["B8".into()]);
    aliases.insert(
        "SHIELD".into(),
        vec!["SH1".into(), "SH2".into(), "SH3".into(), "SH4".into()],
    );

    let mut nc = BTreeSet::new();
    nc.insert("PEG1".into());
    nc.insert("PEG2".into());

    // Metal shell (8.94 x 7.35 mm) overhangs -Y by 0.70 mm past PCB-edge datum (y = 0)
    let body = RectNm::new(-4_470_000, -700_000, 4_470_000, 6_650_000);
    let courtyard = RectNm::new(-5_150_000, -1_000_000, 5_150_000, 7_150_000);
    let silk = vec![
        // Side body markers clear of SH1..SH4 mask openings (>= 0.37 mm) and Edge.Cuts
        SilkPrimitive::Line {
            a: Pt::new(-3_800_000, 2_500_000),
            b: Pt::new(-3_800_000, 3_800_000),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(3_800_000, 2_500_000),
            b: Pt::new(3_800_000, 3_800_000),
            width_nm: SILK_W,
        },
    ];

    Ok(Component {
        refdes: String::new(),
        footprint_name: "USB_C_Receptacle_HRO_TYPE-C-31-M-12".into(),
        value: "USB-C-16P".into(),
        lcsc: Some("C165948".into()),
        mpn: Some("TYPE-C-31-M-12".into()),
        voltage_rating_mv: None,
        power_rating_mw: None,
        sch_group: None,
        mount_type: MountType::Smd,
        dnp: false,
        side: Layer::Top,
        pos: Pt::new(0, 0),
        rot_mdeg: 0,
        locked: false,
        allow_edge_overhang: true,
        edge_datum_local: Pt::new(0, 0),
        // EasyEDA/JLCPCB pick-and-place centroid sits over the flat metal shell (~y=+3.0 mm)
        cpl_rot_offset_mdeg: 180_000,
        cpl_xy_offset_nm: Pt::new(0, 3_000_000),
        height_nm: None,
        model3d: None,
        courtyard,
        body,
        pads,
        pin_aliases: aliases,
        nc_pads: nc,
        internal_groups: vec![
            vec!["A1B12".into(), "B1A12".into()],
            vec!["A4B9".into(), "B4A9".into()],
            vec!["SH1".into(), "SH2".into(), "SH3".into(), "SH4".into()],
        ],
        waived_checks: std::collections::BTreeSet::new(),
        silk,
        courtyard_extra: Vec::new(),
        thermal_vias: Vec::new(),
    })
}

/// JST-SH 1.0 mm SMD right-angle connector (4-pin Qwiic/STEMMA QT).
/// Mouth points SOUTH (-Y).
pub fn jst_sh(pins: usize, rules: &DesignRules) -> Result<Component, CoreError> {
    if !(2..=12).contains(&pins) {
        return Err(CoreError::from_str("jst_sh supports 2..=12 pins"));
    }
    let pitch = 1_000_000;
    let span_half = ((pins as i64 - 1) * pitch) / 2;
    let mut pads = Vec::with_capacity(pins + 2);
    for i in 0..pins {
        let x = -span_half + (i as i64) * pitch;
        pads.push(Pad {
            id: (i + 1).to_string(),
            pos: Pt::new(x, 2_000_000),
            size: (600_000, 1_550_000),
            rot_mdeg: 0,
            shape: PadShape::RoundedRect { radius_nm: 80_000 },
            hole_type: HoleType::None,
            drill_nm: 0,
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures: vec![RectNm::from_center_size(Pt::new(0, 0), 600_000, 1_550_000)],
            pin_type: PinType::Bidir,
            thermal_relief: true,
            fine_pitch: false,
        });
    }
    // KiCad JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal (C160404):
    // Mounting pads MP1/MP2 sit 3.875 mm toward mouth from the signal pin row (y = +2.00 -> -1.875 mm).
    let mp_x = span_half + 1_300_000;
    for (id, x) in [("MP1", -mp_x), ("MP2", mp_x)] {
        pads.push(Pad {
            id: id.into(),
            pos: Pt::new(x, -1_875_000),
            size: (1_200_000, 1_800_000),
            rot_mdeg: 0,
            shape: PadShape::RoundedRect { radius_nm: 100_000 },
            hole_type: HoleType::None,
            drill_nm: 0,
            slot_nm: None,
            mask_expansion_nm: None,
            paste_apertures: vec![RectNm::from_center_size(Pt::new(0, 0), 1_200_000, 1_800_000)],
            pin_type: PinType::Nc,
            thermal_relief: false,
            fine_pitch: false,
        });
    }
    apply_adaptive_mask_clamping(&mut pads, rules);
    let bw = (pins as i64 - 1) * pitch + 3_000_000;
    let body = RectNm::new(-bw / 2, -2_350_000, bw / 2, 1_900_000);
    let courtyard = RectNm::new(-mp_x - 850_000, -3_050_000, mp_x + 850_000, 3_050_000);
    let mut nc = BTreeSet::new();
    nc.insert("MP1".into());
    nc.insert("MP2".into());
    let mut aliases = BTreeMap::new();
    if pins == 4 {
        aliases.insert("GND".into(), vec!["1".into()]);
        aliases.insert("3V3".into(), vec!["2".into()]);
        aliases.insert("SDA".into(), vec!["3".into()]);
        aliases.insert("SCL".into(), vec!["4".into()]);
    }
    let silk_hx = mp_x - 920_000; // >= 0.195 mm clear of MP1/MP2 solder mask edges
    Ok(Component {
        refdes: String::new(),
        footprint_name: format!("JST_SH_SM0{}B-SRSS-TB", pins),
        value: format!("JST-SH-{}", pins),
        lcsc: if pins == 4 { Some("C160404".into()) } else { None },
        mpn: None,
        voltage_rating_mv: None,
        power_rating_mw: None,
        sch_group: None,
        mount_type: MountType::Smd,
        dnp: false,
        side: Layer::Top,
        pos: Pt::new(0, 0),
        rot_mdeg: 0,
        locked: false,
        allow_edge_overhang: false,
        edge_datum_local: Pt::new(0, -2_350_000),
        cpl_rot_offset_mdeg: 0,
        cpl_xy_offset_nm: Pt::new(0, 0),
        height_nm: None,
        model3d: None,
        courtyard,
        body,
        pads,
        pin_aliases: aliases,
        nc_pads: nc,
        internal_groups: Vec::new(),
        waived_checks: std::collections::BTreeSet::new(),
        silk: vec![SilkPrimitive::Line {
            a: Pt::new(-silk_hx, -2_150_000),
            b: Pt::new(silk_hx, -2_150_000),
            width_nm: SILK_W,
        }],
        courtyard_extra: Vec::new(),
        thermal_vias: Vec::new(),
    })
}

/// WCH CH340C USB-to-UART IC (SOIC-16, LCSC C84681, internal oscillator).
pub fn ch340c(rules: &DesignRules) -> Component {
    let mut c = gullwing_ic("SOIC", 16, 1_270_000, 3_900_000, rules).unwrap();
    c.value = "CH340C".into();
    c.lcsc = Some("C84681".into());
    c.mpn = Some("CH340C".into());
    let pin_map = [
        ("1", "GND", PinType::PwrIn),
        ("2", "TXD", PinType::Out),
        ("3", "RXD", PinType::In),
        ("4", "V3", PinType::PwrIn),
        ("5", "UD+", PinType::Bidir),
        ("6", "UD-", PinType::Bidir),
        ("7", "XI", PinType::Nc),
        ("8", "OUT#", PinType::Out),
        ("9", "CTS#", PinType::In),
        ("10", "DSR#", PinType::In),
        ("11", "RI#", PinType::In),
        ("12", "DCD#", PinType::In),
        ("13", "DTR#", PinType::Out),
        ("14", "RTS#", PinType::Out),
        ("15", "R232", PinType::In),
        ("16", "VCC", PinType::PwrIn),
    ];
    for (num, name, pt) in pin_map {
        c.pin_aliases.insert(name.into(), vec![num.into()]);
        if let Some(pad) = c.pads.iter_mut().find(|p| p.id == num) {
            pad.pin_type = pt;
        }
    }
    c
}

/// AMS1117-3.3 LDO Voltage Regulator (SOT-223, LCSC C6186; absolute max VIN = 15 V).
pub fn ams1117(rules: &DesignRules) -> Component {
    let mut c = sot223(rules);
    c.value = "AMS1117-3.3".into();
    c.lcsc = Some("C6186".into());
    c.mpn = Some("AMS1117-3.3".into());
    c.voltage_rating_mv = Some(15_000);
    c.pin_aliases.insert("GND".into(), vec!["1".into()]);
    // Both Pin 2 and Pin 4 (TAB) are VOUT!
    c.pin_aliases
        .insert("VOUT".into(), vec!["2".into(), "4".into()]);
    c.pin_aliases.insert("VIN".into(), vec!["3".into()]);
    for (id, pt) in [
        ("1", PinType::PwrIn),
        ("2", PinType::PwrOut),
        ("3", PinType::PwrIn),
        ("4", PinType::PwrOut),
    ] {
        if let Some(p) = c.pads.iter_mut().find(|p| p.id == id) {
            p.pin_type = pt;
        }
    }
    c.internal_groups = vec![vec!["2".into(), "4".into()]];
    c
}

/// STMicroelectronics USBLC6-2SC6 USB 2.0 2-channel flow-through ESD protection array
/// (SOT-23-6, LCSC C7519).
/// Datasheet pinout (CCW from Pin 1):
/// - Pin 1 & Pin 6 = `IO1` (Channel 1 flow-through, internally shorted)
/// - Pin 2 = `GND`
/// - Pin 3 & Pin 4 = `IO2` (Channel 2 flow-through, internally shorted)
/// - Pin 5 = `VBUS`
pub fn usblc6(rules: &DesignRules) -> Component {
    let mut c = sot23(6, rules).unwrap();
    c.value = "USBLC6-2SC6".into();
    c.lcsc = Some("C7519".into());
    c.mpn = Some("USBLC6-2SC6".into());
    c.pin_aliases
        .insert("IO1".into(), vec!["1".into(), "6".into()]);
    c.pin_aliases.insert("GND".into(), vec!["2".into()]);
    c.pin_aliases
        .insert("IO2".into(), vec!["3".into(), "4".into()]);
    c.pin_aliases.insert("VBUS".into(), vec!["5".into()]);
    for (num, pt) in [
        ("1", PinType::Bidir),
        ("2", PinType::PwrIn),
        ("3", PinType::Bidir),
        ("4", PinType::Bidir),
        ("5", PinType::PwrIn),
        ("6", PinType::Bidir),
    ] {
        if let Some(p) = c.pads.iter_mut().find(|p| p.id == num) {
            p.pin_type = pt;
        }
    }
    c.internal_groups = vec![
        vec!["1".into(), "6".into()],
        vec!["3".into(), "4".into()],
    ];
    c
}

/// 3.2 x 2.5 mm 4-pad SMD quartz crystal (JEDEC CCW: 1=X1, 2=GND1, 3=X2, 4=GND2;
/// `GND` multi-pad alias resolves to `[2, 4]`).
pub fn xtal_3225(rules: &DesignRules) -> Component {
    let body = RectNm::from_center_size(Pt::new(0, 0), 3_200_000, 2_500_000);
    let pad_w = 1_200_000_i64;
    let pad_h = 950_000_i64;
    let hx = 1_100_000_i64; // 2.20 mm X pitch
    let hy = 800_000_i64; // 1.60 mm Y pitch

    let pads = vec![
        smd_pad("1", Pt::new(-hx, -hy), pad_w, pad_h, false),
        smd_pad("2", Pt::new(hx, -hy), pad_w, pad_h, false),
        smd_pad("3", Pt::new(hx, hy), pad_w, pad_h, false),
        smd_pad("4", Pt::new(-hx, hy), pad_w, pad_h, false),
    ];

    // Top/bottom rails at y = +/-1.575 mm (>= 0.175 mm clear of pad mask at +/-1.325 mm)
    // Exterior Pin-1 dot west of Pad 1 (>= 0.180 mm clear of Pad 1 mask at -1.750 mm)
    let silk_y = 1_575_000_i64;
    let silk = vec![
        SilkPrimitive::Line {
            a: Pt::new(-1_600_000, silk_y),
            b: Pt::new(1_600_000, silk_y),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(-1_600_000, -silk_y),
            b: Pt::new(1_600_000, -silk_y),
            width_nm: SILK_W,
        },
        SilkPrimitive::Circle {
            center: Pt::new(-2_090_000, -hy),
            radius_nm: 160_000,
            width_nm: SILK_W,
            filled: true,
        },
    ];

    let mut comp = base_component(
        "Crystal_SMD_3225-4Pin",
        "XTAL-3225",
        MountType::Smd,
        body,
        pads,
        silk,
        rules,
    );
    if let Some(sbb) = silk_bbox(&comp.silk) {
        comp.courtyard = comp.courtyard.union(&sbb);
    }
    comp.pin_aliases.insert("X1".into(), vec!["1".into()]);
    comp.pin_aliases.insert("GND1".into(), vec!["2".into()]);
    comp.pin_aliases.insert("X2".into(), vec!["3".into()]);
    comp.pin_aliases.insert("GND2".into(), vec!["4".into()]);
    comp.pin_aliases
        .insert("GND".into(), vec!["2".into(), "4".into()]);
    comp.internal_groups = vec![vec!["2".into(), "4".into()]];
    comp
}

/// 4-pin 5.1 x 5.1 mm SMD tactile switch (TS-1187A / KiCad SW_SPST_TS-1187A / LCSC C318884).
/// Pads sit at `x = +/-3.00 mm`, `y = +/-1.875 mm` (6.00 mm lead span, 3.75 mm row pitch).
/// Pins `1, 2` are internally shorted (Side A, north); pins `3, 4` are internally shorted (Side B, south).
/// Multi-pad aliases: `A -> [1, 2]`, `B -> [3, 4]`.
pub fn tact_switch(rules: &DesignRules) -> Component {
    let body = RectNm::from_center_size(Pt::new(0, 0), 5_100_000, 5_100_000);
    let pad_w = 1_400_000_i64;
    let pad_h = 1_000_000_i64;
    let hx = 3_000_000_i64; // 6.00 mm lead span
    let hy = 1_875_000_i64; // 3.75 mm row pitch

    let pads = vec![
        smd_pad("1", Pt::new(-hx, hy), pad_w, pad_h, false),
        smd_pad("2", Pt::new(hx, hy), pad_w, pad_h, false),
        smd_pad("3", Pt::new(-hx, -hy), pad_w, pad_h, false),
        smd_pad("4", Pt::new(hx, -hy), pad_w, pad_h, false),
    ];

    // Top/bottom rails at y = +/-2.700 mm (>= 0.200 mm clear of pad mask at +/-2.425 mm),
    // side rails at x = +/-2.550 mm, y in [-1.050, +1.050] mm (>= 0.200 mm clear of pad mask at +/-1.325 mm),
    // and center actuator button ring (radius 1.100 mm).
    let silk = vec![
        SilkPrimitive::Line {
            a: Pt::new(-2_550_000, 2_700_000),
            b: Pt::new(2_550_000, 2_700_000),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(-2_550_000, -2_700_000),
            b: Pt::new(2_550_000, -2_700_000),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(-2_550_000, -1_050_000),
            b: Pt::new(-2_550_000, 1_050_000),
            width_nm: SILK_W,
        },
        SilkPrimitive::Line {
            a: Pt::new(2_550_000, -1_050_000),
            b: Pt::new(2_550_000, 1_050_000),
            width_nm: SILK_W,
        },
        SilkPrimitive::Circle {
            center: Pt::new(0, 0),
            radius_nm: 1_100_000,
            width_nm: SILK_W,
            filled: false,
        },
    ];

    let mut comp = base_component(
        "SW_Tactile_SMD_TS-1187A",
        "SW_TACT",
        MountType::Smd,
        body,
        pads,
        silk,
        rules,
    );
    comp.lcsc = Some("C318884".into());
    comp.mpn = Some("TS-1187A".into());
    if let Some(sbb) = silk_bbox(&comp.silk) {
        comp.courtyard = comp.courtyard.union(&sbb);
    }
    comp.pin_aliases
        .insert("A".into(), vec!["1".into(), "2".into()]);
    comp.pin_aliases
        .insert("B".into(), vec!["3".into(), "4".into()]);
    comp.internal_groups = vec![
        vec!["1".into(), "2".into()],
        vec!["3".into(), "4".into()],
    ];
    comp
}

/// 2.0 mm pitch JST-PH vertical through-hole connector (standard LiPo/battery connector, `2..=12` pins).
pub fn jst_ph(pins: usize, rules: &DesignRules) -> Result<Component, CoreError> {
    if !(2..=12).contains(&pins) {
        return Err(CoreError::from_str("jst_ph supports 2..=12 pins"));
    }
    let pitch = 2_000_000_i64;
    let drill = 800_000_i64; // 0.80 mm drill
    let od = 1_350_000_i64; // 1.35 mm OD -> 0.275 mm annular ring, 0.65 mm copper gap
    let span_half = ((pins as i64 - 1) * pitch) / 2;

    let mut pads = Vec::with_capacity(pins);
    for i in 0..pins {
        let x = -span_half + (i as i64) * pitch;
        pads.push(tht_pad((i + 1).to_string(), Pt::new(x, 0), od, drill, i == 0));
    }

    // JST B<N>B-PH-K vertical housing: width = (N-1)*2.0 + 3.9 mm, depth = 4.5 mm (-2.80..+1.70 mm)
    let bw = (pins as i64 - 1) * pitch + 3_900_000;
    let body = RectNm::new(-bw / 2, -2_800_000, bw / 2, 1_700_000);
    let mut silk = rect_outline_silk(body);
    // Exterior Pin-1 dot behind north wall (>= 1.195 mm clear of Pin 1 mask)
    silk.push(SilkPrimitive::Circle {
        center: Pt::new(-span_half, 2_100_000),
        radius_nm: 180_000,
        width_nm: SILK_W,
        filled: true,
    });

    let mut comp = base_component(
        format!("JST_PH_B{}B-PH-K", pins),
        format!("JST-PH-{}", pins),
        MountType::Tht,
        body,
        pads,
        silk,
        rules,
    );
    if pins == 2 {
        comp.lcsc = Some("C131337".into());
    }
    if let Some(sbb) = silk_bbox(&comp.silk) {
        comp.courtyard = comp.courtyard.union(&sbb);
    }
    Ok(comp)
}

/// Through-hole screw terminal block (3.5 mm / 5.08 mm pitch, `2..=12` pins,
/// generous 1.3 mm drill / 2.4 mm OD). Wire entry faces SOUTH (-Y).
pub fn screw_terminal(
    pins: usize,
    pitch_nm: i64,
    rules: &DesignRules,
) -> Result<Component, CoreError> {
    if !(2..=12).contains(&pins) {
        return Err(CoreError::from_str("screw_terminal supports 2..=12 pins"));
    }
    if !(3_000_000..=10_000_000).contains(&pitch_nm) {
        return Err(CoreError::new(
            "screw_terminal pitch must be in 3.0..=10.0 mm (e.g. 3.5 mm or 5.08 mm)",
        ));
    }
    let drill = 1_300_000_i64; // 1.30 mm drill
    let od = 2_400_000_i64; // 2.40 mm OD -> 0.55 mm annular ring
    let span_half = ((pins as i64 - 1) * pitch_nm) / 2;

    let mut pads = Vec::with_capacity(pins);
    for i in 0..pins {
        let x = -span_half + (i as i64) * pitch_nm;
        pads.push(tht_pad((i + 1).to_string(), Pt::new(x, 0), od, drill, i == 0));
    }

    let bw = (pins as i64) * pitch_nm + 1_000_000;
    let bh = if pitch_nm >= 4_500_000 {
        7_600_000
    } else {
        7_000_000
    };
    let body = RectNm::from_center_size(Pt::new(0, 0), bw, bh);
    let mut silk = rect_outline_silk(body);
    // Wire-entry indicator line on south (-Y) side (>= 0.975 mm clear of pad masks)
    let wire_y = body.min_y + 1_200_000;
    silk.push(SilkPrimitive::Line {
        a: Pt::new(body.min_x, wire_y),
        b: Pt::new(body.max_x, wire_y),
        width_nm: SILK_W,
    });
    // Exterior Pin-1 dot behind north wall
    silk.push(SilkPrimitive::Circle {
        center: Pt::new(-span_half, body.max_y + 400_000),
        radius_nm: 200_000,
        width_nm: SILK_W,
        filled: true,
    });

    let pitch_mm = pitch_nm as f64 / 1_000_000.0;
    let mut comp = base_component(
        format!("TerminalBlock_1x{:02}_P{:.2}mm", pins, pitch_mm),
        format!("TERM-{}P", pins),
        MountType::Tht,
        body,
        pads,
        silk,
        rules,
    );
    if let Some(sbb) = silk_bbox(&comp.silk) {
        comp.courtyard = comp.courtyard.union(&sbb);
    }
    Ok(comp)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::parametric::tests::{min_mask_dam_nm, min_silk_to_mask_nm};

    #[test]
    fn test_usb_c_c165948_mask_bridge_safe() {
        let rules = DesignRules::jlcpcb_2l();
        let u = usb_c("16p_m12", &rules).unwrap();
        assert_eq!(u.lcsc.as_deref(), Some("C165948"));
        assert!(u.allow_edge_overhang);
        // Verify DP/DN/VBUS/GND/SHIELD multi-pad alias expansion
        assert_eq!(u.resolve_pad_indices("DP").len(), 2);
        assert_eq!(u.resolve_pad_indices("DN").len(), 2);
        assert_eq!(u.resolve_pad_indices("VBUS").len(), 2);
        assert_eq!(u.resolve_pad_indices("GND").len(), 2);
        assert_eq!(u.resolve_pad_indices("SHIELD").len(), 4);

        // Exact KiCad USB_C_Receptacle_HRO_TYPE-C-31-M-12 pad coordinates:
        let pad = |id: &str| u.pads.iter().find(|p| p.id == id).unwrap();
        let pad_y = pad("A6").pos.y;
        assert_eq!(pad("A8").pos.x, 1_250_000, "A8 (SBU1) must sit at x = +1.25 mm");
        assert_eq!(pad("B5").pos.x, 1_750_000, "B5 (CC2) must sit at x = +1.75 mm");
        assert_eq!(u.pin_aliases.get("SBU1").unwrap(), &vec!["A8".to_string()]);
        assert_eq!(u.pin_aliases.get("CC2").unwrap(), &vec!["B5".to_string()]);

        // Front (SH1/SH2) and rear (SH3/SH4) shield slot offsets & lengths
        assert_eq!(pad_y - pad("SH1").pos.y, 5_095_000);
        assert_eq!(pad_y - pad("SH2").pos.y, 5_095_000);
        assert_eq!(pad("SH1").slot_nm, Some((600_000, 1_200_000)));
        assert_eq!(pad("SH2").slot_nm, Some((600_000, 1_200_000)));
        assert!(
            pad("SH1").pos.y - pad("SH1").size.1 / 2 >= 350_000,
            "SH1 bottom copper must clear y=0 edge datum by >= 0.35 mm"
        );
        assert_eq!(pad_y - pad("SH3").pos.y, 915_000);
        assert_eq!(pad_y - pad("SH4").pos.y, 915_000);
        assert_eq!(pad("SH3").slot_nm, Some((600_000, 1_700_000)));
        assert_eq!(pad("SH4").slot_nm, Some((600_000, 1_700_000)));

        // Alignment pegs (PEG1/PEG2): x = +/-2.89 mm, 1.445 mm toward mouth (y = 4.855 mm), 0.65 mm NPTH
        assert_eq!(pad("PEG1").pos, Pt::new(-2_890_000, pad_y - 1_445_000));
        assert_eq!(pad("PEG2").pos, Pt::new(2_890_000, pad_y - 1_445_000));
        assert_eq!(pad("PEG1").pos.y, 4_855_000);
        assert_eq!(pad("PEG1").drill_nm, 650_000);

        // Internal shell/GND/VBUS groups
        assert_eq!(
            u.internal_groups,
            vec![
                vec!["A1B12".to_string(), "B1A12".to_string()],
                vec!["A4B9".to_string(), "B4A9".to_string()],
                vec![
                    "SH1".to_string(),
                    "SH2".to_string(),
                    "SH3".to_string(),
                    "SH4".to_string()
                ],
            ]
        );

        // Check adaptive mask expansion on 0.50 mm pitch DP1 (A6) pad (0.28 mm width -> 0.22 mm gap)
        let a6 = pad("A6");
        let exp = a6.mask_expansion_nm.unwrap_or(rules.mask_expansion_nm);
        let dam = 220_000 - 2 * exp;
        assert!(dam >= 120_000, "mask dam {} nm must be >= 0.120 mm", dam);
        assert!(min_silk_to_mask_nm(&u, &rules) >= 155_000);
    }

    #[test]
    fn test_usblc6_datasheet_pinout_and_dfm() {
        let rules = DesignRules::jlcpcb_2l();
        let c = usblc6(&rules);
        assert_eq!(c.lcsc.as_deref(), Some("C7519"));
        assert_eq!(c.value, "USBLC6-2SC6");
        assert_eq!(c.pads.len(), 6);
        // Verify exact 2-channel flow-through pinout: IO1=[1,6], GND=[2], IO2=[3,4], VBUS=[5]
        assert_eq!(c.resolve_pad_indices("IO1"), vec![0, 5]);
        assert_eq!(c.resolve_pad_indices("GND"), vec![1]);
        assert_eq!(c.resolve_pad_indices("IO2"), vec![2, 3]);
        assert_eq!(c.resolve_pad_indices("VBUS"), vec![4]);
        assert!(!c.pin_aliases.contains_key("IO3"));
        assert!(!c.pin_aliases.contains_key("IO4"));
        assert_eq!(
            c.internal_groups,
            vec![
                vec!["1".to_string(), "6".to_string()],
                vec!["3".to_string(), "4".to_string()],
            ]
        );
        // Flow-through pairs sit directly opposite across the SOT-23-6 body (same X, opposite Y)
        assert_eq!(c.pads[0].pos.x, c.pads[5].pos.x);
        assert_eq!(c.pads[2].pos.x, c.pads[3].pos.x);
        assert!(min_silk_to_mask_nm(&c, &rules) >= 155_000);
        assert!(min_mask_dam_nm(&c, &rules) >= 100_000);
    }

    #[test]
    fn test_xtal_3225_layout_and_dfm() {
        let rules = DesignRules::jlcpcb_2l();
        let c = xtal_3225(&rules);
        assert_eq!(c.pads.len(), 4);
        assert_eq!(c.mount_type, MountType::Smd);
        assert_eq!(c.resolve_pad_indices("X1"), vec![0]);
        assert_eq!(c.resolve_pad_indices("GND1"), vec![1]);
        assert_eq!(c.resolve_pad_indices("X2"), vec![2]);
        assert_eq!(c.resolve_pad_indices("GND2"), vec![3]);
        assert_eq!(c.resolve_pad_indices("GND"), vec![1, 3]);
        assert_eq!(c.internal_groups, vec![vec!["2".to_string(), "4".to_string()]]);
        assert!(min_silk_to_mask_nm(&c, &rules) >= 155_000);
        assert!(min_mask_dam_nm(&c, &rules) >= 100_000);
    }

    #[test]
    fn test_ams1117_internal_groups() {
        let rules = DesignRules::jlcpcb_2l();
        let c = ams1117(&rules);
        assert_eq!(c.resolve_pad_indices("VOUT"), vec![1, 3]);
        assert_eq!(c.internal_groups, vec![vec!["2".to_string(), "4".to_string()]]);
    }

    #[test]
    fn test_tact_switch_layout_and_dfm() {
        let rules = DesignRules::jlcpcb_2l();
        let c = tact_switch(&rules);
        assert_eq!(c.pads.len(), 4);
        assert_eq!(c.mount_type, MountType::Smd);
        assert_eq!(c.lcsc.as_deref(), Some("C318884"));
        assert_eq!(c.pads[0].pos, Pt::new(-3_000_000, 1_875_000));
        assert_eq!(c.pads[1].pos, Pt::new(3_000_000, 1_875_000));
        assert_eq!(c.pads[2].pos, Pt::new(-3_000_000, -1_875_000));
        assert_eq!(c.pads[3].pos, Pt::new(3_000_000, -1_875_000));
        assert_eq!(c.resolve_pad_indices("A"), vec![0, 1]);
        assert_eq!(c.resolve_pad_indices("B"), vec![2, 3]);
        assert_eq!(
            c.internal_groups,
            vec![
                vec!["1".to_string(), "2".to_string()],
                vec!["3".to_string(), "4".to_string()],
            ]
        );
        assert!(min_silk_to_mask_nm(&c, &rules) >= 155_000);
        assert!(min_mask_dam_nm(&c, &rules) >= 100_000);
    }

    #[test]
    fn test_jst_sh_layout_and_dfm() {
        let rules = DesignRules::jlcpcb_2l();
        for pins in [2usize, 4, 8] {
            let c = jst_sh(pins, &rules).unwrap();
            assert_eq!(c.pads.len(), pins + 2);
            let p1 = c.pads.iter().find(|p| p.id == "1").unwrap();
            let mp1 = c.pads.iter().find(|p| p.id == "MP1").unwrap();
            let mp2 = c.pads.iter().find(|p| p.id == "MP2").unwrap();
            assert_eq!(
                p1.pos.y - mp1.pos.y,
                3_875_000,
                "JST-SH MP1 must sit 3.875 mm from signal row"
            );
            assert_eq!(
                p1.pos.y - mp2.pos.y,
                3_875_000,
                "JST-SH MP2 must sit 3.875 mm from signal row"
            );
            assert!(min_silk_to_mask_nm(&c, &rules) >= 155_000);
            assert!(min_mask_dam_nm(&c, &rules) >= 100_000);
        }
    }

    #[test]
    fn test_jst_ph_2_to_12_and_dfm() {
        let rules = DesignRules::jlcpcb_2l();
        assert!(jst_ph(1, &rules).is_err());
        assert!(jst_ph(13, &rules).is_err());
        for pins in [2usize, 4, 12] {
            let c = jst_ph(pins, &rules).unwrap();
            assert_eq!(c.mount_type, MountType::Tht);
            assert_eq!(c.pads.len(), pins);
            assert_eq!(c.pads[0].shape, PadShape::Rect);
            assert_eq!(c.pads[1].shape, PadShape::Circle);
            assert_eq!(c.pads[1].pos.x - c.pads[0].pos.x, 2_000_000);
            assert!(c.pads.iter().all(|p| p.paste_apertures.is_empty()));
            assert!(min_silk_to_mask_nm(&c, &rules) >= 155_000);
            assert!(min_mask_dam_nm(&c, &rules) >= 100_000);
        }
    }

    #[test]
    fn test_screw_terminal_3_5_and_5_08_and_dfm() {
        let rules = DesignRules::jlcpcb_2l();
        assert!(screw_terminal(1, 5_080_000, &rules).is_err());
        assert!(screw_terminal(13, 5_080_000, &rules).is_err());
        assert!(screw_terminal(2, 2_540_000, &rules).is_err());

        for (pins, pitch) in [(2usize, 3_500_000), (2, 5_080_000), (4, 5_080_000)] {
            let c = screw_terminal(pins, pitch, &rules).unwrap();
            assert_eq!(c.mount_type, MountType::Tht);
            assert_eq!(c.pads.len(), pins);
            assert_eq!(c.pads[0].drill_nm, 1_300_000);
            assert_eq!(c.pads[0].size, (2_400_000, 2_400_000));
            assert_eq!(c.pads[1].pos.x - c.pads[0].pos.x, pitch);
            assert!(c.pads.iter().all(|p| p.paste_apertures.is_empty()));
            assert!(min_silk_to_mask_nm(&c, &rules) >= 155_000);
            assert!(min_mask_dam_nm(&c, &rules) >= 100_000);
        }
    }
}
