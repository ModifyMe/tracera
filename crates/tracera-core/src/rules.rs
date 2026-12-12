//! Verified Fab Design Rules presets (§3).

use crate::board::StackupKind;
use crate::guardrails::{CoreError, MASK_BRIDGE_MARGIN_NM, NM_PER_MM, NM_PER_UM};

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DesignRules {
    pub name: String,
    pub min_trace_nm: i64,
    pub min_clearance_nm: i64,
    pub min_via_drill_nm: i64,
    pub min_via_od_nm: i64,
    pub min_via_annular_nm: i64,
    pub min_tht_annular_nm: i64,
    pub min_pth_to_copper_nm: i64,
    pub min_npth_to_copper_nm: i64,
    pub min_drill_to_drill_diff_nm: i64,
    pub min_drill_to_drill_same_nm: i64,
    pub min_copper_to_edge_nm: i64,
    pub min_mask_bridge_nm: i64,
    pub warn_mask_bridge_nm: i64,
    pub mask_expansion_nm: i64,
    pub min_pour_width_nm: i64,
    pub min_slot_width_nm: i64,
    pub min_cutout_width_nm: i64,
    pub min_silk_width_nm: i64,
    pub min_silk_height_nm: i64,
    pub min_silk_to_mask_nm: i64,
}

impl Default for DesignRules {
    fn default() -> Self {
        Self::jlcpcb_2l()
    }
}

impl DesignRules {
    pub fn from_preset(name: &str) -> Result<Self, CoreError> {
        match name {
            "jlcpcb_2l" => Ok(Self::jlcpcb_2l()),
            "jlcpcb_2l_tight" => Ok(Self::jlcpcb_2l_tight()),
            "jlcpcb_4l" => Ok(Self::jlcpcb_4l()),
            "jlcpcb_4l_3313" => Ok(Self::jlcpcb_4l_3313()),
            "pcbway_2l" => Ok(Self::pcbway_2l()),
            "oshpark_2l" => Ok(Self::oshpark_2l()),
            other => Err(CoreError::new(format!(
                "unknown design rules preset '{}' (expected jlcpcb_2l|jlcpcb_2l_tight|jlcpcb_4l|jlcpcb_4l_3313|pcbway_2l|oshpark_2l)",
                other
            ))),
        }
    }

    pub fn jlcpcb_2l() -> Self {
        Self {
            name: "jlcpcb_2l".to_string(),
            min_trace_nm: 150 * NM_PER_UM,
            min_clearance_nm: 150 * NM_PER_UM,
            min_via_drill_nm: 300 * NM_PER_UM,
            min_via_od_nm: 600 * NM_PER_UM,
            min_via_annular_nm: 130 * NM_PER_UM,
            min_tht_annular_nm: 150 * NM_PER_UM,
            min_pth_to_copper_nm: 250 * NM_PER_UM,
            min_npth_to_copper_nm: 300 * NM_PER_UM,
            min_drill_to_drill_diff_nm: 500 * NM_PER_UM,
            min_drill_to_drill_same_nm: 300 * NM_PER_UM,
            min_copper_to_edge_nm: 300 * NM_PER_UM,
            min_mask_bridge_nm: 100 * NM_PER_UM,
            warn_mask_bridge_nm: 150 * NM_PER_UM,
            mask_expansion_nm: 50 * NM_PER_UM,
            min_pour_width_nm: 200 * NM_PER_UM,
            min_slot_width_nm: 600 * NM_PER_UM,
            min_cutout_width_nm: NM_PER_MM,
            min_silk_width_nm: 150 * NM_PER_UM,
            min_silk_height_nm: NM_PER_MM,
            min_silk_to_mask_nm: 150 * NM_PER_UM,
        }
    }

    pub fn jlcpcb_2l_tight() -> Self {
        let mut r = Self::jlcpcb_2l();
        r.name = "jlcpcb_2l_tight".to_string();
        r.min_trace_nm = 127 * NM_PER_UM;
        r.min_clearance_nm = 127 * NM_PER_UM;
        r.min_via_drill_nm = 300 * NM_PER_UM; // 2-layer JLCPCB min drill is 0.30 mm!
        r.min_via_od_nm = 500 * NM_PER_UM;
        r.min_via_annular_nm = 100 * NM_PER_UM;
        r.min_tht_annular_nm = 130 * NM_PER_UM;
        r.min_pth_to_copper_nm = 200 * NM_PER_UM;
        r
    }

    /// JLCPCB 4-Layer standard capability (`JLC04161H-7628`: `0.09/0.10 mm` trace/space,
    /// `0.20/0.45 mm` free via, `50 Ω = 0.31 mm`, `90 Ω diff = 0.23/0.15 mm`).
    pub fn jlcpcb_4l() -> Self {
        let mut r = Self::jlcpcb_2l();
        r.name = "jlcpcb_4l".to_string();
        r.min_trace_nm = 90 * NM_PER_UM;
        r.min_clearance_nm = 100 * NM_PER_UM;
        r.min_via_drill_nm = 200 * NM_PER_UM;
        r.min_via_od_nm = 450 * NM_PER_UM;
        r.min_via_annular_nm = 100 * NM_PER_UM;
        r.min_tht_annular_nm = 130 * NM_PER_UM;
        r.min_pth_to_copper_nm = 200 * NM_PER_UM;
        r.min_drill_to_drill_diff_nm = 450 * NM_PER_UM;
        r.min_drill_to_drill_same_nm = 250 * NM_PER_UM;
        r
    }

    /// JLCPCB 4-Layer thin-prepreg capability (`JLC04161H-3313`: `50 Ω = 0.16 mm`,
    /// `90 Ω diff = 0.13/0.15 mm`).
    pub fn jlcpcb_4l_3313() -> Self {
        let mut r = Self::jlcpcb_4l();
        r.name = "jlcpcb_4l_3313".to_string();
        r
    }

    pub fn pcbway_2l() -> Self {
        let mut r = Self::jlcpcb_2l();
        r.name = "pcbway_2l".to_string();
        r
    }

    pub fn oshpark_2l() -> Self {
        let mut r = Self::jlcpcb_2l();
        r.name = "oshpark_2l".to_string();
        r.min_trace_nm = 152 * NM_PER_UM;
        r.min_clearance_nm = 152 * NM_PER_UM;
        r.min_via_drill_nm = 254 * NM_PER_UM;
        r.min_via_od_nm = 508 * NM_PER_UM;
        r.min_via_annular_nm = 127 * NM_PER_UM;
        r.min_tht_annular_nm = 150 * NM_PER_UM;
        r.min_pth_to_copper_nm = 254 * NM_PER_UM;
        r.min_copper_to_edge_nm = 381 * NM_PER_UM;
        r
    }

    /// Scale trace/clearance rules when 2 oz copper is requested on 2-layer JLCPCB/PCBWay.
    pub fn with_copper_oz(mut self, oz: u8) -> Self {
        if oz >= 2 {
            let floor = 200 * NM_PER_UM;
            if self.min_trace_nm < floor {
                self.min_trace_nm = floor;
            }
            if self.min_clearance_nm < floor {
                self.min_clearance_nm = floor;
            }
        }
        self
    }

    /// Adaptive fine-pitch solder mask expansion clamping (§3).
    /// Targets `min_mask_bridge + 0.025 mm` (0.125 mm on jlcpcb_2l).
    pub fn clamped_mask_expansion(&self, neighbor_copper_gap_nm: i64) -> i64 {
        let target_bridge = self.min_mask_bridge_nm + MASK_BRIDGE_MARGIN_NM;
        if neighbor_copper_gap_nm < 2 * self.mask_expansion_nm + target_bridge {
            ((neighbor_copper_gap_nm - target_bridge) / 2).max(0)
        } else {
            self.mask_expansion_nm
        }
    }
}

/// IPC-2152 external trace width (nm) using conservative 1 oz / 10°C universal anchor
/// points, log-log interpolation (I^1.38 extrapolation above 5 A), `oz^-0.65` copper
/// thickness scaling (accurate within ~4% for 1–2 oz FR-4), and `(10/dT)^0.61`
/// temperature-rise scaling (`temp_rise_c ∈ [5.0, 100.0]`). Rounded up to 10 µm.
pub fn ipc2152_width_nm(current_a: f64, copper_oz: u8, temp_rise_c: f64) -> Result<i64, CoreError> {
    if !current_a.is_finite() || current_a <= 0.0 || current_a > 100.0 {
        return Err(CoreError::new("current must be in (0.0, 100.0] A"));
    }
    if !temp_rise_c.is_finite() || !(5.0..=100.0).contains(&temp_rise_c) {
        return Err(CoreError::new("temp_rise must be in [5.0, 100.0] C"));
    }
    let oz = (copper_oz.clamp(1, 4)) as f64;
    // Conservative IPC-2152 1oz / 10°C external anchor table (A, mm) matching PCB_DESIGN_NOTES.md §4.
    const TABLE: [(f64, f64); 7] = [
        (0.5, 0.18),
        (1.0, 0.30),
        (1.5, 0.46),
        (2.0, 0.65),
        (3.0, 1.05),
        (4.0, 1.48),
        (5.0, 1.90),
    ];
    let w_1oz_10c_mm = if current_a <= TABLE[0].0 {
        // Sub-0.5 A scales gently as I^1.0 down from 0.18 mm (still floored by rules.min_trace_nm)
        TABLE[0].1 * (current_a / TABLE[0].0)
    } else if current_a >= TABLE[TABLE.len() - 1].0 {
        // I^1.38 power-law extrapolation above 5 A (matches IPC-2152 ~4.95 mm at 10 A 1oz/10C)
        let (a_last, w_last) = TABLE[TABLE.len() - 1];
        w_last * (current_a / a_last).powf(1.38)
    } else {
        let idx = TABLE
            .partition_point(|&(a, _)| a < current_a)
            .clamp(1, TABLE.len() - 1);
        let (a0, w0) = TABLE[idx - 1];
        let (a1, w1) = TABLE[idx];
        // Log-log interpolation
        let t = (current_a.ln() - a0.ln()) / (a1.ln() - a0.ln());
        (w0.ln() + t * (w1.ln() - w0.ln())).exp()
    };
    let w_mm = w_1oz_10c_mm * (10.0 / temp_rise_c).powf(0.61) * oz.powf(-0.65);
    let nm = (w_mm * 1_000_000.0).ceil() as i64;
    Ok(((nm + 9_999) / 10_000) * 10_000)
}

/// IPC-2221B Table 6-1 minimum external conductor clearance (nm).
/// - `coated = false`: Column B2 (External Bare — Safety Standard, default).
/// - `coated = true`: Column B4 (Permanent Polymer/Conformal Coating — NOT standard soldermask for mains!).
pub fn ipc2221_clearance_nm(voltage_peak_v: f64, coated: bool) -> Result<i64, CoreError> {
    if !voltage_peak_v.is_finite() || voltage_peak_v < 0.0 || voltage_peak_v > 5_000.0 {
        return Err(CoreError::new("voltage must be in [0.0, 5000.0] V peak"));
    }
    let v = voltage_peak_v;
    let mm = if !coated {
        if v <= 30.0 {
            0.10
        } else if v <= 150.0 {
            0.60
        } else if v <= 300.0 {
            1.25
        } else if v <= 500.0 {
            2.50
        } else {
            2.50 + 0.005 * (v - 500.0)
        }
    } else if v <= 30.0 {
        0.05
    } else if v <= 100.0 {
        0.13
    } else if v <= 300.0 {
        0.40
    } else if v <= 500.0 {
        0.80
    } else {
        0.80 + 0.00305 * (v - 500.0)
    };
    Ok((mm * 1_000_000.0).ceil() as i64)
}

/// Calibrated controlled-impedance outer-layer microstrip trace width (nm) for JLCPCB stackups.
/// - `Jlc04161h7628`: `50 Ω = 0.31 mm`, `90 Ω diff = 0.23 mm` (at `0.15 mm` gap)
/// - `Jlc04161h3313`: `50 Ω = 0.16 mm`, `90 Ω diff = 0.13 mm` (at `0.15 mm` gap)
/// - `Standard2L`: Wheeler/IPC-2141 1.6 mm FR-4 microstrip (`50 Ω ≈ 2.90 mm`)
///
/// Rounded to nearest 10 µm.
pub fn imp_width_nm(stackup: StackupKind, z_ohm: f64, diff: bool) -> Result<i64, CoreError> {
    if !z_ohm.is_finite() {
        return Err(CoreError::new("impedance z_ohm must be finite"));
    }
    let (z_min, z_max) = if diff { (60.0, 150.0) } else { (25.0, 120.0) };
    if !(z_min..=z_max).contains(&z_ohm) {
        return Err(CoreError::new(format!(
            "impedance z_ohm must be in [{}, {}] ohm for {} traces",
            z_min,
            z_max,
            if diff { "differential" } else { "single-ended" }
        )));
    }
    // Exact JLCPCB factory-verified stackup anchors + smooth Hammerstad-Jensen exponential scaling
    // around each anchor (w(Z) = w_ref * exp(-k * (Z - Z_ref))).
    let w_mm = match (stackup, diff) {
        (StackupKind::Jlc04161h7628, false) => 0.31 * (-0.032 * (z_ohm - 50.0)).exp(),
        (StackupKind::Jlc04161h7628, true) => 0.23 * (-0.029 * (z_ohm - 90.0)).exp(),
        (StackupKind::Jlc04161h3313, false) => 0.16 * (-0.032 * (z_ohm - 50.0)).exp(),
        (StackupKind::Jlc04161h3313, true) => 0.13 * (-0.024 * (z_ohm - 90.0)).exp(),
        (StackupKind::Standard2L, false) => 2.90 * (-0.032 * (z_ohm - 50.0)).exp(),
        (StackupKind::Standard2L, true) => 1.85 * (-0.025 * (z_ohm - 90.0)).exp(),
    };
    let nm = (w_mm * 1_000_000.0).round() as i64;
    Ok(((nm + 5_000) / 10_000) * 10_000)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_adaptive_mask_clamp_c165948() {
        let r = DesignRules::jlcpcb_2l();
        // C165948: 0.50 mm pitch, 0.30 mm pad -> 0.20 mm copper gap
        let exp = r.clamped_mask_expansion(200_000);
        assert_eq!(exp, 37_500); // 0.0375 mm -> 0.125 mm dam
        assert_eq!(200_000 - 2 * exp, 125_000);
    }

    #[test]
    fn test_jlcpcb_tight_min_drill() {
        let r = DesignRules::jlcpcb_2l_tight();
        assert_eq!(r.min_via_drill_nm, 300_000);
    }

    #[test]
    fn test_ipc2152_anchors_and_scaling() {
        assert_eq!(ipc2152_width_nm(0.5, 1, 10.0).unwrap(), 180_000);
        assert_eq!(ipc2152_width_nm(1.0, 1, 10.0).unwrap(), 300_000);
        assert_eq!(ipc2152_width_nm(2.0, 1, 10.0).unwrap(), 650_000);
        assert_eq!(ipc2152_width_nm(3.0, 1, 10.0).unwrap(), 1_050_000);
        assert_eq!(ipc2152_width_nm(5.0, 1, 10.0).unwrap(), 1_900_000);
        // 2 oz scaling must use oz^-0.65 (~0.67 mm at 3A, NOT naive 1/oz = 0.525 mm)
        let w_3a_2oz = ipc2152_width_nm(3.0, 2, 10.0).unwrap();
        assert!((650_000..=700_000).contains(&w_3a_2oz), "got {}", w_3a_2oz);
        // 10 A 1oz/10C must extrapolate conservatively (I^1.38 -> ~4.95 mm)
        let w_10a = ipc2152_width_nm(10.0, 1, 10.0).unwrap();
        assert!(w_10a >= 4_800_000, "got {}", w_10a);
        // Bounds checks
        assert!(ipc2152_width_nm(0.0, 1, 10.0).is_err());
        assert!(ipc2152_width_nm(1.0, 1, 2.0).is_err());
    }

    #[test]
    fn test_ipc2221_b2_and_b4() {
        assert_eq!(ipc2221_clearance_nm(24.0, false).unwrap(), 100_000);
        assert_eq!(ipc2221_clearance_nm(48.0, false).unwrap(), 600_000);
        assert_eq!(ipc2221_clearance_nm(240.0, false).unwrap(), 1_250_000);
        assert_eq!(ipc2221_clearance_nm(325.0, false).unwrap(), 2_500_000);
        assert_eq!(ipc2221_clearance_nm(48.0, true).unwrap(), 130_000);
        assert_eq!(ipc2221_clearance_nm(325.0, true).unwrap(), 800_000);
        assert!(ipc2221_clearance_nm(-1.0, false).is_err());
    }

    #[test]
    fn test_4l_layer_invariants_and_imp_width() {
        use crate::board::{KeepoutLayers, Layer};

        // Compact idx() invariant: 0..n_layers contiguous on both 2L and 4L
        assert_eq!(Layer::Top.idx(), 0);
        assert_eq!(Layer::Bottom.idx(), 1);
        assert_eq!(Layer::In1.idx(), 2);
        assert_eq!(Layer::In2.idx(), 3);
        for i in 0..4 {
            assert_eq!(Layer::from_idx(i).unwrap().idx(), i);
        }
        assert!(Layer::from_idx(4).is_none());

        // Physical stackup order
        assert_eq!(Layer::all(2), &[Layer::Top, Layer::Bottom]);
        assert_eq!(Layer::all(4), &[Layer::Top, Layer::In1, Layer::In2, Layer::Bottom]);

        // KiCad 8 IDs (B.Cu MUST be 31!)
        assert_eq!(Layer::Top.kicad_id(), 0);
        assert_eq!(Layer::In1.kicad_id(), 1);
        assert_eq!(Layer::In2.kicad_id(), 2);
        assert_eq!(Layer::Bottom.kicad_id(), 31);

        // Gerber X2 file functions (4L .GBL MUST be L4,Bot; 2L stays L2,Bot)
        assert_eq!(Layer::Top.gerber_file_function(2), "Copper,L1,Top");
        assert_eq!(Layer::Bottom.gerber_file_function(2), "Copper,L2,Bot");
        assert_eq!(Layer::Top.gerber_file_function(4), "Copper,L1,Top");
        assert_eq!(Layer::In1.gerber_file_function(4), "Copper,L2,Inr");
        assert_eq!(Layer::In2.gerber_file_function(4), "Copper,L3,Inr");
        assert_eq!(Layer::Bottom.gerber_file_function(4), "Copper,L4,Bot");

        // Z-depth monotonicity
        let z0 = Layer::Top.z_depth_nm(StackupKind::Jlc04161h7628, 1_600_000);
        let z1 = Layer::In1.z_depth_nm(StackupKind::Jlc04161h7628, 1_600_000);
        let z2 = Layer::In2.z_depth_nm(StackupKind::Jlc04161h7628, 1_600_000);
        let z3 = Layer::Bottom.z_depth_nm(StackupKind::Jlc04161h7628, 1_600_000);
        assert_eq!(z0, 0);
        assert_eq!(z3, 1_600_000);
        assert!(z0 < z1 && z1 < z2 && z2 < z3);

        // KeepoutLayers masks
        assert_eq!(KeepoutLayers::Both.layer_mask(2), 0b0011);
        assert_eq!(KeepoutLayers::Both.layer_mask(4), 0b1111);
        assert_eq!(KeepoutLayers::In1.layer_mask(2), 0);
        assert_eq!(KeepoutLayers::In1.layer_mask(4), 0b0100);

        // JLCPCB 4L rules & impedance anchors
        let r4 = DesignRules::from_preset("jlcpcb_4l").unwrap();
        assert_eq!(r4.min_trace_nm, 90_000);
        assert_eq!(r4.min_clearance_nm, 100_000);
        assert_eq!(r4.min_via_drill_nm, 200_000);
        assert_eq!(r4.min_via_od_nm, 450_000);
        let r4_3313 = DesignRules::from_preset("jlcpcb_4l_3313").unwrap();
        assert_eq!(r4_3313.name, "jlcpcb_4l_3313");

        assert_eq!(imp_width_nm(StackupKind::Jlc04161h7628, 50.0, false).unwrap(), 310_000);
        assert_eq!(imp_width_nm(StackupKind::Jlc04161h7628, 90.0, true).unwrap(), 230_000);
        assert_eq!(imp_width_nm(StackupKind::Jlc04161h3313, 50.0, false).unwrap(), 160_000);
        assert_eq!(imp_width_nm(StackupKind::Jlc04161h3313, 90.0, true).unwrap(), 130_000);
        assert!(imp_width_nm(StackupKind::Jlc04161h7628, 10.0, false).is_err());
    }
}
