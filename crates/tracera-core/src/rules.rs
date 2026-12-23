//! Verified Fab Design Rules presets (§3).

use crate::board::{Layer, StackupKind};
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
    pub min_microvia_drill_nm: i64,
    pub min_microvia_od_nm: i64,
    pub min_microvia_annular_nm: i64,
    pub min_microvia_drill_to_drill_nm: i64,
    pub max_microvia_aspect_pct: u16,
    pub allow_stacked_microvias: bool,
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
            "jlcpcb_6l" | "jlcpcb_6l_3313" => Ok(Self::jlcpcb_6l()),
            "jlcpcb_6l_2116" => Ok(Self::jlcpcb_6l_2116()),
            "jlcpcb_8l" | "jlcpcb_8l_3313" => Ok(Self::jlcpcb_8l()),
            "pcbway_2l" => Ok(Self::pcbway_2l()),
            "oshpark_2l" => Ok(Self::oshpark_2l()),
            other => Err(CoreError::fmt(format_args!(
                "unknown design rules preset '{}' (expected jlcpcb_2l|jlcpcb_2l_tight|jlcpcb_4l|jlcpcb_4l_3313|jlcpcb_6l|jlcpcb_6l_2116|jlcpcb_8l|pcbway_2l|oshpark_2l)",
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
            min_microvia_drill_nm: 100 * NM_PER_UM,
            min_microvia_od_nm: 250 * NM_PER_UM,
            min_microvia_annular_nm: 75 * NM_PER_UM,
            min_microvia_drill_to_drill_nm: 200 * NM_PER_UM,
            max_microvia_aspect_pct: 100,
            allow_stacked_microvias: false,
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

    /// JLCPCB 6-Layer standard capability (`JLC06161H-3313`: `0.09/0.09 mm` trace/space,
    /// `0.15/0.35 mm` POFV/via, `0.10/0.20 mm` microvia, `0.30 mm` diff drill-to-drill).
    pub fn jlcpcb_6l() -> Self {
        let mut r = Self::jlcpcb_4l();
        r.name = "jlcpcb_6l".to_string();
        r.min_trace_nm = 90 * NM_PER_UM;
        r.min_clearance_nm = 90 * NM_PER_UM;
        r.min_pour_width_nm = 90 * NM_PER_UM;
        r.min_via_drill_nm = 150 * NM_PER_UM;
        r.min_via_od_nm = 350 * NM_PER_UM;
        r.min_via_annular_nm = 100 * NM_PER_UM;
        r.min_drill_to_drill_diff_nm = 300 * NM_PER_UM;
        r.min_microvia_od_nm = 200 * NM_PER_UM;
        r.min_microvia_annular_nm = 50 * NM_PER_UM;
        r.min_microvia_drill_to_drill_nm = 200 * NM_PER_UM;
        r
    }

    /// JLCPCB 6-Layer 2116-prepreg capability (`JLC06161H-2116`).
    pub fn jlcpcb_6l_2116() -> Self {
        let mut r = Self::jlcpcb_6l();
        r.name = "jlcpcb_6l_2116".to_string();
        r
    }

    /// JLCPCB 8-Layer standard capability (`JLC08161H-3313`).
    pub fn jlcpcb_8l() -> Self {
        let mut r = Self::jlcpcb_6l();
        r.name = "jlcpcb_8l".to_string();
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

/// Conservative single plated via current rating (mA): ~700 mA per 0.3 mm drill,
/// scaled linearly with drill diameter. Shared by the router's high-current via
/// clusters and the `LintViaAmpacity` lint so routed boards never trip their own lint.
#[inline(never)]
pub fn via_rating_ma(drill_nm: i64) -> i64 {
    (700 * drill_nm / 300_000).max(1)
}

/// IPC-2152 external trace width (nm) using conservative 1 oz / 10°C universal anchor
/// points, log-log interpolation (I^1.38 extrapolation above 5 A), `oz^-0.65` copper
/// thickness scaling (accurate within ~4% for 1–2 oz FR-4), and `(10/dT)^0.61`
/// temperature-rise scaling (`temp_rise_c ∈ [5.0, 100.0]`). Rounded up to 10 µm.
pub fn ipc2152_width_nm(current_a: f64, copper_oz: u8, temp_rise_c: f64) -> Result<i64, CoreError> {
    if !current_a.is_finite() || current_a <= 0.0 || current_a > 100.0 {
        return Err(CoreError::from_str("current must be in (0.0, 100.0] A"));
    }
    if !temp_rise_c.is_finite() || !(5.0..=100.0).contains(&temp_rise_c) {
        return Err(CoreError::from_str("temp_rise must be in [5.0, 100.0] C"));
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
        return Err(CoreError::from_str("voltage must be in [0.0, 5000.0] V peak"));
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

/// Exact Hammerstad-Jensen (1980) finite-thickness microstrip characteristic impedance (ohms).
/// Accurate to <0.2% across all practical w/h ratios.
fn hammerstad_jensen_microstrip_z0(w_mm: f64, h_mm: f64, er: f64, t_mm: f64) -> f64 {
    let u = w_mm / h_mm;
    let ur = if t_mm > 0.0 {
        let th = t_mm / h_mm;
        let th_tanh = (6.517 * u).sqrt().tanh();
        let coth_sq = 1.0 / (th_tanh * th_tanh);
        let du1 = (th / core::f64::consts::PI)
            * (1.0 + (4.0 * core::f64::consts::E) / (th * coth_sq)).ln();
        let dur = 0.5 * (1.0 + 1.0 / (er - 1.0).sqrt().cosh()) * du1;
        u + dur
    } else {
        u
    };
    let f = 6.0 + (2.0 * core::f64::consts::PI - 6.0) * (-(30.666 / ur).powf(0.7528)).exp();
    let eta0_over_2pi = 376.730_313_668 / (2.0 * core::f64::consts::PI);
    let z01 = eta0_over_2pi * (f / ur + (1.0 + (2.0 / ur) * (2.0 / ur)).sqrt()).ln();
    let ur4 = ur * ur * ur * ur;
    let u52 = ur / 52.0;
    let u18 = ur / 18.1;
    let a = 1.0
        + (1.0 / 49.0) * ((ur4 + u52 * u52) / (ur4 + 0.432)).ln()
        + (1.0 / 18.7) * (1.0 + u18 * u18 * u18).ln();
    let b = 0.564 * ((er - 0.9) / (er + 3.0)).powf(0.053);
    let er_eff = 0.5 * (er + 1.0) + 0.5 * (er - 1.0) * (1.0 + 10.0 / ur).powf(-a * b);
    z01 / er_eff.sqrt()
}

/// Controlled-impedance outer-layer microstrip trace width (nm) via Hammerstad-Jensen (1980)
/// and IPC-2141 edge-coupled differential bisection at default `gap = 0.15 mm`.
///
/// Rounded to nearest 10 µm.
pub fn imp_width_nm(stackup: StackupKind, z_ohm: f64, diff: bool) -> Result<i64, CoreError> {
    imp_width_on_layer_nm(stackup, Layer::Top, z_ohm, diff, 150_000)
}

/// Controlled-impedance trace width (nm) on any active layer of `stackup`:
/// - Outer layers (`Top`, `Bottom`): Hammerstad-Jensen (1980) finite-thickness microstrip
///   + IPC-2141 edge-coupled differential bisection using `stackup.dielectrics()`.
/// - Inner layers (`In1..In6`): Wadell asymmetric stripline bisection using adjacent dielectric
///   heights and permittivities from `stackup.dielectrics()`.
///
/// Rounded to nearest 10 µm.
#[inline(never)]
pub fn imp_width_on_layer_nm(
    stackup: StackupKind,
    layer: Layer,
    z_ohm: f64,
    diff: bool,
    gap_nm: i64,
) -> Result<i64, CoreError> {
    if !z_ohm.is_finite() {
        return Err(CoreError::from_str("impedance z_ohm must be finite"));
    }
    let (z_min, z_max) = if diff { (60.0, 150.0) } else { (25.0, 120.0) };
    if !(z_min..=z_max).contains(&z_ohm) {
        return Err(CoreError::fmt(format_args!(
            "impedance z_ohm must be in [{}, {}] ohm for {} traces",
            z_min,
            z_max,
            if diff { "differential" } else { "single-ended" }
        )));
    }
    if gap_nm < 0 {
        return Err(CoreError::from_str("impedance gap_nm must be >= 0"));
    }
    let lc = stackup.layer_count();
    if layer.idx() >= lc as usize {
        return Err(CoreError::fmt(format_args!(
            "layer '{}' is not active on {}-layer stackup '{}'",
            layer.as_str(),
            lc,
            stackup.as_str()
        )));
    }
    let s_mm = if gap_nm > 0 {
        (gap_nm as f64) / 1_000_000.0
    } else {
        0.15
    };
    let d = stackup.dielectrics();
    if layer.is_outer() {
        // Hammerstad-Jensen (1980) microstrip + IPC-2141 edge-coupled differential bisection.
        let dl = if layer == Layer::Top {
            d[0]
        } else {
            d[d.len() - 1]
        };
        let h_mm = (dl.thickness_nm as f64) / 1_000_000.0;
        let er = (dl.er_x100 as f64) / 100.0;
        let t_mm = 0.035_f64; // 1 oz outer copper
        let diff_factor = if diff {
            2.0 * (1.0 - 0.48 * (-0.96 * s_mm / h_mm).exp())
        } else {
            1.0
        };
        let z_eval =
            |w: f64| -> f64 { hammerstad_jensen_microstrip_z0(w, h_mm, er, t_mm) * diff_factor };
        let mut lo = 0.005_f64;
        let mut hi = 50.0_f64;
        let z_ach_min = z_eval(hi);
        let z_ach_max = z_eval(lo);
        if z_ohm < z_ach_min || z_ohm > z_ach_max {
            return Err(CoreError::fmt(format_args!(
                "target impedance {:.1} ohm is outside achievable [{:.1}, {:.1}] ohm on layer '{}' of stackup '{}'",
                z_ohm,
                z_ach_min,
                z_ach_max,
                layer.as_str(),
                stackup.as_str()
            )));
        }
        for _ in 0..50 {
            let mid = 0.5 * (lo + hi);
            if z_eval(mid) > z_ohm {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let nm = (0.5 * (lo + hi) * 1_000_000.0).round() as i64;
        return Ok(((nm + 5_000) / 10_000) * 10_000);
    }

    // Wadell asymmetric stripline bisection for inner layers (In1..In6).
    let k = (layer.phys_pos(lc) - 1) as usize;
    let h1 = (d[k - 1].thickness_nm as f64) / 1_000_000.0;
    let h2 = (d[k].thickness_nm as f64) / 1_000_000.0;
    let er1 = (d[k - 1].er_x100 as f64) / 100.0;
    let er2 = (d[k].er_x100 as f64) / 100.0;
    let er_eff = (er1 * h2 + er2 * h1) / (h1 + h2);
    let t = 0.0152_f64; // 0.5 oz inner copper
    let b1 = 2.0 * h1 + t;
    let b2 = 2.0 * h2 + t;
    let b = h1 + h2 + t;
    let z_eval = |w: f64| -> f64 {
        let d_eq = 0.67 * (0.8 * w + t);
        let z_ss = |bs: f64| {
            let u = (4.0 * bs) / (core::f64::consts::PI * d_eq);
            (30.0 / er_eff.sqrt()) * (1.0 + 0.5 * u * (u + (u * u + 6.27).sqrt())).ln()
        };
        let z1 = z_ss(b1);
        let z2 = z_ss(b2);
        let z0 = 2.0 * z1 * z2 / (z1 + z2);
        if diff {
            2.0 * z0 * (1.0 - 0.347 * (-2.9 * s_mm / b).exp())
        } else {
            z0
        }
    };
    let mut lo = 0.02_f64;
    let mut hi = 10.0_f64;
    let z_ach_min = z_eval(hi);
    let z_ach_max = z_eval(lo);
    if z_ohm < z_ach_min || z_ohm > z_ach_max {
        return Err(CoreError::fmt(format_args!(
            "target impedance {:.1} ohm is outside achievable [{:.1}, {:.1}] ohm on layer '{}' of stackup '{}'",
            z_ohm,
            z_ach_min,
            z_ach_max,
            layer.as_str(),
            stackup.as_str()
        )));
    }
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        if z_eval(mid) > z_ohm {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let nm = (0.5 * (lo + hi) * 1_000_000.0).round() as i64;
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
    fn test_via_rating_ma_scales_with_drill() {
        assert_eq!(via_rating_ma(300_000), 700);
        assert_eq!(via_rating_ma(200_000), 466);
        assert_eq!(via_rating_ma(600_000), 1400);
        assert_eq!(via_rating_ma(0), 1);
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
        for i in 0..8 {
            assert_eq!(Layer::from_idx(i).unwrap().idx(), i);
        }
        assert!(Layer::from_idx(8).is_none());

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

        // Hammerstad-Jensen microstrip & IPC-2141 edge-coupled differential widths (nearest 10 um)
        assert_eq!(imp_width_nm(StackupKind::Jlc04161h7628, 50.0, false).unwrap(), 360_000);
        assert_eq!(imp_width_nm(StackupKind::Jlc04161h7628, 90.0, true).unwrap(), 260_000);
        assert_eq!(imp_width_nm(StackupKind::Jlc04161h3313, 50.0, false).unwrap(), 180_000);
        assert_eq!(imp_width_nm(StackupKind::Jlc04161h3313, 90.0, true).unwrap(), 170_000);
        assert!(imp_width_nm(StackupKind::Jlc04161h7628, 10.0, false).is_err());
    }

    #[test]
    fn test_hammerstad_jensen_physics_all_stackups() {
        let check_pct = |got_nm: i64, ref_mm: f64, label: &str| {
            let got_mm = (got_nm as f64) / 1_000_000.0;
            let err_pct = ((got_mm - ref_mm).abs() / ref_mm) * 100.0;
            assert!(
                err_pct <= 5.0,
                "{}: got {:.3} mm vs ref {:.3} mm (err {:.2}% > 5%)",
                label,
                got_mm,
                ref_mm,
                err_pct
            );
        };
        // Standard2L (h=1.53 mm, er=4.50, t=0.035 mm, s=0.15 mm)
        check_pct(imp_width_nm(StackupKind::Standard2L, 90.0, true).unwrap(), 1.114, "Standard2L 90D");
        check_pct(imp_width_nm(StackupKind::Standard2L, 50.0, false).unwrap(), 2.835, "Standard2L 50SE");
        check_pct(imp_width_nm(StackupKind::Standard2L, 25.0, false).unwrap(), 7.853, "Standard2L 25SE");
        // JLC04161H-7628 (h=0.2104 mm, er=4.60)
        check_pct(imp_width_nm(StackupKind::Jlc04161h7628, 25.0, false).unwrap(), 1.041, "7628 25SE");
        check_pct(imp_width_nm(StackupKind::Jlc04161h7628, 50.0, false).unwrap(), 0.359, "7628 50SE");
        check_pct(imp_width_nm(StackupKind::Jlc04161h7628, 90.0, true).unwrap(), 0.258, "7628 90D");
        // JLC04161H-3313 (h=0.0994 mm, er=4.05)
        check_pct(imp_width_nm(StackupKind::Jlc04161h3313, 25.0, false).unwrap(), 0.521, "3313 25SE");
        check_pct(imp_width_nm(StackupKind::Jlc04161h3313, 50.0, false).unwrap(), 0.177, "3313 50SE");
        check_pct(imp_width_nm(StackupKind::Jlc04161h3313, 90.0, true).unwrap(), 0.172, "3313 90D");
        // JLC06161H-2116 (h=0.1160 mm, er=4.16)
        check_pct(imp_width_nm(StackupKind::Jlc06161h2116, 25.0, false).unwrap(), 0.601, "6l_2116 25SE");
        check_pct(imp_width_nm(StackupKind::Jlc06161h2116, 50.0, false).unwrap(), 0.205, "6l_2116 50SE");
        check_pct(imp_width_nm(StackupKind::Jlc06161h2116, 90.0, true).unwrap(), 0.188, "6l_2116 90D");
        // Monotonicity with gap: wider gap -> weaker coupling -> wider trace for same Z_diff
        let w_tight = imp_width_on_layer_nm(StackupKind::Jlc04161h7628, Layer::Top, 90.0, true, 120_000).unwrap();
        let w_wide = imp_width_on_layer_nm(StackupKind::Jlc04161h7628, Layer::Top, 90.0, true, 250_000).unwrap();
        assert!(w_wide > w_tight, "wider gap ({}) must require wider trace than tighter gap ({})", w_wide, w_tight);
    }

    #[test]
    fn test_6l_8l_stackups_stripline_and_via_spans() {
        use crate::board::{BoardState, Component, CopperOrigin, KeepoutLayers, Layer, MountType, Via, ViaKind};
        use crate::geom_exact::{Pt, RectNm};
        use crate::schematic::kicad_ref_map;
        use std::collections::{BTreeMap, BTreeSet};
        use std::sync::Arc;

        // Dense idx 0..8 and physical pos 1..=layer_count
        assert_eq!(Layer::In3.idx(), 4);
        assert_eq!(Layer::In4.idx(), 5);
        assert_eq!(Layer::In5.idx(), 6);
        assert_eq!(Layer::In6.idx(), 7);
        assert_eq!(Layer::Bottom.phys_pos(6), 6);
        assert_eq!(Layer::Bottom.phys_pos(8), 8);
        assert_eq!(Layer::In6.phys_pos(8), 7);
        assert_eq!(Layer::all_for_count(6).len(), 6);
        assert_eq!(Layer::all_for_count(8).len(), 8);
        assert_eq!(Layer::In3.kicad_name(), "In3.Cu");
        assert_eq!(Layer::In6.kicad_id(), 6);
        assert_eq!(Layer::In6.gerber_ext(), "G6L");
        assert_eq!(Layer::Bottom.gerber_file_function(6), "Copper,L6,Bot");
        assert_eq!(Layer::Bottom.gerber_file_function(8), "Copper,L8,Bot");
        assert_eq!(Layer::In5.gerber_file_function(8), "Copper,L6,Inr");

        // Stackup dielectrics & Z-depth monotonicity on 6L and 8L
        for su in [
            StackupKind::Jlc06161h3313,
            StackupKind::Jlc06161h2116,
            StackupKind::Jlc08161h3313,
        ] {
            let lc = su.layer_count();
            assert_eq!(su.dielectrics().len() + 1, lc as usize);
            let layers = Layer::all_for_count(lc);
            let mut prev = -1i64;
            for &l in layers {
                let z = su.z_depth_nm(l, 1_600_000, 1);
                assert!(z > prev, "non-monotonic z_depth for {:?} {:?}: {} <= {}", su, l, z, prev);
                prev = z;
            }
            assert_eq!(su.z_depth_nm(Layer::Top, 1_600_000, 1), 0);
            assert_eq!(su.z_depth_nm(Layer::Bottom, 1_600_000, 1), 1_600_000);
        }

        // KeepoutLayers 6L/8L masks
        assert_eq!(KeepoutLayers::Both.layer_mask(6), 0b0011_1111);
        assert_eq!(KeepoutLayers::Both.layer_mask(8), 0xFF);
        assert_eq!(KeepoutLayers::In6.layer_mask(6), 0);
        assert_eq!(KeepoutLayers::In6.layer_mask(8), 1 << 7);
        assert_eq!(KeepoutLayers::Mask(0b1001_0001).layer_mask(6), 0b0001_0001);
        assert!(KeepoutLayers::Mask(1 << Layer::In4.idx()).applies_to(Layer::In4));
        assert!(!KeepoutLayers::Mask(1 << Layer::In4.idx()).applies_to(Layer::In3));

        // 6L/8L presets and microvia defaults (0.4 mm microvia & 0.5 mm POFV BGA friendly)
        let r6 = DesignRules::from_preset("jlcpcb_6l").unwrap();
        assert_eq!(r6.min_drill_to_drill_diff_nm, 300_000);
        assert_eq!(r6.min_microvia_drill_nm, 100_000);
        assert_eq!(r6.min_microvia_od_nm, 200_000);
        assert_eq!(r6.min_microvia_annular_nm, 50_000);
        assert_eq!(r6.min_microvia_drill_to_drill_nm, 200_000);
        assert_eq!(r6.max_microvia_aspect_pct, 100);
        assert!(!r6.allow_stacked_microvias);
        let r6_2116 = DesignRules::from_preset("jlcpcb_6l_2116").unwrap();
        assert_eq!(r6_2116.name, "jlcpcb_6l_2116");
        assert_eq!(r6_2116.min_drill_to_drill_diff_nm, 300_000);
        assert_eq!(r6_2116.min_microvia_od_nm, 200_000);
        let r8 = DesignRules::from_preset("jlcpcb_8l").unwrap();
        assert_eq!(r8.name, "jlcpcb_8l");
        assert_eq!(r8.min_drill_to_drill_diff_nm, 300_000);
        assert_eq!(r8.min_microvia_annular_nm, 50_000);
        assert_eq!(r8.min_microvia_drill_to_drill_nm, 200_000);

        // Hammerstad-Jensen outer & Wadell stripline impedance widths
        assert_eq!(
            imp_width_on_layer_nm(StackupKind::Jlc06161h3313, Layer::Top, 50.0, false, 0).unwrap(),
            180_000
        );
        let w_in2_50 = imp_width_on_layer_nm(StackupKind::Jlc06161h3313, Layer::In2, 50.0, false, 0).unwrap();
        assert!((120_000..=300_000).contains(&w_in2_50), "6L In2 50 ohm stripline got {}", w_in2_50);
        let w_in2_90d = imp_width_on_layer_nm(StackupKind::Jlc06161h3313, Layer::In2, 90.0, true, 150_000).unwrap();
        assert!(w_in2_90d < w_in2_50, "90 ohm diff stripline ({}) must be narrower than 50 ohm SE ({})", w_in2_90d, w_in2_50);
        assert!(imp_width_on_layer_nm(StackupKind::Jlc04161h7628, Layer::In3, 50.0, false, 0).is_err());
        // Unreachable high Z on thin-prepreg inner layer must return Err instead of clamping to 20 um
        let err_z = imp_width_on_layer_nm(StackupKind::Jlc06161h3313, Layer::In1, 120.0, false, 0);
        assert!(err_z.is_err(), "unreachable 120 ohm on 6L In1 must return CoreError");

        // Pure dielectric span thickness (excludes outer Cu foil!)
        assert_eq!(StackupKind::Jlc06161h3313.span_dielectric_nm(Layer::Top, Layer::In1, 6), 99_400);
        assert_eq!(StackupKind::Jlc06161h3313.span_dielectric_nm(Layer::In4, Layer::Bottom, 6), 99_400);
        assert_eq!(StackupKind::Jlc06161h3313.span_dielectric_nm(Layer::Top, Layer::In2, 6), 99_400 + 550_000);
        assert_eq!(StackupKind::Jlc06161h3313.span_dielectric_nm(Layer::In1, Layer::In1, 6), 0);

        // Via span helpers (Through, Blind, Buried, Micro) + inactive-layer guard + half-open dielectric overlap
        let v_thru = Via::through(Pt::new(0, 0), 200_000, 450_000, "GND".into(), CopperOrigin::Auto);
        assert_eq!(v_thru.span_range(6), (1, 6));
        assert_eq!(v_thru.layer_mask(6), 0b0011_1111);
        assert!(v_thru.spans_layer(Layer::In4, 6));
        assert!(!v_thru.spans_layer(Layer::In1, 2)); // inactive on 2L!
        assert!(!v_thru.spans_layer(Layer::In3, 4)); // inactive on 4L!
        assert!(!v_thru.spans_layer(Layer::In5, 6)); // inactive on 6L!

        let mut v_top_micro = Via::through(Pt::new(0, 0), 100_000, 250_000, "SIG".into(), CopperOrigin::Auto);
        v_top_micro.kind = ViaKind::Micro;
        v_top_micro.start_layer = Layer::Top;
        v_top_micro.end_layer = Layer::In1;
        assert_eq!(v_top_micro.span_range(6), (1, 2));
        assert!(v_top_micro.spans_layer(Layer::Top, 6));
        assert!(v_top_micro.spans_layer(Layer::In1, 6));
        assert!(!v_top_micro.spans_layer(Layer::In2, 6));
        assert_eq!(v_top_micro.layer_mask(6), (1 << 0) | (1 << 2));

        // Stacked microvia L1-L2 + L2-L3 share copper layer L2 (spans_overlap = true)
        // but occupy disjoint dielectric layers (dielectric_spans_overlap = false!)
        let mut v_stacked_l2_l3 = Via::through(Pt::new(0, 0), 100_000, 250_000, "SIG".into(), CopperOrigin::Auto);
        v_stacked_l2_l3.kind = ViaKind::Micro;
        v_stacked_l2_l3.start_layer = Layer::In1;
        v_stacked_l2_l3.end_layer = Layer::In2;
        assert!(v_top_micro.spans_overlap(&v_stacked_l2_l3, 6));
        assert!(!v_top_micro.dielectric_spans_overlap(&v_stacked_l2_l3, 6));
        assert!(v_top_micro.dielectric_spans_overlap(&v_thru, 6));

        let mut v_bot_blind = Via::through(Pt::new(0, 0), 150_000, 350_000, "SIG2".into(), CopperOrigin::Auto);
        v_bot_blind.kind = ViaKind::Blind;
        v_bot_blind.start_layer = Layer::In3;
        v_bot_blind.end_layer = Layer::Bottom;
        assert_eq!(v_bot_blind.span_range(6), (4, 6));
        assert!(!v_top_micro.spans_overlap(&v_bot_blind, 6));
        assert!(!v_top_micro.dielectric_spans_overlap(&v_bot_blind, 6));
        assert!(v_thru.spans_overlap(&v_bot_blind, 6));
        assert!(v_thru.dielectric_spans_overlap(&v_bot_blind, 6));

        // Shared kicad_ref_map
        let mut st = BoardState::new();
        for r in ["U1", "J_USB", "J_USB1", "MH"] {
            Arc::make_mut(&mut st.components).insert(
                r.to_string(),
                Component {
                    refdes: r.to_string(),
                    footprint_name: "TEST".into(),
                    value: String::new(),
                    lcsc: None,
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
                    edge_datum_local: Pt::new(0, 0),
                    cpl_rot_offset_mdeg: 0,
                    cpl_xy_offset_nm: Pt::new(0, 0),
                    height_nm: None,
                    model3d: None,
                    courtyard: RectNm::new(0, 0, 0, 0),
                    body: RectNm::new(0, 0, 0, 0),
                    pads: Vec::new(),
                    pin_aliases: BTreeMap::new(),
                    nc_pads: BTreeSet::new(),
                    internal_groups: Vec::new(),
                    waived_checks: std::collections::BTreeSet::new(),
                    silk: Vec::new(),
                    courtyard_extra: Vec::new(),
                    thermal_vias: Vec::new(),
                },
            );
        }
        let kmap = kicad_ref_map(&st);
        assert_eq!(kmap["U1"], "U1");
        assert_eq!(kmap["J_USB1"], "J_USB1");
        assert_eq!(kmap["J_USB"], "J_USB2");
        assert_eq!(kmap["MH"], "MH1");
    }
}
