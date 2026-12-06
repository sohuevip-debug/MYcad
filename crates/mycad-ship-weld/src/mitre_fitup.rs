//! Measured fit-up evidence for two actual mitre end faces.
//!
//! The OCCT adapter must provide corresponding points sampled from the
//! trimmed B-Rep end faces. This module validates and aggregates those pairs;
//! it does not discover closest-point correspondences by itself.

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MitreFitupSample {
    pub point_a_mm: [f64; 3],
    pub point_b_mm: [f64; 3],
    /// Unit direction from face A toward face B, in world coordinates.
    pub a_to_b_direction: [f64; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MitreFitupConfig {
    pub maximum_absolute_normal_gap_mm: f64,
    pub maximum_lateral_offset_mm: f64,
    pub maximum_normal_gap_spread_mm: f64,
    pub minimum_samples: usize,
}

impl Default for MitreFitupConfig {
    fn default() -> Self {
        Self {
            maximum_absolute_normal_gap_mm: 0.5,
            maximum_lateral_offset_mm: 0.25,
            maximum_normal_gap_spread_mm: 0.25,
            minimum_samples: 3,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MitreFitupStatus {
    WithinConfiguredLimits,
    RequiresReview,
}

#[derive(Clone, Debug, PartialEq)]
pub struct MitreFitupMeasurement {
    pub sample_count: usize,
    /// Positive means clearance; negative means overlap along A-to-B.
    pub minimum_signed_normal_gap_mm: f64,
    pub maximum_signed_normal_gap_mm: f64,
    pub mean_signed_normal_gap_mm: f64,
    pub maximum_absolute_normal_gap_mm: f64,
    pub maximum_lateral_offset_mm: f64,
    pub normal_gap_spread_mm: f64,
    pub status: MitreFitupStatus,
    pub reasons: Vec<&'static str>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MitreFitupError {
    TooFewSamples,
    InvalidTolerance,
    NonFinitePoint,
    InvalidDirection,
}

/// Aggregate corresponding points sampled from two already-trimmed mitre
/// end faces. Positive normal gap is clearance; negative is overlap.
/// A fit-up within configured limits is not a weld-code or strength approval.
pub fn measure_mitre_fitup(
    samples: &[MitreFitupSample],
    config: MitreFitupConfig,
) -> Result<MitreFitupMeasurement, MitreFitupError> {
    if config.minimum_samples == 0 || samples.len() < config.minimum_samples {
        return Err(MitreFitupError::TooFewSamples);
    }
    if !config.maximum_absolute_normal_gap_mm.is_finite()
        || config.maximum_absolute_normal_gap_mm < 0.0
        || !config.maximum_lateral_offset_mm.is_finite()
        || config.maximum_lateral_offset_mm < 0.0
        || !config.maximum_normal_gap_spread_mm.is_finite()
        || config.maximum_normal_gap_spread_mm < 0.0
    {
        return Err(MitreFitupError::InvalidTolerance);
    }

    let mut gaps = Vec::with_capacity(samples.len());
    let mut maximum_lateral: f64 = 0.0;
    for sample in samples {
        let a = sample.point_a_mm;
        let b = sample.point_b_mm;
        let n = sample.a_to_b_direction;
        if a.iter().chain(b.iter()).chain(n.iter()).any(|v| !v.is_finite()) {
            return Err(MitreFitupError::NonFinitePoint);
        }
        let n_len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if (n_len - 1.0).abs() > 1.0e-6 {
            return Err(MitreFitupError::InvalidDirection);
        }
        let delta = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let signed_gap = delta[0] * n[0] + delta[1] * n[1] + delta[2] * n[2];
        let lateral_sq = (delta[0] - signed_gap * n[0]).powi(2)
            + (delta[1] - signed_gap * n[1]).powi(2)
            + (delta[2] - signed_gap * n[2]).powi(2);
        let lateral = lateral_sq.sqrt();
        if !signed_gap.is_finite() || !lateral.is_finite() {
            return Err(MitreFitupError::NonFinitePoint);
        }
        gaps.push(signed_gap);
        maximum_lateral = maximum_lateral.max(lateral);
    }

    let minimum = gaps.iter().copied().fold(f64::INFINITY, f64::min);
    let maximum = gaps.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let mean = gaps.iter().sum::<f64>() / gaps.len() as f64;
    let max_abs = gaps.iter().map(|gap| gap.abs()).fold(0.0, f64::max);
    let spread = maximum - minimum;
    let mut reasons = Vec::new();
    if max_abs > config.maximum_absolute_normal_gap_mm {
        reasons.push("normal_gap_exceeds_limit");
    }
    if maximum_lateral > config.maximum_lateral_offset_mm {
        reasons.push("lateral_offset_exceeds_limit");
    }
    if spread > config.maximum_normal_gap_spread_mm {
        reasons.push("normal_gap_spread_exceeds_limit");
    }
    let status = if reasons.is_empty() {
        MitreFitupStatus::WithinConfiguredLimits
    } else {
        MitreFitupStatus::RequiresReview
    };
    Ok(MitreFitupMeasurement {
        sample_count: gaps.len(),
        minimum_signed_normal_gap_mm: minimum,
        maximum_signed_normal_gap_mm: maximum,
        mean_signed_normal_gap_mm: mean,
        maximum_absolute_normal_gap_mm: max_abs,
        maximum_lateral_offset_mm: maximum_lateral,
        normal_gap_spread_mm: spread,
        status,
        reasons,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(a: [f64; 3], b: [f64; 3]) -> MitreFitupSample {
        MitreFitupSample { point_a_mm: a, point_b_mm: b, a_to_b_direction: [1.0, 0.0, 0.0] }
    }

    #[test]
    fn measures_positive_clearance_and_negative_overlap() {
        let samples = [
            sample([0.0, 0.0, 0.0], [0.2, 0.0, 0.0]),
            sample([0.0, 1.0, 0.0], [-0.1, 1.0, 0.0]),
            sample([0.0, 2.0, 0.0], [0.1, 2.0, 0.0]),
        ];
        let result = measure_mitre_fitup(&samples, MitreFitupConfig { maximum_normal_gap_spread_mm: 0.5, ..MitreFitupConfig::default() }).unwrap();
        assert!((result.minimum_signed_normal_gap_mm + 0.1).abs() < 1.0e-9);
        assert!((result.maximum_signed_normal_gap_mm - 0.2).abs() < 1.0e-9);
        assert_eq!(result.status, MitreFitupStatus::WithinConfiguredLimits);
    }

    #[test]
    fn detects_lateral_offset_independently_of_normal_gap() {
        let samples = [
            sample([0.0, 0.0, 0.0], [0.1, 0.0, 0.0]),
            sample([0.0, 1.0, 0.0], [0.1, 1.4, 0.0]),
            sample([0.0, 2.0, 0.0], [0.1, 2.0, 0.0]),
        ];
        let result = measure_mitre_fitup(&samples, MitreFitupConfig::default()).unwrap();
        assert_eq!(result.status, MitreFitupStatus::RequiresReview);
        assert!(result.reasons.contains(&"lateral_offset_exceeds_limit"));
    }

    #[test]
    fn rejects_non_unit_correspondence_direction() {
        let samples = [
            MitreFitupSample { point_a_mm: [0.0; 3], point_b_mm: [0.1, 0.0, 0.0], a_to_b_direction: [2.0, 0.0, 0.0] },
        ];
        let config = MitreFitupConfig { minimum_samples: 1, ..MitreFitupConfig::default() };
        assert_eq!(measure_mitre_fitup(&samples, config).err(), Some(MitreFitupError::InvalidDirection));
    }
}
