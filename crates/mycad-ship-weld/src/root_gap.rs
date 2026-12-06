//! Explicit root-gap measurement aggregation and compensation planning.
//!
//! This module consumes paired B-Rep surface samples produced by a geometry
//! adapter. It does not infer correspondences, move parent members, or create
//! filler geometry. A compensation plan is engineering data for review only.
use crate::WeldId;

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct RootGapSample {
    /// Point on member A, in millimetres.
    pub point_a_mm: [f64; 3],
    /// Corresponding point on member B, in millimetres.
    pub point_b_mm: [f64; 3],
    /// Unit direction from A toward B at this sample.
    pub direction_a_to_b: [f64; 3],
    /// Signed gap measured along direction_a_to_b; positive means separation.
    pub signed_gap_mm: f64,
    /// Distance between the paired points; retained for consistency auditing.
    pub point_distance_mm: f64,
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct RootGapMeasurement {
    pub weld_id: WeldId,
    pub member_a_key: String,
    pub member_b_key: String,
    pub samples: Vec<RootGapSample>,
    pub minimum_gap_mm: f64,
    pub maximum_gap_mm: f64,
    pub mean_gap_mm: f64,
    pub max_pair_consistency_error_mm: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RootGapMeasurementConfig {
    pub minimum_samples: usize,
    pub max_pair_consistency_error_mm: f64,
    pub max_gap_spread_mm: f64,
}

impl Default for RootGapMeasurementConfig {
    fn default() -> Self {
        Self {
            minimum_samples: 3,
            max_pair_consistency_error_mm: 0.05,
            max_gap_spread_mm: 0.5,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RootGapError {
    EmptyIdentity,
    InsufficientSamples,
    NonFiniteSample,
    InvalidDirection,
    NegativeSeparation,
    PairDistanceMismatch,
    ExcessiveGapVariation,
    InvalidConfig,
    InvalidTargetGap,
    InvalidAllowance,
    CompensationOutsideAllowance,
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn norm(v: [f64; 3]) -> f64 { dot(v, v).sqrt() }

/// Aggregate already-corresponded B-Rep surface samples. The adapter must
/// ensure that every pair belongs to the same local root-gap region.
pub fn measure_root_gap(
    weld_id: WeldId,
    member_a_key: &str,
    member_b_key: &str,
    samples: Vec<RootGapSample>,
    config: RootGapMeasurementConfig,
) -> Result<RootGapMeasurement, RootGapError> {
    if member_a_key.trim().is_empty() || member_b_key.trim().is_empty() || member_a_key == member_b_key {
        return Err(RootGapError::EmptyIdentity);
    }
    if config.minimum_samples < 2
        || !config.max_pair_consistency_error_mm.is_finite()
        || config.max_pair_consistency_error_mm <= 0.0
        || !config.max_gap_spread_mm.is_finite()
        || config.max_gap_spread_mm <= 0.0
    {
        return Err(RootGapError::InvalidConfig);
    }
    if samples.len() < config.minimum_samples {
        return Err(RootGapError::InsufficientSamples);
    }
    let mut gaps = Vec::with_capacity(samples.len());
    let mut max_consistency: f64 = 0.0;
    for sample in &samples {
        if sample.point_a_mm.iter().chain(sample.point_b_mm.iter())
            .chain(sample.direction_a_to_b.iter())
            .any(|v| !v.is_finite())
            || !sample.signed_gap_mm.is_finite()
            || !sample.point_distance_mm.is_finite()
        {
            return Err(RootGapError::NonFiniteSample);
        }
        let direction_length = norm(sample.direction_a_to_b);
        if (direction_length - 1.0).abs() > 1.0e-4 {
            return Err(RootGapError::InvalidDirection);
        }
        if sample.signed_gap_mm < 0.0 || sample.point_distance_mm < 0.0 {
            return Err(RootGapError::NegativeSeparation);
        }
        let delta = [
            sample.point_b_mm[0] - sample.point_a_mm[0],
            sample.point_b_mm[1] - sample.point_a_mm[1],
            sample.point_b_mm[2] - sample.point_a_mm[2],
        ];
        let projected = dot(delta, sample.direction_a_to_b);
        let lateral = [
            delta[0] - sample.direction_a_to_b[0] * projected,
            delta[1] - sample.direction_a_to_b[1] * projected,
            delta[2] - sample.direction_a_to_b[2] * projected,
        ];
        let consistency = (projected - sample.signed_gap_mm).abs()
            .max((norm(delta) - sample.point_distance_mm).abs())
            .max(norm(lateral));
        if !consistency.is_finite() {
            return Err(RootGapError::NonFiniteSample);
        }
        max_consistency = max_consistency.max(consistency);
        gaps.push(sample.signed_gap_mm);
    }
    if max_consistency > config.max_pair_consistency_error_mm {
        return Err(RootGapError::PairDistanceMismatch);
    }
    let minimum_gap_mm = gaps.iter().copied().fold(f64::INFINITY, f64::min);
    let maximum_gap_mm = gaps.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if maximum_gap_mm - minimum_gap_mm > config.max_gap_spread_mm {
        return Err(RootGapError::ExcessiveGapVariation);
    }
    let mean_gap_mm = gaps.iter().sum::<f64>() / gaps.len() as f64;
    Ok(RootGapMeasurement {
        weld_id,
        member_a_key: member_a_key.into(),
        member_b_key: member_b_key.into(),
        samples,
        minimum_gap_mm,
        maximum_gap_mm,
        mean_gap_mm,
        max_pair_consistency_error_mm: max_consistency,
    })
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub enum RootGapCompensationMode {
    /// Report required adjustment only; no bead or member geometry is changed.
    ReviewOnly,
    /// Explicitly permit a future bead-root extension within the allowance.
    BeadRootExtension,
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct RootGapCompensationRequest {
    pub target_gap_mm: f64,
    pub maximum_compensation_mm: f64,
    pub mode: RootGapCompensationMode,
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct RootGapCompensationPlan {
    pub weld_id: WeldId,
    pub measured_mean_gap_mm: f64,
    pub target_gap_mm: f64,
    /// Positive means close the measured gap; negative means open it.
    pub required_adjustment_mm: f64,
    pub maximum_compensation_mm: f64,
    pub mode: RootGapCompensationMode,
    /// Always false: this module only creates a reviewed plan.
    pub geometry_modified: bool,
}

/// Plan the difference between measured and target root gap. No implicit
/// filling is performed; negative adjustments are preserved as negative data.
pub fn plan_root_gap_compensation(
    measurement: &RootGapMeasurement,
    request: &RootGapCompensationRequest,
) -> Result<RootGapCompensationPlan, RootGapError> {
    if !request.target_gap_mm.is_finite() || request.target_gap_mm < 0.0 {
        return Err(RootGapError::InvalidTargetGap);
    }
    if !request.maximum_compensation_mm.is_finite() || request.maximum_compensation_mm < 0.0 {
        return Err(RootGapError::InvalidAllowance);
    }
    if !measurement.mean_gap_mm.is_finite() || measurement.mean_gap_mm < 0.0 {
        return Err(RootGapError::NonFiniteSample);
    }
    let required_adjustment_mm = measurement.mean_gap_mm - request.target_gap_mm;
    if required_adjustment_mm.abs() > request.maximum_compensation_mm {
        return Err(RootGapError::CompensationOutsideAllowance);
    }
    Ok(RootGapCompensationPlan {
        weld_id: measurement.weld_id.clone(),
        measured_mean_gap_mm: measurement.mean_gap_mm,
        target_gap_mm: request.target_gap_mm,
        required_adjustment_mm,
        maximum_compensation_mm: request.maximum_compensation_mm,
        mode: request.mode,
        geometry_modified: false,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn samples(gap: f64) -> Vec<RootGapSample> {
        (0..3).map(|i| RootGapSample {
            point_a_mm: [i as f64, 0.0, 0.0],
            point_b_mm: [i as f64, gap, 0.0],
            direction_a_to_b: [0.0, 1.0, 0.0],
            signed_gap_mm: gap,
            point_distance_mm: gap,
        }).collect()
    }

    fn measured() -> RootGapMeasurement {
        measure_root_gap(
            WeldId("W-01".into()), "member-A", "member-B", samples(2.0),
            RootGapMeasurementConfig::default(),
        ).unwrap()
    }

    #[test]
    fn measures_consistent_root_gap_samples() {
        let result = measured();
        assert!((result.minimum_gap_mm - 2.0).abs() < 1.0e-12);
        assert!((result.maximum_gap_mm - 2.0).abs() < 1.0e-12);
        assert!((result.mean_gap_mm - 2.0).abs() < 1.0e-12);
    }

    #[test]
    fn rejects_inconsistent_paired_surface_samples() {
        let mut data = samples(2.0);
        data[1].point_b_mm[1] = 2.2;
        assert_eq!(
            measure_root_gap(WeldId("W".into()), "A", "B", data, RootGapMeasurementConfig::default()).err(),
            Some(RootGapError::PairDistanceMismatch),
        );
    }

    #[test]
    fn rejects_pairs_with_excessive_lateral_offset() {
        let mut data = samples(2.0);
        data[1].point_b_mm = [1.0, 2.0, 0.2];
        data[1].point_distance_mm = (4.04_f64).sqrt();
        assert_eq!(
            measure_root_gap(WeldId("W".into()), "A", "B", data, RootGapMeasurementConfig::default()).err(),
            Some(RootGapError::PairDistanceMismatch),
        );
    }

    #[test]
    fn rejects_unstable_gap_region() {
        let mut data = samples(2.0);
        data[2].point_b_mm[1] = 3.0;
        data[2].signed_gap_mm = 3.0;
        data[2].point_distance_mm = 3.0;
        assert_eq!(
            measure_root_gap(WeldId("W".into()), "A", "B", data, RootGapMeasurementConfig::default()).err(),
            Some(RootGapError::ExcessiveGapVariation),
        );
    }

    #[test]
    fn compensation_plan_is_data_only_and_within_allowance() {
        let plan = plan_root_gap_compensation(&measured(), &RootGapCompensationRequest {
            target_gap_mm: 1.0,
            maximum_compensation_mm: 1.5,
            mode: RootGapCompensationMode::ReviewOnly,
        }).unwrap();
        assert!((plan.required_adjustment_mm - 1.0).abs() < 1.0e-12);
        assert!(!plan.geometry_modified);
    }

    #[test]
    fn rejects_compensation_outside_allowance() {
        assert_eq!(
            plan_root_gap_compensation(&measured(), &RootGapCompensationRequest {
                target_gap_mm: 0.0,
                maximum_compensation_mm: 1.0,
                mode: RootGapCompensationMode::BeadRootExtension,
            }).err(),
            Some(RootGapError::CompensationOutsideAllowance),
        );
    }
}
