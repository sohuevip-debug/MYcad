//! Root-line continuity audit from paired samples extracted from actual
//! parent/weld B-Reps. This module aggregates geometric evidence; it does not
//! invent correspondences or infer acceptance from missing samples.
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RootContinuitySample {
    pub chainage_mm: f64,
    pub expected_root_point_mm: [f64; 3],
    /// None means the geometry adapter found no valid bead point.
    pub observed_bead_point_mm: Option<[f64; 3]>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RootContinuityConfig {
    pub maximum_root_deviation_mm: f64,
    pub maximum_uncovered_length_mm: f64,
    pub maximum_uncovered_fraction: f64,
    pub minimum_samples: usize,
}
impl Default for RootContinuityConfig {
    fn default() -> Self {
        Self { maximum_root_deviation_mm: 0.5, maximum_uncovered_length_mm: 1.0,
            maximum_uncovered_fraction: 0.01, minimum_samples: 3 }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum RootContinuityStatus { WithinConfiguredLimits, RequiresReview }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RootContinuityMeasurement {
    pub sample_count: usize,
    pub covered_sample_count: usize,
    pub uncovered_sample_count: usize,
    pub covered_fraction: f64,
    pub maximum_deviation_mm: f64,
    pub mean_deviation_mm: f64,
    pub maximum_uncovered_run_mm: f64,
    pub total_uncovered_length_mm: f64,
    pub status: RootContinuityStatus,
    pub reasons: Vec<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RootContinuityError {
    TooFewSamples, InvalidTolerance, NonFiniteChainage,
    NonMonotonicChainage, NonFinitePoint, InvalidPathLength,
}

/// Adjacent intervals are uncovered if either endpoint lacks a corresponding
/// bead point or either deviation exceeds tolerance. Unsampled path ends count
/// as uncovered. Samples must include the path endpoints for full coverage.
pub fn measure_root_continuity(
    samples: &[RootContinuitySample],
    total_path_length_mm: f64,
    config: RootContinuityConfig,
) -> Result<RootContinuityMeasurement, RootContinuityError> {
    if !total_path_length_mm.is_finite() || total_path_length_mm <= 0.0 {
        return Err(RootContinuityError::InvalidPathLength);
    }
    if samples.is_empty() {
        return Err(RootContinuityError::TooFewSamples);
    }
    // Validate the chainage domain before enforcing the sampling-density
    // requirement. Even a sparse sample set must not silently extend beyond
    // the physical weld path.
    for (index, sample) in samples.iter().enumerate() {
        if !sample.chainage_mm.is_finite() {
            return Err(RootContinuityError::NonFiniteChainage);
        }
        if index > 0 && sample.chainage_mm <= samples[index - 1].chainage_mm {
            return Err(RootContinuityError::NonMonotonicChainage);
        }
    }
    let first_chainage = samples[0].chainage_mm;
    let last_chainage = samples[samples.len() - 1].chainage_mm;
    if first_chainage < -1.0e-9
        || last_chainage > total_path_length_mm + 1.0e-9
        || last_chainage - first_chainage <= 0.0
        || last_chainage - first_chainage > total_path_length_mm * (1.0 + 1.0e-6)
    {
        return Err(RootContinuityError::InvalidPathLength);
    }
    if samples.len() < config.minimum_samples.max(2) {
        return Err(RootContinuityError::TooFewSamples);
    }
    if !config.maximum_root_deviation_mm.is_finite() || config.maximum_root_deviation_mm < 0.0
        || !config.maximum_uncovered_length_mm.is_finite() || config.maximum_uncovered_length_mm < 0.0
        || !config.maximum_uncovered_fraction.is_finite()
        || !(0.0..=1.0).contains(&config.maximum_uncovered_fraction) {
        return Err(RootContinuityError::InvalidTolerance);
    }
    let mut deviations = Vec::with_capacity(samples.len());
    let mut covered_sample_count = 0usize;
    let mut maximum_deviation_mm: f64 = 0.0;
    let mut deviation_sum = 0.0;
    for (index, sample) in samples.iter().enumerate() {
        if !sample.chainage_mm.is_finite() { return Err(RootContinuityError::NonFiniteChainage); }
        if sample.expected_root_point_mm.iter().any(|v| !v.is_finite()) {
            return Err(RootContinuityError::NonFinitePoint);
        }
        if index > 0 && sample.chainage_mm <= samples[index - 1].chainage_mm {
            return Err(RootContinuityError::NonMonotonicChainage);
        }
        let deviation = match sample.observed_bead_point_mm {
            Some(point) => {
                if point.iter().any(|v| !v.is_finite()) { return Err(RootContinuityError::NonFinitePoint); }
                let dx = point[0] - sample.expected_root_point_mm[0];
                let dy = point[1] - sample.expected_root_point_mm[1];
                let dz = point[2] - sample.expected_root_point_mm[2];
                let distance = (dx * dx + dy * dy + dz * dz).sqrt();
                if !distance.is_finite() { return Err(RootContinuityError::NonFinitePoint); }
                covered_sample_count += 1;
                maximum_deviation_mm = maximum_deviation_mm.max(distance);
                deviation_sum += distance;
                Some(distance)
            }
            None => None,
        };
        deviations.push(deviation);
    }
    let first = first_chainage;
    let last = last_chainage;
    let mut total_uncovered_length_mm = 0.0;
    let mut maximum_uncovered_run_mm: f64 = 0.0;
    let mut current_run = 0.0;
    for index in 0..samples.len() - 1 {
        let interval = samples[index + 1].chainage_mm - samples[index].chainage_mm;
        let covered = matches!(deviations[index], Some(d) if d <= config.maximum_root_deviation_mm)
            && matches!(deviations[index + 1], Some(d) if d <= config.maximum_root_deviation_mm);
        if covered {
            maximum_uncovered_run_mm = maximum_uncovered_run_mm.max(current_run);
            current_run = 0.0;
        } else {
            total_uncovered_length_mm += interval;
            current_run += interval;
        }
    }
    maximum_uncovered_run_mm = maximum_uncovered_run_mm.max(current_run);
    let leading = first.max(0.0);
    let trailing = (total_path_length_mm - last).max(0.0);
    total_uncovered_length_mm += leading + trailing;
    maximum_uncovered_run_mm = maximum_uncovered_run_mm.max(leading).max(trailing);
    let uncovered_fraction = (total_uncovered_length_mm / total_path_length_mm).clamp(0.0, 1.0);
    let covered_fraction = 1.0 - uncovered_fraction;
    let mean_deviation_mm = if covered_sample_count == 0 { 0.0 }
        else { deviation_sum / covered_sample_count as f64 };
    let mut reasons = Vec::new();
    if covered_sample_count != samples.len() { reasons.push("missing_bead_correspondence".to_owned()); }
    if maximum_deviation_mm > config.maximum_root_deviation_mm { reasons.push("root_deviation_exceeds_limit".to_owned()); }
    if total_uncovered_length_mm > config.maximum_uncovered_length_mm { reasons.push("uncovered_length_exceeds_limit".to_owned()); }
    if uncovered_fraction > config.maximum_uncovered_fraction { reasons.push("uncovered_fraction_exceeds_limit".to_owned()); }
    if leading > 0.0 || trailing > 0.0 { reasons.push("path_end_not_sampled".to_owned()); }
    Ok(RootContinuityMeasurement {
        sample_count: samples.len(), covered_sample_count,
        uncovered_sample_count: samples.len() - covered_sample_count,
        covered_fraction, maximum_deviation_mm, mean_deviation_mm,
        maximum_uncovered_run_mm, total_uncovered_length_mm,
        status: if reasons.is_empty() { RootContinuityStatus::WithinConfiguredLimits }
            else { RootContinuityStatus::RequiresReview },
        reasons,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample(chainage: f64, observed: bool) -> RootContinuitySample {
        RootContinuitySample {
            chainage_mm: chainage, expected_root_point_mm: [chainage, 0.0, 0.0],
            observed_bead_point_mm: observed.then_some([chainage, 0.0, 0.0]),
        }
    }
    #[test]
    fn continuous_root_line_passes_configured_sampling_limits() {
        let samples = [sample(0.0, true), sample(5.0, true), sample(10.0, true)];
        let result = measure_root_continuity(&samples, 10.0, RootContinuityConfig::default()).unwrap();
        assert_eq!(result.status, RootContinuityStatus::WithinConfiguredLimits);
        assert_eq!(result.covered_fraction, 1.0);
    }
    #[test]
    fn missing_middle_correspondence_is_reported_as_uncovered() {
        let samples = [sample(0.0, true), sample(5.0, false), sample(10.0, true)];
        let result = measure_root_continuity(&samples, 10.0, RootContinuityConfig::default()).unwrap();
        assert_eq!(result.status, RootContinuityStatus::RequiresReview);
        assert_eq!(result.total_uncovered_length_mm, 10.0);
        assert!(result.reasons.iter().any(|reason| reason == "missing_bead_correspondence"));
    }
    #[test]
    fn rejects_samples_that_extend_past_the_path_end() {
        let samples = vec![
            sample(0.5, true),
            sample(100.5, true),
        ];
        assert_eq!(
            measure_root_continuity(&samples, 100.0, RootContinuityConfig::default()).err(),
            Some(RootContinuityError::InvalidPathLength),
        );
    }

    #[test]
    fn root_deviation_is_not_hidden_by_mean() {
        let samples = [sample(0.0, true), RootContinuitySample {
            chainage_mm: 5.0, expected_root_point_mm: [5.0, 0.0, 0.0],
            observed_bead_point_mm: Some([5.0, 1.0, 0.0]),
        }, sample(10.0, true)];
        let result = measure_root_continuity(&samples, 10.0, RootContinuityConfig::default()).unwrap();
        assert_eq!(result.status, RootContinuityStatus::RequiresReview);
        assert!(result.reasons.iter().any(|reason| reason == "root_deviation_exceeds_limit"));
    }
}
