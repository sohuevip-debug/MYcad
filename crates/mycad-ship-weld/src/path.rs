//! Weld centreline preparation and intermittent-weld path generation.
use crate::WeldPath;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeldPathError {
    InvalidTolerance,
    InvalidSpacing,
    InvalidIntermittentParameters,
    DegeneratePath,
}

impl WeldPath {
    /// Remove duplicate/consecutive near-coincident samples without changing path order.
    pub fn normalized(&self, tolerance_mm: f64) -> Result<Self, WeldPathError> {
        if !tolerance_mm.is_finite() || tolerance_mm < 0.0 {
            return Err(WeldPathError::InvalidTolerance);
        }
        if self.points_mm.iter().flatten().any(|v| !v.is_finite()) {
            return Err(WeldPathError::DegeneratePath);
        }
        let mut points: Vec<[f64; 3]> = Vec::with_capacity(self.points_mm.len());
        for point in &self.points_mm {
            if points.last().is_none_or(|last| distance(*last, *point) > tolerance_mm) {
                points.push(*point);
            }
        }
        if self.closed && points.len() > 1 && distance(points[0], *points.last().unwrap()) <= tolerance_mm {
            points.pop();
        }
        if points.len() < 2 || polyline_length(&points, self.closed) <= tolerance_mm {
            return Err(WeldPathError::DegeneratePath);
        }
        Ok(Self { points_mm: points, closed: self.closed })
    }

    /// Return an evenly sampled path. Closed paths include the closing segment but
    /// do not duplicate the first point at the end.
    pub fn resample(&self, max_spacing_mm: f64) -> Result<Self, WeldPathError> {
        if !max_spacing_mm.is_finite() || max_spacing_mm <= 0.0 {
            return Err(WeldPathError::InvalidSpacing);
        }
        let clean = self.normalized(1.0e-9)?;
        let mut output = Vec::new();
        let segment_count = if clean.closed { clean.points_mm.len() } else { clean.points_mm.len() - 1 };
        for i in 0..segment_count {
            let a = clean.points_mm[i];
            let b = clean.points_mm[(i + 1) % clean.points_mm.len()];
            let length = distance(a, b);
            let steps = (length / max_spacing_mm).ceil().max(1.0) as usize;
            for step in 0..steps {
                let t = step as f64 / steps as f64;
                output.push(lerp(a, b, t));
            }
        }
        if !clean.closed {
            output.push(*clean.points_mm.last().unwrap());
        }
        Ok(Self { points_mm: output, closed: clean.closed })
    }

    pub fn reversed(&self) -> Self {
        let mut points_mm = self.points_mm.clone();
        points_mm.reverse();
        Self { points_mm, closed: self.closed }
    }

    /// Split a continuous centreline into intermittent weld beads using ISO-style
    /// length/pitch data. Pitch is measured start-to-start along the centreline.
    pub fn intermittent_segments(
        &self,
        segment_length_mm: f64,
        pitch_mm: f64,
    ) -> Result<Vec<Self>, WeldPathError> {
        if !segment_length_mm.is_finite() || !pitch_mm.is_finite()
            || segment_length_mm <= 0.0 || pitch_mm < segment_length_mm {
            return Err(WeldPathError::InvalidIntermittentParameters);
        }
        let clean = self.normalized(1.0e-9)?;
        if clean.closed {
            return Err(WeldPathError::InvalidIntermittentParameters);
        }
        let total = clean.polyline_length_mm();
        if total <= 1.0e-9 { return Err(WeldPathError::DegeneratePath); }
        let mut result = Vec::new();
        let mut start = 0.0;
        while start < total - 1.0e-9 {
            let end = (start + segment_length_mm).min(total);
            let points = extract_interval(&clean.points_mm, start, end);
            if points.len() >= 2 {
                result.push(Self { points_mm: points, closed: false });
            }
            start += pitch_mm;
        }
        Ok(result)
    }
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((b[0]-a[0]).powi(2) + (b[1]-a[1]).powi(2) + (b[2]-a[2]).powi(2)).sqrt()
}
fn lerp(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    [a[0]+(b[0]-a[0])*t, a[1]+(b[1]-a[1])*t, a[2]+(b[2]-a[2])*t]
}
fn polyline_length(points: &[[f64; 3]], closed: bool) -> f64 {
    let length: f64 = points.windows(2).map(|p| distance(p[0],p[1])).sum();
    if closed && points.len()>2 { length + distance(*points.last().unwrap(), points[0]) } else { length }
}
fn point_at(points: &[[f64; 3]], distance_along: f64) -> [f64; 3] {
    let mut remaining = distance_along.max(0.0);
    for pair in points.windows(2) {
        let length = distance(pair[0],pair[1]);
        if remaining <= length { return lerp(pair[0],pair[1], if length <= 1.0e-12 {0.0} else {remaining/length}); }
        remaining -= length;
    }
    *points.last().unwrap()
}
fn extract_interval(points: &[[f64; 3]], start: f64, end: f64) -> Vec<[f64; 3]> {
    let mut result = vec![point_at(points,start)];
    let mut walked = 0.0;
    for pair in points.windows(2) {
        walked += distance(pair[0],pair[1]);
        if walked > start + 1.0e-9 && walked < end - 1.0e-9 { result.push(pair[1]); }
    }
    let last = point_at(points,end);
    if result.last().is_none_or(|p| distance(*p,last)>1.0e-9) { result.push(last); }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    fn path() -> WeldPath {
        WeldPath { points_mm: vec![[0.0,0.0,0.0],[0.0,0.0,0.0],[100.0,0.0,0.0]], closed:false }
    }
    #[test] fn removes_duplicate_samples() { assert_eq!(path().normalized(1e-6).unwrap().points_mm.len(),2); }
    #[test] fn resamples_long_segments() {
        let p=path().resample(25.0).unwrap();
        assert_eq!(p.points_mm.len(),5);
        assert!((p.polyline_length_mm()-100.0).abs()<1e-8);
    }
    #[test] fn intermittent_segments_follow_pitch() {
        let segments=path().intermittent_segments(20.0,30.0).unwrap();
        assert_eq!(segments.len(),4);
        assert!((segments[0].points_mm[0][0]-0.0).abs()<1e-8);
        assert!((segments[1].points_mm[0][0]-30.0).abs()<1e-8);
        assert!((segments[3].polyline_length_mm()-10.0).abs()<1e-8);
    }
    #[test]
    fn intermittent_plan_records_short_final_segment_and_stationing() {
        let plan = path().intermittent_segment_plan(
            30.0, 40.0, IntermittentEndPolicy::AllowShortFinalSegment,
        ).unwrap();
        assert_eq!(plan.segments.len(), 3);
        assert_eq!(plan.segments[0].index, 0);
        assert!((plan.segments[1].start_distance_mm - 40.0).abs() < 1.0e-8);
        assert!(plan.segments[2].is_short_final_segment);
        assert!((plan.segments[2].path.polyline_length_mm() - 20.0).abs() < 1.0e-8);
        assert!((plan.trailing_unwelded_length_mm).abs() < 1.0e-8);
    }

    #[test]
    fn intermittent_plan_can_omit_short_final_segment_explicitly() {
        let plan = path().intermittent_segment_plan(
            30.0, 40.0, IntermittentEndPolicy::FullSegmentsOnly,
        ).unwrap();
        assert_eq!(plan.segments.len(), 2);
        assert!(!plan.segments.iter().any(|segment| segment.is_short_final_segment));
        assert!((plan.trailing_unwelded_length_mm - 30.0).abs() < 1.0e-8);
    }

    #[test] fn rejects_pitch_smaller_than_bead() {
        assert_eq!(path().intermittent_segments(30.0,20.0),Err(WeldPathError::InvalidIntermittentParameters));
    }
}
