//! Explicit, reviewable mitre-plane planning for intersecting weld beads.
//!
//! This module does not perform OCCT splitting. It creates a deterministic
//! plane from caller-confirmed path tangents and a caller-selected bisector;
//! no joint direction, weld priority, or retained half-space is guessed.
use crate::WeldId;

#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub enum MitreBisector {
    /// Plane normal is parallel to tangent A + tangent B.
    Sum,
    /// Plane normal is parallel to tangent A - tangent B.
    Difference,
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlaneOrientation {
    Forward,
    Reverse,
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub enum RetainedHalfSpace {
    Positive,
    Negative,
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct WeldMitreRequest {
    pub weld_a: WeldId,
    pub weld_b: WeldId,
    /// Confirmed 3D junction point in millimetres.
    pub junction_point_mm: [f64; 3],
    /// Unit-independent, oriented path rays pointing away from the junction.
    pub tangent_a: [f64; 3],
    pub tangent_b: [f64; 3],
    /// Explicitly selected angle-bisector family; Sum and Difference are not interchangeable.
    pub bisector: MitreBisector,
    pub orientation: PlaneOrientation,
    /// Which side of the oriented plane each weld is intended to retain.
    pub retained_side: RetainedHalfSpace,
    pub linear_tolerance_mm: f64,
}

#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct WeldMitrePlane {
    pub weld_a: WeldId,
    pub weld_b: WeldId,
    pub point_mm: [f64; 3],
    /// Unit normal, oriented according to the explicit request.
    pub normal: [f64; 3],
    /// Plane equation: normal dot X = offset_mm.
    pub offset_mm: f64,
    pub bisector: MitreBisector,
    pub retained_side: RetainedHalfSpace,
    pub linear_tolerance_mm: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MitrePlanError {
    SameWeld,
    NonFiniteInput,
    InvalidTolerance,
    DegenerateTangent,
    ParallelOrAntiparallelTangents,
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn length(v: [f64; 3]) -> f64 { dot(v, v).sqrt() }

fn normalize(v: [f64; 3]) -> Result<[f64; 3], MitrePlanError> {
    let l = length(v);
    if !l.is_finite() || l <= 1.0e-10 {
        return Err(MitrePlanError::DegenerateTangent);
    }
    Ok([v[0] / l, v[1] / l, v[2] / l])
}

/// Prepare a candidate mitre plane. The caller must inspect/approve the
/// returned plane before any B-Rep is split. Tangents are oriented rays from
/// the junction, not arbitrary unoriented edge directions.
pub fn plan_weld_mitre(request: &WeldMitreRequest) -> Result<WeldMitrePlane, MitrePlanError> {
    if request.weld_a == request.weld_b {
        return Err(MitrePlanError::SameWeld);
    }
    if request.junction_point_mm.iter().chain(request.tangent_a.iter()).chain(request.tangent_b.iter()).any(|v| !v.is_finite()) {
        return Err(MitrePlanError::NonFiniteInput);
    }
    if !request.linear_tolerance_mm.is_finite() || request.linear_tolerance_mm <= 0.0 {
        return Err(MitrePlanError::InvalidTolerance);
    }
    let a = normalize(request.tangent_a)?;
    let b = normalize(request.tangent_b)?;
    let raw = match request.bisector {
        MitreBisector::Sum => [a[0] + b[0], a[1] + b[1], a[2] + b[2]],
        MitreBisector::Difference => [a[0] - b[0], a[1] - b[1], a[2] - b[2]],
    };
    let mut normal = normalize(raw).map_err(|_| MitrePlanError::ParallelOrAntiparallelTangents)?;
    if request.orientation == PlaneOrientation::Reverse {
        normal = [-normal[0], -normal[1], -normal[2]];
    }
    let offset_mm = dot(normal, request.junction_point_mm);
    if !offset_mm.is_finite() {
        return Err(MitrePlanError::NonFiniteInput);
    }
    Ok(WeldMitrePlane {
        weld_a: request.weld_a.clone(),
        weld_b: request.weld_b.clone(),
        point_mm: request.junction_point_mm,
        normal,
        offset_mm,
        bisector: request.bisector,
        retained_side: request.retained_side,
        linear_tolerance_mm: request.linear_tolerance_mm,
    })
}

impl WeldMitrePlane {
    /// Signed distance in millimetres; positive values lie along the plane normal.
    pub fn signed_distance_mm(&self, point_mm: [f64; 3]) -> Option<f64> {
        if point_mm.iter().any(|v| !v.is_finite()) { return None; }
        let value = dot(self.normal, point_mm) - self.offset_mm;
        value.is_finite().then_some(value)
    }

    /// Classify a point against the requested retained half-space. Points on
    /// the plane within tolerance are Boundary and must not be silently assigned.
    pub fn classify_point(&self, point_mm: [f64; 3]) -> Option<MitrePointSide> {
        let distance = self.signed_distance_mm(point_mm)?;
        if distance.abs() <= self.linear_tolerance_mm {
            Some(MitrePointSide::Boundary)
        } else {
            let positive = distance > 0.0;
            let retained = match self.retained_side {
                RetainedHalfSpace::Positive => positive,
                RetainedHalfSpace::Negative => !positive,
            };
            Some(if retained { MitrePointSide::Retained } else { MitrePointSide::Discarded })
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MitrePointSide { Retained, Discarded, Boundary }

#[cfg(test)]
mod tests {
    use super::*;

    fn request(bisector: MitreBisector) -> WeldMitreRequest {
        WeldMitreRequest {
            weld_a: WeldId("W-A".into()),
            weld_b: WeldId("W-B".into()),
            junction_point_mm: [10.0, 20.0, 0.0],
            tangent_a: [1.0, 0.0, 0.0],
            tangent_b: [0.0, 1.0, 0.0],
            bisector,
            orientation: PlaneOrientation::Forward,
            retained_side: RetainedHalfSpace::Positive,
            linear_tolerance_mm: 0.01,
        }
    }

    #[test]
    fn creates_explicit_difference_bisector_plane_through_junction() {
        let plane = plan_weld_mitre(&request(MitreBisector::Difference)).unwrap();
        assert!((length(plane.normal) - 1.0).abs() < 1.0e-12);
        assert!((plane.signed_distance_mm([10.0, 20.0, 0.0]).unwrap()).abs() < 1.0e-12);
        assert!((plane.normal[0] - std::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-12);
        assert!((plane.normal[1] + std::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-12);
    }

    #[test]
    fn point_classification_keeps_boundary_explicit() {
        let plane = plan_weld_mitre(&request(MitreBisector::Difference)).unwrap();
        assert_eq!(plane.classify_point([10.0, 20.0, 0.0]), Some(MitrePointSide::Boundary));
        assert_eq!(plane.classify_point([11.0, 20.0, 0.0]), Some(MitrePointSide::Retained));
        assert_eq!(plane.classify_point([9.0, 20.0, 0.0]), Some(MitrePointSide::Discarded));
    }

    #[test]
    fn orientation_reverses_plane_normal_without_moving_plane() {
        let mut req = request(MitreBisector::Difference);
        let forward = plan_weld_mitre(&req).unwrap();
        req.orientation = PlaneOrientation::Reverse;
        let reverse = plan_weld_mitre(&req).unwrap();
        assert!((dot(forward.normal, reverse.normal) + 1.0).abs() < 1.0e-12);
        assert!((forward.offset_mm + reverse.offset_mm).abs() < 1.0e-12);
    }

    #[test]
    fn rejects_same_weld_and_degenerate_bisector() {
        let mut req = request(MitreBisector::Difference);
        req.weld_b = req.weld_a.clone();
        assert_eq!(plan_weld_mitre(&req).err(), Some(MitrePlanError::SameWeld));
        let mut req = request(MitreBisector::Sum);
        req.tangent_b = [-1.0, 0.0, 0.0];
        assert_eq!(plan_weld_mitre(&req).err(), Some(MitrePlanError::ParallelOrAntiparallelTangents));
    }
}
