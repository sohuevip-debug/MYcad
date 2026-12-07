//! Kernel-neutral boundary-representation topology.
//!
//! This module stores analytic/NURBS descriptors and topological incidence.
//! It deliberately does not own OCCT objects or prescribe a serialized format.

use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct TopologyId(pub u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Orientation {
    Forward,
    Reversed,
    Internal,
    External,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point3(pub [f64; 3]);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Direction3(pub [f64; 3]);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParameterRange {
    pub start: f64,
    pub end: f64,
}

impl ParameterRange {
    pub fn is_valid(self) -> bool {
        self.start.is_finite() && self.end.is_finite() && self.start <= self.end
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct BRepTopology {
    pub vertices: Vec<BRepVertex>,
    pub edges: Vec<BRepEdge>,
    pub wires: Vec<BRepWire>,
    pub loops: Vec<BRepLoop>,
    pub coedges: Vec<BRepCoedge>,
    pub faces: Vec<BRepFace>,
    pub shells: Vec<BRepShell>,
    pub solids: Vec<BRepSolid>,
    pub regions: Vec<BRepRegion>,
    pub bodies: Vec<BRepBody>,
    pub compounds: Vec<BRepCompound>,
}

impl BRepTopology {
    pub fn validate(&self) -> Result<(), Vec<TopologyError>> {
        let mut errors = Vec::new();
        let mut ids = BTreeSet::new();

        macro_rules! register_ids {
            ($items:expr) => {
                for item in $items {
                    if !ids.insert(item.id) {
                        errors.push(TopologyError::DuplicateId(item.id));
                    }
                }
            };
        }
        register_ids!(&self.vertices);
        register_ids!(&self.edges);
        register_ids!(&self.wires);
        register_ids!(&self.loops);
        register_ids!(&self.coedges);
        register_ids!(&self.faces);
        register_ids!(&self.shells);
        register_ids!(&self.solids);
        register_ids!(&self.regions);
        register_ids!(&self.bodies);
        register_ids!(&self.compounds);

        let vertex_ids: BTreeSet<_> = self.vertices.iter().map(|v| v.id).collect();
        let edge_ids: BTreeSet<_> = self.edges.iter().map(|e| e.id).collect();
        let wire_ids: BTreeSet<_> = self.wires.iter().map(|w| w.id).collect();
        let coedge_ids: BTreeSet<_> = self.coedges.iter().map(|item| item.id).collect();
        let face_ids: BTreeSet<_> = self.faces.iter().map(|f| f.id).collect();
        let shell_ids: BTreeSet<_> = self.shells.iter().map(|s| s.id).collect();
        let solid_ids: BTreeSet<_> = self.solids.iter().map(|s| s.id).collect();
        let region_ids: BTreeSet<_> = self.regions.iter().map(|r| r.id).collect();

        for vertex in &self.vertices {
            if !finite3(vertex.point.0) || !vertex.tolerance.is_finite() || vertex.tolerance < 0.0 {
                errors.push(TopologyError::InvalidVertex(vertex.id));
            }
        }
        for edge in &self.edges {
            if edge.vertices.len() > 2 || edge.vertices.iter().any(|id| !vertex_ids.contains(id))
                || !edge.range.is_valid()
                || !edge.tolerance.is_finite()
                || edge.tolerance < 0.0
                || !edge.curve.is_valid()
            {
                errors.push(TopologyError::InvalidEdge(edge.id));
            }
        }
        for wire in &self.wires {
            let edge_use_ids: Vec<_> = wire.edge_uses.iter().map(|use_| use_.edge).collect();
            let legacy_and_oriented_disagree = !wire.edges.is_empty()
                && !wire.edge_uses.is_empty()
                && wire.edges != edge_use_ids;
            if (wire.edges.is_empty() && wire.edge_uses.is_empty())
                || wire.edges.iter().any(|id| !edge_ids.contains(id))
                || wire.edge_uses.iter().any(|use_| !edge_ids.contains(&use_.edge))
                || legacy_and_oriented_disagree {
                errors.push(TopologyError::InvalidWire(wire.id));
            }
        }
        for coedge in &self.coedges {
            if !edge_ids.contains(&coedge.edge) || coedge.pcurve_indices.len() > 2 || (coedge.pcurve_indices.len() == 2 && coedge.pcurve_indices[0] == coedge.pcurve_indices[1]) || (coedge.orientation != Orientation::Forward && coedge.orientation != Orientation::Reversed) { errors.push(TopologyError::InvalidCoedge(coedge.id)); }
        }
        let mut owned_coedges = BTreeSet::new();
        for boundary_loop in &self.loops {
            let face = self.faces.iter().find(|face| face.id == boundary_loop.face);
            if face.is_none() || boundary_loop.coedges.is_empty() || boundary_loop.coedges.iter().any(|id| !coedge_ids.contains(id)) {
                errors.push(TopologyError::InvalidLoop(boundary_loop.id));
            } else if let Some(face) = face {
                for coedge_id in &boundary_loop.coedges {
                    if !owned_coedges.insert(*coedge_id) {
                        errors.push(TopologyError::InvalidLoop(boundary_loop.id));
                    }
                    if let Some(coedge) = self.coedges.iter().find(|item| item.id == *coedge_id) {
                        let pcurves_invalid = coedge.pcurve_indices.is_empty()
                            || coedge.pcurve_indices.iter().any(|index| face.edge_curves.get(*index as usize).map_or(true, |pcurve| pcurve.edge != coedge.edge))
                            || (coedge.pcurve_indices.len() == 2 && !face.u_periodic && !face.v_periodic);
                        if pcurves_invalid {
                            errors.push(TopologyError::InvalidLoop(boundary_loop.id));
                            break;
                        }
                    }
                }
                if boundary_loop.is_closed && boundary_loop.coedges.len() > 1 {
                    let mut discontinuous = false;
                    for index in 0..boundary_loop.coedges.len() {
                        let current_id = boundary_loop.coedges[index];
                        let next_id = boundary_loop.coedges[(index + 1) % boundary_loop.coedges.len()];
                        let current = self.coedges.iter().find(|item| item.id == current_id);
                        let next = self.coedges.iter().find(|item| item.id == next_id);
                        if let (Some(current), Some(next)) = (current, next) {
                            let current_edge = self.edges.iter().find(|edge| edge.id == current.edge);
                            let next_edge = self.edges.iter().find(|edge| edge.id == next.edge);
                            if let (Some(current_edge), Some(next_edge)) = (current_edge, next_edge) {
                                if current_edge.vertices.len() == 2 && next_edge.vertices.len() == 2 {
                                    let end_vertex = if current.orientation == Orientation::Reversed { current_edge.vertices[0] } else { current_edge.vertices[1] };
                                    let start_vertex = if next.orientation == Orientation::Reversed { next_edge.vertices[1] } else { next_edge.vertices[0] };
                                    if end_vertex != start_vertex { discontinuous = true; }
                                }
                            }
                        }
                    }
                    if discontinuous { errors.push(TopologyError::DiscontinuousLoop(boundary_loop.id)); }
                }
            }
        }
        if owned_coedges.len() != self.coedges.len() {
            for coedge in &self.coedges {
                if !owned_coedges.contains(&coedge.id) { errors.push(TopologyError::InvalidCoedge(coedge.id)); }
            }
        }
        for face in &self.faces {
            let unique_wires: BTreeSet<_> = face.wires.iter().copied().collect();
            if (face.wires.is_empty() && !self.loops.iter().any(|item| item.face == face.id))
                || unique_wires.len() != face.wires.len()
                || face.wires.iter().any(|id| !wire_ids.contains(id))
                || face.wire_roles.len() != face.wires.len()
                || face.edge_curves.iter().any(|use_| {
                    !edge_ids.contains(&use_.edge)
                        || !use_.range.is_valid()
                        || !use_.curve.is_valid()
                })
                || face.uv_bounds.is_some_and(|bounds| !bounds.is_valid())
                || !face.surface.is_valid()
                || !face.tolerance.is_finite()
                || face.tolerance < 0.0
            {
                errors.push(TopologyError::InvalidFace(face.id));
            }
        }
        for shell in &self.shells {
            let unique_faces: BTreeSet<_> = shell.faces.iter().copied().collect();
            if shell.faces.is_empty()
                || unique_faces.len() != shell.faces.len()
                || shell.faces.iter().any(|id| !face_ids.contains(id)) {
                errors.push(TopologyError::InvalidShell(shell.id));
            }
        }
        for solid in &self.solids {
            let unique_shells: BTreeSet<_> = solid.shells.iter().copied().collect();
            if solid.shells.is_empty()
                || unique_shells.len() != solid.shells.len()
                || solid.shells.iter().any(|id| !shell_ids.contains(id)) {
                errors.push(TopologyError::InvalidSolid(solid.id));
            }
        }
        let mut region_owner_counts = BTreeMap::<TopologyId, usize>::new();
        let mut body_shell_owner_counts = BTreeMap::<TopologyId, usize>::new();
        for body in &self.bodies {
            for id in &body.regions {
                *region_owner_counts.entry(*id).or_default() += 1;
            }
            for id in &body.shells {
                *body_shell_owner_counts.entry(*id).or_default() += 1;
            }
            let shape_valid = match body.kind {
                BRepBodyKind::Solid => !body.regions.is_empty() && body.shells.is_empty(),
                BRepBodyKind::Sheet => body.regions.is_empty() && !body.shells.is_empty(),
                BRepBodyKind::Mixed => !body.regions.is_empty() && !body.shells.is_empty(),
                BRepBodyKind::Unknown => !body.regions.is_empty() || !body.shells.is_empty(),
            };
            if !shape_valid
                || body.regions.iter().any(|id| !region_ids.contains(id))
                || body.shells.iter().any(|id| !shell_ids.contains(id))
                || body.regions.iter().any(|id| region_owner_counts.get(id).copied().unwrap_or(0) > 1)
                || body.shells.iter().any(|id| body_shell_owner_counts.get(id).copied().unwrap_or(0) > 1)
            {
                errors.push(TopologyError::InvalidBody(body.id));
            }
        }
        for region in &self.regions {
            if region_owner_counts.get(&region.id).copied().unwrap_or(0) != 1 {
                errors.push(TopologyError::InvalidRegion(region.id));
            }
        }
        let mut region_shell_owner_counts = BTreeMap::<TopologyId, usize>::new();
        for region in &self.regions {
            *region_shell_owner_counts.entry(region.outer_shell).or_default() += 1;
            for id in &region.void_shells {
                *region_shell_owner_counts.entry(*id).or_default() += 1;
            }
            let mut region_shells = BTreeSet::new();
            if !shell_ids.contains(&region.outer_shell)
                || self.shells.iter().find(|shell| shell.id == region.outer_shell).map_or(true, |shell| !shell.is_closed)
                || !region_shells.insert(region.outer_shell)
                || region.void_shells.iter().any(|id| !shell_ids.contains(id)
                    || self.shells.iter().find(|shell| shell.id == *id).map_or(true, |shell| !shell.is_closed)
                    || !region_shells.insert(*id))
            {
                errors.push(TopologyError::InvalidRegion(region.id));
            }
        }
        for (shell_id, owner_count) in &region_shell_owner_counts {
            if *owner_count != 1 || body_shell_owner_counts.contains_key(shell_id) {
                errors.push(TopologyError::InvalidRegion(
                    self.regions.iter().find(|region| region.outer_shell == *shell_id
                        || region.void_shells.contains(shell_id)).map_or(TopologyId(0), |region| region.id)
                ));
            }
        }
        for (shell_id, owner_count) in &body_shell_owner_counts {
            if *owner_count != 1 || region_shell_owner_counts.contains_key(shell_id) {
                errors.push(TopologyError::InvalidBody(
                    self.bodies.iter().find(|body| body.shells.contains(shell_id)).map_or(TopologyId(0), |body| body.id)
                ));
            }
        }
        for compound in &self.compounds {
            let unique_solids: BTreeSet<_> = compound.solids.iter().copied().collect();
            let unique_shells: BTreeSet<_> = compound.shells.iter().copied().collect();
            let unique_faces: BTreeSet<_> = compound.faces.iter().copied().collect();
            if unique_solids.len() != compound.solids.len()
                || unique_shells.len() != compound.shells.len()
                || unique_faces.len() != compound.faces.len()
                || compound.solids.iter().any(|id| !solid_ids.contains(id))
                || compound.shells.iter().any(|id| !shell_ids.contains(id))
                || compound.faces.iter().any(|id| !face_ids.contains(id))
            {
                errors.push(TopologyError::InvalidCompound(compound.id));
            }
        }

        if errors.is_empty() { Ok(()) } else { Err(errors) }
    }

    /// Returns unique edge/face incidences assembled from p-curves, explicit
    /// loops, and legacy wire references. The result is sorted by stable IDs.
    pub fn edge_face_uses(&self) -> Vec<EdgeFaceUse> {
        let mut uses = BTreeSet::new();
        for face in &self.faces {
            for edge_use in &face.edge_curves {
                uses.insert((edge_use.edge, face.id));
            }
            for wire_id in &face.wires {
                if let Some(wire) = self.wires.iter().find(|wire| wire.id == *wire_id) {
                    if wire.edge_uses.is_empty() {
                        for edge in &wire.edges {
                            uses.insert((*edge, face.id));
                        }
                    } else {
                        for edge_use in &wire.edge_uses {
                            uses.insert((edge_use.edge, face.id));
                        }
                    }
                }
            }
            for boundary_loop in self.loops.iter().filter(|item| item.face == face.id) {
                for coedge_id in &boundary_loop.coedges {
                    if let Some(coedge) = self.coedges.iter().find(|item| item.id == *coedge_id) {
                        uses.insert((coedge.edge, face.id));
                    }
                }
            }
        }
        uses.into_iter().map(|(edge, face)| EdgeFaceUse { edge, face }).collect()
    }

    /// Summarizes every edge's incident faces. Edges with no incident face are
    /// retained as isolated so importers can distinguish loose construction
    /// geometry from a boundary edge.
    pub fn edge_incidence(&self) -> Vec<EdgeIncidence> {
        let mut by_edge = BTreeMap::<TopologyId, BTreeSet<TopologyId>>::new();
        for edge in &self.edges { by_edge.entry(edge.id).or_default(); }
        for incidence in self.edge_face_uses() {
            by_edge.entry(incidence.edge).or_default().insert(incidence.face);
        }
        by_edge.into_iter().map(|(edge, faces)| {
            let faces: Vec<_> = faces.into_iter().collect();
            let classification = match faces.len() {
                0 => EdgeIncidenceKind::Isolated,
                1 => EdgeIncidenceKind::Boundary,
                2 => EdgeIncidenceKind::Manifold,
                _ => EdgeIncidenceKind::NonManifold,
            };
            EdgeIncidence { edge, faces, classification }
        }).collect()
    }

    /// Returns edge incidence for a shell only. The classification is based on
    /// distinct faces, not raw coedge count, so seam uses on one periodic face
    /// do not masquerade as a two-face manifold connection.
    pub fn shell_edge_incidence(&self, shell_id: TopologyId) -> Option<Vec<EdgeIncidence>> {
        let shell = self.shells.iter().find(|shell| shell.id == shell_id)?;
        let shell_faces: BTreeSet<_> = shell.faces.iter().copied().collect();
        let mut by_edge = BTreeMap::<TopologyId, BTreeSet<TopologyId>>::new();
        for incidence in self.edge_face_uses() {
            if shell_faces.contains(&incidence.face) {
                by_edge.entry(incidence.edge).or_default().insert(incidence.face);
            }
        }
        let mut result: Vec<_> = by_edge.into_iter().map(|(edge, faces)| {
            let faces: Vec<_> = faces.into_iter().collect();
            let classification = match faces.len() {
                0 => EdgeIncidenceKind::Isolated,
                1 => EdgeIncidenceKind::Boundary,
                2 => EdgeIncidenceKind::Manifold,
                _ => EdgeIncidenceKind::NonManifold,
            };
            EdgeIncidence { edge, faces, classification }
        }).collect();
        result.sort_by_key(|item| item.edge);
        Some(result)
    }

    /// Reports whether a shell's boundary representation uses every edge
    /// exactly twice. A periodic seam may contribute two uses from one face;
    /// therefore this check counts boundary uses, not distinct incident faces.
    ///
    /// Per face, explicit loops take precedence over legacy wires, which take
    /// precedence over the p-curve list. This avoids double-counting the same
    /// boundary when an importer preserves both legacy and explicit forms.
    pub fn shell_closure_report(&self, shell_id: TopologyId) -> Option<ShellClosureReport> {
        let shell = self.shells.iter().find(|shell| shell.id == shell_id)?;
        let shell_faces: BTreeSet<_> = shell.faces.iter().copied().collect();
        let mut counts = BTreeMap::<TopologyId, (usize, BTreeSet<TopologyId>)>::new();

        for face in self.faces.iter().filter(|face| shell_faces.contains(&face.id)) {
            let mut face_edges = Vec::<TopologyId>::new();
            let has_loops = self.loops.iter().any(|item| item.face == face.id);
            if has_loops {
                for boundary_loop in self.loops.iter().filter(|item| item.face == face.id) {
                    for coedge_id in &boundary_loop.coedges {
                        if let Some(coedge) = self.coedges.iter().find(|item| item.id == *coedge_id) {
                            face_edges.push(coedge.edge);
                        }
                    }
                }
            } else if !face.wires.is_empty() {
                for wire_id in &face.wires {
                    if let Some(wire) = self.wires.iter().find(|wire| wire.id == *wire_id) {
                        if wire.edge_uses.is_empty() {
                            face_edges.extend(wire.edges.iter().copied());
                        } else {
                            face_edges.extend(wire.edge_uses.iter().map(|use_| use_.edge));
                        }
                    }
                }
            } else {
                face_edges.extend(face.edge_curves.iter().map(|edge_use| edge_use.edge));
            }

            for edge_id in face_edges {
                let entry = counts.entry(edge_id).or_insert_with(|| (0, BTreeSet::new()));
                entry.0 += 1;
                entry.1.insert(face.id);
            }
        }

        let edges: Vec<_> = counts.into_iter().map(|(edge, (use_count, faces))| {
            let distinct_face_count = faces.len();
            let classification = match use_count {
                0 => ShellEdgeUseKind::Unused,
                1 => ShellEdgeUseKind::Open,
                2 if distinct_face_count == 1 => ShellEdgeUseKind::Seam,
                2 if distinct_face_count == 2 => ShellEdgeUseKind::Shared,
                2 => ShellEdgeUseKind::InvalidMultiplicity,
                _ => ShellEdgeUseKind::NonManifold,
            };
            ShellEdgeClosure { edge, use_count, faces: faces.into_iter().collect(), classification }
        }).collect();

        let open_edges: Vec<_> = edges.iter()
            .filter(|item| item.classification == ShellEdgeUseKind::Open)
            .map(|item| item.edge).collect();
        let non_manifold_edges: Vec<_> = edges.iter()
            .filter(|item| matches!(item.classification,
                ShellEdgeUseKind::NonManifold | ShellEdgeUseKind::InvalidMultiplicity))
            .map(|item| item.edge).collect();
        let has_boundary_data = !edges.is_empty();
        let closed_by_uses = has_boundary_data && open_edges.is_empty() && non_manifold_edges.is_empty();

        Some(ShellClosureReport {
            shell: shell_id,
            declared_closed: shell.is_closed,
            closed_by_uses,
            declaration_matches: shell.is_closed == closed_by_uses,
            open_edges,
            non_manifold_edges,
            edges,
        })
    }

    /// Checks traversal orientation across edges shared by two shell faces.
    /// Face orientation is composed with the local coedge/wire-use orientation.
    /// Legacy edge-only wires have no per-use direction and are reported as
    /// unknown rather than guessed.
    pub fn shell_orientation_report(&self, shell_id: TopologyId) -> Option<ShellOrientationReport> {
        let shell = self.shells.iter().find(|shell| shell.id == shell_id)?;
        let shell_faces: BTreeSet<_> = shell.faces.iter().copied().collect();
        let mut by_edge = BTreeMap::<TopologyId, Vec<ShellOrientedUse>>::new();

        for face in self.faces.iter().filter(|face| shell_faces.contains(&face.id)) {
            let mut uses = Vec::<(TopologyId, Option<Orientation>)>::new();
            if self.loops.iter().any(|item| item.face == face.id) {
                for boundary_loop in self.loops.iter().filter(|item| item.face == face.id) {
                    for coedge_id in &boundary_loop.coedges {
                        if let Some(coedge) = self.coedges.iter().find(|item| item.id == *coedge_id) {
                            uses.push((coedge.edge, Some(coedge.orientation)));
                        }
                    }
                }
            } else if !face.wires.is_empty() {
                for wire_id in &face.wires {
                    if let Some(wire) = self.wires.iter().find(|wire| wire.id == *wire_id) {
                        if wire.edge_uses.is_empty() {
                            uses.extend(wire.edges.iter().map(|edge| (*edge, None)));
                        } else {
                            uses.extend(wire.edge_uses.iter().map(|item| (item.edge, Some(item.orientation))));
                        }
                    }
                }
            } else {
                uses.extend(face.edge_curves.iter().map(|item| (item.edge, Some(item.orientation))));
            }

            for (edge, local_orientation) in uses {
                let effective = match (face.orientation, local_orientation) {
                    (Orientation::Forward, Some(Orientation::Forward))
                    | (Orientation::Reversed, Some(Orientation::Reversed)) => Some(Orientation::Forward),
                    (Orientation::Forward, Some(Orientation::Reversed))
                    | (Orientation::Reversed, Some(Orientation::Forward)) => Some(Orientation::Reversed),
                    _ => None,
                };
                by_edge.entry(edge).or_default().push(ShellOrientedUse {
                    face: face.id,
                    local_orientation,
                    effective_orientation: effective,
                });
            }
        }

        let edges: Vec<_> = by_edge.into_iter().map(|(edge, uses)| {
            let distinct_faces: BTreeSet<_> = uses.iter().map(|item| item.face).collect();
            let classification = if uses.len() == 2 && distinct_faces.len() == 2 {
                match (uses[0].effective_orientation, uses[1].effective_orientation) {
                    (Some(a), Some(b)) if a != b => ShellOrientationKind::Consistent,
                    (Some(_), Some(_)) => ShellOrientationKind::Conflict,
                    _ => ShellOrientationKind::Unknown,
                }
            } else if uses.len() == 2 && distinct_faces.len() == 1 {
                ShellOrientationKind::Seam
            } else if uses.len() == 1 {
                ShellOrientationKind::Boundary
            } else if uses.len() > 2 || distinct_faces.len() > 2 {
                ShellOrientationKind::NonManifold
            } else {
                ShellOrientationKind::Unknown
            };
            ShellEdgeOrientation { edge, uses, classification }
        }).collect();

        let conflicting_edges = edges.iter()
            .filter(|item| item.classification == ShellOrientationKind::Conflict)
            .map(|item| item.edge).collect();
        let unknown_edges = edges.iter()
            .filter(|item| item.classification == ShellOrientationKind::Unknown)
            .map(|item| item.edge).collect();

        Some(ShellOrientationReport { shell: shell_id, edges, conflicting_edges, unknown_edges })
    }

    /// Builds face adjacency from shared topological edges without storing a
    /// second, potentially stale copy of the incidence graph.
    pub fn face_adjacency(&self) -> Vec<FaceAdjacency> {
        let mut by_edge = BTreeMap::<TopologyId, Vec<TopologyId>>::new();
        for incidence in self.edge_face_uses() {
            let faces = by_edge.entry(incidence.edge).or_default();
            if !faces.contains(&incidence.face) {
                faces.push(incidence.face);
            }
        }
        let mut pairs = BTreeMap::<(TopologyId, TopologyId), Vec<TopologyId>>::new();
        for (edge, faces) in by_edge {
            for i in 0..faces.len() {
                for j in (i + 1)..faces.len() {
                    let (a, b) = if faces[i] < faces[j] { (faces[i], faces[j]) } else { (faces[j], faces[i]) };
                    pairs.entry((a, b)).or_default().push(edge);
                }
            }
        }
        pairs.into_iter().map(|((face_a, face_b), mut shared_edges)| {
            shared_edges.sort();
            FaceAdjacency { face_a, face_b, shared_edges }
        }).collect()
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct EdgeFaceUse {
    pub edge: TopologyId,
    pub face: TopologyId,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShellOrientationKind {
    Consistent,
    Conflict,
    Boundary,
    Seam,
    NonManifold,
    Unknown,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ShellOrientedUse {
    pub face: TopologyId,
    pub local_orientation: Option<Orientation>,
    pub effective_orientation: Option<Orientation>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ShellEdgeOrientation {
    pub edge: TopologyId,
    pub uses: Vec<ShellOrientedUse>,
    pub classification: ShellOrientationKind,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ShellOrientationReport {
    pub shell: TopologyId,
    pub edges: Vec<ShellEdgeOrientation>,
    pub conflicting_edges: Vec<TopologyId>,
    pub unknown_edges: Vec<TopologyId>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShellEdgeUseKind {
    Open,
    Seam,
    Shared,
    NonManifold,
    InvalidMultiplicity,
    Unused,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ShellEdgeClosure {
    pub edge: TopologyId,
    pub use_count: usize,
    pub faces: Vec<TopologyId>,
    pub classification: ShellEdgeUseKind,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ShellClosureReport {
    pub shell: TopologyId,
    pub declared_closed: bool,
    /// Derived from the available boundary-use representation, not a geometric
    /// watertightness proof. It does not test gaps, intersections, or normals.
    pub closed_by_uses: bool,
    pub declaration_matches: bool,
    pub open_edges: Vec<TopologyId>,
    pub non_manifold_edges: Vec<TopologyId>,
    pub edges: Vec<ShellEdgeClosure>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeIncidenceKind { Isolated, Boundary, Manifold, NonManifold }

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EdgeIncidence {
    pub edge: TopologyId,
    pub faces: Vec<TopologyId>,
    pub classification: EdgeIncidenceKind,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FaceAdjacency {
    pub face_a: TopologyId,
    pub face_b: TopologyId,
    pub shared_edges: Vec<TopologyId>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BRepVertex {
    pub id: TopologyId,
    pub point: Point3,
    pub tolerance: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BRepEdge {
    pub id: TopologyId,
    /// Zero, one, or two endpoint vertices (closed or degenerate edges may vary).
    pub vertices: Vec<TopologyId>,
    pub curve: CurveGeometry,
    pub range: ParameterRange,
    pub orientation: Orientation,
    pub tolerance: f64,
    pub is_closed: bool,
}

/// Oriented use of an edge inside one wire. The same edge can be reused with
/// opposite orientation in another wire or loop without mutating the edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EdgeUse {
    pub edge: TopologyId,
    pub orientation: Orientation,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BRepWire {
    pub id: TopologyId,
    /// Compatibility/reference list; new importers should populate edge_uses.
    pub edges: Vec<TopologyId>,
    pub edge_uses: Vec<EdgeUse>,
    pub is_closed: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WireRole {
    Outer,
    Inner,
    Unknown,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParameterRange2D {
    pub start: f64,
    pub end: f64,
}

impl ParameterRange2D {
    pub fn is_valid(self) -> bool {
        self.start.is_finite() && self.end.is_finite() && self.start <= self.end
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point2(pub [f64; 2]);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UVBounds {
    pub u: ParameterRange2D,
    pub v: ParameterRange2D,
}

impl UVBounds {
    pub fn is_valid(self) -> bool { self.u.is_valid() && self.v.is_valid() }
}

/// An oriented edge use inside one face boundary loop.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BRepCoedge { pub id: TopologyId, pub edge: TopologyId, pub orientation: Orientation, pub pcurve_indices: Vec<u32> }

/// A trimming loop belonging to exactly one face.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BRepLoop { pub id: TopologyId, pub face: TopologyId, pub role: WireRole, pub coedges: Vec<TopologyId>, pub is_closed: bool }

/// A face-specific 2D representation of a topological edge (p-curve).
#[derive(Clone, Debug, PartialEq)]
pub struct EdgeOnFace {
    pub edge: TopologyId,
    pub curve: Curve2D,
    pub range: ParameterRange2D,
    pub orientation: Orientation,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Curve2D {
    Line { origin: Point2, direction: Point2 },
    Circle { center: Point2, radius: f64 },
    Ellipse { center: Point2, major_radius: f64, minor_radius: f64 },
    BSpline(BSplineCurve2D),
    Other { type_name: String },
}

impl Curve2D {
    fn is_valid(&self) -> bool {
        match self {
            Self::Line { origin, direction } => finite2(origin.0) && finite2(direction.0),
            Self::Circle { center, radius } => finite2(center.0) && radius.is_finite() && *radius > 0.0,
            Self::Ellipse { center, major_radius, minor_radius } =>
                finite2(center.0) && major_radius.is_finite() && minor_radius.is_finite()
                    && *major_radius >= *minor_radius && *minor_radius > 0.0,
            Self::BSpline(curve) => curve.is_valid(),
            Self::Other { .. } => true,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct BSplineCurve2D {
    pub degree: u8,
    pub control_points: Vec<Point2>,
    pub knots: Vec<f64>,
    pub multiplicities: Vec<u32>,
    pub weights: Vec<f64>,
    pub periodic: bool,
    pub rational: bool,
}

impl BSplineCurve2D {
    fn is_valid(&self) -> bool {
        self.degree > 0 && self.control_points.len() > self.degree as usize
            && self.control_points.iter().all(|p| finite2(p.0))
            && valid_bspline_axis(&self.knots, &self.multiplicities, self.control_points.len(), self.degree, self.periodic)
            && (!self.rational || self.weights.len() == self.control_points.len())
            && (self.weights.is_empty() || self.weights.iter().all(|w| w.is_finite() && *w > 0.0))
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct BRepFace {
    pub id: TopologyId,
    pub wires: Vec<TopologyId>,
    /// One role per wire, preserving outer and inner trimming boundaries.
    pub wire_roles: Vec<WireRole>,
    /// Face-specific p-curves; an edge may have different curves on adjacent faces.
    pub edge_curves: Vec<EdgeOnFace>,
    pub uv_bounds: Option<UVBounds>,
    pub u_periodic: bool,
    pub v_periodic: bool,
    pub surface: SurfaceGeometry,
    pub orientation: Orientation,
    pub tolerance: f64,
    pub material_index: Option<u32>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BRepShell {
    pub id: TopologyId,
    pub faces: Vec<TopologyId>,
    pub is_closed: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BRepSolid {
    pub id: TopologyId,
    pub shells: Vec<TopologyId>,
}

/// A connected volume bounded by one outer shell and optional void shells.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BRepRegion {
    pub id: TopologyId,
    pub outer_shell: TopologyId,
    pub void_shells: Vec<TopologyId>,
}

/// A semantic body grouping one or more connected regions.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BRepBody {
    pub id: TopologyId,
    pub kind: BRepBodyKind,
    pub regions: Vec<TopologyId>,
    /// Direct shells for sheet bodies or shell components not forming a volume.
    pub shells: Vec<TopologyId>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BRepBodyKind { Solid, Sheet, Mixed, Unknown }

#[derive(Clone, Debug, PartialEq)]
pub struct BRepCompound {
    pub id: TopologyId,
    pub solids: Vec<TopologyId>,
    pub shells: Vec<TopologyId>,
    pub faces: Vec<TopologyId>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum CurveGeometry {
    Line { origin: Point3, direction: Direction3 },
    Circle { center: Point3, axis: Direction3, radius: f64 },
    Ellipse { center: Point3, axis: Direction3, major_radius: f64, minor_radius: f64 },
    BSpline(BSplineCurve),
    Other { type_name: String },
}

impl CurveGeometry {
    fn is_valid(&self) -> bool {
        match self {
            Self::Line { origin, direction } => finite3(origin.0) && finite3(direction.0),
            Self::Circle { center, axis, radius } =>
                finite3(center.0) && finite3(axis.0) && radius.is_finite() && *radius > 0.0,
            Self::Ellipse { center, axis, major_radius, minor_radius } =>
                finite3(center.0) && finite3(axis.0) && major_radius.is_finite()
                    && minor_radius.is_finite() && *major_radius >= *minor_radius
                    && *minor_radius > 0.0,
            Self::BSpline(curve) => curve.is_valid(),
            Self::Other { .. } => true,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct BSplineCurve {
    pub degree: u8,
    pub control_points: Vec<Point3>,
    pub knots: Vec<f64>,
    pub multiplicities: Vec<u32>,
    pub weights: Vec<f64>,
    pub periodic: bool,
    pub rational: bool,
}

impl BSplineCurve {
    fn is_valid(&self) -> bool {
        self.degree > 0
            && self.control_points.len() > self.degree as usize
            && self.control_points.iter().all(|p| finite3(p.0))
            && valid_bspline_axis(&self.knots, &self.multiplicities, self.control_points.len(), self.degree, self.periodic)
            && (!self.rational || self.weights.len() == self.control_points.len())
            && (self.weights.is_empty() || self.weights.iter().all(|w| w.is_finite() && *w > 0.0))
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum SurfaceGeometry {
    Plane { origin: Point3, normal: Direction3 },
    Cylinder { origin: Point3, axis: Direction3, radius: f64 },
    Cone { origin: Point3, axis: Direction3, semi_angle: f64 },
    Sphere { center: Point3, radius: f64 },
    Torus { center: Point3, axis: Direction3, major_radius: f64, minor_radius: f64 },
    BSpline(BSplineSurface),
    Other { type_name: String },
}

impl SurfaceGeometry {
    fn is_valid(&self) -> bool {
        match self {
            Self::Plane { origin, normal } => finite3(origin.0) && finite3(normal.0),
            Self::Cylinder { origin, axis, radius } =>
                finite3(origin.0) && finite3(axis.0) && radius.is_finite() && *radius > 0.0,
            Self::Cone { origin, axis, semi_angle } =>
                finite3(origin.0) && finite3(axis.0) && semi_angle.is_finite()
                    && *semi_angle > 0.0 && *semi_angle < std::f64::consts::FRAC_PI_2,
            Self::Sphere { center, radius } =>
                finite3(center.0) && radius.is_finite() && *radius > 0.0,
            Self::Torus { center, axis, major_radius, minor_radius } =>
                finite3(center.0) && finite3(axis.0) && major_radius.is_finite()
                    && minor_radius.is_finite() && *major_radius > *minor_radius
                    && *minor_radius > 0.0,
            Self::BSpline(surface) => surface.is_valid(),
            Self::Other { .. } => true,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct BSplineSurface {
    pub u_degree: u8,
    pub v_degree: u8,
    pub control_points: Vec<Vec<Point3>>,
    pub u_knots: Vec<f64>,
    pub u_multiplicities: Vec<u32>,
    pub v_knots: Vec<f64>,
    pub v_multiplicities: Vec<u32>,
    pub u_periodic: bool,
    pub v_periodic: bool,
    /// Rational weights in the same U-major/V-minor grid as control_points.
    /// Empty for non-rational surfaces.
    pub weights: Vec<Vec<f64>>,
    pub rational: bool,
}

impl BSplineSurface {
    fn is_valid(&self) -> bool {
        let rows = self.control_points.len();
        let cols = self.control_points.first().map_or(0, Vec::len);
        let control_grid_valid = rows > self.u_degree as usize
            && cols > self.v_degree as usize
            && self.control_points.iter().all(|row| row.len() == cols
                && row.iter().all(|p| finite3(p.0)));
        let weights_valid = if self.rational {
            self.weights.len() == rows
                && self.weights.iter().all(|row| row.len() == cols
                    && row.iter().all(|weight| weight.is_finite() && *weight > 0.0))
        } else {
            self.weights.is_empty() || (self.weights.len() == rows
                && self.weights.iter().all(|row| row.len() == cols
                    && row.iter().all(|weight| weight.is_finite() && *weight > 0.0)))
        };
        self.u_degree > 0 && self.v_degree > 0
            && control_grid_valid
            && valid_bspline_axis(&self.u_knots, &self.u_multiplicities, rows, self.u_degree, self.u_periodic)
            && valid_bspline_axis(&self.v_knots, &self.v_multiplicities, cols, self.v_degree, self.v_periodic)
            && weights_valid
    }
}

/// Validates a compact knot vector against its pole count and degree.
/// Non-periodic splines use the exact sum(multiplicities) = poles + degree + 1
/// relation. Periodic representations vary between kernels, so only the
/// conservative lower bound is enforced there.
fn valid_bspline_axis(
    knots: &[f64],
    multiplicities: &[u32],
    pole_count: usize,
    degree: u8,
    periodic: bool,
) -> bool {
    if degree == 0 || pole_count <= degree as usize || knots.len() < 2
        || knots.len() != multiplicities.len()
        || !knots.iter().all(|k| k.is_finite())
        || !knots.windows(2).all(|w| w[0] < w[1])
        || !multiplicities.iter().all(|m| *m > 0)
    {
        return false;
    }
    let Some(sum) = multiplicities.iter().try_fold(0_u64, |total, value| {
        total.checked_add(u64::from(*value))
    }) else {
        return false;
    };
    let Ok(poles) = u64::try_from(pole_count) else {
        return false;
    };
    let Some(base) = poles.checked_add(1) else {
        return false;
    };
    if periodic {
        sum >= base
    } else {
        base.checked_add(u64::from(degree)) == Some(sum)
    }
}

fn finite2(v: [f64; 2]) -> bool {
    v.iter().all(|x| x.is_finite())
}

fn finite3(v: [f64; 3]) -> bool {
    v.iter().all(|x| x.is_finite())
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TopologyError {
    DuplicateId(TopologyId),
    InvalidVertex(TopologyId),
    InvalidEdge(TopologyId),
    InvalidWire(TopologyId),
    InvalidLoop(TopologyId),
    DiscontinuousLoop(TopologyId),
    InvalidCoedge(TopologyId),
    InvalidFace(TopologyId),
    InvalidShell(TopologyId),
    InvalidSolid(TopologyId),
    InvalidRegion(TopologyId),
    InvalidBody(TopologyId),
    InvalidCompound(TopologyId),
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accepts_minimal_closed_solid_topology() {
        let topology = BRepTopology {
            vertices: vec![BRepVertex { id: TopologyId(1), point: Point3([0.0, 0.0, 0.0]), tolerance: 1e-7 }],
            edges: vec![BRepEdge {
                id: TopologyId(2), vertices: vec![TopologyId(1)], 
                curve: CurveGeometry::Line { origin: Point3([0.0, 0.0, 0.0]), direction: Direction3([1.0, 0.0, 0.0]) },
                range: ParameterRange { start: 0.0, end: 1.0 },
                orientation: Orientation::Forward, tolerance: 1e-7, is_closed: false,
            }],
            wires: vec![BRepWire { id: TopologyId(3), edges: vec![TopologyId(2)], edge_uses: vec![EdgeUse { edge: TopologyId(2), orientation: Orientation::Forward }], is_closed: true }],
            loops: vec![], coedges: vec![],
            faces: vec![BRepFace {
                id: TopologyId(4), wires: vec![TopologyId(3)],
                wire_roles: vec![WireRole::Outer], edge_curves: Vec::new(), uv_bounds: None,
                u_periodic: false, v_periodic: false,
                surface: SurfaceGeometry::Plane { origin: Point3([0.0, 0.0, 0.0]), normal: Direction3([0.0, 0.0, 1.0]) },
                orientation: Orientation::Forward, tolerance: 1e-7, material_index: None,
            }],
            shells: vec![BRepShell { id: TopologyId(5), faces: vec![TopologyId(4)], is_closed: true }],
            solids: vec![BRepSolid { id: TopologyId(6), shells: vec![TopologyId(5)] }],
            regions: vec![], bodies: vec![], compounds: vec![],
        };
        assert!(topology.validate().is_ok());
    }

    #[test]
    fn rejects_broken_topology_references() {
        let topology = BRepTopology {
            vertices: vec![], edges: vec![], wires: vec![], loops: vec![], coedges: vec![],
            faces: vec![BRepFace {
                id: TopologyId(1), wires: vec![TopologyId(999)],
                wire_roles: vec![WireRole::Outer], edge_curves: Vec::new(), uv_bounds: None,
                u_periodic: false, v_periodic: false,
                surface: SurfaceGeometry::Sphere { center: Point3([0.0; 3]), radius: 1.0 },
                orientation: Orientation::Forward, tolerance: 0.0, material_index: None,
            }],
            shells: vec![], solids: vec![], regions: vec![], bodies: vec![], compounds: vec![],
        };
        assert_eq!(topology.validate(), Err(vec![TopologyError::InvalidFace(TopologyId(1))]));
    }
}
