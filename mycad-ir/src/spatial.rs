//! In-memory spatial utilities for meshes and assembly placements.
//!
//! Bounds in this module are explicitly mesh-derived. A B-Rep may extend beyond
//! its vertices or control points, so this module never labels vertex-only B-Rep
//! extents as complete geometric bounds.

use std::collections::BTreeSet;

use crate::products::{OccurrenceId, ProductDefinitionId};
use crate::{Document, GeometryData, GeometryId, NodeId, Transform};

/// Axis-aligned bounds in document/model coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb3 {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl Aabb3 {
    /// Creates bounds only when all coordinates are finite and min <= max.
    pub fn new(min: [f64; 3], max: [f64; 3]) -> Option<Self> {
        if !finite3(min) || !finite3(max)
            || (0..3).any(|axis| min[axis] > max[axis])
        {
            return None;
        }
        Some(Self { min, max })
    }

    /// Builds bounds from a non-empty point iterator.
    pub fn from_points(points: impl IntoIterator<Item = [f64; 3]>) -> Option<Self> {
        let mut bounds: Option<Self> = None;
        for point in points {
            if !finite3(point) {
                return None;
            }
            match &mut bounds {
                Some(current) => current.include_point(point),
                None => bounds = Some(Self { min: point, max: point }),
            }
        }
        bounds
    }

    /// Expands the bounds to include a finite point. Returns false for invalid input.
    pub fn include_point(&mut self, point: [f64; 3]) -> bool {
        if !finite3(point) {
            return false;
        }
        for axis in 0..3 {
            self.min[axis] = self.min[axis].min(point[axis]);
            self.max[axis] = self.max[axis].max(point[axis]);
        }
        true
    }

    /// Returns the enclosing bounds of two boxes.
    pub fn union(self, other: Self) -> Self {
        let mut result = self;
        for axis in 0..3 {
            result.min[axis] = result.min[axis].min(other.min[axis]);
            result.max[axis] = result.max[axis].max(other.max[axis]);
        }
        result
    }

    pub fn center(self) -> [f64; 3] {
        [
            self.min[0] * 0.5 + self.max[0] * 0.5,
            self.min[1] * 0.5 + self.max[1] * 0.5,
            self.min[2] * 0.5 + self.max[2] * 0.5,
        ]
    }

    pub fn extent(self) -> [f64; 3] {
        [
            self.max[0] - self.min[0],
            self.max[1] - self.min[1],
            self.max[2] - self.min[2],
        ]
    }

    pub fn is_finite(self) -> bool {
        finite3(self.min) && finite3(self.max)
            && (0..3).all(|axis| self.min[axis] <= self.max[axis])
    }

    /// Transforms all eight corners, producing a conservative world-space AABB.
    /// Returns None for non-affine transforms or arithmetic overflow.
    pub fn transformed(self, transform: &Transform) -> Option<Self> {
        if !self.is_finite() || !transform.is_affine() {
            return None;
        }
        let mut result: Option<Self> = None;
        for mask in 0..8 {
            let point = [
                if mask & 1 == 0 { self.min[0] } else { self.max[0] },
                if mask & 2 == 0 { self.min[1] } else { self.max[1] },
                if mask & 4 == 0 { self.min[2] } else { self.max[2] },
            ];
            let transformed = transform.transform_point(point)?;
            match &mut result {
                Some(bounds) => {
                    if !bounds.include_point(transformed) {
                        return None;
                    }
                }
                None => result = Some(Self { min: transformed, max: transformed }),
            }
        }
        result
    }
}

/// Computes a mesh's bounds. B-Rep geometry intentionally returns None because
/// exact surface extrema require geometric evaluation, not just pole/vertex bounds.
pub fn triangle_mesh_bounds(data: &GeometryData) -> Option<Aabb3> {
    match data {
        GeometryData::TriangleMesh(mesh) => Aabb3::from_points(mesh.positions.iter().copied()),
        GeometryData::BRep(_) => None,
    }
}

impl Document {
    pub fn geometry_mesh_bounds(&self, id: GeometryId) -> Option<Aabb3> {
        let geometry = self.geometries.get(&id)?;
        triangle_mesh_bounds(&geometry.data)
    }

    /// Union of the triangle-mesh bounds directly attached to a node.
    /// B-Rep-only geometry is omitted; this is not a complete mixed-representation bound.
    pub fn node_local_mesh_bounds(&self, id: NodeId) -> Option<Aabb3> {
        let node = self.nodes.get(&id)?;
        node.geometries.iter().filter_map(|geometry| self.geometry_mesh_bounds(*geometry))
            .reduce(Aabb3::union)
    }

    /// Resolves a node's world transform by composing root-to-leaf local transforms.
    /// Returns None for missing nodes, cycles, or non-affine transforms.
    pub fn node_world_transform(&self, id: NodeId) -> Option<Transform> {
        let mut chain = Vec::new();
        let mut visited = BTreeSet::new();
        let mut cursor = Some(id);
        while let Some(current) = cursor {
            if !visited.insert(current) {
                return None;
            }
            let node = self.nodes.get(&current)?;
            if !node.transform.is_affine() {
                return None;
            }
            chain.push(node.transform);
            cursor = node.parent;
        }
        let mut world = Transform::IDENTITY;
        for local in chain.iter().rev() {
            world = world.compose(local);
        }
        world.is_affine().then_some(world)
    }

    /// Conservative world-space bounds of a node's directly attached triangle meshes.
    pub fn node_world_mesh_bounds(&self, id: NodeId) -> Option<Aabb3> {
        self.node_local_mesh_bounds(id)?.transformed(&self.node_world_transform(id)?)
    }

    /// Union of the triangle-mesh bounds owned by a reusable product definition.
    pub fn product_definition_mesh_bounds(&self, id: ProductDefinitionId) -> Option<Aabb3> {
        let definition = self.product_definitions.iter().find(|item| item.id == id)?;
        definition.geometries.iter().filter_map(|geometry| self.geometry_mesh_bounds(*geometry))
            .reduce(Aabb3::union)
    }

    /// Resolves an occurrence's world transform through its occurrence parents.
    pub fn occurrence_world_transform(&self, id: OccurrenceId) -> Option<Transform> {
        let mut chain = Vec::new();
        let mut visited = BTreeSet::new();
        let mut cursor = Some(id);
        while let Some(current) = cursor {
            if !visited.insert(current) {
                return None;
            }
            let occurrence = self.occurrences.iter().find(|item| item.id == current)?;
            if !occurrence.transform.is_affine() {
                return None;
            }
            chain.push(occurrence.transform);
            cursor = occurrence.parent;
        }
        let mut world = Transform::IDENTITY;
        for local in chain.iter().rev() {
            world = world.compose(local);
        }
        world.is_affine().then_some(world)
    }

    /// Conservative world-space mesh bounds for one placed product occurrence.
    pub fn occurrence_world_mesh_bounds(&self, id: OccurrenceId) -> Option<Aabb3> {
        let occurrence = self.occurrences.iter().find(|item| item.id == id)?;
        self.product_definition_mesh_bounds(occurrence.definition)?
            .transformed(&self.occurrence_world_transform(id)?)
    }
}

fn finite3(value: [f64; 3]) -> bool {
    value.iter().all(|coordinate| coordinate.is_finite())
}
