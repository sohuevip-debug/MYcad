# MYcad IR

Standalone, in-memory intermediate representation for MYcad's supported import
formats: Inventor IPT/IAM, RVM, NWD/NWC, RVT, and VUE.

## Design rules

- Importers read the original source file and construct this model directly.
- No disk cache, database, G3D layer, or intermediate persistence format.
- Preserve assembly hierarchy, repeated instances, local transforms, source IDs,
  properties, materials, and diagnostics.
- Share geometry definitions by ID while keeping placement on each node instance.
- Keep the core independent of OCCT and the application; exact geometry is
  represented with kernel-neutral topology descriptors.
- Do not flatten analytic or NURBS geometry into triangles when the source can
  provide exact geometry.

## Current model

- Document, node, source identity, unit system, transform and typed properties.
- Indexed triangle meshes with face IDs, edge classifications and per-triangle
  material assignments.
- B-Rep vertices, edges, oriented edge uses, wires (including outer/inner
  roles), faces, shells, solids and compounds.
- Face-specific p-curves (including 2D B-spline curves), UV parameter bounds,
  and periodic-surface flags.
- Reusable product definitions and placed component occurrences are separate ID-linked arenas; repeated instances share one definition and geometry.
- Source-native attribute sets retain original namespaces, field names, typed values, byte/record locations, and fidelity labels alongside normalized properties.
- The product/occurrence and native-attribute split follows the useful data-modeling ideas in cadmpeg-ir, without taking a cadmpeg dependency or its serialization/codec framework.
- Analytic line/circle/ellipse and plane/cylinder/cone/sphere/torus descriptors.
- B-spline curve and surface control data, knots, multiplicities and weights;
  rational surface weights preserve the full two-dimensional control grid.

## Deliberately not integrated

This directory is not part of the root Cargo workspace and is not referenced
by the application or any importer yet. IR is being developed without running
its own build/test workflow at this stage; project verification remains focused
on the existing MYcad application and workspace.

The model is in-memory only. It does not serialize geometry and does not
introduce a cache or database.

- Explicit face-local loops and coedges preserve ordered boundary traversal and per-use edge orientation. Coedges can reference one p-curve or two branches for seam edges on periodic faces.

- B-rep bodies group connected regions and direct shells (supporting solid, sheet and mixed bodies); each region identifies one outer shell and optional void shells. Loop continuity and coedge ownership are validated without requiring a geometry kernel.
