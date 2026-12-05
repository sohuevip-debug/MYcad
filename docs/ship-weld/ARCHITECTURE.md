# Ship production weld design in MYcad

## Scope

This branch adds a ship-production weld workbench to MYcad. It is not a separate CAD
application and must not change existing STEP/RVM/RVT/DWG import pipelines.

Target workflow:

1. Reuse imported assembly/member identities and OCCT B-Rep geometry.
2. Detect candidate welded joints between distinct members.
3. Let the user review/accept/reject candidates.
4. Generate persistent weld paths and optional 3D bead solids.
5. Produce weld plans, ISO 2553 symbols, weld lists, DXF and PDF.

## Selected references

| Task | Reference | MYcad implementation |
|---|---|---|
| Weld recognition | weldment-dataset | B-Rep concavity concepts plus assembly contact/intersection detection |
| Weld paths | MANUFAI | Curve extraction, stitching, orientation and intermittent segments |
| Weld solids | MANUFAI + OCCT | Parametric sweep/pipe-shell/loft bead generation |
| Ship structure | MetalWB modeling concepts | Plate, frame, stiffener, girder, profile and block relationships |
| Production drawings | OCCT HLR + TechDraw concepts | Projection, visible/hidden edges, weld symbols, DXF/PDF |
| Weld standard | ISO 2553 | Versioned symbol and weld-attribute model |

External projects are references, not assumed dependencies. Review each upstream LICENSE and dependency license before copying code.

## Architecture rules

- Rust owns weld semantics, IDs, review state, persistence and reports.
- OCCT/cadrum owns exact B-Rep distance, intersection, section, curve and solid operations.
- Persistent records must not store transient TopoDS_Edge indices or raw OCCT pointers.
- Member IDs must be stable across display-name changes and model-tree refreshes.
- Candidate detection is advisory: low-confidence candidates require review; no candidate becomes production data silently.
- Keep path geometry separate from bead-solid geometry so large ship models can use lightweight seam display.
- Store all model lengths in millimetres and make units explicit at import/export boundaries.

## Detection strategy

1. Assembly broad phase: spatial bounds/BVH to find plausible member pairs.
2. Narrow phase: distance, common-volume, section/intersection and face/edge analysis.
3. Joint classification: fillet, butt, lap, tee, corner and special joints.
4. Candidate scoring: geometry evidence, member kinds/thicknesses, gap and overlap.
5. Review: pending/accepted/rejected, with provenance and diagnostics.

Support both independent assembly members (primary path) and fused weldment solids
(concave-edge reference path). Do not classify every concave edge as a weld.

## Delivery phases

- P0: branch, domain crate, stable IDs and validation tests.
- P1: map MYcad imported model/assembly nodes to persistent member references.
- P2: OCCT contact/intersection adapter and candidate viewer.
- P3: path generation and manual correction.
- P4: parametric weld bead solids.
- P5: ISO 2553 symbols, HLR drawings, DXF/PDF and weld schedules.

## First acceptance models

- T-joint: two-sided and one-sided fillet candidates.
- Butt joint: coplanar plate edges with controlled gap.
- Lap joint: overlap and edge termination.
- Curved shell plate + longitudinal stiffener.
- Frame/longitudinal stiffener crossing.

Each fixture must have expected joint type, seam path, length and false-positive annotations.
