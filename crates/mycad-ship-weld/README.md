# MYcad Ship Weld

The ship-weld module is a production-oriented subsystem layered beside MYcad's importers.
It does not change STEP, RVM, RVT, NWD, or NWC parsing.

## Architecture

- `MemberRef`: stable source-document + source-node identity, bounds, optional thickness/material.
- `detection`: broad-phase spatial candidate generation from member bounds.
- `detect_occt`: planar B-Rep face contact evidence.
- `detect_edge_face`: edge-to-planar-face seam path evidence in both member directions (T/angle hypotheses).
- `detect_edge_edge`: straight, close, parallel boundary-edge pairs with a shared projected span (butt-seam evidence).
- `classify_edge_edge`: conservative plate-to-plate butt-joint hypotheses; all remain `NeedsReview`.
- `classify_lap`: near-parallel plate boundary-to-face overlap seam hypotheses; all remain `NeedsReview`.
- `recognition`: unified member-pair entry point combining T/angle, lap-boundary, and butt recognition.
- `pair_pipeline`: converts the combined hypotheses into stable `WeldRecord` values.
- `project_append`: idempotently adds new review records without overwriting existing Accepted/Rejected decisions.
- `thickness` + `member_geometry`: opposing trimmed planar-face thickness inference and explicit-Plate metadata enrichment; callers must supply millimetre-normalized B-Rep solids.
- `path`: path normalization, resampling, reversal, and intermittent bead segmentation.
- `weld_frame`: derives four explicit material-side sign hypotheses from a seam tangent and two B-Rep face normals; it never chooses a weld side automatically.
- `transport_frame`: samples actual B-Rep edges with configurable linear/angular deflection and derives four discrete parallel-transport frame hypotheses from adjacent planar face normals; section orthogonality and handedness are preserved, while cusp/reversal and closed-loop geometry are rejected.
- `occt_weld`: independent OCCT swept fillet bead B-Rep generation.
- `iso2553`: ISO 2553-oriented weld-symbol semantics and SVG preview.
- `project_validation`: schema, source identity, references, geometry metadata, and record checks.
- `production`: validated accepted-weld CSV schedule export.

## Current MYcad workflow

1. Open an assembly/model containing multiple members.
2. Run **焊缝识别**. Bounding boxes create broad-phase candidate pairs.
3. Where both candidate members retain OCCT B-Rep solids, call `recognize_member_pair_records` to run T/angle edge/face, near-parallel lap-boundary, and edge/edge narrow-phase recognition, then convert the results into stable review records.
4. Near-perpendicular edge/face seams produce review-only T-joint hypotheses; near-parallel plate boundary-to-face seams produce review-only lap hypotheses; aligned plate boundary edges produce review-only butt-joint hypotheses.
5. Convert candidates to `WeldRecord` values; paths remain `NeedsReview`, with unspecified size and uncalibrated confidence.
6. Review each record. Accepted/rejected are terminal in the ordinary review UI.
7. **导出已审核焊缝 CSV** validates the whole project and exports only `Accepted` records.

## Engineering constraints

- All stored geometry coordinates and dimensions are millimetres.
- Runtime OCCT topology indices are diagnostic only. They are not persistent engineering identity.
- AABB proximity is not a weld decision. It only narrows the candidate set.
- Geometric edge/face evidence is not a calibrated confidence score and does not infer weld size, process, WPS, or quality level.
- A candidate with no retained B-Rep is not silently treated as geometrically verified. Mesh-only import paths require a separate mesh geometry adapter.
- Production CSV export is blocked when the project has any validation issue or no accepted records.

## Current implementation boundary

The current narrow-phase recognizer supports planar edge/face T/angle hypotheses, near-parallel plate lap-boundary hypotheses, and straight edge/edge butt-joint hypotheses. Thickness inference is available for already millimetre-normalized B-Reps, but semantic role assignment remains conservative. Corner/saddle joints, full overlap-area and weld-side determination for lap joints, curved/non-planar joints, robust boundary-to-boundary path construction for complex topology, mesh-only RVM/RVT handling, drawing-sheet integration through OCCT HLR/TechDraw, and native project persistence remain follow-on work.

The fillet bead builder currently supports a straight/segmented path with an explicitly supplied orthogonal joint frame. The B-Rep edge adapter now tessellates a seam edge with a configurable deflection and sample cap, then derives transported section frames from the adjacent planar faces. `weld_frame::fillet_frame_hypotheses` can derive four sign combinations from two face normals, but the material-side choice remains a human review decision. It rejects oblique sections and normals that are not transverse to the seam rather than fabricating a right-angle profile. The bead remains a separate solid; it is not fused or boolean-trimmed against parent members.
