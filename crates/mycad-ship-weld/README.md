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
- `curved_sweep`: validates transported section schedules, cumulative arc length, frame orthogonality, and per-section turn limits for a future OCCT PipeShell adapter. Given a reviewed fillet leg size, it now emits the three world-space vertices of a right-triangular fillet section at every station. It produces a sweep plan only, never a B-Rep solid.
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


### Curved bead status

Curved seam frames can now be converted into a validated multi-section sweep schedule. The schedule carries each section origin, tangent, two leg axes, ordered section normal, triangular profile area, cumulative distance, and corner turn angle. It rejects degenerate frames, distance drift, tiny steps, turns above the configured limit, inconsistent profile winding, bends whose estimated centreline radius is too small relative to the reviewed fillet leg size, and non-adjacent path segments whose clearance is too small for the bead envelope. Defaults are a 1.5x minimum bend-radius ratio and 2.0x leg-size non-adjacent clearance; callers can tune both explicitly. This is deliberately **not** a curved weld solid: the pinned `cadrum` API currently used by this crate exposes only a single-profile orientation sweep, and no verified multi-section OCCT `BRepOffsetAPI_MakePipeShell` binding has been established. Do not display this plan as a solid or export it as production geometry. The next integration step is a real PipeShell binding with corrected-trihedron handling, solid closure, B-Rep validity, positive volume, and self-intersection checks.


The curved sweep plan stores an explicit triangular section at each transported frame: root point plus the two leg-offset vertices. It records a consistent ordered section normal and area, and explicitly marks the current end treatment as open square ends (no artificial end caps). This makes the profile schedule concrete for the future OCCT loft/sweep bridge, but it does not yet define corner mitres, root gaps, or overlap trimming. The caller must still review the chosen sign hypothesis and leg size. No automatic material-side or weld-side decision is made.
