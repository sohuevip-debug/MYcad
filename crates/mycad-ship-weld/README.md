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
- `path`: path normalization, resampling, reversal, and legacy intermittent bead segmentation.
- `intermittent`: chainage-based intermittent segment schedules with explicit short-final-bead policy, stable segment indices, start/end chainage, actual length, and a review-gated adapter for Accepted intermittent fillet records. The reviewed straight-fillet adapter can also build each segment as a separate OCCT solid, subtract both parent members, and return per-segment chainage/volume audit data. It is transactional: any failed segment aborts the batch result. Curved segments are explicitly rejected by the straight builder. A separate curved intermittent adapter now accepts one independently prepared transported-frame PipeShell plan per scheduled segment, checks the plan count, and routes every segment through the same Accepted-record, explicit-side, stable-parent-ID, path-agreement, OCCT-build, and parent-trim gates as continuous curved welds. It returns per-segment chainage and full curved geometry audit data; it never invents frame hypotheses or reuses one full-path sweep plan across discontinuous beads. Each straight returned segment also records the confirmed weld side and exact selected fillet frame for audit.
- `weld_frame`: derives four explicit material-side sign hypotheses from a seam tangent and two B-Rep face normals; it never chooses a weld side automatically.
- `transport_frame`: samples actual B-Rep edges with configurable linear/angular deflection and derives four discrete parallel-transport frame hypotheses from adjacent planar face normals; section orthogonality and handedness are preserved, while cusp/reversal and closed-loop geometry are rejected.
- `curved_sweep`: validates transported section schedules, cumulative arc length, frame orthogonality, section winding, bend radius, and non-adjacent path clearance. It emits ordered triangular section wires at every station; the plan itself is not a solid.
- `occt_weld`: builds straight fillet beads and curved multi-section fillet beads as separate OCCT B-Rep solids. The curved builder uses the pinned cadrum multi-profile `BRepOffsetAPI_MakePipeShell` wrapper with an auxiliary guide following the reviewed leg-A frame, then checks B-Rep validity, positive finite volume/area, and face topology. It also exposes deterministic bead-to-bead overlap trimming: input order defines ownership, earlier beads retain their nominal volume, and each later bead is Boolean-subtracted by all earlier nominal beads. The batch API preserves input order and returns all validated fragments; it does not fuse beads or silently discard small fragments. Importantly, ownership is accumulated from the actual retained fragments of earlier beads, not their untrimmed nominal solids, so a later bead is not cut by volume that an earlier bead did not retain.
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

The straight fillet bead builder requires a straight path with an explicitly supplied orthogonal joint frame; curved paths use the separate multi-section PipeShell builder. The curved plan's end treatment is explicitly `SquarePlanarCaps`, matching the OCCT solid-closure contract. The B-Rep edge adapter now tessellates a seam edge with a configurable deflection and sample cap, then derives transported section frames from the adjacent planar faces. `weld_frame::fillet_frame_hypotheses` can derive four sign combinations from two face normals, but the material-side choice remains a human review decision. It rejects oblique sections and normals that are not transverse to the seam rather than fabricating a right-angle profile. The bead remains a separate solid. `trim_weld_bead_against_members` can subtract the parent-member solids to create clearance, but does not fuse the remaining bead into the members.


### Curved bead status

Curved seam frames can now be converted into a validated multi-section sweep schedule. The schedule carries each section origin, tangent, two leg axes, ordered section normal, triangular profile area, cumulative distance, and corner turn angle. It rejects degenerate frames, distance drift, tiny steps, turns above the configured limit, inconsistent profile winding, bends whose estimated centreline radius is too small relative to the reviewed fillet leg size, and non-adjacent path segments whose clearance is too small for the bead envelope. Defaults are a 1.5x minimum bend-radius ratio and 2.0x leg-size non-adjacent clearance; callers can tune both explicitly. The pinned MYcad cadrum revision includes a multi-profile `BRepOffsetAPI_MakePipeShell` wrapper. `build_curved_fillet_weld_solid` now converts the reviewed section schedule into multiple closed triangular profile wires, a connected spine, and an auxiliary guide following leg-A to control section roll. OCCT is asked to build a solid; the result is rejected unless it is valid and has finite positive volume/area and faces. This is the first real curved B-Rep builder, not merely a plan. `trim_weld_bead_against_members` now subtracts the supplied parent-member solids from a bead using cadrum's Boolean difference expression and returns all resulting solid fragments. It rejects invalid inputs, empty results, invalid/tiny fragments, and volume-increasing results. This is clearance trimming only: it deliberately does not fuse the bead into the members or silently discard disconnected remnants. Corner mitres/root-gap compensation and weld-to-parent fusion remain separate production steps. Bead-to-bead overlap removal is now available as an explicit ordered Boolean operation, but the reviewed straight/curved build adapters do not yet automatically invoke it across an entire weld network; the caller must define a stable weld priority/order before using the batch operation.


The curved sweep plan stores an explicit triangular section at each transported frame: root point plus the two leg-offset vertices. It records a consistent ordered section normal and area, and explicitly marks the current end treatment as square planar end faces produced by OCCT solid closure. This makes the profile schedule concrete for the future OCCT loft/sweep bridge, but it does not yet define corner mitres, root gaps, or overlap trimming. The caller must still review the chosen sign hypothesis and leg size. No automatic material-side or weld-side decision is made.


### Review-gated straight fillet build

The new reviewed-build adapter requires an Accepted weld record, a single explicitly selected Arrow/Other side, a FilletLeg size, a supported fillet/tee/corner joint, and a continuous open path. The caller supplies the selected frame hypothesis, both stable parent-member IDs in record order, and the corresponding exact parent B-Reps. The adapter checks the identity/order mapping, builds a nominal straight bead, subtracts both parent members, retains all valid trimmed fragments, and reports nominal/retained volumes and the removed-volume fraction. It rejects unreviewed records, unspecified/both-side selection, intermittent welds, unsupported size/joint types, closed paths, and cases where the parents do not actually intersect the nominal bead. This deliberately does not yet build curved or intermittent beads and does not fuse the bead to the parent structure.


### Review-gated curved fillet build

The reviewed curved-build adapter requires an Accepted record, an explicit Arrow/Other side confirmation, a continuous open fillet path, and the exact two parent B-Reps resolved in the record's stable A/B member order. It verifies plan readiness, rejects plans that already claim to contain a solid, checks endpoint and total-length agreement, and performs bidirectional point-to-polyline deviation checks so a same-length but geometrically displaced centreline cannot pass. It also checks ordered section chainage, finite profile vertices, section origins, and leg lengths before invoking the OCCT multi-profile PipeShell builder. It then subtracts both parent solids, retains every valid fragment, and reports nominal/trimmed volumes and removed-volume fraction. It records the confirmed Arrow/Other side and both selected frame signs in the returned geometry audit data. It does not infer the weld side from frame signs and does not handle closed paths, corner mitres, bead-to-bead overlaps, or parent fusion.


### Explicit corner mitre planning

The new `mitre` module creates an auditable mitre-plane proposal for a pair of welds. The caller must supply stable weld IDs, the confirmed 3D junction point, both oriented path rays (pointing away from the junction), the selected Sum/Difference bisector family, plane orientation, retained half-space, and linear tolerance. The returned unit-normal plane is represented by `normal · X = offset_mm`; point classification leaves the tolerance band explicitly marked as Boundary. Parallel/antiparallel degeneracy, same-weld references, non-finite inputs, and invalid tolerances are rejected.

The planner itself does not infer which bisector is correct, assign network priority, or choose retained material automatically. A separate OCCT adapter, `trim_weld_bead_by_mitre_plane`, now intersects one supplied bead with the explicitly selected half-space using cadrum's `Solid::half_space` and Boolean intersection. It validates the unit plane normal and plane offset, retains every valid fragment, and returns nominal/retained volumes plus removed-volume fraction. The adapter consumes the reviewed plane; it does not determine whether that plane is a sound weld design. The caller must still review the plane, side, and the resulting geometry. Curved welds and junctions with more than two incident welds need a locally evaluated tangent/frame policy before this planner can be used. For a two-weld junction, `trim_weld_pair_at_mitre_plane` additionally checks that the supplied stable weld IDs match the plane's A/B IDs and clips A/B to complementary half-spaces, preventing both beads from retaining the same side by mistake. Both results remain separate solids; a tolerance-band fit-up check, parent-member clearance, weld-root continuity, and network-level priority still require separate engineering review.


### Root-gap measurement and compensation planning

The `root_gap` module aggregates paired points sampled from two parent B-Rep faces. Each sample carries both surface points, an explicit unit A-to-B direction, signed normal separation, and Euclidean pair distance. The aggregator rejects non-finite data, invalid directions, negative separation, inconsistent point/distance projections, excessive lateral mismatch, too few samples, and excessive gap variation. It reports min/max/mean gap and the maximum sample consistency error.

`plan_root_gap_compensation` compares the measured mean with an explicitly supplied target gap and maximum permitted adjustment. The signed adjustment is retained (positive closes the gap; negative opens it), and the selected mode is recorded. This is intentionally a data-only review plan: `geometry_modified` is always false. The module does not find surface correspondences, move structural members, add weld metal, or infer a target gap from a welding code. The caller must provide a physically meaningful sample correspondence, target, allowance, and engineering approval before a later geometry adapter may act.


### Deterministic multi-weld junction planning

The `weld_network` module accepts a caller-defined, stable priority list and explicit pairwise `WeldMitreRequest` values. It rejects blank/duplicate IDs, unknown weld references, self-pairs, reversed priority, and duplicate pair definitions. Each returned junction carries both priority indices and the validated mitre plane. This establishes deterministic ownership order before downstream geometry operations; it does not infer which weld should own a junction, derive junction connectivity, or trim any B-Rep. The caller must supply the complete junction list and review every plane. Pairwise plans that share a weld are intentionally retained as separate requests; downstream execution must apply a documented sequential policy to the actual retained fragments, not independently trim the original bead repeatedly.


### Conservative OCCT execution of weld-network mitres

`execute_weld_network_mitres` applies the planned complementary half-space cuts to supplied nominal bead B-Reps and returns separate trimmed fragments plus pair identities and priority indices. It validates bead-ID uniqueness, required bead availability, and the plan's priority-index/plane-ID consistency before invoking OCCT. Any geometry failure aborts the call rather than returning a misleading partial network result.

**Important current limitation:** this first executor rejects a weld that participates in more than one junction (`SharedWeldMultipleJunctionsUnsupported`). The present mitre operation is an unbounded half-space cut; applying two spatially distinct junction planes to one long continuous bead could incorrectly remove material far from either junction. Supporting shared welds requires a bounded/local mitre clipping volume and sequential clipping of the actual retained fragments. This guard is intentional and must not be bypassed by running each pair independently against the same original bead. The executor does not fuse beads, inspect mitre-face fit-up, or declare a weld network production-ready.


### Bounded local mitre execution for shared welds

`WeldMitreWindow` defines an explicit finite axis-aligned world-space box around one junction. `trim_weld_bead_by_local_mitre_window` intersects that box with the discarded side of the reviewed mitre plane and subtracts only this local tool from the bead. Geometry outside the window is preserved. The window must contain the plane's junction point; its dimensions and orientation are engineering inputs, not inferred from the weld path.

`execute_weld_network_mitres_local` accepts one window per ordered weld pair and applies junctions in the plan's stable order. If a weld participates in multiple junctions, each later local cut operates on the fragments actually retained by earlier cuts. It returns per-junction pair geometry and cumulative pre/post volume values. The previous unbounded executor remains available for isolated disjoint pairs and continues to reject shared welds.

This is a bounded geometric operation, not yet an automatic window-sizing algorithm. The caller must ensure each window fully contains the intended trim region, does not intrude into neighbouring weld regions, and is suitable for the local path curvature and bead dimensions. Current windows are axis-aligned; oblique/local-frame oriented windows, face-fit-up tolerances, parent-member clearance checks, and multi-weld junction optimization remain future work. A successful Boolean result is not a manufacturing acceptance.


### Final weld-network geometry snapshot

Both network executors now return `WeldNetworkMitreExecution.final_welds` in the caller's priority order. Each `WeldNetworkMitreWeldResult` contains the stable weld ID, all final retained B-Rep fragments, the original nominal volume, and the final retained volume. Welds that do not participate in any junction are included unchanged, so downstream drawing/export code can consume one complete network snapshot rather than reconstructing state from pairwise results. Pairwise junction results remain available in `junctions` and preserve the cumulative input/output volume at each operation. This is geometry accounting only; it does not certify fit-up, weld strength, or manufacturing acceptance.


### Weld-aligned oriented local mitre windows

`WeldMitreOrientedWindow` and `trim_weld_bead_by_oriented_local_mitre_window` add a true oriented-box clipping path. The caller supplies a right-handed orthonormal world-space frame, a junction-centred origin, and positive half-extents along the local axes. The box is constructed around the local origin, rotated with cadrum's OCCT-backed solid transform, and translated to the junction before the discarded half-space is intersected with it. Invalid, non-unit, non-orthogonal, left-handed frames and origins that do not match the reviewed plane point are rejected.

`execute_weld_network_mitres_oriented_local` applies one such oriented window per planned weld pair, preserving the same deterministic sequential-fragment semantics as the axis-aligned executor. The oriented-window regression fixture includes two spatially separated junctions on one continuous weld. Window sizing and frame selection remain explicit engineering inputs; this API does not infer a safe window from path curvature or adjacent-member geometry.

The axis-aligned implementation was also corrected to pass the actual `min_mm` and `max_mm` corners to `Solid::cube`. In cadrum, that constructor accepts two opposite corners, not a centre and size vector. The regression fixture now places the continuous bead across both junction locations, so each local cut is spatially meaningful.


### Junction execution audit (geometry-only)

`audit_weld_network_mitre_execution` produces deterministic per-junction and per-side metrics from the actual Boolean results: input volume, retained volume, removed-volume fraction, and retained fragment count. The caller supplies a maximum removed fraction and maximum fragment count. A no-op cut, excessive removed fraction, or excessive fragmentation is marked `RequiresReview`; the API never marks a junction as manufacturing-approved. It also verifies that reported retained volume agrees with the sum of the returned B-Rep fragment volumes.

This audit intentionally does **not** claim to measure the physical gap between the two mitre end faces, their positional deviation, residual face overlap, parent-member interference, weld throat, or ISO 2553 compliance. Those require explicit OCCT face/surface distance and intersection analysis, and remain separate work items. The configurable limits are review thresholds only, not code-based acceptance criteria.


### Mitre end-face fit-up measurement

The `mitre_fitup` module measures corresponding samples from the two actual trimmed end faces. Each sample carries a pair of world-space points and a unit A-to-B direction. The result reports signed normal gap (positive clearance, negative overlap), maximum lateral offset, gap range/spread, and a configurable review status. This separates normal clearance from lateral misalignment instead of collapsing both into one Euclidean distance.

Important boundary: the module does not find closest-point pairs on OCCT faces. The geometry adapter must obtain corresponding samples from the actual trimmed B-Rep end faces, using a consistent local normal direction. Arbitrary unmatched points would produce meaningless measurements. The result is only as reliable as that correspondence stage, and `WithinConfiguredLimits` means only that the supplied samples passed caller-defined numeric thresholds; it is not a manufacturing acceptance or ISO 2553 certification.


### OCCT trimmed-face correspondence adapter

`measure_mitre_end_faces(face_a, face_b, config)` is the first geometry-backed adapter for the fit-up measurement model. It accepts two already-identified bounded planar OCCT faces, obtains their trimmed-face projection and outward-normal data, and builds a deterministic sample set from each face's projected area centre plus its boundary-edge endpoints and midpoints. Each sample is projected onto the opposite trimmed face; both projection directions are included and normalised to A-to-B point ordering. Duplicate point pairs are removed before the existing signed-gap/lateral-offset aggregation runs.

The adapter rejects non-planar/unsupported surfaces, degenerate normals, same-facing normals, and an ambiguous A-to-B orientation. It does not search a whole solid for the correct mitre faces, and boundary/centre samples are not a dense or certified surface-distance analysis. Curved faces, interior tessellation sampling, edge correspondence, and global maximum-deviation guarantees remain future work. The caller must select the actual two cut faces from the relevant Boolean result before invoking it.


### Mitre cut-face candidate discovery

`find_mitre_face_candidates(solid, plane, expected_outward_normal, config)` scans a Boolean-result solid for planar faces whose projected centre lies within the requested mitre plane tolerance, whose trimmed area exceeds the configured minimum, and whose actual OCCT outward normal aligns with the caller's expected retained-solid outward direction. Results include stable face ID, area, projected centre, outward normal, signed plane deviation and normal alignment, sorted by face ID.

The API deliberately returns every candidate instead of selecting the largest face or guessing when a Boolean splits one cut face into multiple fragments. The caller must resolve candidate ambiguity and select the correct face(s) for each weld fragment. For a pair, the expected outward directions should be complementary; with the retained half-space convention, the outward normal points toward the discarded side. This is candidate discovery, not a global proof that no other face or overlap exists.


The face-selection workflow can now remain stable across UI/review steps: discover candidate IDs with `find_mitre_face_candidates`, let the reviewer select the intended A/B face IDs, then call `measure_mitre_face_pair_by_id` against the final retained B-Reps. The latter resolves the IDs and runs the trimmed-face sampler. Missing/stale IDs are reported explicitly rather than silently falling back to another face. The sampler now uses caller-configurable OCCT edge tessellation deflection (default 0.25 model units) and angular deflection (default 0.2 radians), in addition to edge endpoints and projected face centres.


### Fit-up evidence serialization and stricter face pairing

Fit-up configuration, input samples, aggregate measurement/status, and face-candidate evidence now implement Serde serialization so the host can persist review evidence in its project/session format. OCCT topology handles themselves are not serialized; face IDs are backend/topology identities and must be treated as session-local references, not durable identifiers across Boolean rebuilds or file reloads.

The automatic planar-face pair sampler now requires the two outward normals to be strongly opposed (dot product at most -0.98), rather than accepting broadly angled faces. This rejects many accidental cross-joint pairings before gap aggregation. Candidate discovery also validates the mitre plane tolerance before using it in plane-equation checks.

Serialization makes the evidence storable; it does not itself add a project schema migration or UI persistence workflow. A future persistent reference should use a geometric signature and explicit re-resolution/ambiguity review rather than trusting an old OCCT face ID.


### Re-resolving reviewed cut faces after rebuild

OCCT `Face::id()` is explicitly session/topology-local and must not be persisted as the only face reference. The fit-up adapter now exposes `mitre_face_signature(face)` to capture a serializable planar-face signature (trimmed area, projected centre, outward normal, and plane origin), and `find_faces_matching_mitre_signature(solid, signature, config)` to search a rebuilt B-Rep. Matching checks centre displacement, relative area change, plane deviation, and outward-normal alignment.

The resolver returns all matches in stable topology-ID order. Zero matches means the reviewed face could not be re-established; multiple matches mean the reference is ambiguous. Both cases require review. Even a unique match is a geometric heuristic, not a persistent topological naming guarantee; the host should retain the original review decision and record the re-resolution result.


### Persistent mitre-junction face review references

`MitreJunctionReviewRecord` binds a stable junction key and the two stable weld IDs to geometric signatures captured from the reviewer-selected planar cut faces. The record can be serialized with Serde and may include the latest fit-up measurement and a reviewer note. OCCT topology IDs are deliberately excluded from the durable record.

After a Boolean rebuild or file reload, `resolve_mitre_junction_review_faces` re-resolves both signatures against their respective final solids. It returns explicit missing, ambiguous, or unique-pair states. Only a unique match on each side exposes session-local face IDs; all other states return no selected IDs and require renewed reviewer action. The opposed-normal condition is checked again. This is a geometry-signature heuristic, not persistent topological naming, and a unique match does not imply fit-up acceptance.

`create_mitre_junction_review_record` captures the selected faces and weld/junction identity without accepting the weld. The caller remains responsible for persisting the record alongside its project data, refreshing the measurement after geometry changes, and retaining human approval separately. The existing `WeldProject` schema is intentionally unchanged in this step to avoid silently invalidating existing project files; host integration can add a versioned project extension in a dedicated migration.


The review records also have dedicated `save_mitre_junction_reviews_json` and `load_mitre_junction_reviews_json` sidecar persistence functions. The store validates non-empty unique junction keys, distinct weld IDs, finite signature coordinates, positive face areas, and unit normals before saving or returning data. Duplicate junction keys and malformed records are rejected. A JSON round-trip regression test is included in source; it has not been run under the repository's no-validation development policy.


### Nominal weld-to-parent common-volume audit

`audit_weld_bead_parent_interference` measures OCCT Boolean common volume between a nominal weld bead and each explicitly identified parent-member B-Rep. It reports per-member intersection volume and the fraction of nominal bead volume, with caller-configurable review thresholds. Duplicate/blank member keys, invalid solids, malformed thresholds, and Boolean failures are rejected rather than interpreted as zero interference.

This measurement is deliberately performed on the nominal bead before parent subtraction. A conventional fillet weld may intentionally penetrate the parent members so that subsequent subtraction exposes the intended external bead surface; therefore a non-zero common volume is not automatically a defect. The result only flags values outside the supplied limits and never declares a weld acceptable. Pairwise volumes are reported independently; their sum can double-count regions where parent members overlap and is not the volume of a parent-solid union. The audit does not measure root gap, weld throat, lack of fusion, or surface contact quality.


### Sampled weld-root continuity audit

The `root_continuity` module aggregates paired root-line probes from the final retained weld B-Rep and the reviewed parent-member root line. Each probe carries path chainage, an expected root point, and an optional corresponding point found on the actual bead. Missing correspondence is explicit; it is never replaced with a zero-distance sample.

`measure_root_continuity` checks monotonic chainage, finite coordinates, endpoint coverage, maximum root deviation, total uncovered length, and longest uncovered run. An interval is conservatively classified uncovered if either endpoint has no bead correspondence or either endpoint exceeds the deviation threshold. Unsampled leading/trailing path lengths are also counted as uncovered. The report is a sampled geometric indicator, not a mathematical proof that no sub-sample crack exists.

The geometry adapter must obtain expected/observed point pairs from the actual B-Rep using a documented projection/closest-point policy and a sampling density appropriate to local curvature and bead dimensions. A result within configured limits does not prove fusion, penetration quality, weld throat, or code compliance; all thresholds remain caller-defined engineering review limits.


### Versioned weld production audit report

The `production_report` module defines a version-1 JSON persistence boundary for four required evidence groups: root continuity, nominal bead/parent common volume, mitre face fit-up, and weld-network mitre execution. Each section carries a stable evidence reference, a review-only status, numeric metrics with unit-bearing keys, and textual findings. The report also records the caller-supplied model revision; it does not persist transient OCCT topology IDs as durable identity.

A report is marked `IncompleteRequiresReview` when any required audit group is absent, `RequiresReview` when any supplied group requires review, and `WithinConfiguredLimits` only when all four groups are present and each reports within its own configured limits. There is deliberately no Accepted or ManufacturingApproved state. Validation recomputes the summary on load/save, rejects duplicate sections, empty identities/references/metric keys and non-finite metrics, and rejects unsupported schema versions.

The report is an aggregation/persistence layer: the host must translate actual geometry audit outputs into the corresponding evidence sections and preserve their units and provenance. A complete report does not certify weld strength, fusion, workmanship, ISO 2553 conformance, or manufacturing release. Thresholds remain project engineering settings, not universal code acceptance values.


### Typed geometry-audit report adapters

`evidence_from_geometry_audits` and `build_weld_production_report_from_geometry_audits` now convert the typed root-continuity, parent-interference, mitre-fit-up and network-mitre audit results directly into the four report sections. Numeric measurements are copied from the audit structs (not re-entered by the UI), and reason codes/member-specific review findings are retained. The caller supplies stable evidence references and the model revision; transient OCCT face/edge indices are not promoted to persistent IDs.

The adapter preserves each source audit's status and does not soften a `RequiresReview` result. It also retains the distinction between pairwise parent intersection sum and union volume. This is a typed aggregation adapter only: the host must still execute the geometry audits and ensure that all four inputs belong to the same weld/model revision before calling it. The report validator rejects non-finite metric values and duplicate/missing sections.


### Per-weld network audit attribution

Use `build_weld_production_report_for_weld` when producing a report for an individual `WeldId`. Network-mitre evidence is filtered to junction sides that actually reference that weld; a failing, unrelated junction elsewhere in the network no longer contaminates this weld's report. Conversely, a weld with no matching network junction is explicitly marked `RequiresReview` rather than silently inheriting the network's global status. The adapter records only that weld-side volume/removal/fragment metrics and retains junction-indexed reasons for its matching junctions. Junction indices refer to the source audit ordering, not persistent junction identifiers.


### Immutable production-report archive and model freshness

The report sidecar now has a versioned archive envelope (`WeldProductionReportArchive`) that associates each immutable report snapshot with a project ID and source document while preserving the editable `WeldProject` schema. Append rejects duplicate report IDs and duplicate project/document/weld/model-revision snapshots; existing entries are never overwritten. JSON save/load validates every nested report and the archive schema.

Before displaying or using a historical report, call `weld_production_report_freshness(report, current_model_revision)`. Only an exact non-empty revision match is `Current`; changed or unavailable revisions become `StaleRequiresReview`. The archive deliberately does not calculate the model hash: the host must supply a deterministic revision derived from the actual source model and relevant geometry/configuration inputs. A filename or modification timestamp alone is not a safe geometry revision. This is a history/freshness boundary, not a manufacturing release.


### Deterministic model revision and report history lookup

`compute_model_revision` creates a SHA-256 revision token over three length-prefixed inputs: exact source STEP/RVM file bytes, a canonical JSON serialization of the weld project (members and welds sorted by stable IDs), and caller-supplied geometry/import configuration bytes. The token includes the revision schema prefix. `compute_model_revision_from_file` is the file-backed convenience API. Empty source bytes and empty configuration identities are rejected.

The configuration bytes must encode every setting that can change imported geometry or weld audit results, including unit normalization, importer/converter version, geometry healing policy, and relevant recognition/build tolerances. The host must also ensure the weld project reflects the same source model. The function does not hash transient OCCT topology IDs, display names as identity, file timestamps, or tessellation output. It computes a reproducible content identity; it does not prove model authenticity.

The archive now exposes `weld_production_report_history`, `latest_weld_production_report`, and `latest_weld_production_report_freshness`. Queries are scoped by project ID, source document, and WeldId. “Latest” means most recently appended archive entry; it does not infer chronology from opaque report IDs or revision strings. A stale latest snapshot remains stale even if an older snapshot happens to match the current revision.


### MYcad desktop review-panel integration

The desktop weld panel now owns an in-memory production-report archive, can load/save its validated JSON sidecar, and displays the latest archived report's freshness per WeldId. The user can refresh the current revision fingerprint from the loaded source file plus the editable weld project. Loading another model, loading another weld project, running recognition, or editing weld-review fields invalidates the cached revision so the UI reports freshness as unknown until refreshed.

The current desktop integration is intentionally conservative: it does not fabricate audit sections or create a “passed” production report. A report can only be appended once the host has real root-continuity, parent-interference, mitre-fitup and network-mitre audit results. The UI currently provides archive persistence and history/freshness display; automatic report generation and live execution of those four audits remain follow-up integration work.

For archive lookup, the desktop currently scopes entries by archive ID and the full loaded source path. Projects that need portable cross-machine identity should replace this host-level scope with a persisted project UUID and a stable source-document identity.


### Revision-gated production report creation and audit detail UI

The host can now call `append_weld_production_report_from_geometry_audits` with the four typed audit results and both the revision measured by those audits and the host's current model revision. The operation rejects empty or mismatched revisions before building the report, then appends only after report and archive validation succeed. It is transactional with respect to the archive: a stale-evidence rejection or report/archive error does not append a partial entry.

The desktop review panel expands the latest report into its individual audit sections, numeric metrics, evidence references, findings and missing required sections. It still does not synthesize root samples, parent B-Rep intersections, reviewed mitre face correspondences or network execution results. Those must be produced by the real geometry workflow and supplied to the typed append API; until then no report is generated or marked as passed.


### Persistent reviewed weld B-Rep artifacts

The `geometry_artifact` module persists the actual OCCT geometry returned by a
review-gated build: one nominal bead followed by every retained fragment after
parent-member clearance trimming. A JSON manifest records the weld ID, stable
parent-member IDs, model revision, explicitly confirmed side, selected frame
axes, leg size, volume audit values, fragment count, and B-Rep filename.
Loading restores the nominal bead and trimmed fragments in that exact order
and rechecks B-Rep validity, solid count, and recorded volumes.

The manifest deliberately does not persist OCCT face/edge indices. Those are
session-local topology details, not stable identities. Artifact filenames are
validated as single path components to prevent a manifest from escaping its
artifact directory. A geometry artifact is not a manufacturing approval and
must be treated as stale whenever its recorded model revision differs from
the current source model revision. The host application still needs to provide
a user-reviewed frame/side and explicitly invoke the save/load API; this
storage layer does not infer weld orientation or silently regenerate geometry.


The host can create the manifest with `manifest_from_reviewed_straight_fillet` directly from the accepted `WeldRecord`, the exact `FilletFrame` passed to the builder, and its `ReviewedWeldGeometry` result. This avoids manually copying member IDs, side, leg size, volume values, and fragment counts into persistence metadata. The helper rejects non-fillet sizes and ambiguous/both-side weld records. Artifact and weld identifiers are restricted to safe filename characters, and existing artifact targets are not overwritten.


The host-side one-call adapter `build_and_persist_reviewed_straight_fillet` now combines the existing Accepted-only builder with manifest creation and B-Rep persistence. The host must still resolve exactly the intended A/B parent solids from stable member identities and explicitly supply the selected frame and current model revision. The adapter will not choose a frame, merge fragmented member solids, or overwrite an existing artifact. It returns artifact paths and measured volume/fragment metadata for the UI to report.


### Weld B-Rep artifact integrity (schema v2)

The geometry artifact manifest now stores the SHA-256 digest of the exact serialized B-Rep stream. The digest is computed from the nominal bead plus retained fragments in their persisted order; save recomputes and compares it before committing files, and load checks it before asking OCCT to decode the B-Rep. A checksum mismatch is a hard restore error, even if a replacement shape happens to have the same solid count and volume. Schema v2 intentionally rejects older schema-v1 manifests rather than silently treating artifacts without a digest as verified. Temporary-file cleanup is attempted on write/rename failures; the two-file commit is rollback-protected but is not a filesystem-wide atomic transaction.


### MYcad desktop weld B-Rep workflow

The desktop review panel now exposes a guarded straight-fillet workflow:

1. Load a model with exact B-Rep solids and run weld recognition.
2. Complete weld size/side metadata, explicitly accept the record, and refresh the model revision fingerprint after the project change.
3. Use **Analyze B-Rep section direction**. The host resolves each referenced member to exactly one source solid, reruns edge/planar-face evidence for that pair, matches the persistent weld path geometrically, and requires exactly one evidence path. It derives four frame hypotheses from the two actual planar face normals. Each candidate leg direction is the plate-plane direction perpendicular to the seam (`seam tangent × face normal`), not the face normal itself. The selection remains explicitly unset until the user chooses one; there is no default first hypothesis.
4. Choose one of the four displayed A/B leg-direction hypotheses and invoke **Build and archive B-Rep**. The domain adapter rechecks the Accepted gate and member A/B ordering, builds and parent-trims the solid, and writes a revision-specific artifact.
5. Refresh the model revision fingerprint and use **Restore weld geometry** to select the JSON manifest. The host verifies checksum, model revision, weld/member identities, and unique source B-Rep member resolution before adding all trimmed fragments to the viewport. Tessellation is prepared for every fragment before the viewport is mutated; a tessellation failure leaves the viewport unchanged.

Restored weld fragments are tagged as display overlays and excluded from subsequent source-member recognition, so they cannot become false parent members. The current host UI supports only straight, open-path, planar edge/face fillet candidates with a single exact B-Rep solid per member. Curved, butt/edge-edge, fragmented-member, non-orthogonal, or ambiguous-evidence cases are rejected or remain review-only. Restored geometry is displayed as separate solids; it is not fused into parent members. The nominal untrimmed bead is retained in the artifact for audit but only parent-trimmed fragments are displayed.

This UI path has not been compiled or exercised in this development pass. In particular, runtime behavior of the OCCT edge/face topology-ID lookup and the GUI event flow remains unverified.
