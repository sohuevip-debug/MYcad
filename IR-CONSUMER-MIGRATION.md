# cad-IR unified consumption chain

Audit snapshot: Navifuse `main` after direct RVM, RVT, VUE and NWD/NWC adapters and removal of the abandoned cadmpeg path.

## Target architecture

```text
RVM / RVT / VUE / NWD / NWC / STEP / GLB
        |
        v
format-specific parser + existing Parser-to-IR adapter
        |
        v
cad_ir::Document
  Mesh / BRep / Hybrid
        |
        v
one Navifuse cad-ir-consumer
        |
        v
single OCCT / viewport hand-off
```

- `cad-IR` owns the format-neutral `Document`, the Mesh/BRep/Hybrid data contract, topology/identity/mapping validation, and importer-side construction helpers such as `DocumentBuilder`.
- Format-specific Parser-to-IR adapters remain with their parser repositories (for example `rvm-rs`, `vue-rs`, `nwdc-rs`, and `rvt-rs`). Reuse these existing adapters; do not duplicate them in Navifuse.
- `cad-IR` remains kernel-neutral and does not own OCCT handles or frontend scene objects. Navifuse owns exactly one format-neutral consumer/OCCT integration point.
- The consumer dispatches only on IR representation (Mesh, BRep, Hybrid), never on source format. It must preserve the same geometry identity and explicit mesh-to-topology mappings for Hybrid data.
- Main-program file dispatch selects a parser adapter only; every imported document converges on `consume_ir_document(&document)`.
- `mycad-coordination` remains a business/analysis layer, not another import bridge or IR consumer.
- Inventor is deferred until a dedicated `inventor-rs` parser exists. Do not work on the old Inventor adapter now.
- cadmpeg/MPEG is not part of this architecture and has been removed from the Navifuse workspace and source tree.

## Current migration status

| Area | Status | Notes |
|---|---|---|
| Single consumer | Complete at source level | One crate at repository root: `cad-ir-consumer/`; old nested path removed. |
| NWD/NWC | Direct Document path | Uses `nwdc-rs::ir_bridge::read_into_ir`; removed old `ImportedModel` path and its Cadrum dependency. |
| VUE | Direct Document path | Uses `vue-rs::ir_bridge::read_file_into_ir`; removed old visitor/mesh-flattening path and its Cadrum dependency. |
| RVM | Direct Document path | Parses into `rvm_rs::Store`, attaches ATT/TXT sidecars, then uses `rvm_rs::ir_adapter::import_store`; no intermediate `ImportedModel`. |
| RVT | Direct Document path | Converts the current rvt-rs GLB display export into IR while preserving glTF node hierarchy, local transforms, shared mesh references and PBR materials. The exporter path is a recovered display snapshot, not source-exact Revit B-Rep. |
| Coordination | Legacy DTO decoupled | Removed the unused `ModelGeometry::from_imported` compatibility constructor; coordination consumes borrowed mesh views and IR metadata APIs. |
| Legacy `mycad-import-types` | Removed | No active importer or coordination crate needs the legacy DTO; the abandoned cadmpeg importer and the package have both been removed. |
| STEP | Not yet unified | `open_step` remains on the separate OCCT path; it must become a parser-to-IR adapter and converge on the same consumer. |
| Mesh consumer | Implemented | The current consumer materializes Mesh data for the viewport. |
| B-Rep consumer | Handoff inventory implemented; OCCT Shape construction incomplete | The single consumer now emits placed exact-geometry references keyed by GeometryId, preserving world transform, known unit scale and B-Rep topology counts. The frontend retains these references alongside the original Document. This is not yet an OCCT TopoDS_Shape. |
| Hybrid consumer | Handoff inventory implemented; OCCT Shape construction incomplete | The single consumer emits Hybrid references and reports triangle/vertex/edge mapping coverage. The display mesh continues through the existing mesh path; exact topology remains in the retained Document. The consumer does not fabricate missing mappings or claim the exact side is already an OCCT shape. |

## Important fidelity boundaries

- RVM units are supplied by the parser adapter as metres; Navifuse does not infer a different unit.
- RVT currently passes through rvt-rs's GLB export. The GLB contract converts Revit feet to metres and +Z-up to glTF +Y-up. This path preserves the recovered display scene, but it does not reconstruct native Revit database semantics or exact B-Rep.
- Standalone GLB has no dedicated `SourceFormat` variant in the current IR schema, so its source format remains `Unknown`; glTF length units are metres.
- Mesh source-face identity is left unspecified where the parser/exporter does not provide stable source-face IDs. No face identity is fabricated.
- Shared glTF mesh primitives are cached by source mesh/primitive and referenced from multiple IR nodes rather than duplicated.
- Unknown units or unsupported representations must remain explicit; do not guess millimetres or label a mesh approximation as exact B-Rep.
- A Hybrid geometry is one geometry definition containing both representations, not two unrelated models. Its topology mapping must remain attached when it reaches the consumer.

## Remaining work, in order

1. Implement the actual OCCT shape-construction backend for B-Rep references emitted by the single consumer, reusing the existing cad-IR topology descriptors; do not add another bridge or consumer.
2. Extend the same OCCT hand-off to Hybrid while preserving its explicit mesh-to-topology maps and current mesh display path.
3. Convert STEP assembly hierarchy, reusable definitions, placements, materials and exact geometry into `cad_ir::Document`; route it through the same consumer instead of the long-term separate STEP display path.
4. Review the RVT GLB-to-IR mapping against representative RVT/GLB fixtures, especially transform composition, repeated mesh instances, material assignment and unit orientation.
5. Audit the remaining active parser adapters against their declared IR capabilities and preserve unsupported source data as explicit diagnostics/native attributes rather than fabricating geometry.
6. Perform real-file validation and compile only after explicit user authorization.

## Verification boundary

The repository changes above were made by static source inspection and GitHub file updates. No `cargo build`, `cargo check`, tests, or GitHub Actions workflow was run. Compilation and real-file behavior remain unverified until explicitly authorized.
