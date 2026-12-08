# cad-IR unified consumption chain

Audit snapshot: Navifuse `main` after the RVM, RVT, VUE and NWD/NWC adapter migrations.

## Target architecture

```text
RVM / RVT / VUE / NWD / NWC / GLB
        |
        v
format-specific parser adapters
        |
        v
cad_ir::Document
        |
        v
one root-level cad-ir-consumer
        |
        v
Navifuse scene / coordination / viewport
```

- Parser adapters are format-specific and only translate source data into `cad_ir::Document`.
- RVM/VUE/NWD parser adapter dependencies are pinned to the same `cad-IR` revision (`c87db938729053aa2c2d5e8736c324a5889d1707`) as the Navifuse workspace, so their public `Document` types share one crate revision.
- `cad-ir-consumer/` is the only format-neutral consumer. It has no dependency on source parser crates.
- Main-program file dispatch selects an adapter only; every migrated document converges on `consume_ir_document(&document)`.
- `mycad-coordination` remains a business/analysis layer, not another import bridge or IR consumer.
- Inventor remains explicitly paused and excluded from the workspace.

## Current migration status

| Area | Status | Notes |
|---|---|---|
| Single consumer | Complete at source level | One crate at repository root: `cad-ir-consumer/`; old nested path removed. |
| NWD/NWC | Direct Document path | Uses `nwdc-rs::ir_bridge::read_into_ir`; removed old `ImportedModel` path and its Cadrum dependency. |
| VUE | Direct Document path | Uses `vue-rs::ir_bridge::read_file_into_ir`; removed old visitor/mesh-flattening path and its Cadrum dependency. |
| RVM | Direct Document path | Parses into `rvm_rs::Store`, attaches ATT/TXT sidecars, then uses `rvm_rs::ir_adapter::import_store`; no intermediate `ImportedModel`. |
| RVT | Direct Document path | Converts the current rvt-rs GLB display export into IR while preserving glTF node hierarchy, local transforms, shared mesh references and PBR materials. The exporter path is a recovered display snapshot, not source-exact Revit B-Rep. |
| Coordination | Legacy DTO decoupled | Removed the unused `ModelGeometry::from_imported` compatibility constructor; coordination consumes borrowed mesh views and IR metadata APIs. |
| Legacy `mycad-import-types` | Retained only for excluded adapter | The excluded cadmpeg adapter still references this package. Do not delete it until cadmpeg is migrated or removed from that dependency. |
| STEP | Not yet unified | `open_step` remains on the separate OCCT path. |
| OCCT B-Rep consumption | Not complete | The current viewport consumer can display IR mesh representations; B-Rep-only geometry still needs the Navifuse/OCCT frontend path. |

## Important fidelity boundaries

- RVM units are supplied by the parser adapter as metres; Navifuse does not infer a different unit.
- RVT currently passes through rvt-rs's GLB export. The GLB contract converts Revit feet to metres and +Z-up to glTF +Y-up. This path preserves the recovered display scene, but it does not reconstruct native Revit database semantics or exact B-Rep.
- Standalone GLB has no dedicated `SourceFormat` variant in the current IR schema, so its source format remains `Unknown`; glTF length units are metres.
- Mesh source-face identity is left unspecified where the parser/exporter does not provide stable source-face IDs. No face identity is fabricated.
- Shared glTF mesh primitives are cached by source mesh/primitive and referenced from multiple IR nodes rather than duplicated.
- Unknown units or unsupported representations must remain explicit; do not guess millimetres or label a mesh approximation as exact B-Rep.

## Remaining work, in order

1. Review the RVT GLB-to-IR mapping against representative RVT/GLB fixtures, especially transform composition, repeated mesh instances, material assignment and unit orientation.
2. Complete STEP-to-IR integration without creating a second consumer; keep OCCT as the source parser/kernel adapter.
3. Complete the single consumer's B-Rep/Hybrid hand-off to the Navifuse OCCT frontend. Do not tessellate or relabel exact geometry inside a format-specific adapter merely to make it display.
4. Migrate or remove the excluded cadmpeg adapter's dependency on `mycad-import-types`; only then remove the legacy package.
5. Perform real-file validation and compile only after explicit user authorization.

## Verification boundary

The repository changes above were made by static source inspection and GitHub file updates. No `cargo build`, `cargo check`, tests, or GitHub Actions workflow was run. Compilation and real-file behavior remain unverified until explicitly authorized.
