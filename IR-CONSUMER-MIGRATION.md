# cad-IR consumer migration audit

Audit snapshot: `Navifuse/main` at `2ec8af75a925ca8952e9dbd059ce71c21117cad8`.

## Current implementation (verified)

The desktop application has not yet switched to the common IR:

1. `src/main.rs` selects `mycad_import_nwd`, `mycad_import_vue`,
   `mycad_import_rvm`, or `mycad_import_rvt` from the file extension.
2. Those loaders return `Vec<mycad_import_types::ImportedModel>`.
3. `ImportedModel` already contains a Cadrum `Mesh`, display hierarchy
   strings/keys and bounds. The per-format loaders therefore perform parsing,
   hierarchy projection, tessellation and display-mesh construction before
   the common application path sees the data.
4. The application converts those values directly into its `ModelItem`,
   mesh and GPU-vertex caches. There is no `cad_ir::Document` in this
   hand-off.
5. The root `Cargo.toml` declares a workspace `mycad-ir` dependency pinned
   to `721792cc17db66117da3aba2f673655ddc066ca2`, but the current application
   and workspace members do not consume that dependency.

The current `mycad-import-nwd`, `mycad-import-rvm`, `mycad-import-vue`
and `mycad-import-rvt` crates depend on Cadrum and return the transitional
render DTO. Their parser revisions are also behind the latest parser-side
adapter work. The separate parser repositories now contain or expose
Parser-to-IR adapters, but Navifuse has not wired those adapters into its
loading path.

This is an integration gap, not a reason to add more format-specific
MYcad consumer bridges.

## Required target architecture

```text
NWD/NWC parser ── NWD Parser-to-IR adapter ──┐
RVT parser ────── RVT Parser-to-IR adapter ──┤
VUE parser ────── VUE Parser-to-IR adapter ──┼──> cad_ir::Document
RVM parser ────── RVM Parser-to-IR adapter ──┤
Inventor parser ─ Inventor Parser-to-IR adapter (paused)
                                             |
                                             v
                               one Navifuse IR Consumer
                                             |
                         +-------------------+-------------------+
                         v                                       v
                 Cadrum display meshes                    OCCT exact geometry
                         |                                       |
                         +-------------------+-------------------+
                                             v
                                    Navifuse scene/UI
```

- Parser-to-IR adapters remain format-specific and live with their parser
  integrations. They must not depend on Navifuse or Cadrum.
- Navifuse owns exactly one generic IR Consumer. It consumes only
  `cad_ir::Document`, not NWD/RVT/VUE/RVM parser types.
- The consumer derives render caches from IR geometry, hierarchy,
  occurrence transforms and effective material assignments. It must not
  mutate or replace the source `Document`.
- Navifuse retains the `Document` as the semantic source of truth; meshes,
  bounds and GPU vertices are disposable projections.
- Mesh, B-Rep and Hybrid representations remain distinct. The display path
  may use a mesh projection; exact B-Rep consumption belongs in the
  Navifuse/OCCT frontend chain and must not be faked by relabelling a mesh.
- Repeated placements may create separate render instances, but must continue
  to reference shared IR geometry rather than duplicate the source geometry.
- File-extension dispatch chooses only the parser/adapter entry point. It
  must converge to the same generic consumer call.

## Migration order

1. Pin the Navifuse workspace to the current `cad-IR/main` revision and add
   one `mycad-ir-consumer` crate.
2. Define the consumer contract for hierarchy traversal, transform
   composition, shared geometry/instances, mesh material resolution,
   diagnostics and unsupported B-Rep-only geometry.
3. Switch NWD/NWC to the existing NWD Parser-to-IR adapter and pass its
   `Document` to the generic consumer.
4. Switch RVM and VUE to their existing Parser-to-IR adapters.
5. Switch RVT to the `rvt-rs/bridges/mycad-ir` adapter.
6. Remove the transitional direct-to-Cadrum conversion from each format
   loader only after its IR path is verified. Keep Inventor paused.

## Acceptance criteria

- No format loader returns a Cadrum `Mesh` or `ImportedModel`.
- The application stores the imported `cad_ir::Document` and uses one
  consumer entry point for every migrated format.
- Geometry definitions remain shared; placement transforms are composed once.
- Effective materials respect triangle/subentity, occurrence and geometry
  assignment precedence.
- Semantic relationships and source identities remain available to the UI,
  clash workflow, selection and coordination tools.
- Unsupported representations and parser diagnostics are reported rather than
  silently discarded.
- Real-file checks and compilation are run only when explicitly authorized.
