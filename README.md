# Navifuse

Navifuse is a native Rust desktop engineering-model viewer and coordination application built with **egui 0.38**, **wgpu 30**, and **cadrum 0.9.3** (an OpenCASCADE-backed geometry layer).

## Current application

- Native desktop UI with model tree, properties, console, status bar, and resizable panels
- STEP import/export through cadrum
- In-process import adapters for RVM, RVT, VUE, and NWD/NWC (currently using the transitional `ImportedModel` representation)
- Native 3D GPU viewport with shaded geometry, topology edges, depth testing, and face picking
- Model inspection, measurement, clash detection and coordination workflows
- IFC and BCF exchange, clash reports, revision comparison, and TimeLiner-related workflows

The `cad-IR` integration is in progress. The current RVM, RVT, VUE, and NWD/NWC adapters still expose the transitional `ImportedModel` representation; they must be migrated and validated before the application can claim a fully unified `cad-IR Document` pipeline. The `cadmpeg` adapter is excluded from the workspace pending migration, and the Inventor adapter is intentionally paused.

See [IR-CONSUMER-MIGRATION.md](IR-CONSUMER-MIGRATION.md) for the verified hand-off, target architecture, migration order and acceptance criteria.

## Build (Windows x64 MSVC)

Install the Rust toolchain specified by [rust-toolchain.toml](rust-toolchain.toml) (Rust 1.95).

```powershell
cargo check --workspace --all-targets
cargo run --release --bin navifuse
```

The GitHub Actions Windows workflow is manual-dispatch only. It is intentionally not triggered automatically by pushes while source migration and static review are in progress.

## Licensing

The Navifuse project code is licensed under the **PolyForm Noncommercial License 1.0.0**. See [LICENSE](LICENSE) for the complete terms.

This is a noncommercial license, not an OSI-approved open-source license. It does not grant general permission to use, distribute, or modify Navifuse for commercial purposes. Commercial use requires separate permission from the applicable copyright holder. The license's permitted purposes and organization-specific provisions are defined by the license text; do not assume that internal use by a for-profit business is automatically permitted.

Third-party dependencies and bundled components retain their own licenses and obligations. In particular, review the licenses of cadrum, OpenCASCADE, cad-IR, and each format parser before redistributing binaries.
