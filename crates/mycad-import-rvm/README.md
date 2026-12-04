# MYcad RVM importer

MYcad uses the Rust implementation [happyrust/rvm-rs](https://github.com/happyrust/rvm-rs), pinned to commit `0dcc1c47df8816045e155adaf408f9f1153d3158`.

- RVM binary parsing runs in-process through the `rvm-rs` library; there is no .NET worker or external `rvmparser.exe`.
- The importer traverses the parser's `Store` and tessellates each geometry directly into MYcad's `cadrum::Mesh`.
- Group translations are accumulated while traversing the scene hierarchy; primitive transforms, triangle indices, normals, bounds, and RGB colors are transferred to MYcad.
- Matching `.att` and `.txt` sidecars are read and attached to matching group nodes.
- Geometry connection/alignment processing in upstream `rvm-rs` is not complete and is not currently used by this importer.

## Upstream status and caveats

The upstream project documents an MIT license, but its GitHub repository currently has no detectable `LICENSE` file. Confirm the licensing terms with the upstream author before redistributing builds that include this dependency.

An upstream pull request is still open for parser/export correctness fixes. This importer avoids the upstream GLTF exporter, including its known multi-geometry-per-node export path, by converting the parsed Store directly. The parser's fallback behavior for unsupported geometry kinds remains an upstream limitation and must be validated against production RVM files.

The Windows build no longer bundles a separate RVM parser executable.
