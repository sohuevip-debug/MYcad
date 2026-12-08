# Navifuse RVM importer

Navifuse uses the Rust implementation [sohuevip-debug/rvm-rs](https://github.com/sohuevip-debug/rvm-rs), pinned to commit `75cdaefb9c4141a82466938403464e4486520784`.

- RVM binary parsing runs in-process through the `rvm-rs` library; there is no .NET worker or external `rvmparser.exe`.
- The importer traverses the parser's `Store` and tessellates each geometry directly into Navifuse's `cadrum::Mesh`.
- Group translations are accumulated while traversing the scene hierarchy; primitive transforms, triangle indices, normals, bounds, and RGB colors are transferred to Navifuse.
- Matching `.att` and `.txt` sidecars are read and attached to matching group nodes.
- Geometry connection/alignment processing in upstream `rvm-rs` is not complete and is not currently used by this importer.

## Upstream status and caveats

The upstream project documents an MIT license, but its GitHub repository currently has no detectable `LICENSE` file. Confirm the licensing terms with the upstream author before redistributing builds that include this dependency.

The Rust fork now contains corrected chunk-header and record parsing based on the reference C++ parser, with regression coverage for the bundled RVM fixtures. The parser is still being validated against production plant models; connection/alignment processing is not yet enabled in this importer.

The Windows build no longer bundles a separate RVM parser executable.
