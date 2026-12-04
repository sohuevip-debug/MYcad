# MYcad RVM importer

This crate adapts the upstream [cdyk/rvmparser](https://github.com/cdyk/rvmparser) AVEVA PDMS RVM reader.

- The upstream parser is C++ and is built as a small native Windows executable by the Windows workflow.
- This Rust crate invokes it to produce GLB, then reuses the shared glTF-to-MYcad mesh adapter.
- Matching `.att` and `.txt` attribute sidecars are passed to the parser when present.
- The .NET 8 RvmSharp worker has been removed from the build and runtime path.
- The upstream parser is MIT licensed; see `licenses/rvmparser-MIT.txt`.

The executable is packaged at `workers/rvm/rvmparser.exe` beside MYcad. This is a native C++ helper process, not a pure-Rust in-process parser yet. The crate boundary keeps that implementation replaceable by an FFI/in-process adapter later.
