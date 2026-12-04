# MYcad

MYcad is transitioning to a Rust desktop CAD application built around **egui 0.38** and **cadrum 0.9** (headless, statically linked OpenCASCADE).

## Current Rust application

- Native desktop shell using eframe / egui
- File menu and toolbar
- Resizable model tree and properties panels
- Output log and status bar
- STEP import and export through cadrum
- CAD-style isometric model preview generated from cadrum tessellation
- Mouse-wheel zoom and drag pan

The viewport currently uses cadrum's projected mesh scene rendered by egui's painter. This is an initial functional viewport, not yet a full interactive 3D camera or face/edge selection system. A dedicated wgpu 3D renderer is a later milestone.

## Build (Windows x64 MSVC)

Install Rust 1.95 or newer and the Visual Studio 2022 C++ build tools. cadrum downloads its matching prebuilt OCCT package for supported Windows targets.

```powershell
cargo check
cargo run --release
```

## Current scope

The first Rust milestone focuses on the desktop shell, STEP document flow, model tree, basic properties, and a visible CAD model. DWG/DXF import/export, sketching, parametric feature history, exact topological picking, and the dedicated wgpu viewport are not implemented yet.

## Legacy source

The previous MFC + OCCT implementation remains in the repository for reference but is no longer the primary application entry point. The Rust binary is built from `src/main.rs`.

## Licensing

MYcad's Rust application code is MIT licensed. cadrum is MIT licensed and statically links OpenCASCADE; applications distributing binaries must also comply with the included OCCT LGPL 2.1 licensing obligations.
