# MYcad

MYcad is a native Rust desktop CAD application built on **egui 0.38**, **wgpu 30**, and **cadrum 0.9.2** (headless OpenCASCADE geometry kernel).

## Current application

- Native desktop UI: menu, toolbar, resizable model tree, properties, console, and status bar
- STEP import/export through cadrum
- Native 3D GPU viewport rendered through eframe's WGPU paint-callback path
- 3D perspective camera with orbit, pan, zoom, fit-all, and standard orthographic-like views
- GPU depth testing for shaded solids and topology edges
- Face picking using a 3D ray/triangle intersection test
- Model properties: volume, surface area, and bounding box

The viewport consumes cadrum's 3D mesh positions, normals, indices, face IDs, and topological edge polylines directly. It does not use cadrum's 2D projected `Scene2D` pipeline.

## Build (Windows x64 MSVC)

Install Rust 1.95 or newer. cadrum downloads its matching prebuilt OpenCASCADE package for supported Windows targets.

```powershell
cargo check
cargo run --release
```

## Current scope

DWG/DXF import/export, sketching, feature history editing, advanced B-rep edge/face highlighting, snapping, and production-grade selection filters are future work.

## Licensing

MYcad application code is MIT licensed. cadrum is MIT licensed and statically links OpenCASCADE; binary distribution must also comply with the OCCT LGPL 2.1 licensing obligations.
