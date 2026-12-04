# MYcad
Minimal Windows MFC + OCCT 8.0.2 desktop CAD shell.

## UI
- One 文件 ribbon with only 打开 and 保存
- Left model structure tree; center OCCT 3D viewport; right model properties
- Bottom log output and copyright/status strip

STEP (.step/.stp) is the initial exchange format. Opening transfers STEP root shapes into the viewer and adds tree items. Saving exports loaded shapes to STEP.

## Build
Extract `occt-combined-release-no-pch.zip` to a stable path. In a VS 2022 x64 developer environment:

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DOCCT_ROOT="C:/SDK/OCCT-8.0.2" -DMYCAD_OCCT_LINKAGE=STATIC
cmake --build build --config Release
```

MFC is configured for static linking. Match OCCT and MYcad architecture, MSVC toolset and runtime configuration.

## OCCT static-first policy
The default is `MYCAD_OCCT_LINKAGE=STATIC`. This expects `OpenCASCADEConfig.cmake` to describe a genuine static OCCT build. A Windows `.lib` beside a matching `.dll` is generally an import library, not a static archive. If the selected combined binary SDK contains only shared OCCT binaries, configure with `-DMYCAD_OCCT_LINKAGE=AUTO` to use the libraries exported by that SDK as the fallback.

If static OCCT is required, build OCCT 8.0.2 from source with shared libraries disabled (OCCT CMake option `BUILD_LIBRARY_TYPE=Static`), install it, and point `OCCT_ROOT` / `OpenCASCADE_DIR` to that installation. If a required OCCT module or third-party dependency has no static build, use its matching shared library only. Never mix binaries from different OCCT builds/toolsets.

The selected release-only SDK does not provide a matching Debug build. Runtime acceptance must be performed on Windows with the chosen OCCT package and representative STEP files.
