# MYcad
Minimal Windows MFC + OCCT desktop CAD shell.

## UI
- One 文件 ribbon with only 打开 and 保存
- Left model structure tree; center OCCT 3D viewport; right model properties
- Bottom log output and copyright/status strip

STEP (.step/.stp) is the initial exchange format. Opening transfers STEP root shapes into the viewer and adds tree items. Saving exports loaded shapes to STEP.

## Build
Extract `occt-combined-release-no-pch.zip` to a stable path, then run in a VS 2022 x64 developer environment:

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DOCCT_ROOT="C:/SDK/OCCT-8.0.2"
cmake --build build --config Release
```

MFC must be installed in Visual Studio. Match OCCT and MYcad architecture, MSVC toolset and runtime configuration.

## Static library preference
Static OCCT archives are preferred when the SDK actually provides them. A Windows `.lib` beside a matching `.dll` is generally an import library, not a static archive. The combined release binary package may contain shared runtime binaries. If static archives are absent, build OCCT 8.0.2 from source with shared libraries disabled (OCCT CMake option `BUILD_LIBRARY_TYPE=Static`) and configure against that installation. If a required OCCT module or third-party dependency has no static build, use its matching shared library only. Never mix binaries from different OCCT builds/toolsets.

This release-only SDK does not provide a matching Debug build. Runtime acceptance must be done on Windows with the selected OCCT package and real STEP files.
