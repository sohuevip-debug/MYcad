# MYcad Windows build output

This directory contains the latest successfully built Windows x64 release:

- `mycad.exe` — optimized desktop GUI application
- `BUILD_INFO.txt` — source commit, workflow run, target and build timestamp
- `run-with-log.bat` — launches MYcad and prints startup diagnostics if it exits

The Windows GitHub Actions workflow runs `cargo check` and `cargo build --release`.
After a successful release build, it commits the executable and build information
back into this directory on `main`, and also publishes the `mycad-windows-x64`
workflow artifact.

The generated binary is intentionally tracked here so it is directly available
from the repository instead of existing only in the temporary Actions runner.
