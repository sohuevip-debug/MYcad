# MYcad Windows build output

The Windows x64 GitHub Actions workflow builds the optimized executable and stages it here:

- `mycad.exe` — release executable copied from `target/release/mycad.exe`
- `BUILD_INFO.txt` — source commit, workflow run, build profile, and target triple

The generated executable and build information are published together as the
`mycad-windows-x64` Actions artifact. They are intentionally not committed as
binary files; download the artifact from the successful workflow run.

The workflow runs both `cargo check` and `cargo build --release`. A successful
check alone is not treated as a successful executable build.
