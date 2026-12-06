fn main() {
    // OCCT static toolkits reference Windows registry APIs (RegOpenKeyExA,
    // RegEnumValueA, RegCloseKey), which are provided by Advapi32.lib.
    // MSVC does not implicitly link this system library.
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        println!("cargo:rustc-link-lib=dylib=Advapi32");
    }
}
