fn main() {
    // OCCT Font_FontMgr uses the Windows registry API from Advapi32.
    // Emit the system library for this crate and its test harness.
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        println!("cargo:rustc-link-lib=Advapi32");
    }
}
