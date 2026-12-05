fn main() {
    // cadrum's Windows OCCT build uses Font_FontMgr, which calls the
    // Windows registry API. Keep this system dependency explicit for
    // downstream test binaries as well as the application.
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        println!("cargo:rustc-link-lib=dylib=Advapi32");
    }
}
