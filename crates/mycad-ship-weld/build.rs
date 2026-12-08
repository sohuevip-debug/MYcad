fn main() {
    // cadrum's static OCCT build references HLR symbols from visualization
    // objects. Keep the toolkit explicit for downstream test binaries.
    // Font_FontMgr also calls the Windows registry API.
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        println!("cargo:rustc-link-lib=static=TKHLR");
        println!("cargo:rustc-link-lib=dylib=Advapi32");
    }
}
