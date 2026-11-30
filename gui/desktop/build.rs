fn main() {
    // WebKitGTK's calls into these resolve to the executable's definitions
    // (src/display_link.rs) only when the executable exports them.
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("linux") {
        for symbol in [
            "gdk_monitor_get_width_mm",
            "gdk_monitor_get_height_mm",
            "drmModeGetConnector",
            "drmWaitVBlank",
        ] {
            println!("cargo:rustc-link-arg-bins=-Wl,--export-dynamic-symbol={symbol}");
        }
    }
    tauri_build::build()
}
