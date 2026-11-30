// Windows release builds use the GUI subsystem without a separate console window.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

fn main() {
    app_lib::run();
}
