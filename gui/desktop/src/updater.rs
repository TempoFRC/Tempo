// Release updates for the desktop editor.
//
// The page asks once at startup (web/src/features/updates/). The shell reads
// the signed manifest named by `plugins.updater` in tauri.conf.json and keeps
// the update it found until the page asks to install it. Only bundles the
// updater can replace in place install: the NSIS installer's copy on Windows,
// the AppImage on Linux and the .app on macOS. The portable exe and the .deb
// report the new version for a manual download instead.

use std::sync::Mutex;

use serde::Serialize;
use tauri::utils::config::BundleType;
use tauri::Manager as _;
use tauri_plugin_updater::{Update, UpdaterExt as _};

#[derive(Default)]
pub(crate) struct PendingUpdate(Mutex<Option<Update>>);

#[derive(Serialize, Debug, PartialEq)]
#[serde(rename_all = "camelCase")]
pub(crate) struct AvailableUpdate {
    version: String,
    /// false when this copy cannot replace itself and the page offers the download page.
    installs: bool,
}

/// Whether the running copy is one the updater can replace in place.
fn installs_in_place(bundle: Option<BundleType>) -> bool {
    match bundle {
        // NSIS writes uninstall.exe beside the exe it installs. The portable
        // exe is the same binary copied out of the build, with no uninstaller.
        Some(BundleType::Nsis) => std::env::current_exe()
            .ok()
            .and_then(|exe| Some(exe.parent()?.join("uninstall.exe").is_file()))
            .unwrap_or(false),
        // the updater rewrites the file named by $APPIMAGE.
        Some(BundleType::AppImage) => std::env::var_os("APPIMAGE").is_some(),
        Some(BundleType::App) => true,
        _ => false,
    }
}

/// The newer release, if any. Debug builds never check: their version is the
/// placeholder in tauri.conf.json and every release would look newer.
#[tauri::command]
pub async fn check_update(app: tauri::AppHandle) -> Result<Option<AvailableUpdate>, String> {
    if cfg!(debug_assertions) {
        return Ok(None);
    }
    let found = app
        .updater()
        .map_err(|e| e.to_string())?
        .check()
        .await
        .map_err(|e| e.to_string())?;
    let Some(update) = found else {
        return Ok(None);
    };
    let available = AvailableUpdate {
        version: update.version.clone(),
        installs: installs_in_place(tauri::utils::platform::bundle_type()),
    };
    if available.installs {
        *app.state::<PendingUpdate>().0.lock().unwrap() = Some(update);
    }
    Ok(Some(available))
}

/// Download, verify and install the update `check_update` found, then
/// restart. The Windows installer closes and reopens the app itself.
#[tauri::command]
pub async fn install_update(app: tauri::AppHandle) -> Result<(), String> {
    let update = app
        .state::<PendingUpdate>()
        .0
        .lock()
        .unwrap()
        .take()
        .ok_or("No update is ready to install.")?;
    update
        .download_and_install(|_, _| {}, || {})
        .await
        .map_err(|e| e.to_string())?;
    app.restart();
}

#[cfg(test)]
mod tests {
    use super::{installs_in_place, AvailableUpdate};
    use tauri::utils::config::BundleType;

    #[test]
    fn packages_without_an_in_place_updater_only_report() {
        assert!(!installs_in_place(None));
        assert!(!installs_in_place(Some(BundleType::Deb)));
        assert!(!installs_in_place(Some(BundleType::Rpm)));
        assert!(!installs_in_place(Some(BundleType::Msi)));
        // the test binary has no uninstall.exe beside it.
        assert!(!installs_in_place(Some(BundleType::Nsis)));
        assert!(installs_in_place(Some(BundleType::App)));
    }

    #[test]
    fn the_page_reads_camel_case() {
        let json = serde_json::to_value(AvailableUpdate {
            version: "1.2.3".into(),
            installs: true,
        })
        .unwrap();
        assert_eq!(
            json,
            serde_json::json!({ "version": "1.2.3", "installs": true })
        );
    }
}
