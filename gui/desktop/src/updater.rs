// Release updates for the desktop editor.
//
// The page asks once at startup (web/src/features/updates/). The shell reads
// the signed manifest named by `plugins.updater` in tauri.conf.json and keeps
// the update it found until the page asks to install it. Only bundles the
// updater can replace in place install: the NSIS installer's copy on Windows,
// the AppImage on Linux and the .app on macOS unless it sits on a read-only
// volume. The portable exe, the .deb and an app run from its disk image
// report the new version for a manual download instead.

use std::path::Path;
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

/// Whether the copy running from `exe` is one the updater can replace in
/// place. `read_only` says whether a folder is on a volume mounted read-only.
fn installs_in_place(
    bundle: Option<BundleType>,
    exe: Option<&Path>,
    read_only: impl Fn(&Path) -> bool,
) -> bool {
    match bundle {
        // NSIS writes uninstall.exe beside the exe it installs. The portable
        // exe is the same binary copied out of the build, with no uninstaller.
        Some(BundleType::Nsis) => exe
            .and_then(|exe| Some(exe.parent()?.join("uninstall.exe").is_file()))
            .unwrap_or(false),
        // the updater rewrites the file named by $APPIMAGE.
        Some(BundleType::AppImage) => std::env::var_os("APPIMAGE").is_some(),
        // The updater moves the running bundle out of its folder and the new
        // one in. A mounted disk image is a read-only volume, and so is the
        // App Translocation path macOS runs a quarantined copy from when it
        // is opened outside Applications. A folder that only refuses the
        // account, as /Applications refuses a standard one, still installs:
        // the updater plugin then asks for an administrator.
        Some(BundleType::App) => exe
            .and_then(app_folder)
            .is_some_and(|folder| !read_only(folder)),
        _ => false,
    }
}

/// The folder holding the `.app` around `exe`:
/// `<folder>/<name>.app/Contents/MacOS/<executable>`.
fn app_folder(exe: &Path) -> Option<&Path> {
    exe.ancestors().nth(4)
}

/// Whether `folder` is on a volume mounted read-only.
#[cfg(unix)]
fn on_read_only_volume(folder: &Path) -> bool {
    use std::os::unix::ffi::OsStrExt as _;
    let Ok(path) = std::ffi::CString::new(folder.as_os_str().as_bytes()) else {
        return false;
    };
    let mut volume = std::mem::MaybeUninit::<libc::statvfs>::uninit();
    // statvfs fills `volume` when it returns 0.
    unsafe {
        libc::statvfs(path.as_ptr(), volume.as_mut_ptr()) == 0
            && volume.assume_init().f_flag & libc::ST_RDONLY != 0
    }
}

#[cfg(not(unix))]
fn on_read_only_volume(_folder: &Path) -> bool {
    false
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
        installs: installs_in_place(
            tauri::utils::platform::bundle_type(),
            std::env::current_exe().ok().as_deref(),
            on_read_only_volume,
        ),
    };
    if available.installs {
        *app.state::<PendingUpdate>().0.lock().unwrap() = Some(update);
    }
    Ok(Some(available))
}

/// Download, verify and install the update `check_update` found, then
/// restart. The Windows installer closes and reopens the app itself. The
/// page is asked to save around the install (`install_between_saves`).
#[tauri::command]
pub async fn install_update(app: tauri::AppHandle) -> Result<(), String> {
    let update = app
        .state::<PendingUpdate>()
        .0
        .lock()
        .unwrap()
        .take()
        .ok_or("No update is ready to install.")?;
    install_between_saves(
        async {
            update
                .download(|_, _| {}, || {})
                .await
                .map_err(|e| e.to_string())
        },
        || crate::close::page_saved(&app),
        |bytes| update.install(bytes).map_err(|e| e.to_string()),
    )
    .await?;
    app.restart();
}

/// The steps of an install, in order. The page keeps taking edits while the
/// download runs, and what ends the app skips the save a closed window gets:
/// the Windows installer exits from inside `install`, and the other systems
/// restart after it. So the page saves before the install and again after.
async fn install_between_saves<Save>(
    download: impl std::future::Future<Output = Result<Vec<u8>, String>>,
    save: impl Fn() -> Save,
    install: impl FnOnce(Vec<u8>) -> Result<(), String>,
) -> Result<(), String>
where
    Save: std::future::Future<Output = ()>,
{
    let bytes = download.await?;
    save().await;
    install(bytes)?;
    save().await;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{install_between_saves, installs_in_place, on_read_only_volume, AvailableUpdate};
    use std::path::Path;
    use tauri::utils::config::BundleType;

    const WRITABLE: fn(&Path) -> bool = |_| false;

    #[test]
    fn packages_without_an_in_place_updater_only_report() {
        let folder = tempfile::tempdir().unwrap();
        let exe = folder.path().join("tempo-path-editor.exe");
        std::fs::write(&exe, "").unwrap();
        assert!(!installs_in_place(None, Some(&exe), WRITABLE));
        assert!(!installs_in_place(
            Some(BundleType::Deb),
            Some(&exe),
            WRITABLE
        ));
        assert!(!installs_in_place(
            Some(BundleType::Rpm),
            Some(&exe),
            WRITABLE
        ));
        assert!(!installs_in_place(
            Some(BundleType::Msi),
            Some(&exe),
            WRITABLE
        ));
        // the portable exe has no uninstall.exe beside it.
        assert!(!installs_in_place(
            Some(BundleType::Nsis),
            Some(&exe),
            WRITABLE
        ));
        assert!(!installs_in_place(Some(BundleType::Nsis), None, WRITABLE));
        std::fs::write(folder.path().join("uninstall.exe"), "").unwrap();
        assert!(installs_in_place(
            Some(BundleType::Nsis),
            Some(&exe),
            WRITABLE
        ));
    }

    /// `<folder>/Tempo.app/Contents/MacOS/tempo-path-editor`, as macOS lays out an app.
    fn app_bundle(folder: &Path) -> std::path::PathBuf {
        let binaries = folder.join("Tempo.app").join("Contents").join("MacOS");
        std::fs::create_dir_all(&binaries).unwrap();
        let exe = binaries.join("tempo-path-editor");
        std::fs::write(&exe, "").unwrap();
        exe
    }

    #[test]
    fn an_app_in_a_folder_the_user_can_change_installs_in_place() {
        let folder = tempfile::tempdir().unwrap();
        let exe = app_bundle(folder.path());
        assert!(installs_in_place(
            Some(BundleType::App),
            Some(&exe),
            on_read_only_volume
        ));
    }

    /// A mounted disk image and an App Translocation path are read-only
    /// volumes: the updater cannot move the running `.app` out of one, and
    /// the plugin has no way around that.
    #[test]
    fn an_app_on_a_read_only_volume_only_reports() {
        let folder = tempfile::tempdir().unwrap();
        let exe = app_bundle(folder.path());
        let asked = std::cell::RefCell::new(Vec::new());
        let installs = installs_in_place(Some(BundleType::App), Some(&exe), |folder| {
            asked.borrow_mut().push(folder.to_path_buf());
            true
        });
        assert!(!installs);
        // the volume asked about is the one holding the .app.
        assert_eq!(*asked.borrow(), [folder.path().to_path_buf()]);
    }

    /// `/Applications` on a standard macOS account: the folder refuses the
    /// account, the volume does not, and the updater plugin asks for an
    /// administrator to move the bundle.
    #[cfg(unix)]
    #[test]
    fn an_app_in_a_folder_only_an_administrator_can_change_installs_in_place() {
        use std::os::unix::fs::PermissionsExt as _;
        let folder = tempfile::tempdir().unwrap();
        let exe = app_bundle(folder.path());
        let locked = std::fs::Permissions::from_mode(0o555);
        std::fs::set_permissions(folder.path(), locked).unwrap();
        let installs = installs_in_place(Some(BundleType::App), Some(&exe), on_read_only_volume);
        let open = std::fs::Permissions::from_mode(0o755);
        std::fs::set_permissions(folder.path(), open).unwrap();
        assert!(installs);
    }

    #[test]
    fn a_copy_whose_bundle_cannot_be_found_only_reports() {
        assert!(!installs_in_place(Some(BundleType::App), None, WRITABLE));
        assert!(!installs_in_place(
            Some(BundleType::App),
            Some(Path::new("/tempo-path-editor")),
            WRITABLE
        ));
    }

    /// The page keeps taking edits while an update downloads. It has to
    /// write them before the install, which on Windows ends the app from
    /// inside the installer, and again before the restart.
    #[test]
    fn the_page_saves_before_the_install_and_again_before_the_restart() {
        let steps = std::cell::RefCell::new(Vec::new());
        let result = tauri::async_runtime::block_on(install_between_saves(
            async {
                steps.borrow_mut().push("download");
                Ok(vec![1, 2, 3])
            },
            || async {
                steps.borrow_mut().push("save");
            },
            |bytes| {
                assert_eq!(bytes, [1, 2, 3]);
                steps.borrow_mut().push("install");
                Ok(())
            },
        ));
        assert_eq!(result, Ok(()));
        assert_eq!(*steps.borrow(), ["download", "save", "install", "save"]);
    }

    #[test]
    fn a_failed_download_or_install_ends_the_update_with_its_reason() {
        let steps = std::cell::RefCell::new(Vec::new());
        let save = || async {
            steps.borrow_mut().push("save");
        };
        let result = tauri::async_runtime::block_on(install_between_saves(
            async { Err("bad signature".to_string()) },
            save,
            |_| {
                steps.borrow_mut().push("install");
                Ok(())
            },
        ));
        assert_eq!(result, Err("bad signature".to_string()));
        assert!(steps.borrow().is_empty());
        let result = tauri::async_runtime::block_on(install_between_saves(
            async { Ok(Vec::new()) },
            save,
            |_| Err("Read-only file system (os error 30)".to_string()),
        ));
        assert_eq!(
            result,
            Err("Read-only file system (os error 30)".to_string())
        );
        assert_eq!(*steps.borrow(), ["save"]);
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
