// Files the page saves through an `<a download>` click: the workspace export,
// game-pack and colour-theme files and the practice file.
//
// A webview with no download handler treats such a click differently on each
// system. WKWebView cancels it (wry 0.55.1, wkwebview/navigation.rs),
// WebKitGTK saves the file without a word, and WebView2 shows its own
// download list. With this handler all three save into the Downloads folder
// under a name no file there has, and the page is told where the file went
// through DOWNLOAD_EVENT (web/src/platform/downloads.ts).

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Mutex;

use tauri::webview::DownloadEvent;
use tauri::{Emitter as _, Manager as _};

pub(crate) const DOWNLOAD_EVENT: &str = "tempo://download";

/// What the page hears when a download ends.
#[derive(serde::Serialize, Clone, Debug, PartialEq, Eq)]
#[serde(rename_all = "camelCase")]
pub(crate) struct FinishedDownload {
    /// the file's name as saved.
    name: String,
    /// the folder it was saved in, empty when no folder could be used.
    folder: String,
    saved: bool,
}

impl FinishedDownload {
    fn at(path: &Path, saved: bool) -> Self {
        Self {
            name: file_name(path),
            folder: path
                .parent()
                .map(|folder| folder.display().to_string())
                .unwrap_or_default(),
            saved,
        }
    }
}

/// Where each download in progress is being saved, by its URL. WKWebView
/// reports a finished download without its path.
#[derive(Default)]
pub(crate) struct Downloads(Mutex<HashMap<String, PathBuf>>);

impl Downloads {
    fn started(&self) -> std::sync::MutexGuard<'_, HashMap<String, PathBuf>> {
        self.0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }
}

/// The last component of the name the webview suggests, so a name with
/// separators cannot leave the Downloads folder.
fn file_name(suggested: &Path) -> String {
    suggested
        .file_name()
        .map(|name| name.to_string_lossy().into_owned())
        .filter(|name| !name.is_empty())
        .unwrap_or_else(|| "download".into())
}

/// `name` inside `folder`, or `stem (n).extension` with the first `n` no
/// file there has, which is how the webviews themselves name a repeat.
fn free_path(folder: &Path, name: &str) -> PathBuf {
    let first = folder.join(name);
    if !first.exists() {
        return first;
    }
    let named = Path::new(name);
    let stem = named
        .file_stem()
        .map(|stem| stem.to_string_lossy().into_owned())
        .unwrap_or_else(|| name.to_owned());
    let extension = named
        .extension()
        .map(|extension| format!(".{}", extension.to_string_lossy()))
        .unwrap_or_default();
    (1u32..)
        .map(|n| folder.join(format!("{stem} ({n}){extension}")))
        .find(|path| !path.exists())
        .unwrap_or(first)
}

/// Point a requested download at a free name in `folder`, creating the
/// folder when it is missing. The error is what the page hears instead.
fn request(
    downloads: &Downloads,
    folder: Option<PathBuf>,
    url: &str,
    destination: &mut PathBuf,
) -> Result<(), FinishedDownload> {
    let name = file_name(destination);
    let refused = |folder: String| FinishedDownload {
        name: name.clone(),
        folder,
        saved: false,
    };
    let folder = folder.ok_or_else(|| refused(String::new()))?;
    std::fs::create_dir_all(&folder).map_err(|_| refused(folder.display().to_string()))?;
    *destination = free_path(&folder, &name);
    downloads
        .started()
        .insert(url.to_owned(), destination.clone());
    Ok(())
}

/// What to tell the page about a download that ended at `path`, or at the
/// place its request chose when the webview names none.
fn finish(
    downloads: &Downloads,
    url: &str,
    path: Option<PathBuf>,
    success: bool,
) -> Option<FinishedDownload> {
    let chosen = downloads.started().remove(url);
    let path = path.or(chosen)?;
    Some(FinishedDownload::at(&path, success))
}

/// The user's Downloads folder, or `Downloads` in the home folder where the
/// system names none (a Linux account without xdg-user-dirs).
fn downloads_folder<R: tauri::Runtime>(app: &tauri::AppHandle<R>) -> Option<PathBuf> {
    app.path()
        .download_dir()
        .ok()
        .or_else(|| Some(app.path().home_dir().ok()?.join("Downloads")))
}

/// The main window's download handler.
pub(crate) fn on_download<R: tauri::Runtime>(
    webview: tauri::Webview<R>,
    event: DownloadEvent<'_>,
) -> bool {
    let app = webview.app_handle();
    let downloads = app.state::<Downloads>();
    let (told, proceed) = match event {
        DownloadEvent::Requested { url, destination } => {
            match request(&downloads, downloads_folder(app), url.as_str(), destination) {
                Ok(()) => (None, true),
                Err(refused) => (Some(refused), false),
            }
        }
        DownloadEvent::Finished { url, path, success } => {
            (finish(&downloads, url.as_str(), path, success), true)
        }
        _ => (None, true),
    };
    if let Some(told) = told {
        let _ = app.emit_to("main", DOWNLOAD_EVENT, told);
    }
    proceed
}

#[cfg(test)]
mod tests {
    use super::*;

    const URL: &str = "blob:tauri://localhost/6f1c2f0e-52b4-4c0e-9a9f-0d4a4b6f7f10";

    #[test]
    fn a_download_is_saved_in_the_folder_and_reported_with_its_place() {
        let home = tempfile::tempdir().unwrap();
        let folder = home.path().join("Downloads");
        let downloads = Downloads::default();
        let mut destination = PathBuf::from("/somewhere/else/tempo-workspace-2026-12-02.json");
        request(&downloads, Some(folder.clone()), URL, &mut destination).unwrap();
        assert_eq!(destination, folder.join("tempo-workspace-2026-12-02.json"));
        assert!(folder.is_dir());
        // WebKitGTK and WebView2 name the saved file when the download ends.
        let told = finish(&downloads, URL, Some(destination.clone()), true).unwrap();
        assert_eq!(
            told,
            FinishedDownload {
                name: "tempo-workspace-2026-12-02.json".into(),
                folder: folder.display().to_string(),
                saved: true,
            }
        );
        assert!(downloads.started().is_empty());
    }

    #[test]
    fn a_finished_download_without_a_path_is_reported_where_its_request_put_it() {
        let folder = tempfile::tempdir().unwrap();
        let downloads = Downloads::default();
        let mut destination = PathBuf::from("rebuilt-2026.toml");
        request(
            &downloads,
            Some(folder.path().to_path_buf()),
            URL,
            &mut destination,
        )
        .unwrap();
        // WKWebView ends a download without naming the file.
        let told = finish(&downloads, URL, None, true).unwrap();
        assert_eq!(told.name, "rebuilt-2026.toml");
        assert_eq!(told.folder, folder.path().display().to_string());
        assert!(told.saved);
        assert_eq!(finish(&downloads, URL, None, true), None);
    }

    #[test]
    fn a_failed_download_is_reported_as_not_saved() {
        let folder = tempfile::tempdir().unwrap();
        let downloads = Downloads::default();
        let mut destination = PathBuf::from("theme.json");
        request(
            &downloads,
            Some(folder.path().to_path_buf()),
            URL,
            &mut destination,
        )
        .unwrap();
        let told = finish(&downloads, URL, None, false).unwrap();
        assert_eq!(told.name, "theme.json");
        assert!(!told.saved);
    }

    #[test]
    fn a_repeated_name_is_numbered_and_never_replaces_a_file() {
        let folder = tempfile::tempdir().unwrap();
        for taken in ["My.Pack.toml", "My.Pack (1).toml", "notes", "notes (1)"] {
            std::fs::write(folder.path().join(taken), "kept").unwrap();
        }
        assert_eq!(
            free_path(folder.path(), "My.Pack.toml"),
            folder.path().join("My.Pack (2).toml")
        );
        assert_eq!(
            free_path(folder.path(), "notes"),
            folder.path().join("notes (2)")
        );
        assert_eq!(
            free_path(folder.path(), "new.json"),
            folder.path().join("new.json")
        );
    }

    #[test]
    fn a_download_with_no_usable_folder_is_refused_and_reported() {
        let downloads = Downloads::default();
        let mut destination = PathBuf::from("theme.json");
        let told = request(&downloads, None, URL, &mut destination).unwrap_err();
        assert_eq!(
            told,
            FinishedDownload {
                name: "theme.json".into(),
                folder: String::new(),
                saved: false,
            }
        );
        // a file where the folder should be.
        let home = tempfile::tempdir().unwrap();
        let blocked = home.path().join("Downloads");
        std::fs::write(&blocked, "").unwrap();
        let told = request(&downloads, Some(blocked.clone()), URL, &mut destination).unwrap_err();
        assert_eq!(told.folder, blocked.display().to_string());
        assert!(!told.saved);
        assert!(downloads.started().is_empty());
    }

    #[test]
    fn a_suggested_name_with_folders_keeps_only_its_last_part() {
        assert_eq!(file_name(Path::new("../../etc/passwd")), "passwd");
        assert_eq!(file_name(Path::new("/tmp/a/b.json")), "b.json");
        assert_eq!(file_name(Path::new("..")), "download");
        assert_eq!(file_name(Path::new("")), "download");
    }

    #[test]
    fn the_page_reads_camel_case() {
        assert_eq!(
            serde_json::to_value(FinishedDownload::at(
                Path::new("/home/u/Downloads/a.json"),
                true
            ))
            .unwrap(),
            serde_json::json!({ "name": "a.json", "folder": "/home/u/Downloads", "saved": true })
        );
    }
}
