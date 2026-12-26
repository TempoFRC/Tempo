use std::path::{Path, PathBuf};

use tauri::Manager as _;
use tauri_plugin_dialog::DialogExt as _;

fn expand_root(value: &str, home: Option<&Path>) -> Result<PathBuf, String> {
    let path = if value == "~" {
        home.ok_or("The home directory is unavailable.")?
            .to_path_buf()
    } else if let Some(rest) = value.strip_prefix("~/").or_else(|| {
        if cfg!(windows) {
            value.strip_prefix("~\\")
        } else {
            None
        }
    }) {
        home.ok_or("The home directory is unavailable.")?.join(rest)
    } else {
        PathBuf::from(value)
    };
    if !path.is_absolute() {
        return Err("Select an absolute codebase directory first.".into());
    }
    Ok(path)
}

fn canonical_directory(path: &Path) -> Result<PathBuf, String> {
    let canonical = path
        .canonicalize()
        .map_err(|e| format!("Cannot open codebase directory {}: {e}", path.display()))?;
    if !canonical.is_dir() {
        return Err("The codebase path must be a directory.".into());
    }
    Ok(canonical)
}

fn source_root(value: &str) -> Result<PathBuf, String> {
    let path = Path::new(value);
    if !path.is_absolute() {
        return Err("Select the codebase folder before browsing for a source file.".into());
    }
    canonical_directory(path)
}

fn relative_parts(relative: &Path) -> Result<String, String> {
    relative
        .components()
        .map(|part| {
            part.as_os_str()
                .to_str()
                .map(str::to_owned)
                .ok_or_else(|| "The source file path must contain valid Unicode.".to_owned())
        })
        .collect::<Result<Vec<_>, _>>()
        .map(|parts| parts.join("/"))
}

fn relative_source_file(root: &Path, selected: &Path) -> Result<String, String> {
    let root = canonical_directory(root)?;
    let file = selected
        .canonicalize()
        .map_err(|e| format!("Cannot open source file {}: {e}", selected.display()))?;
    if !file.is_file() {
        return Err("The source path must be a file.".into());
    }
    let relative = file
        .strip_prefix(root)
        .map_err(|_| "Select a source file inside the codebase directory.")?;
    relative_parts(relative)
}

/// A file named in a save dialog.
#[derive(Debug, PartialEq, Eq, serde::Serialize)]
pub struct NewCodeFile {
    /// The file's path relative to the folder the dialog opened in.
    path: String,
    /// Whether the file existed when the dialog returned. The dialog asks
    /// before it returns the name of a file that exists, so a file that
    /// exists then is one the user agreed to replace.
    existed: bool,
}

/// The path under `root` of a file named in a save dialog, and whether the
/// file exists. The file may not exist yet; its folder must, and must lie
/// inside `root` once symlinks are followed.
fn relative_new_file(root: &Path, selected: &Path) -> Result<NewCodeFile, String> {
    let root = canonical_directory(root)?;
    let name = selected
        .file_name()
        .ok_or("The new source file needs a name.")?;
    let folder = selected
        .parent()
        .ok_or("The new source file needs a folder.")?
        .canonicalize()
        .map_err(|e| format!("Cannot open the folder of {}: {e}", selected.display()))?;
    let file = folder.join(name);
    if file.is_dir() {
        return Err("The source path must be a file.".into());
    }
    let relative = file
        .strip_prefix(root)
        .map_err(|_| "Save the source file inside the codebase directory.")?;
    // a dangling symlink is an entry of the folder too, which a write would follow.
    let existed = file.symlink_metadata().is_ok();
    relative_parts(relative).map(|path| NewCodeFile { path, existed })
}

#[tauri::command]
pub async fn pick_codebase_path(
    app: tauri::AppHandle,
    directory: bool,
    codebase_dir: String,
) -> Result<Option<String>, String> {
    tauri::async_runtime::spawn_blocking(move || {
        let home = app.path().home_dir().ok();
        let configured = expand_root(&codebase_dir, home.as_deref());
        if directory {
            let mut dialog = app.dialog().file().set_title("Select codebase directory");
            if let Ok(root) = configured.and_then(|path| canonical_directory(&path)) {
                dialog = dialog.set_directory(root);
            }
            let Some(selected) = dialog.blocking_pick_folder() else {
                return Ok(None);
            };
            let path = selected
                .into_path()
                .map_err(|e| format!("Invalid directory: {e}"))?;
            let path = canonical_directory(&path)?;
            let path = tauri_plugin_dialog::FilePath::from(path)
                .simplified()
                .into_path()
                .map_err(|e| format!("Invalid directory: {e}"))?;
            return path
                .to_str()
                .map(|value| Some(value.to_owned()))
                .ok_or_else(|| "The codebase directory must contain valid Unicode.".into());
        }
        let root = source_root(&codebase_dir)?;
        let Some(selected) = app
            .dialog()
            .file()
            .set_title("Select source file")
            .set_directory(&root)
            .blocking_pick_file()
        else {
            return Ok(None);
        };
        let selected = selected
            .into_path()
            .map_err(|e| format!("Invalid file: {e}"))?;
        relative_source_file(&root, &selected).map(Some)
    })
    .await
    .map_err(|e| format!("The file selector failed: {e}"))?
}

/// The folder a save dialog opens in: `start` when it is an absolute path to
/// a folder inside `root`, else `root`, which is canonical.
fn dialog_directory(root: &Path, start: Option<&str>) -> PathBuf {
    start
        .map(Path::new)
        .filter(|path| path.is_absolute())
        .and_then(|path| path.canonicalize().ok())
        .filter(|path| path.is_dir() && path.starts_with(root))
        .unwrap_or_else(|| root.to_path_buf())
}

/// Asks where a new source file goes, in a save dialog that opens in
/// `start_dir` when it is a folder inside `codebase_dir`, else in
/// `codebase_dir`, with `suggested` as the name. Returns the chosen path
/// relative to `codebase_dir` with whether the file existed when the dialog
/// returned, or `None` when the dialog was cancelled. Nothing is written.
#[tauri::command]
pub async fn pick_new_code_file(
    app: tauri::AppHandle,
    codebase_dir: String,
    suggested: String,
    start_dir: Option<String>,
) -> Result<Option<NewCodeFile>, String> {
    tauri::async_runtime::spawn_blocking(move || {
        let root = source_root(&codebase_dir)?;
        let Some(selected) = app
            .dialog()
            .file()
            .set_title("Create source file")
            .set_directory(dialog_directory(&root, start_dir.as_deref()))
            .set_file_name(&suggested)
            .blocking_save_file()
        else {
            return Ok(None);
        };
        let selected = selected
            .into_path()
            .map_err(|e| format!("Invalid file: {e}"))?;
        relative_new_file(&root, &selected).map(Some)
    })
    .await
    .map_err(|e| format!("The file selector failed: {e}"))?
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    #[test]
    fn selected_nested_unicode_file_is_relative() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().join("Robot project");
        fs::create_dir_all(root.join("src/命令")).unwrap();
        let file = root.join("src/命令/Autos.java");
        fs::write(&file, "").unwrap();
        assert_eq!(
            relative_source_file(&root, &file).unwrap(),
            "src/命令/Autos.java"
        );
    }

    #[test]
    fn save_dialog_opens_in_a_start_folder_inside_the_root_only() {
        let tmp = tempfile::tempdir().unwrap();
        fs::create_dir_all(tmp.path().join("robot/frc/robot")).unwrap();
        fs::create_dir(tmp.path().join("robot-other")).unwrap();
        let root = tmp.path().join("robot").canonicalize().unwrap();
        let package = root.join("frc/robot");
        let text = |path: &Path| path.to_str().unwrap().to_owned();
        assert_eq!(dialog_directory(&root, Some(&text(&package))), package);
        assert_eq!(dialog_directory(&root, None), root);
        for start in [
            text(tmp.path()),
            text(&tmp.path().join("robot-other")),
            text(&root.join("missing")),
            "frc/robot".to_owned(),
        ] {
            assert_eq!(dialog_directory(&root, Some(&start)), root, "{start}");
        }
    }

    #[test]
    fn outside_files_and_prefix_siblings_are_rejected() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().join("robot");
        let sibling = tmp.path().join("robot-other");
        fs::create_dir(&root).unwrap();
        fs::create_dir(&sibling).unwrap();
        for file in [tmp.path().join("Autos.java"), sibling.join("Autos.java")] {
            fs::write(&file, "").unwrap();
            assert!(relative_source_file(&root, &file)
                .unwrap_err()
                .contains("inside"));
        }
    }

    #[test]
    fn missing_paths_and_wrong_kinds_are_rejected() {
        let tmp = tempfile::tempdir().unwrap();
        let file = tmp.path().join("Autos.java");
        fs::write(&file, "").unwrap();
        assert!(relative_source_file(&file, &file)
            .unwrap_err()
            .contains("directory"));
        assert!(relative_source_file(tmp.path(), tmp.path())
            .unwrap_err()
            .contains("file"));
        assert!(relative_source_file(tmp.path(), &tmp.path().join("missing")).is_err());
        assert!(relative_source_file(&tmp.path().join("missing"), &file).is_err());
    }

    #[test]
    fn home_expansion_and_absolute_root_validation() {
        let tmp = tempfile::tempdir().unwrap();
        assert_eq!(expand_root("~", Some(tmp.path())).unwrap(), tmp.path());
        assert_eq!(
            expand_root("~/robot", Some(tmp.path())).unwrap(),
            tmp.path().join("robot")
        );
        assert!(expand_root("~/robot", None).is_err());
        for relative in ["", "robot", "~someone/robot"] {
            assert!(expand_root(relative, Some(tmp.path())).is_err());
        }
    }

    #[test]
    fn a_new_file_is_relative_to_the_root_before_it_exists() {
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().join("robot");
        fs::create_dir_all(root.join("src/frc")).unwrap();
        assert_eq!(
            relative_new_file(&root, &root.join("src/frc/TeamAutos.java")).unwrap(),
            NewCodeFile {
                path: "src/frc/TeamAutos.java".into(),
                existed: false
            }
        );
        fs::write(root.join("src/frc/Existing.java"), "").unwrap();
        assert_eq!(
            relative_new_file(&root, &root.join("src/frc/Existing.java")).unwrap(),
            NewCodeFile {
                path: "src/frc/Existing.java".into(),
                existed: true
            }
        );
        assert!(relative_new_file(&root, &tmp.path().join("Autos.java"))
            .unwrap_err()
            .contains("inside"));
        assert!(relative_new_file(&root, &root.join("missing/Autos.java")).is_err());
        assert!(relative_new_file(&root, &root.join("src/frc"))
            .unwrap_err()
            .contains("file"));
    }

    #[test]
    fn a_new_file_reports_whether_it_existed_as_json_the_editor_reads() {
        let tmp = tempfile::tempdir().unwrap();
        fs::write(tmp.path().join("Autos.java"), "").unwrap();
        let existing = relative_new_file(tmp.path(), &tmp.path().join("Autos.java")).unwrap();
        assert_eq!(
            serde_json::to_value(&existing).unwrap(),
            serde_json::json!({ "path": "Autos.java", "existed": true })
        );
        fs::remove_file(tmp.path().join("Autos.java")).unwrap();
        assert!(
            !relative_new_file(tmp.path(), &tmp.path().join("Autos.java"))
                .unwrap()
                .existed
        );
    }

    #[cfg(unix)]
    #[test]
    fn a_dangling_link_counts_as_a_file_that_exists() {
        use std::os::unix::fs::symlink;
        let tmp = tempfile::tempdir().unwrap();
        symlink(tmp.path().join("gone.java"), tmp.path().join("Autos.java")).unwrap();
        assert!(
            relative_new_file(tmp.path(), &tmp.path().join("Autos.java"))
                .unwrap()
                .existed
        );
    }

    #[cfg(unix)]
    #[test]
    fn a_new_file_in_a_linked_folder_is_checked_against_the_real_folder() {
        use std::os::unix::fs::symlink;
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().join("robot");
        let outside = tmp.path().join("elsewhere");
        fs::create_dir(&root).unwrap();
        fs::create_dir(&outside).unwrap();
        symlink(&outside, root.join("link")).unwrap();
        assert!(relative_new_file(&root, &root.join("link/Autos.java"))
            .unwrap_err()
            .contains("inside"));
    }

    #[test]
    fn source_selection_requires_an_absolute_stored_root() {
        let tmp = tempfile::tempdir().unwrap();
        for value in ["", "robot", "~", "~/robot", "~\\robot"] {
            assert_eq!(
                source_root(value).unwrap_err(),
                "Select the codebase folder before browsing for a source file."
            );
        }
        assert_eq!(
            source_root(tmp.path().to_str().unwrap()).unwrap(),
            tmp.path().canonicalize().unwrap()
        );
    }

    #[cfg(unix)]
    #[test]
    fn symlinks_are_checked_against_their_real_destination() {
        use std::os::unix::fs::symlink;
        let tmp = tempfile::tempdir().unwrap();
        let root = tmp.path().join("robot");
        fs::create_dir(&root).unwrap();
        let outside = tmp.path().join("Autos.java");
        fs::write(&outside, "").unwrap();
        symlink(&outside, root.join("escape.java")).unwrap();
        assert!(relative_source_file(&root, &root.join("escape.java"))
            .unwrap_err()
            .contains("inside"));
        fs::write(root.join("real.java"), "").unwrap();
        symlink(root.join("real.java"), root.join("alias.java")).unwrap();
        assert_eq!(
            relative_source_file(&root, &root.join("alias.java")).unwrap(),
            "real.java"
        );
        let alias_root = tmp.path().join("robot-link");
        symlink(&root, &alias_root).unwrap();
        assert_eq!(
            relative_source_file(&alias_root, &root.join("real.java")).unwrap(),
            "real.java"
        );
        let relative = relative_source_file(&alias_root, &root.join("real.java")).unwrap();
        assert_eq!(
            alias_root.join(relative).canonicalize().unwrap(),
            root.join("real.java").canonicalize().unwrap()
        );
    }

    #[cfg(unix)]
    #[test]
    fn invalid_unicode_is_not_lossily_replaced() {
        use std::ffi::OsString;
        use std::os::unix::ffi::OsStringExt;
        let tmp = tempfile::tempdir().unwrap();
        let file = tmp.path().join(OsString::from_vec(vec![0xff]));
        fs::write(&file, "").unwrap();
        assert!(relative_source_file(tmp.path(), &file)
            .unwrap_err()
            .contains("Unicode"));
    }
}
