use std::fs::{self, File, Permissions};
use std::io::{Read, Write};
use std::path::{Component, Path, PathBuf};
use std::sync::Mutex;

use serde::Serialize;
use sha2::{Digest, Sha256};
use tauri::Manager as _;
use tempfile::NamedTempFile;

use crate::practice_project::{backup_base, guard_root, guard_write};

const MAX_SOURCE_BYTES: usize = 4 * 1024 * 1024;
static WRITE_LOCK: Mutex<()> = Mutex::new(());

#[derive(Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct CodeWriteResult {
    changed: bool,
    backup_path: Option<String>,
    /// The id `read_code_backup` and `restore_code_backup` take for the backup
    /// this write kept.
    backup_id: Option<String>,
}

#[derive(Debug, PartialEq, Eq)]
struct SourcePath {
    root: PathBuf,
    file: PathBuf,
}

fn resolve_source(root: &Path, relative: &Path) -> Result<SourcePath, String> {
    if !root.is_absolute() {
        return Err("Select an absolute codebase directory first.".into());
    }
    if relative.as_os_str().is_empty()
        || relative.components().any(|part| {
            matches!(
                part,
                Component::ParentDir | Component::RootDir | Component::Prefix(_)
            )
        })
    {
        return Err("The source path must be relative to the codebase directory.".into());
    }
    let root = root
        .canonicalize()
        .map_err(|e| format!("Cannot open codebase directory: {e}"))?;
    if !root.is_dir() {
        return Err("The codebase path must be a directory.".into());
    }
    let file = root
        .join(relative)
        .canonicalize()
        .map_err(|e| format!("Cannot open source file {}: {e}", relative.display()))?;
    if !file.starts_with(&root) {
        return Err("The source file must be inside the codebase directory.".into());
    }
    if !file.is_file() {
        return Err("The source path must be an existing regular file.".into());
    }
    if file.to_str().is_none() {
        return Err("The source file path must contain valid Unicode.".into());
    }
    Ok(SourcePath { root, file })
}

fn read_source(path: &Path) -> Result<(String, Permissions), String> {
    let file = File::open(path).map_err(|e| format!("Cannot read source file: {e}"))?;
    let metadata = file
        .metadata()
        .map_err(|e| format!("Cannot inspect source file: {e}"))?;
    if !metadata.is_file() {
        return Err("The source path must be an existing regular file.".into());
    }
    if metadata.len() > MAX_SOURCE_BYTES as u64 {
        return Err("Source files must be no larger than 4 MiB.".into());
    }
    let mut bytes = Vec::new();
    file.take(MAX_SOURCE_BYTES as u64 + 1)
        .read_to_end(&mut bytes)
        .map_err(|e| format!("Cannot read source file: {e}"))?;
    if bytes.len() > MAX_SOURCE_BYTES {
        return Err("Source files must be no larger than 4 MiB.".into());
    }
    let contents = String::from_utf8(bytes).map_err(|_| "Source files must contain UTF-8 text.")?;
    Ok((contents, metadata.permissions()))
}

/// A temporary file in `directory` holding `contents`, flushed to disk. It
/// takes `permissions` when given, and is its owner's alone otherwise.
fn prepare_file(
    directory: &Path,
    contents: &str,
    permissions: Option<Permissions>,
) -> Result<NamedTempFile, String> {
    let mut builder = tempfile::Builder::new();
    prepare(
        builder.prefix(".tempo-sync-"),
        directory,
        contents,
        permissions,
    )
}

/// `prepare_file` for a file new to a robot project, which gets the
/// permissions any new file gets there: the process umask applies.
fn prepare_new_file(directory: &Path, contents: &str) -> Result<NamedTempFile, String> {
    let mut builder = tempfile::Builder::new();
    builder.prefix(".tempo-sync-");
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt as _;
        builder.permissions(Permissions::from_mode(0o666));
    }
    prepare(&mut builder, directory, contents, None)
}

fn prepare(
    builder: &mut tempfile::Builder<'_, '_>,
    directory: &Path,
    contents: &str,
    permissions: Option<Permissions>,
) -> Result<NamedTempFile, String> {
    let mut pending = builder
        .tempfile_in(directory)
        .map_err(|e| format!("Cannot create temporary source file: {e}"))?;
    pending
        .write_all(contents.as_bytes())
        .map_err(|e| format!("Cannot prepare source file: {e}"))?;
    if let Some(permissions) = permissions {
        pending
            .as_file()
            .set_permissions(permissions)
            .map_err(|e| format!("Cannot preserve source file permissions: {e}"))?;
    }
    pending
        .as_file()
        .sync_all()
        .map_err(|e| format!("Cannot flush source file: {e}"))?;
    Ok(pending)
}

/// How many backups each source file keeps; a new backup drops the oldest.
const KEPT_BACKUPS: usize = 3;
/// The id of the single backup slot builds before timestamped backups kept.
const LEGACY_BACKUP: &str = "legacy";

/// The folder of backups for `source` under `app_data`, and the legacy slot
/// beside it. With `create`, the folders are made on the way; without it, a
/// missing folder is `None`. Every folder must be a real directory.
fn backup_folder(
    app_data: &Path,
    source: &Path,
    create: bool,
) -> Result<Option<(PathBuf, PathBuf)>, String> {
    if create {
        fs::create_dir_all(app_data).map_err(|e| format!("Cannot create backup directory: {e}"))?;
    }
    let app_data = match app_data.canonicalize() {
        Ok(path) => path,
        Err(_) if !create => return Ok(None),
        Err(error) => return Err(format!("Cannot open backup directory: {error}")),
    };
    let identity = source
        .to_str()
        .ok_or("The source file path must contain valid Unicode.")?;
    let digest = format!("{:x}", Sha256::digest(identity.as_bytes()));
    let mut directory = app_data;
    for part in ["code-sync", "backups"] {
        directory.push(part);
        if !real_directory(&directory, create)? {
            return Ok(None);
        }
    }
    let legacy = directory.join(format!("{digest}.bak"));
    directory.push(&digest);
    real_directory(&directory, create)?;
    Ok(Some((directory, legacy)))
}

/// Whether `directory` exists as a real directory, creating it when asked.
fn real_directory(directory: &Path, create: bool) -> Result<bool, String> {
    if create {
        match fs::create_dir(directory) {
            Ok(()) => {}
            Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => {}
            Err(error) => return Err(format!("Cannot create backup directory: {error}")),
        }
    }
    match fs::symlink_metadata(directory) {
        Ok(metadata) if metadata.is_dir() => Ok(true),
        Ok(_) => Err(
            "The backup directory must be inside the app data directory without symbolic links."
                .into(),
        ),
        Err(error) if !create && error.kind() == std::io::ErrorKind::NotFound => Ok(false),
        Err(error) => Err(format!("Cannot inspect backup directory: {error}")),
    }
}

/// A backup id's order: `<milliseconds since the epoch>-<sequence>`. The
/// legacy slot and anything else has none.
fn backup_order(id: &str) -> Option<(u64, u32)> {
    let (millis, sequence) = id.split_once('-')?;
    let digits = |text: &str, most: usize| {
        !text.is_empty() && text.len() <= most && text.bytes().all(|b| b.is_ascii_digit())
    };
    if !digits(millis, 19) || !digits(sequence, 9) {
        return None;
    }
    Some((millis.parse().ok()?, sequence.parse().ok()?))
}

fn modified_millis(metadata: &fs::Metadata) -> u64 {
    metadata
        .modified()
        .ok()
        .and_then(|time| time.duration_since(std::time::UNIX_EPOCH).ok())
        .map_or(0, |since| {
            u64::try_from(since.as_millis()).unwrap_or(u64::MAX)
        })
}

fn now_millis() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |since| {
            u64::try_from(since.as_millis()).unwrap_or(u64::MAX)
        })
}

/// One kept backup of a source file: its id, when it was saved in
/// milliseconds since the Unix epoch, and its size in bytes.
#[derive(Debug, Serialize, Clone, PartialEq, Eq)]
#[serde(rename_all = "camelCase")]
pub struct CodeBackupEntry {
    id: String,
    saved_at: u64,
    size: u64,
}

/// A kept backup's text, with its id and when it was saved.
#[derive(Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct CodeBackup {
    id: String,
    contents: String,
    saved_at: u64,
}

/// The path of the backup `entry` of a file whose backups are in `directory`.
fn backup_file(directory: &Path, legacy: &Path, id: &str) -> PathBuf {
    if id == LEGACY_BACKUP {
        legacy.to_path_buf()
    } else {
        directory.join(format!("{id}.bak"))
    }
}

/// The backups kept for `source`, newest first, read without creating
/// anything. Entries that are not regular files are passed over.
fn list_backups(app_data: &Path, source: &Path) -> Result<Vec<CodeBackupEntry>, String> {
    let Some((directory, legacy)) = backup_folder(app_data, source, false)? else {
        return Ok(Vec::new());
    };
    // Each entry sorts by its millisecond, then its sequence. The legacy slot
    // has no sequence, which places it before every timestamped backup of the
    // same millisecond: a file's modification time has coarser resolution than
    // the clock that names a backup, so the legacy slot can be stamped with the
    // millisecond of backups saved after it.
    let mut found: Vec<((u64, Option<u32>), CodeBackupEntry)> = Vec::new();
    if let Ok(metadata) = fs::symlink_metadata(&legacy) {
        if metadata.is_file() {
            found.push((
                (modified_millis(&metadata), None),
                CodeBackupEntry {
                    id: LEGACY_BACKUP.into(),
                    saved_at: modified_millis(&metadata),
                    size: metadata.len(),
                },
            ));
        }
    }
    match fs::read_dir(&directory) {
        Ok(entries) => {
            for entry in entries {
                let entry = entry.map_err(|e| format!("Cannot list backups: {e}"))?;
                let name = entry.file_name();
                let Some(id) = name.to_str().and_then(|name| name.strip_suffix(".bak")) else {
                    continue;
                };
                let Some(order) = backup_order(id) else {
                    continue;
                };
                let metadata = fs::symlink_metadata(entry.path())
                    .map_err(|e| format!("Cannot inspect backup: {e}"))?;
                if metadata.is_file() {
                    found.push((
                        (order.0, Some(order.1)),
                        CodeBackupEntry {
                            id: id.to_owned(),
                            saved_at: order.0,
                            size: metadata.len(),
                        },
                    ));
                }
            }
        }
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
        Err(error) => return Err(format!("Cannot list backups: {error}")),
    }
    found.sort_by_key(|(order, _)| std::cmp::Reverse(*order));
    Ok(found.into_iter().map(|(_, entry)| entry).collect())
}

/// The backup `id` of `source`, or the newest one when `id` is `None`.
fn read_backup(
    app_data: &Path,
    source: &Path,
    id: Option<&str>,
) -> Result<Option<CodeBackup>, String> {
    if id.is_some_and(|id| id != LEGACY_BACKUP && backup_order(id).is_none()) {
        return Err("That backup does not exist.".into());
    }
    let kept = list_backups(app_data, source)?;
    let Some(entry) = (match id {
        Some(id) => kept.into_iter().find(|entry| entry.id == id),
        None => kept.into_iter().next(),
    }) else {
        return Ok(None);
    };
    let Some((directory, legacy)) = backup_folder(app_data, source, false)? else {
        return Ok(None);
    };
    let path = backup_file(&directory, &legacy, &entry.id);
    match fs::symlink_metadata(&path) {
        Ok(metadata) if metadata.is_file() => {}
        Ok(_) => return Err("The backup must be a regular file without symbolic links.".into()),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(format!("Cannot inspect backup: {error}")),
    }
    let (contents, _) = read_source(&path)?;
    Ok(Some(CodeBackup {
        id: entry.id,
        contents,
        saved_at: entry.saved_at,
    }))
}

/// Saves `contents` as a new backup of `source`, newer than every kept one.
/// Returns the backup's path and id.
fn save_backup(
    app_data: &Path,
    source: &Path,
    contents: &str,
) -> Result<(PathBuf, String), String> {
    let (directory, _) =
        backup_folder(app_data, source, true)?.ok_or("Cannot open backup directory.")?;
    // the new backup orders after every kept one, even when the clock went back
    // or several writes fall in one millisecond, so a later pruning never drops it.
    let newest = list_backups(app_data, source)?
        .iter()
        .filter_map(|entry| backup_order(&entry.id))
        .max();
    let (millis, mut sequence) = match newest {
        Some((millis, sequence)) if millis >= now_millis() => (millis, sequence + 1),
        _ => (now_millis(), 0),
    };
    let mut pending = prepare_file(&directory, contents, None)?;
    let saved = loop {
        let id = format!("{millis:013}-{sequence}");
        let path = directory.join(format!("{id}.bak"));
        match pending.persist_noclobber(&path) {
            Ok(_) => break (path, id),
            Err(error)
                if error.error.kind() == std::io::ErrorKind::AlreadyExists
                    && sequence < 999_999_999 =>
            {
                pending = error.file;
                sequence += 1;
            }
            Err(error) => return Err(format!("Cannot save source backup: {}", error.error)),
        }
    };
    Ok(saved)
}

/// Removes every backup of `source` beyond the newest [`KEPT_BACKUPS`].
fn prune_backups(app_data: &Path, source: &Path) -> Result<(), String> {
    let Some((directory, legacy)) = backup_folder(app_data, source, false)? else {
        return Ok(());
    };
    for entry in list_backups(app_data, source)?
        .into_iter()
        .skip(KEPT_BACKUPS)
    {
        fs::remove_file(backup_file(&directory, &legacy, &entry.id))
            .map_err(|e| format!("Cannot remove an old backup: {e}"))?;
    }
    Ok(())
}

fn replace_source(
    root: &Path,
    relative: &Path,
    source: &SourcePath,
    expected: &str,
    permissions: Permissions,
    pending: NamedTempFile,
) -> Result<(), String> {
    if resolve_source(root, relative)? != *source {
        return Err(
            "The source file moved outside Tempo. Review the destination before syncing.".into(),
        );
    }
    let (current, current_permissions) = read_source(&source.file)?;
    if current != expected || current_permissions != permissions {
        return Err(
            "The source file changed outside Tempo. Review the changes before syncing.".into(),
        );
    }
    pending
        .persist(&source.file)
        .map_err(|e| format!("Cannot replace source file: {}", e.error))?;
    Ok(())
}

/// Keeps `current` as a backup of `source` around `replace`, which writes the
/// file. Older backups are dropped only once the file was replaced, and a
/// failed replace takes its backup back, so tries that change nothing leave
/// the kept backups as they were. Returns the backup's path and id.
fn replace_with_backup(
    app_data: &Path,
    source: &Path,
    current: &str,
    replace: impl FnOnce() -> Result<(), String>,
) -> Result<(PathBuf, String), String> {
    let saved = save_backup(app_data, source, current)?;
    if let Err(error) = replace() {
        let _ = fs::remove_file(&saved.0);
        return Err(error);
    }
    // the file is written: a backup that cannot be removed is no failure of the write.
    let _ = prune_backups(app_data, source);
    Ok(saved)
}

fn write_source(
    app_data: &Path,
    root: &Path,
    relative: &Path,
    expected: &str,
    contents: &str,
) -> Result<CodeWriteResult, String> {
    if expected.len() > MAX_SOURCE_BYTES || contents.len() > MAX_SOURCE_BYTES {
        return Err("Source files must be no larger than 4 MiB.".into());
    }
    let _guard = WRITE_LOCK
        .lock()
        .map_err(|_| "Source file synchronization is unavailable. Restart the editor.")?;
    write_source_locked(app_data, root, relative, expected, contents)
}

fn write_source_locked(
    app_data: &Path,
    root: &Path,
    relative: &Path,
    expected: &str,
    contents: &str,
) -> Result<CodeWriteResult, String> {
    let source = resolve_source(root, relative)?;
    let (current, permissions) = read_source(&source.file)?;
    if current != expected {
        return Err(
            "The source file changed outside Tempo. Review the changes before syncing.".into(),
        );
    }
    if current == contents {
        return Ok(CodeWriteResult {
            changed: false,
            backup_path: None,
            backup_id: None,
        });
    }
    if permissions.readonly() {
        return Err("The source file is read-only.".into());
    }

    let parent = source
        .file
        .parent()
        .ok_or("Invalid source file directory.")?;
    let pending = prepare_file(parent, contents, Some(permissions.clone()))?;
    let (backup, backup_id) = replace_with_backup(app_data, &source.file, &current, || {
        replace_source(root, relative, &source, expected, permissions, pending)
    })?;
    let backup_text = backup
        .to_str()
        .ok_or("The backup path must contain valid Unicode.")?
        .to_owned();
    Ok(CodeWriteResult {
        changed: true,
        backup_path: Some(backup_text),
        backup_id: Some(backup_id),
    })
}

/// Folders a listing never enters: dependency and bytecode caches hold no
/// robot source and can hold a great many files. A folder holding
/// `pyvenv.cfg` is a virtual environment whatever its name.
const SKIPPED_DIRECTORIES: &[&str] = &["node_modules", "__pycache__"];
/// The usual names of build output and of a virtual environment. A source
/// listing passes over them at the top of the project only: deeper down the
/// same names are packages of the team's code, such as `frc/robot/target`.
const OUTPUT_DIRECTORIES: &[&str] = &["build", "bin", "target", "venv"];
const MAX_LISTED_FILES: usize = 5_000;
const MAX_LISTING_DEPTH: usize = 16;

/// Whether a listing passes over the folder `name` at `path`: hidden folders,
/// virtual environments, [`SKIPPED_DIRECTORIES`] and, where `output` says a
/// folder of that name is build output, [`OUTPUT_DIRECTORIES`].
fn skipped_directory(path: &Path, name: &str, output: bool) -> bool {
    name.starts_with('.')
        || SKIPPED_DIRECTORIES.contains(&name)
        || output && OUTPUT_DIRECTORIES.contains(&name)
        || path.join("pyvenv.cfg").is_file()
}

const MAX_ENTRY_DEPTH: usize = 3;
const MAX_LISTED_ENTRIES: usize = 20_000;

/// Relative paths, with `/` separators and sorted, of the files and folders at
/// most `depth` levels under `root` (1 lists its direct contents, at most
/// [`MAX_ENTRY_DEPTH`]); folders end in `/`. The robot folder search reads
/// project markers from it. Its root can sit above the project, so
/// [`OUTPUT_DIRECTORIES`] are passed over at every level. More than
/// [`MAX_LISTED_ENTRIES`] entries is an error.
fn list_entries(root: &Path, depth: usize) -> Result<Vec<String>, String> {
    if !root.is_absolute() {
        return Err("Select an absolute folder first.".into());
    }
    let root = root
        .canonicalize()
        .map_err(|e| format!("Cannot open {}: {e}", root.display()))?;
    if !root.is_dir() {
        return Err(format!("{} is not a folder.", root.display()));
    }
    let depth = depth.clamp(1, MAX_ENTRY_DEPTH);
    let mut found = Vec::new();
    let mut pending = vec![(root.clone(), 1usize)];
    while let Some((dir, level)) = pending.pop() {
        let entries = match fs::read_dir(&dir) {
            Ok(entries) => entries,
            Err(e) if dir == root => return Err(format!("Cannot list {}: {e}", dir.display())),
            Err(_) => continue,
        };
        for entry in entries {
            let Ok(entry) = entry else { continue };
            let Ok(kind) = entry.file_type() else {
                continue;
            };
            let name = entry.file_name();
            let Some(name) = name.to_str() else { continue };
            let folder = kind.is_dir();
            if folder && skipped_directory(&entry.path(), name, true) || !folder && !kind.is_file()
            {
                continue;
            }
            if found.len() == MAX_LISTED_ENTRIES {
                return Err(format!(
                    "{} holds too many files to search; choose the robot project folder.",
                    root.display()
                ));
            }
            let Ok(relative) = entry.path().strip_prefix(&root).map(Path::to_path_buf) else {
                continue;
            };
            let mut relative = relative
                .components()
                .map(|part| part.as_os_str().to_string_lossy().into_owned())
                .collect::<Vec<_>>()
                .join("/");
            if folder {
                relative.push('/');
                if level < depth {
                    pending.push((entry.path(), level + 1));
                }
            }
            found.push(relative);
        }
    }
    found.sort();
    Ok(found)
}

/// Relative paths, with `/` separators and sorted, of the regular files under
/// `root` whose extension is one of `extensions`. Symbolic links are not
/// followed, hidden folders, virtual environments, [`SKIPPED_DIRECTORIES`] and
/// the [`OUTPUT_DIRECTORIES`] directly under `root` are not entered, and a
/// subfolder that cannot be read is passed over. A tree deeper
/// than [`MAX_LISTING_DEPTH`] or holding more than [`MAX_LISTED_FILES`] matches is
/// an error, so the caller never works from a partial list.
fn list_sources(root: &Path, extensions: &[String]) -> Result<Vec<String>, String> {
    if !root.is_absolute() {
        return Err("Select an absolute codebase directory first.".into());
    }
    let root = root
        .canonicalize()
        .map_err(|e| format!("Cannot open codebase directory: {e}"))?;
    if !root.is_dir() {
        return Err("The codebase path must be a directory.".into());
    }
    let mut found = Vec::new();
    let mut pending = vec![(root.clone(), 0usize)];
    while let Some((dir, depth)) = pending.pop() {
        let entries = match fs::read_dir(&dir) {
            Ok(entries) => entries,
            Err(e) if dir == root => return Err(format!("Cannot list {}: {e}", dir.display())),
            Err(_) => continue,
        };
        for entry in entries {
            let Ok(entry) = entry else { continue };
            let kind = entry
                .file_type()
                .map_err(|e| format!("Cannot inspect {}: {e}", entry.path().display()))?;
            let name = entry.file_name();
            let Some(name) = name.to_str() else { continue };
            if kind.is_dir() {
                if skipped_directory(&entry.path(), name, depth == 0) {
                    continue;
                }
                if depth + 1 > MAX_LISTING_DEPTH {
                    return Err(format!(
                        "The codebase directory nests deeper than {MAX_LISTING_DEPTH} folders."
                    ));
                }
                pending.push((entry.path(), depth + 1));
            } else if kind.is_file() {
                let matches = Path::new(name)
                    .extension()
                    .and_then(|ext| ext.to_str())
                    .is_some_and(|ext| extensions.iter().any(|wanted| wanted == ext));
                if !matches {
                    continue;
                }
                if found.len() == MAX_LISTED_FILES {
                    return Err(format!(
                        "The codebase directory holds more than {MAX_LISTED_FILES} source files; \
                         select the robot project's source folder."
                    ));
                }
                let relative = entry
                    .path()
                    .strip_prefix(&root)
                    .map_err(|_| "A listed file fell outside the codebase directory.".to_string())?
                    .components()
                    .map(|part| part.as_os_str().to_string_lossy().into_owned())
                    .collect::<Vec<_>>()
                    .join("/");
                found.push(relative);
            }
        }
    }
    found.sort();
    Ok(found)
}

/// Where changed writes keep backups: the app data directory, or the practice
/// folder while a lesson's practice project exists.
fn app_data<R: tauri::Runtime>(app: &tauri::AppHandle<R>) -> Result<PathBuf, String> {
    let app_data = app
        .path()
        .app_data_dir()
        .map_err(|e| format!("Cannot locate app data directory: {e}"))?;
    Ok(backup_base(app, app_data))
}

#[tauri::command]
pub async fn list_code_files<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
    root: String,
    extensions: Vec<String>,
) -> Result<Vec<String>, String> {
    guard_root(&app, &root)?;
    tauri::async_runtime::spawn_blocking(move || list_sources(Path::new(&root), &extensions))
        .await
        .map_err(|e| format!("Cannot list source files: {e}"))?
}

#[tauri::command]
pub async fn list_folder_entries<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
    root: String,
    depth: usize,
) -> Result<Vec<String>, String> {
    guard_root(&app, &root)?;
    tauri::async_runtime::spawn_blocking(move || list_entries(Path::new(&root), depth))
        .await
        .map_err(|e| format!("Cannot list folder: {e}"))?
}

#[tauri::command]
pub async fn read_code_file<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
    root: String,
    path: String,
) -> Result<String, String> {
    guard_root(&app, &root)?;
    tauri::async_runtime::spawn_blocking(move || {
        let source = resolve_source(Path::new(&root), Path::new(&path))?;
        read_source(&source.file).map(|(contents, _)| contents)
    })
    .await
    .map_err(|e| format!("Cannot read source file: {e}"))?
}

/// The backups kept of `path`, newest first.
#[tauri::command]
pub async fn list_code_backups<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
    root: String,
    path: String,
) -> Result<Vec<CodeBackupEntry>, String> {
    guard_root(&app, &root)?;
    let app_data = app_data(&app)?;
    tauri::async_runtime::spawn_blocking(move || {
        let source = resolve_source(Path::new(&root), Path::new(&path))?;
        list_backups(&app_data, &source.file)
    })
    .await
    .map_err(|e| format!("Cannot list backups: {e}"))?
}

/// The backup `id` of `path`, or the newest one when `id` is absent.
#[tauri::command]
pub async fn read_code_backup<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
    root: String,
    path: String,
    id: Option<String>,
) -> Result<Option<CodeBackup>, String> {
    guard_root(&app, &root)?;
    let app_data = app_data(&app)?;
    tauri::async_runtime::spawn_blocking(move || {
        let source = resolve_source(Path::new(&root), Path::new(&path))?;
        read_backup(&app_data, &source.file, id.as_deref())
    })
    .await
    .map_err(|e| format!("Cannot read backup: {e}"))?
}

/// Writes the backup `id` of `path` back over it while the file still holds
/// `expected`. The replaced text becomes a backup of its own.
fn restore_backup(
    app_data: &Path,
    root: &Path,
    relative: &Path,
    id: &str,
    expected: &str,
) -> Result<CodeWriteResult, String> {
    let _guard = WRITE_LOCK
        .lock()
        .map_err(|_| "Source file synchronization is unavailable. Restart the editor.")?;
    let source = resolve_source(root, relative)?;
    let backup =
        read_backup(app_data, &source.file, Some(id))?.ok_or("That backup is no longer kept.")?;
    write_source_locked(app_data, root, relative, expected, &backup.contents)
}

#[tauri::command]
pub async fn restore_code_backup<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
    root: String,
    path: String,
    id: String,
    expected_contents: String,
) -> Result<CodeWriteResult, String> {
    guard_write(&app, &root, &path)?;
    let app_data = app_data(&app)?;
    tauri::async_runtime::spawn_blocking(move || {
        restore_backup(
            &app_data,
            Path::new(&root),
            Path::new(&path),
            &id,
            &expected_contents,
        )
    })
    .await
    .map_err(|e| format!("Cannot restore backup: {e}"))?
}

#[tauri::command]
pub async fn write_code_file<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
    root: String,
    path: String,
    expected_contents: String,
    contents: String,
) -> Result<CodeWriteResult, String> {
    guard_write(&app, &root, &path)?;
    let app_data = app_data(&app)?;
    tauri::async_runtime::spawn_blocking(move || {
        write_source(
            &app_data,
            Path::new(&root),
            Path::new(&path),
            &expected_contents,
            &contents,
        )
    })
    .await
    .map_err(|e| format!("Cannot write source file: {e}"))?
}

/// Robot source files Robot Code creates: Java, Python, and C++ sources and headers.
const SOURCE_EXTENSIONS: [&str; 8] = ["java", "py", "cpp", "cc", "cxx", "h", "hpp", "hh"];

/// A vendordep descriptor: a `.json` file directly inside the project's
/// `vendordeps` folder, where GradleRIO reads it.
fn vendordep_descriptor(relative: &Path) -> bool {
    let parts: Vec<_> = relative.components().collect();
    parts.len() == 2
        && parts[0].as_os_str() == "vendordeps"
        && relative.extension().and_then(|value| value.to_str()) == Some("json")
}

/// The new file's path under `root`, with the directories created on the way
/// when `created` is given. Every component must be a real directory.
fn new_source_path(
    root: &Path,
    relative: &Path,
    mut created: Option<&mut Vec<PathBuf>>,
) -> Result<PathBuf, String> {
    if !root.is_absolute()
        || relative.as_os_str().is_empty()
        || relative
            .components()
            .any(|part| !matches!(part, Component::Normal(_)))
    {
        return Err("Select a robot folder and a relative source file path.".into());
    }
    let extension = relative
        .extension()
        .and_then(|value| value.to_str())
        .unwrap_or("");
    if !SOURCE_EXTENSIONS.contains(&extension) && !vendordep_descriptor(relative) {
        return Err(
            "Robot Code creates only Java, Python and C++ source files and vendordep descriptors."
                .into(),
        );
    }
    let mut path = root
        .canonicalize()
        .map_err(|e| format!("Cannot open robot folder: {e}"))?;
    if !path.is_dir() {
        return Err("The robot folder must be a directory.".into());
    }
    let parts: Vec<_> = relative.components().collect();
    for (index, part) in parts.iter().enumerate() {
        path.push(part.as_os_str());
        let last = index + 1 == parts.len();
        if let Some(created) = created.as_deref_mut() {
            if !last {
                match fs::create_dir(&path) {
                    Ok(()) => created.push(path.clone()),
                    Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => {}
                    Err(error) => return Err(format!("Cannot create source directory: {error}")),
                }
            }
        }
        match fs::symlink_metadata(&path) {
            Ok(metadata) if !last && metadata.is_dir() && !metadata.file_type().is_symlink() => {}
            Err(error) if last && error.kind() == std::io::ErrorKind::NotFound => {}
            _ => {
                return Err(
                    "A new source file requires real directories and an unused file name.".into(),
                )
            }
        }
    }
    Ok(path)
}

fn create_source(root: &Path, relative: &Path, contents: &str) -> Result<CodeWriteResult, String> {
    let _guard = WRITE_LOCK
        .lock()
        .map_err(|_| "Source write lock is unavailable.")?;
    if contents.len() > MAX_SOURCE_BYTES {
        return Err("Source files must be no larger than 4 MiB.".into());
    }
    let mut created = Vec::new();
    let result = (|| {
        let path = new_source_path(root, relative, Some(&mut created))?;
        let pending = prepare_new_file(path.parent().ok_or("Invalid source directory")?, contents)?;
        if new_source_path(root, relative, None)? != path {
            return Err("The source directory changed before writing.".to_string());
        }
        pending
            .persist_noclobber(&path)
            .map_err(|e| format!("Cannot create source file: {e}"))?;
        Ok(CodeWriteResult {
            changed: true,
            backup_path: None,
            backup_id: None,
        })
    })();
    if result.is_err() {
        // a failed create leaves no directories behind; remove_dir only removes empty ones.
        for directory in created.iter().rev() {
            let _ = fs::remove_dir(directory);
        }
    }
    result
}

#[tauri::command]
pub async fn create_code_file<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
    root: String,
    path: String,
    contents: String,
) -> Result<CodeWriteResult, String> {
    guard_write(&app, &root, &path)?;
    tauri::async_runtime::spawn_blocking(move || {
        create_source(Path::new(&root), Path::new(&path), &contents)
    })
    .await
    .map_err(|e| format!("Cannot create source file: {e}"))?
}

/// Where a robot project keeps its deploy folder: GradleRIO deploys
/// `src/main/deploy` (Java and C++), RobotPy deploys `deploy` beside robot.py.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum DeployLayout {
    Gradle,
    RobotPy,
}

impl DeployLayout {
    fn from_python(python: Option<bool>) -> Self {
        if python == Some(true) {
            Self::RobotPy
        } else {
            Self::Gradle
        }
    }

    fn folders(self) -> &'static [&'static str] {
        match self {
            Self::Gradle => &["src", "main", "deploy", "tempo"],
            Self::RobotPy => &["deploy", "tempo"],
        }
    }

    fn pack(self) -> &'static str {
        match self {
            Self::Gradle => "src/main/deploy/tempo/game.toml",
            Self::RobotPy => "deploy/tempo/game.toml",
        }
    }
}

fn deploy_pack_path(root: &Path, layout: DeployLayout, create: bool) -> Result<PathBuf, String> {
    if !root.is_absolute() {
        return Err("Select an absolute codebase directory first.".into());
    }
    let mut path = root
        .canonicalize()
        .map_err(|e| format!("Cannot open codebase directory: {e}"))?;
    if !path.is_dir() {
        return Err("The codebase path must be a directory.".into());
    }
    for component in layout.folders() {
        path.push(component);
        if create {
            match fs::create_dir(&path) {
                Ok(()) => {}
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
                Err(e) => return Err(format!("Cannot create deploy directory: {e}")),
            }
        }
        match fs::symlink_metadata(&path) {
            Ok(metadata) if !metadata.is_dir() => {
                return Err(
                    "Deploy directories must be regular directories without symbolic links.".into(),
                )
            }
            Ok(_) => {}
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Err(e) => return Err(format!("Cannot inspect deploy directory: {e}")),
        }
    }
    match fs::read_dir(&path) {
        Ok(entries) => {
            for entry in entries {
                let entry = entry.map_err(|e| format!("Cannot inspect deploy directory: {e}"))?;
                let name = entry.file_name();
                let name = name.to_string_lossy();
                if name.to_ascii_lowercase().ends_with(".toml") && name != "game.toml" {
                    return Err("Another TOML file exists in deploy/tempo. Keep only game.toml before syncing.".into());
                }
            }
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => return Err(format!("Cannot inspect deploy directory: {e}")),
    }
    path.push("game.toml");
    match fs::symlink_metadata(&path) {
        Ok(metadata) if !metadata.is_file() => {
            return Err("The deploy pack must be a regular file without symbolic links.".into())
        }
        Ok(_) => {}
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => return Err(format!("Cannot inspect deploy pack: {e}")),
    }
    Ok(path)
}

fn read_deploy(root: &Path, layout: DeployLayout) -> Result<Option<String>, String> {
    let path = deploy_pack_path(root, layout, false)?;
    if !path.exists() {
        return Ok(None);
    }
    read_source(&path).map(|(text, _)| Some(text))
}

fn write_deploy(
    app_data: &Path,
    root: &Path,
    layout: DeployLayout,
    expected: Option<&str>,
    contents: &str,
) -> Result<CodeWriteResult, String> {
    if contents.len() > MAX_SOURCE_BYTES
        || expected.is_some_and(|text| text.len() > MAX_SOURCE_BYTES)
    {
        return Err("Game packs must be no larger than 4 MiB.".into());
    }
    let _guard = WRITE_LOCK
        .lock()
        .map_err(|_| "File synchronization is unavailable. Restart the editor.")?;
    if read_deploy(root, layout)?.as_deref() != expected {
        return Err("The deploy pack changed outside Tempo. Preview the pack again.".into());
    }
    if let Some(expected) = expected {
        return write_source_locked(app_data, root, Path::new(layout.pack()), expected, contents);
    }
    let path = deploy_pack_path(root, layout, true)?;
    let pending = prepare_new_file(path.parent().ok_or("Invalid deploy directory")?, contents)?;
    if deploy_pack_path(root, layout, false)? != path {
        return Err("The deploy directory moved. Preview the pack again.".into());
    }
    pending
        .persist_noclobber(&path)
        .map_err(|e| format!("Cannot create deploy pack: {}", e.error))?;
    Ok(CodeWriteResult {
        changed: true,
        backup_path: None,
        backup_id: None,
    })
}

/// `python` selects the RobotPy layout; Java and C++ projects omit it.
#[tauri::command]
pub async fn read_deploy_pack<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
    root: String,
    python: Option<bool>,
) -> Result<Option<String>, String> {
    guard_root(&app, &root)?;
    let layout = DeployLayout::from_python(python);
    tauri::async_runtime::spawn_blocking(move || read_deploy(Path::new(&root), layout))
        .await
        .map_err(|e| format!("Cannot read deploy pack: {e}"))?
}

#[tauri::command]
pub async fn write_deploy_pack<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
    root: String,
    expected_contents: Option<String>,
    contents: String,
    python: Option<bool>,
) -> Result<CodeWriteResult, String> {
    guard_root(&app, &root)?;
    let app_data = app_data(&app)?;
    let layout = DeployLayout::from_python(python);
    tauri::async_runtime::spawn_blocking(move || {
        write_deploy(
            &app_data,
            Path::new(&root),
            layout,
            expected_contents.as_deref(),
            &contents,
        )
    })
    .await
    .map_err(|e| format!("Cannot write deploy pack: {e}"))?
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Arc, Barrier};

    #[test]
    fn new_sources_stay_inside_the_root_and_never_replace_existing_files() {
        let project = tempfile::tempdir().unwrap();
        for path in [
            "../outside.java",
            "/outside.java",
            "src/../../outside.java",
            "",
        ] {
            assert!(create_source(project.path(), Path::new(path), "source").is_err());
        }
        for extension in ["java", "py", "cpp", "h"] {
            let relative = format!("team/robot/AutoPoses.{extension}");
            create_source(project.path(), Path::new(&relative), "first").unwrap();
            assert!(create_source(project.path(), Path::new(&relative), "second").is_err());
            assert_eq!(
                fs::read_to_string(project.path().join(relative)).unwrap(),
                "first"
            );
        }
        assert!(create_source(
            project.path(),
            Path::new("large.java"),
            &"x".repeat(MAX_SOURCE_BYTES + 1)
        )
        .is_err());
        assert!(!project.path().join("large.java").exists());
    }

    /// A file new to a robot project has the mode any other new file gets
    /// there, so a teammate's account and a container build can read it.
    #[cfg(unix)]
    #[test]
    fn created_files_get_the_mode_of_any_new_file_in_the_project() {
        use std::os::unix::fs::PermissionsExt as _;
        let mode = |path: PathBuf| fs::metadata(path).unwrap().permissions().mode() & 0o777;
        let project = tempfile::tempdir().unwrap();
        let data = tempfile::tempdir().unwrap();
        let root = project.path();
        fs::write(root.join("Reference.java"), "").unwrap();
        let usual = mode(root.join("Reference.java"));
        create_source(root, Path::new("frc/robot/Autos.java"), "class Autos {}").unwrap();
        create_source(root, Path::new("vendordeps/Tempo.json"), "{}").unwrap();
        write_deploy(data.path(), root, DeployLayout::Gradle, None, "pack").unwrap();
        assert_eq!(
            [
                mode(root.join("frc/robot/Autos.java")),
                mode(root.join("vendordeps/Tempo.json")),
                mode(root.join("src/main/deploy/tempo/game.toml")),
            ],
            [usual; 3]
        );
        // a replaced file keeps the mode it had.
        let file = root.join("frc/robot/Autos.java");
        fs::set_permissions(&file, Permissions::from_mode(0o640)).unwrap();
        write_source(
            data.path(),
            root,
            Path::new("frc/robot/Autos.java"),
            "class Autos {}",
            "class Autos { }",
        )
        .unwrap();
        assert_eq!(mode(file), 0o640);
    }

    #[test]
    fn new_sources_are_robot_source_files_only() {
        let project = tempfile::tempdir().unwrap();
        for path in [
            "team/notes.txt",
            "team/run.sh",
            "team/Autos",
            "team/build.gradle",
            "team/Tempo.json",
            "vendordeps/nested/Tempo.json",
            "vendordeps/Tempo.txt",
            "Tempo.json",
        ] {
            assert!(create_source(project.path(), Path::new(path), "source").is_err());
        }
        assert!(!project.path().join("team").exists());
        assert!(!project.path().join("vendordeps/nested").exists());
        create_source(project.path(), Path::new("vendordeps/Tempo.json"), "{}").unwrap();
        assert!(
            create_source(project.path(), Path::new("vendordeps/Tempo.json"), "{}").is_err(),
            "a descriptor already there is never replaced"
        );
        for extension in ["cc", "cxx", "hpp", "hh"] {
            create_source(
                project.path(),
                Path::new(&format!("src/a.{extension}")),
                "x",
            )
            .unwrap();
        }
    }

    #[cfg(unix)]
    #[test]
    fn new_sources_reject_symlinks_at_every_destination_component() {
        for depth in 0..4 {
            let project = tempfile::tempdir().unwrap();
            let outside = tempfile::tempdir().unwrap();
            let components = ["team", "robot", "autos", "TempoPaths.java"];
            let mut parent = project.path().to_path_buf();
            for part in components.iter().take(depth) {
                parent.push(part);
                fs::create_dir(&parent).unwrap();
            }
            std::os::unix::fs::symlink(outside.path(), parent.join(components[depth])).unwrap();
            assert!(
                create_source(project.path(), Path::new(&components.join("/")), "source").is_err()
            );
            assert_eq!(fs::read_dir(outside.path()).unwrap().count(), 0);
        }
    }

    #[test]
    fn deploy_pack_preview_and_write_resolve_through_the_app_acl() {
        use tauri::ipc::Origin;

        let mut context: tauri::Context<tauri::Wry> = tauri::generate_context!();
        let authority = context.runtime_authority_mut();
        let project = tempfile::tempdir().unwrap();
        let backups = tempfile::tempdir().unwrap();
        let root = project.path();
        let authorize = |command: &str| {
            let grants = authority
                .resolve_access(command, "main", "main", &Origin::Local)
                .unwrap_or_else(|| panic!("{command} is not allowed by the app ACL"));
            #[cfg(debug_assertions)]
            assert!(grants.iter().any(|grant| {
                grant.referenced_by.capability == "default"
                    && grant.referenced_by.permission == "allow-editor-commands"
            }));
            assert!(!grants.is_empty());
        };

        authorize("read_deploy_pack");
        assert_eq!(read_deploy(root, DeployLayout::Gradle).unwrap(), None);
        authorize("write_deploy_pack");
        assert!(
            write_deploy(backups.path(), root, DeployLayout::Gradle, None, "first")
                .unwrap()
                .changed
        );
        authorize("read_deploy_pack");
        assert_eq!(
            read_deploy(root, DeployLayout::Gradle).unwrap().as_deref(),
            Some("first")
        );
        authorize("write_deploy_pack");
        assert!(write_deploy(
            backups.path(),
            root,
            DeployLayout::Gradle,
            Some("stale"),
            "second"
        )
        .is_err());
        let result = write_deploy(
            backups.path(),
            root,
            DeployLayout::Gradle,
            Some("first"),
            "second",
        )
        .unwrap();
        assert_eq!(
            fs::read_to_string(result.backup_path.unwrap()).unwrap(),
            "first"
        );
        authorize("read_deploy_pack");
        assert_eq!(
            read_deploy(root, DeployLayout::Gradle).unwrap().as_deref(),
            Some("second")
        );

        for command in ["read_deploy_pack", "write_deploy_pack"] {
            for (window, webview, origin) in [
                ("secondary", "secondary", Origin::Local),
                ("main-preview", "main-preview", Origin::Local),
                (
                    "main",
                    "main",
                    Origin::Remote {
                        url: "https://example.com".parse().unwrap(),
                    },
                ),
            ] {
                assert!(
                    authority
                        .resolve_access(command, window, webview, &origin)
                        .is_none(),
                    "{command} must reject {window}/{webview} from {origin}"
                );
            }
        }
    }

    #[test]
    fn a_robotpy_project_keeps_its_pack_in_deploy_beside_robot_py() {
        let project = tempfile::tempdir().unwrap();
        let backups = tempfile::tempdir().unwrap();
        let root = project.path();
        assert_eq!(read_deploy(root, DeployLayout::RobotPy).unwrap(), None);
        write_deploy(backups.path(), root, DeployLayout::RobotPy, None, "first").unwrap();
        assert_eq!(
            fs::read_to_string(root.join("deploy/tempo/game.toml")).unwrap(),
            "first"
        );
        assert!(!root.join("src").exists());
        write_deploy(
            backups.path(),
            root,
            DeployLayout::RobotPy,
            Some("first"),
            "second",
        )
        .unwrap();
        assert_eq!(
            read_deploy(root, DeployLayout::RobotPy).unwrap().as_deref(),
            Some("second")
        );
        assert_eq!(read_deploy(root, DeployLayout::Gradle).unwrap(), None);
        assert_eq!(DeployLayout::from_python(None), DeployLayout::Gradle);
        assert_eq!(DeployLayout::from_python(Some(true)), DeployLayout::RobotPy);
    }

    #[test]
    fn deploy_pack_creates_and_updates_only_the_reviewed_file() {
        let project = tempfile::tempdir().unwrap();
        let backups = tempfile::tempdir().unwrap();
        let root = project.path();
        assert_eq!(read_deploy(root, DeployLayout::Gradle).unwrap(), None);
        assert!(!root.join("src").exists());
        write_deploy(backups.path(), root, DeployLayout::Gradle, None, "first").unwrap();
        assert!(write_deploy(
            backups.path(),
            root,
            DeployLayout::Gradle,
            None,
            "overwrite"
        )
        .is_err());
        assert!(write_deploy(
            backups.path(),
            root,
            DeployLayout::Gradle,
            Some("stale"),
            "overwrite"
        )
        .is_err());
        let result = write_deploy(
            backups.path(),
            root,
            DeployLayout::Gradle,
            Some("first"),
            "second",
        )
        .unwrap();
        assert_eq!(
            fs::read_to_string(result.backup_path.unwrap()).unwrap(),
            "first"
        );
        assert_eq!(
            read_deploy(root, DeployLayout::Gradle).unwrap().as_deref(),
            Some("second")
        );
        for name in ["other.toml", "OTHER.TOML", "GAME.TOML"] {
            let other = root.join("src/main/deploy/tempo").join(name);
            fs::write(&other, "external").unwrap();
            assert!(read_deploy(root, DeployLayout::Gradle).is_err());
            assert!(write_deploy(
                backups.path(),
                root,
                DeployLayout::Gradle,
                Some("second"),
                "third"
            )
            .is_err());
            fs::remove_file(other).unwrap();
        }
    }

    #[cfg(unix)]
    #[test]
    fn deploy_pack_rejects_symlinks_at_every_path_component() {
        for depth in 0..5 {
            let project = tempfile::tempdir().unwrap();
            let outside = tempfile::tempdir().unwrap();
            let backups = tempfile::tempdir().unwrap();
            let components = ["src", "main", "deploy", "tempo", "game.toml"];
            let mut path = project.path().to_path_buf();
            for component in components.iter().take(depth) {
                path.push(component);
                fs::create_dir(&path).unwrap();
            }
            std::os::unix::fs::symlink(outside.path(), path.join(components[depth])).unwrap();
            assert!(read_deploy(project.path(), DeployLayout::Gradle).is_err());
            assert!(write_deploy(
                backups.path(),
                project.path(),
                DeployLayout::Gradle,
                None,
                "pack"
            )
            .is_err());
            assert_eq!(fs::read_dir(outside.path()).unwrap().count(), 0);
        }
    }

    #[test]
    fn listing_finds_matching_sources_and_skips_build_output_and_hidden_folders() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        for file in [
            "robot/autos.py",
            "robot/sub/intake.py",
            "robot/notes.txt",
            "build/generated.py",
            ".venv/lib/site.py",
            "__pycache__/autos.py",
            "env/pyvenv.cfg",
            "env/lib/site.py",
        ] {
            let path = root.join(file);
            fs::create_dir_all(path.parent().unwrap()).unwrap();
            fs::write(path, "").unwrap();
        }
        let found = list_sources(root, &["py".to_string()]).unwrap();
        assert_eq!(found, ["robot/autos.py", "robot/sub/intake.py"]);
    }

    /// The editor takes a destination file for missing when the listing
    /// leaves it out, and `frc/robot/target` is a package like any other.
    #[test]
    fn listing_finds_sources_in_packages_named_like_build_output() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        for file in [
            "src/main/java/frc/robot/bin/Autos.java",
            "src/main/java/frc/robot/build/Autos.java",
            "src/main/java/frc/robot/target/Autos.java",
            "src/main/java/frc/robot/venv/Autos.java",
            "build/generated/Autos.java",
            "bin/main/Autos.java",
            "target/Autos.java",
            "venv/Autos.java",
            "src/node_modules/addon/Autos.java",
            "src/__pycache__/Autos.java",
            "src/tools/env/pyvenv.cfg",
            "src/tools/env/Autos.java",
        ] {
            let path = root.join(file);
            fs::create_dir_all(path.parent().unwrap()).unwrap();
            fs::write(path, "").unwrap();
        }
        let found = list_sources(root, &["java".to_string()]).unwrap();
        assert_eq!(
            found,
            [
                "src/main/java/frc/robot/bin/Autos.java",
                "src/main/java/frc/robot/build/Autos.java",
                "src/main/java/frc/robot/target/Autos.java",
                "src/main/java/frc/robot/venv/Autos.java",
            ]
        );
    }

    #[test]
    fn entry_listing_stops_at_its_depth_and_marks_folders() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        for file in [
            "Robot/build.gradle",
            "Robot/src/main/java/frc/Robot.java",
            "Py/robot.py",
            "Py/.venv/robot.py",
            "Robot/build/robot.py",
        ] {
            let path = root.join(file);
            fs::create_dir_all(path.parent().unwrap()).unwrap();
            fs::write(path, "").unwrap();
        }
        let found = list_entries(root, 3).unwrap();
        assert_eq!(
            found,
            [
                "Py/",
                "Py/robot.py",
                "Robot/",
                "Robot/build.gradle",
                "Robot/src/",
                "Robot/src/main/"
            ]
        );
        assert_eq!(list_entries(root, 1).unwrap(), ["Py/", "Robot/"]);
        assert!(list_entries(Path::new("relative"), 1).is_err());
    }

    #[test]
    fn listing_refuses_a_relative_root_and_an_oversized_tree() {
        assert!(list_sources(Path::new("relative"), &["py".to_string()]).is_err());
        let temp = tempfile::tempdir().unwrap();
        for i in 0..=MAX_LISTED_FILES {
            fs::write(temp.path().join(format!("f{i}.py")), "").unwrap();
        }
        let error = list_sources(temp.path(), &["py".to_string()]).unwrap_err();
        assert!(error.contains("more than"), "{error}");
    }

    #[cfg(unix)]
    #[test]
    fn listing_passes_over_a_subfolder_it_cannot_read() {
        use std::os::unix::fs::PermissionsExt;
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        fs::write(root.join("autos.py"), "").unwrap();
        let locked = root.join("locked");
        fs::create_dir(&locked).unwrap();
        fs::write(locked.join("hidden.py"), "").unwrap();
        fs::set_permissions(&locked, Permissions::from_mode(0o000)).unwrap();
        let found = list_sources(root, &["py".to_string()]);
        fs::set_permissions(&locked, Permissions::from_mode(0o755)).unwrap();
        assert_eq!(found.unwrap(), ["autos.py"]);
    }

    #[cfg(unix)]
    #[test]
    fn listing_does_not_follow_symbolic_links() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path().join("robot");
        fs::create_dir_all(&root).unwrap();
        fs::write(root.join("autos.py"), "").unwrap();
        std::os::unix::fs::symlink(&root, root.join("loop")).unwrap();
        let found = list_sources(&root, &["py".to_string()]).unwrap();
        assert_eq!(found, ["autos.py"]);
    }

    struct Project {
        temp: tempfile::TempDir,
        root: PathBuf,
        data: PathBuf,
        relative: PathBuf,
    }

    impl Project {
        fn new() -> Self {
            let temp = tempfile::tempdir().unwrap();
            let root = temp.path().join("Robot project");
            let data = temp.path().join("data");
            let relative = PathBuf::from("src/Autos.java");
            fs::create_dir_all(root.join("src")).unwrap();
            fs::write(root.join(&relative), "original").unwrap();
            Self {
                temp,
                root,
                data,
                relative,
            }
        }

        fn write(&self, expected: &str, contents: &str) -> Result<CodeWriteResult, String> {
            write_source(&self.data, &self.root, &self.relative, expected, contents)
        }

        fn contents(&self) -> String {
            fs::read_to_string(self.root.join(&self.relative)).unwrap()
        }

        fn assert_no_temporary_files(&self) {
            fn check(directory: &Path) {
                for entry in fs::read_dir(directory).unwrap() {
                    let entry = entry.unwrap();
                    assert!(!entry
                        .file_name()
                        .to_string_lossy()
                        .starts_with(".tempo-sync-"));
                    if entry.file_type().unwrap().is_dir() {
                        check(&entry.path());
                    }
                }
            }
            check(self.temp.path());
        }
    }

    #[test]
    fn source_paths_must_stay_inside_an_existing_root() {
        let project = Project::new();
        for path in [
            "",
            "../Autos.java",
            "src/../../Autos.java",
            ".",
            "src",
            "missing.java",
        ] {
            assert!(
                resolve_source(&project.root, Path::new(path)).is_err(),
                "{path}"
            );
        }
        assert!(resolve_source(&project.root, &project.root.join(&project.relative)).is_err());
        assert!(resolve_source(Path::new("relative"), &project.relative).is_err());
        assert!(resolve_source(&project.root.join("missing"), &project.relative).is_err());
        assert!(resolve_source(&project.root.join(&project.relative), &project.relative).is_err());
        let source = resolve_source(&project.root, &project.relative).unwrap();
        assert_eq!(read_source(&source.file).unwrap().0, "original");
    }

    #[test]
    fn replacement_keeps_the_three_newest_backups_and_cleans_temporary_files() {
        let project = Project::new();
        let first = project.write("original", "first").unwrap();
        assert!(first.changed);
        assert_eq!(project.contents(), "first");
        let backup = first.backup_path.unwrap();
        assert_eq!(fs::read_to_string(&backup).unwrap(), "original");
        let mut previous = "first".to_string();
        let mut ids = vec![first.backup_id.unwrap()];
        for next in ["second", "third", "fourth"] {
            let result = project.write(&previous, next).unwrap();
            ids.push(result.backup_id.unwrap());
            previous = next.into();
        }
        let directory = Path::new(&backup).parent().unwrap();
        assert_eq!(fs::read_dir(directory).unwrap().count(), KEPT_BACKUPS);
        let path = project.root.join(&project.relative).canonicalize().unwrap();
        let kept = list_backups(&project.data, &path).unwrap();
        let kept_ids: Vec<_> = kept.iter().map(|entry| entry.id.clone()).collect();
        ids.reverse();
        assert_eq!(kept_ids, ids[..KEPT_BACKUPS]);
        let texts: Vec<_> = kept
            .iter()
            .map(|entry| {
                read_backup(&project.data, &path, Some(&entry.id))
                    .unwrap()
                    .unwrap()
                    .contents
            })
            .collect();
        assert_eq!(texts, ["third", "second", "first"]);
        assert!(!directory
            .join(format!("{}.bak", ids[KEPT_BACKUPS]))
            .exists());
        project.assert_no_temporary_files();
    }

    /// Live update retries a write after every edit. While the file cannot
    /// be replaced, each try would otherwise push one more copy of the
    /// unchanged file into the three kept backups.
    #[test]
    fn a_write_that_cannot_replace_the_file_leaves_the_kept_backups_alone() {
        let project = Project::new();
        let mut previous = "original".to_string();
        for next in ["first", "second", "third"] {
            project.write(&previous, next).unwrap();
            previous = next.into();
        }
        let path = project.root.join(&project.relative).canonicalize().unwrap();
        let kept = || -> Vec<String> {
            list_backups(&project.data, &path)
                .unwrap()
                .iter()
                .map(|entry| {
                    read_backup(&project.data, &path, Some(&entry.id))
                        .unwrap()
                        .unwrap()
                        .contents
                })
                .collect()
        };
        assert_eq!(kept(), ["second", "first", "original"]);
        for _ in 0..KEPT_BACKUPS {
            let error = replace_with_backup(&project.data, &path, "third", || {
                Err("Cannot replace source file: Device or resource busy (os error 16)".into())
            })
            .unwrap_err();
            assert!(error.contains("os error 16"), "{error}");
        }
        assert_eq!(kept(), ["second", "first", "original"]);
        assert_eq!(project.contents(), "third");
        project.assert_no_temporary_files();
    }

    #[test]
    fn a_legacy_backup_slot_lists_until_newer_backups_replace_it() {
        let project = Project::new();
        let path = project.root.join(&project.relative).canonicalize().unwrap();
        let (directory, legacy) = backup_folder(&project.data, &path, true).unwrap().unwrap();
        fs::write(&legacy, "from an older build").unwrap();
        let listed = list_backups(&project.data, &path).unwrap();
        assert_eq!(listed.len(), 1);
        assert_eq!(listed[0].id, LEGACY_BACKUP);
        let newest = read_backup(&project.data, &path, None).unwrap().unwrap();
        assert_eq!(newest.contents, "from an older build");
        let mut previous = "original".to_string();
        for next in ["a", "b", "c"] {
            project.write(&previous, next).unwrap();
            previous = next.into();
        }
        assert!(!legacy.exists());
        assert_eq!(fs::read_dir(&directory).unwrap().count(), KEPT_BACKUPS);
        assert!(list_backups(&project.data, &path)
            .unwrap()
            .iter()
            .all(|entry| entry.id != LEGACY_BACKUP));
    }

    #[test]
    fn a_legacy_backup_slot_is_older_than_backups_of_its_own_millisecond() {
        let project = Project::new();
        let path = project.root.join(&project.relative).canonicalize().unwrap();
        let (directory, legacy) = backup_folder(&project.data, &path, true).unwrap().unwrap();
        fs::write(&legacy, "from an older build").unwrap();
        let millis = modified_millis(&fs::symlink_metadata(&legacy).unwrap());
        let ids: Vec<_> = (0..KEPT_BACKUPS)
            .rev()
            .map(|sequence| format!("{millis:013}-{sequence}"))
            .collect();
        for id in &ids[1..] {
            fs::write(directory.join(format!("{id}.bak")), "newer").unwrap();
        }
        let listed = || -> Vec<String> {
            list_backups(&project.data, &path)
                .unwrap()
                .into_iter()
                .map(|entry| entry.id)
                .collect()
        };
        let mut expected = ids[1..].to_vec();
        expected.push(LEGACY_BACKUP.into());
        assert_eq!(listed(), expected);
        fs::write(directory.join(format!("{}.bak", ids[0])), "newest").unwrap();
        prune_backups(&project.data, &path).unwrap();
        assert!(!legacy.exists());
        assert_eq!(listed(), ids);
    }

    #[test]
    fn a_new_backup_survives_pruning_when_kept_ones_are_dated_later() {
        let project = Project::new();
        let path = project.root.join(&project.relative).canonicalize().unwrap();
        let (directory, _) = backup_folder(&project.data, &path, true).unwrap().unwrap();
        // backups saved under a clock that later went back.
        let future = now_millis() + 3_600_000;
        for sequence in 0..3 {
            fs::write(
                directory.join(format!("{future:013}-{sequence}.bak")),
                "future",
            )
            .unwrap();
        }
        let result = project.write("original", "first").unwrap();
        let id = result.backup_id.unwrap();
        let kept = list_backups(&project.data, &path).unwrap();
        assert_eq!(kept.len(), KEPT_BACKUPS);
        assert_eq!(kept[0].id, id);
        assert_eq!(
            read_backup(&project.data, &path, Some(&id))
                .unwrap()
                .unwrap()
                .contents,
            "original"
        );
    }

    #[test]
    fn a_restore_writes_the_chosen_backup_and_keeps_the_text_it_replaced() {
        let project = Project::new();
        let first = project.write("original", "first").unwrap();
        project.write("first", "second").unwrap();
        let id = first.backup_id.unwrap();
        assert!(restore_backup(
            &project.data,
            &project.root,
            &project.relative,
            &id,
            "stale"
        )
        .unwrap_err()
        .contains("changed outside"));
        assert_eq!(project.contents(), "second");
        let restored = restore_backup(
            &project.data,
            &project.root,
            &project.relative,
            &id,
            "second",
        )
        .unwrap();
        assert!(restored.changed);
        assert_eq!(project.contents(), "original");
        let path = project.root.join(&project.relative).canonicalize().unwrap();
        let newest = read_backup(&project.data, &path, None).unwrap().unwrap();
        assert_eq!(newest.contents, "second");
        assert_eq!(Some(newest.id), restored.backup_id);
        for bad in ["../x", "legacy/../x", "1-", "-1", "a-1", ""] {
            assert!(
                restore_backup(
                    &project.data,
                    &project.root,
                    &project.relative,
                    bad,
                    "original"
                )
                .is_err(),
                "{bad}"
            );
        }
        assert_eq!(project.contents(), "original");
    }

    #[test]
    fn conflicting_source_is_not_replaced_and_needs_no_backup() {
        let project = Project::new();
        assert!(project
            .write("stale", "new")
            .unwrap_err()
            .contains("changed outside"));
        assert_eq!(project.contents(), "original");
        assert!(!project.data.exists());
        project.assert_no_temporary_files();
    }

    #[test]
    fn external_changes_during_preparation_are_preserved() {
        let project = Project::new();
        let source = resolve_source(&project.root, &project.relative).unwrap();
        let (expected, permissions) = read_source(&source.file).unwrap();
        let pending = prepare_file(
            source.file.parent().unwrap(),
            "new",
            Some(permissions.clone()),
        )
        .unwrap();
        fs::write(&source.file, "external edit").unwrap();
        let result = replace_source(
            &project.root,
            &project.relative,
            &source,
            &expected,
            permissions,
            pending,
        );
        assert!(result.unwrap_err().contains("changed outside"));
        assert_eq!(project.contents(), "external edit");
        project.assert_no_temporary_files();
    }

    #[test]
    fn identical_contents_are_a_noop_but_stale_expectations_still_conflict() {
        let project = Project::new();
        let result = project.write("original", "original").unwrap();
        assert!(!result.changed);
        assert!(result.backup_path.is_none());
        assert!(!project.data.exists());
        assert!(project.write("stale", "original").is_err());
        project.assert_no_temporary_files();
    }

    #[test]
    fn backup_failure_preserves_source_and_cleans_temporary_files() {
        let project = Project::new();
        fs::write(&project.data, "not a directory").unwrap();
        assert!(project
            .write("original", "new")
            .unwrap_err()
            .contains("backup directory"));
        assert_eq!(project.contents(), "original");
        project.assert_no_temporary_files();
    }

    #[test]
    fn a_backup_reads_back_as_the_text_the_write_replaced() {
        let project = Project::new();
        let path = project.root.join(&project.relative).canonicalize().unwrap();
        assert!(read_backup(&project.data, &path, None).unwrap().is_none());
        assert!(list_backups(&project.data, &path).unwrap().is_empty());
        assert!(!project.data.exists());
        project.write("original", "first").unwrap();
        project.write("first", "second").unwrap();
        let backup = read_backup(&project.data, &path, None).unwrap().unwrap();
        assert_eq!(backup.contents, "first");
        assert!(backup.saved_at > 0);
        let other = project.root.join("src/Other.java");
        fs::write(&other, "other").unwrap();
        assert!(
            read_backup(&project.data, &other.canonicalize().unwrap(), None)
                .unwrap()
                .is_none()
        );
    }

    #[test]
    fn backup_identity_distinguishes_projects_and_files() {
        let project = Project::new();
        let path = project.root.join(&project.relative);
        let folder = |source: &Path| backup_folder(&project.data, source, true).unwrap().unwrap();
        let first = folder(&path);
        assert_ne!(first, folder(&project.root.join("Other.java")));
        assert_ne!(first, folder(&project.temp.path().join(&project.relative)));
        assert_eq!(first, folder(&path));
    }

    #[test]
    fn invalid_utf8_and_oversized_sources_are_rejected() {
        let project = Project::new();
        let path = project.root.join(&project.relative);
        fs::write(&path, [0xff]).unwrap();
        assert!(read_source(&path).unwrap_err().contains("UTF-8"));
        let file = File::create(&path).unwrap();
        file.set_len(MAX_SOURCE_BYTES as u64 + 1).unwrap();
        assert!(read_source(&path).unwrap_err().contains("4 MiB"));
        fs::write(&path, "original").unwrap();
        let large = "a".repeat(MAX_SOURCE_BYTES + 1);
        assert!(project.write("original", &large).is_err());
        assert!(project.write(&large, "new").is_err());
        assert_eq!(project.contents(), "original");
        project.assert_no_temporary_files();
    }

    #[test]
    fn concurrent_writers_cannot_both_replace_the_same_expected_contents() {
        let project = Project::new();
        let barrier = Arc::new(Barrier::new(2));
        let handles: Vec<_> = ["first", "second"]
            .into_iter()
            .map(|value| {
                let root = project.root.clone();
                let data = project.data.clone();
                let relative = project.relative.clone();
                let barrier = barrier.clone();
                std::thread::spawn(move || {
                    barrier.wait();
                    write_source(&data, &root, &relative, "original", value)
                })
            })
            .collect();
        let results: Vec<_> = handles
            .into_iter()
            .map(|handle| handle.join().unwrap())
            .collect();
        assert_eq!(results.iter().filter(|result| result.is_ok()).count(), 1);
        assert!(matches!(project.contents().as_str(), "first" | "second"));
        let result = results.into_iter().find_map(Result::ok).unwrap();
        assert_eq!(
            fs::read_to_string(result.backup_path.unwrap()).unwrap(),
            "original"
        );
        project.assert_no_temporary_files();
    }

    #[test]
    fn result_uses_frontend_property_names() {
        let result = CodeWriteResult {
            changed: false,
            backup_path: None,
            backup_id: None,
        };
        assert_eq!(
            serde_json::to_value(result).unwrap(),
            serde_json::json!({"changed": false, "backupPath": null, "backupId": null})
        );
        let entry = CodeBackupEntry {
            id: "0000000000001-0".into(),
            saved_at: 1,
            size: 2,
        };
        assert_eq!(
            serde_json::to_value(entry).unwrap(),
            serde_json::json!({"id": "0000000000001-0", "savedAt": 1, "size": 2})
        );
    }

    #[cfg(unix)]
    #[test]
    fn symlink_escape_is_rejected_and_internal_aliases_update_the_target() {
        use std::os::unix::fs::symlink;
        let project = Project::new();
        let outside = project.temp.path().join("outside.java");
        fs::write(&outside, "outside").unwrap();
        let escape = project.root.join("escape.java");
        symlink(&outside, &escape).unwrap();
        assert!(resolve_source(&project.root, Path::new("escape.java"))
            .unwrap_err()
            .contains("inside"));
        assert!(write_source(
            &project.data,
            &project.root,
            Path::new("escape.java"),
            "outside",
            "changed"
        )
        .is_err());
        assert_eq!(fs::read_to_string(outside).unwrap(), "outside");
        let alias = project.root.join("alias.java");
        symlink(project.root.join(&project.relative), &alias).unwrap();
        write_source(
            &project.data,
            &project.root,
            Path::new("alias.java"),
            "original",
            "new",
        )
        .unwrap();
        assert_eq!(project.contents(), "new");
        assert!(fs::symlink_metadata(alias).unwrap().is_symlink());
        project.assert_no_temporary_files();
    }

    #[cfg(unix)]
    #[test]
    fn replacement_preserves_permissions_and_does_not_truncate_old_inode() {
        use std::os::unix::fs::PermissionsExt;
        let project = Project::new();
        let path = project.root.join(&project.relative);
        fs::set_permissions(&path, Permissions::from_mode(0o640)).unwrap();
        let mut original = File::open(&path).unwrap();
        project.write("original", "new").unwrap();
        assert_eq!(
            fs::metadata(&path).unwrap().permissions().mode() & 0o777,
            0o640
        );
        let mut old_contents = String::new();
        original.read_to_string(&mut old_contents).unwrap();
        assert_eq!(old_contents, "original");
        assert_eq!(project.contents(), "new");
        project.assert_no_temporary_files();
    }

    #[cfg(unix)]
    #[test]
    fn read_only_source_is_not_replaced() {
        use std::os::unix::fs::PermissionsExt;
        let project = Project::new();
        fs::set_permissions(
            project.root.join(&project.relative),
            Permissions::from_mode(0o444),
        )
        .unwrap();
        assert!(project
            .write("original", "new")
            .unwrap_err()
            .contains("read-only"));
        assert_eq!(project.contents(), "original");
        assert!(!project.data.exists());
    }

    #[cfg(unix)]
    #[test]
    fn backup_directory_symlinks_cannot_escape_app_data() {
        use std::os::unix::fs::symlink;
        let project = Project::new();
        fs::create_dir(&project.data).unwrap();
        symlink(project.temp.path(), project.data.join("code-sync")).unwrap();
        assert!(project
            .write("original", "new")
            .unwrap_err()
            .contains("inside the app data"));
        assert_eq!(project.contents(), "original");
        assert!(!project.temp.path().join("backups").exists());
        project.assert_no_temporary_files();
    }

    #[cfg(unix)]
    #[test]
    fn symlink_retargeting_during_preparation_is_rejected() {
        use std::os::unix::fs::symlink;
        let project = Project::new();
        let alias = project.root.join("alias.java");
        symlink(project.root.join(&project.relative), &alias).unwrap();
        let source = resolve_source(&project.root, Path::new("alias.java")).unwrap();
        let (expected, permissions) = read_source(&source.file).unwrap();
        let pending = prepare_file(
            source.file.parent().unwrap(),
            "new",
            Some(permissions.clone()),
        )
        .unwrap();
        let other = project.root.join("Other.java");
        fs::write(&other, "original").unwrap();
        fs::remove_file(&alias).unwrap();
        symlink(&other, &alias).unwrap();
        let result = replace_source(
            &project.root,
            Path::new("alias.java"),
            &source,
            &expected,
            permissions,
            pending,
        );
        assert!(result.unwrap_err().contains("moved outside"));
        assert_eq!(project.contents(), "original");
        assert_eq!(fs::read_to_string(&other).unwrap(), "original");
        project.assert_no_temporary_files();
    }

    #[cfg(unix)]
    #[test]
    fn permission_changes_during_preparation_are_preserved() {
        use std::os::unix::fs::PermissionsExt;
        let project = Project::new();
        let source = resolve_source(&project.root, &project.relative).unwrap();
        let (expected, permissions) = read_source(&source.file).unwrap();
        let pending = prepare_file(
            source.file.parent().unwrap(),
            "new",
            Some(permissions.clone()),
        )
        .unwrap();
        fs::set_permissions(&source.file, Permissions::from_mode(0o444)).unwrap();
        let result = replace_source(
            &project.root,
            &project.relative,
            &source,
            &expected,
            permissions,
            pending,
        );
        assert!(result.unwrap_err().contains("changed outside"));
        assert_eq!(project.contents(), "original");
        assert!(fs::metadata(&source.file).unwrap().permissions().readonly());
        project.assert_no_temporary_files();
    }
}
