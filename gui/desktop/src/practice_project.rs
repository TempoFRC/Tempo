// The practice robot project the "Connect the robot project" lesson writes
// into. The editor supplies the template files; this module creates them in a
// fresh folder under the app's cache directory, remembers that one folder, and
// deletes it when the lesson ends. While it exists, every robot-file command
// works only inside it (`guard_root`), so a lesson cannot reach a team's real
// robot folder whatever path the page sends.
//
// The folder exists only while the editor shows a lesson: the host page opens
// and closes the lesson (`set_practice_lesson`), a create that finishes after
// the lesson closed is discarded, and a page load or app exit drops the folder.

use std::fs;
use std::path::{Component, Path, PathBuf};
#[cfg(not(windows))]
use std::process::{Command, Stdio};
use std::sync::Mutex;
use std::time::{Duration, SystemTime};

use serde::Deserialize;
use tauri::Manager as _;
use tauri_plugin_dialog::DialogExt as _;

/// The folder under the app's cache directory that holds practice projects.
const PRACTICE_PARENT: &str = "practice-projects";
/// Each practice folder holds the id of the editor process that made it; a
/// folder whose process is gone is left over and removed.
const OWNER_FILE: &str = ".tempo-lesson-owner";
/// A folder without an owner file is removed once it is this old and empty, so
/// one being created by another editor is left alone. The owner file is the
/// first thing written into a practice folder, so an unowned folder that holds
/// anything is not one an editor left half made.
const UNOWNED_GRACE: Duration = Duration::from_secs(60);
const MAX_FILES: usize = 64;
const MAX_FILE_BYTES: usize = 256 * 1024;
const OPENABLE_EXTENSIONS: [&str; 4] = ["java", "py", "cpp", "h"];

/// The practice folder of the running lesson, canonical, if one exists, and
/// whether the editor shows a lesson at all.
#[derive(Default)]
pub struct PracticeProject(Mutex<PracticeState>);

#[derive(Default)]
struct PracticeState {
    folder: Option<PathBuf>,
    lesson_open: bool,
    /// changes whenever the lesson opens or closes, so a create that started
    /// in an earlier lesson can tell its result is no longer wanted.
    session: u64,
}

impl PracticeProject {
    fn state(&self) -> std::sync::MutexGuard<'_, PracticeState> {
        self.0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    fn folder(&self) -> Option<PathBuf> {
        self.state().folder.clone()
    }

    fn take(&self) -> Option<PathBuf> {
        self.state().folder.take()
    }

    /// Opens or closes the lesson. Either way the stored folder is handed back
    /// for deletion: a lesson that opens starts without one.
    fn set_lesson(&self, open: bool) -> Option<PathBuf> {
        let mut state = self.state();
        state.lesson_open = open;
        state.session += 1;
        state.folder.take()
    }

    /// The session a create runs in, with the folder it replaces. Refused when
    /// no lesson is open.
    fn begin_create(&self) -> Result<(u64, Option<PathBuf>), String> {
        let mut state = self.state();
        if !state.lesson_open {
            return Err("Practice projects exist only while a lesson is open.".into());
        }
        Ok((state.session, state.folder.take()))
    }

    /// Stores a created folder if its lesson is still the open one. Otherwise,
    /// and for a folder another create stored meanwhile, hands back what to delete.
    fn finish_create(&self, session: u64, folder: PathBuf) -> Result<Option<PathBuf>, PathBuf> {
        let mut state = self.state();
        if !state.lesson_open || state.session != session {
            return Err(folder);
        }
        Ok(state.folder.replace(folder))
    }
}

/// Whether `folder` is still the practice folder this editor made: its owner
/// file names this process. A folder moved into its place has none.
fn owned(folder: &Path) -> bool {
    fs::read_to_string(folder.join(OWNER_FILE))
        .is_ok_and(|owner| owner.trim().parse() == Ok(std::process::id()))
}

fn remove_folder(folder: Option<PathBuf>) {
    if let Some(folder) = folder.filter(|folder| owned(folder)) {
        let _ = fs::remove_dir_all(folder);
    }
}

/// Drops the practice folder when the main page loads or reloads: a lesson
/// never survives its page. Loads of the lesson frame itself carry
/// `practice=1` and keep it.
pub(crate) fn on_page_load<R: tauri::Runtime>(app: &tauri::AppHandle<R>, url: &tauri::Url) {
    if url
        .query_pairs()
        .any(|(key, value)| key == "practice" && value == "1")
    {
        return;
    }
    remove_folder(app.state::<PracticeProject>().set_lesson(false));
}

/// Drops the practice folder when the app exits.
pub(crate) fn on_exit<R: tauri::Runtime>(app: &tauri::AppHandle<R>) {
    remove_folder(app.state::<PracticeProject>().set_lesson(false));
}

#[derive(Debug, Deserialize)]
pub struct PracticeFile {
    path: String,
    contents: String,
}

/// The canonical form of `path` when it exists, else of its nearest existing
/// ancestor joined with the rest, so a path that is about to be created is
/// compared by where it would land.
fn resolved(path: &Path) -> PathBuf {
    let mut missing = Vec::new();
    let mut current = path.to_path_buf();
    loop {
        if let Ok(canonical) = current.canonicalize() {
            return missing
                .iter()
                .rev()
                .fold(canonical, |base, part: &std::ffi::OsString| base.join(part));
        }
        match (current.file_name(), current.parent()) {
            (Some(name), Some(parent)) => {
                missing.push(name.to_os_string());
                current = parent.to_path_buf();
            }
            _ => return path.to_path_buf(),
        }
    }
}

/// While a practice folder exists, robot-file commands accept only paths inside it.
fn check_inside(practice: Option<&Path>, path: &Path) -> Result<(), String> {
    let Some(practice) = practice else {
        return Ok(());
    };
    let resolved = resolved(path);
    if path
        .components()
        .any(|part| matches!(part, Component::ParentDir))
        || !resolved.starts_with(practice)
    {
        return Err(
            "Robot files outside the practice project are locked during the lesson.".into(),
        );
    }
    // the owner file decides when the folder is swept, so the page never writes it.
    if resolved.starts_with(practice.join(OWNER_FILE)) {
        return Err("The practice project's owner file belongs to the editor.".into());
    }
    Ok(())
}

/// `guard_root` for a write, which also checks the file it lands on.
pub(crate) fn guard_write<R: tauri::Runtime>(
    app: &tauri::AppHandle<R>,
    root: &str,
    path: &str,
) -> Result<(), String> {
    guard_root(app, root)?;
    let practice = app.state::<PracticeProject>().folder();
    check_inside(practice.as_deref(), &Path::new(root).join(path))
}

pub(crate) fn guard_root<R: tauri::Runtime>(
    app: &tauri::AppHandle<R>,
    root: &str,
) -> Result<(), String> {
    let practice = app.state::<PracticeProject>().folder();
    check_inside(practice.as_deref(), Path::new(root))
}

/// Where a changed write keeps its backup: inside the practice folder for a
/// practice file, so nothing of the lesson lands in the app data directory.
pub(crate) fn backup_base<R: tauri::Runtime>(
    app: &tauri::AppHandle<R>,
    app_data: PathBuf,
) -> PathBuf {
    match app.state::<PracticeProject>().folder() {
        Some(practice) => practice.join(".tempo-backups"),
        None => app_data,
    }
}

fn template_path(relative: &str) -> Result<&Path, String> {
    let path = Path::new(relative);
    if relative.is_empty()
        || relative.contains('\\')
        || path
            .components()
            .any(|part| !matches!(part, Component::Normal(_)))
    {
        return Err(format!(
            "Practice file {relative:?} must be a relative path."
        ));
    }
    Ok(path)
}

/// Writes the template into `folder`, which must be new and empty. Every file
/// is created fresh, so a duplicate path or a symbolic link cannot redirect it.
fn write_template(folder: &Path, files: &[PracticeFile]) -> Result<(), String> {
    if files.is_empty() || files.len() > MAX_FILES {
        return Err("The practice template must hold between 1 and 64 files.".into());
    }
    for file in files {
        if file.contents.len() > MAX_FILE_BYTES {
            return Err(format!("Practice file {} is too large.", file.path));
        }
        let relative = template_path(&file.path)?;
        let target = folder.join(relative);
        if let Some(parent) = target.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("Cannot create {}: {e}", parent.display()))?;
        }
        if !resolved(&target).starts_with(folder) {
            return Err(format!(
                "Practice file {} leaves the practice folder.",
                file.path
            ));
        }
        let mut created = fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&target)
            .map_err(|e| format!("Cannot create {}: {e}", file.path))?;
        std::io::Write::write_all(&mut created, file.contents.as_bytes())
            .map_err(|e| format!("Cannot write {}: {e}", file.path))?;
    }
    Ok(())
}

/// Whether the process with id `pid` is running.
#[cfg(unix)]
fn process_alive(pid: u32) -> bool {
    let Ok(pid) = libc::pid_t::try_from(pid) else {
        return false;
    };
    // signal 0 checks for the process without signalling it; EPERM means it
    // exists under another user.
    let signalled = unsafe { libc::kill(pid, 0) } == 0;
    signalled || std::io::Error::last_os_error().raw_os_error() == Some(libc::EPERM)
}

#[cfg(windows)]
fn process_alive(pid: u32) -> bool {
    use windows_sys::Win32::Foundation::{
        CloseHandle, GetLastError, ERROR_ACCESS_DENIED, STILL_ACTIVE,
    };
    use windows_sys::Win32::System::Threading::{
        GetExitCodeProcess, OpenProcess, PROCESS_QUERY_LIMITED_INFORMATION,
    };
    unsafe {
        let handle = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, 0, pid);
        if handle.is_null() {
            // a process of another user or a protected one exists but refuses the query.
            return GetLastError() == ERROR_ACCESS_DENIED;
        }
        let mut code = 0u32;
        let running = GetExitCodeProcess(handle, &mut code) != 0 && code == STILL_ACTIVE as u32;
        CloseHandle(handle);
        running
    }
}

/// Removes the practice folders under `parent` whose editor process is gone,
/// and empty unowned ones older than [`UNOWNED_GRACE`].
fn sweep_stale(parent: &Path, alive: impl Fn(u32) -> bool) {
    let Ok(entries) = fs::read_dir(parent) else {
        return;
    };
    for entry in entries.flatten() {
        let kind = entry.file_type();
        if !entry.file_name().to_string_lossy().starts_with("lesson-")
            || !kind.is_ok_and(|kind| kind.is_dir() && !kind.is_symlink())
        {
            continue;
        }
        let owner = fs::read_to_string(entry.path().join(OWNER_FILE))
            .ok()
            .and_then(|text| text.trim().parse::<u32>().ok());
        match owner {
            Some(pid) if !alive(pid) => {
                let _ = fs::remove_dir_all(entry.path());
            }
            Some(_) => {}
            None => {
                let old = entry
                    .metadata()
                    .and_then(|metadata| metadata.modified())
                    .ok()
                    .and_then(|modified| SystemTime::now().duration_since(modified).ok())
                    .is_some_and(|age| age > UNOWNED_GRACE);
                if old {
                    // remove_dir refuses a folder that holds anything.
                    let _ = fs::remove_dir(entry.path());
                }
            }
        }
    }
}

/// Creates `parent` if needed and checks it is a real directory of this user,
/// so another account cannot plant or redirect the lesson's folder.
fn practice_parent(parent: &Path) -> Result<(), String> {
    fs::create_dir_all(parent).map_err(|e| format!("Cannot create the practice folder: {e}"))?;
    let metadata = fs::symlink_metadata(parent)
        .map_err(|e| format!("Cannot inspect the practice folder: {e}"))?;
    if !metadata.is_dir() || metadata.file_type().is_symlink() {
        return Err("The practice folder's parent must be a real directory.".into());
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt as _;
        if metadata.uid() != unsafe { libc::geteuid() } {
            return Err("The practice folder's parent belongs to another user.".into());
        }
    }
    Ok(())
}

fn create_in(parent: &Path, files: &[PracticeFile]) -> Result<PathBuf, String> {
    practice_parent(parent)?;
    sweep_stale(parent, process_alive);
    let folder = tempfile::Builder::new()
        .prefix("lesson-")
        .tempdir_in(parent)
        .map_err(|e| format!("Cannot create the practice folder: {e}"))?
        .keep();
    let folder = folder
        .canonicalize()
        .map_err(|e| format!("Cannot open the practice folder: {e}"))?;
    let owned = fs::write(folder.join(OWNER_FILE), std::process::id().to_string())
        .map_err(|e| format!("Cannot mark the practice folder: {e}"));
    if let Err(error) = owned.and_then(|()| write_template(&folder, files)) {
        let _ = fs::remove_dir_all(&folder);
        return Err(error);
    }
    Ok(folder)
}

/// A canonical path as the editor shows and sends it back: without the
/// Windows `\\?\` prefix, which would make the editor's `/` joins literal.
fn shown(path: &Path) -> Result<String, String> {
    tauri_plugin_dialog::FilePath::from(path.to_path_buf())
        .simplified()
        .into_path()
        .map_err(|e| format!("Invalid practice path: {e}"))?
        .to_str()
        .map(str::to_owned)
        .ok_or_else(|| "The practice folder path must contain valid Unicode.".into())
}

fn parent_dir<R: tauri::Runtime>(app: &tauri::AppHandle<R>) -> Result<PathBuf, String> {
    app.path()
        .app_cache_dir()
        .map(|cache| cache.join(PRACTICE_PARENT))
        .map_err(|e| format!("Cannot locate the app cache directory: {e}"))
}

/// Startup cleanup for practice folders a previous run left behind.
pub(crate) fn sweep_on_start<R: tauri::Runtime>(app: &tauri::AppHandle<R>) {
    if let Ok(parent) = parent_dir(app) {
        if practice_parent(&parent).is_ok() {
            sweep_stale(&parent, process_alive);
        }
    }
}

/// Opens or closes the lesson the host page shows. Closing deletes the
/// practice project, so robot-file commands work everywhere again. This runs
/// on the main thread, in the order the page sends it.
#[tauri::command]
pub fn set_practice_lesson<R: tauri::Runtime>(app: tauri::AppHandle<R>, open: bool) {
    let folder = app.state::<PracticeProject>().set_lesson(open);
    if folder.is_some() {
        std::thread::spawn(move || remove_folder(folder));
    }
}

/// Creates a fresh practice project from `files` and returns its folder. A
/// practice folder from an earlier start of the lesson is removed first. The
/// result is discarded when the lesson closed while it was being made.
#[tauri::command]
pub async fn create_practice_project<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
    files: Vec<PracticeFile>,
) -> Result<String, String> {
    let (session, previous) = app.state::<PracticeProject>().begin_create()?;
    let parent = parent_dir(&app)?;
    let folder = tauri::async_runtime::spawn_blocking(move || {
        remove_folder(previous);
        create_in(&parent, &files)
    })
    .await
    .map_err(|e| format!("Cannot create the practice folder: {e}"))??;
    let text = shown(&folder);
    match app
        .state::<PracticeProject>()
        .finish_create(session, folder)
    {
        Ok(stray) => remove_folder(stray),
        Err(unwanted) => {
            remove_folder(Some(unwanted));
            return Err("The lesson closed before its practice project was ready.".into());
        }
    }
    text
}

/// Deletes the practice project, if one exists. Robot-file commands work
/// everywhere again afterwards.
#[tauri::command]
pub async fn remove_practice_project<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
) -> Result<(), String> {
    let Some(folder) = app.state::<PracticeProject>().take() else {
        return Ok(());
    };
    tauri::async_runtime::spawn_blocking(move || {
        if !owned(&folder) {
            return Ok(());
        }
        match fs::remove_dir_all(&folder) {
            Ok(()) => Ok(()),
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(()),
            Err(error) => Err(format!("Cannot remove the practice project: {error}")),
        }
    })
    .await
    .map_err(|e| format!("Cannot remove the practice project: {e}"))?
}

/// The folder picker for the lesson, opened inside the practice folder. Only a
/// folder inside it is returned; anything else is refused.
#[tauri::command]
pub async fn pick_practice_folder<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
) -> Result<Option<String>, String> {
    let practice = app
        .state::<PracticeProject>()
        .folder()
        .ok_or("The practice project is not ready.")?;
    tauri::async_runtime::spawn_blocking(move || {
        let Some(selected) = app
            .dialog()
            .file()
            .set_title("Select the practice robot folder")
            .set_directory(&practice)
            .blocking_pick_folder()
        else {
            return Ok(None);
        };
        let path = selected
            .into_path()
            .map_err(|e| format!("Invalid directory: {e}"))?
            .canonicalize()
            .map_err(|e| format!("Cannot open the selected folder: {e}"))?;
        if !path.starts_with(&practice) {
            return Err("Choose PracticeRobot, the folder Tempo made for this lesson.".into());
        }
        shown(&path).map(Some)
    })
    .await
    .map_err(|e| format!("The folder selector failed: {e}"))?
}

/// The source file `relative` inside the practice folder, as long as it is a
/// regular robot source file there.
fn practice_source(practice: &Path, relative: &str) -> Result<PathBuf, String> {
    let file = practice
        .join(template_path(relative)?)
        .canonicalize()
        .map_err(|e| format!("Cannot open {relative}: {e}"))?;
    let extension = file.extension().and_then(|ext| ext.to_str()).unwrap_or("");
    if !file.starts_with(practice) || !file.is_file() || !OPENABLE_EXTENSIONS.contains(&extension) {
        return Err("Only robot source files in the practice project open from the lesson.".into());
    }
    Ok(file)
}

/// The file as the system opener receives it: without the Windows `\\?\`
/// prefix, which programs opened by association cannot read.
fn opener_path(file: &Path) -> Result<PathBuf, String> {
    shown(file).map(PathBuf::from)
}

#[cfg(not(windows))]
fn opener(file: &Path, platform: &str) -> Result<Command, String> {
    let mut command = match platform {
        "linux" => Command::new("xdg-open"),
        "macos" => Command::new("open"),
        _ => return Err("Opening files is unavailable on this platform.".into()),
    };
    command
        .arg(file)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    Ok(command)
}

#[cfg(not(windows))]
fn open_with_system(file: &Path, shown_path: &str) -> Result<(), String> {
    let status = opener(file, std::env::consts::OS)?
        .status()
        .map_err(|e| format!("Cannot open {shown_path}: {e}"))?;
    if status.success() {
        Ok(())
    } else {
        Err(format!("No program is set up to open {shown_path}."))
    }
}

/// Opens the file with its associated program, without a shell parsing the
/// path. A file type with no program is refused before anything opens, and
/// ShellExecuteExW runs with SEE_MASK_FLAG_NO_UI, so Windows never shows its
/// open-with picker; failures come back as errors.
#[cfg(windows)]
fn open_with_system(file: &Path, shown_path: &str) -> Result<(), String> {
    use std::os::windows::ffi::OsStrExt as _;
    use windows_sys::Win32::Foundation::{GetLastError, ERROR_NO_ASSOCIATION};
    use windows_sys::Win32::UI::Shell::{
        AssocQueryStringW, ShellExecuteExW, ASSOCF_INIT_IGNOREUNKNOWN, ASSOCSTR_EXECUTABLE,
        SEE_MASK_FLAG_NO_UI, SEE_MASK_NOASYNC, SHELLEXECUTEINFOW,
    };
    use windows_sys::Win32::UI::WindowsAndMessaging::SW_SHOWNORMAL;
    let wide = |text: &std::ffi::OsStr| text.encode_wide().chain([0]).collect::<Vec<u16>>();
    let no_program = || format!("No program is set up to open {shown_path}.");
    let extension = file
        .extension()
        .map(|ext| wide(format!(".{}", ext.to_string_lossy()).as_ref()))
        .ok_or_else(no_program)?;
    let verb = wide("open".as_ref());
    let mut length = 0u32;
    // with ASSOCF_INIT_IGNOREUNKNOWN an unregistered type fails instead of naming the picker.
    let associated = unsafe {
        AssocQueryStringW(
            ASSOCF_INIT_IGNOREUNKNOWN,
            ASSOCSTR_EXECUTABLE,
            extension.as_ptr(),
            verb.as_ptr(),
            std::ptr::null_mut(),
            &mut length,
        )
    };
    if associated < 0 || length == 0 {
        return Err(no_program());
    }
    let target = wide(file.as_os_str());
    let mut info: SHELLEXECUTEINFOW = unsafe { std::mem::zeroed() };
    info.cbSize = std::mem::size_of::<SHELLEXECUTEINFOW>() as u32;
    info.fMask = SEE_MASK_FLAG_NO_UI | SEE_MASK_NOASYNC;
    info.lpVerb = verb.as_ptr();
    info.lpFile = target.as_ptr();
    info.nShow = SW_SHOWNORMAL;
    if unsafe { ShellExecuteExW(&mut info) } != 0 {
        return Ok(());
    }
    match unsafe { GetLastError() } {
        ERROR_NO_ASSOCIATION => Err(no_program()),
        code => Err(format!("Cannot open {shown_path} (Windows error {code}).")),
    }
}

/// Opens a practice source file in the system's editor for that file type.
#[tauri::command]
pub async fn open_practice_file<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
    path: String,
) -> Result<(), String> {
    let practice = app
        .state::<PracticeProject>()
        .folder()
        .ok_or("The practice project is not ready.")?;
    let file = opener_path(&practice_source(&practice, &path)?)?;
    tauri::async_runtime::spawn_blocking(move || open_with_system(&file, &path))
        .await
        .map_err(|e| format!("Cannot open the file: {e}"))?
}

#[cfg(test)]
mod tests {
    use super::*;

    fn template() -> Vec<PracticeFile> {
        [
            ("PracticeRobot/build.gradle", "plugins {}"),
            (
                "PracticeRobot/src/main/java/frc/robot/Robot.java",
                "class Robot {}",
            ),
        ]
        .into_iter()
        .map(|(path, contents)| PracticeFile {
            path: path.into(),
            contents: contents.into(),
        })
        .collect()
    }

    #[test]
    fn creates_the_template_in_a_new_folder_and_removes_it() {
        let parent = tempfile::tempdir().unwrap();
        let first = create_in(parent.path(), &template()).unwrap();
        let second = create_in(parent.path(), &template()).unwrap();
        assert_ne!(first, second);
        assert!(first.starts_with(parent.path().canonicalize().unwrap()));
        assert_eq!(
            fs::read_to_string(first.join("PracticeRobot/src/main/java/frc/robot/Robot.java"))
                .unwrap(),
            "class Robot {}"
        );
        fs::remove_dir_all(&first).unwrap();
        assert!(!first.exists());
        assert!(second.exists());
    }

    #[test]
    fn template_paths_cannot_leave_the_folder() {
        let parent = tempfile::tempdir().unwrap();
        for path in [
            "../escape.java",
            "/tmp/escape.java",
            "a/../../escape.java",
            "a\\..\\escape.java",
            "",
            ".",
        ] {
            let files = vec![PracticeFile {
                path: path.into(),
                contents: "x".into(),
            }];
            assert!(create_in(parent.path(), &files).is_err(), "{path}");
        }
        // a failed template leaves no folder behind.
        assert_eq!(fs::read_dir(parent.path()).unwrap().count(), 0);
        assert!(!parent.path().parent().unwrap().join("escape.java").exists());
    }

    #[test]
    fn duplicate_template_files_are_refused() {
        let parent = tempfile::tempdir().unwrap();
        let mut files = template();
        files.push(PracticeFile {
            path: "PracticeRobot/build.gradle".into(),
            contents: "second".into(),
        });
        assert!(create_in(parent.path(), &files).is_err());
        assert_eq!(fs::read_dir(parent.path()).unwrap().count(), 0);
    }

    #[test]
    fn robot_files_outside_the_practice_folder_are_locked() {
        let parent = tempfile::tempdir().unwrap();
        let practice = create_in(parent.path(), &template()).unwrap();
        let robot = practice.join("PracticeRobot/src/main/java");
        assert!(check_inside(Some(&practice), &robot).is_ok());
        assert!(check_inside(Some(&practice), &practice.join("PracticeRobot/new/folder")).is_ok());
        let team = tempfile::tempdir().unwrap();
        for outside in [
            team.path().to_path_buf(),
            parent.path().to_path_buf(),
            practice.join("../other"),
            practice.join("PracticeRobot/../../other"),
            PathBuf::from(format!("{}-sibling", practice.display())),
        ] {
            assert!(
                check_inside(Some(&practice), &outside).is_err(),
                "{}",
                outside.display()
            );
        }
        // without a lesson nothing is locked.
        assert!(check_inside(None, team.path()).is_ok());
    }

    #[test]
    fn the_owner_file_is_not_the_pages_to_write() {
        let parent = tempfile::tempdir().unwrap();
        let practice = create_in(parent.path(), &template()).unwrap();
        assert!(check_inside(Some(&practice), &practice.join(OWNER_FILE))
            .unwrap_err()
            .contains("owner file"));
        assert!(check_inside(Some(&practice), &practice.join(".tempo-lesson-owner-not")).is_ok());
    }

    #[cfg(unix)]
    #[test]
    fn a_symbolic_link_out_of_the_practice_folder_is_locked() {
        let parent = tempfile::tempdir().unwrap();
        let practice = create_in(parent.path(), &template()).unwrap();
        let team = tempfile::tempdir().unwrap();
        let link = practice.join("PracticeRobot/team");
        std::os::unix::fs::symlink(team.path(), &link).unwrap();
        assert!(check_inside(Some(&practice), &link).is_err());
        assert!(check_inside(Some(&practice), &link.join("src/main/java")).is_err());
    }

    #[test]
    fn only_folders_of_exited_editors_are_swept() {
        let parent = tempfile::tempdir().unwrap();
        let practice = create_in(parent.path(), &template()).unwrap();
        assert_eq!(
            fs::read_to_string(practice.join(OWNER_FILE)).unwrap(),
            std::process::id().to_string()
        );
        let other = parent.path().join("keep-me");
        fs::create_dir(&other).unwrap();
        let unowned = parent.path().join("lesson-new");
        fs::create_dir(&unowned).unwrap();
        // this process is running, and an unowned folder this young may be mid-create.
        sweep_stale(parent.path(), process_alive);
        assert!(practice.exists() && unowned.exists());
        sweep_stale(parent.path(), |_| true);
        assert!(practice.exists());
        sweep_stale(parent.path(), |_| false);
        assert!(!practice.exists());
        assert!(other.exists() && unowned.exists());
    }

    #[test]
    fn ending_a_lesson_removes_only_the_folder_this_editor_made() {
        let parent = tempfile::tempdir().unwrap();
        let practice = create_in(parent.path(), &template()).unwrap();
        // the practice folder is moved away and a folder of the team's put in its place.
        let moved = parent.path().join("moved-away");
        fs::rename(&practice, &moved).unwrap();
        fs::create_dir(&practice).unwrap();
        let team_code = practice.join("Robot.java");
        fs::write(&team_code, "class Robot {}").unwrap();
        remove_folder(Some(practice.clone()));
        assert!(team_code.exists());
        assert!(moved.join(OWNER_FILE).exists());
        // a folder another editor owns is not this one's to remove either.
        fs::write(practice.join(OWNER_FILE), (u32::MAX - 1).to_string()).unwrap();
        remove_folder(Some(practice.clone()));
        assert!(team_code.exists());
        let practice = create_in(parent.path(), &template()).unwrap();
        remove_folder(Some(practice.clone()));
        assert!(!practice.exists());
    }

    #[cfg(unix)]
    #[test]
    fn an_old_folder_without_an_owner_is_swept_only_when_empty() {
        let parent = tempfile::tempdir().unwrap();
        let old = SystemTime::now() - 2 * UNOWNED_GRACE;
        let empty = parent.path().join("lesson-empty");
        let filled = parent.path().join("lesson-filled");
        for folder in [&empty, &filled] {
            fs::create_dir(folder).unwrap();
        }
        fs::write(filled.join("Robot.java"), "class Robot {}").unwrap();
        for folder in [&empty, &filled] {
            fs::File::open(folder).unwrap().set_modified(old).unwrap();
        }
        sweep_stale(parent.path(), |_| true);
        assert!(!empty.exists());
        assert!(filled.join("Robot.java").exists());
    }

    #[test]
    fn the_running_editor_counts_as_alive() {
        assert!(process_alive(std::process::id()));
        assert!(!process_alive(u32::MAX - 1));
    }

    #[test]
    fn the_practice_parent_must_be_a_real_directory() {
        let base = tempfile::tempdir().unwrap();
        let parent = base.path().join("practice-projects");
        practice_parent(&parent).unwrap();
        assert!(parent.is_dir());
        let file = base.path().join("file");
        fs::write(&file, "").unwrap();
        assert!(practice_parent(&file).is_err());
        #[cfg(unix)]
        {
            let link = base.path().join("link");
            std::os::unix::fs::symlink(&parent, &link).unwrap();
            assert!(practice_parent(&link)
                .unwrap_err()
                .contains("real directory"));
            assert!(create_in(&link, &template()).is_err());
        }
    }

    #[test]
    fn a_create_finishing_after_the_lesson_closed_is_discarded() {
        let state = PracticeProject::default();
        assert!(state.begin_create().is_err());
        state.set_lesson(true);
        let (session, previous) = state.begin_create().unwrap();
        assert!(previous.is_none());
        // the lesson closes while the folder is being written.
        state.set_lesson(false);
        let parent = tempfile::tempdir().unwrap();
        let folder = create_in(parent.path(), &template()).unwrap();
        assert_eq!(state.finish_create(session, folder.clone()), Err(folder));
        assert!(state.folder().is_none());
        // reopening the lesson does not revive the earlier create either.
        state.set_lesson(true);
        let late = create_in(parent.path(), &template()).unwrap();
        assert!(state.finish_create(session, late).is_err());
        let (current, _) = state.begin_create().unwrap();
        let kept = create_in(parent.path(), &template()).unwrap();
        assert_eq!(state.finish_create(current, kept.clone()), Ok(None));
        assert_eq!(state.folder(), Some(kept.clone()));
        assert_eq!(state.set_lesson(false), Some(kept));
    }

    #[test]
    fn only_practice_source_files_open() {
        let parent = tempfile::tempdir().unwrap();
        let practice = create_in(parent.path(), &template()).unwrap();
        assert!(practice_source(
            &practice,
            "PracticeRobot/src/main/java/frc/robot/Robot.java"
        )
        .is_ok());
        for path in [
            "PracticeRobot/build.gradle",
            "PracticeRobot",
            "../Robot.java",
            "PracticeRobot/missing.java",
        ] {
            assert!(practice_source(&practice, path).is_err(), "{path}");
        }
    }

    fn invoke(
        webview: &tauri::WebviewWindow<tauri::test::MockRuntime>,
        cmd: &str,
        body: serde_json::Value,
    ) -> Result<serde_json::Value, String> {
        tauri::test::get_ipc_response(
            webview,
            tauri::webview::InvokeRequest {
                cmd: cmd.into(),
                callback: tauri::ipc::CallbackFn(0),
                error: tauri::ipc::CallbackFn(1),
                url: if cfg!(windows) {
                    "http://tauri.localhost"
                } else {
                    "tauri://localhost"
                }
                .parse()
                .unwrap(),
                body: body.into(),
                headers: Default::default(),
                invoke_key: tauri::test::INVOKE_KEY.into(),
            },
        )
        .map(|response| response.deserialize().unwrap())
        .map_err(|error| error.as_str().unwrap_or_default().to_owned())
    }

    type MockApp = tauri::App<tauri::test::MockRuntime>;
    type MockWebview = tauri::WebviewWindow<tauri::test::MockRuntime>;

    fn mock_app() -> (MockApp, MockWebview) {
        let app = tauri::test::mock_builder()
            .manage(PracticeProject::default())
            .invoke_handler(tauri::generate_handler![
                crate::code_sync::create_code_file,
                crate::code_sync::list_code_files,
                crate::code_sync::read_code_file,
                crate::code_sync::read_deploy_pack,
                crate::code_sync::write_code_file,
                crate::code_sync::write_deploy_pack,
                remove_practice_project,
                set_practice_lesson,
                create_practice_project
            ])
            .build(tauri::generate_context!())
            .unwrap();
        let webview = tauri::WebviewWindowBuilder::new(&app, "main", Default::default())
            .build()
            .unwrap();
        (app, webview)
    }

    /// Opens a lesson and stores `practice` as its folder, as a create does.
    fn store(app: &MockApp, practice: &Path) {
        let state = app.state::<PracticeProject>();
        state.set_lesson(true);
        let (session, _) = state.begin_create().unwrap();
        state
            .finish_create(session, practice.to_path_buf())
            .unwrap();
    }

    fn template_json() -> serde_json::Value {
        serde_json::json!({ "files": [{ "path": "PracticeRobot/Robot.java", "contents": "class Robot {}" }] })
    }

    #[test]
    fn a_practice_project_needs_an_open_lesson_and_ends_with_it() {
        let (app, webview) = mock_app();
        assert!(invoke(&webview, "create_practice_project", template_json())
            .unwrap_err()
            .contains("lesson is open"));
        invoke(
            &webview,
            "set_practice_lesson",
            serde_json::json!({ "open": true }),
        )
        .unwrap();
        let folder = PathBuf::from(
            invoke(&webview, "create_practice_project", template_json())
                .unwrap()
                .as_str()
                .unwrap(),
        );
        assert!(folder.join("PracticeRobot/Robot.java").is_file());
        assert!(folder.starts_with(app.path().app_cache_dir().unwrap().join(PRACTICE_PARENT)));
        invoke(
            &webview,
            "set_practice_lesson",
            serde_json::json!({ "open": false }),
        )
        .unwrap();
        assert!(app.state::<PracticeProject>().folder().is_none());
        // closing removes the folder on a background thread.
        for _ in 0..200 {
            if !folder.exists() {
                break;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        assert!(!folder.exists());
    }

    #[test]
    fn a_page_reload_or_exit_unlocks_the_team_folder() {
        let (app, webview) = mock_app();
        let team = tempfile::tempdir().unwrap();
        fs::write(team.path().join("Robot.java"), "team").unwrap();
        let read = |webview: &MockWebview| {
            invoke(
                webview,
                "read_code_file",
                serde_json::json!({ "root": team.path().to_str().unwrap(), "path": "Robot.java" }),
            )
        };
        let parent = tempfile::tempdir().unwrap();
        let practice = create_in(parent.path(), &template()).unwrap();
        store(&app, &practice);
        assert!(read(&webview).unwrap_err().contains("locked"));
        // the lesson frame loading keeps the lesson.
        on_page_load(
            app.handle(),
            &"tauri://localhost/?practice=1&lesson=robot-project"
                .parse()
                .unwrap(),
        );
        assert!(read(&webview).is_err());
        // the editor page reloading ends it.
        on_page_load(app.handle(), &"tauri://localhost/".parse().unwrap());
        assert_eq!(read(&webview).unwrap(), "team");
        assert!(!practice.exists());
        assert!(invoke(&webview, "create_practice_project", template_json()).is_err());

        let again = create_in(parent.path(), &template()).unwrap();
        store(&app, &again);
        on_exit(app.handle());
        assert_eq!(read(&webview).unwrap(), "team");
        assert!(!again.exists());
    }

    #[test]
    fn while_a_lesson_runs_robot_file_commands_stay_in_its_folder() {
        let (app, webview) = mock_app();
        let parent = tempfile::tempdir().unwrap();
        let practice = create_in(parent.path(), &template()).unwrap();
        let team = tempfile::tempdir().unwrap();
        fs::write(team.path().join("Robot.java"), "team").unwrap();
        store(&app, &practice);

        let robot = practice.join("PracticeRobot/src/main/java");
        let team_root = team.path().to_str().unwrap();
        let blocked = [
            (
                "write_code_file",
                serde_json::json!({ "root": team_root, "path": "Robot.java", "expectedContents": "team", "contents": "lesson" }),
            ),
            (
                "create_code_file",
                serde_json::json!({ "root": team_root, "path": "New.java", "contents": "lesson" }),
            ),
            (
                "write_deploy_pack",
                serde_json::json!({ "root": team_root, "expectedContents": null, "contents": "pack" }),
            ),
            (
                "read_code_file",
                serde_json::json!({ "root": team_root, "path": "Robot.java" }),
            ),
            (
                "list_code_files",
                serde_json::json!({ "root": team_root, "extensions": ["java"] }),
            ),
            ("read_deploy_pack", serde_json::json!({ "root": team_root })),
        ];
        for (cmd, body) in &blocked {
            let error = invoke(&webview, cmd, body.clone()).unwrap_err();
            assert!(error.contains("locked"), "{cmd}: {error}");
        }
        assert_eq!(
            fs::read_to_string(team.path().join("Robot.java")).unwrap(),
            "team"
        );
        assert!(!team.path().join("New.java").exists());
        assert!(!team.path().join("src").exists());

        let owner = fs::read_to_string(practice.join(OWNER_FILE)).unwrap();
        let error = invoke(
            &webview,
            "write_code_file",
            serde_json::json!({ "root": practice.to_str().unwrap(), "path": OWNER_FILE, "expectedContents": owner, "contents": "1" }),
        )
        .unwrap_err();
        assert!(error.contains("owner file"), "{error}");
        assert_eq!(
            fs::read_to_string(practice.join(OWNER_FILE)).unwrap(),
            owner
        );

        // inside the practice folder the same commands work, and a changed
        // write keeps its backup there too.
        let root = robot.to_str().unwrap();
        invoke(
            &webview,
            "write_code_file",
            serde_json::json!({ "root": root, "path": "frc/robot/Robot.java", "expectedContents": "class Robot {}", "contents": "class Robot { }" }),
        )
        .unwrap();
        let project = practice.join("PracticeRobot");
        invoke(
            &webview,
            "write_deploy_pack",
            serde_json::json!({ "root": project.to_str().unwrap(), "expectedContents": null, "contents": "pack" }),
        )
        .unwrap();
        assert_eq!(
            fs::read_to_string(project.join("src/main/deploy/tempo/game.toml")).unwrap(),
            "pack"
        );
        assert!(practice.join(".tempo-backups/code-sync/backups").is_dir());

        invoke(&webview, "remove_practice_project", serde_json::json!({})).unwrap();
        assert!(!practice.exists());
        // with the lesson over, the team folder is reachable again.
        assert_eq!(
            invoke(
                &webview,
                "read_code_file",
                serde_json::json!({ "root": team_root, "path": "Robot.java" }),
            )
            .unwrap(),
            "team"
        );
    }

    #[cfg(not(windows))]
    #[test]
    fn the_opener_runs_without_a_shell() {
        let file = Path::new("/practice/Robot.java");
        for (platform, program) in [("linux", "xdg-open"), ("macos", "open")] {
            let command = opener(file, platform).unwrap();
            assert_eq!(command.get_program(), program);
            assert_eq!(command.get_args().collect::<Vec<_>>(), [file.as_os_str()]);
        }
        assert!(opener(file, "plan9").is_err());
    }

    #[test]
    fn the_opener_receives_a_plain_path() {
        let parent = tempfile::tempdir().unwrap();
        let practice = create_in(parent.path(), &template()).unwrap();
        let source = practice_source(
            &practice,
            "PracticeRobot/src/main/java/frc/robot/Robot.java",
        )
        .unwrap();
        let path = opener_path(&source).unwrap();
        assert!(path.is_file());
        assert!(!path.to_string_lossy().starts_with(r"\\?\"));
    }

    #[cfg(windows)]
    #[test]
    fn windows_opens_the_path_without_its_verbatim_prefix() {
        let parent = tempfile::tempdir().unwrap();
        let practice = create_in(parent.path(), &template()).unwrap();
        let source = practice_source(
            &practice,
            "PracticeRobot/src/main/java/frc/robot/Robot.java",
        )
        .unwrap();
        assert!(source.to_string_lossy().starts_with(r"\\?\"));
        let path = opener_path(&source).unwrap();
        assert!(!path.to_string_lossy().starts_with(r"\\?\"));
        assert_eq!(path.canonicalize().unwrap(), source);
        // a file with no associated program is reported before any picker could show.
        let unknown = practice.join("PracticeRobot/notes.tempo-unassociated");
        fs::write(&unknown, "").unwrap();
        assert!(open_with_system(&unknown, "notes").is_err());
    }
}
