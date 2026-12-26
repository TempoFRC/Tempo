// Tauri shell for the React editor in gui/web, assembled into dist/
// by scripts/build.mjs. The frontend calls these commands through
// @tauri-apps/api to write generated autos directly into robot project files.
// Outside Tauri, the editor uses browser downloads.

use std::fs;
use std::io::Write as _;
use std::time::Duration;

use tauri::webview::PageLoadEvent;
use tauri::Manager as _;

mod close;
mod code_sync;
mod display_facts;
#[cfg(target_os = "linux")]
mod display_link;
mod downloads;
mod external_link;
mod linux_display;
mod path_picker;
mod practice_project;
mod updater;
#[cfg(target_os = "linux")]
mod wayland_surface;
mod zoom;

// Registration and ACL coverage use the same command list.
macro_rules! editor_commands {
    ($($callback:ident)::+) => {
        $($callback)::+![
            write_file,
            read_file,
            code_sync::read_code_file,
            code_sync::read_deploy_pack,
            code_sync::write_deploy_pack,
            code_sync::list_code_files,
            code_sync::list_folder_entries,
            code_sync::list_code_backups,
            code_sync::read_code_backup,
            code_sync::restore_code_backup,
            code_sync::write_code_file,
            code_sync::create_code_file,
            path_picker::pick_codebase_path,
            path_picker::pick_new_code_file,
            practice_project::set_practice_lesson,
            practice_project::create_practice_project,
            practice_project::remove_practice_project,
            practice_project::pick_practice_folder,
            practice_project::open_practice_file,
            external_link::open_external_url,
            zoom::ui_zoom,
            zoom::set_ui_zoom,
            display_facts::display_facts,
            updater::check_update,
            updater::install_update,
            close::finish_save,
            smoke_report
        ]
    };
}

/// Resolve a persistence name such as `tempo-packs-v3.json` under the app data
/// directory, independent of the process's working directory. An absolute
/// path is refused.
pub(crate) fn resolve_path<R: tauri::Runtime>(
    app: &tauri::AppHandle<R>,
    path: &str,
) -> Result<std::path::PathBuf, String> {
    let base = app
        .path()
        .app_data_dir()
        .map_err(|e| format!("no app data dir: {e}"))?;
    resolve_under(&base, std::path::Path::new(path))
}

/// Join a relative persistence name to the app data directory. Reject parent
/// components, drive prefixes and roots to keep the result inside that directory.
fn resolve_under(
    base: &std::path::Path,
    relative: &std::path::Path,
) -> Result<std::path::PathBuf, String> {
    use std::path::Component;
    if relative.components().any(|part| {
        matches!(
            part,
            Component::ParentDir | Component::Prefix(_) | Component::RootDir
        )
    }) {
        return Err(format!(
            "refusing to resolve {} outside the app data directory",
            relative.display()
        ));
    }
    Ok(base.join(relative))
}

/// Write `contents` to the editor's persistence file `path`, a name under the
/// app data directory. Returns an error string the editor surfaces.
#[tauri::command]
async fn write_file<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
    path: String,
    contents: String,
) -> Result<(), String> {
    write_in_turn(resolve_path(&app, &path)?, contents).await
}

/// One record file is read or replaced at a time, in the order asked. A write
/// flushes to disk before its rename, and a read that follows it, as a reload
/// right after an edit sends, has to find the new file.
static FILE_TURN: tauri::async_runtime::Mutex<()> = tauri::async_runtime::Mutex::const_new(());

async fn write_in_turn(full: std::path::PathBuf, contents: String) -> Result<(), String> {
    let _turn = FILE_TURN.lock().await;
    let shown = full.display().to_string();
    // the flush to disk runs off the main thread, which draws the window.
    tauri::async_runtime::spawn_blocking(move || replace_file(&full, &contents))
        .await
        .map_err(|e| format!("write {shown}: {e}"))?
}

async fn read_in_turn(full: std::path::PathBuf) -> Result<String, String> {
    let _turn = FILE_TURN.lock().await;
    let shown = full.display().to_string();
    tauri::async_runtime::spawn_blocking(move || read_text(&full))
        .await
        .map_err(|e| format!("read {shown}: {e}"))?
}

/// Replace `full` with `contents` through a temporary file in the same folder
/// and a rename, so a write that fails or is cut off leaves the previous file
/// whole. The file keeps its permissions; a new one gets the default for new files.
fn replace_file(full: &std::path::Path, contents: &str) -> Result<(), String> {
    let failed = |e: std::io::Error| format!("write {}: {e}", full.display());
    let parent = full
        .parent()
        .ok_or_else(|| format!("write {}: no parent folder", full.display()))?;
    let _ = fs::create_dir_all(parent);
    let kept = match fs::metadata(full) {
        Ok(metadata) => Some(metadata.permissions()),
        Err(_) => None,
    };
    if kept
        .as_ref()
        .is_some_and(|permissions| permissions.readonly())
    {
        return Err(failed(std::io::ErrorKind::PermissionDenied.into()));
    }
    let mut pending = tempfile::Builder::new();
    pending.prefix(WRITE_PREFIX);
    #[cfg(unix)]
    {
        // the mode fs::write gives a new file: the process umask applies to it.
        use std::os::unix::fs::PermissionsExt as _;
        pending.permissions(fs::Permissions::from_mode(0o666));
    }
    let mut pending = pending.tempfile_in(parent).map_err(failed)?;
    pending.write_all(contents.as_bytes()).map_err(failed)?;
    if let Some(permissions) = kept {
        pending
            .as_file()
            .set_permissions(permissions)
            .map_err(failed)?;
    }
    pending.as_file().sync_all().map_err(failed)?;
    pending.persist(full).map_err(|e| failed(e.error))?;
    Ok(())
}

/// What the name of a write's temporary file starts with.
const WRITE_PREFIX: &str = ".tempo-write-";

/// How long a write's temporary file has to sit untouched before the start-up
/// sweep takes it for abandoned. No write runs that long, so the file of a
/// write in progress in another copy of the app is left alone.
const ABANDONED_WRITE: Duration = Duration::from_secs(60);

/// Remove the temporary files that writes left in `folder` when the app ended
/// before their rename. Each is as large as the record it was written for.
fn sweep_abandoned_writes(folder: &std::path::Path) {
    let Ok(entries) = fs::read_dir(folder) else {
        return;
    };
    for entry in entries.flatten() {
        let abandoned = entry
            .file_name()
            .to_string_lossy()
            .starts_with(WRITE_PREFIX)
            && entry.metadata().is_ok_and(|metadata| {
                metadata.is_file()
                    && metadata
                        .modified()
                        .ok()
                        .and_then(|modified| modified.elapsed().ok())
                        .is_some_and(|age| age > ABANDONED_WRITE)
            });
        if abandoned {
            let _ = fs::remove_file(entry.path());
        }
    }
}

/// Read the editor's persistence file `path`, resolved as in `write_file`.
#[tauri::command]
async fn read_file<R: tauri::Runtime>(
    app: tauri::AppHandle<R>,
    path: String,
) -> Result<String, String> {
    read_in_turn(resolve_path(&app, &path)?).await
}

/// The error keeps the system's own text. The page takes a record for
/// missing only when it reads `(os error 2)` or `(os error 3)` there
/// (`loadPersistedChecked` in web/src/workspace/persist.ts), and refuses to
/// start on any other failure.
fn read_text(full: &std::path::Path) -> Result<String, String> {
    fs::read_to_string(full).map_err(|e| format!("read {}: {e}", full.display()))
}

// CI smoke test
//
// With TEMPO_SMOKE_TEST set, the bundle workflow checks for launch failures:
// a missing Windows WebView2 runtime, missing AppImage libraries, or a DMG app
// that crashes on startup. After page load, an injected probe checks whether
// React mounted a child element and reports through the process exit code.
//
//   exit 0   the editor rendered
//   exit 1   the page loaded but nothing mounted within 15 s
//            (the probe includes any page errors)
//   exit 2   nothing loaded at all before the watchdog fired
//            (TEMPO_SMOKE_TIMEOUT_MS, default 60 s: no window, no webview)
//
// The hook, watchdog and smoke_report require the variable, so page content
// cannot exit a normal launch.
const SMOKE_ENV: &str = "TEMPO_SMOKE_TEST";
/// optional file the verdict line is appended to. Release builds on Windows
/// have no console (windows_subsystem = "windows" in main.rs), so stderr is
/// lost there and this file is how the workflow reads the reason for a failure.
const SMOKE_LOG_ENV: &str = "TEMPO_SMOKE_LOG";
const SMOKE_TIMEOUT_ENV: &str = "TEMPO_SMOKE_TIMEOUT_MS";

// #root is the mount point index.html gives React (createRoot in
// web/src/main.tsx). A child element there is the first render; an editor
// that threw during boot leaves it empty.
const SMOKE_PROBE: &str = r##"
(() => {
  const t0 = performance.now();
  const errors = [];
  addEventListener("error", (e) => errors.push(String(e.message || e)));
  addEventListener("unhandledrejection", (e) => errors.push(String(e.reason)));
  const report = (rendered) =>
    window.__TAURI__.core.invoke("smoke_report", {
      rendered,
      ms: Math.round(performance.now() - t0),
      title: document.title,
      errors,
    });
  const tick = () => {
    const root = document.getElementById("root");
    if (root && root.childElementCount > 0) return report(true);
    if (performance.now() - t0 > 15000) return report(false);
    setTimeout(tick, 50);
  };
  tick();
})();
"##;

fn smoke_log(line: &str) {
    eprintln!("{line}");
    if let Some(path) = std::env::var_os(SMOKE_LOG_ENV) {
        if let Ok(mut f) = fs::OpenOptions::new().create(true).append(true).open(path) {
            let _ = writeln!(f, "{line}");
        }
    }
}

/// the probe's one call back into the shell. Exits the process with the verdict.
#[tauri::command]
fn smoke_report(
    app: tauri::AppHandle,
    rendered: bool,
    ms: u64,
    title: String,
    errors: Vec<String>,
) {
    if std::env::var_os(SMOKE_ENV).is_none() {
        return;
    }
    smoke_log(&format!(
        "smoke: rendered={rendered} title={title:?} after {ms} ms, page errors: {errors:?}"
    ));
    app.exit(if rendered { 0 } else { 1 });
}

/// Build the main window from its configuration (tauri.conf.json, created
/// here rather than at startup) with what the display offers: KWin's own
/// title bar where the compositor draws server-side decorations, and the
/// browser's colours wherever a colour-managed compositor decodes the browser
/// differently from the editor (wayland_surface.rs). The page learns whether
/// it must apply the colour filter itself from `window.__TEMPO_DISPLAY__`,
/// set before its scripts run, and later from display_facts.rs.
fn create_main_window(app: &tauri::App) -> tauri::Result<()> {
    let config = app
        .config()
        .app
        .windows
        .iter()
        .find(|w| w.label == "main")
        .cloned()
        .unwrap_or_default();
    let builder = tauri::WebviewWindowBuilder::from_config(app.handle(), &config)?;
    #[cfg(target_os = "linux")]
    let (builder, plan, server_decorations) = match wayland_surface::probe() {
        // hidden until the title bar is settled: GTK fixes the decoration
        // mode when it first shows the window.
        Some((plan, true)) => (builder.visible(false), plan, true),
        Some((plan, false)) => (builder, plan, false),
        None => (builder, wayland_surface::ColorPlan::Nothing, false),
    };
    #[cfg(target_os = "linux")]
    let page_filter = plan == wayland_surface::ColorPlan::PageFilter;
    #[cfg(not(target_os = "linux"))]
    let (page_filter, server_decorations) = (false, false);
    display_facts::set_page_filter(page_filter);
    let window = builder
        .initialization_script(format!(
            "window.__TEMPO_DISPLAY__ = Object.freeze({{ browserColorFilter: {page_filter} }});"
        ))
        .on_download(downloads::on_download)
        .build()?;
    #[cfg(target_os = "linux")]
    let handle = window.gtk_window();
    #[cfg(not(target_os = "linux"))]
    let handle = Err::<(), ()>(());
    #[cfg(target_os = "linux")]
    let app_handle = app.handle().clone();
    display_facts::customize_then_show(
        handle,
        |_gtk_window| {
            #[cfg(target_os = "linux")]
            {
                if server_decorations {
                    wayland_surface::use_server_decorations(_gtk_window);
                }
                if plan == wayland_surface::ColorPlan::Describe {
                    wayland_surface::describe_window(_gtk_window, move || {
                        display_facts::enable_page_filter(&app_handle)
                    });
                }
            }
        },
        server_decorations && config.visible,
        || window.show(),
    )
}

/// Whether this launch hands over to a copy of the app that is already
/// running. Every window saves whole workspace records into the one app data
/// directory, so a second copy would overwrite the first one's work. A smoke
/// launch always loads its own page, because its exit code is the verdict.
/// On Linux the guard is the session bus, and tauri-plugin-single-instance
/// 2.4.5 panics on a bus address it cannot parse, so such a launch runs
/// unguarded.
fn guards_single_instance(smoke: bool) -> bool {
    if smoke {
        return false;
    }
    #[cfg(target_os = "linux")]
    if zbus::Address::session().is_err() {
        return false;
    }
    true
}

/// Bring the main window forward for a second launch of the app.
fn focus_main_window<R: tauri::Runtime>(app: &tauri::AppHandle<R>) {
    if let Some(window) = app.get_webview_window("main") {
        let _ = window.unminimize();
        let _ = window.show();
        let _ = window.set_focus();
    }
}

#[cfg_attr(mobile, tauri::mobile_entry_point)]
pub fn run() {
    // webkit2gtk's DMA-BUF renderer dies with a Wayland protocol error (Gdk
    // error 71) on some compositor/driver stacks; the fallback path renders
    // this app identically. Must be set before the webview process spawns.
    #[cfg(target_os = "linux")]
    if std::env::var_os("WEBKIT_DISABLE_DMABUF_RENDERER").is_none() {
        std::env::set_var("WEBKIT_DISABLE_DMABUF_RENDERER", "1");
    }
    #[cfg(target_os = "linux")]
    {
        linux_display::choose_gdk_backend();
        linux_display::choose_gtk_theme();
    }

    let smoke = std::env::var_os(SMOKE_ENV).is_some();

    let builder = tauri::Builder::default();
    // Registered first, so a second launch ends before another plugin or the
    // window starts.
    let builder = if guards_single_instance(smoke) {
        builder.plugin(tauri_plugin_single_instance::init(|app, _args, _cwd| {
            focus_main_window(app)
        }))
    } else {
        builder
    };
    let builder = builder.on_page_load(move |webview, payload| {
        if matches!(payload.event(), PageLoadEvent::Started) && webview.label() == "main" {
            practice_project::on_page_load(webview.app_handle(), payload.url());
        }
        if smoke && matches!(payload.event(), PageLoadEvent::Finished) {
            if let Err(e) = webview.eval(SMOKE_PROBE) {
                smoke_log(&format!("smoke: could not inject the probe: {e}"));
                std::process::exit(2);
            }
        }
    });

    builder
        .plugin(tauri_plugin_dialog::init())
        .plugin(tauri_plugin_updater::Builder::new().build())
        .manage(practice_project::PracticeProject::default())
        .manage(updater::PendingUpdate::default())
        .manage(downloads::Downloads::default())
        .manage(close::PendingClose::default())
        .manage(close::PageSaves::default())
        .on_window_event(move |window, event| {
            // a smoke launch ends through its own exit code and never waits.
            if let tauri::WindowEvent::CloseRequested { api, .. } = event {
                if !smoke && close::hold(window) {
                    api.prevent_close();
                }
            }
        })
        .setup(move |app| {
            if let Ok(folder) = app.path().app_data_dir() {
                sweep_abandoned_writes(&folder);
            }
            practice_project::sweep_on_start(app.handle());
            create_main_window(app)?;
            zoom::restore(app.handle());
            if cfg!(debug_assertions) {
                app.handle().plugin(
                    tauri_plugin_log::Builder::default()
                        .level(log::LevelFilter::Info)
                        .build(),
                )?;
            }
            if smoke {
                // A separate thread enforces the timeout even if the webview's
                // event loop never starts.
                let timeout_ms: u64 = std::env::var(SMOKE_TIMEOUT_ENV)
                    .ok()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(60_000);
                std::thread::spawn(move || {
                    std::thread::sleep(Duration::from_millis(timeout_ms));
                    smoke_log(&format!("smoke: no page load within {timeout_ms} ms"));
                    std::process::exit(2);
                });
            }
            Ok(())
        })
        .invoke_handler(editor_commands!(tauri::generate_handler))
        .build(tauri::generate_context!())
        .expect("error while building tauri application")
        .run(|app, event| {
            if let tauri::RunEvent::Exit = event {
                practice_project::on_exit(app);
            }
        });
}

#[cfg(test)]
mod tests {
    use super::{read_file, read_text, replace_file, resolve_under, write_file};
    use std::path::Path;
    use tauri::ipc::Origin;

    #[test]
    fn every_registered_command_is_reachable_from_the_main_webview() {
        macro_rules! command_names {
            ($($command:path),* $(,)?) => {
                [$(stringify!($command).rsplit("::").next().unwrap().trim()),*]
            };
        }
        let mut context: tauri::Context<tauri::Wry> = tauri::generate_context!();
        let authority = context.runtime_authority_mut();
        let missing: Vec<_> = editor_commands!(command_names)
            .into_iter()
            .filter(|command| {
                authority
                    .resolve_access(command, "main", "main", &Origin::Local)
                    .is_none()
            })
            .collect();
        assert!(
            missing.is_empty(),
            "Registered commands missing from the main webview ACL: {missing:?}"
        );
    }

    /// Names the file the child process of
    /// `a_write_cut_off_part_way_keeps_the_previous_file` writes.
    #[cfg(unix)]
    const CUT_OFF_WRITE: &str = "TEMPO_TEST_CUT_OFF_WRITE";

    #[cfg(unix)]
    #[test]
    fn a_write_cut_off_part_way_keeps_the_previous_file() {
        const SAVED: &str = r#"{"version":1,"commands":[{"id":"shoot"}]}"#;
        if let Some(file) = std::env::var_os(CUT_OFF_WRITE) {
            // The child: no file of this process grows past 1 KiB, so the
            // write fails after its first kilobyte the way a full disk fails it.
            unsafe {
                libc::signal(libc::SIGXFSZ, libc::SIG_IGN);
                let limit = libc::rlimit {
                    rlim_cur: 1024,
                    rlim_max: 1024,
                };
                assert_eq!(libc::setrlimit(libc::RLIMIT_FSIZE, &limit), 0);
            }
            let result = replace_file(Path::new(&file), &"x".repeat(8192));
            assert!(result.is_err(), "{result:?}");
            return;
        }
        let folder = tempfile::tempdir().unwrap();
        let file = folder.path().join("tempo-bindings-v1.json");
        std::fs::write(&file, SAVED).unwrap();
        let child = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "tests::a_write_cut_off_part_way_keeps_the_previous_file",
            ])
            .env(CUT_OFF_WRITE, &file)
            .output()
            .unwrap();
        assert!(
            child.status.success(),
            "{}",
            String::from_utf8_lossy(&child.stdout)
        );
        assert_eq!(std::fs::read_to_string(&file).unwrap(), SAVED);
        let left: Vec<_> = std::fs::read_dir(folder.path())
            .unwrap()
            .map(|entry| entry.unwrap().file_name())
            .collect();
        assert_eq!(left, ["tempo-bindings-v1.json"]);
    }

    /// A reload right after an edit reads the record while its write is still
    /// flushing. The read has to wait for that write, or the page loads the
    /// older file and its next save replaces the edit.
    #[test]
    fn a_read_waits_for_the_write_in_progress_and_finds_what_it_wrote() {
        let folder = tempfile::tempdir().unwrap();
        let file = folder.path().join("tempo-paths-v2.json");
        std::fs::write(&file, "older").unwrap();
        // a write in progress holds the turn until its rename is done.
        let writing = tauri::async_runtime::block_on(super::FILE_TURN.lock());
        let reader = std::thread::spawn({
            let file = file.clone();
            move || tauri::async_runtime::block_on(super::read_in_turn(file))
        });
        std::thread::sleep(std::time::Duration::from_millis(200));
        assert!(!reader.is_finished());
        replace_file(&file, "newer").unwrap();
        drop(writing);
        assert_eq!(reader.join().unwrap().unwrap(), "newer");
        // through the same turn, a write and the read after it.
        tauri::async_runtime::block_on(async {
            super::write_in_turn(file.clone(), "newest".into())
                .await
                .unwrap();
            assert_eq!(super::read_in_turn(file.clone()).await.unwrap(), "newest");
        });
        let missing = folder.path().join("tempo-poses-v1.json");
        let error = tauri::async_runtime::block_on(super::read_in_turn(missing)).unwrap_err();
        assert!(error.contains("(os error 2)"), "{error}");
    }

    #[test]
    fn a_start_removes_the_temporary_files_abandoned_writes_left() {
        let folder = tempfile::tempdir().unwrap();
        let at = |name: &str| folder.path().join(name);
        let aged = |name: &str| {
            let file = std::fs::OpenOptions::new()
                .write(true)
                .open(at(name))
                .unwrap();
            file.set_modified(std::time::SystemTime::now() - 2 * super::ABANDONED_WRITE)
                .unwrap();
        };
        for name in [
            ".tempo-write-abandoned",
            ".tempo-write-in-progress",
            "tempo-paths-v2.json",
            "tempo-paths-v2.damaged-1733.json",
        ] {
            std::fs::write(at(name), "{}").unwrap();
        }
        aged(".tempo-write-abandoned");
        aged("tempo-paths-v2.json");
        aged("tempo-paths-v2.damaged-1733.json");
        std::fs::create_dir(at(".tempo-write-folder")).unwrap();
        super::sweep_abandoned_writes(folder.path());
        let mut left: Vec<_> = std::fs::read_dir(folder.path())
            .unwrap()
            .map(|entry| entry.unwrap().file_name().into_string().unwrap())
            .collect();
        left.sort();
        assert_eq!(
            left,
            [
                ".tempo-write-folder",
                ".tempo-write-in-progress",
                "tempo-paths-v2.damaged-1733.json",
                "tempo-paths-v2.json",
            ]
        );
        // a folder that does not exist yet, as on a first start.
        super::sweep_abandoned_writes(&at("missing"));
    }

    #[test]
    fn a_missing_file_reads_as_the_error_the_page_takes_for_no_record() {
        let folder = tempfile::tempdir().unwrap();
        for missing in [
            folder.path().join("tempo-bindings-v1.json"),
            folder.path().join("no-folder").join("tempo-paths-v2.json"),
        ] {
            let error = read_text(&missing).unwrap_err();
            assert!(
                error.contains("(os error 2)") || error.contains("(os error 3)"),
                "{error}"
            );
        }
        // a file that exists and cannot be read as text is another error.
        let binary = folder.path().join("tempo-paths-v2.json");
        std::fs::write(&binary, [0xff, 0xfe, 0x00]).unwrap();
        let error = read_text(&binary).unwrap_err();
        assert!(
            !error.contains("(os error 2)") && !error.contains("(os error 3)"),
            "{error}"
        );
    }

    #[test]
    fn a_write_replaces_the_file_and_creates_its_folder() {
        let folder = tempfile::tempdir().unwrap();
        let file = folder.path().join("data").join("tempo-paths-v2.json");
        replace_file(&file, "first").unwrap();
        replace_file(&file, "second").unwrap();
        assert_eq!(std::fs::read_to_string(&file).unwrap(), "second");
        // the page empties a record it set aside.
        replace_file(&file, "").unwrap();
        assert_eq!(std::fs::read_to_string(&file).unwrap(), "");
        assert_eq!(
            std::fs::read_dir(file.parent().unwrap()).unwrap().count(),
            1
        );
    }

    #[cfg(unix)]
    #[test]
    fn a_write_keeps_the_file_mode_and_refuses_a_read_only_file() {
        use std::os::unix::fs::PermissionsExt as _;
        let mode = |path: &Path| std::fs::metadata(path).unwrap().permissions().mode() & 0o777;
        let folder = tempfile::tempdir().unwrap();
        let usual = folder.path().join("usual.json");
        std::fs::write(&usual, "").unwrap();
        let file = folder.path().join("tempo-paths-v2.json");
        replace_file(&file, "first").unwrap();
        assert_eq!(mode(&file), mode(&usual));
        std::fs::set_permissions(&file, std::fs::Permissions::from_mode(0o600)).unwrap();
        replace_file(&file, "second").unwrap();
        assert_eq!(mode(&file), 0o600);
        std::fs::set_permissions(&file, std::fs::Permissions::from_mode(0o400)).unwrap();
        assert!(replace_file(&file, "third").is_err());
        assert_eq!(std::fs::read_to_string(&file).unwrap(), "second");
    }

    /// The shell's file-drop target replaces WebView2's own drop handling on
    /// Windows, which stops HTML5 drag and drop in the page: the Home cards
    /// and the waypoint rows.
    #[test]
    fn the_main_window_leaves_drag_and_drop_to_the_page() {
        let context: tauri::Context<tauri::Wry> = tauri::generate_context!();
        let main = context
            .config()
            .app
            .windows
            .iter()
            .find(|window| window.label == "main")
            .unwrap();
        assert!(!main.drag_drop_enabled);
    }

    #[test]
    fn a_smoke_launch_runs_beside_a_copy_that_is_already_open() {
        assert!(!super::guards_single_instance(true));
    }

    #[test]
    fn the_file_commands_refuse_a_path_outside_the_app_data_directory() {
        let app = tauri::test::mock_builder()
            .build(tauri::generate_context!())
            .unwrap();
        let folder = tempfile::tempdir().unwrap();
        let kept = folder.path().join("notes.txt");
        std::fs::write(&kept, "team notes").unwrap();
        let new = folder.path().join("new.txt");
        for target in [&kept, &new] {
            let path = target.to_str().unwrap().to_owned();
            let read =
                tauri::async_runtime::block_on(read_file(app.handle().clone(), path.clone()));
            assert!(read.is_err(), "{}", target.display());
            let written = tauri::async_runtime::block_on(write_file(
                app.handle().clone(),
                path,
                "from the page".into(),
            ));
            assert!(written.is_err(), "{}", target.display());
        }
        assert_eq!(std::fs::read_to_string(&kept).unwrap(), "team notes");
        assert!(!new.exists());
    }

    #[test]
    fn bare_names_and_subdirectories_resolve_under_the_base() {
        let base = Path::new("/data/tempo");
        assert_eq!(
            resolve_under(base, Path::new("tempo-packs-v3.json")).unwrap(),
            Path::new("/data/tempo/tempo-packs-v3.json")
        );
        assert_eq!(
            resolve_under(base, Path::new("cache/x.json")).unwrap(),
            Path::new("/data/tempo/cache/x.json")
        );
        assert_eq!(
            resolve_under(base, Path::new("./a/./b.json")).unwrap(),
            Path::new("/data/tempo/a/b.json")
        );
        // the copies the page keeps of a record it could not read or set aside.
        for name in [
            "tempo-bindings-v1.damaged-1733.json",
            "tempo-paths-v2.set-aside-1733.json",
            "tempo-paths-v2.browser-copy-1733.json",
        ] {
            assert_eq!(
                resolve_under(base, Path::new(name)).unwrap(),
                base.join(name)
            );
        }
    }

    #[test]
    fn parent_steps_are_refused() {
        let base = Path::new("/data/tempo");
        assert!(resolve_under(base, Path::new("../x.json")).is_err());
        assert!(resolve_under(base, Path::new("a/../../x.json")).is_err());
        assert!(resolve_under(base, Path::new("..")).is_err());
    }
}
