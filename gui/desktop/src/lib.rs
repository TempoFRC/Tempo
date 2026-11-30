// Tauri shell for the React editor in gui/web, assembled into dist/
// by scripts/build.mjs. The frontend calls these commands through
// @tauri-apps/api to write generated autos directly into robot project files.
// Outside Tauri, the editor uses browser downloads.

use std::fs;
use std::io::Write as _;
use std::time::Duration;

use tauri::webview::PageLoadEvent;
use tauri::Manager as _;

mod code_sync;
mod display_facts;
#[cfg(target_os = "linux")]
mod display_link;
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
            smoke_report
        ]
    };
}

/// Resolve relative persistence names such as `tempo-packs-v3.json` under the
/// app data directory, independent of the process's working directory.
/// Robot-project saves supply a user-selected absolute path, which is unchanged.
pub(crate) fn resolve_path(
    app: &tauri::AppHandle,
    path: &str,
) -> Result<std::path::PathBuf, String> {
    let p = std::path::Path::new(path);
    if p.is_absolute() {
        return Ok(p.to_path_buf());
    }
    let base = app
        .path()
        .app_data_dir()
        .map_err(|e| format!("no app data dir: {e}"))?;
    resolve_under(&base, p)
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

/// write `contents` to `path`: generated code saved into a robot project, and
/// the editor's own persistence. Returns an error string the editor surfaces.
#[tauri::command]
fn write_file(app: tauri::AppHandle, path: String, contents: String) -> Result<(), String> {
    if std::path::Path::new(&path).is_absolute() {
        practice_project::guard_root(&app, &path)?;
    }
    let full = resolve_path(&app, &path)?;
    if let Some(parent) = full.parent() {
        let _ = fs::create_dir_all(parent);
    }
    fs::write(&full, contents).map_err(|e| format!("write {}: {e}", full.display()))
}

/// Read a file for sync, reopening or persistence, resolving its path as in `write_file`.
#[tauri::command]
fn read_file(app: tauri::AppHandle, path: String) -> Result<String, String> {
    let full = resolve_path(&app, &path)?;
    fs::read_to_string(&full).map_err(|e| format!("read {}: {e}", full.display()))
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

    let builder = tauri::Builder::default().on_page_load(move |webview, payload| {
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
        .setup(move |app| {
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
    use super::resolve_under;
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
    }

    #[test]
    fn parent_steps_are_refused() {
        let base = Path::new("/data/tempo");
        assert!(resolve_under(base, Path::new("../x.json")).is_err());
        assert!(resolve_under(base, Path::new("a/../../x.json")).is_err());
        assert!(resolve_under(base, Path::new("..")).is_err());
    }
}
