// Page zoom for the desktop editor, kept across launches.
//
// The page sets the level (web/src/platform/uiZoom.ts) and the shell applies
// it to the webview and stores it beside the workspace files. At startup the
// shell restores it before the page loads, so the first frame is drawn at the
// remembered size. WebKitGTK, WebView2 and WKWebView all scale the CSS pixel
// with the zoom, so canvases keep drawing at the screen's resolution.

use std::fs;

use tauri::Manager as _;

const ZOOM_FILE: &str = "ui-zoom.json";
/// browsers' own range: 25 % to 500 %.
const MIN_ZOOM: f64 = 0.25;
const MAX_ZOOM: f64 = 5.0;

pub(crate) fn clamp_zoom(level: f64) -> Option<f64> {
    level.is_finite().then(|| level.clamp(MIN_ZOOM, MAX_ZOOM))
}

pub(crate) fn parse_zoom(json: &str) -> Option<f64> {
    let value: serde_json::Value = serde_json::from_str(json).ok()?;
    clamp_zoom(value.get("level")?.as_f64()?)
}

fn stored(app: &tauri::AppHandle) -> Option<f64> {
    let path = crate::resolve_path(app, ZOOM_FILE).ok()?;
    parse_zoom(&fs::read_to_string(path).ok()?)
}

/// apply the stored level to the main window.
pub(crate) fn restore(app: &tauri::AppHandle) {
    let Some(level) = stored(app) else { return };
    if let Some(window) = app.get_webview_window("main") {
        let _ = window.set_zoom(level);
    }
}

/// the stored level, 1 when none is stored.
#[tauri::command]
pub(crate) fn ui_zoom(app: tauri::AppHandle) -> f64 {
    stored(&app).unwrap_or(1.0)
}

/// zoom the calling webview to `level`, store it, and return the level applied.
#[tauri::command]
pub(crate) fn set_ui_zoom(
    app: tauri::AppHandle,
    webview: tauri::Webview,
    level: f64,
) -> Result<f64, String> {
    let level = clamp_zoom(level).ok_or("zoom level must be a finite number")?;
    webview.set_zoom(level).map_err(|e| format!("zoom: {e}"))?;
    let path = crate::resolve_path(&app, ZOOM_FILE)?;
    if let Some(parent) = path.parent() {
        let _ = fs::create_dir_all(parent);
    }
    fs::write(&path, serde_json::json!({ "level": level }).to_string())
        .map_err(|e| format!("write {}: {e}", path.display()))?;
    Ok(level)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stored_levels_parse_and_clamp() {
        assert_eq!(parse_zoom(r#"{"level":1.25}"#), Some(1.25));
        assert_eq!(parse_zoom(r#"{"level":9}"#), Some(MAX_ZOOM));
        assert_eq!(parse_zoom(r#"{"level":0.01}"#), Some(MIN_ZOOM));
    }

    #[test]
    fn malformed_files_store_nothing() {
        assert_eq!(parse_zoom(""), None);
        assert_eq!(parse_zoom(r#"{"level":"big"}"#), None);
        assert_eq!(parse_zoom(r#"{"zoom":1.5}"#), None);
        assert_eq!(parse_zoom("[1.5]"), None);
    }

    #[test]
    fn non_finite_levels_are_refused() {
        assert_eq!(clamp_zoom(f64::NAN), None);
        assert_eq!(clamp_zoom(f64::INFINITY), None);
        assert_eq!(clamp_zoom(1.0), Some(1.0));
    }
}
