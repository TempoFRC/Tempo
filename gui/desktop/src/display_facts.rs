// What the page needs to know about the display, beyond what it reads from
// `window.__TEMPO_DISPLAY__` before its scripts run: whether it must apply its
// colour filter (web/src/platform/displayColor.ts). The shell can decide that
// after the page has loaded, when the compositor abandons the window's colour
// description (wayland_surface.rs), so the page asks for the current answer
// and listens for DISPLAY_EVENT.

use std::sync::atomic::{AtomicBool, Ordering};

use tauri::Emitter as _;

pub(crate) const DISPLAY_EVENT: &str = "tempo://display";

static PAGE_FILTER: AtomicBool = AtomicBool::new(false);

#[derive(serde::Serialize, Clone, Copy, PartialEq, Eq, Debug)]
#[serde(rename_all = "camelCase")]
pub(crate) struct DisplayFacts {
    pub browser_color_filter: bool,
}

pub(crate) fn current() -> DisplayFacts {
    DisplayFacts {
        browser_color_filter: PAGE_FILTER.load(Ordering::SeqCst),
    }
}

pub(crate) fn set_page_filter(on: bool) {
    PAGE_FILTER.store(on, Ordering::SeqCst);
}

/// turn the page filter on and tell the page.
#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
pub(crate) fn enable_page_filter(app: &tauri::AppHandle) {
    set_page_filter(true);
    let _ = app.emit_to("main", DISPLAY_EVENT, current());
}

/// the display facts as they stand now.
#[tauri::command]
pub(crate) fn display_facts() -> DisplayFacts {
    current()
}

/// Run `customize` on the window's GTK handle when there is one, then show a
/// window that was built hidden only for that customization, with or without
/// a GTK handle.
pub(crate) fn customize_then_show<G, E>(
    handle: Result<G, E>,
    customize: impl FnOnce(&G),
    hidden_for_customization: bool,
    show: impl FnOnce() -> tauri::Result<()>,
) -> tauri::Result<()> {
    if let Ok(handle) = &handle {
        customize(handle);
    }
    if hidden_for_customization {
        show()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;

    #[test]
    fn facts_serialize_as_the_page_reads_them() {
        assert_eq!(
            serde_json::to_string(&DisplayFacts {
                browser_color_filter: true
            })
            .unwrap(),
            r#"{"browserColorFilter":true}"#
        );
    }

    #[test]
    fn a_window_hidden_for_customization_is_shown_even_without_a_gtk_handle() {
        let shown = Cell::new(false);
        let customized = Cell::new(false);
        customize_then_show(
            Err::<(), &str>("no gtk window"),
            |_| customized.set(true),
            true,
            || {
                shown.set(true);
                Ok(())
            },
        )
        .unwrap();
        assert!(shown.get());
        assert!(!customized.get());
    }

    #[test]
    fn the_handle_is_customized_before_the_window_shows() {
        let order = std::cell::RefCell::new(Vec::new());
        customize_then_show(
            Ok::<(), &str>(()),
            |_| order.borrow_mut().push("customize"),
            true,
            || {
                order.borrow_mut().push("show");
                Ok(())
            },
        )
        .unwrap();
        assert_eq!(*order.borrow(), ["customize", "show"]);
    }

    #[test]
    fn a_window_built_visible_is_not_shown_again() {
        let shown = Cell::new(false);
        customize_then_show(
            Ok::<(), &str>(()),
            |_| {},
            false,
            || {
                shown.set(true);
                Ok(())
            },
        )
        .unwrap();
        assert!(!shown.get());
    }
}
