// How the Linux shell meets the display before GTK starts: which GDK
// backend and which GTK theme it uses.

/// The AppImage's GTK hook (linuxdeploy-plugin-gtk) exports GDK_BACKEND=x11
/// unconditionally, which runs the editor through XWayland. There a GTK3
/// window repaints at most once per XWayland frame, 60 Hz on a 280 Hz monitor
/// in the measurements in display_link.rs, while the same build on the native
/// Wayland backend follows the monitor. The hook guards against the DMA-BUF
/// renderer's Wayland protocol error, which run() already avoids with
/// WEBKIT_DISABLE_DMABUF_RENDERER. TEMPO_GDK_BACKEND overrides the choice.
#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
pub(crate) fn gdk_backend(
    in_appimage: bool,
    wayland_display: bool,
    current: Option<&str>,
    requested: Option<&str>,
) -> Option<String> {
    if let Some(requested) = requested.filter(|r| !r.is_empty()) {
        return Some(requested.to_owned());
    }
    (in_appimage && wayland_display && current == Some("x11")).then(|| "wayland,x11".to_owned())
}

#[cfg(target_os = "linux")]
pub(crate) fn choose_gdk_backend() {
    let current = std::env::var("GDK_BACKEND").ok();
    let requested = std::env::var("TEMPO_GDK_BACKEND").ok();
    let wayland = std::env::var_os("WAYLAND_DISPLAY").is_some_and(|v| !v.is_empty());
    if let Some(backend) = gdk_backend(
        std::env::var_os("APPIMAGE").is_some(),
        wayland,
        current.as_deref(),
        requested.as_deref(),
    ) {
        std::env::set_var("GDK_BACKEND", backend);
    }
}

/// The AppImage's GTK hook sets GTK_THEME to Adwaita's light or dark variant
/// from GNOME's theme setting, light on most other desktops. The editor is
/// dark throughout, so its GTK parts (a client-side title bar, file dialogs)
/// take Adwaita's dark variant. APPIMAGE_GTK_THEME, which the hook honours,
/// still wins.
#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
pub(crate) fn gtk_theme(
    in_appimage: bool,
    current: Option<&str>,
    requested: Option<&str>,
) -> Option<&'static str> {
    let hook_choice = matches!(current, Some("Adwaita:light") | Some("Adwaita:dark"));
    (in_appimage && requested.is_none() && hook_choice && current != Some("Adwaita:dark"))
        .then_some("Adwaita:dark")
}

#[cfg(target_os = "linux")]
pub(crate) fn choose_gtk_theme() {
    let current = std::env::var("GTK_THEME").ok();
    let requested = std::env::var("APPIMAGE_GTK_THEME").ok();
    if let Some(theme) = gtk_theme(
        std::env::var_os("APPIMAGE").is_some(),
        current.as_deref(),
        requested.as_deref(),
    ) {
        std::env::set_var("GTK_THEME", theme);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_appimage_hooks_x11_gives_way_to_wayland() {
        assert_eq!(
            gdk_backend(true, true, Some("x11"), None).as_deref(),
            Some("wayland,x11")
        );
    }

    #[test]
    fn other_launches_keep_their_backend() {
        assert_eq!(gdk_backend(false, true, Some("x11"), None), None);
        assert_eq!(gdk_backend(true, false, Some("x11"), None), None);
        assert_eq!(gdk_backend(true, true, None, None), None);
        assert_eq!(gdk_backend(true, true, Some("wayland"), None), None);
    }

    #[test]
    fn an_explicit_backend_wins() {
        assert_eq!(
            gdk_backend(true, true, Some("x11"), Some("x11")).as_deref(),
            Some("x11")
        );
        assert_eq!(
            gdk_backend(true, true, Some("x11"), Some("")).as_deref(),
            Some("wayland,x11")
        );
    }

    #[test]
    fn the_appimage_hooks_light_theme_gives_way_to_dark() {
        assert_eq!(
            gtk_theme(true, Some("Adwaita:light"), None),
            Some("Adwaita:dark")
        );
        assert_eq!(gtk_theme(true, Some("Adwaita:dark"), None), None);
    }

    #[test]
    fn other_themes_stand() {
        assert_eq!(gtk_theme(false, Some("Adwaita:light"), None), None);
        assert_eq!(
            gtk_theme(true, Some("Adwaita:light"), Some("Adwaita:light")),
            None
        );
        assert_eq!(gtk_theme(true, Some("Breeze"), None), None);
        assert_eq!(gtk_theme(true, None, None), None);
    }
}
