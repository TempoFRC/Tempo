// What the Wayland compositor offers the editor's window, and the colour
// description its surface carries.
//
// Colour. CSS colours are sRGB, encoded with the piecewise IEC 61966-2-1
// curve. KWin decodes a surface that carries no colour description with a
// pure 2.2 gamma (ColorDescription::sRGB in src/core/colorspace.cpp, gamma22
// in Plasma 6.2 through 6.7). Chromium binds wp_color_manager_v1 (KWin 6.4
// and later) and converts its sRGB content to the description KWin prefers
// for the surface itself: gamma 2.2 with sRGB primaries on an SDR output, PQ
// with BT.2020 primaries on an HDR one. Near black the two decodings differ
// most: the editor's #0d0d0d background reached the screen as 13 in the
// editor and 21 in Helium, on both an SDR and an HDR monitor (KDE Plasma
// 6.7.5, 2026-10-14). The editor's surface is therefore described as sRGB
// primaries with the compound_power_2_4 transfer function, the IEC 61966-2-1
// curve itself, so KWin decodes the editor's pixels as Chromium decodes the
// same CSS. The description is given wherever the compositor offers
// parametric descriptions with sRGB primaries and that curve.
//
// The compositor may take its time to accept the description. The answer is
// awaited without blocking GTK, for up to DESCRIPTION_DEADLINE; a description
// the compositor rejects or does not answer in time is dropped. On KDE, and
// only there, where the gamma 2.2 decoding of undescribed surfaces is
// established, the page then applies its colour filter instead
// (web/src/platform/displayColor.ts), as it does from the start on a KWin
// whose wp_color_manager_v1 lacks the curve (protocol version 1).
//
// Decorations. KWin announces server-side decorations as the default mode of
// org_kde_kwin_server_decoration_manager, and GTK3 follows it unless the
// window has a custom title bar. tao gives every Wayland window a GtkHeaderBar
// as its title bar, so GTK draws a client-side one in the AppImage's Adwaita
// theme. Where the manager is offered, the header bar is removed before the
// window is first shown, GTK requests server-side decorations, and KWin draws
// the same title bar, buttons and icon as for the desktop's other windows.

use std::ffi::c_void;
use std::rc::Rc;
use std::sync::Mutex;
use std::time::{Duration, Instant};

use gtk::glib::translate::ToGlibPtr;
use gtk::prelude::*;
use wayland_backend::client::{Backend, ObjectId};
use wayland_client::globals::{registry_queue_init, GlobalListContents};
use wayland_client::protocol::{wl_registry, wl_surface::WlSurface};
use wayland_client::{Connection, Dispatch, EventQueue, Proxy, QueueHandle, WEnum};
use wayland_protocols::wp::color_management::v1::client::{
    wp_color_management_surface_v1::WpColorManagementSurfaceV1,
    wp_color_manager_v1::{
        self, Feature, Primaries, RenderIntent, TransferFunction, WpColorManagerV1,
    },
    wp_image_description_creator_params_v1::WpImageDescriptionCreatorParamsV1,
    wp_image_description_v1::{self, WpImageDescriptionV1},
};

extern "C" {
    fn gdk_wayland_display_get_wl_display(display: *mut c_void) -> *mut c_void;
    fn gdk_wayland_window_get_wl_surface(window: *mut c_void) -> *mut c_void;
}

/// How the editor's surface gets the browser's colours.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum ColorPlan {
    /// describe the surface as sRGB; the compositor decodes it as the browser's.
    Describe,
    /// the page applies the filter in displayColor.ts.
    PageFilter,
    /// the compositor decodes the editor and the browser alike.
    Nothing,
}

/// What the compositor offers, as far as the plan needs it.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub(crate) struct Offer {
    pub color_manager: bool,
    pub parametric: bool,
    pub srgb_primaries: bool,
    pub compound_power_2_4: bool,
    pub kde: bool,
}

/// how long the compositor has to accept the surface's description.
pub(crate) const DESCRIPTION_DEADLINE: Duration = Duration::from_millis(500);
/// how often the editor's queue is checked for the answer while it waits.
const DESCRIPTION_POLL: Duration = Duration::from_millis(16);

/// Where a pending description stands.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Wait {
    Pending,
    Accepted,
    /// rejected, or no answer before the deadline.
    Abandoned,
}

pub(crate) fn wait_outcome(answer: Option<Result<(), ()>>, waited: Duration) -> Wait {
    match answer {
        Some(Ok(())) => Wait::Accepted,
        Some(Err(())) => Wait::Abandoned,
        None if waited >= DESCRIPTION_DEADLINE => Wait::Abandoned,
        None => Wait::Pending,
    }
}

/// whether an abandoned description falls back to the page filter.
pub(crate) fn filter_after_abandon(offer: Offer) -> bool {
    offer.kde
}

pub(crate) fn color_plan(offer: Offer) -> ColorPlan {
    if !offer.color_manager {
        return ColorPlan::Nothing;
    }
    if offer.parametric && offer.srgb_primaries && offer.compound_power_2_4 {
        return ColorPlan::Describe;
    }
    if offer.kde {
        ColorPlan::PageFilter
    } else {
        ColorPlan::Nothing
    }
}

#[derive(Default)]
struct State {
    offer: Offer,
    description: Option<Result<(), ()>>,
}

impl Dispatch<wl_registry::WlRegistry, GlobalListContents> for State {
    fn event(
        _: &mut Self,
        _: &wl_registry::WlRegistry,
        _: wl_registry::Event,
        _: &GlobalListContents,
        _: &Connection,
        _: &QueueHandle<Self>,
    ) {
    }
}

impl Dispatch<WpColorManagerV1, ()> for State {
    fn event(
        state: &mut Self,
        _: &WpColorManagerV1,
        event: wp_color_manager_v1::Event,
        _: &(),
        _: &Connection,
        _: &QueueHandle<Self>,
    ) {
        match event {
            wp_color_manager_v1::Event::SupportedFeature {
                feature: WEnum::Value(Feature::Parametric),
            } => state.offer.parametric = true,
            wp_color_manager_v1::Event::SupportedPrimariesNamed {
                primaries: WEnum::Value(Primaries::Srgb),
            } => state.offer.srgb_primaries = true,
            wp_color_manager_v1::Event::SupportedTfNamed {
                tf: WEnum::Value(TransferFunction::CompoundPower24),
            } => state.offer.compound_power_2_4 = true,
            _ => {}
        }
    }
}

impl Dispatch<WpImageDescriptionV1, ()> for State {
    fn event(
        state: &mut Self,
        _: &WpImageDescriptionV1,
        event: wp_image_description_v1::Event,
        _: &(),
        _: &Connection,
        _: &QueueHandle<Self>,
    ) {
        match event {
            wp_image_description_v1::Event::Ready { .. }
            | wp_image_description_v1::Event::Ready2 { .. } => state.description = Some(Ok(())),
            wp_image_description_v1::Event::Failed { .. } => state.description = Some(Err(())),
            _ => {}
        }
    }
}

macro_rules! no_events {
    ($($ty:ty),*) => {$(
        impl Dispatch<$ty, ()> for State {
            fn event(_: &mut Self, _: &$ty, _: <$ty as Proxy>::Event, _: &(), _: &Connection, _: &QueueHandle<Self>) {}
        }
    )*};
}
no_events!(
    WpColorManagementSurfaceV1,
    WpImageDescriptionCreatorParamsV1
);

/// The editor's connection to the compositor GTK uses, on its own event queue.
pub(crate) struct Session {
    conn: Connection,
    queue: EventQueue<State>,
    state: State,
    manager: Option<WpColorManagerV1>,
    pub server_decorations: bool,
    /// keeps the surface's description: destroying it would remove it.
    described: Vec<WpColorManagementSurfaceV1>,
    pending: Option<Pending>,
}

/// A description asked for and not yet answered.
struct Pending {
    surface: WlSurface,
    description: WpImageDescriptionV1,
    started: Instant,
}

static SESSION: Mutex<Option<Session>> = Mutex::new(None);

impl Session {
    /// connect through GDK's display when GDK runs on Wayland.
    fn open() -> Option<Self> {
        let display = gtk::gdk::Display::default()?;
        if display.type_().name() != "GdkWaylandDisplay" {
            return None;
        }
        let raw: *mut gtk::gdk::ffi::GdkDisplay = display.to_glib_none().0;
        // SAFETY: `raw` is a live GdkWaylandDisplay; its wl_display lives as long as the process.
        let wl_display = unsafe { gdk_wayland_display_get_wl_display(raw.cast()) };
        if wl_display.is_null() {
            return None;
        }
        // SAFETY: GDK owns the display; a foreign backend never closes it.
        let backend = unsafe { Backend::from_foreign_display(wl_display.cast()) };
        let conn = Connection::from_backend(backend);
        let (globals, mut queue) = registry_queue_init::<State>(&conn).ok()?;
        let mut state = State::default();
        let names: Vec<String> = globals
            .contents()
            .with_list(|list| list.iter().map(|g| g.interface.clone()).collect());
        let server_decorations = names
            .iter()
            .any(|n| n == "org_kde_kwin_server_decoration_manager");
        let manager = globals
            .bind::<WpColorManagerV1, _, _>(&queue.handle(), 1..=2, ())
            .ok();
        state.offer.color_manager = manager.is_some();
        state.offer.kde = std::env::var("XDG_CURRENT_DESKTOP")
            .is_ok_and(|d| d.split(':').any(|p| p.eq_ignore_ascii_case("KDE")));
        if manager.is_some() {
            queue.roundtrip(&mut state).ok()?;
        }
        Some(Self {
            conn,
            queue,
            state,
            manager,
            server_decorations,
            described: Vec::new(),
            pending: None,
        })
    }

    pub fn color_plan(&self) -> ColorPlan {
        color_plan(self.state.offer)
    }

    /// ask the compositor for an sRGB description for `window`'s surface; the
    /// answer arrives later (`poll_description`). Returns the address of the
    /// wl_surface described, or None when nothing was asked.
    fn start_description(&mut self, window: &gtk::ApplicationWindow) -> Option<usize> {
        let manager = self.manager.as_ref()?;
        let surface_ptr = wl_surface_of(window)?;
        // SAFETY: GDK owns the wl_surface while the window stays realized; the
        // id only borrows it, and `poll_description` drops it once the window
        // is gone or no longer has that surface.
        let id =
            unsafe { ObjectId::from_ptr(WlSurface::interface(), surface_ptr as *mut _) }.ok()?;
        let surface = WlSurface::from_id(&self.conn, id).ok()?;
        let qh = self.queue.handle();
        let creator = manager.create_parametric_creator(&qh, ());
        creator.set_primaries_named(Primaries::Srgb);
        creator.set_tf_named(TransferFunction::CompoundPower24);
        let description = creator.create(&qh, ());
        self.state.description = None;
        self.pending = Some(Pending {
            surface,
            description,
            started: Instant::now(),
        });
        let _ = self.conn.flush();
        Some(surface_ptr)
    }

    /// dispatch what GTK has read for the editor's queue, without waiting,
    /// and settle the pending description when its answer or deadline came.
    /// `surface_alive` is false once the window is gone or has a different
    /// wl_surface; the borrowed surface is then never touched again.
    fn poll_description(&mut self, surface_alive: bool) -> Wait {
        let _ = self.queue.dispatch_pending(&mut self.state);
        let Some(pending) = &self.pending else {
            return Wait::Abandoned;
        };
        let outcome = if surface_alive {
            wait_outcome(self.state.description, pending.started.elapsed())
        } else {
            Wait::Abandoned
        };
        if outcome == Wait::Pending {
            return outcome;
        }
        let pending = self.pending.take().expect("checked above");
        if outcome == Wait::Accepted {
            if let Some(manager) = &self.manager {
                let qh = self.queue.handle();
                let color_surface = manager.get_surface(&pending.surface, &qh, ());
                color_surface.set_image_description(&pending.description, RenderIntent::Perceptual);
                self.described.push(color_surface);
            }
        }
        pending.description.destroy();
        let _ = self.conn.flush();
        outcome
    }
}

/// What the compositor offers the editor; None off Wayland. Opened once.
pub(crate) fn probe() -> Option<(ColorPlan, bool)> {
    let mut session = SESSION.lock().ok()?;
    if session.is_none() {
        *session = Session::open();
    }
    session
        .as_ref()
        .map(|s| (s.color_plan(), s.server_decorations))
}

/// drop tao's header bar from a window not yet shown, so GTK follows the
/// compositor's server-side default.
pub(crate) fn use_server_decorations(window: &gtk::ApplicationWindow) {
    window.set_titlebar(None::<&gtk::Widget>);
}

/// describe the window's surface as sRGB when the plan calls for it, now if
/// GTK has created the surface, else as soon as it does. The main window is
/// shown through the event loop, so it may not be realized yet.
/// `on_abandon` runs on the GTK thread if the page must apply its filter
/// after all.
pub(crate) fn describe_window(window: &gtk::ApplicationWindow, on_abandon: impl Fn() + 'static) {
    let on_abandon: Rc<dyn Fn()> = Rc::new(on_abandon);
    if window.is_realized() {
        start(window, on_abandon);
        return;
    }
    let handler = Rc::new(std::cell::Cell::new(None));
    let slot = handler.clone();
    let id = window.connect_realize(move |window| {
        start(window, on_abandon.clone());
        if let Some(id) = slot.take() {
            window.disconnect(id);
        }
    });
    handler.set(Some(id));
}

/// address of `window`'s wl_surface, when GTK has created one.
fn wl_surface_of(window: &gtk::ApplicationWindow) -> Option<usize> {
    let gdk_window = window.window()?;
    let raw: *mut gtk::gdk::ffi::GdkWindow = gdk_window.to_glib_none().0;
    // SAFETY: `raw` is the realized GdkWindow of a Wayland toplevel.
    let surface_ptr = unsafe { gdk_wayland_window_get_wl_surface(raw.cast()) };
    (!surface_ptr.is_null()).then_some(surface_ptr as usize)
}

fn start(window: &gtk::ApplicationWindow, on_abandon: Rc<dyn Fn()>) {
    let (surface, filter) = {
        let Ok(mut session) = SESSION.lock() else {
            return;
        };
        match session.as_mut() {
            Some(s) if s.color_plan() == ColorPlan::Describe => (
                s.start_description(window),
                filter_after_abandon(s.state.offer),
            ),
            _ => return,
        }
    };
    let Some(surface) = surface else {
        // the description could not be asked for, which leaves the page as
        // undescribed as an abandoned one.
        if filter {
            on_abandon();
        }
        return;
    };
    let window = window.downgrade();
    gtk::glib::timeout_add_local(DESCRIPTION_POLL, move || {
        let surface_alive = window
            .upgrade()
            .is_some_and(|w| w.is_realized() && wl_surface_of(&w) == Some(surface));
        let Ok(mut session) = SESSION.lock() else {
            return gtk::glib::ControlFlow::Break;
        };
        let Some(s) = session.as_mut() else {
            return gtk::glib::ControlFlow::Break;
        };
        match s.poll_description(surface_alive) {
            Wait::Pending => gtk::glib::ControlFlow::Continue,
            Wait::Accepted => gtk::glib::ControlFlow::Break,
            Wait::Abandoned => {
                let filter = filter_after_abandon(s.state.offer);
                drop(session);
                if filter {
                    on_abandon();
                }
                gtk::glib::ControlFlow::Break
            }
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    const KWIN_6_7: Offer = Offer {
        color_manager: true,
        parametric: true,
        srgb_primaries: true,
        compound_power_2_4: true,
        kde: true,
    };

    #[test]
    fn a_delayed_answer_is_awaited_until_the_deadline() {
        assert_eq!(wait_outcome(None, Duration::ZERO), Wait::Pending);
        assert_eq!(
            wait_outcome(None, Duration::from_millis(300)),
            Wait::Pending
        );
        assert_eq!(
            wait_outcome(Some(Ok(())), Duration::from_millis(300)),
            Wait::Accepted
        );
        assert_eq!(
            wait_outcome(Some(Ok(())), DESCRIPTION_DEADLINE * 2),
            Wait::Accepted
        );
    }

    #[test]
    fn a_rejected_description_is_abandoned_at_once() {
        assert_eq!(wait_outcome(Some(Err(())), Duration::ZERO), Wait::Abandoned);
    }

    #[test]
    fn an_unanswered_description_is_abandoned_at_the_deadline() {
        assert_eq!(
            wait_outcome(None, DESCRIPTION_DEADLINE - Duration::from_millis(1)),
            Wait::Pending
        );
        assert_eq!(wait_outcome(None, DESCRIPTION_DEADLINE), Wait::Abandoned);
    }

    #[test]
    fn an_abandoned_description_falls_back_to_the_filter_on_kde_only() {
        assert!(filter_after_abandon(KWIN_6_7));
        assert!(!filter_after_abandon(Offer {
            kde: false,
            ..KWIN_6_7
        }));
    }

    #[test]
    fn any_compositor_offering_the_srgb_curve_gets_the_true_description() {
        assert_eq!(color_plan(KWIN_6_7), ColorPlan::Describe);
        assert_eq!(
            color_plan(Offer {
                kde: false,
                ..KWIN_6_7
            }),
            ColorPlan::Describe
        );
    }

    #[test]
    fn kwin_without_the_srgb_curve_gets_the_page_filter() {
        let kwin_6_4 = Offer {
            compound_power_2_4: false,
            ..KWIN_6_7
        };
        assert_eq!(color_plan(kwin_6_4), ColorPlan::PageFilter);
        assert_eq!(
            color_plan(Offer {
                parametric: false,
                ..KWIN_6_7
            }),
            ColorPlan::PageFilter
        );
    }

    #[test]
    fn the_page_filter_is_kde_only() {
        assert_eq!(color_plan(Offer::default()), ColorPlan::Nothing);
        assert_eq!(
            color_plan(Offer {
                kde: true,
                ..Offer::default()
            }),
            ColorPlan::Nothing
        );
        let other = Offer {
            compound_power_2_4: false,
            kde: false,
            ..KWIN_6_7
        };
        assert_eq!(color_plan(other), ColorPlan::Nothing);
    }
}
