// Display refresh pacing for the Linux webview.
//
// WebKitGTK paces requestAnimationFrame, scrolling and repaints from a
// per-monitor vblank source in this (the UI) process. It looks for the DRM
// connector whose physical size equals GDK's size for the monitor, then waits
// on DRM_IOCTL_WAIT_VBLANK for that connector's CRTC. When either step fails
// it falls back to a 1000/60 ms sleep, so the page renders at 62.5 Hz whatever
// the monitor runs at. Two common cases fail:
//
//   - GDK reports the size the compositor computes, while DRM reports the
//     EDID size in whole centimetres: 597x336 mm against 600x340 mm on a
//     27" panel, so no connector matches.
//   - The NVIDIA proprietary driver answers DRM_IOCTL_WAIT_VBLANK with
//     EOPNOTSUPP.
//
// Measured 2026-10-14 on KDE Plasma 6.7.5 / WebKitGTK 2.54.1 / RTX 3050 with a
// 280 Hz monitor: the editor drew 60 frames per second while Chromium drew 280.
//
// The executable exports the libdrm and GDK entry points WebKit calls (see
// build.rs), so the dynamic linker binds WebKit's calls here first. Each one
// forwards to the real library and changes a result only to let WebKit's own
// lookup succeed:
//
//   - gdk_monitor_get_{width,height}_mm copy the size and refresh rate of
//     the monitor WebKit is matching while its pointer is valid; no pointer
//     outlives the call.
//   - drmModeGetConnector reports GDK's size for the connector that drives
//     that monitor, chosen by refresh rate and a size within the EDID
//     rounding, when no connector matches exactly.
//   - drmWaitVBlank, when the driver does not support it, sleeps to the next
//     tick of a CLOCK_MONOTONIC grid at the monitor's refresh rate.
//
// TEMPO_WEBKIT_VBLANK=0 turns all of it into plain forwarding.

use std::cell::Cell;
use std::collections::HashMap;
use std::ffi::{c_char, c_int, c_uint, c_ulong, c_void};
use std::sync::{Mutex, OnceLock};

/// EDID stores the panel size in centimetres; GDK's size comes from the
/// compositor. A connector within this many millimetres in both directions
/// can be the same panel.
const SIZE_TOLERANCE_MM: i64 = 15;
/// two refresh rates closer than this (in mHz) are the same mode.
const REFRESH_TOLERANCE_MHZ: i64 = 1_500;

const DRM_MODE_CONNECTED: c_uint = 1;
const DRM_VBLANK_RELATIVE: c_uint = 0x1;
const DRM_VBLANK_TYPES_MASK: c_uint = 0x3;
const DRM_VBLANK_SECONDARY: c_uint = 0x2000_0000;
const DRM_VBLANK_HIGH_CRTC_SHIFT: c_uint = 1;
const DRM_VBLANK_HIGH_CRTC_MASK: c_uint = 0x0000_003e;

// Leading fields of the libdrm structures, which are part of its stable ABI.
#[repr(C)]
struct DrmModeConnector {
    connector_id: u32,
    encoder_id: u32,
    connector_type: u32,
    connector_type_id: u32,
    connection: c_uint,
    mm_width: u32,
    mm_height: u32,
}

#[repr(C)]
struct DrmModeRes {
    count_fbs: c_int,
    fbs: *mut u32,
    count_crtcs: c_int,
    crtcs: *mut u32,
    count_connectors: c_int,
    connectors: *mut u32,
}

#[repr(C)]
struct DrmModeEncoder {
    encoder_id: u32,
    encoder_type: u32,
    crtc_id: u32,
}

#[repr(C)]
struct DrmModeModeInfo {
    clock: u32,
    hdisplay: u16,
    hsync_start: u16,
    hsync_end: u16,
    htotal: u16,
    hskew: u16,
    vdisplay: u16,
    vsync_start: u16,
    vsync_end: u16,
    vtotal: u16,
    vscan: u16,
    vrefresh: u32,
    flags: u32,
}

#[repr(C)]
struct DrmModeCrtc {
    crtc_id: u32,
    buffer_id: u32,
    x: u32,
    y: u32,
    width: u32,
    height: u32,
    mode_valid: c_int,
    mode: DrmModeModeInfo,
}

#[repr(C)]
struct DrmVBlankRequest {
    kind: c_uint,
    sequence: c_uint,
    signal: c_ulong,
}

fn enabled() -> bool {
    static ENABLED: OnceLock<bool> = OnceLock::new();
    *ENABLED.get_or_init(|| std::env::var_os("TEMPO_WEBKIT_VBLANK").map_or(true, |v| v != "0"))
}

/// the next definition of `name` after this executable: the real library function.
fn next_symbol(name: &'static [u8]) -> *mut c_void {
    debug_assert_eq!(name.last(), Some(&0));
    // SAFETY: `name` is NUL-terminated; RTLD_NEXT searches the objects loaded after this one.
    unsafe { libc::dlsym(libc::RTLD_NEXT, name.as_ptr() as *const c_char) }
}

macro_rules! real {
    ($name:literal: $ty:ty) => {{
        static ADDRESS: OnceLock<usize> = OnceLock::new();
        let address =
            *ADDRESS.get_or_init(|| next_symbol(concat!($name, "\0").as_bytes()) as usize);
        // SAFETY: a non-null address is the library's function of this C signature.
        (address != 0).then(|| unsafe { std::mem::transmute::<usize, $ty>(address) })
    }};
}

/// One monitor WebKit is matching to a connector: its pointer and GDK's report.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) struct Monitor {
    pub width_mm: i64,
    pub height_mm: i64,
    pub refresh_mhz: i64,
}

/// A connected DRM connector and the refresh rate of the CRTC it drives.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) struct Connector {
    pub id: u32,
    pub width_mm: i64,
    pub height_mm: i64,
    pub refresh_mhz: Option<i64>,
}

/// The connector that drives `monitor`. `None` when one already matches
/// GDK's size exactly (WebKit's own lookup succeeds) or when none is close.
/// Of the connectors within the EDID rounding, one at the monitor's refresh
/// rate wins over one that is merely closer in size.
pub(crate) fn connector_for(monitor: Monitor, connectors: &[Connector]) -> Option<u32> {
    if connectors
        .iter()
        .any(|c| c.width_mm == monitor.width_mm && c.height_mm == monitor.height_mm)
    {
        return None;
    }
    connectors
        .iter()
        .filter(|c| {
            (c.width_mm - monitor.width_mm).abs() <= SIZE_TOLERANCE_MM
                && (c.height_mm - monitor.height_mm).abs() <= SIZE_TOLERANCE_MM
        })
        .min_by_key(|c| {
            let refresh_miss = c.refresh_mhz.map_or(true, |r| {
                (r - monitor.refresh_mhz).abs() > REFRESH_TOLERANCE_MHZ
            });
            let size_miss =
                (c.width_mm - monitor.width_mm).abs() + (c.height_mm - monitor.height_mm).abs();
            (refresh_miss, size_miss)
        })
        .map(|c| c.id)
}

/// The refresh rate of a mode in mHz, as the kernel derives it.
pub(crate) fn mode_refresh_mhz(
    clock_khz: u32,
    htotal: u16,
    vtotal: u16,
    flags: u32,
) -> Option<i64> {
    const INTERLACE: u32 = 1 << 4;
    const DBLSCAN: u32 = 1 << 5;
    let pixels = i64::from(htotal) * i64::from(vtotal);
    if pixels == 0 {
        return None;
    }
    let mut refresh = i64::from(clock_khz) * 1_000_000 / pixels;
    if flags & INTERLACE != 0 {
        refresh *= 2;
    }
    if flags & DBLSCAN != 0 {
        refresh /= 2;
    }
    Some(refresh)
}

/// The vblank request bits that select the CRTC at `index`, as WebKit builds them.
pub(crate) fn crtc_bits(index: u32) -> c_uint {
    match index {
        0 => 0,
        1 => DRM_VBLANK_SECONDARY,
        _ => (index << DRM_VBLANK_HIGH_CRTC_SHIFT) & DRM_VBLANK_HIGH_CRTC_MASK,
    }
}

/// The CRTC selector of a relative vblank request, or `None` for any other
/// request. The selector bits overlap the type field's mask only through
/// DRM_VBLANK_HIGH_CRTC_MASK (index 3 sends 0x7), so they are cleared before
/// the type is read.
pub(crate) fn relative_crtc_bits(kind: c_uint) -> Option<c_uint> {
    let selector = kind & (DRM_VBLANK_SECONDARY | DRM_VBLANK_HIGH_CRTC_MASK);
    ((kind & !selector) & DRM_VBLANK_TYPES_MASK == DRM_VBLANK_RELATIVE).then_some(selector)
}

/// The next multiple of `period_ns` after `now_ns`.
pub(crate) fn next_tick(now_ns: i64, period_ns: i64) -> i64 {
    (now_ns / period_ns + 1) * period_ns
}

thread_local! {
    /// GDK's report for the monitor whose size WebKit asked for last on this
    /// thread, read while WebKit's pointer to it was valid. Only the values
    /// are kept: the monitor can be unplugged and freed after the call.
    static QUERIED: Cell<Option<Monitor>> = const { Cell::new(None) };
    /// the connector chosen for the current lookup. WebKit opens each DRM device
    /// in turn and asks GDK for the monitor's size before reading its
    /// connectors, so that size query starts a new lookup.
    static CHOICE: Cell<Option<(c_int, Option<u32>)>> = const { Cell::new(None) };
}

/// refresh rate in mHz of each CRTC WebKit may wait on, keyed by drm fd and request bits.
fn refresh_by_crtc() -> &'static Mutex<HashMap<(c_int, c_uint), i64>> {
    static MAP: OnceLock<Mutex<HashMap<(c_int, c_uint), i64>>> = OnceLock::new();
    MAP.get_or_init(Default::default)
}

type GdkMonitorInt = unsafe extern "C" fn(*mut c_void) -> c_int;
type GetConnector = unsafe extern "C" fn(c_int, u32) -> *mut DrmModeConnector;
type FreeConnector = unsafe extern "C" fn(*mut DrmModeConnector);
type WaitVBlank = unsafe extern "C" fn(c_int, *mut DrmVBlankRequest) -> c_int;

/// GDK's view of `monitor`, which must be valid for the duration of the call.
unsafe fn gdk_monitor(monitor: *mut c_void) -> Option<Monitor> {
    let width = real!("gdk_monitor_get_width_mm": GdkMonitorInt)?;
    let height = real!("gdk_monitor_get_height_mm": GdkMonitorInt)?;
    let refresh = real!("gdk_monitor_get_refresh_rate": GdkMonitorInt)?;
    Some(Monitor {
        width_mm: i64::from(width(monitor)),
        height_mm: i64::from(height(monitor)),
        refresh_mhz: i64::from(refresh(monitor)),
    })
}

/// Every connected connector on `fd` with its CRTC's request bits and refresh rate.
unsafe fn connectors(fd: c_int) -> Vec<(Connector, Option<c_uint>)> {
    type GetResources = unsafe extern "C" fn(c_int) -> *mut DrmModeRes;
    type FreeResources = unsafe extern "C" fn(*mut DrmModeRes);
    type GetEncoder = unsafe extern "C" fn(c_int, u32) -> *mut DrmModeEncoder;
    type FreeEncoder = unsafe extern "C" fn(*mut DrmModeEncoder);
    type GetCrtc = unsafe extern "C" fn(c_int, u32) -> *mut DrmModeCrtc;
    type FreeCrtc = unsafe extern "C" fn(*mut DrmModeCrtc);
    let (
        Some(get_resources),
        Some(free_resources),
        Some(get_connector),
        Some(free_connector),
        Some(get_encoder),
        Some(free_encoder),
        Some(get_crtc),
        Some(free_crtc),
    ) = (
        real!("drmModeGetResources": GetResources),
        real!("drmModeFreeResources": FreeResources),
        real!("drmModeGetConnector": GetConnector),
        real!("drmModeFreeConnector": FreeConnector),
        real!("drmModeGetEncoder": GetEncoder),
        real!("drmModeFreeEncoder": FreeEncoder),
        real!("drmModeGetCrtc": GetCrtc),
        real!("drmModeFreeCrtc": FreeCrtc),
    )
    else {
        return Vec::new();
    };
    let resources = get_resources(fd);
    if resources.is_null() {
        return Vec::new();
    }
    let res = &*resources;
    let crtc_ids: &[u32] = if res.crtcs.is_null() {
        &[]
    } else {
        std::slice::from_raw_parts(res.crtcs, res.count_crtcs.max(0) as usize)
    };
    let connector_ids: &[u32] = if res.connectors.is_null() {
        &[]
    } else {
        std::slice::from_raw_parts(res.connectors, res.count_connectors.max(0) as usize)
    };
    let mut found = Vec::new();
    for &id in connector_ids {
        let connector = get_connector(fd, id);
        if connector.is_null() {
            continue;
        }
        let c = &*connector;
        if c.connection == DRM_MODE_CONNECTED && c.encoder_id != 0 {
            let mut crtc = None;
            let encoder = get_encoder(fd, c.encoder_id);
            if !encoder.is_null() {
                let crtc_id = (*encoder).crtc_id;
                if let Some(index) = crtc_ids.iter().position(|&x| x == crtc_id) {
                    let info = get_crtc(fd, crtc_id);
                    let refresh = if info.is_null() {
                        None
                    } else {
                        let m = &(*info).mode;
                        let r = ((*info).mode_valid != 0)
                            .then(|| mode_refresh_mhz(m.clock, m.htotal, m.vtotal, m.flags))
                            .flatten();
                        free_crtc(info);
                        r
                    };
                    crtc = Some((crtc_bits(index as u32), refresh));
                }
                free_encoder(encoder);
            }
            found.push((
                Connector {
                    id: c.connector_id,
                    width_mm: i64::from(c.mm_width),
                    height_mm: i64::from(c.mm_height),
                    refresh_mhz: crtc.and_then(|(_, r)| r),
                },
                crtc.map(|(bits, _)| bits),
            ));
        }
        free_connector(connector);
    }
    free_resources(resources);
    found
}

/// The connector WebKit should match on `fd` for `monitor`, computed once
/// per lookup. Records the refresh rate of each connector's
/// CRTC for drmWaitVBlank.
unsafe fn choose(fd: c_int, monitor: Monitor) -> Option<(u32, Monitor)> {
    let chosen = match CHOICE.get() {
        Some((f, chosen)) if f == fd => chosen,
        _ => {
            let all = connectors(fd);
            let list: Vec<Connector> = all.iter().map(|(c, _)| *c).collect();
            let exact = list
                .iter()
                .find(|c| c.width_mm == monitor.width_mm && c.height_mm == monitor.height_mm)
                .map(|c| c.id);
            let chosen = connector_for(monitor, &list);
            if let Ok(mut map) = refresh_by_crtc().lock() {
                for (c, bits) in &all {
                    if let Some(bits) = bits {
                        if Some(c.id) == chosen.or(exact) {
                            map.insert((fd, *bits), monitor.refresh_mhz);
                        }
                    }
                }
            }
            CHOICE.set(Some((fd, chosen)));
            chosen
        }
    };
    chosen.map(|id| (id, monitor))
}

/// # Safety
/// Called by C code with a valid `GdkMonitor`.
#[no_mangle]
pub unsafe extern "C" fn gdk_monitor_get_width_mm(monitor: *mut c_void) -> c_int {
    QUERIED.set(if monitor.is_null() {
        None
    } else {
        gdk_monitor(monitor)
    });
    CHOICE.set(None);
    real!("gdk_monitor_get_width_mm": GdkMonitorInt).map_or(0, |f| f(monitor))
}

/// # Safety
/// Called by C code with a valid `GdkMonitor`.
#[no_mangle]
pub unsafe extern "C" fn gdk_monitor_get_height_mm(monitor: *mut c_void) -> c_int {
    QUERIED.set(if monitor.is_null() {
        None
    } else {
        gdk_monitor(monitor)
    });
    CHOICE.set(None);
    real!("gdk_monitor_get_height_mm": GdkMonitorInt).map_or(0, |f| f(monitor))
}

/// # Safety
/// Called by C code with an open DRM file descriptor.
#[no_mangle]
#[allow(non_snake_case)]
pub unsafe extern "C" fn drmModeGetConnector(fd: c_int, id: u32) -> *mut c_void {
    let Some(real) = real!("drmModeGetConnector": GetConnector) else {
        return std::ptr::null_mut();
    };
    let connector = real(fd, id);
    let Some(monitor) = QUERIED.get() else {
        return connector.cast();
    };
    if !enabled() || connector.is_null() {
        return connector.cast();
    }
    if let Some((chosen, gdk)) = choose(fd, monitor) {
        let c = &mut *connector;
        if c.connector_id == chosen {
            c.mm_width = gdk.width_mm.clamp(0, u32::MAX as i64) as u32;
            c.mm_height = gdk.height_mm.clamp(0, u32::MAX as i64) as u32;
        }
    }
    connector.cast()
}

/// # Safety
/// Called by C code with an open DRM file descriptor and a valid `drmVBlank`.
#[no_mangle]
#[allow(non_snake_case)]
pub unsafe extern "C" fn drmWaitVBlank(fd: c_int, vbl: *mut c_void) -> c_int {
    let Some(real) = real!("drmWaitVBlank": WaitVBlank) else {
        return -libc::ENOSYS;
    };
    let request = vbl.cast::<DrmVBlankRequest>();
    if request.is_null() {
        return real(fd, request);
    }
    // libdrm rewrites a relative request as an absolute one after the first
    // ioctl, so the request is read before forwarding it.
    let (kind, sequence) = ((*request).kind, (*request).sequence);
    let result = real(fd, request);
    if result == 0 || !enabled() {
        return result;
    }
    let errno = std::io::Error::last_os_error().raw_os_error();
    if !matches!(errno, Some(libc::EOPNOTSUPP) | Some(libc::EINVAL)) {
        return result;
    }
    let Some(bits) = relative_crtc_bits(kind) else {
        return result;
    };
    let refresh_mhz = refresh_by_crtc()
        .lock()
        .ok()
        .and_then(|map| map.get(&(fd, bits)).copied());
    let Some(refresh_mhz) = refresh_mhz.filter(|&r| r > 0) else {
        return result;
    };
    if sequence == 0 {
        return 0;
    }
    let period_ns = 1_000_000_000_000 / refresh_mhz;
    let mut now = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut now);
    let now_ns = now.tv_sec * 1_000_000_000 + now.tv_nsec;
    let until = next_tick(now_ns, period_ns);
    let deadline = libc::timespec {
        tv_sec: until / 1_000_000_000,
        tv_nsec: until % 1_000_000_000,
    };
    while libc::clock_nanosleep(
        libc::CLOCK_MONOTONIC,
        libc::TIMER_ABSTIME,
        &deadline,
        std::ptr::null_mut(),
    ) == libc::EINTR
    {}
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    const PANEL_280: Monitor = Monitor {
        width_mm: 597,
        height_mm: 336,
        refresh_mhz: 279_871,
    };

    fn connector(id: u32, width_mm: i64, height_mm: i64, hz: i64) -> Connector {
        Connector {
            id,
            width_mm,
            height_mm,
            refresh_mhz: Some(hz * 1000),
        }
    }

    #[test]
    fn the_connector_at_the_monitors_refresh_rate_wins_within_edid_rounding() {
        // three panels measured on one desk: two 27" at 600x340 and 600x330 mm, one 24".
        let desk = [
            connector(828, 530, 300, 60),
            connector(833, 600, 340, 100),
            connector(841, 600, 330, 280),
        ];
        assert_eq!(connector_for(PANEL_280, &desk), Some(841));
        let hundred = Monitor {
            refresh_mhz: 99_974,
            ..PANEL_280
        };
        assert_eq!(connector_for(hundred, &desk), Some(833));
    }

    #[test]
    fn an_exact_size_match_leaves_webkits_lookup_alone() {
        let desk = [connector(1, 597, 336, 60), connector(2, 600, 340, 280)];
        assert_eq!(connector_for(PANEL_280, &desk), None);
    }

    #[test]
    fn a_different_panel_size_is_never_chosen() {
        let desk = [connector(1, 530, 300, 280)];
        assert_eq!(connector_for(PANEL_280, &desk), None);
    }

    #[test]
    fn without_a_refresh_match_the_closest_size_wins() {
        let desk = [connector(1, 610, 345, 60), connector(2, 600, 340, 60)];
        assert_eq!(connector_for(PANEL_280, &desk), Some(2));
    }

    #[test]
    fn mode_refresh_follows_the_kernel_formula() {
        // 2560x1440 at 279.96 Hz, CVT reduced blanking v2.
        let r = mode_refresh_mhz(1_087_220, 2640, 1471, 0).unwrap();
        assert!((r - 279_961).abs() < 1_000, "{r}");
        assert_eq!(mode_refresh_mhz(148_500, 2200, 1125, 0), Some(60_000));
        assert_eq!(mode_refresh_mhz(148_500, 2200, 1125, 1 << 4), Some(120_000));
        assert_eq!(mode_refresh_mhz(148_500, 0, 1125, 0), None);
    }

    #[test]
    fn crtc_bits_match_webkits_request() {
        assert_eq!(crtc_bits(0), 0);
        assert_eq!(crtc_bits(1), DRM_VBLANK_SECONDARY);
        assert_eq!(crtc_bits(2), 2 << 1);
        assert_eq!(crtc_bits(3), 3 << 1);
    }

    #[test]
    fn relative_requests_are_recognised_on_every_crtc() {
        for index in [0, 1, 3, 5] {
            let bits = crtc_bits(index);
            assert_eq!(
                relative_crtc_bits(DRM_VBLANK_RELATIVE | bits),
                Some(bits),
                "crtc {index}"
            );
            // an absolute request on the same CRTC is not emulated.
            assert_eq!(relative_crtc_bits(bits), None, "crtc {index}");
        }
        assert_eq!(relative_crtc_bits(0x7), Some(0x6));
        assert_eq!(relative_crtc_bits(0xb), Some(0xa));
        assert_eq!(relative_crtc_bits(0x2000_0001), Some(DRM_VBLANK_SECONDARY));
    }

    #[test]
    fn ticks_land_on_the_next_grid_point() {
        assert_eq!(next_tick(0, 10), 10);
        assert_eq!(next_tick(9, 10), 10);
        assert_eq!(next_tick(10, 10), 20);
        assert_eq!(next_tick(3_571_430, 3_571_429), 7_142_858);
    }
}
