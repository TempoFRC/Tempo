// The page side of colour parity between the desktop app and the browser.
//
// The desktop shell normally gives the window's surface an sRGB colour
// description, so the compositor decodes the editor as it decodes the
// browser (desktop/src/wayland_surface.rs). On KWin builds whose colour
// management lacks the sRGB curve, the shell sets
// `window.__TEMPO_DISPLAY__.browserColorFilter` instead, and the page passes
// everything it draws through the curve that maps KWin's gamma 2.2 decoding
// onto the browser's sRGB one: the editor's #0d0d0d background reached the
// screen as 13 in the app and 21 in Helium (KDE Plasma 6.7.5, 2026-10-14). A
// filter on the root element covers text, images and canvases alike. In
// WebKitGTK 2.54 it adds about 1 ms to a scrolling frame of a 2560x1400
// window and nothing measurable at 1280x820.

export interface DisplayFacts {
  browserColorFilter?: boolean;
}

declare global {
  interface Window {
    __TEMPO_DISPLAY__?: DisplayFacts;
  }
}

export const BROWSER_COLOR_FILTER_ID = "tempo-browser-colors";

const srgbToLinear = (c: number) => (c <= 0.04045 ? c / 12.92 : ((c + 0.055) / 1.055) ** 2.4);

/** the 8-bit level an untagged surface needs to look like `level` in a tagged sRGB one. */
export function browserLevel(level: number): number {
  return Math.round(255 * srgbToLinear(level / 255) ** (1 / 2.2));
}

/**
 * feComponentTransfer table values for every 8-bit level. WebKit truncates the
 * filter's output to 8 bits, so each entry sits half a level above its target
 * to land on it.
 */
export function browserColorTable(): number[] {
  return Array.from({ length: 256 }, (_, level) => Math.min(1, (browserLevel(level) + 0.5) / 255));
}

/** add the filter to `doc`; false when it is already there. */
export function applyBrowserColorMatch(doc: Document = document): boolean {
  if (doc.getElementById(BROWSER_COLOR_FILTER_ID)) return false;
  const ns = "http://www.w3.org/2000/svg";
  const svg = doc.createElementNS(ns, "svg");
  svg.setAttribute("aria-hidden", "true");
  svg.setAttribute("width", "0");
  svg.setAttribute("height", "0");
  svg.style.position = "absolute";
  const filter = doc.createElementNS(ns, "filter");
  filter.id = BROWSER_COLOR_FILTER_ID;
  // the table maps encoded levels, so the filter must not linearise first.
  filter.setAttribute("color-interpolation-filters", "sRGB");
  const transfer = doc.createElementNS(ns, "feComponentTransfer");
  const table = browserColorTable().map((v) => v.toFixed(5)).join(" ");
  for (const channel of ["feFuncR", "feFuncG", "feFuncB"]) {
    const func = doc.createElementNS(ns, channel);
    func.setAttribute("type", "table");
    func.setAttribute("tableValues", table);
    transfer.appendChild(func);
  }
  filter.appendChild(transfer);
  svg.appendChild(filter);
  (doc.body ?? doc.documentElement).appendChild(svg);
  doc.documentElement.style.filter = `url(#${BROWSER_COLOR_FILTER_ID})`;
  return true;
}

/** take the filter off `doc`. */
export function removeBrowserColorMatch(doc: Document = document): void {
  doc.getElementById(BROWSER_COLOR_FILTER_ID)?.closest("svg")?.remove();
  if (doc.documentElement.style.filter.includes(BROWSER_COLOR_FILTER_ID)) doc.documentElement.style.removeProperty("filter");
}

/** apply the filter when the shell asks for it, before the first paint. */
export function installBrowserColorMatch(facts: DisplayFacts | undefined = window.__TEMPO_DISPLAY__, doc: Document = document): boolean {
  forgetColorSetting();
  if (facts?.browserColorFilter !== true) {
    removeBrowserColorMatch(doc);
    return false;
  }
  applyBrowserColorMatch(doc);
  return true;
}

/** storage key of a removed setting; deleted at startup. */
export const RETIRED_COLOR_SETTING_KEY = "tempo.browser-colors";

function forgetColorSetting(): void {
  try { localStorage.removeItem(RETIRED_COLOR_SETTING_KEY); } catch { /* storage unavailable */ }
}

/** the shell's event for display facts decided after the page loaded (desktop/src/display_facts.rs). */
export const DISPLAY_EVENT = "tempo://display";

type TauriGlobal = {
  core?: { invoke?: <T>(cmd: string) => Promise<T> };
  event?: { listen?: <T>(event: string, handler: (e: { payload: T }) => void) => Promise<() => void> };
};

/**
 * Follow display facts the shell decides later, such as the compositor
 * rejecting the window's colour description. Listens first, then asks for the
 * current facts, so no change between the two is missed. Returns a teardown.
 */
export async function watchDisplayFacts(doc: Document = document): Promise<() => void> {
  const tauri = (window as unknown as { __TAURI__?: TauriGlobal }).__TAURI__;
  const listen = tauri?.event?.listen;
  const invoke = tauri?.core?.invoke;
  if (!listen || !invoke) return () => {};
  // an event is newer than any reply still in flight, so a late reply never
  // overrides it: the reply and the event reach the page by separate routes.
  let heard = false;
  const unlisten = await listen<DisplayFacts>(DISPLAY_EVENT, (event) => {
    heard = true;
    installBrowserColorMatch(event.payload, doc);
  });
  try {
    const facts = await invoke<DisplayFacts>("display_facts");
    if (!heard) installBrowserColorMatch(facts, doc);
  } catch { /* the facts from before the page's scripts stand */ }
  return unlisten;
}
