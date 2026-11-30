import { afterEach, vi } from "vitest";
import { BROWSER_COLOR_FILTER_ID, DISPLAY_EVENT, RETIRED_COLOR_SETTING_KEY, browserColorTable, browserLevel, installBrowserColorMatch, watchDisplayFacts } from "./displayColor";

const filterOn = () => document.documentElement.style.filter === `url(#${BROWSER_COLOR_FILTER_ID})` && document.getElementById(BROWSER_COLOR_FILTER_ID) !== null;

afterEach(() => {
  document.getElementById(BROWSER_COLOR_FILTER_ID)?.closest("svg")?.remove();
  document.documentElement.style.removeProperty("filter");
});

test("near black lifts to what the browser shows; the ends hold", () => {
  // screen levels measured on KDE Plasma 6.7.5 for the editor's #0d0d0d and #161616.
  expect(browserLevel(13)).toBe(21);
  expect(browserLevel(22)).toBe(28);
  expect(browserLevel(0)).toBe(0);
  expect(browserLevel(255)).toBe(255);
});

test("the table rises and lands each level on its target under truncation", () => {
  const table = browserColorTable();
  expect(table).toHaveLength(256);
  table.forEach((value, level) => {
    if (level > 0) expect(value).toBeGreaterThanOrEqual(table[level - 1]);
    expect(Math.floor(value * 255)).toBe(browserLevel(level));
  });
});

test("the browser build and a described surface get no filter", () => {
  expect(installBrowserColorMatch(undefined)).toBe(false);
  expect(installBrowserColorMatch({ browserColorFilter: false })).toBe(false);
  expect(filterOn()).toBe(false);
});

test("the filter applies when the shell asks, always, with no setting to turn it off", () => {
  expect(installBrowserColorMatch({ browserColorFilter: true })).toBe(true);
  expect(filterOn()).toBe(true);
  expect(document.getElementById(BROWSER_COLOR_FILTER_ID)!.getAttribute("color-interpolation-filters")).toBe("sRGB");
  // a second install leaves one filter.
  installBrowserColorMatch({ browserColorFilter: true });
  expect(document.querySelectorAll(`#${BROWSER_COLOR_FILTER_ID}`)).toHaveLength(1);
});

describe("the retired colour setting", () => {
  test.each(["on", "off"])("a stored %s is removed at startup and changes nothing", (stored) => {
    localStorage.setItem(RETIRED_COLOR_SETTING_KEY, stored);
    expect(installBrowserColorMatch({ browserColorFilter: false })).toBe(false);
    expect(localStorage.getItem(RETIRED_COLOR_SETTING_KEY)).toBeNull();
    expect(filterOn()).toBe(false);
  });

  test("storage that throws does not stop the filter", () => {
    const removeItem = vi.spyOn(Storage.prototype, "removeItem").mockImplementation(() => { throw new Error("denied"); });
    try {
      expect(installBrowserColorMatch({ browserColorFilter: true })).toBe(true);
    } finally { removeItem.mockRestore(); }
  });
});

describe("facts decided after the page loaded", () => {
  afterEach(() => { vi.unstubAllGlobals(); });

  test("a rejected description turns the filter on through the shell's event", async () => {
    let handler: (e: { payload: { browserColorFilter: boolean } }) => void = () => {};
    const unlisten = vi.fn();
    const listen = vi.fn(async (_event: string, h: typeof handler) => { handler = h; return unlisten; });
    const invoke = vi.fn(async () => ({ browserColorFilter: false }));
    vi.stubGlobal("__TAURI__", { core: { invoke }, event: { listen } });
    installBrowserColorMatch({ browserColorFilter: false });
    const stop = await watchDisplayFacts();
    expect(listen).toHaveBeenCalledWith(DISPLAY_EVENT, expect.any(Function));
    expect(listen.mock.invocationCallOrder[0]).toBeLessThan(invoke.mock.invocationCallOrder[0]);
    expect(filterOn()).toBe(false);
    handler({ payload: { browserColorFilter: true } });
    expect(filterOn()).toBe(true);
    stop();
    expect(unlisten).toHaveBeenCalled();
  });

  test("a decision made before the page listened is read from the shell", async () => {
    vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn(async () => ({ browserColorFilter: true })) }, event: { listen: vi.fn(async () => () => {}) } });
    await watchDisplayFacts();
    expect(filterOn()).toBe(true);
  });

  test("a reply older than the shell's event does not undo it", async () => {
    let handler: (e: { payload: { browserColorFilter: boolean } }) => void = () => {};
    let reply: (facts: { browserColorFilter: boolean }) => void = () => {};
    const listen = vi.fn(async (_event: string, h: typeof handler) => { handler = h; return () => {}; });
    const invoke = vi.fn(() => new Promise<{ browserColorFilter: boolean }>((resolve) => { reply = resolve; }));
    vi.stubGlobal("__TAURI__", { core: { invoke }, event: { listen } });
    installBrowserColorMatch({ browserColorFilter: false });
    const watching = watchDisplayFacts();
    await vi.waitFor(() => expect(invoke).toHaveBeenCalled());
    handler({ payload: { browserColorFilter: true } });
    reply({ browserColorFilter: false });
    await watching;
    expect(filterOn()).toBe(true);
  });

  test("the browser build watches nothing", async () => {
    const stop = await watchDisplayFacts();
    stop();
    expect(filterOn()).toBe(false);
  });
});
