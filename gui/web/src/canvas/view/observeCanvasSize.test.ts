import { afterEach, expect, test, vi } from "vitest";
import { observeCanvasSize } from "./observeCanvasSize";

afterEach(() => vi.unstubAllGlobals());

function harness() {
  let resize = () => {};
  const observe = vi.fn();
  const disconnect = vi.fn();
  vi.stubGlobal("ResizeObserver", class {
    constructor(callback: () => void) { resize = callback; }
    observe = observe;
    disconnect = disconnect;
  });
  const queries: Array<{ query: string; listeners: Set<() => void>; stale: Array<() => void> }> = [];
  vi.stubGlobal("matchMedia", (query: string) => {
    const entry = { query, listeners: new Set<() => void>(), stale: [] as Array<() => void> };
    queries.push(entry);
    return {
      addEventListener: (_event: string, callback: () => void) => {
        entry.listeners.add(callback);
        entry.stale.push(callback);
      },
      removeEventListener: (_event: string, callback: () => void) => entry.listeners.delete(callback),
    };
  });
  vi.stubGlobal("devicePixelRatio", 1);
  return { resize: () => resize(), observe, disconnect, queries };
}

test("refreshes immediately and when the observed element resizes", () => {
  const h = harness();
  const element = document.createElement("canvas");
  const refresh = vi.fn();
  const stop = observeCanvasSize(element, refresh);
  expect(h.observe).toHaveBeenCalledWith(element);
  expect(refresh).toHaveBeenCalledTimes(1);
  h.resize();
  expect(refresh).toHaveBeenCalledTimes(2);
  stop();
});

test("refreshes for DPR-only changes and rearms the density query", () => {
  const h = harness();
  const refresh = vi.fn();
  const stop = observeCanvasSize(document.createElement("canvas"), refresh);
  expect(h.queries[0].query).toBe("(resolution: 1dppx)");
  vi.stubGlobal("devicePixelRatio", 2);
  [...h.queries[0].listeners].forEach((listener) => listener());
  expect(refresh).toHaveBeenCalledTimes(2);
  expect(h.queries[0].listeners.size).toBe(0);
  expect(h.queries[1].query).toBe("(resolution: 2dppx)");
  vi.stubGlobal("devicePixelRatio", 1.5);
  [...h.queries[1].listeners].forEach((listener) => listener());
  expect(refresh).toHaveBeenCalledTimes(3);
  expect(h.queries[1].listeners.size).toBe(0);
  expect(h.queries[2].query).toBe("(resolution: 1.5dppx)");
  stop();
});

test("disconnects both observers and ignores already queued callbacks", () => {
  const h = harness();
  const refresh = vi.fn();
  const stop = observeCanvasSize(document.createElement("canvas"), refresh);
  stop();
  expect(h.disconnect).toHaveBeenCalledOnce();
  expect(h.queries[0].listeners.size).toBe(0);
  h.resize();
  h.queries[0].stale.forEach((listener) => listener());
  expect(refresh).toHaveBeenCalledTimes(1);
  expect(h.queries).toHaveLength(1);
});

test("retains element resizing when density queries are unavailable", () => {
  const h = harness();
  vi.stubGlobal("matchMedia", undefined);
  const refresh = vi.fn();
  const stop = observeCanvasSize(document.createElement("canvas"), refresh);
  h.resize();
  expect(refresh).toHaveBeenCalledTimes(2);
  stop();
});

test("redraws after bundled fonts load and removes the font listener on cleanup", () => {
  harness();
  const previous = Object.getOwnPropertyDescriptor(document, "fonts");
  const fonts = new EventTarget();
  Object.defineProperty(document, "fonts", { configurable: true, value: fonts });
  try {
    const refresh = vi.fn();
    const stop = observeCanvasSize(document.createElement("canvas"), refresh);
    fonts.dispatchEvent(new Event("loadingdone"));
    expect(refresh).toHaveBeenCalledTimes(2);
    stop();
    fonts.dispatchEvent(new Event("loadingdone"));
    expect(refresh).toHaveBeenCalledTimes(2);
  } finally {
    if (previous) Object.defineProperty(document, "fonts", previous);
    else Reflect.deleteProperty(document, "fonts");
  }
});
