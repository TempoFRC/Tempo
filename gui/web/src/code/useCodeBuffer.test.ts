import { describe, it, expect, vi, beforeEach, afterEach } from "vitest";
import { act, renderHook } from "@testing-library/react";
import { flushCodeBuffers, useCodeBuffer, type BufferParse } from "./useCodeBuffer";

type Doc = { steps: string[]; rev: number };

function harness(initial: Doc) {
  let doc = initial;
  const emit = vi.fn(() => ({
    regions: [
      { kind: "scaffold" as const, text: "import x;" },
      { kind: "authored" as const, text: doc.steps.map((s) => `.then(${s})`).join("\n"), lines: Object.fromEntries(doc.steps.map((s, i) => [s, { from: i, to: i }])) },
    ],
  }));
  const parse = vi.fn((text: string): BufferParse<Doc> => {
    const steps = text.split("\n").filter(Boolean).map((l) => /^\.then\((\w+)\)$/.exec(l.trim())?.[1]);
    const bad = steps.findIndex((s) => s == null);
    if (bad >= 0) return { ok: false, line: bad, message: "Expected .then(name)" };
    return { ok: true, doc: { steps: steps as string[], rev: doc.rev + 1 }, lines: Object.fromEntries((steps as string[]).map((s, i) => [s, { from: i, to: i }])) };
  });
  const apply = vi.fn((next: Doc) => { doc = next; });
  return {
    emit, parse, apply, get doc() { return doc; }, set doc(v: Doc) { doc = v; },
    render: (active = true) => renderHook(({ active: a, key }: { active: boolean; key: string }) => useCodeBuffer<Doc>({ active: a, emitKey: key, emit, parse, apply }),
      { initialProps: { active, key: `java:${doc.rev}` } }),
  };
}

describe("the code buffer", () => {
  beforeEach(() => vi.useFakeTimers());
  afterEach(() => vi.useRealTimers());

  it("emits the authored region when Code mode is entered", () => {
    const h = harness({ steps: ["depotRun"], rev: 0 });
    const { result } = h.render();
    expect(result.current.authored).toBe(".then(depotRun)");
    expect(result.current.regions?.[0]).toEqual({ kind: "scaffold", text: "import x;" });
    expect(result.current.valid).toBe(true);
  });

  it("applies a valid edit to the document and leaves the buffer exactly as typed", () => {
    const h = harness({ steps: ["depotRun"], rev: 0 });
    const { result, rerender } = h.render();
    act(() => result.current.setAuthored(".then(depotRun)\n.then(collect)"));
    act(() => { vi.advanceTimersByTime(200); });
    expect(h.apply).toHaveBeenCalledWith({ steps: ["depotRun", "collect"], rev: 1 });
    // the store's revision moves; the buffer must not be rewritten under the caret.
    rerender({ active: true, key: "java:1" });
    expect(result.current.authored).toBe(".then(depotRun)\n.then(collect)");
    expect(result.current.lines).toEqual({ depotRun: { from: 0, to: 0 }, collect: { from: 1, to: 1 } });
  });

  it("keeps the buffer and pins the line on a bad edit, without touching the document", () => {
    const h = harness({ steps: ["depotRun"], rev: 0 });
    const { result } = h.render();
    act(() => result.current.setAuthored(".then(depotRun)\n.oops("));
    act(() => { vi.advanceTimersByTime(200); });
    expect(h.apply).not.toHaveBeenCalled();
    expect(result.current.authored).toBe(".then(depotRun)\n.oops(");
    expect(result.current.error).toEqual({ line: 1, message: "Expected .then(name)" });
    expect(result.current.valid).toBe(false);
  });

  it("re-emits when the document changes from outside the buffer or the language changes", () => {
    const h = harness({ steps: ["depotRun"], rev: 0 });
    const { result, rerender } = h.render();
    h.doc = { steps: ["depotRun", "backOut"], rev: 1 };       // an edit from the list or the field
    rerender({ active: true, key: "java:1" });
    expect(result.current.authored).toBe(".then(depotRun)\n.then(backOut)");
    rerender({ active: true, key: "python:1" });
    expect(h.emit).toHaveBeenCalledTimes(3);
  });

  it("clears stale source when the document cannot render and refreshes after an external repair", () => {
    const h = harness({ steps: ["depotRun"], rev: 0 });
    const { result, rerender } = renderHook(({ blocked }) => useCodeBuffer<Doc>({
      active: true, emitKey: String(blocked), emit: () => blocked ? null : h.emit(), parse: h.parse, apply: h.apply,
    }), { initialProps: { blocked: false } });
    act(() => result.current.setAuthored(".then(depotRun)\n"));
    act(() => vi.advanceTimersByTime(200));
    rerender({ blocked: true });
    expect(result.current.regions).toBeNull();
    expect(result.current.authored).toBe("");
    h.doc = { steps: ["backOut"], rev: 2 };
    rerender({ blocked: false });
    expect(result.current.authored).toBe(".then(backOut)");
  });

  it("debounces parsing so a burst of keystrokes parses once", () => {
    const h = harness({ steps: [], rev: 0 });
    const { result } = h.render();
    act(() => { result.current.setAuthored(".then(a)"); result.current.setAuthored(".then(a)\n.then(b)"); });
    act(() => { vi.advanceTimersByTime(200); });
    expect(h.parse).toHaveBeenCalledTimes(1);
    expect(h.apply).toHaveBeenCalledWith({ steps: ["a", "b"], rev: 1 });
  });

  it("retains an invalid draft across tab switches and outside document revisions", () => {
    const h = harness({ steps: ["original"], rev: 0 });
    const { result, rerender } = h.render();
    act(() => result.current.setAuthored(".invalid("));
    act(() => vi.advanceTimersByTime(200));
    rerender({ active: false, key: "java:0" });
    h.doc = { steps: ["outsideEdit"], rev: 1 };
    rerender({ active: false, key: "java:1" });
    rerender({ active: true, key: "java:1" });
    expect(result.current).toMatchObject({ authored: ".invalid(", valid: false });
  });

  it("cancels a pending parse when bindings or language change", () => {
    const h = harness({ steps: ["oldStep"], rev: 0 });
    const { result, rerender } = h.render();
    act(() => result.current.setAuthored(".then(oldStep)\n.then(typedStep)"));
    h.doc = { steps: ["renamedStep"], rev: 0 };
    rerender({ active: true, key: "java:0:renamed-binding" });
    act(() => { vi.advanceTimersByTime(200); });
    expect(h.parse).not.toHaveBeenCalled();
    expect(h.apply).not.toHaveBeenCalled();
    expect(result.current.authored).toBe(".then(renamedStep)");
  });

  it("flushes pending code edits when leaving code mode", () => {
    const h = harness({ steps: ["original"], rev: 0 });
    const { result, rerender } = h.render();
    act(() => result.current.setAuthored(".then(pending)"));
    rerender({ active: false, key: "java:0" });
    act(() => { vi.advanceTimersByTime(200); });
    expect(h.apply).toHaveBeenCalledTimes(1);
    expect(h.doc.steps).toEqual(["pending"]);
  });

  it("refreshes a list edit after code settles while its tab is hidden", () => {
    const h = harness({ steps: ["original"], rev: 0 });
    const { result, rerender } = h.render();
    act(() => result.current.setAuthored(".then(pending)"));
    rerender({ active: false, key: "java:0" });
    rerender({ active: false, key: "java:1" });
    h.doc = { steps: ["fromList"], rev: 2 };
    rerender({ active: false, key: "java:2" });
    rerender({ active: true, key: "java:2" });
    expect(result.current.authored).toBe(".then(fromList)");
  });

  it("applies a pending edit once across session exit, pagehide and unmount", () => {
    const h = harness({ steps: ["original"], rev: 0 });
    const { result, unmount } = h.render();
    act(() => result.current.setAuthored(".then(pending)"));
    act(() => { flushCodeBuffers(); window.dispatchEvent(new Event("pagehide")); });
    unmount();
    act(() => vi.advanceTimersByTime(200));
    expect(h.doc.steps).toEqual(["pending"]);
    expect(h.parse).toHaveBeenCalledTimes(1);
    expect(h.apply).toHaveBeenCalledTimes(1);
  });

  it("keeps an invalid flushed draft blocked without changing the document", () => {
    const h = harness({ steps: ["original"], rev: 0 });
    const { result } = h.render();
    act(() => result.current.setAuthored(".invalid("));
    act(() => flushCodeBuffers());
    expect(h.doc.steps).toEqual(["original"]);
    expect(h.apply).not.toHaveBeenCalled();
    expect(result.current).toMatchObject({ authored: ".invalid(", valid: false, pending: false });
  });

  it("re-emits the next outside edit after a parse the document did not need", () => {
    const h = harness({ steps: ["depotRun"], rev: 0 });
    const { result, rerender } = h.render();
    // a comment-only edit parses to the same document; the store keeps its revision.
    h.apply.mockImplementationOnce(() => {});
    act(() => result.current.setAuthored(".then(depotRun)\n"));
    act(() => { vi.advanceTimersByTime(200); });
    expect(h.apply).toHaveBeenCalledTimes(1);
    h.doc = { steps: ["depotRun", "backOut"], rev: 1 };
    rerender({ active: true, key: "java:1" });
    expect(result.current.authored).toBe(".then(depotRun)\n.then(backOut)");
  });
});
