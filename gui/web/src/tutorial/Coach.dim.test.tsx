import { act, cleanup, fireEvent, render } from "@testing-library/react";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { setWorkspaceActivity } from "../workspace/activity";
import { Coach } from "./Coach";
import { scrollControl } from "./revealControl";
import { TutorialRuntime } from "./runtime";

let runtime: TutorialRuntime;
let rects: Record<string, DOMRect>;
beforeEach(() => {
  vi.useFakeTimers(); localStorage.clear(); setWorkspaceActivity("practice");
  rects = { field: new DOMRect(0, 88, 720, 680), target: new DOMRect(12, 816, 696, 28), panel: new DOMRect(720, 88, 460, 768) };
  vi.spyOn(Element.prototype, "getBoundingClientRect").mockImplementation(function (this: Element) {
    const key = this.getAttribute("data-rect");
    return key ? rects[key] : new DOMRect(0, 0, 0, 0);
  });
  Element.prototype.scrollIntoView = vi.fn();
  runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
  runtime.open("first-motion");
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: "select-leg" } }));
  useEditorStore.setState({ screen: { view: "path", id: "tutorial-route" }, selected: null });
});
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); vi.useRealTimers(); });

const target = <button data-testid="leg-bar-1" data-rect="target">Waypoint 1</button>;
const scene = (inField: boolean) => <>
  <section className="editor__canvas" data-rect="field"><canvas data-testid="field-canvas" />{inField && target}</section>
  {!inField && target}
  <aside data-rect="panel" />
  <Coach runtime={runtime} />
</>;
const holes = () => [...document.querySelectorAll(".tutorial-dim__hole")].map((hole) =>
  ["x", "y", "width", "height"].map((name) => Number(hole.getAttribute(name))));
const center = (rect: DOMRect) => [rect.left + rect.width / 2, rect.top + rect.height / 2];
const bright = ([x, y]: number[]) => holes().some(([left, top, width, height]) => x >= left && x <= left + width && y >= top && y <= top + height);

it.each([["outside", false], ["inside", true]])("leaves the field and a target %s it bright while the rest stays dimmed", (_, inField) => {
  render(scene(inField));
  expect(document.querySelector(".tutorial-dim")).not.toBeNull();
  expect(bright(center(rects.field))).toBe(true);
  expect(bright([rects.field.left + 4, rects.field.top + 4])).toBe(true);
  expect(bright(center(rects.target))).toBe(true);
  expect(bright(center(rects.panel))).toBe(false);
  expect(bright([rects.field.left + 10, rects.field.bottom + 10])).toBe(false);
});

it("keeps the highlight inside a scrolling area narrower than its target", () => {
  // a code line with no break is wider than its editor, which scrolls it sideways.
  rects.scroller = new DOMRect(720, 160, 460, 124); rects.target = new DOMRect(720, 160, 550, 124);
  render(<><div data-rect="scroller" style={{ overflowX: "auto" }}><div>{target}</div></div><aside data-rect="panel" /><Coach runtime={runtime} /></>);
  expect(bright(center(rects.scroller))).toBe(true);
  expect(bright([1220, 220])).toBe(false);
  const ring = document.querySelector<HTMLElement>(".tutorial-spotlight")!;
  expect(parseFloat(ring.style.left) + parseFloat(ring.style.width)).toBeLessThanOrEqual(rects.scroller.right + 3);
});

it("follows the field area when the window resizes", async () => {
  render(scene(false));
  rects.field = new DOMRect(0, 88, 500, 600); rects.panel = new DOMRect(500, 88, 680, 768);
  await act(async () => { fireEvent(window, new Event("resize")); await vi.advanceTimersByTimeAsync(50); });
  expect(bright([450, 400])).toBe(true);
  expect(bright([650, 400])).toBe(false);
});

it("lets pointer events through the shade and the ring", () => {
  const css = readFileSync(resolve(__dirname, "tutorial.css"), "utf8");
  const rule = (selector: string) => new RegExp(`\\n${selector.replace(".", "\\.")}\\s*\\{([^}]*)\\}`).exec(css)?.[1] ?? "";
  expect(rule(".tutorial-dim")).toMatch(/pointer-events:\s*none/);
  expect(rule(".tutorial-spotlight")).toMatch(/pointer-events:\s*none/);
  expect(rule(".tutorial-spotlight")).not.toMatch(/box-shadow/);
});

it.each([[760, 1], [1440, 0]])("at %ipx wide scrolls a control from under the coach %i time(s)", (width, times) => {
  vi.stubGlobal("innerWidth", width);
  try {
    // the coach docks along the bottom under 900px; wider, it moves beside the control instead.
    rects.target = new DOMRect(380, 600, 380, 40); rects.coach = new DOMRect(8, 590, 744, 170);
    const view = render(<><button data-rect="target">Code</button><section className="tutorial-coach" data-rect="coach" /></>);
    scrollControl(view.getByRole("button"));
    expect(Element.prototype.scrollIntoView).toHaveBeenCalledTimes(times);
  } finally { vi.unstubAllGlobals(); }
});

it("leaves room under a stacked screen to scroll its last rows clear of the docked coach", () => {
  const css = readFileSync(resolve(__dirname, "tutorial.css"), "utf8");
  const narrow = css.slice(css.indexOf("@media (max-width: 899px)"), css.indexOf("@media (prefers-reduced-motion"));
  expect(narrow).toMatch(/\.tutorial-coach:not\(\[data-collapsed\]\)\) \.editor__middle \{ padding-bottom: 37dvh; \}/);
  expect(narrow).toMatch(/\.tutorial-coach \{[^}]*max-height: 37dvh/);
});
