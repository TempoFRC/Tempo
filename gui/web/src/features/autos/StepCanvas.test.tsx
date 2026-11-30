import { beforeEach, describe, expect, it } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { AutoPage } from "../../test/autoPage";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePackStore } from "../packs/packStore";
import { useSettingsStore } from "../settings/settingsStore";
import type { SetlistNode } from "./tree";

const path = (id: string, name: string): PathProject => ({
  id, name, createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ id: `${id}-0`, x: 1, y: 1, heading: { fixedRad: 0 } }, { id: `${id}-1`, x: 3, y: 1, heading: { fixedRad: 0 } }],
});
const drive = (id: string, composerId = "a"): SetlistNode => ({ kind: "composer", id, composerId });
const wait = (id: string, seconds = 1): SetlistNode => ({ kind: "wait", id, seconds });

function seed(children: SetlistNode[]) {
  localStorage.clear();
  useSettingsStore.setState({ units: "m", simpleNames: false });
  useProjectStore.setState({ paths: { a: path("a", "Pickup"), b: path("b", "Score") }, autos: {}, hydrated: true });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  const auto = useProjectStore.getState().newAuto("Canvas");
  useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children } });
  useAutoEditorStore.getState().loadAuto(auto.id);
}

const state = () => useAutoEditorStore.getState();
const shape = (node: SetlistNode): string => node.kind === "group" ? `${node.type}(${node.children.map(shape).join(" ")})` : node.id;
const tree = () => shape(state().auto!.root);
const node = (id: string) => screen.getByTestId(`step-${id}`);
/** where an element's center is, in the pointer's coordinates: jsdom puts the canvas at the page's corner. */
const centerOf = (element: HTMLElement) => ({
  x: parseFloat(element.style.left) + parseFloat(element.style.width) / 2,
  y: parseFloat(element.style.top) + parseFloat(element.style.height) / 2,
});
/** a pointer event at a point; jsdom has no PointerEvent, so a mouse event carries the type. */
const pointer = (element: HTMLElement, type: string, at: { x: number; y: number }) =>
  fireEvent(element, new MouseEvent(type, { clientX: at.x, clientY: at.y, button: 0, bubbles: true }));
function drag(element: HTMLElement, to: { x: number; y: number }, from = centerOf(element)) {
  pointer(element, "pointerdown", from);
  pointer(element, "pointermove", { x: (from.x + to.x) / 2, y: (from.y + to.y) / 2 });
  pointer(element, "pointermove", to);
  pointer(element, "pointerup", to);
  fireEvent.click(element);
}

describe("the Steps section", () => {
  beforeEach(() => seed([drive("d1"), { kind: "group", id: "g", type: "parallel", children: [drive("d2", "b"), wait("w1")] }, wait("w2")]));

  it("sizes its canvas to the steps, grows with a parallel group up to its limit, and collapses to the bar", () => {
    render(<AutoPage />);
    const body = () => document.getElementById("auto-step-canvas");
    const graph = () => screen.getByTestId("step-graph").firstElementChild as HTMLElement;
    const height = () => parseFloat(body()!.style.height);
    // as tall as the laid-out steps and their padding.
    const before = height();
    expect(before).toBe(parseFloat(graph().style.height));
    expect(before).toBeLessThan(window.innerHeight * 0.3);
    act(() => { for (let i = 0; i < 3; i++) state().placeStep(wait(`p${i}`), { kind: "group", groupId: "g", index: 0 }); });
    expect(height()).toBeGreaterThan(before);
    expect(height()).toBe(parseFloat(graph().style.height));
    // past the limit the canvas stops growing and scrolls.
    act(() => { for (let i = 3; i < 30; i++) state().placeStep(wait(`p${i}`), { kind: "group", groupId: "g", index: 0 }); });
    expect(height()).toBe(Math.round(window.innerHeight * 0.55));
    const toggle = screen.getByRole("button", { name: "Steps" });
    expect(toggle).toHaveAttribute("aria-expanded", "true");
    fireEvent.click(toggle);
    expect(body()).toBeNull();
    expect(screen.getByTestId("auto-timeline")).toBeInTheDocument();
    expect(localStorage.getItem("tempo-auto-steps:open")).toBe("false");
    // Add step stays in the head while the canvas is hidden.
    expect(screen.getByRole("button", { name: "Add step" })).toBeInTheDocument();
    fireEvent.click(toggle);
    expect(body()).not.toBeNull();
  });

  it("sets the canvas height from its top edge with the keyboard", () => {
    render(<AutoPage />);
    const handle = screen.getByRole("separator", { name: "Steps height" });
    const before = Number(handle.getAttribute("aria-valuenow"));
    fireEvent.keyDown(handle, { key: "ArrowUp" });
    expect(Number(handle.getAttribute("aria-valuenow"))).toBe(before + 20);
  });

  it("keeps a height set from its top edge as steps are added, and sizes to its steps when opened again", () => {
    const view = render(<AutoPage />);
    const handle = screen.getByRole("separator", { name: "Steps height" });
    const before = Number(handle.getAttribute("aria-valuenow"));
    pointer(handle, "pointerdown", { x: 0, y: 300 });
    pointer(handle, "pointermove", { x: 0, y: 260 });
    pointer(handle, "pointerup", { x: 0, y: 260 });
    expect(localStorage.getItem("tempo-auto-steps:height")).toBeNull();
    act(() => { for (let i = 0; i < 4; i++) state().placeStep(wait(`p${i}`), { kind: "group", groupId: "g", index: 0 }); });
    const body = () => document.getElementById("auto-step-canvas")!;
    expect(parseFloat(body().style.height)).toBe(before + 40);
    view.unmount();
    render(<AutoPage />);
    expect(parseFloat(body().style.height)).not.toBe(before + 40);
  });
});

describe("the step canvas", () => {
  beforeEach(() => seed([drive("d1"), { kind: "group", id: "g", type: "parallel", children: [drive("d2", "b"), wait("w1")] }, wait("w2")]));

  it("joins the steps with curved connectors", () => {
    render(<AutoPage />);
    const paths = [...screen.getByTestId("step-graph").querySelectorAll("path.auto-graph__edge")];
    expect(paths.length).toBe(4);
    expect(paths.every((edge) => edge.getAttribute("d")!.includes(" C "))).toBe(true);
  });

  it("adds a step on a connector where that connector runs", () => {
    render(<AutoPage />);
    const hit = screen.getByTestId("step-graph").querySelectorAll("path.auto-graph__edge-hit")[1];
    fireEvent.mouseEnter(hit);
    fireEvent.click(screen.getByRole("button", { name: "Add a step after Pickup" }));
    const menu = screen.getByRole("menu", { name: "Add a step" });
    expect(within(menu).getByTestId("add-place")).toHaveTextContent("Adds after Pickup");
    fireEvent.click(within(menu).getByRole("menuitem", { name: /^Wait/ }));
    expect(tree()).toMatch(/^sequence\(d1 \S+ parallel\(d2 w1\) w2\)$/);
    expect(state().selectedNodeId).toBe(state().auto!.root.children[1].id);
  });

  it("moves a step dropped on a connector to run there, back in the flow", () => {
    render(<AutoPage />);
    const start = centerOf(screen.getByRole("button", { name: "Start: the auto's settings" }));
    const first = centerOf(node("d1"));
    drag(node("w2"), { x: (start.x + first.x) / 2, y: start.y });
    expect(tree()).toBe("sequence(w2 d1 parallel(d2 w1))");
    expect(state().auto!.stepLayout).toBeUndefined();
    expect(state().selectedNodeId).toBe("w2");
    act(() => state().undo());
    expect(tree()).toBe("sequence(d1 parallel(d2 w1) w2)");
  });

  it("puts a step dropped in a group's box into the group, and one dragged out of its box after the group", () => {
    render(<AutoPage />);
    const box = screen.getByTestId("step-graph").querySelector<HTMLElement>('[data-step-box="g"]')!;
    drag(node("d1"), { x: parseFloat(box.style.left) + 20, y: parseFloat(box.style.top) + parseFloat(box.style.height) - 8 });
    expect(tree()).toBe("sequence(parallel(d2 w1 d1) w2)");
    const w1 = centerOf(node("w1"));
    drag(node("w1"), { x: w1.x, y: w1.y + 400 });
    expect(tree()).toBe("sequence(parallel(d2 d1) w1 w2)");
  });

  it("only moves a step dropped on empty canvas, keeping its offset, and Arrange puts it back", () => {
    render(<AutoPage />);
    const arrange = screen.getByRole("button", { name: "Arrange steps" });
    expect(arrange).toBeDisabled();
    const before = centerOf(node("w2"));
    drag(node("w2"), { x: before.x + 3 * 8, y: before.y + 12 * 8 });
    expect(tree()).toBe("sequence(d1 parallel(d2 w1) w2)");
    expect(state().auto!.stepLayout).toEqual({ w2: { x: 24, y: 96 } });
    expect(parseFloat(node("w2").style.top)).not.toBe(before.y - parseFloat(node("w2").style.height) / 2);
    expect(arrange).toBeEnabled();
    fireEvent.click(arrange);
    expect(state().auto!.stepLayout).toBeUndefined();
  });

  it("drags a group by its label with its members", () => {
    render(<AutoPage />);
    const label = screen.getByRole("button", { name: "Parallel group" });
    const box = screen.getByTestId("step-graph").querySelector<HTMLElement>('[data-step-box="g"]')!;
    const from = { x: parseFloat(box.style.left) + 20, y: parseFloat(box.style.top) + 10 };
    drag(label, { x: from.x, y: from.y + 200 }, from);
    expect(state().auto!.stepLayout).toEqual({ g: { x: 0, y: 200 }, d2: { x: 0, y: 200 }, w1: { x: 0, y: 200 } });
    expect(tree()).toBe("sequence(d1 parallel(d2 w1) w2)");
  });

  it("selects a step on a click that is not a drag", () => {
    render(<AutoPage />);
    const at = centerOf(node("d1"));
    pointer(node("d1"), "pointerdown", at);
    pointer(node("d1"), "pointerup", at);
    fireEvent.click(node("d1"));
    expect(state().selectedNodeId).toBe("d1");
    expect(state().auto!.stepLayout).toBeUndefined();
  });
});
