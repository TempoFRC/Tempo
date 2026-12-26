import { beforeEach, expect, it } from "vitest";
import { PATH_DOCUMENT } from "./pathDocument";
import { useEditorStore } from "./pathEditorStore";
import { useSettingsStore } from "../settings/settingsStore";

const press = (key: string, shiftKey = false) => PATH_DOCUMENT.onKey!(new KeyboardEvent("keydown", { key, shiftKey, cancelable: true }));
const xs = () => useEditorStore.getState().waypoints.map((w) => w.x);

beforeEach(() => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useSettingsStore.setState({ units: "in" });
  // 40 in and 60.1 in from the field's edge.
  useEditorStore.setState({ waypoints: [{ id: "a", x: 1.016, y: 2, heading: { fixedRad: 0 } }, { id: "b", x: 1.527, y: 2, heading: "any" }] });
});

it("arrow keys move a waypoint by whole quarter and full inches with lengths in inches", () => {
  useEditorStore.getState().select(0);
  for (let i = 0; i < 4; i++) press("ArrowRight");
  expect(xs()[0]).toBe(1.041);
  for (let i = 0; i < 10; i++) press("ArrowRight", true);
  expect(xs()[0]).toBe(1.295);
});

it("every selected waypoint moves as the anchor does", () => {
  useEditorStore.setState({ selected: 0, multi: [1] });
  for (let i = 0; i < 3; i++) press("ArrowRight");
  const [a, b] = xs();
  expect(a).toBe(1.035);
  expect(Math.round((b - a) * 1000)).toBe(511);
});

it("the first nudge from a place off the inch grid moves a full quarter inch", () => {
  useEditorStore.getState().select(1);
  press("ArrowRight");
  // 60.118 in on by 0.25 in, stored to the millimetre.
  expect(xs()[1]).toBe(1.533);
  press("ArrowLeft");
  expect(xs()[1]).toBe(1.527);
});
