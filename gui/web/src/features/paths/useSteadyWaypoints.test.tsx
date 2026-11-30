import { afterEach, beforeEach, expect, test } from "vitest";
import { act, cleanup, renderHook } from "@testing-library/react";
import { useEditorStore, type Waypoint } from "./pathEditorStore";
import { sameApartFromBias, useSteadyWaypoint, useSteadyWaypoints } from "./useSteadyWaypoints";

const start: Waypoint[] = [
  { id: "a", x: 1, y: 1, heading: { fixedRad: 0 } },
  { id: "b", x: 4, y: 2, heading: "any", bias: { dirRad: 0, reachM: 1 } },
  { id: "c", x: 7, y: 1, heading: "any" },
];

beforeEach(() => {
  useEditorStore.setState({ waypoints: start, _gesture: false, past: [], future: [], codeBlocked: false });
});
afterEach(cleanup);

test("waypoints differing only in a bias are the same apart from it", () => {
  const biased = start.map((w, i) => i === 1 ? { ...w, bias: { dirRad: 0.5, reachM: 1.4 } } : w);
  expect(sameApartFromBias(start, biased)).toBe(true);
  expect(sameApartFromBias(start, start.map((w, i) => i === 2 ? { ...w, bias: { dirRad: 1, reachM: 1 } } : w))).toBe(true);
  expect(sameApartFromBias(start, start.map((w, i) => i === 1 ? { ...w, x: 4.1 } : w))).toBe(false);
  expect(sameApartFromBias(start, start.slice(0, 2))).toBe(false);
});

test("a bias drag keeps the views' waypoints until it ends, and the end shows the bias it set", () => {
  const all = renderHook(() => useSteadyWaypoints());
  const one = renderHook(() => useSteadyWaypoint(1));
  const held = all.result.current;
  act(() => useEditorStore.getState().beginGesture());
  act(() => useEditorStore.getState().updateWaypoint(1, { bias: { dirRad: 0.4, reachM: 1.2 } }));
  act(() => useEditorStore.getState().updateWaypoint(1, { bias: { dirRad: 0.6, reachM: 1.5 } }));
  expect(all.result.current).toBe(held);
  expect(one.result.current).toBe(held[1]);
  act(() => useEditorStore.getState().endGesture());
  expect(all.result.current).toBe(useEditorStore.getState().waypoints);
  expect(one.result.current?.bias).toEqual({ dirRad: 0.6, reachM: 1.5 });
});

test("an edit outside a gesture, or of anything but a bias, shows at once", () => {
  const all = renderHook(() => useSteadyWaypoints());
  act(() => useEditorStore.getState().updateWaypoint(1, { bias: { dirRad: 0.4, reachM: 1.2 } }));
  expect(all.result.current[1].bias).toEqual({ dirRad: 0.4, reachM: 1.2 });
  act(() => useEditorStore.getState().beginGesture());
  act(() => useEditorStore.getState().moveWaypoint(1, 5, 3));
  expect(all.result.current[1]).toMatchObject({ x: 5, y: 3 });
  act(() => useEditorStore.getState().endGesture());
});
