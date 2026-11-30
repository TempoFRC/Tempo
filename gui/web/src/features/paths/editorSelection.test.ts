import { useEditorStore, selectionIndices, sameHover } from "./pathEditorStore";

const reset = () => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  const s = useEditorStore.getState();
  s.addWaypoint(1, 1);
  s.addWaypoint(2, 2);
  s.addWaypoint(3, 3);
};

beforeEach(reset);

test("selectionIndices is the anchor plus extras, deduped", () => {
  expect(selectionIndices({ selected: 1, multi: [2, 1] })).toEqual([1, 2]);
  expect(selectionIndices({ selected: null, multi: [] })).toEqual([]);
});

test("a plain select replaces the multi-selection", () => {
  const s = useEditorStore.getState();
  s.select(0);
  s.toggleMulti(2);
  expect(useEditorStore.getState().multi).toEqual([2]);
  useEditorStore.getState().select(1);
  expect(useEditorStore.getState().multi).toEqual([]);
});

test("nudging moves every selected waypoint", () => {
  const s = useEditorStore.getState();
  s.select(0);
  s.toggleMulti(2);
  useEditorStore.getState().nudgeSelection(0.5, -0.25);
  const wps = useEditorStore.getState().waypoints;
  expect([wps[0].x, wps[0].y]).toEqual([1.5, 0.75]);
  expect([wps[2].x, wps[2].y]).toEqual([3.5, 2.75]);
  expect([wps[1].x, wps[1].y]).toEqual([2, 2]); // untouched
});

test("copy then paste adds offset duplicates and selects them", () => {
  const s = useEditorStore.getState();
  s.select(0);
  s.copySelection();
  useEditorStore.getState().pasteClipboard();
  const st = useEditorStore.getState();
  expect(st.waypoints).toHaveLength(4);
  expect([st.waypoints[3].x, st.waypoints[3].y]).toEqual([1.5, 1.5]);
  expect(st.selected).toBe(3);
  // A pasted waypoint is a new object, not an alias of its source.
  expect(st.waypoints[3].id).not.toBe(st.waypoints[0].id);
});

test("deleting a multi-selection removes every member", () => {
  const s = useEditorStore.getState();
  s.select(0);
  s.toggleMulti(2);
  useEditorStore.getState().deleteSelection();
  const st = useEditorStore.getState();
  expect(st.waypoints.map((w) => w.x)).toEqual([2]);
  expect(st.selected).toBeNull();
  expect(st.multi).toEqual([]);
});

test("a gesture is one undo entry however many moves it contains", () => {
  const before = useEditorStore.getState().past.length;
  const s = useEditorStore.getState();
  s.beginGesture();
  for (let i = 0; i < 20; i++) useEditorStore.getState().moveWaypoint(1, 2 + i * 0.01, 2);
  useEditorStore.getState().endGesture();
  expect(useEditorStore.getState().past.length).toBe(before + 1);
  useEditorStore.getState().undo();
  expect(useEditorStore.getState().waypoints[1].x).toBe(2);
});

test("ending a gesture clears the snap guides", () => {
  const s = useEditorStore.getState();
  s.setActiveGuides([{ axis: "x", at: 3, throughX: 3, throughY: 1 }]);
  useEditorStore.getState().endGesture();
  expect(useEditorStore.getState().activeGuides).toEqual([]);
});

test("hover writes are deduped so a pointermove storm is free", () => {
  const s = useEditorStore.getState();
  s.setHover({ kind: "wp", index: 2 });
  const first = useEditorStore.getState().hover;
  useEditorStore.getState().setHover({ kind: "wp", index: 2 });
  expect(useEditorStore.getState().hover).toBe(first); // same object identity
  expect(sameHover({ kind: "wp", index: 2 }, { kind: "wp", index: 3 })).toBe(false);
  expect(sameHover(null, null)).toBe(true);
});
