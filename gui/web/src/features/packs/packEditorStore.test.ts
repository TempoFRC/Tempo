import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { usePackEditorStore, blockLinesForShape, samePackShape, type PackParseToken } from "./packEditorStore";
import { usePackStore, type FieldImage, type PackDoc, type PackTags } from "./packStore";
import type { PackResult } from "../../planner/types";
import { quantizePackEdits } from "./toml/editPrecision";

const image: FieldImage = { dataUrl: "/field.png", align: { p0: [0, 0], p1: [16, 8] }, opacity: 0.6, locked: false };
const tags: PackTags = { source: "tags.json", points: [{ id: 1, x: 2, y: 3 }], fieldLen: 16, fieldWid: 8 };
const doc: PackDoc = { id: "pack", toml: "[field]\nlengthM = 16\nwidthM = 8\n", fieldImage: image, tags: null, createdAt: 0, updatedAt: 0 };
const parsed: PackResult = { length: 16, width: 8, shapes: [] };
const state = () => usePackEditorStore.getState();
const token = (): PackParseToken => ({ id: state().id, toml: state().toml, revision: state().parseRevision });

beforeEach(() => {
  localStorage.clear();
  usePackStore.setState(usePackStore.getInitialState(), true);
  usePackEditorStore.setState(usePackEditorStore.getInitialState(), true);
  usePackStore.setState({ packs: { [doc.id]: doc } });
  state().load(doc);
});
afterEach(() => vi.useRealTimers());

test("typing and autosaving every prefix preserves units until a complete value is committed", () => {
  const entries = ["lengthIn = 10", "lengthIn = 10.123456789", "lengthIn = 1e2", "fieldCenterIn = [10.123456, 20.987654]"];
  for (const entry of entries) {
    state().load(doc);
    for (let end = 0; end <= entry.length; end++) {
      const draft = `[field]\n${entry.slice(0, end)}`;
      state().setToml(draft);
      state().save(false);
      expect(state().toml).toBe(draft);
      const saved = usePackStore.getState().packs.pack;
      expect(saved.toml).toBe(draft);
      expect(saved.tomlDraft).toBe(true);
    }
    state().save();
    expect(state().toml).toBe(quantizePackEdits(`[field]\n${entry}`, doc.toml));
    expect(state().toml).not.toContain("In =");
  }
  state().setToml("[field]\nlengthIn = ");
  state().save();
  expect(state().toml).toBe("[field]\nlengthIn = ");
  state().setToml(`${state().toml}10`);
  state().save();
  expect(state().toml).toBe("[field]\nlengthM = 0.254");
  state().undo();
  expect(state().toml).toBe("[field]\nlengthIn = 10");
  state().redo();
  expect(state().toml).toBe("[field]\nlengthM = 0.254");
});

test.each(['lengthIn = ""', "lengthIn = 1e", "fieldCenterIn = []", "fieldCenterIn = [10]",
  "fieldCenterIn = [10,", "verticesIn = [[1, 2], [3, 4]]"])("committing %s retains incomplete geometry and its units", (entry) => {
  const draft = `[field]\n${entry}`;
  state().setToml(draft);
  state().save();
  expect(state().toml).toBe(draft);
  expect(usePackStore.getState().packs.pack.toml).toBe(draft);
});

test("TOML selection distinguishes mirrored names, categories and authored alliances", () => {
  const toml = `[[obstacles]]
id = "same"
[[terrain]]
id = "same"
mirrorH = "copy"
alliance = "red"
[[regions]]
id = "same"
effect = "avoid"
alliance = "neutral"
`;
  state().load({ ...doc, toml });
  state().setCursorLine(1);
  expect(state().selectedShape).toEqual({ id: "same", cat: "obstacle", alliance: "blue" });
  state().setCursorLine(3);
  expect(state().selectedShape).toEqual({ id: "same", cat: "terrain", alliance: "red" });
  state().setCursorLine(4);
  expect(state().selectedShape).toEqual({ id: "copy", cat: "terrain", alliance: "red" });
  expect(blockLinesForShape(toml, state().selectedShape)).toEqual({ from: 2, to: 5 });
  state().setCursorLine(7);
  expect(state().selectedShape).toEqual({ id: "same", cat: "avoid", alliance: "neutral" });
  expect(blockLinesForShape(toml, state().selectedShape)).toEqual({ from: 6, to: 9 });
  expect(state().past).toHaveLength(0);
});

test("field selection locates the correct source even with an explicit red override", () => {
  const toml = `[[terrain]]
id = "right"
alliance = "red"
[[terrain]]
id = "left"
mirrorH = "right"
`;
  const blue = { id: "right", cat: "terrain", alliance: "Blue" };
  const red = { ...blue, alliance: "Red" };
  expect(blockLinesForShape(toml, blue)).toEqual({ from: 3, to: 5 });
  expect(blockLinesForShape(toml, red)).toEqual({ from: 0, to: 2 });
  expect(blockLinesForShape(toml, { ...red, id: "left" })).toEqual({ from: 3, to: 5 });
  expect(blockLinesForShape(toml, { ...red, cat: "obstacle" })).toBeNull();
  expect(samePackShape(blue, red)).toBe(false);
  expect(samePackShape(blue, { ...blue, cat: "obstacle" })).toBe(false);
  expect(samePackShape(blue, { ...blue, alliance: "blue" })).toBe(true);
});

test("image removal and replacement undo and redo with the original image references", () => {
  state().setFieldImage(null);
  expect(state().past).toHaveLength(1);
  state().undo();
  expect(state().fieldImage).toBe(image);
  state().redo();
  expect(state().fieldImage).toBeNull();
  const replacement = { ...image, dataUrl: "/other.png" };
  state().setFieldImage(replacement);
  state().undo();
  expect(state().fieldImage).toBeNull();
  state().redo();
  expect(state().fieldImage).toBe(replacement);
});

test("an atomic edit restores TOML, calibration, and attached tags together", () => {
  const calibrated = { ...image, align: { p0: [-1, -1] as [number, number], p1: [17, 9] as [number, number] } };
  state().editDocument({ toml: `${doc.toml}# attached field\n`, fieldImage: calibrated, tags });
  expect(state().past).toHaveLength(1);
  state().undo();
  expect(state()).toMatchObject({ toml: doc.toml, fieldImage: image, tags: null });
  state().redo();
  expect(state().fieldImage).toBe(calibrated);
  expect(state().tags).toBe(tags);
});

test("typing coalesces briefly and discrete controls split the undo groups", () => {
  vi.useFakeTimers();
  state().setToml(`${doc.toml}# a`);
  vi.advanceTimersByTime(200);
  state().setToml(`${doc.toml}# ab`);
  expect(state().past).toHaveLength(1);
  vi.advanceTimersByTime(600);
  state().setToml(`${doc.toml}# abc`);
  expect(state().past).toHaveLength(2);
  state().setTags(tags);
  state().setToml(`${doc.toml}# abcd`);
  expect(state().past).toHaveLength(4);
  state().undo();
  expect(state().toml).toBe(`${doc.toml}# abc`);
  expect(state().tags).toBe(tags);
  state().undo();
  expect(state().tags).toBeNull();
});

test("no-op edits preserve redo and do not create history or revision changes", () => {
  state().setTags(tags);
  state().undo();
  const before = state();
  state().setToml(doc.toml);
  state().setFieldImage({ ...image, align: { p0: [0, 0], p1: [16, 8] } });
  state().setTags(null);
  expect(state().past).toHaveLength(0);
  expect(state().future).toBe(before.future);
  expect(state().revision).toBe(before.revision);
  state().redo();
  expect(state().tags).toBe(tags);
  state().setTags({ ...tags, points: tags.points.map((point) => ({ ...point })) });
  expect(state().past).toHaveLength(1);
});

test("new edits after undo discard the abandoned redo branch", () => {
  state().setFieldImage(null);
  state().undo();
  state().setTags(tags);
  expect(state().future).toHaveLength(0);
});

test("one backdrop gesture keeps one undo step and shares the image data", () => {
  const gestureId = state().beginGesture();
  for (let index = 1; index <= 100; index++) {
    state().setFieldImage({ ...image, align: { p0: [index, 0], p1: [16 + index, 8] } });
  }
  state().endGesture(gestureId);
  expect(state().past).toHaveLength(1);
  expect(state().past[0].fieldImage).toBe(image);
  const moved = state().fieldImage;
  state().undo();
  expect(state().fieldImage).toBe(image);
  state().redo();
  expect(state().fieldImage).toBe(moved);
});

test("a gesture with no net change keeps redo and adds no undo step", () => {
  state().setTags(tags);
  state().undo();
  const future = state().future;
  const gestureId = state().beginGesture();
  state().setFieldImage(null);
  state().setFieldImage(image);
  state().endGesture(gestureId);
  expect(state().past).toHaveLength(0);
  expect(state().future).toBe(future);
});

test("undo finishes the active gesture and ignores its late completion", () => {
  const gestureId = state().beginGesture();
  state().setFieldImage(null);
  state().undo();
  expect(state().fieldImage).toBe(image);
  expect(state().gestureId).toBeNull();
  const nextGesture = state().beginGesture();
  state().endGesture(gestureId);
  expect(state().gestureId).toBe(nextGesture);
  state().endGesture(nextGesture);
});

test("history is bounded across discrete document edits", () => {
  for (let index = 1; index <= 120; index++) state().editDocument({ toml: `${doc.toml}# ${index}` });
  expect(state().past).toHaveLength(80);
  for (let index = 0; index < 80; index++) state().undo();
  expect(state().toml).toBe(`${doc.toml}# 40`);
});

test("parsing does not create history and stale results cannot cross undo", () => {
  const before = token();
  state().setDerived(parsed, doc.toml, before);
  expect(state().past).toHaveLength(0);
  const changed = `${doc.toml}# change`;
  state().setToml(changed);
  const inFlight = token();
  state().undo();
  state().setDerived({ ...parsed, length: 99 }, changed, inFlight);
  state().setParseError("invalid length at line 2", inFlight);
  state().setDerived({ ...parsed, length: 88 }, doc.toml, before);
  expect(state().derived).toBe(parsed);
  expect(state().derivedToml).toBe(doc.toml);
  expect(state().parseError).toBeNull();
  expect(state().future).toHaveLength(1);
});

test("image gestures do not invalidate a parse of unchanged TOML", () => {
  const before = token();
  state().setFieldImage(null);
  state().setDerived(parsed, doc.toml, before);
  expect(state().derived).toBe(parsed);
  expect(state().past).toHaveLength(1);
});

test("loading another document clears history and rejects previous-document results", () => {
  const before = token();
  state().setTags(tags);
  state().load({ ...doc, id: "other" });
  state().setDerived(parsed, doc.toml, before);
  state().setParseError("invalid length at line 2", before);
  expect(state().past).toHaveLength(0);
  expect(state().future).toHaveLength(0);
  expect(state().derived).toBeNull();
  expect(state().parseError).toBeNull();
});

test("a repeated load of the same document also rejects an earlier parse generation", () => {
  const before = token();
  state().load(doc);
  state().setDerived(parsed, doc.toml, before);
  expect(state().derived).toBeNull();
});

test("restoration revisions distinguish load and history actions from authored edits", () => {
  const loaded = state().restoreRevision;
  state().setToml(`${doc.toml}# edit`);
  state().setFieldImage(null);
  expect(state().restoreRevision).toBe(loaded);
  state().undo();
  expect(state().restoreRevision).toBe(loaded + 1);
  state().redo();
  expect(state().restoreRevision).toBe(loaded + 2);
  state().load(doc);
  expect(state().restoreRevision).toBe(loaded + 3);
});

test("a metadata image belongs to its TOML edit and is restored by redo", () => {
  const nextToml = `${doc.toml}# new image reference`;
  state().setToml(nextToml);
  const imageToken = { id: state().id, revision: state().revision };
  const nextImage = { ...image, dataUrl: "/linked-field.png" };
  state().applyMetadataImage(nextImage, imageToken);
  expect(state().past).toHaveLength(1);
  state().undo();
  expect(state().toml).toBe(doc.toml);
  expect(state().fieldImage).toBe(image);
  state().redo();
  expect(state().toml).toBe(nextToml);
  expect(state().fieldImage).toBe(nextImage);
});

test("initial metadata images add no history and stale image loads cannot overwrite undo", () => {
  const initialToken = { id: state().id, revision: state().revision };
  const linkedImage = { ...image, dataUrl: "/linked-field.png" };
  state().applyMetadataImage(linkedImage, initialToken);
  expect(state().past).toHaveLength(0);
  state().setFieldImage(null);
  const removingToken = { id: state().id, revision: state().revision };
  state().undo();
  state().applyMetadataImage({ ...image, dataUrl: "/late.png" }, removingToken);
  expect(state().fieldImage).toBe(linkedImage);
  expect(state().future).toHaveLength(1);
});

test("nested edit gestures record one combined operation", () => {
  const gesture = state().beginGesture();
  state().setTags(tags);
  expect(state().beginGesture()).toBe(gesture);
  state().setFieldImage(null);
  state().endGesture(gesture);
  expect(state().gestureId).toBe(gesture);
  state().endGesture(gesture);
  expect(state().past).toHaveLength(1);
  state().undo();
  expect(state().fieldImage).toBe(image);
  expect(state().tags).toBeNull();
});

test("parse results for replaced text are ignored even without an explicit token", () => {
  state().setToml(`${doc.toml}# changed`);
  state().setDerived(parsed, doc.toml);
  expect(state().derived).toBeNull();
  expect(state().past).toHaveLength(1);
});

test("saving an undone document persists every restored field without recording a change", () => {
  state().editDocument({ toml: `${doc.toml}# edit`, fieldImage: null, tags });
  state().undo();
  const before = state().future;
  state().save();
  const saved = usePackStore.getState().packs[doc.id];
  expect(saved).toMatchObject({ toml: doc.toml, fieldImage: image, tags: null });
  expect(state().future).toBe(before);
});
