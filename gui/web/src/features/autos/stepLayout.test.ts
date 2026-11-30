// the step canvas's offsets are editor data: they move with the auto through
// the store, its undo history, saving, the workspace file and the code, and
// never change the code itself.
import { beforeEach, describe, expect, it } from "vitest";
import { useAutoEditorStore } from "./autoEditorStore";
import { migrateAuto, useProjectStore, type AutoProject } from "../../workspace/projectStore";
import { authoredRegion, emitDocumentCode } from "../../code/emit";
import { parseAutoCode } from "../../code/lowerSetlist";
import { AUTOS, AUTO_LOOKUP, COMMANDS, EVERYTHING_AUTO, PATHS } from "../../code/testFixtures";
import type { CodeLang } from "../../code/types";

const LANGS: readonly CodeLang[] = ["java", "python", "cpp"];
const store = () => useAutoEditorStore.getState();
const order = (auto: AutoProject) => auto.root.children.map((child) => child.id);
const code = (auto: AutoProject, lang: CodeLang) => {
  const result = emitDocumentCode("auto", auto, lang, { auto: AUTO_LOOKUP });
  if (!result.ok) throw new Error(JSON.stringify(result.issues));
  return result;
};

beforeEach(() => {
  localStorage.clear();
  useProjectStore.setState({ ...useProjectStore.getInitialState(), paths: structuredClone(PATHS), autos: structuredClone(AUTOS), hydrated: true }, true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  store().loadAuto(EVERYTHING_AUTO.id);
});

describe("the step canvas's offsets", () => {
  it("move a step only on the canvas, as one undo step that leaves the code's revision alone", () => {
    const revision = store().semanticRevision;
    expect(store().moveStep("n-3", null, { "n-3": { x: 16, y: 96 } })).toBe(true);
    expect(store().auto!.stepLayout).toEqual({ "n-3": { x: 16, y: 96 } });
    expect(store().semanticRevision).toBe(revision);
    expect(order(store().auto!)).toEqual(order(EVERYTHING_AUTO));
    store().undo();
    expect(store().auto!.stepLayout).toBeUndefined();
    store().redo();
    expect(store().auto!.stepLayout).toEqual({ "n-3": { x: 16, y: 96 } });
    expect(store().setStepLayout(undefined)).toBe(true);
    expect(store().auto!.stepLayout).toBeUndefined();
  });

  it("move a step to another place in the order and its offsets with it, as one undo step", () => {
    expect(store().moveStep("n-4", { kind: "group", groupId: "n-root", index: 0 }, { "n-1": { x: 8, y: 8 } })).toBe(true);
    expect(order(store().auto!).slice(0, 2)).toEqual(["n-4", "n-1"]);
    expect(store().auto!.stepLayout).toEqual({ "n-1": { x: 8, y: 8 } });
    store().undo();
    expect(order(store().auto!)).toEqual(order(EVERYTHING_AUTO));
    expect(store().auto!.stepLayout).toBeUndefined();
    // into a group, and out of it to run after the group.
    expect(store().moveStep("n-3", { kind: "group", groupId: "n-5", index: 2 })).toBe(true);
    const group = store().auto!.root.children.find((child) => child.id === "n-5");
    expect(group?.kind === "group" && group.children.map((child) => child.id)).toEqual(["n-5a", "n-5b", "n-3"]);
    expect(store().moveStep("n-5b", { kind: "group", groupId: "n-root", index: 4 })).toBe(true);
    expect(order(store().auto!).slice(2, 6)).toEqual(["n-4", "n-5", "n-5b", "n-6"]);
  });

  it("add a step where a connector says", () => {
    const id = store().placeStep({ kind: "wait", id: "new", seconds: 2 }, { kind: "group", groupId: "n-root", index: 1 });
    expect(id).toBe("new");
    expect(order(store().auto!).slice(0, 3)).toEqual(["n-1", "new", "n-2"]);
    expect(store().placeStep({ kind: "wait", id: "deep", seconds: 2 }, { kind: "group", groupId: "n-7b", index: 0 })).toBe("deep");
  });

  it("drop the offsets of a deleted step", () => {
    store().moveStep("n-3", null, { "n-3": { x: 16, y: 0 }, "n-4": { x: 0, y: 32 } });
    store().removeNodeAt("n-3");
    expect(store().auto!.stepLayout).toEqual({ "n-4": { x: 0, y: 32 } });
  });

  it.each(LANGS)("never change the %s code, and survive saving, the workspace file and an edit in the code", (lang) => {
    store().moveStep("n-2", { kind: "group", groupId: "n-root", index: 0 }, { "n-2": { x: 0, y: 64 }, "n-5a": { x: 24, y: 0 }, start: { x: -16, y: 0 } });
    store().save();
    const saved = useProjectStore.getState().autos[EVERYTHING_AUTO.id];
    expect(saved.stepLayout).toEqual({ "n-2": { x: 0, y: 64 }, "n-5a": { x: 24, y: 0 }, start: { x: -16, y: 0 } });
    // the code is the same with the offsets as without them.
    const { stepLayout: _offsets, ...plain } = saved;
    const emitted = code(saved, lang);
    expect(emitted.full).toBe(code(plain as AutoProject, lang).full);
    expect(emitted.full).not.toMatch(/stepLayout|"x":/);
    // reopened from the workspace file: the order and the offsets come back.
    const reopened = migrateAuto(JSON.parse(JSON.stringify(saved)));
    expect(order(reopened)).toEqual(order(saved));
    expect(reopened.stepLayout).toEqual(saved.stepLayout);
    // an edit in the code keeps the offsets of the steps it keeps.
    const text = authoredRegion(emitted.regions).text;
    const edited = text.replace("0.25", "0.75");
    expect(edited).not.toBe(text);
    const parsed = parseAutoCode(edited, lang, { current: reopened, paths: PATHS, autos: AUTOS, commands: COMMANDS });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (!parsed.ok) return;
    expect(order(parsed.doc)).toEqual(order(saved));
    expect(parsed.doc.stepLayout).toEqual(saved.stepLayout);
    store().replaceAuto(parsed.doc);
    expect(store().auto!.stepLayout).toEqual(saved.stepLayout);
    expect(code(store().auto!, lang).full).not.toBe(emitted.full);
  });

  it("are left behind by a copy of the auto, whose steps take new ids", () => {
    store().moveStep("n-3", null, { "n-3": { x: 16, y: 0 } });
    store().save();
    const copy = useProjectStore.getState().duplicateAuto(EVERYTHING_AUTO.id)!;
    expect(copy.stepLayout).toBeUndefined();
  });

  it("an auto saved without them opens with none", () => {
    expect(migrateAuto(JSON.parse(JSON.stringify(EVERYTHING_AUTO))).stepLayout).toBeUndefined();
    expect(migrateAuto({ ...EVERYTHING_AUTO, stepLayout: { "n-1": { x: 8, y: 0 }, gone: { x: 8, y: 0 } } }).stepLayout).toEqual({ "n-1": { x: 8, y: 0 } });
  });
});
