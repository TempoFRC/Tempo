import { useSettingsStore } from "../settings/settingsStore";
import { beforeEach, describe, expect, test, vi } from "vitest";
import { parseChord, pressesOf } from "./chord";
import { COMMANDS, COMMAND_BY_ID } from "./commands";
import {
  KEYBINDS_KEY, bindingsOf, chordProblem, commandFor, commandIn, conflictsWith, findConflicts, keptTogether, readOverrides, useKeybindStore,
} from "./keybindStore";

const chord = (text: string) => parseChord(text)!;
const press = (key: string, init: KeyboardEventInit = {}) => new KeyboardEvent("keydown", { key, ...init });
const stored = () => JSON.parse(localStorage.getItem(KEYBINDS_KEY)!);

beforeEach(() => {
  localStorage.clear();
  useKeybindStore.setState(useKeybindStore.getInitialState(), true);
});

describe("the registry", () => {
  test("every default chord parses, ids are unique, and Escape defaults are the fixed primaries", () => {
    expect(new Set(COMMANDS.map((command) => command.id)).size).toBe(COMMANDS.length);
    for (const command of COMMANDS) {
      expect(command.defaults.length).toBeLessThanOrEqual(2);
      for (const text of command.defaults) expect(parseChord(text), `${command.id} ${text}`).not.toBeNull();
      expect(command.defaults[0] === "Escape", command.id).toBe(!!command.fixedPrimary);
    }
  });

  test("no two default chords collide where their commands meet", () => {
    expect(findConflicts({})).toEqual([]);
  });

  test("every default chord runs its own command in each handler that hears it", () => {
    for (const command of COMMANDS) {
      for (const binding of bindingsOf(command, {})) {
        for (const press of pressesOf(binding.chord)) {
          for (const scope of command.scopes) expect(commandIn(press, scope), `${command.id} ${binding.slot} in ${scope}`).toBe(command.id);
        }
      }
    }
  });
});

describe("binding", () => {
  test("a recorded chord replaces the default in its slot and survives a reload", async () => {
    useKeybindStore.getState().setChord("undo", 0, chord("Ctrl+u"));
    expect(bindingsOf(COMMAND_BY_ID.get("undo")!, useKeybindStore.getState().overrides).map((b) => [b.slot, b.custom]))
      .toEqual([[0, true]]);
    expect(stored()).toEqual({ version: 1, bindings: { undo: { 0: "Ctrl+u" } } });
    useKeybindStore.setState(useKeybindStore.getInitialState(), true);
    await useKeybindStore.getState().hydrate();
    expect(commandFor(press("u", { ctrlKey: true }), ["undo"])).toBe("undo");
    expect(commandFor(press("z", { ctrlKey: true }), ["undo"])).toBeNull();
  });

  test("a second chord adds to the default, and clearing a slot leaves it empty", () => {
    useKeybindStore.getState().setChord("paths.copy", 1, chord("Alt+c"));
    expect(commandFor(press("c", { ctrlKey: true }), ["paths.copy"])).toBe("paths.copy");
    expect(commandFor(press("c", { code: "KeyC", altKey: true }), ["paths.copy"])).toBe("paths.copy");
    useKeybindStore.getState().setChord("paths.copy", 0, null);
    expect(commandFor(press("c", { ctrlKey: true }), ["paths.copy"])).toBeNull();
    expect(stored().bindings["paths.copy"]).toEqual({ 0: null, 1: "Alt+c" });
  });

  test("recording the default chord again drops the override, so its tolerated modifiers come back", () => {
    const store = useKeybindStore.getState();
    store.setChord("undo", 0, chord("Ctrl+u"));
    expect(commandFor(press("z", { ctrlKey: true, altKey: true }), [{ id: "undo", tolerate: ["alt"] }])).toBeNull();
    store.setChord("undo", 0, chord("Mod+z"));
    expect(useKeybindStore.getState().overrides).toEqual({});
    expect(commandFor(press("z", { ctrlKey: true, altKey: true }), [{ id: "undo", tolerate: ["alt"] }])).toBe("undo");
  });

  test.each([["Ctrl+z"], ["Meta+z"]])("recording %s on Undo is its default, with Cmd, Ctrl and Alt still working", (text) => {
    useKeybindStore.getState().setChord("undo", 0, chord("Ctrl+u"));
    useKeybindStore.getState().setChord("undo", 0, chord(text));
    expect(useKeybindStore.getState().overrides).toEqual({});
    for (const init of [{ ctrlKey: true }, { metaKey: true }, { ctrlKey: true, altKey: true }]) {
      expect(commandIn(press("z", { code: "KeyZ", ...init }), "paths")).toBe("undo");
    }
  });

  test("a recorded chord matches only as recorded", () => {
    useKeybindStore.getState().setChord("paths.delete", 0, chord("x"));
    const candidates = [{ id: "paths.delete", tolerate: ["ctrl", "alt", "shift", "meta"] as const }];
    expect(commandFor(press("x"), candidates)).toBe("paths.delete");
    expect(commandFor(press("X", { shiftKey: true }), candidates)).toBeNull();
    // the second default still takes its tolerated modifiers.
    expect(commandFor(press("Backspace", { metaKey: true }), candidates)).toBe("paths.delete");
  });

  test("an Escape primary cannot change", () => {
    useKeybindStore.getState().setChord("paths.deselect", 0, chord("d"));
    useKeybindStore.getState().setChord("paths.deselect", 0, null);
    expect(useKeybindStore.getState().overrides).toEqual({});
    useKeybindStore.getState().setChord("paths.deselect", 1, chord("d"));
    expect(commandFor(press("d"), ["paths.deselect"])).toBe("paths.deselect");
    expect(commandFor(press("Escape"), ["paths.deselect"])).toBe("paths.deselect");
  });

  test("reset puts one command back and reset all puts every known command back", () => {
    const store = useKeybindStore.getState();
    store.setChord("undo", 0, chord("Ctrl+u"));
    store.setChord("redo", 1, null);
    useKeybindStore.setState({ overrides: { ...useKeybindStore.getState().overrides, "later.command": { 0: "Ctrl+k" } } });
    store.reset("undo");
    expect(Object.keys(useKeybindStore.getState().overrides).sort()).toEqual(["later.command", "redo"]);
    store.resetAll();
    expect(useKeybindStore.getState().overrides).toEqual({ "later.command": { 0: "Ctrl+k" } });
    expect(stored().bindings).toEqual({ "later.command": { 0: "Ctrl+k" } });
  });
});

describe("the saved file", () => {
  test("keeps what this build can read and drops the rest", () => {
    expect(readOverrides({ version: 1, bindings: {
      undo: { 0: "Ctrl+u", 1: null }, redo: { 0: "Hyper+q" }, "later.command": { 1: "Alt+k" }, bad: "Ctrl+x", empty: {},
    } })).toEqual({ undo: { 0: "Ctrl+u", 1: null }, "later.command": { 1: "Alt+k" } });
  });

  test("drops a saved chord its command refuses, which keeps its default", () => {
    expect(readOverrides({ version: 1, bindings: {
      "paths.delete": { 0: "Tab", 1: "x" }, "code.comment": { 0: "a" }, undo: { 0: "Mod+c" }, "paths.deselect": { 0: "q", 1: "Escape" },
    } })).toEqual({ "paths.delete": { 1: "x" } });
  });

  test("a file from a newer format is left as it is: its bindings are not used and changes are not saved over it", async () => {
    const newer = JSON.stringify({ version: 2, bindings: { undo: { 0: "Ctrl+u" } }, layers: [] });
    localStorage.setItem(KEYBINDS_KEY, newer);
    await useKeybindStore.getState().hydrate();
    expect(useKeybindStore.getState()).toMatchObject({ newerFile: true, overrides: {} });
    useKeybindStore.getState().setChord("paths.copy", 1, chord("Alt+c"));
    expect(commandFor(press("c", { code: "KeyC", altKey: true }), ["paths.copy"])).toBe("paths.copy");
    expect(localStorage.getItem(KEYBINDS_KEY)).toBe(newer);
  });

  test.each([null, undefined, 3, "x", [], { version: 2, bindings: { undo: { 0: "Ctrl+u" } } }, { version: 1 }, { version: 1, bindings: [] }])("%j reads as no overrides", (value) => {
    expect(readOverrides(value)).toEqual({});
  });

  test("hydrate reads a desktop file before browser storage", async () => {
    vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn(async (cmd: string) => cmd === "read_file"
      ? JSON.stringify({ version: 1, bindings: { undo: { 0: "Ctrl+u" } } }) : undefined) } });
    try {
      await useKeybindStore.getState().hydrate();
      expect(useKeybindStore.getState()).toMatchObject({ hydrated: true, overrides: { undo: { 0: "Ctrl+u" } } });
    } finally { vi.unstubAllGlobals(); }
  });
});

describe("conflicts", () => {
  test("a list row and its page share keys out of the box, and a shared chord counts once the user sets one", () => {
    expect(findConflicts({})).toEqual([]);
    const found = conflictsWith("paths.nudgeUp", 1, chord("Ctrl+ArrowUp"), {});
    expect(found.map((c) => [c.command.id, c.exclusive])).toEqual([["pathList.previous", false], ["pathList.moveUp", false]]);
  });

  test("the sidebar toggles meet every editor page's commands", () => {
    expect(conflictsWith("paths.copy", 1, chord("Mod+b"), {}).map((c) => [c.command.id, c.exclusive])).toEqual([["global.toggleList", true]]);
    expect(conflictsWith("paths.delete", 1, chord("Mod+Alt+b"), {}).map((c) => [c.command.id, c.exclusive])).toEqual([["global.toggleProperties", true]]);
    // the Waypoints page has no sidebar toggles.
    expect(conflictsWith("waypoints.delete", 1, chord("Mod+Alt+b"), {})).toEqual([]);
    expect(conflictsWith("stepList.duplicate", 0, chord("Mod+b"), {}).map((c) => [c.command.id, c.exclusive])).toEqual([["global.toggleList", false]]);
  });

  const ids = (list: { id: string; other: { id: string } }[]) => list.map((c) => [c.id, c.other.id]).sort();

  test("a chord two commands of one page share is a conflict on both, and only one of them can run", () => {
    useKeybindStore.getState().setChord("paths.copy", 1, chord("Delete"));
    const conflicts = findConflicts(useKeybindStore.getState().overrides);
    expect(ids(conflicts)).toEqual([["paths.copy", "paths.delete"], ["paths.delete", "paths.copy"]]);
    expect(conflicts.every((c) => c.exclusive)).toBe(true);
  });

  test("Ctrl-or-Cmd meets Ctrl and Cmd", () => {
    useKeybindStore.getState().setChord("paths.paste", 1, chord("Meta+c"));
    expect(ids(findConflicts(useKeybindStore.getState().overrides))).toEqual([["paths.copy", "paths.paste"], ["paths.paste", "paths.copy"]]);
  });

  test("a chord shared by commands on different pages is not a conflict", () => {
    useKeybindStore.getState().setChord("autos.delete", 1, chord("Mod+c"));
    useKeybindStore.getState().setChord("waypoints.delete", 1, chord("Mod+c"));
    expect(findConflicts(useKeybindStore.getState().overrides)).toEqual([]);
  });

  test("a recorded chord beats a default that only tolerates it, so it is no conflict and it runs", () => {
    // Undo takes Ctrl+Alt+Z and Redo Ctrl+Shift+Y out of the box.
    useKeybindStore.getState().setChord("paths.paste", 0, chord("Ctrl+Alt+z"));
    useKeybindStore.getState().setChord("autos.delete", 1, chord("Ctrl+Shift+y"));
    const overrides = useKeybindStore.getState().overrides;
    expect(findConflicts(overrides)).toEqual([]);
    expect(commandIn(press("z", { code: "KeyZ", ctrlKey: true, altKey: true }), "paths")).toBe("paths.paste");
    expect(commandIn(press("Y", { code: "KeyY", ctrlKey: true, shiftKey: true }), "autos")).toBe("autos.delete");
    // Undo keeps its own chord, and Redo its Ctrl+Shift+Y on the Paths page.
    expect(commandIn(press("z", { ctrlKey: true }), "paths")).toBe("undo");
    expect(commandIn(press("Y", { ctrlKey: true, shiftKey: true }), "paths")).toBe("redo");
  });

  test("the field meets the pages that show it, and both keep working", () => {
    const found = conflictsWith("field.zoomIn", 1, chord("ArrowUp"), {});
    expect(found.map((c) => [c.command.id, c.exclusive])).toEqual([["paths.nudgeUp", false], ["waypoints.nudgeUp", false]]);
  });

  test("Undo and Redo meet the page commands they share a listener with, and Comment lines in the game pack editor", () => {
    expect(conflictsWith("autos.delete", 1, chord("Mod+z"), {}).map((c) => [c.command.id, c.slots, c.exclusive])).toEqual([["undo", [0], true]]);
    expect(conflictsWith("code.comment", 0, chord("Ctrl+u"), { undo: { 0: "Ctrl+u" } }).map((c) => c.command.id)).toEqual(["undo"]);
    expect(conflictsWith("waypoints.delete", 1, chord("Mod+z"), {}).map((c) => [c.command.id, c.slots, c.exclusive])).toEqual([["undo", [0], true]]);
  });

  test("the fixed Escape of each Deselect is never a conflict", () => {
    expect(conflictsWith("field.leavePan", 1, chord("q"), {})).toEqual([]);
    expect(findConflicts({ "field.leavePan": { 1: "q" } })).toEqual([]);
  });
});

describe("what can be bound", () => {
  const undo = COMMAND_BY_ID.get("undo")!, deleteStep = COMMAND_BY_ID.get("autos.delete")!;

  test.each(["Escape", "Shift+Escape", "Ctrl+Escape", "Tab", "Shift+Tab", "Enter", "Space", "Shift+Space", "Shift+Enter"])("%s never", (text) => {
    expect(chordProblem(deleteStep, chord(text))).not.toBeNull();
  });

  test.each(["x", "Shift+x", "Ctrl+Shift+x", "Alt+Ctrl+s", "Ctrl+Enter", "Alt+Space", "F2", "Delete"])("%s on a page command", (text) => {
    expect(chordProblem(deleteStep, chord(text))).toBeNull();
  });

  test("Enter and Space can be bound on a list row, where they press no button", () => {
    const next = COMMAND_BY_ID.get("stepList.next")!, walk = COMMAND_BY_ID.get("pathList.next")!;
    for (const text of ["Enter", "Space", "Shift+Space"]) {
      expect(chordProblem(next, chord(text)), text).toBeNull();
      expect(chordProblem(walk, chord(text)), text).toBeNull();
    }
    expect(chordProblem(next, chord("Escape"))).not.toBeNull();
    expect(chordProblem(next, chord("Tab"))).not.toBeNull();
  });

  test("Comment lines leaves the code editor's own keys alone", () => {
    const comment = COMMAND_BY_ID.get("code.comment")!;
    for (const text of ["Mod+z", "Mod+y", "Mod+Shift+z", "Ctrl+c", "Meta+v", "Mod+x", "Mod+a", "Mod+ArrowLeft", "Mod+Shift+End", "Ctrl+Backspace"]) {
      expect(chordProblem(comment, chord(text)), text).toMatch(/own editing/);
    }
    expect(chordProblem(comment, chord("Mod+Shift+k"))).toBeNull();
    expect(chordProblem(comment, chord("Meta+Alt+c"))).toBeNull();
  });

  test("Undo and Redo leave cut, copy, paste, select all and the cursor keys alone", () => {
    for (const text of ["Mod+c", "Mod+v", "Mod+x", "Mod+a", "Ctrl+ArrowUp", "Mod+Home"]) expect(chordProblem(undo, chord(text)), text).toMatch(/own editing/);
    expect(chordProblem(undo, chord("Mod+Shift+z"))).toBeNull();
  });

  test("a command that runs in text needs Ctrl or Cmd, without Ctrl+Alt", () => {
    expect(chordProblem(undo, chord("u"))).toMatch(/Ctrl or Cmd/);
    expect(chordProblem(undo, chord("Alt+u"))).toMatch(/Ctrl or Cmd/);
    expect(chordProblem(undo, chord("Ctrl+Alt+u"))).toMatch(/types characters/);
    expect(chordProblem(undo, chord("Meta+Alt+u"))).toBeNull();
    expect(chordProblem(undo, chord("Ctrl+Shift+u"))).toBeNull();
  });
});

describe("layouts that move letters", () => {
  // Colemak-DH and Workman type "v" on the key a US keyboard has B on.
  const colemakV = (init: KeyboardEventInit = {}) => press("v", { code: "KeyB", ctrlKey: true, ...init });

  test("a press whose character is a command's chord beats a chord matched only by the key's place", () => {
    expect(commandIn(colemakV(), "paths")).toBe("paths.paste");
    // with Alt it is Show or hide properties' own chord by place, and only a tolerated Alt for Paste.
    expect(commandIn(colemakV({ altKey: true }), "paths")).toBe("global.toggleProperties");
  });

  test("where no command takes the character, the place still toggles the list", () => {
    expect(commandIn(colemakV(), "autos")).toBe("global.toggleList");
    expect(commandIn(press("b", { code: "KeyB", ctrlKey: true }), "paths")).toBe("global.toggleList");
  });
});

describe("how stacked handlers keep a shared key", () => {
  const clashes = (id: string, slot: 0 | 1, text: string) => conflictsWith(id, slot, chord(text), {});
  const describeFor = (id: string, slot: 0 | 1, text: string) => keptTogether(COMMAND_BY_ID.get(id)!, clashes(id, slot, text));

  test("names the list, grip or field that takes the key while focused", () => {
    expect(describeFor("paths.nudgeUp", 1, "Meta+ArrowUp"))
      .toBe("A focused waypoint row runs Select previous waypoint, and a focused reorder grip runs Move waypoint up; Nudge up 0.05 m runs everywhere else.");
    expect(describeFor("autos.delete", 1, "Alt+ArrowUp"))
      .toBe("A focused step row runs Move step up, and Delete step runs everywhere else.");
    expect(describeFor("field.zoomIn", 1, "Mod+c"))
      .toBe("The focused field runs Zoom in, and Copy waypoints runs everywhere else.");
  });

  test("says Leave pan takes its key from anywhere while the field pans", () => {
    expect(describeFor("field.leavePan", 1, "Delete"))
      .toBe("While the field pans, Leave pan takes the key wherever focus is, and Delete selection, Delete step and Delete waypoint run the rest of the time.");
  });

  test("is empty for two commands of one handler", () => {
    expect(describeFor("paths.copy", 1, "Delete")).toBe("");
  });

  test("says it once and lists every command under the one on top", () => {
    expect(clashes("field.fit", 1, "Delete")).toHaveLength(3);
    expect(describeFor("field.fit", 1, "Delete"))
      .toBe("The focused field runs Fit field or route, and Delete selection, Delete step and Delete waypoint run everywhere else.");
  });

  test("lists each handler on top of a page command in one sentence", () => {
    expect(describeFor("global.toggleList", 1, "Alt+ArrowUp"))
      .toBe("A focused waypoint row runs Select previous waypoint, a focused reorder grip runs Move waypoint up, and a focused step row runs Move step up; Show or hide the list runs everywhere else.");
  });
});

beforeEach(() => useSettingsStore.setState({ units: "m" }));
