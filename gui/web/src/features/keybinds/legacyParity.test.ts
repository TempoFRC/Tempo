// with the default chords, every handler that asks the keybind registry picks
// the same action for every key press as a fixed key test would. Each
// `legacy` function below is that key test, run over every key here with
// every combination of modifiers.
import { beforeEach, describe, expect, test } from "vitest";
import { useKeybindStore } from "./keybindStore";
import { cancelsDrag, commandIn } from "./keybindStore";
import { historyCommand } from "../../app/editorDocuments";
import { pathCommand } from "../paths/pathDocument";
import { arrowTarget, listMove } from "../paths/WaypointList";
import { panelShortcut } from "../../app/editorPanels";
import { autoCommand } from "../autos/autoDocument";
import { poseCommand } from "../poses/PosesScreen";
import { fieldCommand, leavesPan } from "../../canvas/view/useFieldView";
import { packHistoryCommand } from "../packs/PackCreator";

beforeEach(() => useKeybindStore.setState({ overrides: {} }));

/** [key, code] pairs: every key a handler reads, its shifted and CapsLock forms, and keys none of them take. */
const KEYS: [string, string][] = [
  ["z", "KeyZ"], ["Z", "KeyZ"], ["y", "KeyY"], ["Y", "KeyY"], ["c", "KeyC"], ["C", "KeyC"], ["v", "KeyV"], ["V", "KeyV"],
  ["x", "KeyX"], ["a", "KeyA"], ["Escape", "Escape"], ["Delete", "Delete"], ["Backspace", "Backspace"],
  ["ArrowLeft", "ArrowLeft"], ["ArrowRight", "ArrowRight"], ["ArrowUp", "ArrowUp"], ["ArrowDown", "ArrowDown"],
  ["+", "Equal"], ["=", "Equal"], ["+", "BracketRight"], ["-", "Minus"], ["_", "Minus"], ["0", "Digit0"], [")", "Digit0"],
  ["/", "Slash"], ["?", "Slash"], ["/", "Digit7"], ["-", "Slash"], ["#", "Backslash"],
  ["Enter", "Enter"], [" ", "Space"], ["Tab", "Tab"], ["F2", "F2"], ["Home", "Home"], ["End", "End"], ["1", "Digit1"],
  ["Control", "ControlLeft"], ["Shift", "ShiftLeft"], ["Ω", "KeyZ"], ["Dead", "Quote"],
  ["Dead", "Slash"], ["Process", "Slash"], ["Unidentified", "Slash"], ["Dead", "KeyE"],
  ["d", "KeyD"], ["D", "KeyD"], ["∂", "KeyD"], ["b", "KeyB"], ["B", "KeyB"], ["x", "KeyB"], ["b", "KeyN"], ["∫", "KeyB"],
  ["ArrowUp", "ArrowUp"], ["PageUp", "PageUp"],
];

const MODIFIERS = Array.from({ length: 16 }, (_, bits) => ({
  ctrlKey: (bits & 1) !== 0, altKey: (bits & 2) !== 0, shiftKey: (bits & 4) !== 0, metaKey: (bits & 8) !== 0,
}));

const PRESSES = KEYS.flatMap(([key, code]) => MODIFIERS.map((mods) => new KeyboardEvent("keydown", { key, code, ...mods })));
const name = (e: KeyboardEvent) => `${[e.ctrlKey && "Ctrl", e.altKey && "Alt", e.shiftKey && "Shift", e.metaKey && "Meta"].filter(Boolean).join("+")}${e.ctrlKey || e.altKey || e.shiftKey || e.metaKey ? "+" : ""}${e.key}(${e.code})`;

function compare(legacy: (e: KeyboardEvent) => string | null, current: (e: KeyboardEvent) => string | null) {
  const differ = PRESSES.filter((e) => legacy(e) !== current(e)).map((e) => `${name(e)}: ${legacy(e)} -> ${current(e)}`);
  expect(differ).toEqual([]);
  // the matrix reaches every action the handler has.
  return new Set(PRESSES.map(legacy));
}

const NUDGE_KEYS: Record<string, string> = { ArrowLeft: "Left", ArrowRight: "Right", ArrowUp: "Up", ArrowDown: "Down" };

// master's step list handler, as the command each press ran.
function legacyStepRow(event: KeyboardEvent): string | null {
  if (event.altKey && (event.key === "ArrowUp" || event.key === "ArrowDown")) return event.key === "ArrowUp" ? "stepList.moveUp" : "stepList.moveDown";
  if ((event.ctrlKey || event.metaKey) && !event.altKey && (event.key === "d" || event.key === "D")) return "stepList.duplicate";
  if (event.altKey || event.ctrlKey || event.metaKey) return null;
  switch (event.key) {
    case "ArrowDown": return "stepList.next";
    case "ArrowUp": return "stepList.previous";
    case "Home": return "stepList.first";
    case "End": return "stepList.last";
    case "ArrowRight": return "stepList.into";
    case "ArrowLeft": return "stepList.out";
    case "Enter": case "F2": return "stepList.edit";
    case " ": return "stepList.select";
    default: return null;
  }
}

describe("default chords act on exactly the presses the fixed key tests take", () => {
  test("the sidebar toggles, on the path and auto editors", () => {
    const legacy = (event: KeyboardEvent) => {
      if (!(event.ctrlKey || event.metaKey) || event.shiftKey || event.code !== "KeyB") return null;
      return event.altKey ? "inspector" : "outline";
    };
    for (const scope of ["paths", "autos"] as const) {
      expect(compare(legacy, (e) => panelShortcut(e, scope))).toEqual(new Set([null, "outline", "inspector"]));
    }
  });

  test("no sidebar toggle on the Waypoints page", () => {
    expect(panelShortcut(new KeyboardEvent("keydown", { key: "b", code: "KeyB", ctrlKey: true }), "waypoints")).toBeNull();
    expect(panelShortcut(new KeyboardEvent("keydown", { key: "b", code: "KeyB", ctrlKey: true, altKey: true }), "waypoints")).toBeNull();
  });

  test("the step list", () => {
    expect(compare(legacyStepRow, (e) => commandIn(e, "stepRows")).size).toBe(12);
  });

  test("the waypoint list's rows", () => {
    const legacy = (e: KeyboardEvent) => {
      const next = arrowTarget(e.key, 5, 10);
      return next == null ? null : `${e.key}${e.shiftKey ? " extend" : ""}`;
    };
    const current = (e: KeyboardEvent) => { const move = listMove(commandIn(e, "pathRows")); return move ? `${move.key}${move.extend ? " extend" : ""}` : null; };
    expect(compare(legacy, current).size).toBe(9);
  });

  test("the waypoint list's reorder grip", () => {
    const legacy = (e: KeyboardEvent) => e.key === "ArrowUp" ? "pathList.moveUp" : e.key === "ArrowDown" ? "pathList.moveDown" : null;
    compare(legacy, (e) => commandIn(e, "pathGrip"));
  });

  test("the page commands never answer a sidebar toggle's keys", () => {
    for (const e of PRESSES) {
      if (panelShortcut(e, "paths") === null) continue;
      expect([historyCommand(e, "path"), historyCommand(e, "auto"), pathCommand(e), autoCommand(e), poseCommand(e)], name(e)).toEqual([null, null, null, null, null]);
    }
  });

  test.each(["path", "auto"] as const)("undo and redo in the %s editor", (kind) => {
    const legacy = (e: KeyboardEvent) => {
      const mod = e.metaKey || e.ctrlKey;
      const undoKey = e.key === "z" || e.key === "Z", redoKey = e.key === "y" || e.key === "Y";
      if (!(mod && (undoKey || redoKey))) return null;
      return redoKey || e.shiftKey ? "redo" : "undo";
    };
    expect(compare(legacy, (e) => historyCommand(e, kind))).toEqual(new Set([null, "undo", "redo"]));
  });

  test("the Paths commands", () => {
    const legacy = (e: KeyboardEvent) => {
      const mod = e.metaKey || e.ctrlKey;
      if (mod && (e.key === "c" || e.key === "C")) return "paths.copy";
      if (e.key === "Escape") return "paths.deselect";
      if (mod && (e.key === "v" || e.key === "V")) return "paths.paste";
      // the Select and Waypoint tools, on their letters alone.
      if (!mod && !e.altKey && !e.shiftKey && (e.key === "v" || e.key === "V")) return "paths.toolSelect";
      if (!mod && !e.altKey && !e.shiftKey && (e.key === "w" || e.key === "W")) return "paths.toolWaypoint";
      if (e.key === "Delete" || e.key === "Backspace") return "paths.delete";
      const way = NUDGE_KEYS[e.key];
      return way ? `paths.nudge${way}${e.shiftKey ? "Far" : ""}` : null;
    };
    expect(compare(legacy, pathCommand).size).toBe(14);
  });

  test("the Autos commands", () => {
    const legacy = (e: KeyboardEvent) => e.key === "Escape" ? "autos.deselect" : e.key === "Delete" || e.key === "Backspace" ? "autos.delete" : null;
    expect(compare(legacy, autoCommand)).toEqual(new Set([null, "autos.deselect", "autos.delete"]));
  });

  test("the Waypoints commands", () => {
    const legacy = (e: KeyboardEvent) => {
      if (e.altKey || e.ctrlKey || e.metaKey) return null;
      if (e.key === "Escape") return "waypoints.deselect";
      if (e.key === "Delete" || e.key === "Backspace") return "waypoints.delete";
      const way = NUDGE_KEYS[e.key];
      return way ? `waypoints.nudge${way}${e.shiftKey ? "Far" : ""}` : null;
    };
    expect(compare(legacy, poseCommand).size).toBe(11);
  });

  test("zoom, fit and pan on the focused field", () => {
    const legacy = (e: KeyboardEvent) => {
      if (e.ctrlKey || e.metaKey || e.altKey) return null;
      if (e.key === "+" || e.key === "=") return "field.zoomIn";
      if (e.key === "-") return "field.zoomOut";
      if (e.key === "0") return "field.fit";
      if (e.key === " " && !e.shiftKey) return "field.pan";
      return null;
    };
    // Leave pan mode goes on to the pan Escape, as every other key does.
    const current = (e: KeyboardEvent) => { const command = fieldCommand(e); return command === "field.leavePan" ? null : command; };
    expect(compare(legacy, current)).toEqual(new Set([null, "field.zoomIn", "field.zoomOut", "field.fit", "field.pan"]));
  });

  test("leaving pan mode", () => {
    compare((e) => e.key === "Escape" ? "leave" : null, (e) => leavesPan(e) ? "leave" : null);
  });

  test("cancelling a rotation drag on the Waypoints field", () => {
    compare((e) => e.key === "Escape" || ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === "z") ? "cancel" : null,
      (e) => cancelsDrag(e) ? "cancel" : null);
  });

  test("cancelling a waypoint, rotation or target drag on a path's field", () => {
    const legacy = (e: KeyboardEvent) => {
      const key = e.key.toLowerCase();
      return e.key !== "Escape" && !((e.ctrlKey || e.metaKey) && (key === "z" || key === "y")) ? null : "cancel";
    };
    compare(legacy, (e) => cancelsDrag(e, true) ? "cancel" : null);
  });

  test("commenting lines in a code editor", () => {
    const legacy = (e: KeyboardEvent) => (e.ctrlKey || e.metaKey) && !e.altKey && (e.key === "/" || (e.code === "Slash" && !e.shiftKey)) ? "code.comment" : null;
    expect(compare(legacy, (e) => commandIn(e, "code") === "code.comment" ? "code.comment" : null)).toEqual(new Set([null, "code.comment"]));
  });

  test("undo and redo in the game pack editor", () => {
    const legacy = (e: KeyboardEvent) => {
      if (e.altKey || !(e.ctrlKey || e.metaKey)) return null;
      const key = e.key.toLowerCase();
      if (key !== "z" && key !== "y") return null;
      return key === "y" || e.shiftKey ? "redo" : "undo";
    };
    expect(compare(legacy, packHistoryCommand)).toEqual(new Set([null, "undo", "redo"]));
  });
});
