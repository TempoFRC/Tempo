import { beforeEach, describe, expect, it } from "vitest";
import { addCodeToLibrary } from "./codeOnlySteps";
import { commandEstimates, stepEstimate } from "./stepEstimate";
import { buildTimeline } from "./playbackTimeline";
import { renderHook } from "@testing-library/react";
import { useBindingUses } from "../bindings/BindingLibrary";
import { useAutoEditorStore } from "./autoEditorStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { EMPTY_WORKSPACE_BINDINGS } from "../bindings/bindingsModel";
import { useProjectStore, type AutoProject } from "../../workspace/projectStore";
import { addFoundToLibrary, undoLibraryAdd } from "../bindings/foundInCode";
import { useCodeActivity } from "../robotCode/codeActivity";
import { codeOnlyOf, stepCommandId, type SetlistNode } from "./tree";

const auto = (id: string, children: SetlistNode[]): AutoProject => ({
  id, name: id, createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true, semanticRevision: 0,
  root: { kind: "group", id: `${id}-root`, type: "sequence", children },
});
const spin = (id: string): SetlistNode => ({ kind: "command", id, commandId: "", code: { lang: "java", text: "spinUp" } });

beforeEach(() => {
  localStorage.clear();
  useBindingsStore.setState({ bindings: structuredClone(EMPTY_WORKSPACE_BINDINGS) });
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useProjectStore.setState({ paths: {}, autos: { open: auto("open", [spin("a")]), other: auto("other", [spin("b"), { kind: "wait", id: "w", seconds: 1 }]) } });
  useAutoEditorStore.getState().loadAuto("open");
});

describe("Add {name} to Library", () => {
  const library = () => useBindingsStore.getState().bindings.commands;
  const runs = (node: SetlistNode) => node.kind === "command" ? stepCommandId(node, library()) : "";

  it("adds a command whose Java code name is the field, logged like any command found in Tempo's code, which every step running it then runs", () => {
    useCodeActivity.setState({ entries: [] });
    const id = addCodeToLibrary({ lang: "java", text: "spinUp" });
    expect(library().find((entry) => entry.id === id)).toMatchObject({ label: "spinUp", codeRefs: { java: "spinUp" } });
    expect(runs(useProjectStore.getState().autos.other.root.children[0])).toBe(id);
    expect(codeOnlyOf(useProjectStore.getState().autos.open.root.children[0], library())).toBeNull();
    const entry = useCodeActivity.getState().entries[0];
    expect(entry).toMatchObject({ title: "Added a command to Library", actions: ["undo-library"], library: [id] });
    expect(entry.detail).toContain("spinUp (used in Tempo's autos)");
    // Undo takes the command out, and the steps are code only again, as they were stored.
    undoLibraryAdd(entry.library!);
    expect(library()).toEqual([]);
    expect(codeOnlyOf(useProjectStore.getState().autos.other.root.children[0], library())).toEqual({ lang: "java", text: "spinUp" });
  });

  it("uses a command Library already names by that code", () => {
    useBindingsStore.getState().setBindings({ commands: [{ id: "cmd-spin", label: "Spin up", effect: { kind: "none" }, driveOwnership: "none",
      codeRefs: { java: "spinUp", python: "spin_up", cpp: "makeSpinUp" } }] });
    expect(addCodeToLibrary({ lang: "java", text: "spinUp" })).toBe("cmd-spin");
    expect(library()).toHaveLength(1);
  });

  it("refuses when a command with that label names other code", () => {
    useBindingsStore.getState().setBindings({ commands: [{ id: "cmd-spin", label: "spinUp", effect: { kind: "none" }, driveOwnership: "none",
      codeRefs: { java: "spinUpCommand", python: "", cpp: "" } }] });
    expect(() => addCodeToLibrary({ lang: "java", text: "spinUp" })).toThrow(/Library can't take spinUp/);
  });

  it("is the same command Library's Found list or auto-add makes", () => {
    addFoundToLibrary([{ kind: "command", name: "spinUp", where: "RobotContainer", spotted: true }], "java", true);
    expect(runs(useProjectStore.getState().autos.other.root.children[0])).toBe(library()[0].id);
  });
});

describe("a code-only step Library names", () => {
  it("takes that command's Preview estimate and counts as one of its uses", () => {
    const id = addCodeToLibrary({ lang: "java", text: "spinUp" });
    useBindingsStore.getState().setBindings((current) => ({ ...current, commands: current.commands.map((entry) => ({ ...entry, previewEstimateS: 2 })) }));
    const estimates = commandEstimates(useBindingsStore.getState().bindings.commands);
    expect(stepEstimate(undefined, "", estimates, { lang: "java", text: "spinUp" })).toBe(2);
    expect(stepEstimate(undefined, "", estimates, { lang: "java", text: "feed" })).toBeUndefined();
    const { result } = renderHook(() => useBindingUses(id));
    expect(result.current.map((use) => use.id).sort()).toEqual(["open", "other"]);
  });
});

describe("playing a code-only step", () => {
  it("plays as the Library command naming its code, and as no command without one", () => {
    const step = { kind: "command" as const, id: "c", name: "", estDurationS: 1, code: { lang: "java" as const, text: "spinUp" } };
    const look = { plan: () => undefined, autoRoot: () => undefined };
    expect(buildTimeline(step, { ...look, codeCommand: () => "cmd-spin" }).commands.map((entry) => entry.command)).toEqual([{ id: "cmd-spin" }]);
    expect(buildTimeline(step, { ...look, codeCommand: () => undefined }).commands).toEqual([]);
  });
});
