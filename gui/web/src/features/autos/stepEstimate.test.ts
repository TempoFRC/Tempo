import { beforeEach, describe, expect, it } from "vitest";
import { useProjectStore, type AutoProject } from "../../workspace/projectStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { parseWorkspaceBindings, type WorkspaceBindings } from "../bindings/bindingsModel";
import { useSettingsStore } from "../settings/settingsStore";
import { workspaceRobotFiles } from "../robotCode/workspaceFiles";
import { fuzzProject, FUZZ_BINDINGS } from "../../test/robotProjectFuzz";
import { commandEstimates, stepEstimate } from "./stepEstimate";
import { durationOf, openEnded, type LaneLook } from "./timelineLanes";
import { buildTimeline } from "./playbackTimeline";
import { toLegacyAutoNode, type SetlistNode } from "./tree";

const COMMANDS = [{ ...FUZZ_BINDINGS.commands[0], previewEstimateS: 1.5 }, FUZZ_BINDINGS.commands[1]];

describe("a command's Preview estimate", () => {
  it("is the fallback for a Run step without its own estimate; the step's own wins", () => {
    const estimates = commandEstimates(COMMANDS);
    expect(stepEstimate(undefined, "intake", estimates)).toBe(1.5);
    expect(stepEstimate(0.4, "intake", estimates)).toBe(0.4);
    expect(stepEstimate(0, "intake", estimates)).toBe(0);
    expect(stepEstimate(undefined, "shoot", estimates)).toBeUndefined();
  });

  it("times the lanes and the playback of steps that have none", () => {
    const root: SetlistNode = { kind: "group", id: "root", type: "sequence", children: [
      { kind: "command", id: "a", commandId: "intake" }, { kind: "command", id: "b", commandId: "intake", estDurationS: 0.5 },
      { kind: "command", id: "c", commandId: "shoot" }] };
    const look: LaneLook = { pathDuration: () => undefined, autoRoot: () => undefined, commandEstimate: commandEstimates(COMMANDS) };
    expect(durationOf(root, look)).toBe(2);
    expect(openEnded(root.children[0], look)).toBe(false);
    expect(openEnded(root.children[2], look)).toBe(true);
    expect(durationOf(root, { ...look, commandEstimate: undefined })).toBe(0.5);
    const timeline = buildTimeline(toLegacyAutoNode(root), { plan: () => undefined, autoRoot: () => undefined, commandEstimate: commandEstimates(COMMANDS) });
    expect(timeline.commands.map((entry) => [entry.id, entry.startS, entry.endS])).toEqual([["a", 0, 1.5], ["b", 1.5, 2], ["c", 2, 2]]);
  });
});

describe("bindings saved with and without Preview estimates", () => {
  it("reads older bindings, which have none, unchanged", () => {
    const parsed = parseWorkspaceBindings(structuredClone(FUZZ_BINDINGS));
    expect(parsed.commands.every((command) => !("previewEstimateS" in command))).toBe(true);
    expect(parsed).toEqual(parseWorkspaceBindings(JSON.parse(JSON.stringify(FUZZ_BINDINGS))));
  });

  it("keeps an estimate through a save and refuses one that is not a time", () => {
    const parsed = parseWorkspaceBindings({ ...FUZZ_BINDINGS, commands: COMMANDS });
    expect(parsed.commands[0].previewEstimateS).toBe(1.5);
    expect(parseWorkspaceBindings(JSON.parse(JSON.stringify(parsed))).commands[0].previewEstimateS).toBe(1.5);
    for (const bad of [-1, "2", null]) {
      expect(() => parseWorkspaceBindings({ ...FUZZ_BINDINGS, commands: [{ ...COMMANDS[0], previewEstimateS: bad }] })).toThrow(/preview estimate/);
    }
  });
});

describe("generated code", () => {
  beforeEach(() => {
    useSettingsStore.setState({ codebaseDir: "", wpilibYear: "2026" });
  });

  /** every auto's Run steps without their own estimates. */
  const withoutStepEstimates = (autos: Record<string, AutoProject>) => {
    const strip = (node: SetlistNode): SetlistNode => {
      if (node.kind === "command") { const { estDurationS: _dropped, ...rest } = node; return rest; }
      if (node.kind === "group") return { ...node, children: node.children.map(strip) };
      if (node.kind === "check") return { ...node, yes: node.yes && strip(node.yes), no: node.no && strip(node.no) } as SetlistNode;
      return node;
    };
    return Object.fromEntries(Object.entries(autos).map(([id, auto]) => [id, { ...auto, root: strip(auto.root) as AutoProject["root"] }]));
  };

  it.each([1, 2, 3, 4, 5, 6])("is the same text with or without Preview estimates (seed %i)", (seed) => {
    const project = fuzzProject(seed);
    for (const lang of ["java", "python", "cpp"] as const) {
      useSettingsStore.setState({ defaultLang: lang });
      useProjectStore.setState(project);
      useBindingsStore.setState({ bindings: structuredClone(FUZZ_BINDINGS) });
      const before = workspaceRobotFiles().files.map((file) => [file.id, file.text]);
      // the autos file runs the commands whose estimates change below, when the seed's autos have any.
      if (JSON.stringify(project.autos).includes('"kind":"command"')) expect(before.find(([id]) => id === "autos")?.[1]).toMatch(lang === "cpp" ? /MakeIntake|MakeShoot/ : /intake|shoot\(\)/);
      const estimated: WorkspaceBindings = { ...FUZZ_BINDINGS, commands: FUZZ_BINDINGS.commands.map((command, index) => ({ ...command, previewEstimateS: 0.5 + index })) };
      useBindingsStore.setState({ bindings: estimated });
      useProjectStore.setState({ ...project, autos: withoutStepEstimates(project.autos) });
      expect(workspaceRobotFiles().files.map((file) => [file.id, file.text])).toEqual(before);
    }
  });
});
