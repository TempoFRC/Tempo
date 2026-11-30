// autos that use none of the per-run commands, checks or `.sequence(...)`
// groups, whose exported source is pinned by hash in exportParity.test.ts.
// Each one exercises a way the emitter writes an auto: plain steps, every
// concurrent group with the named Setlists it mints, nested autos, a code
// name, the leg options of a featured path, and groups of one.
import type { AutoProject } from "../workspace/projectStore";
import { buildSensorLookup } from "../features/bindings/sensorLookup";
import { AUTOS, BACK_OUT_AUTO, COMMANDS, EVERYTHING_AUTO, PATHS } from "./testFixtures";
import type { AutoCodegenLookup } from "./autoIr";

const auto = (id: string, name: string, children: AutoProject["root"]["children"], extra: Partial<AutoProject> = {}): AutoProject => ({
  id, name, createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
  root: { kind: "group", id: `${id}-root`, type: "sequence", children }, ...extra,
});

export const PARITY_AUTOS: readonly AutoProject[] = [
  EVERYTHING_AUTO,
  BACK_OUT_AUTO,
  auto("plain", "Plain Steps", [
    { kind: "composer", id: "p1", composerId: "depot-run" },
    { kind: "command", id: "p2", commandId: "cmd-intake" },
    { kind: "wait", id: "p3", seconds: 0.75 },
    { kind: "composer", id: "p4", composerId: "collect-balls" },
    { kind: "command", id: "p5", commandId: "cmd-shoot", estDurationS: 2 },
  ]),
  auto("featured-run", "Featured Run", [
    { kind: "composer", id: "f1", composerId: "featured" },
    { kind: "group", id: "f2", type: "deadline", children: [
      { kind: "composer", id: "f2a", composerId: "back-out" },
      { kind: "command", id: "f2b", commandId: "cmd-intake" },
      { kind: "command", id: "f2c", commandId: "cmd-aim" },
    ] },
  ], { codeName: "featuredRunAuto" }),
  auto("mixed-group", "Mixed Group", [
    { kind: "group", id: "m1", type: "parallel", children: [
      { kind: "command", id: "m1a", commandId: "cmd-intake" },
      { kind: "composer", id: "m1b", composerId: "depot-run" },
      { kind: "command", id: "m1c", commandId: "cmd-shoot" },
      { kind: "command", id: "m1d", commandId: "cmd-aim" },
      { kind: "wait", id: "m1e", seconds: 0.3 },
    ] },
    { kind: "group", id: "m2", type: "sequence", children: [
      { kind: "command", id: "m2a", commandId: "cmd-aim" },
    ] },
    { kind: "group", id: "m3", type: "race", children: [
      { kind: "group", id: "m3a", type: "sequence", children: [
        { kind: "composer", id: "m3a1", composerId: "back-out" },
        { kind: "command", id: "m3a2", commandId: "cmd-shoot" },
      ] },
      { kind: "command", id: "m3b", commandId: "cmd-intake" },
    ] },
  ]),
  auto("nested-runner", "Nested Runner", [
    { kind: "setlist", id: "n1", setlistId: "everything" },
    { kind: "setlist", id: "n2", setlistId: "depot-sweep" },
  ]),
  auto("empty", "Empty Auto", []),
];

const AUTOS_BY_ID: Record<string, AutoProject> = { ...AUTOS, ...Object.fromEntries(PARITY_AUTOS.map((value) => [value.id, value])) };

export const PARITY_LOOKUP: AutoCodegenLookup = {
  composer: (id) => PATHS[id],
  setlist: (id) => AUTOS_BY_ID[id],
  namedCommands: COMMANDS,
  sensors: buildSensorLookup([{ id: "hopper", label: "Hopper full", codeRefs: { java: "hopperFull", python: "hopper_full", cpp: "hopperFull" } }]),
};
