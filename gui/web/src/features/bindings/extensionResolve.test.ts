import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { describe, it, expect } from "vitest";
import {
  buildEffectMap, legExtensions, plannedLegExtensions, resolveSegmentExtensions, runLegExtensions, unionMax, type EffectMap, type RunEffectCommand,
} from "./extensionResolve";
import { repoRoot } from "../../test/paths";
import type { Waypoint } from "../paths/pathEditorStore";
import type { NamedCommand, NamedRobotExtension } from "../robot/robotStore";

const F = { frontM: 0.2, backM: 0, leftM: 0, rightM: 0 };
const B = { frontM: 0, backM: 0.3, leftM: 0, rightM: 0 };
const exts: NamedRobotExtension[] = [{ id: "ext-F", name: "Front", extension: F }];

const cmds: NamedCommand[] = [
  { id: "1", name: "intake.deploy", effect: { kind: "set", target: { ref: "ext-F" } } },
  { id: "2", name: "intake.retract", effect: { kind: "clear" } },
  { id: "3", name: "intake.run", effect: { kind: "transient", target: { ref: "ext-F" } } },
  { id: "4", name: "shoot", effect: { kind: "none" } },
  { id: "5", name: "deploy.back", effect: { kind: "set", target: { inline: B } } },
];
const map: EffectMap = buildEffectMap(cmds, exts);

const wp = (events?: Waypoint["events"], extra?: Partial<Waypoint>): Waypoint =>
  ({ x: 0, y: 0, heading: "any", events, ...extra });
const ev = (name: string, phase: "before" | "during" | "after" | "at") =>
  ({ id: name + phase, name, phase });

describe("buildEffectMap", () => {
  it("dereferences a named target and keeps an inline one", () => {
    expect(map.get("intake.deploy")).toEqual({ kind: "set", ext: F });
    expect(map.get("deploy.back")).toEqual({ kind: "set", ext: B });
    expect(map.get("intake.retract")).toEqual({ kind: "clear", ext: null });
    expect(map.get("shoot")).toBeUndefined(); // "none" carries no footprint effect
  });

  it("keys effects by the path event name, not the command ID", () => {
    const commands: NamedCommand[] = [
      { id: "cmd-123", name: "deploy", effect: { kind: "set", target: { ref: "ext-F" } } },
      { id: "other", name: "cmd-123", effect: { kind: "clear" } },
    ];
    const pathEffects = buildEffectMap(commands, exts);
    expect(pathEffects.get("cmd-123")).toEqual({ kind: "clear", ext: null });
    expect(pathEffects.get("deploy")).toEqual({ kind: "set", ext: F });
    expect(pathEffects.get("other")).toBeUndefined();
  });
});

describe("resolveSegmentExtensions", () => {
  it("dimensions without a saved mode remain a sticky assignment, while explicit auto uses commands", () => {
    const waypoints = [wp(), wp(undefined, { extension: F }), wp(), wp(undefined, { extensionMode: "none" }),
      wp(undefined, { extensionMode: "auto", extension: F })];
    expect(resolveSegmentExtensions(waypoints, map)).toEqual([null, F, F, null, null]);
  });

  it("a during-set persists across later auto segments until cleared", () => {
    const wps = [
      wp(),                                            // start
      wp([ev("intake.deploy", "during")]),             // seg1 -> F, sticky F
      wp(),                                            // seg2 auto -> F
      wp([ev("intake.retract", "before")]),            // seg3 -> none, sticky none
      wp([ev("intake.run", "during")]),                // seg4 transient -> F, reverts
      wp(),                                            // seg5 auto -> none
    ];
    const out = resolveSegmentExtensions(wps, map);
    expect(out[1]).toEqual(F);
    expect(out[2]).toEqual(F);
    expect(out[3]).toBeNull();
    expect(out[4]).toEqual(F);
    expect(out[5]).toBeNull();
  });

  it("unions overlapping extensions active in one segment (safe envelope)", () => {
    const wps = [wp(), wp([ev("intake.deploy", "during"), ev("deploy.back", "during")])];
    const out = resolveSegmentExtensions(wps, map);
    expect(out[1]).toEqual({ frontM: 0.2, backM: 0.3, leftM: 0, rightM: 0 });
  });

  it("a manual override seeds the sticky state for later auto segments", () => {
    const wps = [
      wp(),
      wp(undefined, { extensionMode: "custom", extension: B }),  // seg1 override -> B, sticky B
      wp(),                                                       // seg2 auto -> B
      wp(undefined, { extensionMode: "none" }),                  // seg3 none -> null, sticky null
      wp(),                                                       // seg4 auto -> null
    ];
    const out = resolveSegmentExtensions(wps, map);
    expect(out[1]).toEqual(B);
    expect(out[2]).toEqual(B);
    expect(out[3]).toBeNull();
    expect(out[4]).toBeNull();
  });

  it("an after-phase set affects the next segment, not this one", () => {
    const wps = [wp(), wp([ev("intake.deploy", "after")]), wp()];
    const out = resolveSegmentExtensions(wps, map);
    expect(out[1]).toBeNull();   // deploy runs after seg1's drive
    expect(out[2]).toEqual(F);   // seg2 carries it
  });

  it("with an empty effect map only the inherit/none/custom modes decide", () => {
    const empty: EffectMap = new Map();
    const wps = [
      wp(),
      wp(undefined, { extensionMode: "custom", extension: F }),
      wp(undefined, { extensionMode: "auto" }),
      wp(undefined, { extensionMode: "none" }),
    ];
    const out = resolveSegmentExtensions(wps, empty);
    expect(out[1]).toEqual(F);
    expect(out[2]).toEqual(F);
    expect(out[3]).toBeNull();
  });
});

describe("unionMax", () => {
  it("unionMax(null, null) is null", () => {
    expect(unionMax(null, null)).toBeNull();
  });
  it("null is the identity", () => {
    expect(unionMax(null, F)).toEqual(F);
    expect(unionMax(F, null)).toEqual(F);
  });
  it("takes the per-direction max of two footprints", () => {
    expect(unionMax(F, B)).toEqual({ frontM: 0.2, backM: 0.3, leftM: 0, rightM: 0 });
  });
});

describe("resolveSegmentExtensions: during-clear case", () => {
  it("a during-phase clear keeps the start-of-drive extension for that segment, then clears sticky", () => {
    // seg1: during intake.deploy -> F, sticky becomes F
    // seg2: during intake.retract (clear) -> footprint = F (sticky at entry), then sticky cleared
    // seg3: auto -> null (sticky is now null)
    const wps = [
      wp(),
      wp([ev("intake.deploy", "during")]),   // seg1 -> F, sticky F
      wp([ev("intake.retract", "during")]),  // seg2 -> F (sticky at start), then sticky cleared
      wp(),                                   // seg3 auto -> null
    ];
    const out = resolveSegmentExtensions(wps, map);
    expect(out[1]).toEqual(F);   // seg1: deploy during -> F
    expect(out[2]).toEqual(F);   // seg2: sticky was F entering, clear happens after planning footprint
    expect(out[3]).toBeNull();   // seg3: sticky was cleared by during-retract
  });
});

describe("resolveSegmentExtensions: before-set case", () => {
  it("a before-phase set makes that segment's footprint F (starting from null sticky)", () => {
    // seg1 only has a before-phase intake.deploy (set F); sticky starts null
    const wps = [
      wp(),
      wp([ev("intake.deploy", "before")]),  // seg1: before-set -> sticky becomes F before drive
    ];
    const out = resolveSegmentExtensions(wps, map);
    expect(out[1]).toEqual(F);
  });
});

// the persist step processes during/at first, then after, in two passes, matching the libraries.
// when markers are listed out of chronological order (after listed before during), the result still
// follows that two-pass ordering: during wins over an earlier-listed after.
describe("resolveSegmentExtensions: persist ordering", () => {
  it("during-set X then after-set Y carries Y into next segment even when after is listed before during", () => {
    // markers listed: after(Y=B) before during(X=F), i.e. out of chronological order.
    // library: during pass first -> sticky = F; after pass -> sticky = B.
    // next segment should carry B (Y), not F (X).
    const Y = { frontM: 0, backM: 0.3, leftM: 0, rightM: 0 }; // B
    const localCmds = [
      { id: "1", name: "deploy.front", effect: { kind: "set" as const, target: { inline: { frontM: 0.2, backM: 0, leftM: 0, rightM: 0 } } } },
      { id: "2", name: "deploy.back", effect: { kind: "set" as const, target: { inline: Y } } },
    ];
    const localMap = buildEffectMap(localCmds, []);
    const wps = [
      wp(),
      // after marker listed ahead of the during marker in the array
      wp([ev("deploy.back", "after"), ev("deploy.front", "during")]),
      wp(), // seg2 should carry Y (after-set of deploy.back = B), not X (during-set of deploy.front = F)
    ];
    const out = resolveSegmentExtensions(wps, localMap);
    // seg1 footprint: during deploy.front -> F (sticky was null entering), no union from after
    expect(out[1]).toEqual({ frontM: 0.2, backM: 0, leftM: 0, rightM: 0 });
    // seg2 sticky: during pass sets F, then after pass sets B -> B wins
    expect(out[2]).toEqual(Y);
  });
});

// A before-phase or after-phase transient command is a footprint no-op.
describe("resolveSegmentExtensions: transient phase rules", () => {
  it("a before-phase transient command contributes nothing to the segment footprint and does not persist", () => {
    // transient before = no footprint effect and no sticky change
    const wps = [
      wp(),
      wp([ev("intake.run", "before")]),  // transient before -> no-op
      wp(),
    ];
    const out = resolveSegmentExtensions(wps, map);
    expect(out[1]).toBeNull(); // no footprint (transient before is not included in planning footprint)
    expect(out[2]).toBeNull(); // does not persist to next segment
  });

  it("an after-phase transient command contributes nothing to the segment footprint and does not persist", () => {
    // transient after = no footprint effect for this segment and no sticky change
    const wps = [
      wp(),
      wp([ev("intake.run", "after")]),  // transient after -> no-op for footprint and sticky
      wp(),
    ];
    const out = resolveSegmentExtensions(wps, map);
    expect(out[1]).toBeNull(); // transient after: no footprint contribution to this segment
    expect(out[2]).toBeNull(); // does not persist
  });
});

describe("legExtensions", () => {
  it("reads an extension of zero on every side as none, as generated code writes it", () => {
    const zero = { frontM: 0, backM: 0, leftM: 0, rightM: 0 };
    const waypoints = [wp(), wp(undefined, { extensionMode: "custom", extension: zero }), wp(), wp([ev("intake.deploy", "during")])];
    expect(resolveSegmentExtensions(waypoints, map)).toEqual([null, zero, zero, F]);
    expect(legExtensions(waypoints, map)).toEqual([null, null, null, F]);
  });
});

/**
 * the libraries' merged-occurrence conformance cases: a run's own commands
 * merged into a path's legs, and the footprint each leg is planned with.
 */
describe("runLegExtensions: tests/fixtures/planning/mergedOccurrences.json", () => {
  type FixtureLeg = { runBefore?: string[]; runAfter?: string[]; run?: { command: string; from?: number }[] };
  type Scope = FixtureLeg;
  const fixture = JSON.parse(readFileSync(resolve(repoRoot, "tests/fixtures/planning/mergedOccurrences.json"), "utf8")) as {
    extensions: Record<string, [number, number, number, number]>;
    commands: Record<string, "none" | { set?: string; whileRunning?: string; clear?: true }>;
    cases: { name: string; legs: FixtureLeg[]; run: { whole?: Scope; legs?: Record<string, Scope> };
      expected: { segments: { extension: [number, number, number, number] | null }[]; connectorExtension?: [number, number, number, number] | null } }[];
  };
  const spec = ([frontM, backM, leftM, rightM]: [number, number, number, number]) => ({ frontM, backM, leftM, rightM });
  const effects: EffectMap = new Map();
  for (const [name, effect] of Object.entries(fixture.commands)) {
    if (effect === "none") continue;
    if (effect.set) effects.set(name, { kind: "set", ext: spec(fixture.extensions[effect.set]) });
    else if (effect.whileRunning) effects.set(name, { kind: "transient", ext: spec(fixture.extensions[effect.whileRunning]) });
    else effects.set(name, { kind: "clear", ext: null });
  }
  const phases = (scope: Scope, leg: number | null): RunEffectCommand[] => [
    ...(scope.runBefore ?? []).map((name) => ({ name, phase: "before" as const, leg })),
    ...(scope.run ?? []).map((entry) => ({ name: entry.command, phase: entry.from != null ? "during" as const : "at" as const, leg })),
    ...(scope.runAfter ?? []).map((name) => ({ name, phase: "after" as const, leg })),
  ];
  const waypointsOf = (legs: readonly FixtureLeg[]): Waypoint[] => [wp(), ...legs.map((leg) => wp(phases(leg, null)
    .map((command, index) => ({ id: `e${index}`, name: command.name, phase: command.phase }))))];

  for (const c of fixture.cases) {
    it(`${c.name}: each leg's footprint`, () => {
      const run = [...phases(c.run.whole ?? {}, null),
        ...Object.entries(c.run.legs ?? {}).flatMap(([leg, scope]) => phases(scope, Number(leg)))];
      const out = runLegExtensions(waypointsOf(c.legs), effects, run).slice(1);
      expect(out).toEqual(c.expected.segments.map((segment) => segment.extension ? spec(segment.extension) : null));
    });
    if (c.expected.connectorExtension !== undefined) {
      it(`${c.name}: the connecting drive's footprint`, () => {
        // the drive to the path's start is one leg that runs the whole run's commands.
        const out = runLegExtensions(waypointsOf([{}]), effects, phases(c.run.whole ?? {}, null));
        expect(out[1]).toEqual(c.expected.connectorExtension ? spec(c.expected.connectorExtension) : null);
      });
    }
  }
});

describe("runLegExtensions", () => {
  it("keeps a leg's written extension over what the run's commands leave", () => {
    const waypoints = [wp(), wp(undefined, { extensionMode: "custom", extension: B }), wp(undefined, { extensionMode: "none" })];
    const run: RunEffectCommand[] = [{ name: "intake.deploy", phase: "during", leg: null }];
    expect(runLegExtensions(waypoints, map, run)).toEqual([null, B, F]);
  });

  it("plans the path as the robot does without a command that changes the footprint", () => {
    const waypoints = [wp(), wp([ev("intake.deploy", "during")]), wp(undefined, { extensionMode: "none" }), wp()];
    const run: RunEffectCommand[] = [{ name: "shoot", phase: "during", leg: null }, { name: "intake.deploy", phase: "during", leg: 9 }];
    expect(runLegExtensions(waypoints, map, run)).toEqual(plannedLegExtensions(waypoints, map));
  });

  it("carries a leg's set into the legs after it until a clear", () => {
    const waypoints = [wp(), wp(), wp(), wp()];
    const run: RunEffectCommand[] = [
      { name: "intake.deploy", phase: "after", leg: 1 }, { name: "intake.retract", phase: "before", leg: 3 },
    ];
    expect(runLegExtensions(waypoints, map, run)).toEqual([null, null, F, null]);
  });
});

describe("plannedLegExtensions", () => {
  it("is the written extensions for a path with no leg set to none or to zero", () => {
    const waypoints = [wp(), wp([ev("intake.deploy", "during")]), wp(), wp([ev("intake.retract", "before")]), wp(undefined, { extension: B })];
    expect(plannedLegExtensions(waypoints, map)).toEqual(legExtensions(waypoints, map));
  });

  it("keeps a command's footprint on a leg set to none, as robot code plans it, while the code still writes none", () => {
    // leg 1 deploys; leg 2 is set to none, and leg 3 runs the intake during.
    const waypoints = [wp(), wp([ev("intake.deploy", "during")]), wp(undefined, { extensionMode: "none" }),
      wp([ev("intake.run", "during")], { extensionMode: "none" })];
    expect(legExtensions(waypoints, map)).toEqual([null, F, null, null]);
    expect(plannedLegExtensions(waypoints, map)).toEqual([null, F, F, F]);
  });

  it("walks a written leg's own commands for the legs after it, as the libraries do", () => {
    // the custom leg writes B and its deploy runs anyway; a leg left at zero after it takes the deploy.
    const zero = { frontM: 0, backM: 0, leftM: 0, rightM: 0 };
    const waypoints = [wp(), wp([ev("intake.deploy", "during")], { extensionMode: "custom", extension: B }),
      wp(undefined, { extensionMode: "custom", extension: zero })];
    expect(legExtensions(waypoints, map)).toEqual([null, B, null]);
    expect(plannedLegExtensions(waypoints, map)).toEqual([null, B, F]);
  });
});
