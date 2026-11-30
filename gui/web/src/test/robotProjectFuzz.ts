// seeded projects for the robot-project build test: paths, and autos made of
// drives, waits, commands, every group kind, checks on a sensor and on match
// time, nested autos, commands run during a drive, and drives to a target, on
// the auto and as a group's member.
import type { AutoProject, PathProject } from "../workspace/projectStore";
import type { WorkspaceBindings } from "../features/bindings/bindingsModel";
import type { SetlistNode } from "../features/autos/tree";

function random(seed: number) {
  let state = seed >>> 0;
  return () => {
    state = (state + 0x6d2b79f5) >>> 0;
    let t = state;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export const FUZZ_BINDINGS: WorkspaceBindings = { version: 1,
  commands: [
    { id: "intake", label: "Intake", codeRefs: { java: "intake", python: "intake", cpp: "MakeIntake" }, effect: { kind: "none" }, driveOwnership: "none" },
    { id: "shoot", label: "Shoot", codeRefs: { java: "shoot()", python: "shoot()", cpp: "MakeShoot" }, effect: { kind: "none" }, driveOwnership: "none" },
  ] as WorkspaceBindings["commands"],
  sensors: [
    { id: "note", label: "Has note", codeRefs: { java: "hasNote", python: "has_note", cpp: "HasNote" } },
    { id: "ready", label: "Ready", codeRefs: { java: "isReady()", python: "is_ready", cpp: "IsReady" } },
  ],
};

const NAMES = ["Score Preload", "Pickup 2", "Center line", "Back out", "Amp run", "Source sweep"];

export function fuzzProject(seed: number): { paths: Record<string, PathProject>; autos: Record<string, AutoProject> } {
  const next = random(seed);
  const pick = <T,>(items: readonly T[]) => items[Math.floor(next() * items.length)];
  const round = (value: number) => Math.round(value * 100) / 100;
  let ids = 0;
  const id = (prefix: string) => `${prefix}-${seed}-${ids++}`;
  const paths: Record<string, PathProject> = {};
  for (let p = 0, count = 1 + Math.floor(next() * 3); p < count; p++) {
    const pathId = id("path");
    const waypoints = Array.from({ length: 2 + Math.floor(next() * 3) }, (_, index) => ({
      id: id("wp"), x: round(1 + next() * 14), y: round(1 + next() * 6),
      heading: index === 0 || next() < 0.4 ? { fixedRad: round(next() * 6 - 3) } : "any" as const,
    }));
    paths[pathId] = { id: pathId, name: `${NAMES[p % NAMES.length]} ${seed}`, createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069,
      maxV: 3, maxA: 4, maxC: 5, waypoints };
  }
  const pathIds = Object.keys(paths);
  const command = (): SetlistNode => ({ kind: "command", id: id("cmd"), commandId: pick(["intake", "shoot"]) });
  const wait = (): SetlistNode => ({ kind: "wait", id: id("wait"), seconds: round(0.1 + next() * 2) });
  const drive = (): SetlistNode => ({ kind: "composer", id: id("drive"), composerId: pick(pathIds),
    ...(next() < 0.4 ? { commands: [{ id: id("run"), phase: "during" as const, commandId: pick(["intake", "shoot"]) }] } : {}) });
  const leaf = () => pick([command, wait, drive])();
  const autos: Record<string, AutoProject> = {};
  for (let a = 0, count = 1 + Math.floor(next() * 3); a < count; a++) {
    const earlier = Object.keys(autos);
    const children: SetlistNode[] = [drive()];
    for (let s = 0, steps = 1 + Math.floor(next() * 5); s < steps; s++) {
      const kind = pick(["drive", "wait", "command", "group", "check", "nested"]);
      if (kind === "drive") children.push(drive());
      else if (kind === "wait") children.push(wait());
      else if (kind === "command") children.push(command());
      else if (kind === "group") {
        children.push({ kind: "group", id: id("group"), type: pick(["parallel", "race", "deadline", "sequence"] as const),
          children: Array.from({ length: 2 + Math.floor(next() * 2) }, leaf) });
      } else if (kind === "check") {
        children.push({ kind: "check", id: id("check"),
          condition: next() < 0.5 ? { kind: "sensor", sensorId: pick(["note", "ready"]) } : { kind: "matchTime", seconds: round(1 + next() * 13) },
          yes: pick([command, drive])() as never, no: next() < 0.5 ? command() as never : null });
      } else if (earlier.length) children.push({ kind: "setlist", id: id("nested"), setlistId: pick(earlier) });
      else children.push(wait());
    }
    // a drive to a target ends each auto, as a pose or a point by turns, and the first auto leads a
    // group with one that has a bias and a command, so every form of `to(...)` and `Step.to(...)` is built.
    children.push({ kind: "to", id: id("to"), x: 2 + a, y: 2 + seed % 4, ...(a % 2 === 0 ? { headingRad: 0.5 } : {}),
      ...(seed % 2 === 0 ? { commands: [{ id: id("run"), phase: "at" as const, leg: "target", commandId: "intake", at: { kind: "progress" as const, fraction: 0.5 } }] } : {}) });
    if (a === 0) {
      children.push({ kind: "group", id: id("group"), type: "deadline", children: [
        { kind: "to", id: id("to"), x: 4, y: 1 + seed % 5, bias: { dirRad: 0.5, reachM: 0.6 },
          commands: [{ id: id("run"), phase: "during" as const, commandId: "shoot" }] },
        { kind: "command", id: id("cmd"), commandId: "intake" },
      ] });
    }
    const autoId = id("auto");
    autos[autoId] = { id: autoId, name: `Auto ${seed} ${a}`, createdAt: 0, updatedAt: 0,
      root: { kind: "group", type: "sequence", id: id("root"), children } };
  }
  return { paths, autos };
}
