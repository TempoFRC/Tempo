// An edit made in an auto's code replaces the stored value. For two autos that
// differ in one step or one run command, reading the second's code with the
// first as the current document gives an auto that writes the second's code
// again.
import { describe, expect, it } from "vitest";
import type { AutoProject, PathProject } from "../workspace/projectStore";
import type { RunCommand, SetlistNode } from "../features/autos/tree";
import { authoredRegion, emitDocumentCode } from "./emit";
import { parseAutoCode } from "./lowerSetlist";
import { AUTOS, COMMANDS, DEPOT_RUN, PATHS } from "./testFixtures";
import type { CodeLang } from "./types";

const LANGS: readonly CodeLang[] = ["java", "python", "cpp"];

const path: PathProject = { ...structuredClone(DEPOT_RUN), waypoints: DEPOT_RUN.waypoints.map((waypoint, index) => ({ ...waypoint, id: `wp-${index}` })) };
const paths: Record<string, PathProject> = { ...PATHS, [path.id]: path };
const lookup = { composer: (id: string) => paths[id], setlist: (id: string) => AUTOS[id], namedCommands: COMMANDS };

const drive = (commands?: RunCommand[]): SetlistNode => ({ kind: "composer", id: "n-d", composerId: path.id, ...(commands ? { commands } : {}) });
const auto = (children: SetlistNode[]): AutoProject => ({ id: "pa", name: "Pair Auto", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
  root: { kind: "group", id: "n-root", type: "sequence", children } });
const tail: SetlistNode[] = [{ kind: "wait", id: "n-w", seconds: 0.5 }, { kind: "command", id: "n-c", commandId: "cmd-intake" }];
const run = (phase: RunCommand["phase"], fields: Partial<RunCommand>): RunCommand => ({ id: `rc-${phase}`, phase, ...fields });
/** a Check side that waits: one step that is not a side on its own, so a sequence of it. */
const waits: SetlistNode = { kind: "group", id: "n-ws", type: "sequence", children: [{ kind: "wait", id: "n-w2", seconds: 1 }] };
const check = (seconds: number, yes: SetlistNode, no: SetlistNode | null): SetlistNode =>
  ({ kind: "check", id: "n-k", condition: { kind: "matchTime", seconds }, yes, no } as SetlistNode);

type Variant = readonly [name: string, doc: AutoProject];

const VARIANTS: Readonly<Record<string, readonly Variant[]>> = {
  "run commands": [
    ["none", auto([drive(), ...tail])],
    ["before the drive", auto([drive([run("before", { commandId: "cmd-intake" })]), ...tail])],
    ["another command before the drive", auto([drive([run("before", { commandId: "cmd-shoot" })]), ...tail])],
    ["after the drive", auto([drive([run("after", { commandId: "cmd-intake" })]), ...tail])],
    ["while driving", auto([drive([run("during", { commandId: "cmd-intake" })]), ...tail])],
    ["over a window", auto([drive([run("during", { commandId: "cmd-intake", from: 0.2, to: 0.7 })]), ...tail])],
    ["at a fraction", auto([drive([run("at", { commandId: "cmd-intake", at: { kind: "progress", fraction: 0.3 } })]), ...tail])],
    ["at another fraction", auto([drive([run("at", { commandId: "cmd-intake", at: { kind: "progress", fraction: 0.6 } })]), ...tail])],
    ["at a match time", auto([drive([run("at", { commandId: "cmd-intake", at: { kind: "matchTime", seconds: 4 } })]), ...tail])],
    ["an end condition", auto([drive([run("endWhen", { until: "hopperFull" })]), ...tail])],
    ["a give-up time", auto([drive([run("giveUpAfter", { seconds: 3 })]), ...tail])],
    ["another give-up time", auto([drive([run("giveUpAfter", { seconds: 4 })]), ...tail])],
    ["on failure", auto([drive([run("onFailure", { commandId: "cmd-shoot" })]), ...tail])],
    ["at a fraction of one leg", auto([drive([run("at", { leg: "wp-2", commandId: "cmd-intake", at: { kind: "progress", fraction: 0.5 } })]), ...tail])],
    ["before one leg", auto([drive([run("before", { leg: "wp-1", commandId: "cmd-intake" })]), ...tail])],
    ["before another leg", auto([drive([run("before", { leg: "wp-2", commandId: "cmd-intake" })]), ...tail])],
    ["two commands", auto([drive([run("before", { commandId: "cmd-intake" }), { ...run("after", { commandId: "cmd-shoot" }), id: "rc-x" }]), ...tail])],
  ],
  "steps": [
    ["a drive, a wait and a command", auto([drive(), ...tail])],
    ["a longer wait", auto([drive(), { kind: "wait", id: "n-w", seconds: 1 }, tail[1]])],
    ["another command", auto([drive(), tail[0], { kind: "command", id: "n-c", commandId: "cmd-shoot" }])],
    ["in parallel", auto([{ kind: "group", id: "n-g", type: "parallel", children: [drive(), ...tail] }])],
    ["as a race", auto([{ kind: "group", id: "n-g", type: "race", children: [drive(), ...tail] }])],
    ["as a deadline", auto([{ kind: "group", id: "n-g", type: "deadline", children: [drive(), ...tail] }])],
    ["a drive to a point", auto([{ kind: "to", id: "n-t", x: 3, y: 2, headingRad: 1 }, ...tail])],
    ["a drive to a point at any heading", auto([{ kind: "to", id: "n-t", x: 3, y: 2 }, ...tail])],
    ["a drive to another point", auto([{ kind: "to", id: "n-t", x: 4, y: 2, headingRad: 1 }, ...tail])],
    ["a drive to a point with a bias", auto([{ kind: "to", id: "n-t", x: 3, y: 2, headingRad: 1, bias: { dirRad: 0.5, reachM: 1 } }, ...tail])],
    ["a drive to a point with a command", auto([{ kind: "to", id: "n-t", x: 3, y: 2, headingRad: 1, commands: [run("before", { commandId: "cmd-intake" })] }, ...tail])],
    ["a check", auto([check(5, drive(), waits)])],
    ["a check at another time", auto([check(7, drive(), waits)])],
    ["a check with its sides swapped", auto([check(5, waits, drive())])],
    ["a check with one side", auto([check(5, drive(), null)])],
    ["another auto", auto([drive(), { kind: "setlist", id: "n-s", setlistId: "back-out-auto" }])],
  ],
};

describe.each(LANGS)("an auto's code edits in %s", (lang) => {
  it.each(Object.keys(VARIANTS))("replace the stored %s", (group) => {
    const docs = VARIANTS[group].map(([name, doc]) => {
      const emitted = emitDocumentCode("auto", doc, lang, { auto: lookup });
      if (!emitted.ok) throw new Error(`${name}: ${emitted.issues[0]?.message}`);
      return { name, doc, code: authoredRegion(emitted.regions).text };
    });
    expect(new Set(docs.map((entry) => entry.code)).size).toBe(docs.length);
    const lost: string[] = [];
    for (const from of docs) for (const to of docs) {
      if (from === to) continue;
      const parsed = parseAutoCode(to.code, lang, { current: from.doc, paths, autos: AUTOS, commands: COMMANDS });
      if (!parsed.ok) { lost.push(`${from.name} -> ${to.name}: refused, ${JSON.stringify(parsed.message)}`); continue; }
      const again = emitDocumentCode("auto", parsed.doc, lang, { auto: lookup });
      const text = again.ok ? authoredRegion(again.regions).text : `not written: ${again.issues[0]?.message}`;
      if (text === to.code) continue;
      const wanted = to.code.split("\n"), got = text.split("\n");
      lost.push(`${from.name} -> ${to.name}: ${[...wanted.filter((line) => !got.includes(line)).map((line) => `want ${line.trim()}`),
        ...got.filter((line) => !wanted.includes(line)).map((line) => `got ${line.trim()}`)].join(" | ")}`);
    }
    expect(lost).toEqual([]);
  });
});
