// An edit made in a path's code replaces the stored value. For two documents
// that differ in one field, reading the second's code with the first as the
// current document gives a document that writes the second's code again.
import { describe, expect, it } from "vitest";
import type { PathProject } from "../workspace/projectStore";
import type { Waypoint } from "../features/paths/pathEditorStore";
import { authoredRegion, emitDocumentCode } from "./emit";
import { parsePathCode } from "./lowerComposer";
import { EFFECTS, FEATURED } from "./testFixtures";
import type { CodeLang } from "./types";

const LANGS: readonly CodeLang[] = ["java", "python", "cpp"];

type Variant = readonly [name: string, change: (doc: PathProject) => void];

const waypoint = (index: number, patch: Partial<Waypoint>) => (doc: PathProject) => {
  doc.waypoints[index] = { ...doc.waypoints[index], ...patch };
};
const target = (id: string, change: (marker: NonNullable<PathProject["rotTargets"]>[number]) => NonNullable<PathProject["rotTargets"]>[number]) =>
  (doc: PathProject) => { doc.rotTargets = doc.rotTargets!.map((marker) => marker.id === id ? change(marker) : marker); };
const unchanged = () => {};

/** FEATURED's first leg events with the window and the at command replaced. */
const events = (during: Partial<NonNullable<Waypoint["events"]>[number]>, at: Partial<NonNullable<Waypoint["events"]>[number]>) => waypoint(1, { events: [
  { id: "ev-1", name: "intake", phase: "before" },
  { id: "ev-2", name: "rev", phase: "during", ...during },
  { id: "ev-3", name: "ping", phase: "at", ...at },
  { id: "ev-4", name: "shoot", phase: "after" },
] });

const VARIANTS: Readonly<Record<string, readonly Variant[]>> = {
  "commands along a leg": [
    ["as stored", unchanged],
    ["a narrowed window", events({ from: 0.2, to: 0.8 }, { fraction: 0.25 })],
    ["a window that starts late", events({ from: 0.4 }, { fraction: 0.25 })],
    ["another fraction", events({}, { fraction: 0.75 })],
    ["at a match time", events({}, { condition: { kind: "matchTime", value: 5 } })],
    ["at another match time", events({}, { condition: { kind: "matchTime", value: 7 } })],
    ["at a remaining distance", events({}, { condition: { kind: "remaining", value: 1.5 } })],
    ["entering a field element", events({}, { condition: { kind: "entered", name: "wing" } })],
    ["entering another field element", events({}, { condition: { kind: "entered", name: "depot" } })],
    ["leaving a field element", events({}, { condition: { kind: "exited", name: "wing" } })],
    ["on a sensor", events({}, { condition: { kind: "when", name: "hopperFull" } })],
    ["the at command as a window", events({}, { phase: "during", from: 0.25 })],
    ["another command", events({ name: "aim" }, { fraction: 0.25 })],
  ],
  "rotation targets": [
    ["as stored", unchanged],
    ["a turn rate", target("rt-1", (marker) => ({ ...marker, turnRateRadPerSec: 2 }))],
    ["an aim window", target("rt-3", (marker) => ({ ...marker, at: 0.2, until: 0.6 }))],
    ["an aim with no turn rate", target("rt-3", ({ turnRateRadPerSec: _rate, ...marker }) => marker)],
    ["a heading in place of an aim", target("rt-3", () => ({ id: "rt-3", kind: "angle", segment: 3, at: 0.7, rad: 1 }))],
  ],
  "arrival tolerance": [
    ["as stored", unchanged],
    ["another tolerance", waypoint(2, { tolerance: { transM: 0.1, rotRad: 0.2 } })],
    ["none", waypoint(2, { tolerance: null })],
  ],
  "arrive-with command": [
    ["none", unchanged],
    ["from a fraction", waypoint(3, { arriveWith: { command: "align", fraction: 0.8 } })],
    ["at the waypoint", waypoint(3, { arriveWith: { command: "align" } })],
    ["another command", waypoint(3, { arriveWith: { command: "grab", fraction: 0.5 } })],
  ],
  "fail case": [
    ["as stored", unchanged],
    ["no deadline", waypoint(3, { failCase: { timeoutSec: null, command: "recover" } })],
    ["another command", waypoint(3, { failCase: { timeoutSec: 2.5, command: "backup" } })],
    ["a deadline alone", waypoint(3, { failCase: null, timeout: 4 })],
  ],
  "keep-in region": [
    ["as stored", unchanged],
    ["a zone", waypoint(3, { keepIn: { kind: "zone", id: "wing" } })],
    ["a rectangle", waypoint(3, { keepIn: { kind: "rect", minX: 1, minY: 1, maxX: 2, maxY: 2 } })],
    ["none", waypoint(3, { keepIn: null })],
  ],
  "terrain crossings": [
    ["as stored", unchanged],
    ["an exact target", waypoint(1, { crossings: [{ terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2, headingRad: 0.5 } }, { terrainId: "cable", allowanceM: 0.15 }] })],
    ["a depth", waypoint(1, { crossings: [{ terrainId: "bump", allowanceM: 0.3 }, { terrainId: "cable", allowanceM: 0.15 }] })],
    ["another terrain", waypoint(1, { crossings: [{ terrainId: "ramp", allowanceM: 0 }, { terrainId: "cable", allowanceM: 0.15 }] })],
    ["the other order", waypoint(1, { crossings: [{ terrainId: "cable", allowanceM: 0.15 }, { terrainId: "bump", allowanceM: 0 }] })],
  ],
  "arrival": [
    ["as stored", unchanged],
    ["a longer pause", waypoint(2, { junction: { type: "wait", seconds: 2 } })],
    ["a stop", waypoint(2, { junction: { type: "stop" } })],
    ["carried speed", waypoint(2, { junction: { type: "smooth", fraction: 0.3 } })],
  ],
  "robot extension": [
    ["as stored", unchanged],
    ["another extension", waypoint(1, { extension: { frontM: 0.4, backM: 0, leftM: 0, rightM: 0 } })],
    ["none", waypoint(1, { extensionMode: "none", extension: null })],
  ],
  "heading": [
    ["as stored", unchanged],
    ["a fixed heading", waypoint(2, { heading: { fixedRad: 1 } })],
    ["any heading", waypoint(2, { heading: "any" })],
    ["another point to face", waypoint(2, { heading: { facePoint: { x: 1, y: 1 } } })],
    ["a bias", waypoint(2, { bias: { dirRad: 0.5, reachM: 1 } })],
  ],
  "end condition": [
    ["as stored", unchanged],
    ["another condition", waypoint(2, { until: "beamBroken" })],
    ["none", waypoint(2, { until: null })],
  ],
  "limits": [
    ["as stored", unchanged],
    ["a speed level", waypoint(2, { preset: "CAREFUL", maxVel: null })],
    ["an end velocity", waypoint(2, { endVel: 0.4 })],
    ["a centripetal limit", waypoint(2, { maxCentripetal: 3.2 })],
  ],
  "route options": [
    ["as stored", unchanged],
    ["the blue origin", (doc) => { doc.origin = "blue"; }],
    ["an odometry reset", (doc) => { doc.resetOdometry = true; }],
    ["an avoided region", (doc) => { doc.avoidZones = [{ kind: "circle", cx: 4, cy: 4, r: 1 }]; }],
    ["zone rules", (doc) => { doc.enableZones = ["protectedLeft"]; doc.disableZones = ["x"]; }],
  ],
};

describe.each(LANGS)("a path's code edits in %s", (lang) => {
  it.each(Object.keys(VARIANTS))("replace the stored %s", (group) => {
    const docs = VARIANTS[group].map(([name, change]) => {
      const doc = structuredClone(FEATURED);
      change(doc);
      const emitted = emitDocumentCode("path", doc, lang, { effects: EFFECTS });
      if (!emitted.ok) throw new Error(`${name}: ${emitted.issues[0]?.message}`);
      return { name, doc, code: authoredRegion(emitted.regions).text };
    });
    expect(new Set(docs.map((entry) => entry.code)).size).toBe(docs.length);
    const lost: string[] = [];
    for (const from of docs) for (const to of docs) {
      if (from === to) continue;
      const parsed = parsePathCode(to.code, lang, { current: from.doc, effects: EFFECTS });
      if (!parsed.ok) { lost.push(`${from.name} -> ${to.name}: refused, ${JSON.stringify(parsed.message)}`); continue; }
      const again = emitDocumentCode("path", parsed.doc, lang, { effects: EFFECTS });
      const text = again.ok ? authoredRegion(again.regions).text : `not written: ${again.issues[0]?.message}`;
      if (text === to.code) continue;
      const wanted = to.code.split("\n"), got = text.split("\n");
      lost.push(`${from.name} -> ${to.name}: ${[...wanted.filter((line) => !got.includes(line)).map((line) => `want ${line.trim()}`),
        ...got.filter((line) => !wanted.includes(line)).map((line) => `got ${line.trim()}`)].join(" | ")}`);
    }
    expect(lost).toEqual([]);
  });
});

describe.each(LANGS)("a path's code read with nothing changed in %s", (lang) => {
  it("keeps commands along a leg as they are stored", () => {
    const doc = structuredClone(FEATURED);
    // a window stored with its default ends, and a fraction kept under a condition, are not in the code.
    doc.waypoints[1] = { ...doc.waypoints[1], events: [
      { id: "ev-1", name: "rev", phase: "during", from: 0, to: 1 },
      { id: "ev-2", name: "aim", phase: "during", from: 0.125, to: 0.875 },
      { id: "ev-3", name: "ping", phase: "at", fraction: 0.3333 },
      { id: "ev-4", name: "shoot", phase: "at", fraction: 0.25, condition: { kind: "matchTime", value: 5 } },
    ] };
    const emitted = emitDocumentCode("path", doc, lang, { effects: EFFECTS });
    if (!emitted.ok) throw new Error(JSON.stringify(emitted.issues));
    const parsed = parsePathCode(authoredRegion(emitted.regions).text, lang, { current: doc, effects: EFFECTS });
    expect(parsed).toMatchObject({ ok: true });
    if (parsed.ok) expect(parsed.doc.waypoints[1].events).toEqual(doc.waypoints[1].events);
  });
});

it.each(LANGS)("keeps a condition typed as a Java method call through a read of %s code, which may write it without the ()", (lang) => {
  const doc = structuredClone(FEATURED);
  doc.waypoints[1].events = doc.waypoints[1].events!.map((event) => event.name === "ping" ? { id: event.id, name: "ping", phase: "at", condition: { kind: "when", name: "armReady()" } } : event);
  const written = (document: PathProject, language: CodeLang) => {
    const emitted = emitDocumentCode("path", document, language, { effects: EFFECTS });
    if (!emitted.ok) throw new Error(JSON.stringify(emitted.issues));
    return authoredRegion(emitted.regions).text;
  };
  const code = written(doc, lang);
  const when = lang === "java" ? "when(() -> armReady()), ping)" : "when(armReady), ping)";
  expect(code).toContain(when);
  const read = (text: string) => {
    const parsed = parsePathCode(text, lang, { current: doc, effects: EFFECTS });
    if (!parsed.ok) throw new Error(String(parsed.message));
    return parsed.doc;
  };
  // an edit elsewhere in the code leaves the condition as stored, so Java still calls the method.
  const moved = read(code.replace(".to(5, 4)", ".to(5.25, 4)"));
  expect(moved.waypoints[2].x).toBe(5.25);
  expect(moved.waypoints[1].events).toEqual(doc.waypoints[1].events);
  expect(written(moved, "java")).toContain("Condition.when(() -> armReady()), ping)");
  // another command on the same condition keeps the condition's spelling too.
  const swapped = read(code.replace(when, when.replace("ping", "shoot"))).waypoints[1].events!.find((event) => event.condition);
  expect(swapped).toEqual({ id: "ev-3", name: "shoot", phase: "at", condition: { kind: "when", name: "armReady()" } });
  // another condition replaces it.
  const other = read(code.replace("armReady", "hopperFull")).waypoints[1].events!.find((event) => event.condition);
  expect(other?.condition).toEqual({ kind: "when", name: lang === "java" ? "hopperFull()" : "hopperFull" });
});

it.each(LANGS)("keeps a stored command to run as a window stops, which the code does not write, in %s", (lang) => {
  const emitted = emitDocumentCode("path", FEATURED, lang, { effects: EFFECTS });
  if (!emitted.ok) throw new Error(JSON.stringify(emitted.issues));
  const code = authoredRegion(emitted.regions).text;
  const stored = structuredClone(FEATURED);
  stored.waypoints[1].events = stored.waypoints[1].events!.map((event) => event.name === "rev" ? { ...event, onEnd: "ping" } : event);
  const window = (text: string) => {
    const parsed = parsePathCode(text, lang, { current: stored, effects: EFFECTS });
    if (!parsed.ok) throw new Error(String(parsed.message));
    return parsed.doc.waypoints[1].events!.find((event) => event.name === "rev" || event.name === "aim");
  };
  expect(window(code)).toEqual({ id: "ev-2", name: "rev", phase: "during", onEnd: "ping" });
  expect(window(code.replace(".run(0, 1, rev)", ".run(0.2, 0.8, rev)"))).toEqual({ id: "ev-2", name: "rev", phase: "during", from: 0.2, to: 0.8, onEnd: "ping" });
  // another command in its place is another event.
  expect(window(code.replace(".run(0, 1, rev)", ".run(0, 1, aim)"))).toEqual({ id: "ev-2", name: "aim", phase: "during" });
});

it.each(LANGS)("refuses a window written with two commands and names the call that runs the second at its end, in %s", (lang) => {
  const emitted = emitDocumentCode("path", FEATURED, lang, { effects: EFFECTS });
  if (!emitted.ok) throw new Error(JSON.stringify(emitted.issues));
  const code = authoredRegion(emitted.regions).text;
  expect(code).toContain(".run(0, 1, rev)");
  const parsed = parsePathCode(code.replace(".run(0, 1, rev)", ".run(0.2, 0.8, rev, ping)"), lang, { current: FEATURED, effects: EFFECTS });
  expect(parsed.ok).toBe(false);
  if (!parsed.ok) expect(parsed.message).toBe("A run window takes one command: `.run(from, to, command)`. "
    + "Run another as the window ends with its own call, `.run(0.8, ping)`.");
});
