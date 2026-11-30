import { quantizeDocument } from "../units/documentPrecision";
import { quantize } from "../units/precision";
// emit -> parse the authored region -> the same document, in every language the
// emitter succeeds in, over fixtures that touch every field the code can say.
import { describe, expect, it } from "vitest";
import type { AutoProject, PathProject } from "../workspace/projectStore";
import { authoredRegion, emitDocumentCode } from "./emit";
import { parseAutoCode } from "./lowerSetlist";
import { parsePathCode } from "./lowerComposer";
import { buildAutoCodegenIr } from "./autoIr";
import { composerDefinitionBlock, emitAutoCodegenIr } from "./codegen";
import type { CodeLang, CodeRegion } from "./types";
import { buildSensorLookup } from "../features/bindings/sensorLookup";
import {
  AUTOS, AUTO_LOOKUP, BACK_OUT, BACK_OUT_AUTO, COLLECT_BALLS, COMMANDS, DEPOT_RUN, DEPOT_SWEEP, EFFECTS, EVERYTHING_AUTO,
  FEATURED, PATHS,
} from "./testFixtures";

const LANGS: readonly CodeLang[] = ["java", "python", "cpp"];

it.each(LANGS)("round-trips local arrivals and imports sticky source arrivals in %s", (lang) => {
  for (const junction of [{ type: "smooth" }, { type: "smooth", fraction: 0.4 },
    { type: "stop" }, { type: "wait", seconds: 1 }] as const) {
    const doc: PathProject = { ...structuredClone(DEPOT_RUN), waypoints: [
      { x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 2, y: 1, heading: "any", junction },
      { x: 3, y: 1, heading: "any" }, { x: 4, y: 1, heading: "any" },
    ], rotTargets: [], constraintZones: [] };
    const code = authoredRegion(emitted("path", doc, lang).regions).text;
    const parsed = parsePathCode(code, lang, { current: doc, effects: new Map() });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.waypoints).toEqual(doc.waypoints);
    const reset = lang === "cpp" ? ".arrival(tempo::Arrival::Through())" : ".arrival(Arrival.THROUGH)";
    const sticky = junction.type === "smooth" && !("fraction" in junction) ? code
      : code.split("\n").filter((line) => !line.includes(reset)).join("\n");
    const imported = parsePathCode(sticky, lang, { current: { ...doc, waypoints: [] }, effects: new Map() });
    expect(imported.ok, JSON.stringify(imported)).toBe(true);
    if (imported.ok) {
      const expected = junction.type === "smooth" && !("fraction" in junction) ? undefined : junction;
      expect(imported.doc.waypoints.slice(1).map((waypoint) => waypoint.junction)).toEqual([expected, expected, expected]);
    }
  }
});

it.each(LANGS)("round-trips a fallback with no deadline as a stall-only fail case in %s", (lang) => {
  const doc: PathProject = { ...structuredClone(DEPOT_RUN), waypoints: [
    { x: 1, y: 1, heading: { fixedRad: 0 } },
    { x: 3, y: 1, heading: "any", failCase: { timeoutSec: null, command: "recover" } },
  ], rotTargets: [], constraintZones: [] };
  const code = authoredRegion(emitted("path", doc, lang).regions).text;
  expect(code).not.toMatch(/give_?up_?after/i);
  expect(code).toMatch(/run_?on_?failure\(recover\)/i);
  const parsed = parsePathCode(code, lang, { current: doc, effects: new Map() });
  expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
  if (parsed.ok) expect(parsed.doc.waypoints).toEqual(doc.waypoints);
  const imported = parsePathCode(code, lang, { current: { ...doc, waypoints: [] }, effects: new Map() });
  expect(imported.ok, JSON.stringify(imported)).toBe(true);
  if (imported.ok) expect(imported.doc.waypoints[1].failCase).toEqual({ timeoutSec: null, command: "recover" });
});

it.each(LANGS)("writes an Any heading as .to(x, y) and reads .to(x, y) back as Any in %s", (lang) => {
  const doc: PathProject = { ...structuredClone(DEPOT_RUN), waypoints: [
    { x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 3, y: 1, heading: "any" }, { x: 5, y: 2, heading: { fixedRad: 1 } },
  ], rotTargets: [], constraintZones: [] };
  const code = authoredRegion(emitted("path", doc, lang).regions).text;
  const toCalls = [...code.matchAll(/\.to\(([^()]*(?:\([^()]*\)[^()]*)*)\)/g)].map((match) => match[1]);
  expect(toCalls).toHaveLength(2);
  expect(toCalls[0].split(",")).toHaveLength(2);
  expect(toCalls[1].split(",").length).toBeGreaterThan(2);
  const parsed = parsePathCode(code, lang, { current: doc, effects: new Map() });
  expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
  if (parsed.ok) expect(parsed.doc.waypoints.map((waypoint) => waypoint.heading)).toEqual([{ fixedRad: 0 }, "any", { fixedRad: 1 }]);
  const imported = parsePathCode(code, lang, { current: { ...doc, waypoints: [] }, effects: new Map() });
  expect(imported.ok, JSON.stringify(imported)).toBe(true);
  if (imported.ok) expect(imported.doc.waypoints[1].heading).toBe("any");
});

it.each(LANGS)("imports and moves extension assignments without copying them onto later legs in %s", (lang) => {
  const extension = { frontM: 0.1, backM: 0, leftM: 0, rightM: 0 };
  const doc: PathProject = { ...structuredClone(DEPOT_RUN), waypoints: [
    { x: 1, y: 1, heading: { fixedRad: 0 } },
    { x: 2, y: 1, heading: "any", extensionMode: "custom", extension },
    { x: 3, y: 1, heading: "any" }, { x: 4, y: 1, heading: "any" },
  ], rotTargets: [], constraintZones: [] };
  const code = authoredRegion(emitted("path", doc, lang).regions).text;
  const imported = parsePathCode(code, lang, { current: { ...doc, waypoints: [] }, effects: new Map() });
  expect(imported.ok).toBe(true);
  if (!imported.ok) return;
  expect(imported.doc.waypoints.map((waypoint) => waypoint.extensionMode)).toEqual([undefined, "custom", undefined, undefined]);
  const moved: PathProject = { ...doc, waypoints: doc.waypoints.map((waypoint, index) => index === 1
    ? { ...waypoint, extensionMode: undefined, extension: undefined }
    : index === 2 ? { ...waypoint, extensionMode: "custom", extension } : waypoint) };
  const changed = parsePathCode(authoredRegion(emitted("path", moved, lang).regions).text, lang,
    { current: imported.doc, effects: new Map() });
  expect(changed.ok).toBe(true);
  if (!changed.ok) return;
  expect(changed.doc.waypoints.map((waypoint) => waypoint.extensionMode)).toEqual([undefined, undefined, "custom", undefined]);
});

it.each(LANGS)("round-trips path-wide avoidance and per-leg keep-in regions in %s", (lang) => {
  const doc = structuredClone(FEATURED);
  doc.avoidZones = [{ kind: "rect", minX: 1.12345678, minY: 2, maxX: 3, maxY: 4 },
    { kind: "circle", cx: 6, cy: 2, r: 0.5 }, { kind: "square", cx: 9, cy: 2, side: 1 }, { kind: "zone", id: "driveArea" }];
  doc.enableZones = ["protectedLeft"];
  doc.disableZones = ["protectedRight"];
  doc.waypoints[1].keepIn = { kind: "rect", minX: 0, minY: 0, maxX: 8, maxY: 8 };
  const code = authoredRegion(emitted("path", doc, lang).regions).text;
  expect(code.indexOf(".avoid(")).toBeLessThan(code.indexOf(".to("));
  expect(code).toContain(lang === "cpp" ? '.avoid(tempo::Region::zone(tempo::Zone::named("driveArea")))' : '.avoid(Region.zone(Zone.named("driveArea")))');
  const parsed = parsePathCode(code, lang, { current: doc, effects: EFFECTS });
  expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
  if (parsed.ok) {
    expect(parsed.doc.avoidZones).toEqual(quantizeDocument(doc.avoidZones));
    expect(parsed.doc.enableZones).toEqual(doc.enableZones);
    expect(parsed.doc.disableZones).toEqual(doc.disableZones);
    expect(parsed.doc.waypoints[1].keepIn).toEqual(quantizeDocument(doc.waypoints[1].keepIn));
  }
  const changed = parsePathCode(code.replace("circle(6, 2, 0.5)", "circle(6, 2, 0.8)"), lang, { current: doc, effects: EFFECTS });
  expect(changed.ok).toBe(true);
  if (changed.ok) expect(changed.doc.avoidZones?.[1]).toEqual({ kind: "circle", cx: 6, cy: 2, r: 0.8 });
  const cleared = parsePathCode(code.split("\n").filter((line) => !/\.(avoid|allow|ignore)\(/.test(line)).join("\n"), lang, { current: doc, effects: EFFECTS });
  expect(cleared.ok).toBe(true);
  if (cleared.ok) {
    expect(cleared.doc.avoidZones).toEqual([]);
    expect(cleared.doc.enableZones).toEqual([]);
    expect(cleared.doc.disableZones).toEqual([]);
  }
});

it.each(LANGS)("keeps auto folders as editor metadata across a %s code round trip", (lang) => {
  const document = { ...DEPOT_SWEEP, folder: "Competition" };
  const result = emitted("auto", document, lang);
  expect(result.full).toBe(emitted("auto", DEPOT_SWEEP, lang).full);
  const parsed = parseAutoCode(authoredRegion(result.regions).text, lang, {
    current: document, paths: PATHS, autos: AUTOS, commands: COMMANDS,
  });
  expect(parsed.ok).toBe(true);
  if (parsed.ok) expect(parsed.doc.folder).toBe("Competition");
});

it.each(LANGS)("round-trips crossing targets and preserves pose heading provenance in %s", (lang) => {
  const doc = structuredClone(FEATURED);
  doc.waypoints[1].crossings = [
    { terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2, poseId: "center" } },
    { terrainId: "ramp", allowanceM: 0.0004, target: { xM: 6, yM: 2, headingRad: 0 } },
    { terrainId: "ramp", allowanceM: 0, target: { xM: 8, yM: 2, headingRad: 1.2, poseId: "far", usePoseHeading: true } },
    { terrainId: "ramp", allowanceM: 0, target: { xM: 10, yM: 2, headingRad: 0, poseId: "last", usePoseHeading: false } },
    { terrainId: "ramp", allowanceM: 0.2, target: { xM: 12.123456, yM: 2.123456, headingRad: 0.12345678, poseId: "precise", usePoseHeading: true } },
  ];
  const code = authoredRegion(emitted("path", doc, lang).regions).text;
  expect(code).toContain('.target(4, 2)');
  expect(code).toContain(lang === "python" ? '.target(6, 2, heading_rad=0)' : '.target(6, 2, 0)');
  expect(code).not.toMatch(/Terrain[^\n]*\.facing\(/);
  const parsed = parsePathCode(code, lang, { current: doc, effects: EFFECTS });
  expect(parsed.ok).toBe(true);
  if (parsed.ok) expect(parsed.doc.waypoints[1].crossings).toEqual(quantizeDocument(doc.waypoints[1].crossings.map((crossing) => ({ ...crossing, allowanceM: 0 }))));
  const moved = parsePathCode(code.replace('.target(4, 2)', '.target(4.5, 2)'), lang, { current: doc, effects: EFFECTS });
  expect(moved.ok).toBe(true);
  if (moved.ok) expect(moved.doc.waypoints[1].crossings?.[0].target).toEqual({ xM: 4.5, yM: 2 });
  const inherited = lang === "python" ? '.target(8, 2, heading_rad=1.2)' : '.target(8, 2, 1.2)';
  const override = lang === "python" ? '.target(8, 2, heading_rad=0)' : '.target(8, 2, 0)';
  const changedHeading = parsePathCode(code.replace(inherited, override), lang, { current: doc, effects: EFFECTS });
  expect(changedHeading.ok).toBe(true);
  if (changedHeading.ok) expect(changedHeading.doc.waypoints[1].crossings?.[2].target).toEqual({ xM: 8, yM: 2, headingRad: 0, poseId: "far", usePoseHeading: false });
  const clearedHeading = parsePathCode(code.replace(inherited, '.target(8, 2)'), lang, { current: doc, effects: EFFECTS });
  expect(clearedHeading.ok).toBe(true);
  if (clearedHeading.ok) expect(clearedHeading.doc.waypoints[1].crossings?.[2].target).toEqual({ xM: 8, yM: 2, poseId: "far" });
});

it.each(LANGS)("crossing depth preserves stored precision and accepts exact source edits in %s", (lang) => {
  const doc = structuredClone(FEATURED);
  const depthMethod = lang === "java" ? "crossingDepth" : "crossing_depth";
  doc.waypoints[1].crossings = [0.15, 0.002, 0.004, 0.123456789, Number.MIN_VALUE * 2, Number.MIN_VALUE * 4].map((allowanceM) => ({ terrainId: "bump", allowanceM }));
  const code = authoredRegion(emitted("path", doc, lang).regions).text;
  expect(code).toContain(`.${depthMethod}(0.001)`);
  expect(code).not.toContain("Detour");
  const parsed = parsePathCode(code, lang, { current: doc, effects: EFFECTS });
  expect(parsed.ok).toBe(true);
  if (parsed.ok) expect(parsed.doc.waypoints[1].crossings).toEqual(quantizeDocument(doc.waypoints[1].crossings));
  const changed = parsePathCode(code.replace(`.${depthMethod}(0.002)`, `.${depthMethod}(0.001)`), lang, { current: doc, effects: EFFECTS });
  expect(changed.ok).toBe(true);
  if (changed.ok) expect(changed.doc.waypoints[1].crossings?.[2].allowanceM).toBe(0.002);
});

it.each(LANGS)("crossing depth validates each terrain modifier and rejects removed crossing forms in %s", (lang) => {
  const doc = structuredClone(FEATURED);
  doc.waypoints[1].crossings = [{ terrainId: "bump", allowanceM: 0 }];
  const code = authoredRegion(emitted("path", doc, lang).regions).text;
  const terrain = lang === "cpp" ? 'tempo::Terrain::named("bump")' : 'Terrain.named("bump")';
  const depthMethod = lang === "java" ? "crossingDepth" : "crossing_depth";
  const parse = (modifiers: string) => parsePathCode(code.replace(terrain, terrain + modifiers), lang, { current: doc, effects: EFFECTS });
  for (const modifiers of [`.${depthMethod}(0.075)`, `.${depthMethod}(0.1).${depthMethod}(0.075)`]) {
    const parsed = parse(modifiers);
    expect(parsed.ok, modifiers).toBe(true);
    if (parsed.ok) expect(parsed.doc.waypoints[1].crossings?.[0]).toEqual({ terrainId: "bump", allowanceM: 0.15 });
  }
  for (const modifiers of [`.${depthMethod}(0).target(4, 2)`, `.target(4, 2).${depthMethod}(0)`]) {
    const parsed = parse(modifiers);
    expect(parsed.ok, modifiers).toBe(true);
    if (parsed.ok) expect(parsed.doc.waypoints[1].crossings?.[0]).toEqual({ terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2 } });
  }
  for (const modifiers of [
    `.${depthMethod}(0.1).target(4, 2)`, `.target(4, 2).${depthMethod}(0.1)`,
    `.${depthMethod}(0.1).target(4, 2).${depthMethod}(0)`,
    `.target(4, 2).${depthMethod}(0.1).${depthMethod}(0)`,
  ]) {
    const parsed = parse(modifiers);
    expect(parsed.ok, modifiers).toBe(false);
    if (!parsed.ok) expect(parsed.message).toMatch(/positive crossing depth.*target|target.*positive crossing depth/i);
  }
  for (const modifiers of [`.${depthMethod}(-0.1)`, `.${depthMethod}(1e309)`, `.${depthMethod}(1e308)`,
    `.${depthMethod}(-1).${depthMethod}(0)`, `.${depthMethod}()`, `.${depthMethod}(0, 1)`, '.inset(0.1)',
  ]) expect(parse(modifiers).ok, modifiers).toBe(false);
  const detour = lang === "java" ? "Detour.upTo(Meters.of(0.15))" : lang === "python" ? "Detour.up_to(0.15)" : "tempo::Detour::up_to(0.15)";
  const legacy = parsePathCode(code.replace(`.cross(${terrain})`, `.cross(${terrain}, ${detour})`), lang, { current: doc, effects: EFFECTS });
  expect(legacy.ok).toBe(false);
  if (!legacy.ok) {
    expect(legacy.message).toContain(depthMethod);
    expect(legacy.message).toMatch(/half/i);
  }
  if (lang === "java") expect(parse('.crossingDepth(Meters.of(0.075))').ok).toBe(true);
});

it.each(LANGS)("crossing targets take pose headings, in-call overrides and replacement intent in %s", (lang) => {
  const doc = structuredClone(FEATURED);
  doc.waypoints[1].crossings = [{ terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2 } }];
  const code = authoredRegion(emitted("path", doc, lang).regions).text;
  const M = "tempo::wpilib::units::meter_t";
  const pose = lang === "java" ? "new Pose2d(4, 2, new Rotation2d(2.1))" : lang === "python" ? "Pose2d(4, 2, Rotation2d(2.1))"
    : `tempo::wpilib::Pose2d{${M}{4}, ${M}{2}, tempo::wpilib::units::radian_t{2.1}}`;
  // Tempo's own pose spellings, read for files written before the WPILib ones.
  const tempoPose = lang === "java" ? "new com.tempo.Pose2d(4, 2, 2.1)" : lang === "python" ? "Pose2d(4, 2, 2.1)" : "tempo::Pose2d{4, 2, 2.1}";
  const plainPoseFactory = lang === "cpp" ? "tempo::Pose::At(4, 2)" : "Pose.at(4, 2)";
  const poseFactory = lang === "cpp" ? "tempo::Pose::At(4, 2).Heading(2.1)" : "Pose.at(4, 2).heading(2.1)";
  const degreePoseFactory = lang === "cpp" ? "tempo::Pose::At(4, 2).HeadingDeg(90).ToTempo()"
    : lang === "python" ? "Pose.at(4, 2).heading_deg(90)" : "Pose.at(4, 2).headingDeg(90)";
  const invalidPose = lang === "java" ? "new Pose2d(4, 2, new Rotation2d(Double.NaN))"
    : lang === "python" ? 'Pose2d(4, 2, Rotation2d(float("nan")))' : `tempo::wpilib::Pose2d{${M}{4}, ${M}{2}, tempo::wpilib::units::radian_t{NAN}}`;
  const point = lang === "java" ? "new Translation2d(4, 2)" : lang === "python" ? "Translation2d(4, 2)" : `tempo::wpilib::Translation2d{${M}{4}, ${M}{2}}`;
  const tempoPoint = lang === "java" ? "new Translation2d(4, 2)" : lang === "python" ? "Point2d(4, 2)" : "tempo::Point2d{4, 2}";
  const cases: [string, number | undefined][] = [
    [`.target(${pose})`, 2.1], [`.target(${tempoPose})`, 2.1], [`.target(${poseFactory})`, 2.1],
    [`.target(${plainPoseFactory})`, 0], [`.target(${degreePoseFactory})`, Math.PI / 2],
    [`.target(${pose}, 0)`, 0], [`.target(${poseFactory}, 0)`, 0],
    [`.target(${invalidPose}, 0)`, 0],
    [`.target(${point})`, undefined], [`.target(${point}, 0)`, 0], [`.target(${tempoPoint})`, undefined],
    [`.target(${pose}).target(4, 2)`, undefined],
  ];
  if (lang === "python") cases.push([`.target(${pose}, heading_rad=0)`, 0]);
  for (const [targetCall, headingRad] of cases) {
    const parsed = parsePathCode(code.replace('.target(4, 2)', targetCall), lang, { current: doc, effects: EFFECTS });
    expect(parsed.ok, targetCall).toBe(true);
    if (parsed.ok) expect(parsed.doc.waypoints[1].crossings?.[0].target).toEqual({ xM: 4, yM: 2, ...(headingRad !== undefined ? { headingRad: quantize(headingRad, 4) } : {}) });
  }
  expect(parsePathCode(code.replace('.target(4, 2)', `.target(${invalidPose})`), lang, { current: doc, effects: EFFECTS }).ok).toBe(false);
  expect(parsePathCode(code.replace('.target(4, 2)', '.target(4, 2).facing(0)'), lang, { current: doc, effects: EFFECTS }).ok).toBe(false);
});

it.each([0, 90].flatMap((degrees) => [
  { targetCall: `.target(Pose.at(4, 2).heading(1.2), Degrees.of(${degrees}))`, degrees },
  { targetCall: `.target(Pose.at(4, 2).heading(1.2), Rotation2d.fromDegrees(${degrees}))`, degrees },
  { targetCall: `.target(new Pose2d(4, 2, Rotation2d.fromDegrees(${degrees})))`, degrees },
]))("Java crossing targets resolve degree literals: $targetCall", ({ targetCall, degrees }) => {
  const doc = structuredClone(FEATURED);
  doc.waypoints[1].crossings = [{ terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2 } }];
  const code = authoredRegion(emitted("path", doc, "java").regions).text;
  const parsed = parsePathCode(code.replace('.target(4, 2)', targetCall), "java", { current: doc, effects: EFFECTS });
  expect(parsed.ok).toBe(true);
  if (!parsed.ok) return;
  const expected = { xM: 4, yM: 2, headingRad: quantize(degrees * (Math.PI / 180), 4) };
  expect(parsed.doc.waypoints[1].crossings?.[0].target).toEqual(expected);
  const resolvedCode = authoredRegion(emitted("path", parsed.doc, "java").regions).text;
  const roundtrip = parsePathCode(resolvedCode, "java", { current: parsed.doc, effects: EFFECTS });
  expect(roundtrip.ok).toBe(true);
  if (roundtrip.ok) expect(roundtrip.doc.waypoints[1].crossings?.[0].target).toEqual(expected);
});

it.each<{ lang: CodeLang; targetCall: string }>([
  { lang: "python", targetCall: '.target(Pose.at(4, 2).heading_deg("ninety"), 0)' },
  { lang: "python", targetCall: '.target(Pose.at(4, 2).heading_deg("ninety").heading(0))' },
  { lang: "python", targetCall: '.target(Pose.at(4, 2).heading_deg(float("ninety")), 0)' },
  { lang: "python", targetCall: '.target(Pose2d(4, 2, float("inf")), 0)' },
  { lang: "python", targetCall: '.target(Pose2d(4, 2, calculate_heading()), 0)' },
  { lang: "java", targetCall: '.target(Pose.at(4, 2).heading(new Rotation2d(1)))' },
  { lang: "java", targetCall: '.target(Pose.at(4, 2).heading(new Rotation2d(1)), 0)' },
  { lang: "java", targetCall: '.target(Pose.at(4, 2).heading(new Rotation2d(1)).heading(0))' },
  { lang: "java", targetCall: '.target(Pose.at(4, 2).heading(Degrees.of(90)), 0)' },
  { lang: "java", targetCall: '.target(new Pose2d(4, 2, calculateHeading()), 0)' },
  { lang: "cpp", targetCall: '.target(tempo::Pose::At(4, 2).Heading("ninety").ToTempo(), 0)' },
  { lang: "cpp", targetCall: '.target(tempo::Pose2d{4, 2, calculate_heading()}, 0)' },
])("rejects eagerly invalid or unsupported pose headings in $lang: $targetCall", ({ lang, targetCall }) => {
  const doc = structuredClone(FEATURED);
  doc.waypoints[1].crossings = [{ terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2 } }];
  const code = authoredRegion(emitted("path", doc, lang).regions).text;
  expect(parsePathCode(code.replace('.target(4, 2)', targetCall), lang, { current: doc, effects: EFFECTS }).ok).toBe(false);
});

it.each([
  '.target(Pose.at(4, 2).heading(float("inf")), 0)',
  '.target(Pose.at(4, 2).heading(float("inf")).heading(0))',
])("a Python pose builder can replace a constructible nonfinite heading: %s", (targetCall) => {
  const doc = structuredClone(FEATURED);
  doc.waypoints[1].crossings = [{ terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2 } }];
  const code = authoredRegion(emitted("path", doc, "python").regions).text;
  const parsed = parsePathCode(code.replace('.target(4, 2)', targetCall), "python", { current: doc, effects: EFFECTS });
  expect(parsed.ok).toBe(true);
  if (parsed.ok) expect(parsed.doc.waypoints[1].crossings?.[0].target).toEqual({ xM: 4, yM: 2, headingRad: 0 });
});

it.each([
  '.target(Pose2d(4, 2, 1), 0, heading_rad=0)',
  '.target(4, 2, 0)',
  '.target(4, 2, heading_rad=0, heading_rad=1)',
  '.target(4, heading_rad=0, 2)',
  '.target(4, 2, heading=0)',
])("rejects malformed Python crossing target arguments: %s", (targetCall) => {
  const doc = structuredClone(FEATURED);
  doc.waypoints[1].crossings = [{ terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2 } }];
  const code = authoredRegion(emitted("path", doc, "python").regions).text;
  expect(parsePathCode(code.replace('.target(4, 2)', targetCall), "python", { current: doc, effects: EFFECTS }).ok).toBe(false);
});

/** fields the round trip is not expected to carry (they are not semantics). */
function semantic<T extends object>(doc: T): T {
  const copy = structuredClone(doc) as Record<string, unknown>;
  delete copy.updatedAt;
  delete copy.semanticRevision;
  delete copy.thumb;
  return copy as T;
}

function emitted(kind: "path", doc: PathProject, lang: CodeLang): { regions: CodeRegion[]; full: string };
function emitted(kind: "auto", doc: AutoProject, lang: CodeLang): { regions: CodeRegion[]; full: string };
function emitted(kind: "path" | "auto", doc: PathProject | AutoProject, lang: CodeLang) {
  const result = kind === "path"
    ? emitDocumentCode("path", doc as PathProject, lang, { effects: EFFECTS })
    : emitDocumentCode("auto", doc as AutoProject, lang, { auto: AUTO_LOOKUP });
  if (!result.ok) throw new Error(`${kind} ${lang} did not emit: ${JSON.stringify(result.issues, null, 1)}`);
  return result;
}

describe("formatted chains", () => {
  it.each([
    ["java", "com.tempo.wpi.Setlist.named"],
    ["python", "tempo.Setlist.named"],
    ["python", "tempo.wpi.Setlist.named"],
    ["cpp", "tempo::wpi::Setlist::named"],
  ] as const)("reads a qualified %s named factory %s", (lang, factory) => {
    const code = authoredRegion(emitted("auto", EVERYTHING_AUTO, lang).regions).text;
    const qualified = code.replace(lang === "cpp" ? /tempo::Setlist::named/g : /Setlist\.named/g, factory);
    const context = { current: EVERYTHING_AUTO, paths: PATHS, autos: AUTOS, commands: COMMANDS };
    const plain = parseAutoCode(code, lang, context), parsed = parseAutoCode(qualified, lang, context);
    expect(plain.ok, JSON.stringify(plain)).toBe(true);
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (plain.ok && parsed.ok) expect(parsed.doc).toEqual(plain.doc);
  });

  it.each(LANGS.flatMap((lang) => ["  ", "        ", "\t", " \t  "].flatMap((indent) => ["\n", "\r\n"].map((ending) => ({ lang, indent, ending }))))) (
    "retains complete path and Setlist documents with $lang indentation $indent and line ending $ending", ({ lang, indent, ending }) => {
      const format = (text: string) => ["", ...text.split("\n").map((line) => indent + line.replace(/^ +/g, (spaces) => indent.repeat(spaces.length / 4))), ""].join(ending);
      const path = authoredRegion(emitted("path", FEATURED, lang).regions).text;
      const auto = authoredRegion(emitted("auto", EVERYTHING_AUTO, lang).regions).text;
      const pathContext = { current: FEATURED, effects: EFFECTS };
      const autoContext = { current: EVERYTHING_AUTO, paths: PATHS, autos: AUTOS, commands: COMMANDS };
      const normalPath = parsePathCode(path, lang, pathContext), indentedPath = parsePathCode(format(path), lang, pathContext);
      const normalAuto = parseAutoCode(auto, lang, autoContext), indentedAuto = parseAutoCode(format(auto), lang, autoContext);
      expect(indentedPath.ok, JSON.stringify(indentedPath)).toBe(true);
      expect(indentedAuto.ok, JSON.stringify(indentedAuto)).toBe(true);
      if (normalPath.ok && indentedPath.ok) expect(indentedPath.doc).toEqual(normalPath.doc);
      if (normalAuto.ok && indentedAuto.ok) expect(indentedAuto.doc).toEqual(normalAuto.doc);
    });

  it("accepts C++ brace constructors split and indented by a formatter", () => {
    const code = authoredRegion(emitted("path", DEPOT_RUN, "cpp").regions).text;
    const formatted = code.replace(/([\w:]+)\{/g, "$1\r\n\t\t{");
    expect(formatted).not.toBe(code);
    const context = { current: DEPOT_RUN, effects: EFFECTS };
    const plain = parsePathCode(code, "cpp", context), spaced = parsePathCode(formatted, "cpp", context);
    expect(spaced.ok, JSON.stringify(spaced)).toBe(true);
    if (plain.ok && spaced.ok) expect(spaced.doc).toEqual(plain.doc);
  });
});

describe("regions", () => {
  it.each(LANGS)("uses short helper names and preserves selection spans for stored %s node IDs", (lang) => {
    const auto = structuredClone(EVERYTHING_AUTO);
    const ids: string[] = [];
    const rename = (node: AutoProject["root"]["children"][number]) => {
      node.id = `step-694ccb3b-8c1e-4e3d-9f20-${ids.length}`;
      ids.push(node.id);
      if (node.kind === "group") node.children.forEach(rename);
    };
    rename(auto.root);
    const region = authoredRegion(emitted("auto", auto, lang).regions);
    expect(region.text).not.toContain("694ccb3b");
    for (const id of ids) expect(region.lines?.[id]).toBeDefined();
    const parsed = parseAutoCode(region.text, lang, { current: auto, paths: PATHS, autos: AUTOS, commands: COMMANDS });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) {
      expect(semantic(parsed.doc)).toEqual(semantic(auto));
      expect(parsed.lines).toEqual(region.lines);
    }
  });

  it("join back into the full source with exactly one authored region", () => {
    for (const lang of LANGS) {
      for (const result of [emitted("path", FEATURED, lang), emitted("auto", EVERYTHING_AUTO, lang)]) {
        expect(result.regions.map((region) => region.text).join("")).toBe(result.full);
        expect(result.regions.filter((region) => region.kind === "authored")).toHaveLength(1);
      }
    }
  });

  it("names every node of an auto, including groups and the steps inside its intermediates", () => {
    for (const lang of LANGS) {
      const lines = authoredRegion(emitted("auto", EVERYTHING_AUTO, lang).regions).lines ?? {};
      const ids = new Set<string>();
      const visit = (node: AutoProject["root"]["children"][number]) => {
        ids.add(node.id);
        if (node.kind === "group") node.children.forEach(visit);
      };
      visit(EVERYTHING_AUTO.root);
      for (const id of ids) expect(lines[id], `${lang}: ${id}`).toBeDefined();
    }
  });
});

describe("path round trip", () => {
  for (const path of [DEPOT_RUN, COLLECT_BALLS, BACK_OUT, FEATURED]) {
    for (const lang of LANGS) {
      it(`${path.name} in ${lang}`, () => {
        const region = authoredRegion(emitted("path", path, lang).regions);
        const parsed = parsePathCode(region.text, lang, { current: path, effects: EFFECTS });
        expect(parsed).toMatchObject({ ok: true });
        if (!parsed.ok) return;
        expect(semantic(parsed.doc)).toEqual(semantic(path));
        expect(parsed.lines).toEqual(region.lines);
      });
    }
  }

  it("writes and reads arriveWith with and without its fraction in every language", () => {
    const expected = {
      java: [".arriveWith(0.85, align)", ".arriveWith(align)"],
      python: [".arrive_with(0.85, align)", ".arrive_with(align)"],
      cpp: [".arrive_with(0.85, align)", ".arrive_with(align)"],
    } as const;
    const path: PathProject = {
      ...FEATURED, id: "arrive", name: "Arrive With",
      waypoints: FEATURED.waypoints.map((w, i) => i === 2 ? { ...w, arriveWith: { command: "align", fraction: 0.85 } }
        : i === 3 ? { ...w, arriveWith: { command: "align" } } : w),
    };
    for (const lang of LANGS) {
      const region = authoredRegion(emitted("path", path, lang).regions);
      for (const call of expected[lang]) expect(region.text).toContain(call);
      const whole = parsePathCode(region.text, lang, { current: path, effects: EFFECTS });
      expect(whole).toMatchObject({ ok: true });
      if (whole.ok) expect(semantic(whole.doc)).toEqual(semantic(path));
      const dropped = region.text.replace(expected[lang][0], "");
      const parsed = parsePathCode(dropped, lang, { current: path, effects: EFFECTS });
      expect(parsed.ok).toBe(true);
      if (!parsed.ok) continue;
      expect(parsed.doc.waypoints[2].arriveWith).toBeUndefined();
      expect(parsed.doc.waypoints[3].arriveWith).toEqual({ command: "align" });
      const twice = region.text.replace(expected[lang][1], `${expected[lang][1]}${expected[lang][1]}`);
      expect(parsePathCode(twice, lang, { current: path, effects: EFFECTS }).ok).toBe(false);
      const outside = region.text.replace(expected[lang][0], expected[lang][0].replace("0.85", "1.5"));
      const refused = parsePathCode(outside, lang, { current: path, effects: EFFECTS });
      expect(refused.ok).toBe(false);
      if (!refused.ok) expect(refused.message).toMatch(/between 0 and 1/);
    }
  });

  it("keeps waypoint 0's stored 'any' when the code says the same start heading", () => {
    const region = authoredRegion(emitted("path", COLLECT_BALLS, "java").regions);
    const parsed = parsePathCode(region.text, "java", { current: COLLECT_BALLS, effects: EFFECTS });
    expect(parsed.ok && parsed.doc.waypoints[0].heading).toBe("any");
  });

  it("applies an edit and preserves everything the edit did not touch", () => {
    const current = { ...FEATURED, constraintZones: [] };
    const region = authoredRegion(emitted("path", current, "java").regions);
    const edited = region.text.replace(".to(5, 4)", ".to(5.25, 4)").replace(".limits(2.521, 4.41, 4.41, 6.3888, 15.3006)", ".speed(Speed.FULL)");
    const parsed = parsePathCode(edited, "java", { current, effects: EFFECTS });
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    expect(parsed.doc.waypoints[2]).toEqual({ ...FEATURED.waypoints[2], x: 5.25 });
    expect(parsed.doc.waypoints[1]).toEqual({ ...FEATURED.waypoints[1], preset: "FULL" });
    expect(parsed.doc.rotTargets).toEqual(FEATURED.rotTargets);
  });

  it("carries a sticky option into the legs that inherit it", () => {
    const region = authoredRegion(emitted("path", DEPOT_RUN, "python").regions);
    const edited = region.text.replace(".to(3.45, 6.65, 0)", ".to(3.45, 6.65, 0)\n        .speed(Speed.CRAWL)");
    const parsed = parsePathCode(edited, "python", { current: DEPOT_RUN, effects: EFFECTS });
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    expect(parsed.doc.waypoints[1].preset).toBeUndefined();
    expect(parsed.doc.waypoints[2].preset).toBe("CRAWL");
  });

  it.each([
    ["FAST", "Fast", /Speed\.FAST was renamed to Speed\.FULL\./],
    ["SMOOTH", "Smooth", /Speed\.SMOOTH was renamed to Speed\.CAREFUL\./],
    ["GENTLE", "Gentle", /Speed\.GENTLE was renamed to Speed\.CRAWL\./],
    ["PRECISE", "Precise", /Speed\.PRECISE was removed\. Use FULL, CAREFUL, HALF or CRAWL\./],
  ] as const)("reads Speed.%s as a retired level name in every language", (upper, pascal, message) => {
    for (const lang of LANGS) {
      const region = authoredRegion(emitted("path", DEPOT_RUN, lang).regions);
      const speed = lang === "cpp" ? `.speed(tempo::Speed::${pascal})` : `.speed(Speed.${upper})`;
      const edited = region.text.replace(".to(3.45, 6.65", `${speed}\n        .to(3.45, 6.65`);
      expect(edited).toContain(speed);
      const parsed = parsePathCode(edited, lang, { current: DEPOT_RUN, effects: EFFECTS });
      expect(parsed.ok).toBe(false);
      if (!parsed.ok) expect(parsed.message).toMatch(message);
    }
  });
});

describe("auto round trip", () => {
  for (const auto of [DEPOT_SWEEP, BACK_OUT_AUTO, EVERYTHING_AUTO]) {
    for (const lang of LANGS) {
      it(`${auto.name} in ${lang}`, () => {
        const region = authoredRegion(emitted("auto", auto, lang).regions);
        const parsed = parseAutoCode(region.text, lang, {
          current: auto, paths: PATHS, autos: AUTOS, commands: COMMANDS,
        });
        expect(parsed).toMatchObject({ ok: true });
        if (!parsed.ok) return;
        expect(semantic(parsed.doc)).toEqual(semantic(auto));
        expect(parsed.lines).toEqual(region.lines);
      });
    }
  }

  it("mints fresh ids for new steps and keeps the ids of steps that stayed in place", () => {
    const region = authoredRegion(emitted("auto", DEPOT_SWEEP, "java").regions);
    const edited = region.text.replace(".drive(depotRun);", ".drive(depotRun)\n    .wait(Seconds.of(1.5))\n    .then(backOutAuto);");
    const parsed = parseAutoCode(edited, "java", {
      current: DEPOT_SWEEP, paths: PATHS, autos: AUTOS, commands: COMMANDS,
    });
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    const [first, second, third] = parsed.doc.root.children;
    expect(first).toEqual({ kind: "composer", id: "node-seed-1", composerId: "depot-run" });
    expect(second).toMatchObject({ kind: "wait", seconds: 1.5 });
    expect(second.id).toMatch(/^node-/);
    expect(third).toMatchObject({ kind: "setlist", setlistId: "back-out-auto" });
    expect(parsed.doc.root.id).toBe("node-seed-root");
    expect(parsed.lines[second.id]).toEqual({ from: 2, to: 2 });
  });
});

describe("sensor end conditions", () => {
  const SENSORS = buildSensorLookup([
    { id: "full", label: "Hopper full", codeRefs: { java: "hopperFull()", python: "hopper_full", cpp: "hopperFull" } },
    { id: "beam", label: "Beam broken", codeRefs: { java: "beamBroken", python: "beam_broken", cpp: "beamBroken" } },
  ]);
  const EXPECTED: Record<CodeLang, { full: string; beam: string }> = {
    java: { full: ".endWhen(() -> hopperFull())", beam: ".endWhen(beamBroken)" },
    python: { full: ".end_when(hopper_full)", beam: ".end_when(beam_broken)" },
    cpp: { full: ".end_when(hopperFull)", beam: ".end_when(beamBroken)" },
  };
  const legs = (until: Partial<PathProject["waypoints"][number]>): PathProject => ({
    ...structuredClone(DEPOT_RUN), rotTargets: [], constraintZones: [], waypoints: [
      { x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 3, y: 1, heading: "any", ...until }, { x: 4, y: 2, heading: "any" },
    ],
  });
  const source = (doc: PathProject, lang: CodeLang) => {
    const result = emitDocumentCode("path", doc, lang, { effects: EFFECTS, sensors: SENSORS });
    if (!result.ok) throw new Error(JSON.stringify(result.issues));
    return authoredRegion(result.regions).text;
  };

  it.each(LANGS)("round-trips a leg that ends on a sensor, and reads the sensor back from new code, in %s", (lang) => {
    const doc = legs({ untilSensor: "full" });
    const code = source(doc, lang);
    expect(code).toContain(EXPECTED[lang].full);
    const parsed = parsePathCode(code, lang, { current: doc, effects: EFFECTS, sensors: SENSORS });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.waypoints).toEqual(doc.waypoints);
    const imported = parsePathCode(code, lang, { current: { ...doc, waypoints: [] }, effects: EFFECTS, sensors: SENSORS });
    expect(imported.ok, JSON.stringify(imported)).toBe(true);
    if (imported.ok) {
      expect(imported.doc.waypoints[1].untilSensor).toBe("full");
      expect(imported.doc.waypoints[1].until).toBeUndefined();
    }
  });

  it.each(LANGS)("an edited end condition picks the sensor with that code name, or keeps the name typed, in %s", (lang) => {
    const doc = legs({ untilSensor: "full" });
    const code = source(doc, lang);
    const toBeam = parsePathCode(code.replace(EXPECTED[lang].full, EXPECTED[lang].beam), lang, { current: doc, effects: EFFECTS, sensors: SENSORS });
    expect(toBeam.ok, JSON.stringify(toBeam)).toBe(true);
    if (toBeam.ok) expect(toBeam.doc.waypoints[1]).toEqual({ x: 3, y: 1, heading: "any", untilSensor: "beam" });
    const endWhen = lang === "java" ? ".endWhen" : ".end_when";
    const typed = parsePathCode(code.replace(EXPECTED[lang].full, `${endWhen}(atSpeed)`), lang, { current: doc, effects: EFFECTS, sensors: SENSORS });
    expect(typed.ok, JSON.stringify(typed)).toBe(true);
    if (typed.ok) expect(typed.doc.waypoints[1]).toEqual({ x: 3, y: 1, heading: "any", until: "atSpeed" });
    const removed = parsePathCode(code.replace(EXPECTED[lang].full, ""), lang, { current: doc, effects: EFFECTS, sensors: SENSORS });
    expect(removed.ok, JSON.stringify(removed)).toBe(true);
    if (removed.ok) expect(removed.doc.waypoints[1]).toEqual({ x: 3, y: 1, heading: "any" });
  });

  it.each(LANGS)("a typed code name stays typed while the code still says it, in %s", (lang) => {
    const doc = legs({ until: "beamBroken" });
    const code = source(doc, lang);
    const parsed = parsePathCode(code, lang, { current: doc, effects: EFFECTS, sensors: SENSORS });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.waypoints).toEqual(doc.waypoints);
  });

  it("reads a name no sensor has back as a typed name in every language, a Java method as name()", () => {
    const doc = legs({ untilSensor: "full" });
    const read = (code: string, lang: CodeLang) => {
      const parsed = parsePathCode(code, lang, { current: doc, effects: EFFECTS, sensors: SENSORS });
      expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
      return parsed.ok ? parsed.doc.waypoints[1] : undefined;
    };
    const fromLambda = read(source(doc, "java").replace("() -> hopperFull()", "() -> atSpeed()"), "java");
    expect(fromLambda).toEqual({ x: 3, y: 1, heading: "any", until: "atSpeed()" });
    expect(read(source(doc, "java").replace("() -> hopperFull()", "atSpeed"), "java")).toEqual({ x: 3, y: 1, heading: "any", until: "atSpeed" });
    expect(read(source(doc, "python").replace(EXPECTED.python.full, ".end_when(at_speed)"), "python")).toEqual({ x: 3, y: 1, heading: "any", until: "at_speed" });
    expect(read(source(doc, "cpp").replace(EXPECTED.cpp.full, ".end_when(atSpeed)"), "cpp")).toEqual({ x: 3, y: 1, heading: "any", until: "atSpeed" });
    const withoutSensors = parsePathCode(source(doc, "java"), "java", { current: { ...doc, waypoints: [] }, effects: EFFECTS });
    expect(withoutSensors.ok && withoutSensors.doc.waypoints[1].until).toBe("hopperFull()");
  });

  it.each(LANGS)("writes a typed Java method name back as the same lambda, and as the name in other languages, in %s", (lang) => {
    const doc = legs({ until: "atSpeed()" });
    const code = source(doc, lang);
    expect(code).toContain(lang === "java" ? ".endWhen(() -> atSpeed())" : ".end_when(atSpeed)");
    const parsed = parsePathCode(code, lang, { current: doc, effects: EFFECTS, sensors: SENSORS });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.waypoints).toEqual(doc.waypoints);
    const imported = parsePathCode(code, lang, { current: { ...doc, waypoints: [] }, effects: EFFECTS, sensors: SENSORS });
    expect(imported.ok && imported.doc.waypoints[1].until).toBe(lang === "java" ? "atSpeed()" : "atSpeed");
  });

  it.each(LANGS)("an auto that drives the path writes its sensor, and a missing code name blocks that language only, in %s", (lang) => {
    const path = legs({ untilSensor: "full" });
    const auto: AutoProject = { ...structuredClone(DEPOT_SWEEP), root: { ...DEPOT_SWEEP.root, children: [{ kind: "composer", id: "drive", composerId: path.id }] } };
    const lookup = { ...AUTO_LOOKUP, composer: (id: string) => id === path.id ? path : AUTO_LOOKUP.composer(id), sensors: SENSORS };
    const result = emitDocumentCode("auto", auto, lang, { auto: lookup });
    expect(result.ok, JSON.stringify(result)).toBe(true);
    if (result.ok) expect(result.full).toContain(EXPECTED[lang].full);
    const partial = buildSensorLookup([{ id: "full", label: "Hopper full", codeRefs: { java: "hopperFull()", python: "", cpp: "hopperFull" } }]);
    const blocked = emitDocumentCode("auto", auto, lang, { auto: { ...lookup, sensors: partial } });
    if (lang === "python") {
      expect(blocked).toMatchObject({ ok: false, issues: [expect.objectContaining({ code: "sensor-reference",
        message: "Depot Run: Waypoint 1: The sensor Hopper full has no Python code name. Set it in Sensors to export Python code." })] });
    } else expect(blocked.ok).toBe(true);
  });

  it.each(LANGS)("refuses an auto whose path has an unsafe typed End when with the path export's issue, in %s", (lang) => {
    const path = { ...legs({ until: "a.b" }), id: "unsafe", name: "Unsafe run" };
    const pathResult = emitDocumentCode("path", path, lang, { effects: EFFECTS, sensors: SENSORS });
    expect(pathResult.ok).toBe(false);
    if (pathResult.ok) return;
    const auto: AutoProject = { ...structuredClone(DEPOT_SWEEP), root: { ...DEPOT_SWEEP.root, children: [{ kind: "composer", id: "drive", composerId: path.id }] } };
    let result: ReturnType<typeof emitDocumentCode> | undefined;
    expect(() => { result = emitDocumentCode("auto", auto, lang, { auto: { ...AUTO_LOOKUP, composer: (id) => id === path.id ? path : AUTO_LOOKUP.composer(id), sensors: SENSORS } }); })
      .not.toThrow();
    expect(pathResult.issues[0].message).toBe("Waypoint 1: Unsafe end-when predicate identifier 'a.b'. Use a plain name, or a Java method's name followed by ().");
    expect(result).toMatchObject({ ok: false, issues: [expect.objectContaining({
      code: "unsafe-name", ownerId: path.id, language: lang, message: `Unsafe run: ${pathResult.issues[0].message}`,
      key: "unsafe\u0000unsafe-name\u0000waypoints.1.until",
    })] });
    expect(result).not.toHaveProperty("full");
    expect(result).toHaveProperty("authored.text", expect.stringContaining(lang === "python" ? ".drive(unsafe_run)" : ".drive(unsafeRun)"));
  });

  it("names the path in each auto-level sensor issue, so two paths' issues stay apart", () => {
    const first = { ...legs({ untilSensor: "full" }), id: "first", name: "First run" };
    const second = { ...legs({ untilSensor: "full" }), id: "second", name: "Second run" };
    const auto: AutoProject = { ...structuredClone(DEPOT_SWEEP), root: { ...DEPOT_SWEEP.root, children: [
      { kind: "composer", id: "drive-first", composerId: first.id }, { kind: "composer", id: "drive-second", composerId: second.id },
    ] } };
    const partial = buildSensorLookup([{ id: "full", label: "Hopper full", codeRefs: { java: "hopperFull()", python: "", cpp: "hopperFull" } }]);
    const paths: Record<string, PathProject> = { first, second };
    const blocked = emitDocumentCode("auto", auto, "python", { auto: { ...AUTO_LOOKUP, composer: (id) => paths[id], sensors: partial } });
    expect(blocked.ok).toBe(false);
    if (blocked.ok) return;
    expect(blocked.issues.map((issue) => issue.message)).toEqual([
      "First run: Waypoint 1: The sensor Hopper full has no Python code name. Set it in Sensors to export Python code.",
      "Second run: Waypoint 1: The sensor Hopper full has no Python code name. Set it in Sensors to export Python code.",
    ]);
  });
});

it.each(LANGS)("refuses the removed narrow-turn switch and points at Rotation Locks in %s", (lang) => {
  const doc: PathProject = { ...structuredClone(DEPOT_RUN), waypoints: [
    { x: 2, y: 4, heading: { fixedRad: 0 } },
    { x: 7, y: 4, heading: "any" },
  ], rotTargets: [], constraintZones: [] };
  const code = authoredRegion(emitted("path", doc, lang).regions).text;
  const method = lang === "java" ? "noNarrowTurns" : "no_narrow_turns";
  const lock = lang === "java" ? ".rotationLock(position)" : ".rotation_lock(position)";
  const key = lang === "java" ? ".rotationKey(position)" : ".rotation_key(position)";
  const timing = lang === "cpp" ? "tempo::TurnTiming::Before" : "TurnTiming.BEFORE";
  for (const call of [`.${method}()`, `.${method}(${timing})`]) {
    const withSwitch = code.replace(/(\.to\([^;\n]*\))(?![\s\S]*\.to\()/, `$1${call}`);
    expect(withSwitch).toContain(call);
    const parsed = parsePathCode(withSwitch, lang, { current: doc, effects: new Map() });
    expect(parsed.ok).toBe(false);
    if (parsed.ok) continue;
    const message = JSON.stringify(parsed);
    expect(message).toContain(`.${method}() was removed`);
    expect(message).toContain(lock);
    expect(message).toContain(key);
  }
});

describe("the route name", () => {
  const route = (name: string): PathProject => ({ ...structuredClone(DEPOT_RUN), name, waypoints: [
    { x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 3, y: 1, heading: "any" },
  ], rotTargets: [], constraintZones: [] });
  const named = (name: string, lang: CodeLang) => `${lang === "cpp" ? "::" : "."}named(${JSON.stringify(name)})`;
  const codeOf = (doc: PathProject, lang: CodeLang) => authoredRegion(emitted("path", doc, lang).regions).text;
  /** the path's Composer with the codegen switch that writes `Composer.named(...)` on. */
  const namedCodeOf = (doc: PathProject, lang: CodeLang) =>
    composerDefinitionBlock(doc, "depotRun", lang, EFFECTS, undefined, undefined, {}, true).text;

  it.each(LANGS)("is left out of a path's code, which keeps the path off the chooser, in %s", (lang) => {
    const doc = route("Depot Run");
    const code = codeOf(doc, lang);
    expect(code).not.toMatch(/(?:::|\.)named\(/);
    const parsed = parsePathCode(code, lang, { current: route("Kept"), effects: new Map() });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.name).toBe("Kept");
  });

  it.each(LANGS)("is left out of an auto's code and the autos file, where the Setlist names the auto, in %s", (lang) => {
    const auto = emitted("auto", BACK_OUT_AUTO, lang).full;
    expect(auto).toMatch(lang === "cpp" ? /::start_at\(/ : /\.start_?[aA]t\(/);
    expect(auto).not.toMatch(/\bComposer\s*(?:::|\.)named\(/);
    expect(auto).toContain(`Setlist${lang === "cpp" ? "::" : "."}named(${JSON.stringify(BACK_OUT_AUTO.name)})`);
    const ir = buildAutoCodegenIr(BACK_OUT_AUTO, AUTO_LOOKUP, lang);
    if (!ir.ok) throw new Error(JSON.stringify(ir.issues));
    const unnamed = emitAutoCodegenIr(ir.value, lang);
    if (!unnamed.ok) throw new Error(JSON.stringify(unnamed.issues));
    expect(unnamed.value.source).not.toMatch(/\bComposer\s*(?:::|\.)named\(/);
    const switched = emitAutoCodegenIr(ir.value, lang, undefined, {}, true);
    if (!switched.ok) throw new Error(JSON.stringify(switched.issues));
    expect(switched.value.source).toContain(named(BACK_OUT.name, lang));
  });

  it.each(LANGS)("comes before startAt when switched on and reads back as the path's name in %s", (lang) => {
    const doc = route("Two \"Piece\" \\ Auto");
    const lines = namedCodeOf(doc, lang).split("\n");
    expect(lines[1].trim()).toBe(named(doc.name, lang));
    expect(lines[2].trim()).toMatch(/^\.start_?[aA]t\(/);
    const parsed = parsePathCode(lines.join("\n"), lang, { current: { ...doc, name: "Something else", waypoints: [] }, effects: new Map() });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.name).toBe(doc.name);
  });

  it.each(LANGS)("follows a rename in the editor and in the code in %s", (lang) => {
    const doc = route("Depot Run");
    const renamed = namedCodeOf({ ...doc, name: "Two Piece" }, lang);
    expect(renamed).toContain(named("Two Piece", lang));
    expect(renamed).not.toContain(named("Depot Run", lang));
    const back = parsePathCode(renamed, lang, { current: doc, effects: new Map() });
    expect(back.ok, JSON.stringify(back)).toBe(true);
    if (back.ok) {
      expect(back.doc.name).toBe("Two Piece");
      expect(back.doc.waypoints).toEqual(doc.waypoints);
    }

    const edited = parsePathCode(namedCodeOf(doc, lang).replace(named("Depot Run", lang), named("Three Piece", lang)), lang, { current: doc, effects: new Map() });
    expect(edited.ok, JSON.stringify(edited)).toBe(true);
    if (edited.ok) expect(edited.doc.name).toBe("Three Piece");
  });

  it.each(LANGS)("is left out for a blank name even when switched on in %s", (lang) => {
    expect(namedCodeOf(route("  "), lang)).not.toMatch(/(?:::|\.)named\(/);
  });

  it.each(LANGS)("refuses a name that is not one quoted string before startAt in %s", (lang) => {
    const doc = route("Depot Run");
    const code = namedCodeOf(doc, lang);
    const to = ".to(3, 1)";
    expect(code).toContain(to);
    const cases: [string, RegExp][] = [
      [code.replace(named("Depot Run", lang), ".named(routeName)"), /route name should be a quoted string/i],
      [code.replace(named("Depot Run", lang), ".named(\"A\", \"B\")"), /named/i],
      [code.replace(named("Depot Run", lang), ".named()"), /named/i],
      [code.replace(named("Depot Run", lang), ".named(\"\")"), /can't be empty/i],
      [code.replace(named("Depot Run", lang), `${named("A", lang)}\n    .named("B")`), /expected a start pose/i],
      [codeOf(doc, lang).replace(to, `.named("Early")\n    ${to}`), /doesn't understand `\.named\(`/i],
      [code.replace(named("Depot Run", lang), "").replace(lang === "cpp" ? ".start_at(" : ".startAt(", lang === "cpp" ? "::start_at(" : ".startAt(")
        .replace(to, `${to}\n        .named("Late")`), /doesn't understand `\.named\(`/i],
    ];
    for (const [text, message] of cases) {
      const parsed = parsePathCode(text, lang, { current: doc, effects: new Map() });
      expect(parsed.ok, text).toBe(false);
      if (!parsed.ok) expect(String(parsed.message), text).toMatch(message);
    }
  });
});

it.each(LANGS)("round-trips Rotation Locks and Keys across legs in %s", (lang) => {
  const doc: PathProject = { ...structuredClone(DEPOT_RUN), waypoints: [
    { x: 2, y: 4, heading: { fixedRad: 0 } },
    { x: 5, y: 4, heading: "any" },
    { x: 8, y: 4, heading: "any" },
    { x: 11, y: 4, heading: { fixedRad: 1 } },
  ], rotTargets: [
    { id: "key", kind: "key", segment: 3, at: 0.4 },
    { id: "turn", kind: "angle", segment: 1, at: 0.2, rad: 0.8 },
    { id: "lock", kind: "lock", segment: 1, at: 0.5 },
    { id: "again", kind: "lock", segment: 3, at: 0.9 },
  ], constraintZones: [] };
  const code = authoredRegion(emitted("path", doc, lang).regions).text;
  const [lock, key] = lang === "java" ? ["rotationLock", "rotationKey"] : ["rotation_lock", "rotation_key"];
  expect(code).toContain(`.${lock}(0.5)`);
  expect(code.indexOf(`.${key}(0.4)`)).toBeLessThan(code.indexOf(`.${lock}(0.9)`));
  expect(code.indexOf(`.${lock}(0.5)`)).toBeLessThan(code.indexOf(".to(8"));
  const imported = parsePathCode(code, lang, { current: { ...doc, waypoints: [], rotTargets: [] }, effects: new Map() });
  expect(imported.ok, JSON.stringify(imported)).toBe(true);
  if (!imported.ok) return;
  const markers = (imported.doc.rotTargets ?? []).filter((r) => r.kind === "lock" || r.kind === "key")
    .map(({ segment, at, kind }) => ({ segment, at, kind }));
  expect(markers).toEqual([
    { segment: 1, at: 0.5, kind: "lock" },
    { segment: 3, at: 0.4, kind: "key" },
    { segment: 3, at: 0.9, kind: "lock" },
  ]);
  // a second import keeps the markers' ids
  const again = parsePathCode(code, lang, { current: imported.doc, effects: new Map() });
  expect(again.ok).toBe(true);
  if (again.ok) expect(again.doc.rotTargets).toEqual(imported.doc.rotTargets);
  const outside = parsePathCode(code.replace(`.${lock}(0.5)`, `.${lock}(1.5)`), lang, { current: imported.doc, effects: new Map() });
  expect(outside.ok).toBe(false);
  if (!outside.ok) expect(JSON.stringify(outside)).toMatch(/from 0 to 1; got 1\.5/);
});

describe("rotation targets and aims", () => {
  /** every marker form, a saved-pose aim and a Face point heading, on three legs. */
  const ROTATIONS: PathProject = quantizeDocument({
    ...structuredClone(DEPOT_RUN), id: "rotations", name: "Rotations", rotTargets: [], constraintZones: [],
    waypoints: [
      { x: 1, y: 1, heading: { fixedRad: 0 } },
      { x: 4, y: 1, heading: "any" },
      { x: 7, y: 2, heading: { fixedRad: 1.2 } },
      { x: 9, y: 4, heading: { facePoint: { x: 12, y: 6 } } },
    ],
  });
  ROTATIONS.rotTargets = [
    { id: "turn", kind: "angle", segment: 1, at: 0.25, rad: 0.7854 },
    { id: "capped", kind: "angle", segment: 1, at: 0.6, rad: -2.0944, turnRateRadPerSec: 3.1416 },
    { id: "whole", kind: "aim", segment: 1, at: 0, until: 1, aimX: 8, aimY: 6 },
    { id: "open", kind: "aim", segment: 2, at: 0.3, until: 1, aimX: 0.5, aimY: 5.5, poseId: "speaker" },
    { id: "window", kind: "aim", segment: 2, at: 0.2, until: 0.65, aimX: 3, aimY: 7, turnRateRadPerSec: 2 },
    { id: "kept", kind: "aim", segment: 2, at: 0, until: 1, aimX: 6, aimY: 0 },
    { id: "late", kind: "aim", segment: 3, at: 0.5, until: 0.9, aimX: 10, aimY: 1 },
  ];

  const source = (doc: PathProject, lang: CodeLang, angleUnit: "rad" | "deg") =>
    composerDefinitionBlock(doc, "rotations", lang, EFFECTS, undefined, undefined, { angleUnit }).text;

  it.each(LANGS.flatMap((lang) => (["rad", "deg"] as const).map((angleUnit) => ({ lang, angleUnit }))))(
    "every form reads back to the same markers in $lang with $angleUnit angles", ({ lang, angleUnit }) => {
      const code = source(ROTATIONS, lang, angleUnit);
      const parsed = parsePathCode(code, lang, { current: ROTATIONS, effects: EFFECTS });
      expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
      if (!parsed.ok) return;
      expect(parsed.doc.rotTargets).toEqual(ROTATIONS.rotTargets);
      expect(parsed.doc.waypoints.map((w) => w.heading)).toEqual(ROTATIONS.waypoints.map((w) => w.heading));
    });

  it.each(LANGS.flatMap((lang) => (["rad", "deg"] as const).map((angleUnit) => ({ lang, angleUnit }))))(
    "a fresh import in $lang with $angleUnit angles reads each form's own meaning", ({ lang, angleUnit }) => {
      const code = source(ROTATIONS, lang, angleUnit);
      const parsed = parsePathCode(code, lang, { current: { ...ROTATIONS, waypoints: [], rotTargets: undefined }, effects: EFFECTS });
      expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
      if (!parsed.ok) return;
      const markers = parsed.doc.rotTargets!.map(({ id: _id, ...marker }) => marker);
      // with no Face point there to match, `aimTarget(point)` is an aim marker over the whole leg.
      expect(parsed.doc.waypoints[1].heading).toBe("any");
      expect(markers).toEqual([
        { kind: "angle", segment: 1, at: 0.25, rad: 0.7854 },
        { kind: "angle", segment: 1, at: 0.6, rad: -2.0944, turnRateRadPerSec: 3.1416 },
        { kind: "aim", segment: 1, at: 0, until: 1, aimX: 8, aimY: 6 },
        { kind: "aim", segment: 2, at: 0.3, until: 1, aimX: 0.5, aimY: 5.5 },
        { kind: "aim", segment: 2, at: 0.2, until: 0.65, aimX: 3, aimY: 7, turnRateRadPerSec: 2 },
        // an aim from 0 on a leg that keeps its fixed end heading is written `(0, point)`.
        { kind: "aim", segment: 2, at: 0, until: 1, aimX: 6, aimY: 0 },
        { kind: "aim", segment: 3, at: 0.5, until: 0.9, aimX: 10, aimY: 1 },
        { kind: "aim", segment: 3, at: 0, until: 1, aimX: 12, aimY: 6 },
      ]);
      expect(parsed.doc.waypoints[2].heading).toEqual({ fixedRad: 1.2 });
      expect(parsed.doc.waypoints[3].heading).toBe("any");
    });

  it.each(LANGS)("`aimTarget(point)` stays a Face point heading, moved, only on a waypoint that has one in %s", (lang) => {
    const code = source(ROTATIONS, lang, "rad");
    const read = (heading: PathProject["waypoints"][number]["heading"]) => {
      const current = { ...ROTATIONS, waypoints: ROTATIONS.waypoints.map((w, i) => i === 3 ? { ...w, heading } : w) };
      const parsed = parsePathCode(code, lang, { current, effects: EFFECTS });
      expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
      if (!parsed.ok) throw new Error("the generated code parses");
      return { heading: parsed.doc.waypoints[3].heading,
        whole: parsed.doc.rotTargets!.filter((target) => target.segment === 3 && target.at === 0).map(({ id: _id, ...marker }) => marker) };
    };
    // a Face point edited in code moves the waypoint's heading.
    expect(read({ facePoint: { x: 1, y: 1 } })).toEqual({ heading: { facePoint: { x: 12, y: 6 } }, whole: [] });
    // a waypoint with no Face point gains an aim marker instead.
    expect(read("any")).toEqual({ heading: "any", whole: [{ kind: "aim", segment: 3, at: 0, until: 1, aimX: 12, aimY: 6 }] });
  });

  it.each(LANGS)("a moved aim point leaves its saved pose in %s", (lang) => {
    const code = source(ROTATIONS, lang, "rad").replace(/0\.5(\}?, (?:tempo::wpilib::units::meter_t\{)?5\.5)/, "1.5$1");
    const parsed = parsePathCode(code, lang, { current: ROTATIONS, effects: EFFECTS });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.rotTargets!.find((target) => target.id === "open")).toMatchObject({ aimX: 1.5, poseId: null });
  });

  const leg = (lang: CodeLang, options: string) => lang === "cpp"
    ? `auto rotations = tempo::Composer::start_at(tempo::Pose2d{1, 1, 0})\n    .to(4, 1)\n        ${options};`
    : lang === "python"
      ? `rotations = (Composer.start_at(Pose2d(1, 1, 0))\n    .to(4, 1)\n        ${options})`
      : `Composer rotations = Composer.startAt(new Pose2d(1, 1, 0))\n    .to(4, 1)\n        ${options};`;
  const read = (lang: CodeLang, options: string) => parsePathCode(leg(lang, options), lang, { current: ROTATIONS, effects: EFFECTS });
  const quarter = { kind: "angle", segment: 1, at: 0.5, rad: 0.7854 };

  it.each([
    ["java", ".rotationTarget(0.5, Rotation2d.fromDegrees(45))"],
    ["java", ".rotationTarget(0.5, Rotations.of(0.125))"],
    ["java", ".rotationTarget(0.5, Degrees.of(45))"],
    ["java", ".rotationTarget(0.5, new Rotation2d(0.7854))"],
    ["python", ".rotation_target(0.5, math.radians(45))"],
    ["python", ".rotation_target(0.5, Rotation2d.fromDegrees(45))"],
    ["cpp", ".rotation_target(0.5, 45_deg)"],
    ["cpp", ".rotation_target(0.5, units::degree_t{45})"],
    ["cpp", ".rotation_target(0.5, units::radian_t{units::degree_t{45}}.value())"],
    ["cpp", ".rotation_target(0.5, tempo::angles::deg(45))"],
  ] as const)("reads a heading spelled in %s as %s", (lang, options) => {
    const parsed = read(lang, options);
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.rotTargets!.map(({ id: _id, ...marker }) => marker)).toEqual([quarter]);
  });

  it.each([
    ["java", ".rotationTarget(0.5, 0.7854, RadiansPerSecond.of(2))", 2],
    ["java", ".rotationTarget(0.5, 0.7854, RotationsPerSecond.of(0.5))", 3.1416],
    ["python", ".rotation_target(0.5, 0.7854, turn_rate=2)", 2],
    ["cpp", ".rotation_target(0.5, 0.7854, tempo::rates::rad_per_sec(2))", 2],
    ["cpp", ".rotation_target(0.5, 0.7854, units::degrees_per_second_t{180})", 3.1416],
  ] as const)("reads a turn rate spelled in %s as %s", (lang, options, rate) => {
    const parsed = read(lang, options);
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.rotTargets![0].turnRateRadPerSec).toBe(rate);
  });

  it("reads a Pose2d as the point to aim at, and a rate after the point", () => {
    const parsed = read("java", ".aimTarget(0.1, new Pose2d(3, 4, new Rotation2d(1)), DegreesPerSecond.of(90))");
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.rotTargets!.map(({ id: _id, ...marker }) => marker))
      .toEqual([{ kind: "aim", segment: 1, at: 0.1, until: 1, aimX: 3, aimY: 4, turnRateRadPerSec: 1.5708 }]);
  });

  it.each([
    ["java", ".facing(Aim.toward(new Translation2d(2, 5)))", /`\.facing\(\.\.\.\)` was replaced by \.rotationTarget/],
    ["java", ".holdHeading()", /`\.holdHeading\(\.\.\.\)` was replaced by \.rotationTarget\(fraction, heading\) and \.aimTarget\(point\)/],
    ["python", ".hold_heading()", /`\.hold_heading\(\.\.\.\)` was replaced/],
    ["cpp", ".facing(tempo::Aim::heading(1).from(0.5))", /was replaced by \.rotationTarget/],
    ["java", ".aimTarget(Aim.toward(new Translation2d(2, 5)))", /`Aim\.toward\(\.\.\.\)` was replaced/],
    ["java", ".rotationTarget(1.5, 0)", /position is a fraction of the way to the waypoint, from 0 to 1; got 1\.5/],
    ["java", ".aimTarget(0.6, 0.4, new Translation2d(2, 5))", /window must start before it ends; got 0\.6 to 0\.4/],
    ["java", ".aimTarget(0.6)", /takes a point to aim at/],
    ["java", ".rotationTarget(0.5, 0, -1)", /turn rate must be positive/],
  ] as const)("refuses %s `%s` with a message that says what to write", (lang, options, message) => {
    const parsed = read(lang, options);
    expect(parsed.ok).toBe(false);
    if (!parsed.ok) expect(parsed.message).toMatch(message);
  });

  it("refuses an Aim heading on .to(...) with the same message", () => {
    const parsed = parsePathCode("Composer rotations = Composer.startAt(new Pose2d(1, 1, 0))\n    .to(4, 1, Aim.toward(new Translation2d(2, 5)));",
      "java", { current: ROTATIONS, effects: EFFECTS });
    expect(parsed).toMatchObject({ ok: false, message: expect.stringMatching(/`Aim\.toward\(\.\.\.\)` was replaced by \.rotationTarget/) });
  });
});
