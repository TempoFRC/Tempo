import { quantizeDocument } from "../units/documentPrecision";
import { afterEach, describe, expect, it } from "vitest";
import { composerNumber, generateAutoCode, generatePathSource } from "./codegen";
import { parsePathCode } from "./lowerComposer";
import { AUTO_LOOKUP } from "./testFixtures";
import type { CodeLang } from "./types";
import type { AutoProject, PathProject } from "../workspace/projectStore";
import { configuredRobotLimits, pathLegLimits, presetLimits, resolvedPathLimits } from "../features/paths/pathLimits";
import { deriveConstraints } from "../features/robot/deriveConstraints";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { buildRoutedPlanRequest } from "../planner/buildRoutedPlanRequest";
import { nativeSpeedLimits } from "./composerLimits";

const LANGUAGES = ["java", "python", "cpp"] as const;
const path = (): PathProject => ({
  id: "sticky", name: "Sticky", createdAt: 0, updatedAt: 0,
  maxV: 4, maxA: 3, maxC: 8, fieldLen: 16, fieldWid: 8,
  waypoints: [
    { x: 0, y: 0, heading: { fixedRad: 0 } },
    { x: 2, y: 0, heading: "any", maxVel: 2, maxAccel: 1, maxCentripetal: 4 },
    { x: 4, y: 0, heading: "any", inheritLimits: true },
    { x: 6, y: 0, heading: "any", maxVel: 3, maxAccel: 2, maxCentripetal: 6 },
    { x: 8, y: 0, heading: "any", inheritLimits: true },
  ],
});
const noEffects = new Map();
const settings = useSettingsStore.getState();
const robotConfig = useRobotStore.getState().config;
afterEach(() => { useSettingsStore.setState(settings); useRobotStore.setState({ config: robotConfig }); });
const caps = (doc: PathProject) => pathLegLimits(doc).slice(1).map(({ maxV, maxA, maxC, endVel }) => [maxV, maxA, maxC, endVel]);
const full = (lang: CodeLang, args: string) => lang === "java" ? `.limits(new TrajectoryConstraints(${args}))`
  : lang === "python" ? `.limits(TrajectoryConstraints(${args}))` : `.limits(tempo::TrajectoryConstraints{${args}})`;

describe.each(LANGUAGES)("forward Composer limits in %s", (lang) => {
  it("emits changed SI limits before the destination and includes them in its selected range", () => {
    const doc = path();
    const generated = generatePathSource(doc, lang);
    const source = generated.source;
    expect(source.match(/\.limits\(/g)).toHaveLength(2);
    expect(source).not.toContain(".limits(4, 3, 8)");
    expect(source).toContain("    .limits(2, 1, 4)\n    .to(2, 0)\n    .to(4, 0)");
    expect(source).toContain("    .limits(3, 2, 6)\n    .to(6, 0)\n    .to(8, 0)");
    expect(source).not.toContain("TrajectoryConstraints");
    const range = generated.regions[0].lines!["3"];
    expect(source.split("\n").slice(range.from, range.to + 1)).toEqual(["    .limits(3, 2, 6)", "    .to(6, 0)"]);
    const parsed = parsePathCode(source, lang, { current: doc, effects: noEffects });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) {
      expect(parsed.doc).toEqual(doc);
      expect(parsed.lines).toEqual(generated.regions[0].lines);
    }
  });

  it("imports compact changes with forward persistence and exports identical effective caps", () => {
    const current = path();
    const source = generatePathSource(current, lang).source.replace(".limits(2, 1, 4)", ".limits(1.5, 0.7, 2.5)");
    const parsed = parsePathCode(source, lang, { current, effects: noEffects });
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    expect(caps(parsed.doc)).toEqual([[1.5, 0.7, 2.5, 0], [1.5, 0.7, 2.5, 0], [3, 2, 6, 0], [3, 2, 6, 0]]);
    expect(parsed.doc.waypoints[2].inheritLimits).toBe(true);
    const exported = generatePathSource(parsed.doc, lang);
    expect(exported.source).toBe(source);
    expect(parsePathCode(exported.source, lang, { current: parsed.doc, effects: noEffects })).toMatchObject({ ok: true, lines: exported.regions[0].lines });
  });

  it("applies three distinct caps to three successive destinations", () => {
    const current = path();
    const source = generatePathSource(current, lang).source.replace(".to(4, 0)", ".limits(2.5, 1.5, 5)\n    .to(4, 0)");
    const parsed = parsePathCode(source, lang, { current, effects: noEffects });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(caps(parsed.doc)).toEqual([[2, 1, 4, 0], [2.5, 1.5, 5, 0], [3, 2, 6, 0], [3, 2, 6, 0]]);
  });

  it("omits inherited numeric defaults, including custom project defaults", () => {
    useSettingsStore.setState({ autoPathLimits: false, maxV: 3.2, maxA: 1.7, maxC: 4.8 });
    const doc = { ...path(), robotLimits: true,
      waypoints: path().waypoints.map(({ maxVel, maxAccel, maxCentripetal, ...waypoint }) => waypoint) };
    expect(resolvedPathLimits(doc)).toEqual({ maxV: 3.2, maxA: 1.7, maxC: 4.8 });
    const source = generatePathSource(doc, lang).source;
    expect(source).not.toContain(".limits(");
    expect(source).not.toContain(".speed(");
    expect(parsePathCode(source, lang, { current: doc, effects: noEffects })).toMatchObject({ ok: true, doc });
  });

  it("keeps mixed calculated and manual defaults consistent in preview and code round trips", () => {
    useSettingsStore.setState({ autoPathLimits: { maxV: false, maxA: true, maxC: true }, maxV: 2.3, maxA: 1, maxC: 1 });
    const doc = { ...path(), robotLimits: true,
      waypoints: path().waypoints.map(({ maxVel, maxAccel, maxCentripetal, ...waypoint }) => waypoint) };
    const hardware = deriveConstraints(useRobotStore.getState().config);
    const expected = quantizeDocument({ maxV: 2.3, maxA: hardware.maxAccelerationMps2, maxC: hardware.maxCentripetalMps2 });
    expect(resolvedPathLimits(doc)).toEqual(quantizeDocument(expected));
    expect(buildRoutedPlanRequest(doc).constraints).toMatchObject({
      max_velocity_mps: expected.maxV, max_acceleration_mps2: expected.maxA, max_centripetal_mps2: expected.maxC,
    });
    const source = generatePathSource(doc, lang).source;
    expect(source).not.toContain(".limits(");
    const parsed = parsePathCode(source, lang, { current: doc, effects: noEffects });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) {
      expect(parsed.doc).toEqual(doc);
      expect(buildRoutedPlanRequest(parsed.doc)).toEqual(buildRoutedPlanRequest(doc));
    }
  });

  it.each([undefined, false, true])("omits matching configured limits with inheritance %s", (robotLimits) => {
    useSettingsStore.setState({ autoPathLimits: false, maxV: 3.2, maxA: 1.7, maxC: 4.8 });
    const doc: PathProject = { ...path(), maxV: 3.2, maxA: 1.7, maxC: 4.8,
      ...(robotLimits === undefined ? {} : { robotLimits }),
      waypoints: path().waypoints.map(({ maxVel, maxAccel, maxCentripetal, ...waypoint }) => waypoint) };
    const generated = generatePathSource(doc, lang);
    expect(generated.source).not.toContain(".limits(");
    const parsed = parsePathCode(generated.source, lang, { current: doc, effects: noEffects });
    expect(parsed).toMatchObject({ ok: true, lines: generated.regions[0].lines });
    if (parsed.ok) expect(parsed.doc).toStrictEqual(doc);
  });

  it("omits matching hardware-derived values on a custom path and explicit leg", () => {
    useSettingsStore.setState({ autoPathLimits: true });
    const defaults = resolvedPathLimits({ ...path(), robotLimits: true });
    const doc: PathProject = { ...path(), ...defaults, robotLimits: false,
      waypoints: path().waypoints.map((waypoint, index) => ({
        x: waypoint.x, y: waypoint.y, heading: waypoint.heading,
        ...(index === 1 ? { maxVel: defaults.maxV, maxAccel: defaults.maxA, maxCentripetal: defaults.maxC + Number.EPSILON * 8 }
          : { inheritLimits: true }),
      })) };
    const generated = generatePathSource(doc, lang);
    expect(generated.source).not.toContain(".limits(");
    const parsed = parsePathCode(generated.source, lang, { current: doc, effects: noEffects });
    expect(parsed).toMatchObject({ ok: true, lines: generated.regions[0].lines });
    if (parsed.ok) expect(parsed.doc).toStrictEqual(quantizeDocument(doc));
  });

  it("restores matching robot defaults after a custom leg", () => {
    useSettingsStore.setState({ autoPathLimits: false, maxV: 3.2, maxA: 1.7, maxC: 4.8 });
    const doc: PathProject = { ...path(), maxV: 3.2, maxA: 1.7, maxC: 4.8, robotLimits: false,
      waypoints: path().waypoints.map((waypoint, index) => ({
        x: waypoint.x, y: waypoint.y, heading: waypoint.heading,
        ...(index === 2 ? { maxVel: 1, maxAccel: 1, maxCentripetal: 2 } : { inheritLimits: index !== 3 }),
      })) };
    const generated = generatePathSource(doc, lang);
    expect(generated.source.match(/\.limits\(/g)).toHaveLength(2);
    expect(generated.source).toContain(".to(2, 0)\n    .limits(1, 1, 2)\n    .to(4, 0)\n    .limits(3.2, 1.7, 4.8)\n    .to(6, 0)");
    const parsed = parsePathCode(generated.source, lang, { current: doc, effects: noEffects });
    expect(parsed).toMatchObject({ ok: true, doc, lines: generated.regions[0].lines });
    if (parsed.ok) expect(caps(parsed.doc)).toEqual(caps(doc));
  });

  it("omits an override equal to the quantized robot limit", () => {
    useSettingsStore.setState({ autoPathLimits: false, maxV: 3.2004, maxA: 1.7, maxC: 4.8 });
    const doc: PathProject = { ...path(), robotLimits: true,
      waypoints: path().waypoints.map((waypoint, index) => ({
        x: waypoint.x, y: waypoint.y, heading: waypoint.heading,
        ...(index === 1 ? { maxVel: 3.2 } : { inheritLimits: true }),
      })) };
    const generated = generatePathSource(doc, lang);
    expect(generated.source).not.toContain(".limits(");
    expect(parsePathCode(generated.source, lang, { current: doc, effects: noEffects }))
      .toMatchObject({ ok: true, doc });
  });

  it("writes no limits for a path on the robot's defaults where the runtime's FULL holds a configured cap at its ceiling", () => {
    useSettingsStore.setState({ autoPathLimits: false, maxV: 4.5, maxA: 3, maxC: 20 });
    const doc = { ...path(), robotLimits: true,
      waypoints: path().waypoints.map(({ maxVel, maxAccel, maxCentripetal, ...waypoint }) => waypoint) };
    expect(deriveConstraints(useRobotStore.getState().config).maxCentripetalMps2).toBeLessThan(20);
    // the path runs the robot's Speed.FULL, which holds the 20 m/s^2 default at grip
    expect(resolvedPathLimits(doc)).toEqual({ maxV: 4.5, maxA: 3, maxC: 8.819 });
    const generated = generatePathSource(doc, lang);
    expect(generated.source).not.toContain(".limits(");
    expect(parsePathCode(generated.source, lang, { current: doc, effects: noEffects }))
      .toMatchObject({ ok: true, doc, lines: generated.regions[0].lines });
  });

  it("gives a speed level the team's default limits, written as numbers where the level does not print exactly", () => {
    useSettingsStore.setState({ autoPathLimits: false, maxV: 4.5, maxA: 1, maxC: 20 });
    const doc = path();
    doc.waypoints = doc.waypoints.map((waypoint, index) => index === 0 ? waypoint
      : index === 1 ? { x: waypoint.x, y: waypoint.y, heading: waypoint.heading, preset: "CAREFUL" }
        : { x: waypoint.x, y: waypoint.y, heading: waypoint.heading, inheritLimits: true });
    // the runtime's CAREFUL: the stated 4.5 m/s and 1 m/s^2 under its budgets, and 90% of grip
    const expected = presetLimits("CAREFUL", configuredRobotLimits());
    expect(expected).toEqual({ maxV: 4.5, maxA: 1, maxC: 7.937 });
    const generated = generatePathSource(doc, lang);
    expect(generated.source).not.toContain(".speed(");
    expect(generated.source.match(/\.limits\(/g)).toHaveLength(1);
    expect(generated.source).toContain(`.limits(${[expected.maxV, expected.maxA, expected.maxC].map(composerNumber).join(", ")})`);
    const parsed = parsePathCode(generated.source, lang, { current: doc, effects: noEffects });
    expect(parsed).toMatchObject({ ok: true, doc, lines: generated.regions[0].lines });
    if (parsed.ok) expect(parsed.doc.waypoints[1].preset).toBe("CAREFUL");
    const speed = lang === "cpp" ? ".speed(tempo::Speed::Careful)" : ".speed(Speed.CAREFUL)";
    const typed = generated.source.replace(/\.limits\([^\n]+\)/, speed);
    const imported = parsePathCode(typed, lang, { current: doc, effects: noEffects });
    expect(imported.ok).toBe(true);
    if (imported.ok) expect(pathLegLimits(imported.doc).slice(1).map((leg) => leg.maxA)).toEqual([1, 1, 1, 1]);
  });

  it("names a FULL leg Speed.FULL where stated defaults raise the runtime's Speed.FULL past the estimate", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), driveSpeedAt12V: "4.8 m/s" } });
    useSettingsStore.setState({ autoPathLimits: false, maxV: 20, maxA: 20, maxC: 20 });
    const doc = path();
    doc.waypoints = doc.waypoints.map((waypoint, index) => index === 0 ? waypoint
      : index === 1 ? { x: waypoint.x, y: waypoint.y, heading: waypoint.heading, preset: "FULL" }
        : { x: waypoint.x, y: waypoint.y, heading: waypoint.heading, inheritLimits: true });
    // a stated 20 m/s rises past the 4.8 m/s estimate to the theoretical free speed, and the
    // leg's level is that Speed.FULL
    const free = deriveConstraints(useRobotStore.getState().config).ceilings.velocityMps;
    expect(nativeSpeedLimits().maxV).toBe(free);
    expect(free).toBeGreaterThan(4.8);
    const expected = presetLimits("FULL", configuredRobotLimits());
    expect(expected.maxV).toBe(quantizeDocument({ maxV: free }).maxV);
    expect(nativeSpeedLimits().maxA.toFixed(3)).toBe(expected.maxA.toFixed(3));
    const generated = generatePathSource(doc, lang);
    expect(generated.source).not.toContain(".limits(");
    expect(generated.source).toContain(lang === "cpp" ? ".speed(tempo::Speed::Full)" : ".speed(Speed.FULL)");
    expect(parsePathCode(generated.source, lang, { current: doc, effects: noEffects }))
      .toMatchObject({ ok: true, doc, lines: generated.regions[0].lines });
  });

  it("retains inherited defaults when the first destination has an explicit override", () => {
    const doc = { ...path(), robotLimits: true };
    const generated = generatePathSource(doc, lang);
    expect(generated.source.match(/\.limits\(/g)).toHaveLength(2);
    expect(parsePathCode(generated.source, lang, { current: doc, effects: noEffects }))
      .toMatchObject({ ok: true, doc, lines: generated.regions[0].lines });
  });

  it("compares imported overrides with resolved defaults instead of stored fallback numbers", () => {
    useSettingsStore.setState({ autoPathLimits: false, maxV: 3.2, maxA: 1.7, maxC: 4.8 });
    const current = { ...path(), robotLimits: true };
    const source = generatePathSource(current, lang).source.replace(".limits(2, 1, 4)", ".limits(4, 3, 8)");
    const parsed = parsePathCode(source, lang, { current, effects: noEffects });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(caps(parsed.doc)).toEqual([[4, 3, 8, 0], [4, 3, 8, 0], [3, 2, 6, 0], [3, 2, 6, 0]]);
  });

  it("restores authored caps after a zone and keeps that restoration before the next leg", () => {
    const doc = path();
    doc.constraintZones = [{ id: "slow", name: "Slow", startT: 0.25, endT: 0.5, maxVel: 0.8, maxAccel: 0.5, maxAngVel: null }];
    doc.waypoints[3] = { ...doc.waypoints[3], inheritLimits: true };
    const generated = generatePathSource(doc, lang);
    expect(generated.source).toContain(".limits(0.8, 0.5, 4)\n    .to(4, 0)\n    .limits(2, 1, 4)\n    .to(6, 0)");
    const parsed = parsePathCode(generated.source, lang, { current: doc, effects: noEffects });
    expect(parsed).toMatchObject({ ok: true, doc, lines: generated.regions[0].lines });
  });

  it("keeps the source's capped state when an explicit zone restoration is removed", () => {
    const current = path();
    current.constraintZones = [{ id: "slow", name: "Slow", startT: 0.25, endT: 0.5, maxVel: 0.8, maxAccel: 0.5, maxAngVel: null }];
    current.waypoints[3] = { ...current.waypoints[3], inheritLimits: true };
    const source = generatePathSource(current, lang).source.replace(".to(4, 0)\n    .limits(2, 1, 4)", ".to(4, 0)");
    const parsed = parsePathCode(source, lang, { current, effects: noEffects });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(caps(parsed.doc)).toEqual([[2, 1, 4, 0], [0.8, 0.5, 4, 0], [0.8, 0.5, 4, 0], [0.8, 0.5, 4, 0]]);
  });

  it("keeps full constraints forward and sticky until compact limits reset end velocity", () => {
    const current = path();
    const source = generatePathSource(current, lang).source.replace(".limits(2, 1, 4)", full(lang, "2, 1, 4, 0, 0.5"));
    const parsed = parsePathCode(source, lang, { current, effects: noEffects });
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    expect(caps(parsed.doc)).toEqual([[2, 1, 4, 0.5], [2, 1, 4, 0.5], [3, 2, 6, 0], [3, 2, 6, 0]]);
    expect(generatePathSource(parsed.doc, lang).source).toBe(source);
  });

  it("keeps a speed preset active through unchanged following destinations", () => {
    const current = path();
    const speed = lang === "cpp" ? ".speed(tempo::Speed::Crawl)" : ".speed(Speed.CRAWL)";
    const source = generatePathSource(current, lang).source.replace(".limits(2, 1, 4)", speed);
    const parsed = parsePathCode(source, lang, { current, effects: noEffects });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(pathLegLimits(parsed.doc).slice(1).map((leg) => leg.preset ?? null))
      .toEqual(["CRAWL", "CRAWL", null, null]);
  });

  it("allows compact limits to reset a final end velocity inherited from the path", () => {
    const current = { ...path(), endVel: 0.5 };
    const source = generatePathSource(current, lang).source.replace(full(lang, "3, 2, 6, 0, 0.5"), ".limits(3, 2, 6)");
    const parsed = parsePathCode(source, lang, { current, effects: noEffects });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(caps(parsed.doc)).toEqual([[2, 1, 4, 0], [2, 1, 4, 0], [3, 2, 6, 0], [3, 2, 6, 0]]);
  });

  it("interprets post-destination object calls strictly forward", () => {
    const current = path();
    const source = generatePathSource(current, lang).source.replace(".to(2, 0)", `.to(2, 0)\n    ${full(lang, "1, 0.5, 2, 0, 0")}`);
    const parsed = parsePathCode(source, lang, { current, effects: noEffects });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(caps(parsed.doc)).toEqual([[2, 1, 4, 0], [1, 0.5, 2, 0], [3, 2, 6, 0], [3, 2, 6, 0]]);
  });

  it("reports a trailing forward limit instead of dropping it on export", () => {
    const current = path();
    const source = generatePathSource(current, lang).source.replace(".to(8, 0)", ".to(8, 0)\n    .limits(1, 1, 1)");
    expect(parsePathCode(source, lang, { current, effects: noEffects }))
      .toMatchObject({ ok: false, message: expect.stringContaining("next .to(...)") });
  });

  it("accepts zero optional steer rate and rejects unrepresentable boundary fields", () => {
    const current = path();
    const source = generatePathSource(current, lang).source;
    expect(parsePathCode(source.replace(".limits(2, 1, 4)", full(lang, "2, 1, 4, 0, 0, 0")), lang,
      { current, effects: noEffects }).ok).toBe(true);
    for (const args of ["2, 1, 4, 0.5, 0", "2, 1, 4, 0, 0, 1"]) {
      expect(parsePathCode(source.replace(".limits(2, 1, 4)", full(lang, args)), lang, { current, effects: noEffects }))
        .toMatchObject({ ok: false, unsupported: true, message: expect.stringContaining("start velocity or steer-rate") });
    }
  });

  it("shares the compact Composer helper with autos", () => {
    const doc = path();
    const auto: AutoProject = { id: "auto", name: "Auto", createdAt: 0, updatedAt: 0, startPose: null,
      root: { id: "root", kind: "group", type: "sequence", children: [{ kind: "composer", id: "run", composerId: doc.id }] } };
    const generated = generateAutoCode(auto, lang, { ...AUTO_LOOKUP, composer: (id) => id === doc.id ? doc : undefined });
    expect(generated.ok).toBe(true);
    if (generated.ok) expect(generated.value.source).toContain(".limits(2, 1, 4)\n    .to(2, 0)");
  });
});

// A route whose limits print the same as the runtime's Speed.FULL against the exported
// robot config writes no `.limits(...)`; the bindings start every route at Speed.FULL.
describe.each(LANGUAGES)("robot-default limits in %s", (lang) => {
  // A custom COF of 2.255, an 80 A stator limit and a measured 4.5 m/s: acceleration is
  // motor-limited, and grip, 2.255 * 9.81 = 22.12155 m/s^2, rounds up to the 22.122 the editor
  // stores.
  const motorLimited = () => ({ ...structuredClone(DEFAULT_ROBOT), slip: "80", wheelTread: null, cof: "2.255", autoCof: false, driveSpeedAt12V: "4.5 m/s" });
  // COF 1.17 at 80 A: grip-limited, and 1.17 * 9.81 = 11.4777 m/s^2 rounds up to 11.478.
  const gripLimited = () => ({ ...structuredClone(DEFAULT_ROBOT), slip: "80", cof: "1.17" });
  const plain = (doc: PathProject): PathProject => ({ ...doc, waypoints: doc.waypoints.map(({ x, y, heading }) => ({ x, y, heading })) });
  const roundTrip = (doc: PathProject, source: string) =>
    expect(parsePathCode(source, lang, { current: doc, effects: noEffects })).toMatchObject({ ok: true, doc });

  it.each([["the default robot", () => structuredClone(DEFAULT_ROBOT)], ["a motor-limited robot", motorLimited], ["a grip-limited robot", gripLimited]])(
    "writes no route limits for %s", (_name, robot) => {
      useRobotStore.setState({ config: robot() });
      useSettingsStore.setState({ autoPathLimits: true });
      if (robot === gripLimited) {
        expect(deriveConstraints(gripLimited()).accelerationLimiter).toBe("grip");
        expect(nativeSpeedLimits().maxC).not.toBe(resolvedPathLimits({ ...path(), robotLimits: true }).maxC);
      }
      for (const robotLimits of [true, false]) {
        const doc = plain({ ...path(), ...resolvedPathLimits({ ...path(), robotLimits: true }), robotLimits });
        const source = generatePathSource(doc, lang).source;
        expect(source).not.toContain(".limits(");
        expect(source).not.toContain(".speed(");
        roundTrip(doc, source);
      }
    });

  it("omits a motor-limited route whose runtime values differ below print precision", () => {
    const robot = { ...motorLimited(), driveSpeedAt12V: "4.45 m/s" };
    useRobotStore.setState({ config: robot });
    useSettingsStore.setState({ autoPathLimits: true });
    const defaults = resolvedPathLimits({ ...path(), robotLimits: true });
    const runtime = nativeSpeedLimits();
    expect(deriveConstraints(robot).accelerationLimiter).toBe("motor");
    expect(defaults).toMatchObject({ maxV: 4.45, maxC: 22.122 });
    expect(runtime.maxC).not.toBe(defaults.maxC);
    expect(runtime.maxA).not.toBe(defaults.maxA);
    expect(runtime.maxA.toFixed(3)).toBe(defaults.maxA.toFixed(3));
    const doc = plain({ ...path(), robotLimits: true });
    const source = generatePathSource(doc, lang).source;
    expect(source).not.toContain(".limits(");
    roundTrip(doc, source);
  });

  it("writes changed route limits", () => {
    useRobotStore.setState({ config: motorLimited() });
    useSettingsStore.setState({ autoPathLimits: true });
    const doc = plain({ ...path(), maxV: 3.5, maxA: 2.5, maxC: 6, robotLimits: false });
    const source = generatePathSource(doc, lang).source;
    expect(source.match(/\.limits\(/g)).toHaveLength(1);
    expect(source).toContain("    .limits(3.5, 2.5, 6)\n    .to(2, 0)");
    roundTrip(doc, source);
  });

  it("writes every value of a route override that changes one limit", () => {
    useRobotStore.setState({ config: motorLimited() });
    useSettingsStore.setState({ autoPathLimits: true });
    const defaults = resolvedPathLimits({ ...path(), robotLimits: true });
    const doc = plain({ ...path(), ...defaults, maxA: 3, robotLimits: false });
    const source = generatePathSource(doc, lang).source;
    expect(source.match(/\.limits\(/g)).toHaveLength(1);
    expect(source).toContain(`.limits(${defaults.maxV}, 3, ${defaults.maxC})`);
    roundTrip(doc, source);
  });

  it("writes a leg that changes one limit, then restores the robot defaults", () => {
    useRobotStore.setState({ config: motorLimited() });
    useSettingsStore.setState({ autoPathLimits: true });
    const defaults = resolvedPathLimits({ ...path(), robotLimits: true });
    const doc: PathProject = { ...path(), robotLimits: true,
      waypoints: path().waypoints.map(({ x, y, heading }, index) => ({ x, y, heading,
        ...(index === 1 ? { maxVel: 2 } : index === 2 ? { inheritLimits: true } : {}) })) };
    const source = generatePathSource(doc, lang).source;
    const restore = `.limits(${defaults.maxV}, ${defaults.maxA}, ${defaults.maxC})`;
    expect(source.match(/\.limits\(/g)).toHaveLength(2);
    expect(source).toContain(`    .limits(2, ${defaults.maxA}, ${defaults.maxC})\n    .to(2, 0)\n    .to(4, 0)\n    ${restore}\n    .to(6, 0)\n    .to(8, 0)`);
    roundTrip(doc, source);
    expect(caps(doc).map(([maxV]) => maxV)).toEqual([2, 2, 4.5, 4.5]);
  });
});

// An exported mecanum config carries no drive model, so the runtime's Speed levels
// scale its trajectory ceiling and Speed.FULL is that ceiling.
describe.each(LANGUAGES)("mecanum robot-default limits in %s", (lang) => {
  const mecanum = () => ({ ...structuredClone(DEFAULT_ROBOT), drivetrainType: "mecanum" as const, swervePreset: null });
  const plain = (doc: PathProject): PathProject => ({ ...doc, waypoints: doc.waypoints.map(({ x, y, heading }) => ({ x, y, heading })) });

  it("writes hardware-derived route limits below a hand-set ceiling", () => {
    useRobotStore.setState({ config: mecanum() });
    useSettingsStore.setState({ autoPathLimits: false, maxV: 20, maxA: 30, maxC: 30 });
    expect(nativeSpeedLimits()).toEqual({ maxV: 20, maxA: 30, maxC: 30 });
    const doc = plain({ ...path(), maxV: 5.042, maxA: 8.819, maxC: 8.819, robotLimits: false });
    const source = generatePathSource(doc, lang).source;
    expect(source.match(/\.limits\(/g)).toHaveLength(1);
    expect(source).toContain("    .limits(5.042, 8.819, 8.819)\n    .to(2, 0)");
    expect(parsePathCode(source, lang, { current: doc, effects: noEffects })).toMatchObject({ ok: true, doc });
  });

  it("writes no route limits equal to the hand-set ceiling", () => {
    useRobotStore.setState({ config: mecanum() });
    useSettingsStore.setState({ autoPathLimits: false, maxV: 20, maxA: 30, maxC: 30 });
    const doc = plain({ ...path(), robotLimits: true });
    const source = generatePathSource(doc, lang).source;
    expect(source).not.toContain(".limits(");
    expect(parsePathCode(source, lang, { current: doc, effects: noEffects })).toMatchObject({ ok: true, doc });
  });

  it("names a FULL leg Speed.FULL under a hand-set ceiling, which is the runtime's FULL", () => {
    useRobotStore.setState({ config: mecanum() });
    useSettingsStore.setState({ autoPathLimits: false, maxV: 20, maxA: 30, maxC: 30 });
    const doc = plain({ ...path(), robotLimits: true });
    doc.waypoints[1] = { ...doc.waypoints[1], preset: "FULL" };
    expect(presetLimits("FULL", configuredRobotLimits())).toMatchObject({ maxV: 20, maxA: 30, maxC: 30 });
    const source = generatePathSource(doc, lang).source;
    expect(source).toContain(`    ${lang === "cpp" ? ".speed(tempo::Speed::Full)" : ".speed(Speed.FULL)"}\n    .to(2, 0)`);
    // the legs after it go back to the path's defaults, the same ceiling
    expect(source.match(/\.limits\(/g)).toHaveLength(1);
    expect(source).toContain("    .limits(20, 30, 30)\n    .to(4, 0)");
  });
});
