// `Bias.toward(direction, reach)` as the last `.to(...)` argument: emitted in
// every language and angle unit, and read back, including the other angle and
// distance spellings each language accepts.
import { describe, expect, it } from "vitest";
import type { PathProject } from "../workspace/projectStore";
import { authoredRegion, emitDocumentCode } from "./emit";
import { parsePathCode } from "./lowerComposer";
import { AUTO_LOOKUP, BACK_OUT, BACK_OUT_AUTO } from "./testFixtures";
import type { CodeLang } from "./types";

const LANGS: readonly CodeLang[] = ["java", "python", "cpp"];
const UNITS = ["rad", "deg"] as const;

const doc: PathProject = {
  id: "biased", name: "Biased", createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [
    { id: "a", x: 2, y: 2, heading: { fixedRad: 0 } },
    { id: "b", x: 5, y: 3, heading: "any", bias: { dirRad: 0.5236, reachM: 0.8 } },
    { id: "c", x: 8, y: 6, heading: { fixedRad: 1.5708 }, bias: { dirRad: -1.5708, reachM: 0.5 } },
  ],
  rotTargets: [], constraintZones: [],
};

/** the two `.to(...)` lines each language and unit writes for `doc`. */
const EXPECTED: Record<CodeLang, Record<(typeof UNITS)[number], [string, string]>> = {
  java: {
    rad: [".to(5, 3, Bias.toward(0.5236, 0.8))", ".to(8, 6, new Rotation2d(1.5708), Bias.toward(-1.5708, 0.5))"],
    deg: [".to(5, 3, Bias.toward(Degrees.of(30), 0.8))", ".to(8, 6, Rotation2d.fromDegrees(90), Bias.toward(Degrees.of(-90), 0.5))"],
  },
  python: {
    rad: [".to(5, 3, Bias.toward(0.5236, 0.8))", ".to(8, 6, 1.5708, Bias.toward(-1.5708, 0.5))"],
    deg: [".to(5, 3, Bias.toward(math.radians(30), 0.8))", ".to(8, 6, math.radians(90), Bias.toward(math.radians(-90), 0.5))"],
  },
  cpp: {
    rad: [".to(5, 3, tempo::Bias::Toward(0.5236_rad, 0.8_m))", ".to(8, 6, 1.5708, tempo::Bias::Toward(-1.5708_rad, 0.5_m))"],
    deg: [".to(5, 3, tempo::Bias::Toward(30_deg, 0.8_m))", ".to(8, 6, tempo::angles::deg(90), tempo::Bias::Toward(-90_deg, 0.5_m))"],
  },
};

/** the start pose each language and unit writes for a start bias of 90 degrees and 0.6 m. */
const START: Record<CodeLang, Record<(typeof UNITS)[number], string>> = {
  java: {
    rad: ".startAt(new Pose2d(2, 2, new Rotation2d(0)), Bias.toward(1.5708, 0.6))",
    deg: ".startAt(new Pose2d(2, 2, Rotation2d.fromDegrees(0)), Bias.toward(Degrees.of(90), 0.6))",
  },
  python: {
    rad: ".start_at(Pose2d(2, 2, Rotation2d(0)), Bias.toward(1.5708, 0.6))",
    deg: ".start_at(Pose2d(2, 2, Rotation2d.fromDegrees(0)), Bias.toward(math.radians(90), 0.6))",
  },
  cpp: {
    rad: "}, tempo::Bias::Toward(1.5708_rad, 0.6_m))",
    deg: "}, tempo::Bias::Toward(90_deg, 0.6_m))",
  },
};

const code = (path: PathProject, lang: CodeLang, angleUnit: "rad" | "deg") => {
  const result = emitDocumentCode("path", path, lang, { angleUnit });
  if (!result.ok) throw new Error(JSON.stringify(result.issues));
  return authoredRegion(result.regions).text;
};
const read = (text: string, lang: CodeLang, current: PathProject = { ...doc, waypoints: [] }) =>
  parsePathCode(text, lang, { current, effects: new Map() });

describe.each(LANGS)("%s", (lang) => {
  it.each(UNITS)("writes the bias last on .to(...) in %s", (unit) => {
    const text = code(doc, lang, unit);
    expect(text.split("\n").filter((line) => line.trim().startsWith(".to("))).toHaveLength(2);
    for (const line of EXPECTED[lang][unit]) expect(text).toContain(line);
  });

  it.each(UNITS)("reads its own %s bias back", (unit) => {
    const text = code(doc, lang, unit);
    const same = read(text, lang, doc);
    expect(same.ok, JSON.stringify(same)).toBe(true);
    if (same.ok) expect(same.doc.waypoints).toEqual(doc.waypoints);
    const fresh = read(text, lang);
    expect(fresh.ok, JSON.stringify(fresh)).toBe(true);
    if (!fresh.ok) return;
    expect(fresh.doc.waypoints[0].bias).toBeUndefined();
    expect(fresh.doc.waypoints[1].bias!.dirRad).toBeCloseTo(0.5236, 4);
    expect(fresh.doc.waypoints[1].bias!.reachM).toBe(0.8);
    expect(fresh.doc.waypoints[2].heading).toEqual({ fixedRad: expect.closeTo(1.5708, 4) });
    expect(fresh.doc.waypoints[2].bias!.dirRad).toBeCloseTo(-1.5708, 4);
  });

  it("removing the bias from the code clears it", () => {
    const text = code(doc, lang, "rad").replace(/, (tempo::)?Bias(\.|::)[Tt]oward\([^()]*\)/g, "");
    const parsed = read(text, lang, doc);
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.waypoints.map((w) => w.bias)).toEqual([undefined, undefined, undefined]);
  });

  it("refuses a reach the core refuses, in the core's words", () => {
    const text = code(doc, lang, "rad").replace(lang === "cpp" ? "0.8_m" : ", 0.8)", lang === "cpp" ? "0_m" : ", 0)");
    const parsed = read(text, lang);
    expect(parsed.ok).toBe(false);
    if (!parsed.ok) expect(String(parsed.message)).toBe("Bias reach must be a positive, finite distance.");
  });

  it.each(UNITS)("writes a start bias last on the start pose and reads it back, in %s", (unit) => {
    const start = { ...doc, waypoints: [{ ...doc.waypoints[0], bias: { dirRad: 1.5708, reachM: 0.6 } }, doc.waypoints[1]] };
    const text = code(start, lang, unit);
    expect(text).toContain(START[lang][unit]);
    const same = read(text, lang, start);
    expect(same.ok, JSON.stringify(same)).toBe(true);
    if (same.ok) expect(same.doc.waypoints).toEqual(start.waypoints);
    const fresh = read(text, lang);
    expect(fresh.ok, JSON.stringify(fresh)).toBe(true);
    if (!fresh.ok) return;
    expect(fresh.doc.waypoints[0].bias!.dirRad).toBeCloseTo(1.5708, 4);
    expect(fresh.doc.waypoints[0].bias!.reachM).toBe(0.6);
    // removing it from the code clears it
    const plain = read(text.replace(/(start_?[Aa]t\(.*), (tempo::)?Bias(\.|::)[Tt]oward\([^()]*(\([^()]*\))?[^()]*\)/, "$1"), lang, start);
    expect(plain.ok, JSON.stringify(plain)).toBe(true);
    if (plain.ok) expect(plain.doc.waypoints[0].bias).toBeUndefined();
  });
});

describe("other spellings read back", () => {
  const head = { java: "Composer.startAt(new Pose2d(2, 2, 0))", python: "Composer.start_at(Pose2d(2, 2, 0))",
    cpp: "tempo::Composer::start_at(tempo::Pose2d{2, 2, 0})" } as const;
  it.each([
    ["java", "Bias.toward(Rotation2d.fromDegrees(30), Meters.of(0.8))"],
    ["java", "Bias.toward(Math.toRadians(30), 0.8)"],
    ["java", "Bias.toward(new Rotation2d(0.5236), 0.8)"],
    ["java", "com.tempo.Bias.toward(Radians.of(0.5236), 0.8)"],
    ["python", "Bias.toward(Rotation2d.fromDegrees(30), 0.8)"],
    ["python", "Bias.toward(0.5236, 0.8)"],
    ["cpp", "tempo::Bias::Toward(0.5236, 0.8)"],
    ["cpp", "tempo::Bias::Toward(units::radian_t{units::degree_t{30}}.value(), 0.8_m)"],
    ["cpp", "tempo::Bias::Toward(tempo::angles::deg(30), 0.8)"],
  ] as const)("%s %s", (lang, bias) => {
    const parsed = read(`${head[lang]}\n    .to(5, 3, ${bias})${lang === "python" ? "" : ";"}`, lang);
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (!parsed.ok) return;
    expect(parsed.doc.waypoints[1].bias!.dirRad).toBeCloseTo(0.5236, 4);
    expect(parsed.doc.waypoints[1].bias!.reachM).toBe(0.8);
  });

  it.each([
    ["java", "Composer.startAt(new Pose2d(2, 2, new Rotation2d(0)), Bias.toward(Rotation2d.fromDegrees(30), 0.8))"],
    ["java", "Composer.startAt(2, 2, new Rotation2d(0), Bias.toward(0.5236, 0.8))"],
    ["python", "Composer.start_at(2, 2, 0, Bias.toward(0.5236, 0.8))"],
    ["cpp", "tempo::Composer::start_at(2, 2, 0, tempo::Bias::Toward(30_deg, 0.8_m))"],
  ] as const)("%s start bias %s", (lang, start) => {
    const parsed = read(`${start}\n    .to(5, 3)${lang === "python" ? "" : ";"}`, lang);
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (!parsed.ok) return;
    expect(parsed.doc.waypoints[0]).toMatchObject({ x: 2, y: 2, heading: { fixedRad: 0 } });
    expect(parsed.doc.waypoints[0].bias!.dirRad).toBeCloseTo(0.5236, 4);
    expect(parsed.doc.waypoints[0].bias!.reachM).toBe(0.8);
  });

  it("refuses a second start argument that is not a bias", () => {
    const parsed = read("Composer.startAt(new Pose2d(2, 2, 0), new Rotation2d(1))\n    .to(5, 3);", "java");
    expect(parsed.ok).toBe(false);
  });

  it("refuses a fourth argument that is not a bias", () => {
    const parsed = read(`${head.java}\n    .to(5, 3, new Rotation2d(0), new Rotation2d(1));`, "java");
    expect(parsed.ok).toBe(false);
  });
});

describe("auto source imports", () => {
  const biasedBackOut: PathProject = { ...BACK_OUT, waypoints: BACK_OUT.waypoints.map((w, index) => index === 1 ? { ...w, bias: { dirRad: 0.5, reachM: 0.6 } } : w) };
  const lookup = { ...AUTO_LOOKUP, composer: (id: string) => id === BACK_OUT.id ? biasedBackOut : AUTO_LOOKUP.composer(id) };
  const full = (lang: CodeLang, angleUnit: "rad" | "deg", path = lookup) => {
    const result = emitDocumentCode("auto", BACK_OUT_AUTO, lang, { auto: path, angleUnit });
    if (!result.ok) throw new Error(JSON.stringify(result.issues));
    return result.full;
  };

  it.each(UNITS)("C++ includes the Bias header, which brings the season's units literals, in %s", (unit) => {
    const source = full("cpp", unit);
    expect(source.split("\n").filter((line) => line === "#include <tempo/Bias.h>")).toHaveLength(1);
    // the 2026 units headers do not exist in 2027 (`wpi/units/*.hpp`), so generated code names neither
    expect(source).not.toMatch(/#include <(?:wpi\/)?units\//);
    expect(full("cpp", unit, AUTO_LOOKUP)).not.toContain("tempo/Bias.h");
  });

  it("Java and Python name Bias through the Tempo package import", () => {
    expect(full("java", "deg")).toContain("import com.tempo.*;");
    expect(full("java", "deg")).toContain("Bias.toward(Degrees.of(");
    expect(full("python", "deg")).toContain("from tempo import *");
    expect(full("python", "deg")).toContain("import math");
  });
});
