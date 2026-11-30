// generated code spells every pose and point as WPILib geometry: Java
// `edu.wpi.first.math.geometry` (`org.wpilib.math.geometry` on 2027), robotpy
// `wpimath.geometry`, and C++ through `tempo::wpilib`, which names `frc::` on
// 2026 and `wpi::math::` on 2027. The parser also reads Tempo's own Pose2d and
// Point2d spellings, and code that uses them writes back as WPILib.
import { describe, expect, it } from "vitest";
import type { AutoProject, PathProject } from "../workspace/projectStore";
import { generateRoutineSource } from "./codegen";
import { authoredRegion, emitDocumentCode } from "./emit";
import { parsePathCode } from "./lowerComposer";
import type { CodeLang } from "./types";
import { AUTO_LOOKUP, DEPOT_RUN, EFFECTS } from "./testFixtures";

const LANGS: readonly CodeLang[] = ["java", "python", "cpp"];
const M = "tempo::wpilib::units::meter_t";

const doc: PathProject = {
  ...structuredClone(DEPOT_RUN),
  waypoints: [{ x: 1, y: 4, heading: { fixedRad: 0.5 } }, { x: 5, y: 4, heading: { facePoint: { x: 2, y: 5 } } }],
  rotTargets: [], constraintZones: [],
};

function authored(path: PathProject, lang: CodeLang, angleUnit: "rad" | "deg" = "rad"): string {
  const result = emitDocumentCode("path", path, lang, { effects: EFFECTS, angleUnit });
  if (!result.ok) throw new Error(JSON.stringify(result.issues));
  return authoredRegion(result.regions).text;
}

/** the start pose and aim point each language writes. */
const WRITTEN: Record<CodeLang, { start: string; point: string }> = {
  java: { start: "new Pose2d(1, 4, new Rotation2d(0.5))", point: "new Translation2d(2, 5)" },
  python: { start: "Pose2d(1, 4, Rotation2d(0.5))", point: "Translation2d(2, 5)" },
  cpp: {
    start: `tempo::wpilib::Pose2d{${M}{1}, ${M}{4}, tempo::wpilib::units::radian_t{0.5}}`,
    point: `tempo::wpilib::Translation2d{${M}{2}, ${M}{5}}`,
  },
};

/** spellings a file may hold for the same start pose and aim point, each read as the written one. */
const READ: Record<CodeLang, { start: string[]; point: string[] }> = {
  java: {
    start: ["new Pose2d(1, 4, 0.5)", "new com.tempo.Pose2d(1, 4, 0.5)",
      "new edu.wpi.first.math.geometry.Pose2d(1, 4, new Rotation2d(0.5))",
      "new org.wpilib.math.geometry.Pose2d(1, 4, Rotation2d.fromRadians(0.5))"],
    point: ["new edu.wpi.first.math.geometry.Translation2d(2, 5)", "new Pose2d(2, 5, new Rotation2d(0))"],
  },
  python: {
    start: ["Pose2d(1, 4, 0.5)", "Pose2d(1, 4, Rotation2d.fromRadians(0.5))"],
    point: ["Point2d(2, 5)", "Pose2d(2, 5, Rotation2d(0))"],
  },
  cpp: {
    start: ["tempo::Pose2d{1, 4, 0.5}", "frc::Pose2d{units::meter_t{1}, units::meter_t{4}, units::radian_t{0.5}}",
      "wpi::math::Pose2d{wpi::units::meter_t{1}, wpi::units::meter_t{4}, wpi::units::radian_t{0.5}}",
      "tempo::wpilib::Pose2d{1_m, 4_m, 0.5_rad}"],
    point: ["tempo::Point2d{2, 5}", "frc::Translation2d{units::meter_t{2}, units::meter_t{5}}",
      "wpi::math::Translation2d{wpi::units::meter_t{2}, wpi::units::meter_t{5}}"],
  },
};

describe("WPILib geometry in generated code", () => {
  it.each(LANGS)("writes the start pose and an aim point as WPILib types in %s", (lang) => {
    const code = authored(doc, lang);
    expect(code).toContain(WRITTEN[lang].start);
    expect(code).toContain(WRITTEN[lang].point);
    expect(code).not.toMatch(/Point2d|tempo::Pose2d|com\.tempo\.Pose2d/);
  });

  it("writes a degree start heading through each season's Rotation2d or units angle", () => {
    expect(authored(doc, "java", "deg")).toContain("new Pose2d(1, 4, Rotation2d.fromDegrees(28.648))");
    expect(authored(doc, "python", "deg")).toContain("Pose2d(1, 4, Rotation2d.fromDegrees(28.648))");
    expect(authored(doc, "cpp", "deg")).toContain(`tempo::wpilib::Pose2d{${M}{1}, ${M}{4}, tempo::wpilib::units::degree_t{28.648}}`);
  });

  it.each(LANGS)("reads every older or season spelling and writes WPILib back in %s", (lang) => {
    const written = authored(doc, lang);
    for (const start of READ[lang].start) {
      for (const point of READ[lang].point) {
        const source = written.replace(WRITTEN[lang].start, start).replace(WRITTEN[lang].point, point);
        const parsed = parsePathCode(source, lang, { current: doc, effects: EFFECTS });
        expect(parsed.ok, `${start} / ${point}: ${JSON.stringify(parsed)}`).toBe(true);
        if (!parsed.ok) continue;
        expect(parsed.doc.waypoints).toEqual(doc.waypoints);
        expect(authored(parsed.doc, lang)).toBe(written);
      }
    }
  });

  it("imports only the wpimath classes a Python auto constructs", () => {
    const python = (path: PathProject) => {
      const auto: AutoProject = { id: "geometry-auto", name: "Geometry", createdAt: 0, updatedAt: 0,
        root: { kind: "group", type: "sequence", id: "geometry-root", children: [{ kind: "composer", id: "geometry-leg", composerId: path.id }] } };
      const result = generateRoutineSource(auto, "python", { ...AUTO_LOOKUP, composer: (id) => id === path.id ? path : undefined });
      if (!result.ok) throw new Error(JSON.stringify(result.issues));
      return result.value.source;
    };
    expect(python(doc)).toContain("from tempo.wpi import Setlist\nfrom wpimath.geometry import Pose2d, Rotation2d, Translation2d\n");
    const noAim = { ...doc, waypoints: [doc.waypoints[0], { x: 5, y: 4, heading: "any" as const }] };
    expect(python(noAim)).toContain("from wpimath.geometry import Pose2d, Rotation2d\n");
  });
});
