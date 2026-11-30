// Generated C++ compiled against each season's real WPILib headers, not the
// stand-ins: 2026 spells units `units::` in `units/*.h`, 2027 `wpi::units::` in
// `wpi/units/*.hpp`, and only the real headers tell the two apart. Each season
// runs when TEMPO_WPILIB_CPP_HEADERS_<year> names a directory holding that
// season's unpacked WPILib C++ headers (the Java build's
// `stageWpilibCppHeaders` task writes them to java/build/cpp-dist/wpilib-headers
// for the year it builds).
import { existsSync } from "node:fs";
import { resolve } from "node:path";
import { describe, expect, it } from "vitest";
import { poseConstants } from "../features/poses/PoseCodeMode";
import type { NamedPose } from "../features/poses/poseStore";
import { repoRoot } from "../test/paths";
import { CPP_COMPILER, runAll } from "../test/stubToolchains";
import { emitDocumentCode } from "./emit";
import { AUTO_LOOKUP, BACK_OUT, BACK_OUT_AUTO } from "./testFixtures";

const SEASONS = ["2026", "2027"] as const;
const headersFor = (year: string) => process.env[`TEMPO_WPILIB_CPP_HEADERS_${year}`];

// a biased start and leg, and a last leg that aims at a point, so the auto constructs both a
// WPILib Pose2d (its start, with `start_at(pose, bias)`) and a Translation2d (the aim point).
const biased = { ...BACK_OUT, waypoints: BACK_OUT.waypoints.map((w, index, all) => index === 0 ? { ...w, bias: { dirRad: 0.25, reachM: 0.4 } }
  : index === 1 ? { ...w, bias: { dirRad: 0.5, reachM: 0.6 } }
  : index === all.length - 1 ? { ...w, heading: { facePoint: { x: 4, y: 4 } } } : w) };
const lookup = { ...AUTO_LOOKUP, composer: (id: string) => id === BACK_OUT.id ? biased : AUTO_LOOKUP.composer(id) };
const poses: NamedPose[] = [
  { id: "a", name: "Depot", kind: "waypoint", x: 0.6, y: 1.2, headingRad: Math.PI / 2, createdAt: 1, updatedAt: 1 },
  { id: "c", name: "Hub", kind: "landmark", x: 4.6, y: 4, createdAt: 2, updatedAt: 2 },
];

/** an auto source's includes, with its statements in a function body as a robot program holds them. */
function translationUnit(source: string): string {
  const lines = source.split("\n");
  const includes = lines.filter((line) => line.startsWith("#include"));
  const body = lines.filter((line) => !line.startsWith("#include"));
  return `${includes.join("\n")}\n#include "FieldPoses.h"\n\nvoid generated() {\n${body.join("\n")}\n}\n`;
}

describe.each(SEASONS)("WPILib %s C++ headers", (year) => {
  const headers = headersFor(year);
  const ready = CPP_COMPILER != null && headers != null && existsSync(headers);
  it.skipIf(!ready).each(["rad", "deg"] as const)("compile a biased auto and the poses file in %s", (angleUnit) => {
    const emitted = emitDocumentCode("auto", BACK_OUT_AUTO, "cpp", { auto: lookup, angleUnit, year });
    if (!emitted.ok) throw new Error(JSON.stringify(emitted.issues));
    expect(emitted.full).toContain("tempo::Bias::Toward(");
    expect(emitted.full).toContain("::start_at(tempo::wpilib::Pose2d{");
    expect(emitted.full).toMatch(/start_at\(tempo::wpilib::Pose2d\{[^\n]*\}, tempo::Bias::Toward\(/);
    expect(emitted.full).toContain(".aim_target(tempo::wpilib::Translation2d{");
    const files = {
      "auto.cpp": translationUnit(emitted.full),
      "FieldPoses.h": poseConstants(poses, "cpp", year, { angleUnit, className: "FieldPoses" }),
    };
    expect(runAll(files, (dir) => [[CPP_COMPILER!, [year === "2027" ? "-std=c++23" : "-std=c++20", "-fsyntax-only",
      `-I${resolve(repoRoot, "cpp/include")}`, `-I${headers}`, `-I${dir}`, `${dir}/auto.cpp`]]])).toBe("");
  }, 120_000);
});
