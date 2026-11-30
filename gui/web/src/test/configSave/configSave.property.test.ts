// Random configs in the three languages, hand-written the way teams write
// them, under random sequences of GUI edits. Each save has to pass the write
// guard, keep the team's code byte for byte and read back as what the GUI
// holds, or be refused with the file untouched. TEMPO_SAVE_CASES runs more
// chains per language, and TEMPO_SAVE_SAMPLES names a folder that takes a
// sample of the saved files for real compilers.
import { mkdirSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { afterAll, describe, expect, it, vi } from "vitest";
vi.mock("../../features/robot/constantStore", async (original) => ({ ...(await original<typeof import("../../features/robot/constantStore")>()),
  readConnectedConstants: vi.fn(async () => null), sourceConstantValues: vi.fn(() => ({})) }));
import { DEFAULT_ROBOT, type RobotConfig } from "../../features/robot/robotStore";
import { configuredWheelCof, WHEEL_TREADS, wheelTreadPatch } from "../../features/robot/wheelTreads";
import { addToFile, fileSpots, type TeamFile } from "../../features/robotCode/homes";
import { moveMarkedBlock } from "../../features/robotCode/placeActions";
import { blockRegions, blockSpots, blockText } from "../../features/robotCode/setupBlock";
import { checkReadBack, disk, resetFlow, robot, setupFile, useReadBackStore, useRobotStore, useSettingsStore, writeCodeFileNow } from "./flowHarness";
import { importedPathLimits, pathLimitsForCode, type DefaultPathLimits } from "../../features/robot/defaultLimits";
import { configStatement, javaName, parseStatement } from "../../features/robot/code/chainSyntax";
import { chainSnapshot } from "../../features/robot/code/robotCodegen";
import { robotSetupCode, withRespelledCode } from "../../features/robot/code/robotSetupCode";
import { fileYears, respellForYear } from "../../features/robot/code/yearSpelling";
import { importYears } from "../../code/wpilibYearNames";
import { WPILIB_YEAR_NAMES } from "../../code/wpilibYearNames.generated";
import { edit, file, frame, M, mass, O, read } from "./harness";
import { changeWpilibYear, configSpelling } from "../../features/robotCode/writtenFiles";
import { heldSettings } from "../../features/robot/tuning";
import { checkConfigSave, ConfigSaveError, differingCalls } from "../../features/robotCode/configGuard";
import { editedSetupFile, importStatements } from "../../features/robotCode/setupEdit";
import { discoverRobotConfig } from "../../features/sync/configSource";
import { sourceMask } from "../../code/existing";

type L = "java" | "python" | "cpp";
const LANGUAGES: L[] = ["java", "python", "cpp"];
const CASES = Number(process.env.TEMPO_SAVE_CASES ?? 120);
const SAMPLES = process.env.TEMPO_SAVE_SAMPLES;
const SAMPLE_EVERY = Number(process.env.TEMPO_SAVE_SAMPLE_EVERY ?? 25);
const EXTENSION: Record<L, string> = { java: "java", python: "py", cpp: "h" };

function random(seed: number) {
  let state = seed >>> 0;
  const next = () => { state = (Math.imul(state, 1664525) + 1013904223) >>> 0; return state / 4294967296; };
  return {
    next,
    chance: (p: number) => next() < p,
    pick: <T,>(items: readonly T[]) => items[Math.floor(next() * items.length)],
    num: (lo: number, hi: number, places = 3) => Number((lo + next() * (hi - lo)).toFixed(places)),
    shuffle: <T,>(items: readonly T[]) => {
      const out = [...items];
      for (let at = out.length - 1; at > 0; at--) { const other = Math.floor(next() * (at + 1)); [out[at], out[other]] = [out[other], out[at]]; }
      return out;
    },
  };
}
type Random = ReturnType<typeof random>;

const spell = (name: string, lang: L) => lang === "java" ? name : name.replace("PID", "Pid").replace(/[A-Z]/g, (letter) => `_${letter.toLowerCase()}`);
const call = (lang: L, name: string, ...args: string[]) => `.${spell(name, lang)}(${args.join(", ")})`;
const built = (lang: L, type: string, qualified = false) => lang === "java" ? `new ${qualified ? "com.tempo.config." : ""}${type}()`
  : lang === "python" ? `${type}()` : `${qualified ? "::" : ""}tempo::${type}{}`;

const UNITS = {
  length: { java: "Inches.of", python: "units.inchesToMeters", cpp: "_in", factor: 39.37 },
  mass: { java: "Pounds.of", python: "units.lbsToKilograms", cpp: "_lb", factor: 2.2046 },
  speed: { java: "FeetPerSecond.of", python: "units.feetToMeters", cpp: "_fps", factor: 3.2808 },
  time: { java: "Milliseconds.of", python: "units.millisecondsToSeconds", cpp: "_ms", factor: 1000 },
} as const;
const inUnit = (lang: L, kind: keyof typeof UNITS, si: number) => {
  const value = Number((si * UNITS[kind].factor).toFixed(2));
  return lang === "cpp" ? `${value}${UNITS[kind].cpp}` : `${UNITS[kind][lang]}(${value})`;
};
const VARIABLE: Record<L, string> = { java: "kNumber", python: "K_NUMBER", cpp: "kNumber" };
const supplier = (r: Random, lang: L) => r.pick(lang === "java" ? ["kTune::get", "() -> kTune.get()", "kNumber"]
  : lang === "python" ? ["k_tune.get", "lambda: k_tune.get()", "K_NUMBER"] : ["kTune", "[] { return 1.5; }", "kNumber"]);
const comment = (r: Random, lang: L) => `${lang === "python" ? "#" : "//"} ${r.pick(["tuned on carpet", "weighed with the battery", "from CAD, 11/20", "see the \"drive\" notes (rev 2)", ".withMass(99) stays out"])}`;

/** a helper of the team's, spelled like a WPILib unit converter. */
const helperName = (r: Random, lang: L) => lang === "python" ? r.pick(["inches_to_meters", "inchesToMeters", "lbs_to_kilograms"]) : "inchesToMeters";
const tunablePid = (lang: L) => {
  const gains = lang === "java" ? "() -> new PIDConstants(kNumber, 0, 0)" : lang === "python" ? "lambda: PIDConstants(K_NUMBER, 0, 0)" : "[] { return tempo::PidConstants{kNumber, 0, 0}; }";
  return call(lang, "withTunablePID", gains, gains);
};

/** one way to write each setting; a variable, a supplier, a unit or a repeated call among them. */
function chain(r: Random, lang: L, helper: string): string[] {
  const value = (kind: keyof typeof UNITS | null, si: number, unitsToo: boolean) => unitsToo && kind ? inUnit(lang, kind, si) : String(si);
  const calls: string[] = [];
  const stator = r.chance(0.2) && lang !== "python" ? (lang === "java" ? "Amps.of(60)" : "60_A") : lang === "cpp" ? "60.0" : "60";
  const preset = { java: `SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), ${stator})`, python: `SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L3, DCMotor.krakenX60FOC(1), ${stator})`,
    cpp: `tempo::SwerveModules::SDS::MK4i(tempo::SwerveModules::SdsMk4iGear::L3, tempo::DcMotor::kraken_x60_foc(), ${stator})` }[lang];
  const moduleMembers = [
    ...(r.chance(0.3) ? [call(lang, "cof", r.chance(0.5) ? supplier(r, lang) : "1.2")] : []),
    ...(r.chance(0.3) ? [call(lang, "topSpeed", r.chance(0.5) ? supplier(r, lang) : "4.9")] : []),
    ...(r.chance(0.3) ? [call(lang, "supplyCurrentLimit", r.chance(0.5) ? supplier(r, lang) : "40")] : []),
    ...(r.chance(0.2) ? [call(lang, "wheelRadius", value("length", 0.05, r.chance(0.5)))] : []),
  ];
  // grip and tread in either order: the last one sets the grip.
  const tread = r.pick(WHEEL_TREADS);
  const grip = [...(r.chance(0.3) ? [call(lang, "cof", r.chance(0.3) ? supplier(r, lang) : "1.2")] : []),
    ...(r.chance(0.3) ? [call(lang, "tread", lang === "cpp" ? `tempo::WheelTread::${tread.cppMember}` : `WheelTread.${tread.member}`)] : [])];
  moduleMembers.push(...(r.chance(0.5) ? grip : [...grip].reverse()));
  // a drivetrain call Tempo can't read still names the drivetrain.
  const drive = r.next();
  const named = (java: string, python: string) => lang === "python" ? python : java;
  if (drive < 0.06) calls.push(call(lang, "withTank", named("kTank", "K_TANK")));
  else if (drive < 0.12) calls.push(call(lang, "withMecanum", named("kMecanum", "K_MECANUM")));
  else calls.push(drive < 0.2 ? call(lang, "withModule", named("kModule", "K_MODULE")) : call(lang, "withModule", `${preset}${moduleMembers.join("")}`));
  const swerve = drive >= 0.12;
  const unitOffsets = r.chance(0.3);
  const at = (x: number, y: number) => {
    const a = value("length", x, unitOffsets), b = value("length", y, unitOffsets);
    return lang === "java" ? `new Translation2d(${a}, ${b})` : lang === "python" ? `(${a}, ${b})` : unitOffsets ? `frc::Translation2d{${a}, ${b}}` : `{${a}, ${b}}`;
  };
  const corners = [at(0.279, 0.279), at(0.279, -0.279), at(-0.279, 0.279), at(-0.279, -0.279)];
  if (swerve) calls.push(r.chance(0.08) ? call(lang, "withModuleOffsets", lang === "python" ? "*K_OFFSETS" : "kOffsets")
    : lang === "cpp" && !unitOffsets ? call(lang, "withModuleOffsets", `{${corners.join(", ")}}`) : call(lang, "withModuleOffsets", ...corners));
  if (r.chance(0.15)) calls.push(call(lang, "withMass", VARIABLE[lang]));
  calls.push(call(lang, "withMass", r.chance(0.1) ? VARIABLE[lang] : r.chance(0.08) ? `${helper}(120)` : value("mass", r.num(40, 60, 1), r.chance(0.4))));
  const unitFrame = r.chance(0.4);
  calls.push(r.chance(0.12) ? call(lang, "withFrame", `${helper}(26)`, `${helper}(28)`) : call(lang, "withFrame", value("length", 0.66, unitFrame), value("length", 0.7, unitFrame)));
  if (r.chance(0.7)) {
    const bumpers = [call(lang, "thickness", r.chance(0.15) ? VARIABLE[lang] : value("length", 0.083, r.chance(0.3))),
      ...(r.chance(0.3) ? [call(lang, "frontThickness", r.chance(0.3) ? VARIABLE[lang] : "0.09")] : []),
      ...(r.chance(0.3) ? [call(lang, "roundCorners", "0.02")] : [])];
    calls.push(call(lang, "withBumpers", `${built(lang, "BumperConfigs", r.chance(0.2))}${bumpers.join("")}`));
  }
  // a mecanum config has no drive model to calculate limits from, so the library takes it only with all of them stated.
  if (drive >= 0.06 && drive < 0.12) calls.push(call(lang, "withLimits", `${built(lang, "LimitsConfigs")}${call(lang, "maxVelocity", "4")}${call(lang, "maxAcceleration", "6")}${call(lang, "maxCentripetal", "6")}${call(lang, "maxAngularVelocity", "8")}${call(lang, "maxAngularAcceleration", "12")}`));
  else if (r.chance(0.6)) {
    const limits = () => `${built(lang, "LimitsConfigs")}${[
      ...(r.chance(0.6) ? [call(lang, "maxVelocity", r.chance(0.4) ? supplier(r, lang) : value("speed", 3.5, r.chance(0.3)))] : []),
      ...(r.chance(0.6) ? [call(lang, "maxAcceleration", r.chance(0.3) ? supplier(r, lang) : "6.5")] : []),
      ...(r.chance(0.2) ? [call(lang, "maxAngularVelocity", "8.5")] : []),
    ].join("")}`;
    if (r.chance(0.2)) calls.push(call(lang, "withLimits", limits()));
    calls.push(call(lang, "withLimits", limits()));
  }
  if (r.chance(0.5)) {
    const gains = (p: number) => lang === "java" ? `new PIDConstants(${r.chance(0.2) ? VARIABLE[lang] : p}, 0, 0.1)`
      : lang === "python" ? r.pick([`PIDConstants(${p}, kd=0.1)`, `PIDConstants(${p}, 0, 0.1)`]) : r.pick([`tempo::PidConstants{.kp = ${p}, .kd = 0.1}`, `tempo::PidConstants{${p}, 0, 0.1}`]);
    const fixed = call(lang, "withPID", gains(9), gains(7));
    const live = lang === "java" ? "kTune::get" : lang === "python" ? "k_tune.get" : "kTune";
    // the fixed and tunable forms state one setting, in either order.
    const form = r.next();
    if (form < 0.2) calls.push(tunablePid(lang), fixed);
    else if (form < 0.4) calls.push(fixed, tunablePid(lang));
    else calls.push(form < 0.6 ? call(lang, "withPID", live, live) : fixed);
  }
  if (r.chance(0.4)) calls.push(call(lang, "withTolerance", r.chance(0.2) ? VARIABLE[lang] : "0.03", lang === "java" ? "Degrees.of(2)" : lang === "python" ? "math.radians(2)" : "2_deg"));
  if (r.chance(0.5)) {
    if (r.chance(0.4)) calls.push(call(lang, "withLag", supplier(r, lang)));
    calls.push(call(lang, "withLag", r.chance(0.2) ? supplier(r, lang) : value("time", 0.03, r.chance(0.4))));
  }
  if (r.chance(0.3)) calls.push(call(lang, "withObstacleMargin", r.chance(0.3) ? VARIABLE[lang] : r.pick(["0.1", "0.2"])));
  if (r.chance(0.3)) calls.push(call(lang, "withReplanning", `${built(lang, "ReplanningConfigs")}${call(lang, "drift", r.chance(0.3) ? supplier(r, lang) : "0.3")}${call(lang, "rate", "20")}${call(lang, "blend", "0.2")}`));
  if (r.chance(0.4)) {
    const caps = [call(lang, "cap", '"bumpLeft"', r.chance(0.3) ? supplier(r, lang) : "1.5"), ...(r.chance(0.4) ? [call(lang, "cap", '"bumpLeft"', "2")] : []), ...(r.chance(0.5) ? [call(lang, "cap", '"trench"', "1.8")] : [])];
    calls.push(call(lang, "withTerrain", `${built(lang, "TerrainConfigs")}${call(lang, "defaultCap", "2.5")}${caps.join("")}`));
  }
  if (r.chance(0.2)) calls.push(call(lang, "withGamePack", lang === "cpp" ? "tempo::GamePacks::kRebuilt2026" : lang === "java" && r.chance(0.5) ? "com.tempo.GamePacks.REBUILT_2026" : "GamePacks.REBUILT_2026"));
  return r.chance(0.3) ? r.shuffle(calls) : calls;
}

const JAVA_HEAD = `import com.tempo.*;
import com.tempo.config.*;
import com.tempo.config.SwerveModules.SDS;
import static com.tempo.config.SwerveModules.SdsMk4iGear.L3;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import static edu.wpi.first.units.Units.*;
`;
const PY_HEAD = `import math
from tempo import *
from wpimath import units
from wpimath.system.plant import DCMotor
`;
const CPP_HEAD = `#pragma once
#include <array>
#include <vector>
#include <frc/geometry/Translation2d.h>
#include <units/angle.h>
#include <units/current.h>
#include <units/length.h>
#include <units/mass.h>
#include <units/time.h>
#include <units/velocity.h>
#include <tempo/Tempo.h>
using namespace units::literals;
`;

/** a file holding `calls`, in one of the layouts teams leave behind; `member` holds the C++ config in a class, as a block needs. */
function layout(r: Random, lang: L, calls: readonly string[], helper: string, member = false): string {
  const lines: string[] = [];
  const backslash = lang === "python" && r.chance(0.2);
  for (const entry of calls) {
    if (!backslash && r.chance(0.15)) lines.push(comment(r, lang));
    lines.push(!backslash && r.chance(0.15) ? `${entry} ${comment(r, lang)}` : entry);
  }
  const ending = r.chance(0.15) ? "\r\n" : "\n";
  const body = (indent: string) => lines.map((line) => `${indent}${line}`);
  let text: string;
  if (lang === "java") {
    const declare = r.pick(["    ", "\t", "        "]), indent = r.pick(["        ", "    ", "\t\t"]);
    const chained = body(indent).join("\n");
    const end = lines.at(-1)!.includes("//") ? `\n${indent};` : ";";
    text = `${JAVA_HEAD}\npublic final class Setup {\n${declare}static final class Tune { double get() { return 1.5; } }\n${declare}static final Tune kTune = new Tune();\n${declare}static final double kNumber = 0.5;\n${declare}static double ${helper}(double x) { return x * 0.0254; }\n${declare}static final TankConfigs kTank = new TankConfigs();\n${declare}static final MecanumConfigs kMecanum = new MecanumConfigs();\n${declare}static final ModuleConfigs kModule = SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), 60);\n${declare}static final Translation2d[] kOffsets = {new Translation2d(0.279, 0.279), new Translation2d(0.279, -0.279), new Translation2d(-0.279, 0.279), new Translation2d(-0.279, -0.279)};\n${declare}public static final TempoConfig CONFIG = new TempoConfig()\n${chained}${end}\n}\n`;
  } else if (lang === "python") {
    const teamModule = r.chance(0.4);
    const conditional = r.chance(0.2) ? "try:\n    import numpy\nexcept ImportError:\n    numpy = None\n" : "";
    const below = r.chance(0.2) ? "\nfrom math import pi\n" : "";
    // a wpimath converter under the team's alias, which a change of year respells and leaves the alias on.
    const aliased = r.chance(0.3);
    if (aliased) for (const [index, line] of lines.entries()) if (line.startsWith(".with_frame(0.66")) lines[index] = line.replace(/\.with_frame\([^)]*\)/, ".with_frame(to_m(26), to_m(28))");
    const head = `${PY_HEAD}${aliased ? "from wpimath.units import inchesToMeters as to_m\n" : ""}${teamModule ? `from team_units import ${helper}\n` : ""}${conditional}`;
    const define = teamModule ? "" : `def ${helper}(x):\n    return x * 0.0254\n\n\n`;
    const support = `${define}K_TANK = TankConfigs()\nK_MECANUM = MecanumConfigs()\n` + "class Tune:\n    def get(self):\n        return 1.5\n\n\nk_tune = Tune()\nK_NUMBER = 0.5\nK_MODULE = SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L3, DCMotor.krakenX60FOC(1), 60)\nK_OFFSETS = ((0.279, 0.279), (0.279, -0.279), (-0.279, 0.279), (-0.279, -0.279))\n";
    text = backslash ? `${head}${support}\nCONFIG = TempoConfig() \\\n${lines.map((line, index) => `    ${line}${index < lines.length - 1 ? " \\" : ""}`).join("\n")}\n${below}`
      : `${head}${support}\nCONFIG = (TempoConfig()\n${body("    ").join("\n")}\n)\n${below}`;
  } else {
    const end = lines.at(-1)!.includes("//") ? "\n    ;" : ";";
    const conditional = r.chance(0.25) ? "#ifdef TEMPO_SIM_ONLY\n#include <cmath>\n#endif\n" : "";
    const held = member ? "struct Setup {\n    inline static const tempo::TempoConfig kConfig = tempo::TempoConfig{}" : "inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}";
    const closed = member ? "\n};" : "";
    text = `${CPP_HEAD}${conditional}\nnamespace setup {\nconstexpr double ${helper}(double x) { return x * 0.0254; }\ninline const tempo::TankConfigs kTank{};\ninline const tempo::MecanumConfigs kMecanum{};\ninline const auto kTune = [] { return 1.5; };\ninline constexpr double kNumber = 0.5;\ninline const tempo::ModuleConfigs kModule = tempo::SwerveModules::SDS::MK4i(tempo::SwerveModules::SdsMk4iGear::L3, tempo::DcMotor::kraken_x60_foc(), 60.0);\ninline const std::vector<std::array<double, 2>> kOffsets{{0.279, 0.279}, {0.279, -0.279}, {-0.279, 0.279}, {-0.279, -0.279}};\n${held}\n${body("    ").join("\n")}${end}${closed}\n}\n`;
  }
  return ending === "\n" ? text : text.replace(/\n/g, ending);
}

interface Session { config: RobotConfig; limits: DefaultPathLimits }
const base: DefaultPathLimits = { maxV: 4, maxA: 3, maxC: 5, autoPathLimits: true };
const open = (text: string, lang: L, current: RobotConfig, limits: DefaultPathLimits): Session => {
  const found = discoverRobotConfig(text, lang, current)!;
  return { config: found.config, limits: importedPathLimits(found.defaults, limits, found.config, found.heldLimits) };
};

type Edit = { needs: string[]; apply: (s: Session, r: Random) => Session };
const tune = (s: Session, patch: NonNullable<RobotConfig["tuning"]>): Session => ({ ...s, config: { ...s.config, tuning: { ...s.config.tuning, ...patch } } });
const config = (s: Session, patch: Partial<RobotConfig>): Session => ({ ...s, config: { ...s.config, ...patch } });
const SIDE_KEYS = ["bumperFront", "bumperBack", "bumperLeft", "bumperRight"];
const EDITS: Edit[] = [
  { needs: ["mass"], apply: (s, r) => config(s, { mass: `${r.num(35, 65)} kg` }) },
  { needs: ["frameWidth"], apply: (s, r) => config(s, { drivetrain: { ...s.config.drivetrain, width: `${r.num(0.5, 0.9)} m` } }) },
  { needs: ["frameLength"], apply: (s, r) => config(s, { drivetrain: { ...s.config.drivetrain, length: `${r.num(0.5, 0.9)} m` } }) },
  { needs: ["slip"], apply: (s, r) => config(s, { slip: String(Math.round(r.num(40, 90))) }) },
  { needs: ["supplyCurrentLimit"], apply: (s, r) => config(s, { supplyCurrentLimit: r.chance(0.4) ? "" : String(Math.round(r.num(30, 70))) }) },
  { needs: ["wheelRadius"], apply: (s, r) => { const wheel = `${r.num(0.045, 0.055, 4)} m`; return config(s, { modules: s.config.modules.map((m) => ({ ...m, wheel })) }); } },
  { needs: ["gearing"], apply: (s, r) => { const gearing = String(r.num(5, 8, 2)); return config(s, { modules: s.config.modules.map((m) => ({ ...m, gearing })) }); } },
  { needs: ["motor"], apply: (s, r) => { const motor = r.pick(["Kraken X60", "Kraken X60 (FOC)", "NEO Vortex"]); return config(s, { modules: s.config.modules.map((m) => ({ ...m, motor })) }); } },
  { needs: ["driveSpeedAt12V"], apply: (s, r) => config(s, { driveSpeedAt12V: r.chance(0.3) ? "" : `${r.num(4.5, 5)} m/s` }) },
  { needs: ["cof"], apply: (s, r) => config(s, { cof: String(r.num(0.9, 1.5, 2)), autoCof: false }) },
  { needs: ["tread", "cof"], apply: (s, r) => config(s, wheelTreadPatch(r.pick(WHEEL_TREADS).id)) },
  { needs: ["tread", "cof"], apply: (s, r) => config(s, { ...wheelTreadPatch(r.pick(WHEEL_TREADS).id), cof: String(r.num(1, 1.4, 2)), autoCof: false }) },
  { needs: ["module.FR.x", "module.FR.y"], apply: (s, r) => { const x = `${r.num(0.2, 0.3)} m`, y = `-${r.num(0.2, 0.3)} m`; return config(s, { modules: s.config.modules.map((m) => m.id === "FR" ? { ...m, x, y } : m) }); } },
  { needs: ["bumperBack"], apply: (s, r) => config(s, { bumper: { ...s.config.bumper, back: `${r.num(0.05, 0.12)} m` } }) },
  { needs: SIDE_KEYS, apply: (s, r) => { const v = `${r.num(0.05, 0.12)} m`; return config(s, { bumper: { ...s.config.bumper, front: v, back: v, left: v, right: v } }); } },
  { needs: ["bumper.shape"], apply: (s, r) => config(s, { bumper: { ...s.config.bumper, perCorner: false, style: "round", radius: `${r.num(0.01, 0.05)} m` } }) },
  { needs: ["bumper.shape"], apply: (s) => config(s, { bumper: { ...s.config.bumper, perCorner: true, corners: { fl: "chamfer", fr: "round", bl: "square", br: "square" }, radius: "0.025 m", chamfer: "0.035 m" } }) },
  { needs: ["maxV"], apply: (s, r) => ({ ...s, limits: { ...s.limits, maxV: r.num(2, 4), autoPathLimits: { ...sources(s), maxV: false } } }) },
  { needs: ["maxV"], apply: (s) => ({ ...s, limits: { ...s.limits, autoPathLimits: { ...sources(s), maxV: true } } }) },
  { needs: ["maxA"], apply: (s, r) => ({ ...s, limits: { ...s.limits, maxA: r.num(3, 8), autoPathLimits: { ...sources(s), maxA: false } } }) },
  { needs: ["pid.translation.p", "pid.translation.i", "pid.translation.d", "pid.rotation.p", "pid.rotation.i", "pid.rotation.d"], apply: (s, r) => {
    const pid = structuredClone(s.config.tuning?.pid ?? { translation: { p: 8, i: 0, d: 0 }, rotation: { p: 6, i: 0, d: 0 } });
    pid[r.pick(["translation", "rotation"] as const)][r.pick(["p", "i", "d"] as const)] = r.num(0, 9, 2);
    return tune(s, { pid });
  } },
  { needs: ["pid.translation.p", "pid.rotation.p"], apply: (s) => { const { pid: _pid, ...tuning } = s.config.tuning ?? {}; return config(s, { tuning }); } },
  { needs: ["toleranceM", "toleranceRad"], apply: (s, r) => tune(s, { toleranceM: r.num(0.01, 0.1), toleranceRad: r.num(0.01, 0.1) }) },
  { needs: ["toleranceRad"], apply: (s) => tune(s, { toleranceRad: undefined }) },
  { needs: ["lagS"], apply: (s, r) => tune(s, { lagS: r.chance(0.3) ? undefined : r.num(0.01, 0.1) }) },
  { needs: ["obstacleMarginM"], apply: (s, r) => config(s, { obstacleMarginM: r.chance(0.3) ? 0.1 : r.num(0.11, 0.4) }) },
  { needs: ["replanning.rate"], apply: (s, r) => tune(s, { replanning: { ...s.config.tuning?.replanning, off: undefined, rate: r.num(5, 30, 1) } }) },
  { needs: ["replanning.drift", "replanning.rate", "replanning.blend"], apply: (s) => tune(s, { replanning: { ...s.config.tuning?.replanning, off: true } }) },
  { needs: ["terrain.defaultCap"], apply: (s, r) => tune(s, { terrain: { ...s.config.tuning?.terrain, defaultCap: r.num(1, 3) } }) },
  { needs: [], apply: (s, r) => tune(s, { terrain: { ...s.config.tuning?.terrain, caps: [...(s.config.tuning?.terrain?.caps ?? []).filter((cap) => cap.id !== "ramp"), { id: "ramp", mps: r.num(1, 3) }] } }) },
  { needs: [], apply: (s) => tune(s, { planning: { ...s.config.tuning?.planning, preplanAhead: 3, inBackground: false } }) },
  { needs: [], apply: (s, r) => tune(s, { measured: { ...s.config.tuning?.measured, maxVelocity: r.num(3, 5), acceleration: [{ speed: 1, acceleration: 8 }] } }) },
  { needs: ["gamePack"], apply: (s, r) => tune(s, { gamePack: r.chance(0.5) ? "rebuilt-2026" : undefined }) },
];
function sources(s: Session) {
  const auto = s.limits.autoPathLimits;
  return typeof auto === "object" ? auto : { maxV: auto !== false, maxA: auto !== false, maxC: auto !== false };
}
/** whether an edit reaches only settings Tempo can write: a whole group held in code leaves its fields locked. */
const editable = (edit: Edit, s: Session, lang: L) => {
  const held = heldSettings(s.config.keptCode, s.config.writtenCode, lang);
  if (edit.needs.some((key) => held.has(key))) return false;
  const calls = new Set((s.config.keptCode?.[lang]?.calls ?? []).filter((entry) => entry.group === null).map((entry) => entry.name));
  const needsGroup = (edit.needs.length === 0 && (calls.has("withTerrain") || calls.has("withPlanning") || calls.has("withMeasured")));
  return !needsGroup;
};

const DRIVES = ["withModule", "withTank", "withMecanum"];
const statementCalls = (text: string, lang: L) => {
  const statement = configStatement(text, lang)!.text;
  return (parseStatement(statement, lang)?.calls ?? []).map((node) => ({ node, name: javaName(node.name), statement }));
};
const uses = (text: string, name: string) => [...text.matchAll(new RegExp(String.raw`(?<![\w.])${name}\(`, "g"))].length;

/** The grip a saved chain leaves in the library, where `tread(x)` is `cof(x.cof())` and the last call wins; null for a value only the robot knows. */
function libraryGrip(text: string, lang: L): number | null {
  const module = statementCalls(text, lang).find((entry) => entry.name === "withModule");
  const members = module?.node.args[0]?.members.filter((member) => member.name === "cof" || member.name === "tread") ?? [];
  const last = members.at(-1);
  if (!module || !last) return null;
  const arg = module.statement.slice(last.args[0].start, last.args[0].end).trim();
  if (last.name === "cof") return /^\d+(?:\.\d+)?$/.test(arg) ? Number(arg) : null;
  return WHEEL_TREADS.find((entry) => entry.member === arg.split(/\.|::/).at(-1) || entry.cppMember === arg.split(/\.|::/).at(-1))?.cof ?? null;
}

type Year = "2026" | "2027";
const otherYear = (year: Year): Year => year === "2026" ? "2027" : "2026";
const oneYear = (text: string, lang: L): Year | null => { const years = fileYears(text, lang); return years.length === 1 ? years[0] : null; };

const comments = (text: string, lang: L) => {
  const { code } = sourceMask(text, lang);
  return [...text.matchAll(lang === "python" ? /#[^\r\n]*/g : /\/\/[^\r\n]*/g)].filter((match) => code[match.index] === " ").map((match) => match[0].trimEnd());
};

describe.each(LANGUAGES)("random %s saves", (lang) => {
  it(`${CASES} chains under random edits`, () => {
    const stats = { chains: 0, saves: 0, refused: 0, dropped: 0 };
    // a sample goes with the WPILib year its names are spelled for, to compile against that year's library.
    const sampleDir = (text: string) => oneYear(text, lang) === "2027" ? join(SAMPLES!, "2027", lang) : join(SAMPLES!, lang);
    if (SAMPLES) for (const dir of [join(SAMPLES, lang), join(SAMPLES, "2027", lang)]) mkdirSync(dir, { recursive: true });
    for (let seed = 1; seed <= CASES; seed++) {
      const r = random(seed * 7919 + lang.length);
      const helper = helperName(r, lang);
      // a file spelled for either WPILib year, under either setting; only some of the differences are a change the user made.
      const spelledIn: Year = r.chance(0.35) ? "2027" : "2026";
      const written = layout(r, lang, chain(r, lang, helper), helper);
      const original = spelledIn === "2027" ? respellForYear(written, lang, "2027") : written;
      const year: Year = r.chance(0.5) ? spelledIn : otherYear(spelledIn);
      let changing = year !== spelledIn && r.chance(0.35);
      let text = original;
      let session = open(text, lang, structuredClone(DEFAULT_ROBOT), base);
      stats.chains++;
      if (SAMPLES && seed % (SAMPLE_EVERY * 2) === 0) writeFileSync(join(sampleDir(original), `o${seed}.${EXTENSION[lang]}`), original);
      const label = () => `seed ${seed}\n${text}`;
      // nothing changed: the file comes back byte for byte.
      const untouched = robotSetupCode(session.config, lang, year, pathLimitsForCode(session.limits, session.config), { fileYear: oneYear(text, lang) });
      expect(editedSetupFile(text, lang, year, untouched.config, "", undefined, ""), label()).toBe(text);
      const helperUses = uses(text, helper);
      const steps = 1 + Math.floor(r.next() * 5);
      for (let step = 0; step < steps; step++) {
        const edit = r.pick(EDITS);
        if (!editable(edit, session, lang)) continue;
        const next = edit.apply(session, r);
        const limits = pathLimitsForCode(next.limits, next.config);
        const made = robotSetupCode(next.config, lang, year, limits, { respell: changing, fileYear: oneYear(text, lang) });
        expect(made.saveError, label()).toBeNull();
        // a config the Robot screen reports as invalid has no code to save.
        if (!made.ready) continue;
        const saved = editedSetupFile(text, lang, year, made.config, made.imports, undefined, made.edit ? made.edit.inserted : null, changing);
        expect(saved, label()).not.toBeNull();
        stats.saves++;
        try {
          checkConfigSave({ file: "Setup", lang, year, config: next.config, limits, before: text, after: saved!, block: false, edit: made.edit, respelled: changing });
        } catch (error) {
          if (!(error instanceof ConfigSaveError)) throw error;
          stats.refused++;
          if (process.env.TEMPO_SAVE_DEBUG) console.log(`[refused] seed ${seed}: ${(error as Error).message}\n${text}\n=>\n${saved}`);
          continue;
        }
        // a written file missing any call the GUI states is refused however it is written.
        const stated = statementCalls(saved!, lang).filter((entry) => chainSnapshot(next.config, lang, limits).stated.includes(entry.name)
          && statementCalls(saved!, lang).filter((other) => other.name === entry.name).length === 1 && !(entry.name === "withPID" || entry.name === "withTunablePID"));
        if (stated.length) {
          const { node, statement } = r.pick(stated);
          let from = node.start;
          while (from > 0 && /\s/.test(statement[from - 1])) from--;
          const without = statement.slice(0, from) + statement.slice(node.end);
          if (without.includes("//") === statement.includes("//") && !statement.includes("\\\n")) {
            const refuses = (before: string | null, after: string, replaces: boolean) => expect(() => checkConfigSave({ file: "Setup", lang, year, config: next.config, limits, before, after, block: false, edit: null, replaces }),
              `${label()}\ndropped ${node.name}\n${after}`).toThrow(ConfigSaveError);
            refuses(null, without, false);
            refuses(statement, without, true);
            refuses(lang === "python" ? "# team file\n" : "// team file\n", `${lang === "python" ? "# team file\n" : "// team file\n"}${without}`, false);
            stats.dropped++;
          }
        }
        // independent of the guard: the kept code and comments are there, and the file reads as what the GUI holds.
        if (!changing) for (const kept of next.config.keptCode?.[lang]?.calls ?? []) expect(saved, `${label()}\nkept ${kept.text}`).toContain(kept.text);
        // the file's spelling moves on a recorded change of year, to that year, and otherwise not at all.
        const yearsBefore = fileYears(text, lang), yearsAfter = fileYears(saved!, lang);
        // a change of year translates the config and the imports; the team's other code stays as written.
        if (changing) expect(fileYears([configStatement(saved!, lang)!.text, ...importStatements(saved!, lang).map((entry) => entry.text)].join("\n"), lang).filter((entry) => entry !== year), `${label()}\nsaved ${saved}`).toEqual([]);
        else if (yearsBefore.length) expect(yearsAfter.filter((entry) => !yearsBefore.includes(entry)), `${label()}\nsaved ${saved}`).toEqual([]);
        if (changing && text.includes(" as to_m")) expect(saved, `${label()}\nsaved ${saved}`).toContain(`from wpimath.units import ${year === "2027" ? "inches_to_meters" : "inchesToMeters"} as to_m`);
        // what the library reads from the text, worked out here without the reader: one drivetrain, the team's helpers, the last grip, no revived gains.
        const finalCalls = statementCalls(saved!, lang);
        expect(finalCalls.filter((entry) => DRIVES.includes(entry.name)).length, `${label()}\nsaved ${saved}`).toBeLessThanOrEqual(1);
        expect(uses(saved!, helper), `${label()}\nsaved ${saved}`).toBe(helperUses);
        const held = heldSettings(next.config.keptCode, next.config.writtenCode, lang);
        const grip = libraryGrip(saved!, lang);
        if (next.config.drivetrainType === "swerve" && grip !== null && !held.has("cof") && !held.has("preset")) {
          expect(grip, `${label()}\nsaved ${saved}`).toBeCloseTo(configuredWheelCof(next.config), 2);
        }
        if (!next.config.tuning?.pid && !held.has("pid.translation.p")) expect(finalCalls.some((entry) => entry.name === "withPID" || entry.name === "withTunablePID"), `${label()}\nsaved ${saved}`).toBe(false);
        const after = comments(saved!, lang);
        for (const line of comments(text, lang)) expect(after, `${label()}\nsaved ${saved}`).toContain(line);
        const back = discoverRobotConfig(saved!, lang, next.config)!;
        const read = pathLimitsForCode(importedPathLimits(back.defaults, { ...next.limits }, back.config, back.heldLimits), back.config);
        expect(differingCalls(chainSnapshot(next.config, lang, limits), chainSnapshot(back.config, lang, read)), `${label()}\nsaved ${saved}`).toEqual([]);
        // the text around the statement, read without the guard: what follows is identical and every line before it is still there, in order.
        const was = configStatement(text, lang)!, now = configStatement(saved!, lang)!;
        expect(saved!.slice(now.end), label()).toBe(text.slice(was.end));
        if (!changing) {
          let from = 0;
          for (const line of text.slice(0, was.start).split("\n")) {
            const at = saved!.indexOf(line, from);
            expect(at, `${label()}\nline ${line}\nsaved ${saved}`).toBeGreaterThanOrEqual(0);
            from = at + line.length;
          }
        }
        // read-back fills a missing call from the GUI, so the calls every chain states are looked for in the text.
        for (const name of ["withModule", "withModuleOffsets", "withMass", "withFrame"]) {
          const spelled = `.${spell(name, lang)}(`;
          if (text.includes(spelled)) expect(saved, `${label()}\nsaved ${saved}`).toContain(spelled);
        }
        if (SAMPLES && yearsAfter.length < 2 && stats.saves % SAMPLE_EVERY === 0) writeFileSync(join(sampleDir(saved!), `s${seed}_${step}.${EXTENSION[lang]}`), saved!);
        text = saved!;
        const settled = changing ? { ...next, config: withRespelledCode(next.config, lang, year) } : next;
        changing = false;
        session = r.chance(0.5) ? open(text, lang, settled.config, settled.limits) : settled;
      }
    }
    console.log(`[property] ${lang}: ${stats.chains} chains, ${stats.saves} saves, ${stats.refused} refused, ${stats.dropped} files with a call removed all refused`);
    expect(stats.dropped).toBeGreaterThan(CASES / 2);
    expect(stats.saves).toBeGreaterThan(CASES);
    expect(stats.refused).toBe(0);
  }, 600_000);
});

describe.each(LANGUAGES)("random real %s imports around a change of year", (lang) => {
  it(`${CASES} names from the libraries`, () => {
    const stats = { kept: 0, translated: 0, refused: 0 };
    const statementFor = (group: string, name: string) => lang === "java" ? `import ${group}.${name};`
      : lang === "cpp" ? `#include <${group ? `${group}/` : ""}${name}>` : `from ${group} import ${name}`;
    for (let seed = 1; seed <= CASES; seed++) {
      const r = random(seed * 6133 + lang.length);
      const home: Year = r.chance(0.5) ? "2026" : "2027";
      const [group, names] = r.pick(Object.entries(WPILIB_YEAR_NAMES[lang][home]) as [string, string][]);
      // a module of one year alone is listed without its names, and any name from it belongs to that year.
      const name = names === "*" ? "Anything" : r.pick(names.split(" "));
      if (lang === "python" && !/^[A-Za-z_]\w*$/.test(name)) continue;
      const line = statementFor(group, name);
      expect(importYears(line, lang), line).toEqual([home]);
      const target: Year = r.chance(0.5) ? home : otherYear(home);
      const source = `${line}\n${file(lang, [M[lang], O[lang], mass(lang, 54), frame(lang)])}`;
      let session: ReturnType<typeof read>;
      // a name that shadows one of Tempo's config types is refused when the file is read.
      try { session = edit(read(source, lang), { mass: "60 kg" }); } catch { continue; }
      const limits = pathLimitsForCode(session.limits, session.cfg);
      const made = robotSetupCode(session.cfg, lang, target, limits, { respell: true });
      const saved = editedSetupFile(source, lang, target, made.config, made.imports, undefined, made.edit ? made.edit.inserted : null, true)!;
      const check = () => checkConfigSave({ file: "Setup", lang, year: target, config: session.cfg, limits, before: source, after: saved, block: false, edit: made.edit, respelled: true });
      if (target === home) {
        // an import the target year has never blocks a save, and stays as written.
        expect(check, `${line}\n${saved}`).not.toThrow();
        expect(saved, line).toContain(line);
        stats.kept++;
        continue;
      }
      // a real old-year import is translated or the save is refused; it is never approved and left behind.
      try { check(); } catch (error) {
        expect(error, `${line}\n${saved}`).toBeInstanceOf(ConfigSaveError);
        stats.refused++;
        continue;
      }
      expect(importStatements(saved, lang).flatMap((entry) => importYears(entry.text, lang)).filter((entry) => entry !== target), `${line}\n${saved}`).toEqual([]);
      stats.translated++;
    }
    console.log(`[property imports] ${lang}: ${stats.kept} kept in their year, ${stats.translated} translated, ${stats.refused} refused`);
    expect(stats.kept).toBeGreaterThan(CASES / 5);
    expect(stats.refused + stats.translated).toBeGreaterThan(CASES / 5);
  }, 600_000);
});

const FLOWS = Math.ceil(CASES / 5);
const FLOW_FILES: Record<L, { team: string; other: string; empty: string }> = {
  java: { team: "frc/robot/Team.java", other: "frc/robot/Other.java", empty: "package frc.robot;\n\npublic class Other {\n    private int x = 1;\n\n    private int z = 3;\n}\n" },
  python: { team: "team_setup.py", other: "other_setup.py", empty: "import math\n\nOTHER = 1\n\nMORE = math.pi\n" },
  cpp: { team: "TeamSetup.h", other: "OtherSetup.h", empty: "#pragma once\n\nnamespace other {\nclass Other {\n public:\n  int x = 1;\n};\n}\n" },
};
/** What a chain may name, declared in the file a config moves to as well. */
const sharedNames = (lang: L, helper: string) => lang === "java"
  ? `    static final double kNumber = 0.5;\n    static final Tune kTune = null;\n    static final ModuleConfigs kModule = null;\n    static final Translation2d[] kOffsets = null;\n    static final TankConfigs kTank = null;\n    static final MecanumConfigs kMecanum = null;\n    static double ${helper}(double x) { return x; }\n`
  : lang === "python" ? `K_NUMBER = 0.5\nk_tune = None\nK_MODULE = None\nK_OFFSETS = ()\nK_TANK = None\nK_MECANUM = None\n\n\ndef ${helper}(x):\n    return x\n\n\n`
    : `  static constexpr double kNumber = 0.5;\n  static inline auto kTune = [] { return 1.5; };\n  static inline tempo::ModuleConfigs kModule{};\n  static inline std::vector<std::array<double, 2>> kOffsets{};\n  static inline tempo::TankConfigs kTank{};\n  static inline tempo::MecanumConfigs kMecanum{};\n  static constexpr double ${helper}(double x) { return x; }\n`;
const otherFile = (lang: L, empty: string, helper: string) => lang === "java" ? empty.replace("    private int x = 1;\n", `${sharedNames(lang, helper)}    private int x = 1;\n`)
  : lang === "python" ? empty.replace("OTHER = 1\n", `${sharedNames(lang, helper)}OTHER = 1\n`) : empty.replace("  int x = 1;\n", `${sharedNames(lang, helper)}  int x = 1;\n`);
const teamFile = (path: string): TeamFile => ({ path, name: path.split("/").at(-1)!, source: disk.get(path)! });

describe.each(LANGUAGES)("random %s Add and Place flows", (lang) => {
  afterAll(() => { vi.unstubAllGlobals(); });
  it(`${FLOWS} files taken over, edited, moved and added elsewhere`, async () => {
    const stats = { flows: 0, steps: 0, refused: 0 };
    const { team, other, empty } = FLOW_FILES[lang];
    for (let seed = 1; seed <= FLOWS; seed++) {
      const r = random(seed * 104729 + lang.length);
      resetFlow();
      useSettingsStore.getState().update({ defaultLang: lang });
      const helper = helperName(r, lang);
      const written = layout(r, lang, chain(r, lang, helper), helper, true).replace(/\r\n/g, "\n");
      const spelledIn: Year = r.chance(0.35) ? "2027" : "2026";
      const original = spelledIn === "2027" ? respellForYear(written, lang, "2027") : written;
      useSettingsStore.setState({ wpilibYear: r.chance(0.5) ? spelledIn : otherYear(spelledIn) });
      const imports = original.split("\n").filter((line) => /^\s*(?:import\b|from\b.*\bimport\b|#\s*include\b)/.test(line));
      disk.set(team, original);
      // most target files declare what the chain names, so the config can move; the rest refuse the move.
      disk.set(other, r.chance(0.7) ? otherFile(lang, empty, helper) : empty);
      stats.flows++;
      const label = () => `${lang} seed ${seed}\n${disk.get(team)}\n---\n${disk.get(other)}`;
      try { await addToFile("setup", teamFile(team), null, "file"); }
      catch {
        // a file Tempo can't take over stays as it was.
        expect(disk.get(team), label()).toBe(original);
        stats.refused++;
        continue;
      }
      expect(disk.get(team)!.replace(/^[\t ]*(?:\/\/|#) tempo:(?:begin|end) config(?:-imports)?\n/gm, ""), label()).toBe(original);
      let home = team;
      for (let step = 0; step < 4; step++) {
        // the user changes the year now and then; a respelling follows only from that.
        if (r.chance(0.1)) changeWpilibYear(otherYear(useSettingsStore.getState().wpilibYear));
        const respelling = !!configSpelling().respell;
        let before = new Map(disk);
        const held = robot();
        const kind = r.next();
        stats.steps++;
        try {
          if (kind < 0.5) {
            const edit = r.pick(EDITS);
            const limits = useSettingsStore.getState();
            const session: Session = { config: robot(), limits: { maxV: limits.maxV, maxA: limits.maxA, maxC: limits.maxC, autoPathLimits: limits.autoPathLimits } };
            if (!editable(edit, session, lang) || edit.needs.some((need) => ["maxV", "maxA"].includes(need))) continue;
            const next = edit.apply(session, r).config;
            useRobotStore.getState().setRobot(() => next);
            if (!setupFile().ready) { useRobotStore.getState().setRobot(() => held); continue; }
            await writeCodeFileNow(setupFile());
          } else if (kind < 0.75) {
            const shown = disk.get(home)!;
            const spots = blockSpots(shown, lang, "config");
            const target = spots?.slots.find((_slot, index) => index !== spots.own);
            if (!target) continue;
            const block = blockText(blockRegions(shown, lang, "config").block!);
            await moveMarkedBlock(setupFile(), target, shown);
            // a move carries the block's text as it is and every line of the file.
            expect(blockText(blockRegions(disk.get(home)!, lang, "config").block!), label()).toBe(block);
            // the block takes the indent of the spot it moves to.
            const lines = (text: string) => text.split("\n").map((line) => line.trim()).filter(Boolean).sort();
            expect(lines(disk.get(home)!), label()).toEqual(lines(shown));
          } else if (home === team) {
            const spots = fileSpots("setup", lang, teamFile(other));
            await addToFile("setup", teamFile(other), spots.at(-1)!.key);
            // the add is done; the write that follows takes the block out of the file it left.
            home = other;
            before = new Map(disk);
            await writeCodeFileNow(setupFile());
            // the file the config left keeps what its own code imports.
            for (const line of imports) if (!/tempo|wpimath|DCMotor|Translation2d|units|numbers|array|vector/i.test(line)) expect(disk.get(team), label()).toContain(line);
          } else continue;
        } catch (error) {
          // a refused step leaves every file as it was and the GUI's edit in place.
          if (error instanceof ConfigSaveError || /hasn't taken|can't|changed|doesn't\. Add/.test(String(error))) {
            for (const [path, text] of before) expect(disk.get(path), `${label()}\n${error}`).toBe(text);
            stats.refused++;
            if (process.env.TEMPO_SAVE_DEBUG) console.log(`[flow refused] ${lang} seed ${seed} step ${step} kind ${kind.toFixed(2)}: ${String(error).slice(0, 190)}`);
            useRobotStore.getState().setRobot(() => held);
            useReadBackStore.setState({ status: {}, removed: null });
            await checkReadBack(["config"]);
            continue;
          }
          throw new Error(`${label()}\n${error instanceof Error ? error.stack : error}`);
        }
        const text = disk.get(home)!;
        const had = fileYears(before.get(home) ?? "", lang);
        if (!respelling && had.length) expect(fileYears(text, lang).filter((entry) => !had.includes(entry)), label()).toEqual([]);
        for (const kept of robot().keptCode?.[lang]?.calls ?? []) {
          const compact = (value: string) => value.replace(/\s+/g, "");
          expect(compact(text), `${label()}\nkept ${kept.text}`).toContain(compact(kept.text));
        }
      }
    }
    console.log(`[property flows] ${lang}: ${stats.flows} files, ${stats.steps} steps, ${stats.refused} refused`);
    expect(stats.steps).toBeGreaterThan(FLOWS);
  }, 900_000);
});
