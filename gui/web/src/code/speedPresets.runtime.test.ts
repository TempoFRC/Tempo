import { beforeAll, beforeEach, expect, test } from "vitest";
import { execFileSync } from "node:child_process";
import { join } from "node:path";
import { repoRoot } from "../test/paths";
import { CPP_COMPILER, runAll } from "../test/stubToolchains";
import { DEFAULT_ROBOT, useRobotStore, type RobotConfig } from "../features/robot/robotStore";
import { MOTORS, deriveConstraints } from "../features/robot/deriveConstraints";
import { presetPatch, SWERVE_PRESETS } from "../features/robot/swervePresets";
import { useSettingsStore } from "../features/settings/settingsStore";
import { defaultPathLimits, pathLimitsForCode } from "../features/robot/defaultLimits";
import { configuredRobotLimits, presetLimits, type MotionLimits } from "../features/paths/pathLimits";
import { robotConfigCode, robotConfigurationIssue } from "../features/robot/code/robotCodegen";
import { quantizeDocument } from "../units/documentPrecision";
import { composerPreset, nativeSpeedLimits, samePrintedLimits } from "./composerLimits";
import { generatePathCode } from "./codegen";

const presets = ["FULL", "CAREFUL", "HALF", "CRAWL"] as const;
const names = { FULL: "Full", CAREFUL: "Careful", HALF: "Half", CRAWL: "Crawl" };

function robots(): RobotConfig[] {
  const corpus: RobotConfig[] = [structuredClone(DEFAULT_ROBOT)];
  for (const mass of [110, 121, 125, 160]) {
    corpus.push({ ...structuredClone(DEFAULT_ROBOT), mass: `${mass} kg`, slip: "50", swervePreset: null,
      driveSpeedAt12V: "3 m/s", modules: DEFAULT_ROBOT.modules.map((module) => ({
        ...module, motor: "CIM", gearing: "6.65", wheel: "0.025 m",
      })) });
  }
  for (const preset of SWERVE_PRESETS) for (const ratio of preset.ratios) {
    const config = structuredClone(DEFAULT_ROBOT);
    config.swervePreset = { label: preset.label, ratio: ratio.name };
    config.modules = config.modules.map((module) => ({ ...module, ...presetPatch(preset, ratio) }));
    corpus.push(config);
  }
  for (const motor of Object.keys(MOTORS)) for (const drivetrainType of ["swerve", "differential"] as const) {
    const config = structuredClone(DEFAULT_ROBOT);
    config.drivetrainType = drivetrainType;
    config.swervePreset = null;
    config.modules = config.modules.map((module) => ({ ...module, motor }));
    config.differential.left.motor = motor;
    config.differential.right.motor = motor;
    corpus.push(config, { ...config, mass: "180 kg", slip: "50" });
    const measured = deriveConstraints(quantizeDocument(config)).driveSpeedAt12VMps * 0.995;
    corpus.push({ ...config, driveSpeedAt12V: `${measured} m/s` });
  }
  // An exported mecanum config carries no drive model; its runtime levels scale the
  // trajectory ceiling. Hand-set ceilings above the hardware estimate separate the two.
  const mecanum = { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "mecanum" as const, swervePreset: null };
  corpus.push(mecanum, { ...mecanum, mass: "180 kg", slip: "50" });
  return corpus.map((config) => quantizeDocument(config));
}

const MANUAL_CEILING = { autoPathLimits: false, maxV: 20, maxA: 30, maxC: 30 };

beforeAll(() => {
  const root = repoRoot;
  execFileSync("cargo", ["build", "--release", "--lib", "-p", "tempo-core", "-j4"],
    { cwd: join(root, "rust"), stdio: "pipe" });
  execFileSync("cmake", ["-S", join(root, "cpp"), "-B", join(root, "cpp/build")], { stdio: "pipe" });
  execFileSync("cmake", ["--build", join(root, "cpp/build"), "--target", "tempo", "-j4"], { stdio: "pipe" });
}, 600000);

beforeEach(() => {
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
});

test("rounded editor caps cannot stand in for native preset calculations", () => {
  const editor = presetLimits("CAREFUL", configuredRobotLimits());
  expect(editor.maxA).toBe(7.937);
  expect(nativeSpeedLimits("CAREFUL").maxA).toBe(0.899 * 9.81 * 0.9);
  expect(composerPreset("CAREFUL", editor)).toBeNull();
});

test("every preset and robot in the corpus agrees with compiled runtime limits or emits explicit values", () => {
  // A leg written with `.speed(Speed.FULL)` or with no call runs the runtime's FULL, which
  // must print the same as the editor's values. Another named level must match exactly.
  expect(CPP_COMPILER, "C++ compiler is required").not.toBeNull();
  const checks: string[] = [];
  const triple = (limits: MotionLimits) => `${limits.maxV}, ${limits.maxA}, ${limits.maxC}`;
  const angular = (limits: MotionLimits) => limits.maxOmega === undefined && limits.maxAlpha === undefined ? []
    : [limits.maxOmega ?? 0, limits.maxAlpha ?? 0];
  const limitsCall = (limits: MotionLimits) => [triple(limits), ...angular(limits)].join(", ");
  const stored = (limits: MotionLimits) => `${triple(limits)}, 0, 0, 0, ${(angular(limits).length ? angular(limits) : [0, 0]).join(", ")}`;
  const corpus = robots().flatMap((config) => config.drivetrainType === "mecanum"
    ? [{ config, settings: {} }, { config, settings: MANUAL_CEILING }] : [{ config, settings: {} }]);
  for (const [index, { config, settings }] of corpus.entries()) {
    useSettingsStore.setState({ ...useSettingsStore.getInitialState(), ...settings }, true);
    useRobotStore.setState({ config });
    const defaults = defaultPathLimits(useSettingsStore.getState(), config);
    expect(robotConfigurationIssue(config, defaults), `robot ${index}`).toBeNull();
    // the config as the editor writes it, which leaves a calculated default limit out
    const body = robotConfigCode(config, "cpp", pathLimitsForCode(useSettingsStore.getState(), config))
      .replace(/^inline const tempo::TempoConfig kConfig = /, "").replace(/;$/, "");
    // the mode each language's source asks of the runtime; all three must agree.
    const mode = (preset: (typeof presets)[number] | undefined, editor: MotionLimits) => {
      const modes = (["java", "python", "cpp"] as const).map((language) => {
        const source = generatePathCode({ id: "route", name: "Route", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, ...defaults, robotLimits: false,
          waypoints: [{ id: "start", x: 1, y: 1, heading: "any" }, { id: "end", x: 2, y: 2, heading: "any", ...(preset ? { preset } : {}) }] }, language);
        const named = preset !== undefined && source.includes(language === "cpp" ? `.speed(tempo::Speed::${names[preset]})` : `.speed(Speed.${preset})`);
        if (named) expect(composerPreset(preset, editor), `${index} ${preset} ${language}`).toBe(preset);
        if (source.includes(".limits(")) {
          expect(source, `${index} ${preset} ${language}`).toContain(`.limits(${limitsCall(editor)})`);
          return "Mode::Explicit";
        }
        return named ? "Mode::Named" : "Mode::Omitted";
      });
      expect(new Set(modes).size, `${index} ${preset}`).toBe(1);
      return modes[0];
    };
    const routeMode = mode(undefined, defaults);
    // the robot's own limits as a route write no call wherever the runtime's Speed.FULL
    // prints the same; a heavy motor-limited robot whose runtime acceleration rounds
    // differently keeps its explicit call.
    expect(routeMode, `robot ${index}`).toBe(samePrintedLimits(defaults, nativeSpeedLimits()) ? "Mode::Omitted" : "Mode::Explicit");
    if (index === 0) expect(routeMode).toBe("Mode::Omitted");
    const comparisons = presets.map((preset) => {
      const editor = presetLimits(preset, configuredRobotLimits(config));
      const legMode = mode(preset, editor);
      const speed = legMode === "Mode::Omitted" ? "Full" : names[preset];
      return `check(tempo::speed_of(tempo::Speed::${speed}, config),
        {${stored(editor)}}, ${legMode}, ${index}, "${preset}", config);`;
    }).join("\n");
    checks.push(`{ const tempo::TempoConfig config = ${body};\ncheck(tempo::speed_of(tempo::Speed::Full, config), {${stored(defaults)}}, ${routeMode}, ${index}, "defaults", config);\n${comparisons}\n}`);
  }
  const source = `#include <tempo/TempoConfig.h>
#include <tempo/SwerveModules.h>
#include <tempo/WheelTread.h>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string_view>
enum class Mode { Explicit, Named, Omitted };
// Limits left to the runtime agree when they print the same: three decimals linear, four angular.
bool printed(double runtime, double stored, double scale) {
  return std::llround(runtime * scale) == std::llround(stored * scale);
}
// the angular limit a leg runs under, as the replanner resolves it: a positive limit
// lowers the robot cap, zero inherits it. The robot cap is the route ceiling's angular
// limit (where a mecanum config keeps it) lowered by the robot-wide one.
double angular_limit(double authored, double robot) {
  return authored > 0.0 ? std::min(authored, robot > 0.0 ? robot : INFINITY) : robot;
}
tempo::TrajectoryConstraints resolved(tempo::TrajectoryConstraints limits, const tempo::detail::RobotConfig& config) {
  limits.max_angular_velocity_rad_s = angular_limit(limits.max_angular_velocity_rad_s,
    angular_limit(config.constraints.max_angular_velocity_rad_s, config.max_angular_velocity_rad_s));
  limits.max_angular_acceleration_rad_s2 = angular_limit(limits.max_angular_acceleration_rad_s2,
    angular_limit(config.constraints.max_angular_acceleration_rad_s2, config.max_angular_acceleration_rad_s2));
  return limits;
}
void check(tempo::TrajectoryConstraints runtime, tempo::TrajectoryConstraints stored,
    Mode mode, int robot, const char* preset, const tempo::TempoConfig& written) {
  const tempo::detail::RobotConfig config = tempo::detail::resolve(written);
  runtime = resolved(runtime, config);
  stored = resolved(stored, config);
  const auto emitted = mode == Mode::Explicit ? stored : runtime;
  const bool same = mode == Mode::Omitted || (mode == Mode::Named && std::string_view(preset) == "FULL")
      ? printed(emitted.max_velocity_mps, stored.max_velocity_mps, 1e3)
          && printed(emitted.max_acceleration_mps2, stored.max_acceleration_mps2, 1e3)
          && printed(emitted.max_centripetal_mps2, stored.max_centripetal_mps2, 1e3)
          && printed(emitted.max_angular_velocity_rad_s, stored.max_angular_velocity_rad_s, 1e4)
          && printed(emitted.max_angular_acceleration_rad_s2, stored.max_angular_acceleration_rad_s2, 1e4)
      : emitted.max_velocity_mps == stored.max_velocity_mps
          && emitted.max_acceleration_mps2 == stored.max_acceleration_mps2
          && emitted.max_centripetal_mps2 == stored.max_centripetal_mps2
          && emitted.max_angular_velocity_rad_s == stored.max_angular_velocity_rad_s
          && emitted.max_angular_acceleration_rad_s2 == stored.max_angular_acceleration_rad_s2;
  if (!same) {
    std::cerr.precision(17);
    std::cerr << robot << " " << preset << ": " << runtime.max_velocity_mps << ", "
      << runtime.max_acceleration_mps2 << ", " << runtime.max_centripetal_mps2 << ", "
      << runtime.max_angular_velocity_rad_s << ", " << runtime.max_angular_acceleration_rad_s2 << "\\n";
    throw std::runtime_error("named preset differs from stored limits");
  }
}
int main() { ${checks.join("\n")} }
`;
  // a corpus robot states a 12 V speed above its motor's free speed on purpose, and the library says so.
  const failures = (output: string) => output.split("\n").filter((line) => line && !line.startsWith("[Tempo] WARNING: drive module:")).join("\n");
  expect(failures(runAll({ "presets.cpp": source }, (dir) => [
    [CPP_COMPILER!, ["-std=c++20", "-ffp-contract=off", "-I", join(repoRoot, "cpp/include"),
      "presets.cpp", join(repoRoot, "cpp/build/libtempo.a"),
      `-Wl,-rpath,${join(repoRoot, "rust/target/release")}`, "-ldl", "-o", "presets"]],
    [join(dir, "presets"), []],
  ]))).toBe("");
}, 60000);
