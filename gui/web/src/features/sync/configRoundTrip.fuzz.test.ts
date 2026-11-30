import { beforeEach, expect, it } from "vitest";
import { DEFAULT_ROBOT, useRobotStore, type RobotConfig } from "../robot/robotStore";
import { bindRobotConstant } from "../robot/constantBindings";
import { robotSetupCode } from "../robot/code/robotSetupCode";
import { SWERVE_PRESETS } from "../robot/swervePresets";
import { useProjectStore } from "../../workspace/projectStore";
import { defaultPathLimits, type DefaultPathLimits } from "../robot/defaultLimits";
import type { Placement } from "../robotCode/where";
import { setupFileSource } from "../robotCode/projectFiles";
import { sourceMask } from "../../code/existing";
import { discoverRobotConfig, type DiscoveredRobotConfig } from "./configSource";
import type { SourceLanguage } from "./managedSource";

type Dialect = { language: SourceLanguage; year: "2026" | "2027"; packageName: string };
const dialects: Dialect[] = [
  { language: "java", year: "2026", packageName: "frc.robot" },
  { language: "java", year: "2027", packageName: "frc.robot" },
  { language: "python", year: "2026", packageName: "" },
  { language: "cpp", year: "2026", packageName: "" },
  { language: "cpp", year: "2026", packageName: "robot" },
];
const seeds = [0x1572026, 0x1572027, 0xdeadbeef, 0xc0ffee];
const cases = Number(process.env.TEMPO_CONFIG_FUZZ_CASES ?? 16);
if (!Number.isSafeInteger(cases) || cases < 1) throw new Error("TEMPO_CONFIG_FUZZ_CASES must be a positive integer.");

function random(seed: number) {
  let state = seed >>> 0;
  const integer = (limit: number) => {
    state ^= state << 13; state ^= state >>> 17; state ^= state << 5;
    return (state >>> 0) % limit;
  };
  return { integer, pick: <T,>(values: readonly T[]): T => values[integer(values.length)] };
}
type Random = ReturnType<typeof random>;

/** the config statements and imports for a robot's settings, as Tempo spells them. */
function configPayload(config: RobotConfig, limits: DefaultPathLimits, dialect: Dialect) {
  return robotSetupCode({ ...config, writtenCode: undefined }, dialect.language, dialect.year, defaultPathLimits(limits, config));
}

/** a whole setup file that declares TempoSetup in the dialect's package or namespace. */
const setupPlacement = (dialect: Dialect): Placement =>
  ({ file: "TempoSetup", path: "TempoSetup", spot: "file", className: "TempoSetup", packageName: dialect.packageName });

/** the setup file Tempo writes for a robot. */
function setupFile(config: RobotConfig, limits: DefaultPathLimits, dialect: Dialect): string {
  return setupFileSource(config, dialect.language, dialect.year, setupPlacement(dialect),
    defaultPathLimits(limits, config)).text;
}

/** an import that is either refused or reads the robot the source states. */
function importIfSupported(source: string, language: SourceLanguage, config: RobotConfig) {
  try { return discoverRobotConfig(source, language, config); }
  catch { return null; }
}
/** the robot a source states. */
function read(source: string, language: SourceLanguage, config: RobotConfig) {
  const found = discoverRobotConfig(source, language, config);
  expect(found).not.toBeNull();
  return found;
}
const configTypes = ["TempoConfig", "ModuleConfigs", "TankConfigs", "TankSideConfigs", "MecanumConfigs", "BumperConfigs", "LimitsConfigs"];
const trimmedLines = (source: string) => source.split(/\r\n|\n|\r/).map(line => line.trim()).filter(Boolean).join("\n");
const crlf = (source: string, rng: Random) => rng.integer(2) ? source.replaceAll("\n", "\r\n") : source;
/** a chain without its comments, spacing and C++ namespace, which a kept line and the line Tempo writes for it have in common. */
const chainCode = (code: string, language: SourceLanguage) => {
  const plain = sourceMask(code, language).code.replace(/\s+/g, "");
  return language === "cpp" ? plain.replace(/(?<![\w:])(?:::)?tempo::/g, "") : plain;
};
const COMMENT = /\/\*|\/\/|#/;
/** the limits a read states, over the ones the file was written with. */
const statedLimits = (found: DiscoveredRobotConfig, limits: DefaultPathLimits): DefaultPathLimits =>
  ({ ...limits, ...found.defaults, autoPathLimits: false });

/**
 * A read of a respelled file writes what the file states. With no comment in a
 * call the write is exact. A call holding a comment is kept as written, and
 * survives a second write and read.
 */
function expectSameChain(found: DiscoveredRobotConfig, expected: ReturnType<typeof configPayload>, limits: DefaultPathLimits, dialect: Dialect) {
  const { language } = dialect;
  const stated = statedLimits(found, limits);
  const written = configPayload(found.config, stated, dialect);
  const kept = found.config.keptCode?.[language]?.calls ?? [];
  if (!kept.length) {
    expect(written).toEqual(expected);
    // the file written in the team's spelling reads back as the same settings.
    const reread = read(setupFile(found.config, stated, dialect), language, found.config)!;
    expect(configPayload(reread.config, statedLimits(reread, stated), dialect)).toEqual(expected);
    return;
  }
  for (const call of kept) {
    expect(call.text).toMatch(COMMENT);
    expect(trimmedLines(written.config)).toContain(trimmedLines(call.text));
  }
  expect(chainCode(written.config, language)).toBe(chainCode(expected.config, language));
  const again = read(setupFile(found.config, stated, dialect), language, found.config)!;
  expect(chainCode(configPayload(again.config, statedLimits(again, stated), dialect).config, language)).toBe(chainCode(expected.config, language));
}

/** the setup file with its imports, type names and spacing written another way; `index` picks the rewrite. */
function syntaxVariant(source: string, dialect: Dialect, rng: Random, index: number): string {
  const { language } = dialect;
  const mode = index % 8;
  if (language === "java") {
    if (mode === 0) source = source.replace(/^import (?!static)[^\n;]+\.([\w$]+);/gm, (_, name: string) =>
      configTypes.includes(name) ? "import com.tempo.config.*;" : _);
    if (mode === 1) source = source.replace(/^import [^\n]+\n/gm, "");
    if (mode === 2) source = source.replace(/^package [^;]+;/, "package robot.subsystems;");
    if (mode === 3) source = source.replace(/\bnew TempoConfig\(\)/g, "new com.tempo.config.TempoConfig()");
    if (mode >= 4) source = source.replace(/\bCONFIG\b/g, "ROBOT_CONFIG");
    source = source.replace(/^import (static )?([^;]+);/gm, (_, stat: string | undefined, owner: string) =>
      `import${rng.pick([" ", "\n\t", " /* type */ "])}${stat ?? ""}${owner.replaceAll(".", rng.pick([".", " \t. ", " /* owner */ .\n "]))}${rng.pick([";", "\n;", " /* end */\n;", " // end\n;"])}`);
  } else if (language === "cpp") {
    const directives = ["using tempo::TempoConfig;", "using namespace tempo;", "namespace tp = tempo;",
      "using Cfg = tempo::TempoConfig;", "typedef tempo::TempoConfig Cfg;", "namespace robot::detail {}",
      "using tempo::TempoConfig;", "namespace tp { using namespace tempo; }"];
    const replacement = ["TempoConfig", "TempoConfig", "tp::TempoConfig", "Cfg", "Cfg", "::tempo::TempoConfig", "TempoConfig", "tp::TempoConfig"][mode];
    source = source.replace("#pragma once\n", `#pragma once\n${directives[mode]}\n`).replaceAll("tempo::TempoConfig{}", `${replacement}{}`);
    if (mode === 1) source = source.replace(/tempo::(TempoConfig|ModuleConfigs|TankConfigs|TankSideConfigs|MecanumConfigs|BumperConfigs|LimitsConfigs|SwerveModules|WheelTread)\b/g, "$1");
    source = source.replace(/::/g, rng.pick(["::", " :: ", "\n ::\t", " /* owner */ :: "]));
    source = source.replace(/^#include\s+(<[^>]+>)/gm, `# include\t$1${rng.pick(["", " // type", " /* type */"])}`);
  } else {
    if (mode === 0) source = "from tempo import TempoConfig as TempoConfig\n" + source;
    if (mode === 1) source = "import tempo as tp\n" + source.replaceAll("TempoConfig()", "tp.TempoConfig()");
    if (mode === 2) source = "from tempo import TempoConfig as Cfg\n" + source.replaceAll("TempoConfig()", "Cfg()");
    if (mode === 3) source = "import tempo\n" + source.replaceAll("TempoConfig()", "tempo.TempoConfig()");
    if (mode === 4) source = "from tempo import TempoConfig as Cfg\n" + source;
    if (mode === 5) source = source.replace(/from tempo import \(([\s\S]*?)\)/, (_, names: string) =>
      `from tempo import \\\n    ${names.split(",").map(name => name.trim()).join(", ")}\n`);
    if (mode === 6) source = source.replace(/from tempo import \(([\s\S]*?)\)/, (_, names: string) =>
      `from tempo import (${names.split(",").map(name => `${name.trim()} as ${name.trim()}`).join(",\n    ")})`);
    if (mode === 7) source = source.replace(/\b(Tempo\w+Config),/, "$1, # type\n");
    source = source.replace(/from tempo import \(/, `from tempo import (\n    ${rng.pick(["", "# types\n    "])}`);
  }
  const comment = language === "python" ? " # value\n        " : " /* value */\n        ";
  source = source.replace(/,\s*(?=[\d.-])/g, rng.pick([", ", ",\n        ", `,${comment}`]));
  if (language !== "python") source = source.replace(/\)\s*\./g, rng.pick([").", ")\n        .", ") /* chain */ ."]));
  return crlf(source, rng);
}

/** the setup file with its config declared another way: a Java module in a helper field, other C++ qualifiers, Python definitions beside `CONFIG`. */
function declarationVariant(source: string, dialect: Dialect, rng: Random): string {
  if (dialect.language === "java") {
    const call = /\.withModule\s*\(/.exec(source)!;
    const start = call.index + call[0].length;
    let end = start, depth = 1;
    while (depth) {
      const character = source[end++];
      if (character === "(") depth++;
      if (character === ")") depth--;
      if (end > source.length) throw new Error("Generated module expression has unmatched parentheses.");
    }
    const module = source.slice(start, end - 1);
    const annotation = rng.pick(["", "@Deprecated", "@java.lang.Deprecated", '@SuppressWarnings("deprecation")',
      '@Deprecated\n    @SuppressWarnings({"deprecation", "removal"})']);
    const modifiers = rng.pick(["static", "static final", "private static final", "public final static", "protected static volatile"]);
    const gap = rng.pick([" ", "\n    ", " /* field */ ", " // field\n    "]);
    const type = rng.pick(["ModuleConfigs", "com.tempo.config.ModuleConfigs"]);
    const helper = `    ${annotation}${gap}${modifiers.split(" ").join(gap)}${gap}${type} hardwareModule = ${module};\n`;
    source = source.slice(0, start) + "hardwareModule" + source.slice(end - 1);
    source = source.replace(/(public final class \w+ \{\n)/, `$1${helper}`);
    if (!source.includes("import com.tempo.config.ModuleConfigs;")) source = source.replace(/^import /m, "import com.tempo.config.ModuleConfigs;\nimport ");
    source = source.replace(/public static final TempoConfig/, `${rng.pick(["public static final", "static final", "private static final", "public final static"])} TempoConfig`);
  } else if (dialect.language === "cpp") {
    const gap = rng.pick([" ", " /* local */ ", " // local\n        "]);
    source = source.replace(/^inline const tempo::TempoConfig(?= kConfig = )/m, () =>
      `${rng.pick(["", "[[maybe_unused]]\n"])}${rng.pick(["auto", "const auto", "auto const", "static const auto", "const static auto"]).split(" ").join(gap)}`);
  } else {
    source = source.replace("CONFIG = (TempoConfig()", `unrelated: int = ${rng.integer(100)}\n\n\n# helper\ndef helper() -> int:\n    return 0\n\n\nCONFIG = (TempoConfig()`);
  }
  return crlf(source, rng);
}

beforeEach(() => {
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  useProjectStore.setState({ paths: {}, autos: {} });
});

it.each(dialects.flatMap(dialect => seeds.map(seed => ({ ...dialect, seed }))))
  ("round-trips randomized $language $year setup files in package '$packageName', seed $seed", (dialect) => {
    const { language } = dialect, rng = random(dialect.seed);
    for (let index = 0; index < cases; index++) {
      const config = structuredClone(DEFAULT_ROBOT);
      config.obstacleMarginM = rng.pick([0, 0.12, undefined]);
      config.mass = `${45 + rng.integer(200) / 10} kg`;
      const hardware = rng.integer(3);
      config.drivetrainType = hardware === 2 ? "differential" : "swerve";
      if (hardware === 1) config.swervePreset = null;
      // every third custom-module robot is mecanum, without drawing from the generator.
      if (hardware === 1 && index % 3 === 2) Object.assign(config, { drivetrainType: "mecanum", strafeEfficiency: index % 2 ? "0.7" : "0.8" });
      else if (hardware === 0) {
        const preset = rng.pick(SWERVE_PRESETS), ratio = rng.pick(preset.ratios);
        config.swervePreset = { label: preset.label, ratio: ratio.name };
        config.modules = config.modules.map(module => ({ ...module, gearing: String(ratio.reduction), wheel: `${preset.wheelDiameterIn * 0.0254 / 2} m` }));
      }
      config.bumper.perCorner = !!rng.integer(2);
      config.bumper.corners.fl = rng.pick(["round", "chamfer", "square"]);
      const limits = { maxV: 4, maxA: 3, maxC: 5, autoPathLimits: false };
      const payload = configPayload(config, limits, dialect);
      expect(payload.configurationError).toBeNull();
      let diagnostic = crlf(setupFile(config, limits, dialect), rng);
      try {
        const adopted = read(diagnostic, language, useRobotStore.getState().config);
        if (adopted) {
          expect(adopted.config.obstacleMarginM).toBe(config.obstacleMarginM ?? 0.10);
          expect(configPayload(adopted.config, statedLimits(adopted, limits), dialect)).toEqual(payload);
          // the config's lines are the statements Tempo wrote; the rest of the file states no config.
          expect(trimmedLines(diagnostic.slice(adopted.range.start, adopted.range.end))).toBe(trimmedLines(payload.config));
          const retained = diagnostic.slice(0, adopted.range.start) + diagnostic.slice(adopted.range.end);
          expect(retained).not.toMatch(/\bTempoConfig\s*[({]|\.with[A-Z_]/);
          expect(retained).toContain(language === "java" ? "public final class TempoSetup {" : language === "python" ? "from tempo import (" : "#pragma once");
        }

        const canonical = { ...config, obstacleMarginM: undefined };
        const canonicalPayload = configPayload(canonical, limits, dialect);
        const cleanSource = setupFile(canonical, limits, dialect);
        diagnostic = cleanSource;
        const clean = read(diagnostic, language, config);
        if (clean) expect(configPayload(clean.config, limits, dialect)).toEqual(canonicalPayload);
        diagnostic = syntaxVariant(cleanSource, dialect, rng, index);
        // respelled imports and a renamed constant leave the chain readable; a constructor named through an
        // alias or a namespace alias is no chain Tempo recognizes.
        const readable = language === "python" ? [0, 3, 4, 5, 6, 7].includes(index % 8) : language === "java";
        const respelled = readable ? read(diagnostic, language, config) : importIfSupported(diagnostic, language, config);
        if (respelled) expectSameChain(respelled, canonicalPayload, limits, dialect);

        const annotatedConfig = language === "java" ? { ...canonical, drivetrainType: "swerve" as const, swervePreset: null } : canonical;
        const annotatedPayload = configPayload(annotatedConfig, limits, dialect);
        diagnostic = declarationVariant(setupFile(annotatedConfig, limits, dialect), dialect, rng);
        const annotated = read(diagnostic, language, annotatedConfig)!;
        if (language === "java") {
          // the module is in a field of the team's, so the call that names it stays as written.
          expect(annotated.config.keptCode!.java!.calls.map((call) => call.text)).toEqual([".withModule(hardwareModule)"]);
          expect(configPayload(annotated.config, statedLimits(annotated, limits), dialect).config)
            .toBe(annotatedPayload.config.replace(/\.withModule\(new ModuleConfigs\(\)[\s\S]*?\)\)\n(?= *\.withModuleOffsets)/, ".withModule(hardwareModule)\n"));
        } else expect(configPayload(annotated.config, statedLimits(annotated, limits), dialect)).toEqual(annotatedPayload);

        if (language === "java") {
          const owner = index % 2 ? "Math" : "Units";
          const expression = `${owner}.mass.in(edu.wpi.first.units.Units.Kilograms)`;
          const bound = bindRobotConstant(canonical, "mass", { expression, value: 54 });
          const generated = robotSetupCode(bound, "java", "2026", limits);
          diagnostic = setupFileSource(bound, "java", "2026", setupPlacement(dialect), limits).text;
          const imported = discoverRobotConfig(diagnostic, "java", bound, { [expression]: 54 })!;
          expect(imported.config.constantBindings?.mass).toEqual({ expression, value: 54 });
          expect(robotSetupCode(imported.config, "java", "2026", { ...limits, ...imported.defaults }).config).toBe(generated.config);
        }
      } catch (cause) {
        throw new Error(`seed=${dialect.seed}, case=${index}, ${language}/${dialect.year}/${dialect.packageName}\n${diagnostic}`, { cause });
      }
    }
  }, 120_000);
