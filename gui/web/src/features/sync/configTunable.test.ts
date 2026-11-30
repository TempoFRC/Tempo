import { describe, expect, it } from "vitest";
import { DEFAULT_ROBOT, type RobotConfig } from "../robot/robotStore";
import { importedPathLimits, pathLimitsForCode, type DefaultPathLimits } from "../robot/defaultLimits";
import { heldSettings, heldTerrainCaps } from "../robot/tuning";
import type { Placement } from "../robotCode/where";
import { setupFileSource } from "../robotCode/projectFiles";
import { discoverRobotConfig } from "./configSource";

type Language = "java" | "python" | "cpp";
const LANGUAGES: Language[] = ["java", "python", "cpp"];
const robot = (): RobotConfig => structuredClone(DEFAULT_ROBOT);
const place: Placement = { file: "TempoSetup", path: "TempoSetup", spot: "file", className: "TempoSetup", packageName: "frc.robot" };
const calculated: DefaultPathLimits = { maxV: 4, maxA: 3, maxC: 5, autoPathLimits: true };
const file = (config: RobotConfig, language: Language, limits: DefaultPathLimits = calculated) =>
  setupFileSource(config, language, "2026", place, pathLimitsForCode(limits, config)).text;
const read = (text: string, language: Language, current = robot(), constants?: Record<string, number>) => discoverRobotConfig(text, language, current, constants)!;
const spell = (name: string, language: Language) => language === "java" ? name : name.replace("PID", "Pid").replace(/[A-Z]/g, (letter) => `_${letter.toLowerCase()}`);
const head = (type: string, language: Language) => language === "java" ? `new ${type}()` : language === "python" ? `${type}()` : `tempo::${type}{}`;
const call = (name: string, language: Language, ...args: string[]) => `.${spell(name, language)}(${args.join(", ")})`;

/** the source with `line` added as its own chain line after the call that sets the frame. */
function withLine(text: string, language: Language, line: string): string {
  const frame = language === "java" ? /^( *)\.withFrame\(.*$/m : /^( *)\.with_frame\(.*$/m;
  return text.replace(frame, (found, indent: string) => `${found}\n${indent}${line}`);
}
/** the source with `member` added to the swerve module preset. */
function onModule(text: string, language: Language, member: string): string {
  const preset = language === "cpp" ? /(kraken_x60_foc\(\), 60\.0\))/ : /(\(1\), 60\))/;
  return text.replace(preset, `$1${member}`);
}

/** each language's spellings of a variable, a method reference or bound call, and a lambda. */
const SUPPLIERS: Record<Language, (name: string) => string[]> = {
  java: (name) => [name, `${name}::get`, `() -> ${name}.get()`, `() -> Units.feetToMeters(${name}.get())`],
  python: (name) => [name, `${name}.get`, `lambda: ${name}.get()`, `lambda: units.feetToMeters(${name}.get())`],
  cpp: (name) => [name, `[&] { return ${name}.Get(); }`, `[&]() { return std::max(1.0, ${name}.Get()); }`],
};

/** a tunable member of a builder, with a plain sibling the GUI goes on editing. */
const GROUP_MEMBERS: { group: string; type: string; name: string; slot: string; sibling: string; value: string; args?: (value: string, language: Language) => string[] }[] = [
  { group: "withLimits", type: "LimitsConfigs", name: "maxVelocity", slot: "maxV", sibling: "maxAcceleration", value: "8.5" },
  { group: "withLimits", type: "LimitsConfigs", name: "maxAcceleration", slot: "maxA", sibling: "maxVelocity", value: "3.5" },
  { group: "withLimits", type: "LimitsConfigs", name: "maxCentripetal", slot: "maxC", sibling: "maxVelocity", value: "3.5" },
  { group: "withLimits", type: "LimitsConfigs", name: "maxAngularVelocity", slot: "maxAngularVelocityRadS", sibling: "maxVelocity", value: "3.5" },
  { group: "withLimits", type: "LimitsConfigs", name: "maxAngularAcceleration", slot: "maxAngularAccelerationRadS2", sibling: "maxVelocity", value: "3.5" },
  { group: "withReplanning", type: "ReplanningConfigs", name: "drift", slot: "replanning.drift", sibling: "rate", value: "20" },
  { group: "withReplanning", type: "ReplanningConfigs", name: "rate", slot: "replanning.rate", sibling: "blend", value: "0.2" },
  { group: "withReplanning", type: "ReplanningConfigs", name: "blend", slot: "replanning.blend", sibling: "rate", value: "20" },
  { group: "withTerrain", type: "TerrainConfigs", name: "defaultCap", slot: "terrain.defaultCap", sibling: "cap", value: "2.5", },
  { group: "withTerrain", type: "TerrainConfigs", name: "cap", slot: "terrain.cap.bumpLeft", sibling: "defaultCap", value: "2.5",
    args: (value) => ['"bumpLeft"', value] },
];

const siblingArgs = (entry: typeof GROUP_MEMBERS[number]) => entry.sibling === "cap" ? ['"trench"', entry.value] : [entry.value];

describe.each(LANGUAGES)("tunable values in %s", (language) => {
  const tunable = language === "python" ? "k_tuned" : "kTuned";

  for (const entry of GROUP_MEMBERS) {
    it.each(SUPPLIERS[language](tunable))(`keeps ${entry.group}.${entry.name} as %s beside a plain value`, (supplier) => {
      const member = call(entry.name, language, ...(entry.args?.(supplier, language) ?? [supplier]));
      const sibling = call(entry.sibling, language, ...siblingArgs(entry));
      const line = call(entry.group, language, `${head(entry.type, language)}${member}${sibling}`);
      const found = read(withLine(file(robot(), language), language, line), language);
      expect(found.config.keptCode![language]!.calls.map((kept) => kept.text)).toEqual([member]);
      expect(heldSettings(found.config.keptCode, found.config.writtenCode, language).has(entry.slot)).toBe(true);
      const limits = importedPathLimits(found.defaults, calculated, found.config, found.heldLimits);

      // a save with nothing changed holds the line exactly.
      expect(file(found.config, language, limits)).toContain(line);
      // a GUI edit elsewhere keeps the supplier and the sibling.
      const edited = { ...found.config, mass: "60 kg" };
      const second = file(edited, language, limits);
      expect(second).toContain(member);
      expect(second).toContain(sibling);

      // the file read back holds the same supplier, and the next edit keeps it.
      const again = read(second, language, edited);
      expect(again.config.keptCode![language]!.calls.map((kept) => kept.text)).toEqual([member]);
      const third = file({ ...again.config, mass: "61 kg" }, language, importedPathLimits(again.defaults, limits, again.config, again.heldLimits));
      expect(third).toContain(member);
      expect(third).toContain(sibling);
    });

    it(`edits the plain value beside ${entry.group}.${entry.name}`, () => {
      const supplier = SUPPLIERS[language](tunable)[1];
      const member = call(entry.name, language, ...(entry.args?.(supplier, language) ?? [supplier]));
      const line = call(entry.group, language, `${head(entry.type, language)}${member}${call(entry.sibling, language, ...siblingArgs(entry))}`);
      const found = read(withLine(file(robot(), language), language, line), language);
      const limits = importedPathLimits(found.defaults, calculated, found.config, found.heldLimits);
      let config = found.config, next = limits;
      const tuning = config.tuning ?? {};
      if (entry.sibling === "maxAcceleration") next = { ...limits, maxA: 7.5 };
      else if (entry.sibling === "maxVelocity") next = { ...limits, maxV: 3.25 };
      else if (entry.sibling === "rate") config = { ...config, tuning: { ...tuning, replanning: { ...tuning.replanning, rate: 30 } } };
      else if (entry.sibling === "blend") config = { ...config, tuning: { ...tuning, replanning: { ...tuning.replanning, blend: 0.4 } } };
      else if (entry.sibling === "defaultCap") config = { ...config, tuning: { ...tuning, terrain: { ...tuning.terrain, defaultCap: 3.1 } } };
      else config = { ...config, tuning: { ...tuning, terrain: { ...tuning.terrain, caps: [{ id: "trench", mps: 3.1 }] } } };
      const written = file(config, language, next);
      expect(written).toContain(member);
      const changed = entry.sibling === "maxAcceleration" ? "7.5" : entry.sibling === "maxVelocity" ? "3.25"
        : entry.sibling === "rate" ? "30" : entry.sibling === "blend" ? "0.4" : "3.1";
      expect(written).toContain(entry.sibling === "cap" ? `.cap("trench", ${changed}` : `.${spell(entry.sibling, language)}(${changed}`);
    });
  }

  const MODULE_MEMBERS = [["cof", "cof"], ["topSpeed", "driveSpeedAt12V"], ["statorCurrentLimit", "slip"], ["supplyCurrentLimit", "supplyCurrentLimit"]] as const;
  for (const [name, slot] of MODULE_MEMBERS) {
    it.each(SUPPLIERS[language](tunable))(`keeps the module's ${name} as %s`, (supplier) => {
      const member = call(name, language, supplier);
      const found = read(onModule(file(robot(), language), language, member), language);
      expect(found.config.keptCode![language]!.calls.map((kept) => kept.text)).toEqual([member]);
      expect(heldSettings(found.config.keptCode, found.config.writtenCode, language).has(slot)).toBe(true);
      const edited = { ...found.config, mass: "60 kg", modules: found.config.modules.map((module) => ({ ...module, wheel: "0.05 m" })) };
      const second = file(edited, language);
      expect(second).toContain(member);
      expect(second).toContain(call("wheelRadius", language, "0.05"));
      const again = read(second, language, edited);
      expect(file({ ...again.config, mass: "61 kg" }, language)).toContain(member);
    });
  }

  const CHAIN_CALLS: [string, (value: string) => string[], string[]][] = [
    ["withLag", (value) => [value], ["lagS"]],
    ["withObstacleMargin", (value) => [value], ["obstacleMarginM"]],
    ["withTolerance", (value) => [value, value], ["toleranceM", "toleranceRad"]],
    ["withPID", (value) => [value, value], ["pid.translation.p", "pid.rotation.d"]],
    ["withTunablePID", (value) => [value, value], ["pid.translation.p", "pid.rotation.d"]],
  ];
  for (const [name, args, slots] of CHAIN_CALLS) {
    it.each(SUPPLIERS[language](tunable))(`keeps ${name} as %s through edits`, (supplier) => {
      const line = call(name, language, ...args(supplier));
      const found = read(withLine(file(robot(), language), language, line), language);
      expect(found.config.keptCode![language]!.calls.map((kept) => kept.text)).toEqual([line]);
      const held = heldSettings(found.config.keptCode, found.config.writtenCode, language);
      for (const slot of slots) expect(held.has(slot)).toBe(true);
      const edited = { ...found.config, mass: "60 kg" };
      const second = file(edited, language);
      expect(second).toContain(line);
      const again = read(second, language, edited);
      expect(file({ ...again.config, slip: "70" }, language)).toContain(line);
    });
  }

  it("keeps a variable tolerance beside a plain one, which stays editable", () => {
    const angle = language === "java" ? "Degrees.of(2)" : language === "python" ? "math.radians(2)" : "2_deg";
    const line = call("withTolerance", language, tunable, angle);
    const found = read(withLine(file(robot(), language), language, line), language);
    expect(found.config.keptCode).toBeUndefined();
    const held = heldSettings(found.config.keptCode, found.config.writtenCode, language);
    expect(held.has("toleranceM")).toBe(true);
    expect(held.has("toleranceRad")).toBe(false);
    expect(file({ ...found.config, slip: "70" }, language)).toContain(line);
    const written = file({ ...found.config, tuning: { ...found.config.tuning, toleranceRad: 3 * Math.PI / 180 } }, language);
    expect(written).toContain(tunable);
    expect(written).toContain(language === "java" ? "Degrees.of(3)" : language === "python" ? "math.radians(3)" : "3_deg");
  });

  it("keeps a variable gain inside PIDConstants, and the other gains stay editable", () => {
    const gains = (value: string) => language === "java" ? `new PIDConstants(${tunable}, 0, ${value})`
      : language === "python" ? `PIDConstants(${tunable}, 0, ${value})` : `tempo::PidConstants{${tunable}, 0, ${value}}`;
    const rotation = language === "java" ? "new PIDConstants(7, 0, 0)" : language === "python" ? "PIDConstants(7, 0, 0)" : "tempo::PidConstants{7, 0, 0}";
    const line = call("withPID", language, gains("0.1"), rotation);
    const found = read(withLine(file(robot(), language), language, line), language);
    expect(found.config.keptCode).toBeUndefined();
    expect(heldSettings(found.config.keptCode, found.config.writtenCode, language).has("pid.translation.p")).toBe(true);
    expect(file({ ...found.config, slip: "70" }, language)).toContain(line);
    const pid = structuredClone(found.config.tuning!.pid!);
    pid.translation.d = 0.2;
    const written = file({ ...found.config, tuning: { ...found.config.tuning, pid } }, language);
    expect(written).toContain(gains("0.2"));
  });

  it("lists a kept terrain cap by its id", () => {
    const supplier = SUPPLIERS[language](tunable)[1];
    const line = call("withTerrain", language, `${head("TerrainConfigs", language)}${call("cap", language, '"bumpLeft"', supplier)}${call("cap", language, '"trench"', "2.5")}`);
    const found = read(withLine(file(robot(), language), language, line), language);
    expect(heldTerrainCaps(found.config.keptCode, language)).toEqual(["bumpLeft"]);
    expect(found.config.tuning!.terrain!.caps).toEqual([{ id: "trench", mps: 2.5 }]);
  });
});

describe("a Java variable the constants file resolves", () => {
  const source = (line: string) => withLine(file(robot(), "java"), "java", line);

  it("shows its value, is held, and a save never replaces it", () => {
    const line = ".withLimits(new LimitsConfigs().maxVelocity(Constants.kMaxV).maxAcceleration(8.5))";
    const found = read(source(line), "java", robot(), { "Constants.kMaxV": 4.25 });
    expect(found.defaults).toEqual({ maxV: 4.25, maxA: 8.5 });
    expect(found.config.keptCode).toBeUndefined();
    expect(heldSettings(found.config.keptCode, found.config.writtenCode, "java").has("maxV")).toBe(true);
    const limits = importedPathLimits(found.defaults, calculated, found.config, found.heldLimits);
    expect(file(found.config, "java", limits)).toContain(line);
    const edited = file({ ...found.config, mass: "60 kg" }, "java", { ...limits, maxA: 7.5 });
    expect(edited).toContain(".maxVelocity(Constants.kMaxV)");
    expect(edited).toContain(".maxAcceleration(7.5)");
    // a stored value that moved does not reach the team's variable either.
    expect(file(found.config, "java", { ...limits, maxV: 3 })).toContain(".maxVelocity(Constants.kMaxV)");
  });

  it("holds a terrain cap written as a constant", () => {
    const line = '.withTerrain(new TerrainConfigs().cap("bumpLeft", Constants.kBump).cap("trench", 2.5))';
    const found = read(source(line), "java", robot(), { "Constants.kBump": 1.5 });
    expect(heldSettings(found.config.keptCode, found.config.writtenCode, "java").has("terrain.cap.bumpLeft")).toBe(true);
    const terrain = found.config.tuning!.terrain!;
    const edited = { ...found.config, tuning: { ...found.config.tuning, terrain: { ...terrain, caps: terrain.caps!.map((cap) => cap.id === "trench" ? { ...cap, mps: 3 } : cap) } } };
    const written = file(edited, "java");
    expect(written).toContain('.cap("bumpLeft", Constants.kBump)');
    expect(written).toContain('.cap("trench", 3.0)');
  });

  it("leaves a binding made on the constants card editable", () => {
    const bound = { ...robot(), slip: "70", constantBindings: { slip: { expression: "Constants.kStator", value: 70 } } };
    const found = read(file(bound, "java"), "java", bound, { "Constants.kStator": 70 });
    expect(found.config.constantBindings?.slip?.expression).toBe("Constants.kStator");
    expect(heldSettings(found.config.keptCode, found.config.writtenCode, "java").has("slip")).toBe(false);
  });
});

describe("a tank's grip as a variable", () => {
  it.each(LANGUAGES)("keeps the editor's value and the line in %s", (language) => {
    const tank = { ...robot(), drivetrainType: "differential" as const, cof: "1.3", autoCof: false, wheelTread: null };
    const supplier = SUPPLIERS[language]("kGrip")[0];
    const source = file(tank, language).replace(/\.cof\(1\.3\)/, call("cof", language, supplier));
    expect(source).toContain(call("cof", language, supplier));
    const found = read(source, language, tank);
    expect(found.config.cof).toBe("1.3");
    expect(file({ ...found.config, mass: "60 kg" }, language)).toContain(call("cof", language, supplier));
  });
});

describe("values stated at a default", () => {
  const stated: Record<Language, { line: string; find: string; other: (config: RobotConfig) => RobotConfig }[]> = {
    java: [
      { line: ".withObstacleMargin(0.1)", find: ".withObstacleMargin(0.1)", other: (config) => ({ ...config, mass: "60 kg" }) },
    ],
    python: [
      { line: ".with_obstacle_margin(0.1)", find: ".with_obstacle_margin(0.1)", other: (config) => ({ ...config, mass: "60 kg" }) },
    ],
    cpp: [
      { line: ".with_obstacle_margin(0.1)", find: ".with_obstacle_margin(0.1)", other: (config) => ({ ...config, mass: "60 kg" }) },
    ],
  };

  it.each(LANGUAGES)("keeps a call at its default in %s", (language) => {
    for (const { line, find, other } of stated[language]) {
      const found = read(withLine(file(robot(), language), language, line), language);
      expect(found.config.keptCode).toBeUndefined();
      expect(file(other(found.config), language)).toContain(find);
    }
  });

  const MODULE_DEFAULTS: Record<Language, { member: string; next: string; change: (config: RobotConfig) => RobotConfig }[]> = {
    java: [
      { member: ".wheelRadius(Inches.of(2))", next: ".wheelRadius(Inches.of(2.1))", change: (config) => ({ ...config, modules: config.modules.map((module) => ({ ...module, wheel: "2.1 in" })) }) },
      { member: ".ratio(6.75)", next: ".ratio(7)", change: (config) => ({ ...config, modules: config.modules.map((module) => ({ ...module, gearing: "7" })) }) },
    ],
    python: [
      { member: ".wheel_radius(units.inchesToMeters(2))", next: ".wheel_radius(units.inchesToMeters(2.1))", change: (config) => ({ ...config, modules: config.modules.map((module) => ({ ...module, wheel: "2.1 in" })) }) },
    ],
    cpp: [
      { member: ".wheel_radius(2_in)", next: ".wheel_radius(2.1_in)", change: (config) => ({ ...config, modules: config.modules.map((module) => ({ ...module, wheel: "2.1 in" })) }) },
    ],
  };

  it.each(LANGUAGES)("keeps a module override at the preset's value in %s, and its unit once it moves", (language) => {
    for (const { member, next, change } of MODULE_DEFAULTS[language]) {
      const base = file(robot(), language);
      const preset = language === "java" && member.startsWith(".ratio") ? base.replace(/SDS\.MK4i\(\w+,/, "SDS.MK4i(L2,") : base;
      const found = read(onModule(preset, language, member), language);
      expect(found.config.keptCode).toBeUndefined();
      expect(file({ ...found.config, slip: "70" }, language)).toContain(member);
      expect(file(change(found.config), language)).toContain(next);
    }
  });

  it.each(LANGUAGES)("keeps a side thickness equal to the rest in %s until the rest move", (language) => {
    const line = call("withBumpers", language, `${head("BumperConfigs", language)}${call("thickness", language, "0.083")}${call("frontThickness", language, "0.083")}`);
    const source = file(robot(), language).replace(call("withBumpers", language, `${head("BumperConfigs", language)}${call("thickness", language, "0.083")}`), line);
    expect(source).toContain(line);
    const found = read(source, language);
    expect(file({ ...found.config, slip: "70" }, language)).toContain(call("frontThickness", language, "0.083"));
    const moved = { ...found.config, bumper: { ...found.config.bumper, front: "0.1 m", back: "0.1 m", left: "0.1 m", right: "0.1 m" } };
    const written = file(moved, language);
    expect(written).not.toContain("0.083");
    expect(written).toContain(call("thickness", language, "0.1"));
  });
});
