import { beforeEach, describe, expect, it } from "vitest";
import { defaultDestinations, destinationIssue, normalizeDestinations, PIECE_NAME, PIECES, validRelativeSource, type CodeDestinations, type RobotCodeSettings } from "./destinations";
import { homesFromLegacy, legacyPlace, legacySettings, type MigrationContext } from "./homeMigration";
import { insertedAutosFile, pieceLabel, placement } from "./where";
import { robotProjectFiles } from "./projectFiles";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { discoverRobotConfig } from "../sync/configSource";
import { defaultPathLimits } from "../robot/defaultLimits";
import { useSettingsStore } from "../settings/settingsStore";
import { robotSetupCode } from "../robot/code/robotSetupCode";
import { useProjectStore, type AutoProject, type PathProject } from "../../workspace/projectStore";
import { autosFileCode } from "../sync/syncPayload";
import { definitionStatements, emitDocumentCode, parsePathCode } from "../../code";
import { insertedDestinations, ownFileDestinations } from "../../test/destinations";

const robot = structuredClone(DEFAULT_ROBOT);
const emptyAutos = { imports: "", body: "", baseline: {} };
const EXTENSION = { java: ".java", python: ".py", cpp: ".h" } as const;
/** Every piece in a whole file of its own under `team/robot`, the autos in the class TeamAutos. */
const TEAM_FILES: RobotCodeSettings = {
  java: { homes: {
    setup: { path: "team/robot/setup/TeamSetup.java", kind: "file", scope: "team.robot.setup" },
    autos: { path: "team/robot/autos/TeamAutos.java", kind: "file", scope: "team.robot.autos" },
    poses: { path: "team/robot/AutoPoses.java", kind: "file", scope: "team.robot" },
  } },
  python: { homes: {
    setup: { path: "team/robot/setup/team_setup.py", kind: "file" },
    autos: { path: "team/robot/autos/team_autos.py", kind: "file" },
    poses: { path: "team/robot/AutoPoses.py", kind: "file" },
  } },
  cpp: { homes: {
    setup: { path: "team/robot/setup/TeamSetup.h", kind: "file", scope: "team.robot.setup" },
    autos: { path: "team/robot/autos/TeamAutos.h", kind: "file", scope: "team.robot.autos" },
    poses: { path: "team/robot/AutoPoses.h", kind: "file", scope: "team.robot" },
  } },
};
/** A project that never wrote anything and has no Live update entries. */
const nothingWritten = (lang: MigrationContext["lang"]): MigrationContext => ({ codebaseDir: "/robot", lang, local: {}, workspace: {}, stopped: [] });
beforeEach(() => {
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: insertedDestinations() }, true);
  useRobotStore.setState({ config: structuredClone(robot) });
});

describe.each(["java", "python", "cpp"] as const)("%s destinations", (lang) => {
  const own = ownFileDestinations()[lang];

  it("rejects traversal, absolute paths and reserved names, and drops a stored home at such a path", () => {
    for (const part of ["..", ".", "", "C:", "a\\b", "a\u0000b"]) {
      for (const prefix of ["", "src/"]) for (const suffix of ["", "/file.java"]) {
        const path = prefix + part + suffix;
        expect(validRelativeSource(path)).toBe(false);
        for (const kind of ["file", "block"] as const) {
          expect(normalizeDestinations({ [lang]: { homes: { autos: { path, kind } } } })[lang].homes).toEqual({});
        }
      }
    }
    expect(validRelativeSource("/tmp/Outside" + EXTENSION[lang])).toBe(false);
  });

  it("refuses a whole file whose name can't name the class it declares or the module code imports", () => {
    for (const piece of PIECES) {
      // a Python autos module declares the class its name spells in Pascal case: none.py declares None.
      // A Python config or waypoints file declares no class, so none.py is a module like any other.
      for (const stem of ["Bad Name", "a;run()", "9Name", "drive-config", lang === "python" ? "none" : "static"]) {
        const whole: CodeDestinations = { homes: { ...own.homes, [piece]: { path: `team/${stem}${EXTENSION[lang]}`, kind: "file" } } };
        expect(destinationIssue(whole, lang) === null, `${piece} ${stem}`).toBe(lang === "python" && piece !== "autos" && stem === "none");
        // a team file a block goes into keeps whatever name it has, unless generated code imports it as a Python module:
        // the configure call imports the config's file, and the autos import the waypoints'.
        const block: CodeDestinations = { homes: { ...own.homes, [piece]: { path: `team/${stem}${EXTENSION[lang]}`, kind: "block" } } };
        expect(destinationIssue(block, lang) === null, `${piece} ${stem} block`).toBe(lang !== "python" || piece === "autos" || stem === "none");
      }
    }
    expect(destinationIssue(own, lang)).toBeNull();
    expect(destinationIssue(defaultDestinations()[lang], lang)).toBeNull();
  });

  it("refuses a whole file another piece shares, and lets blocks share a file", () => {
    for (const piece of PIECES) for (const other of PIECES) {
      if (piece === other) continue;
      const path = own.homes[piece]!.path;
      for (const kind of ["file", "block"] as const) {
        expect(destinationIssue({ homes: { ...own.homes, [other]: { path, kind } } }, lang), `${piece} ${other} ${kind}`).toMatch(/can hold one piece/);
      }
      const team = `team/Shared${EXTENSION[lang]}`;
      expect(destinationIssue({ homes: { ...own.homes, [piece]: { path: team, kind: "block" }, [other]: { path: team, kind: "block" } } }, lang)).toBeNull();
    }
  });

  it("places each piece at its home's path, names it by the file, and reads stored homes back unchanged", () => {
    for (const destinations of [own, insertedDestinations()[lang], TEAM_FILES[lang]]) {
      expect(normalizeDestinations({ [lang]: destinations })[lang]).toEqual(destinations);
      for (const piece of PIECES) {
        const home = destinations.homes[piece]!;
        const at = placement(piece, lang, destinations)!;
        expect(at).toMatchObject({ path: home.path, file: home.path.split("/").at(-1) });
        expect(at.connected === true).toBe(home.kind === "block");
        expect(at.spot === "file").toBe(home.kind === "file");
        expect(pieceLabel(piece, lang, destinations)).toBe(at.file);
      }
    }
    for (const piece of PIECES) {
      expect(placement(piece, lang, defaultDestinations()[lang])).toBeNull();
      expect(pieceLabel(piece, lang, defaultDestinations()[lang])).toBe(PIECE_NAME[piece]);
    }
  });

  it("round-trips the configuration through the setup file at custom destinations", () => {
    const destinations = TEAM_FILES[lang];
    const limits = defaultPathLimits(useSettingsStore.getState(), robot);
    const files = robotProjectFiles(robot, lang, "2026", destinations, emptyAutos, [], limits);
    for (const file of files) expect(validRelativeSource(file.destination.path)).toBe(true);
    const setup = files.find((file) => file.id === "setup")!;
    expect(setup.destination.path).toBe(lang === "java" ? "team/robot/setup/TeamSetup.java" : lang === "python" ? "team/robot/setup/team_setup.py" : "team/robot/setup/TeamSetup.h");
    expect(setup.wholeFile).toBe(true);
    const found = discoverRobotConfig(setup.text, lang, structuredClone(DEFAULT_ROBOT));
    expect(found).not.toBeNull();
    expect(robotSetupCode(found!.config, lang, "2026", found!.defaults as typeof limits).config).toBe(robotSetupCode(robot, lang, "2026", limits).config);
  });

  it.each(["rad", "deg"] as const)("writes every path into the autos class in a form the path parser reads back, %s", (angleUnit) => {
    const turn = (id: string, name: string, heading: number): PathProject => ({ id, name, createdAt: 0, updatedAt: 0,
      fieldLen: 16.54, fieldWid: 8.07, maxV: 3, maxA: 3, maxC: 8,
      waypoints: [{ x: 1, y: 2, heading: { fixedRad: heading } }, { x: 3, y: 4, heading: { fixedRad: -heading },
        tolerance: { transM: 0.1, rotRad: 0.05 } }],
      rotTargets: [{ id: "aim", segment: 1, at: 0.5, kind: "angle", rad: heading / 2 }] });
    const paths = { a: turn("a", "Left turn", 0.7854), b: turn("b", "Right turn", -2.3562) };
    const auto: AutoProject = { id: "auto", name: "Both turns", createdAt: 0, updatedAt: 0, semanticRevision: 0,
      root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "one", composerId: "a" }, { kind: "composer", id: "two", composerId: "b" }] } };
    useProjectStore.setState({ paths, autos: { auto } });
    useSettingsStore.setState({ angularUnit: angleUnit, defaultLang: lang });
    const destinations = TEAM_FILES[lang];
    const files = robotProjectFiles(robot, lang, "2026", destinations, autosFileCode(lang), [],
      defaultPathLimits(useSettingsStore.getState(), robot), { angleUnit });
    const written = definitionStatements(files.find((file) => file.id === "autos")!.text, lang);
    for (const path of Object.values(paths)) {
      const emitted = emitDocumentCode("path", path, lang, { angleUnit });
      expect(emitted.ok).toBe(true);
      if (!emitted.ok) continue;
      const [symbol, statement] = [...definitionStatements(emitted.full, lang)][0];
      // the path tab and the autos file name a path alike, so desktop detection matches it by symbol.
      expect(written.get(symbol), symbol).toBe(statement);
      if (angleUnit === "deg") {
        expect(emitted.full).toMatch(lang === "cpp" ? /units::degree_t\{(?:45|-135)\}/ : /Rotation2d\.fromDegrees\((?:45|-135)\)/);
      }
      const parsed = parsePathCode(emitted.full, lang, { current: path, effects: new Map() });
      expect(parsed.ok).toBe(true);
      if (parsed.ok) expect(emitDocumentCode("path", parsed.doc, lang, { angleUnit })).toEqual(emitted);
    }
  });

  it("keeps a connected autos file stored by its path as the home of a block", () => {
    const path = lang === "java" ? "frc/robot/Autos.java" : lang === "python" ? "robotcontainer.py" : "RobotContainer.cpp";
    const migrated = homesFromLegacy(legacySettings(undefined, lang, path), nothingWritten(lang));
    expect(migrated[lang].homes).toEqual({ autos: { path, kind: "block" } });
    expect(placement("autos", lang, migrated[lang])!.path).toBe(path);
  });
});

describe("the file whose members inserted autos can name", () => {
  it.each(["java", "python", "cpp"] as const)("is the team file the autos are a block in, in %s, and nothing for a whole autos file or no file", (lang) => {
    const inserted = insertedDestinations()[lang];
    expect(insertedAutosFile(lang, inserted)).toBe(placement("autos", lang, inserted)!.path);
    expect(insertedAutosFile(lang, { homes: { ...inserted.homes, autos: { path: "frc/robot/Autos.java", kind: "block" } } })).toBe("frc/robot/Autos.java");
    expect(insertedAutosFile(lang, ownFileDestinations()[lang])).toBe("");
    expect(insertedAutosFile(lang, defaultDestinations()[lang])).toBe("");
  });
});

describe("C++ source spellings", () => {
  it.each(["cxx", "hh", "cc", "hpp"])("keeps a connected .%s file stored by its path as the autos' home", (extension) => {
    const legacy = legacySettings(undefined, "cpp", `team/RobotContainer.${extension}`);
    expect(legacy.cpp.autosClass).toBe("team.RobotContainer");
    expect(homesFromLegacy(legacy, nothingWritten("cpp")).cpp.homes).toEqual({ autos: { path: `team/RobotContainer.${extension}`, kind: "block" } });
  });
});

it("ignores the drivetrain destination and setup placement an older workspace saved", () => {
  const saved = legacySettings({ java: { packageName: "frc.robot", autosClass: "", posesClass: "FieldPoses", drivetrainClass: "subsystems.Drive", separateSetup: false,
    setupClass: "TeamSetup", files: { drivetrain: "frc/robot/subsystems/Drive.java" } } }, "java");
  expect(saved.java).toEqual({ packageName: "frc.robot", setupClass: "TeamSetup", autosClass: "", posesClass: "FieldPoses" });
  expect(homesFromLegacy(saved, nothingWritten("java")).java).toEqual({ homes: {} });
});

it("reads a saved class name that repeats its package relative to the package", () => {
  const saved = legacySettings({ java: { packageName: "frc.robot", setupClass: "TempoSetup", autosClass: "frc.robot.Autos", posesClass: "FieldPoses" } }, "java");
  expect(saved.java.autosClass).toBe("Autos");
  expect(legacyPlace("autos", "java", saved.java).path).toBe("frc/robot/Autos.java");
});
