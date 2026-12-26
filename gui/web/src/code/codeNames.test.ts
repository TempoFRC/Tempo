import { QuantityError } from "../units/measurements";
import { describe, expect, it } from "vitest";
import { generatePathSource, generateRoutineSource, pathCodeName } from "./codegen";
import { parsePathCode } from "./lowerComposer";
import { parseAutoCode } from "./lowerSetlist";
import { AUTO_LOOKUP, AUTOS, BACK_OUT_AUTO, COLLECT_BALLS, COMMANDS, DEPOT_SWEEP, EFFECTS, EVERYTHING_AUTO, FEATURED, PATHS } from "./testFixtures";
import { buildNamedCommandLookup } from "../features/bindings/commandLookup";
import { buildCommandCallMap } from "../features/bindings/extensionResolve";
import { buildSensorLookup } from "../features/bindings/sensorLookup";
import type { NamedCommand } from "../features/robot/robotStore";
import type { PathProject } from "../workspace/projectStore";

const LANGUAGES = ["java", "python", "cpp"] as const;
/** a default definition name: snake_case in Python, lowerCamel elsewhere. */
const S = (language: string, camel: string) => language === "python" ? camel.replace(/[A-Z]/g, (c) => `_${c.toLowerCase()}`) : camel;

describe("names edited in declarations", () => {
  it.each(LANGUAGES)("saves a %s path declaration name and restores its default", (language) => {
    const source = generatePathSource(FEATURED, language, EFFECTS).source;
    const symbol = pathCodeName(FEATURED, language);
    const typed = source.replace(`${symbol} =`, "My_Path =");
    const result = parsePathCode(typed, language, { current: FEATURED, effects: EFFECTS });
    expect(result).toMatchObject({ ok: true, doc: { ...FEATURED, codeName: "My_Path" } });
    if (!result.ok) return;
    for (const other of LANGUAGES) expect(generatePathSource(result.doc, other, EFFECTS).source).toContain("My_Path =");
    const restored = parsePathCode(typed.replace("My_Path =", `${symbol} =`), language, { current: result.doc, effects: EFFECTS });
    expect(restored).toMatchObject({ ok: true, doc: FEATURED });
    if (restored.ok) expect(restored.doc.codeName).toBeUndefined();
  });

  it.each(LANGUAGES)("saves a %s auto declaration name without changing its title or steps", (language) => {
    const generated = generateRoutineSource(EVERYTHING_AUTO, language, AUTO_LOOKUP);
    if (!generated.ok) throw new Error(JSON.stringify(generated.issues));
    const region = generated.value.regions.find(region => region.kind === "authored")!;
    const typed = region.text.replace(`${S(language, "everythingAuto")} =`, "My_Auto =");
    expect(typed).not.toBe(region.text);
    const context = { current: EVERYTHING_AUTO, paths: PATHS, autos: AUTOS, commands: COMMANDS };
    const result = parseAutoCode(typed, language, context);
    expect(result).toMatchObject({ ok: true, doc: { ...EVERYTHING_AUTO, codeName: "My_Auto" } });
    if (!result.ok) return;
    const again = parseAutoCode(result.authored ?? typed, language, { ...context, current: result.doc });
    expect(again).toMatchObject({ ok: true, doc: result.doc });
    if (language === "cpp") expect(result.authored).not.toContain("everythingAuto.");
  });

  it.each(LANGUAGES)("renames a %s auto through its Setlist's name and keeps the declaration's name", (language) => {
    const generated = generateRoutineSource(DEPOT_SWEEP, language, AUTO_LOOKUP);
    if (!generated.ok) throw new Error(JSON.stringify(generated.issues));
    const authored = (source: typeof generated.value) => source.regions.find(region => region.kind === "authored")!.text;
    const typed = authored(generated.value).replace('"Depot Sweep"', '"Two Piece"');
    expect(typed).not.toBe(authored(generated.value));
    const context = { current: DEPOT_SWEEP, paths: PATHS, autos: AUTOS, commands: COMMANDS };
    const result = parseAutoCode(typed, language, context);
    expect(result).toMatchObject({ ok: true, doc: { ...DEPOT_SWEEP, name: "Two Piece", codeName: S(language, "depotSweep") } });
    if (!result.ok) return;
    // the typed code stays, and the renamed auto writes it again.
    expect(result.authored).toBeUndefined();
    const again = generateRoutineSource(result.doc, language, AUTO_LOOKUP);
    expect(again.ok && authored(again.value)).toBe(typed);
    // a name that gives the same declaration needs no code name.
    const spaced = parseAutoCode(typed.replace('"Two Piece"', '"Depot  Sweep"'), language, context);
    expect(spaced).toMatchObject({ ok: true, doc: { name: "Depot  Sweep" } });
    if (spaced.ok) expect(spaced.doc.codeName).toBeUndefined();
  });

  it.each(LANGUAGES)("refuses a blank %s Setlist name and keeps the auto's", (language) => {
    const generated = generateRoutineSource(DEPOT_SWEEP, language, AUTO_LOOKUP);
    if (!generated.ok) throw new Error(JSON.stringify(generated.issues));
    const typed = generated.value.regions.find(region => region.kind === "authored")!.text.replace('"Depot Sweep"', '" "');
    const result = parseAutoCode(typed, language, { current: DEPOT_SWEEP, paths: PATHS, autos: AUTOS, commands: COMMANDS });
    expect(result).toMatchObject({ ok: false, line: 0, message: "The auto's name can't be empty. Name it between the quotes." });
  });

  it.each(LANGUAGES)("rejects reserved %s names and callback collisions while retaining the document", (language) => {
    for (const name of ["class", "Composer", "bad__name", "intake", "a".repeat(129)]) {
      const source = generatePathSource(FEATURED, language, EFFECTS).source;
      const typed = source.replace(`${pathCodeName(FEATURED, language)} =`, `${name} =`);
      const parsed = parsePathCode(typed, language, { current: FEATURED, effects: EFFECTS });
      expect(parsed).toMatchObject({ ok: false });
    }
  });

  it.each(LANGUAGES)("refreshes %s dependency references when an auto takes their default name", (language) => {
    const generated = generateRoutineSource(EVERYTHING_AUTO, language, AUTO_LOOKUP);
    if (!generated.ok) throw new Error(JSON.stringify(generated.issues));
    const region = generated.value.regions.find(region => region.kind === "authored")!;
    const typed = region.text.replace(`${S(language, "everythingAuto")} =`, `${S(language, "collectBalls")} =`);
    const context = { current: EVERYTHING_AUTO, paths: PATHS, autos: AUTOS, commands: COMMANDS };
    const result = parseAutoCode(typed, language, context);
    expect(result).toMatchObject({ ok: true, doc: { ...EVERYTHING_AUTO, codeName: S(language, "collectBalls") } });
    if (!result.ok) return;
    expect(result.authored).toContain(`${S(language, "collectBalls")}_2`);
    const again = parseAutoCode(result.authored!, language, { ...context, current: result.doc });
    expect(again).toMatchObject({ ok: true, doc: result.doc, lines: result.lines });
  });

  it.each(LANGUAGES)("rejects a %s auto rename that shadows an exact path name", (language) => {
    const path = { ...COLLECT_BALLS, codeName: "Exact_Path" };
    const paths = { ...PATHS, [path.id]: path };
    const lookup = { ...AUTO_LOOKUP, composer: (id: string) => paths[id] };
    const auto = generateRoutineSource(EVERYTHING_AUTO, language, lookup);
    if (!auto.ok) throw new Error("Could not emit fixture");
    const autoText = auto.value.regions.find(region => region.kind === "authored")!.text;
    for (const name of ["Exact_Path", "class", "Composer", "bad__name", "a".repeat(129)]) {
      const resultAuto = parseAutoCode(autoText.replace(`${S(language, "everythingAuto")} =`, `${name} =`), language,
        { current: EVERYTHING_AUTO, paths, autos: AUTOS, commands: COMMANDS });
      expect(resultAuto).toMatchObject({ ok: false });
    }
  });

  it.each(LANGUAGES)("keeps %s comments and layout when rebinding names in an auto", (language) => {
    const generated = generateRoutineSource(EVERYTHING_AUTO, language, AUTO_LOOKUP);
    if (!generated.ok) throw new Error(JSON.stringify(generated.issues));
    const region = generated.value.regions.find(region => region.kind === "authored")!;
    const comment = language === "python" ? "# Run order\n\n" : "// Run order\n\n";
    const typed = comment + region.text.replace(`${S(language, "everythingAuto")} =`, `${S(language, "collectBalls")} =`).replace(/\n/g, "\n\t");
    const context = { current: EVERYTHING_AUTO, paths: PATHS, autos: AUTOS, commands: COMMANDS };
    const result = parseAutoCode(typed, language, context);
    expect(result.ok).toBe(true);
    if (!result.ok) return;
    expect(result.authored).toContain(comment);
    expect(result.authored).toContain("\n\t");
    expect(parseAutoCode(result.authored!, language, { ...context, current: result.doc }))
      .toMatchObject({ ok: true, doc: result.doc, lines: result.lines });
  });

  it.each(LANGUAGES)("refreshes a default %s path name after its conflicting callback is removed", (language) => {
    const path = { ...FEATURED, name: "Intake" };
    const source = generatePathSource(path, language, EFFECTS).source;
    const typed = source.replace(language === "java" ? ".runBefore(intake)" : ".run_before(intake)", "");
    expect(typed).not.toBe(source);
    const result = parsePathCode(typed, language, { current: path, effects: EFFECTS });
    expect(result.ok).toBe(true);
    if (!result.ok) return;
    expect(result.doc.codeName).toBeUndefined();
    expect(result.authored).toContain("intake =");
    expect(parsePathCode(result.authored!, language, { current: result.doc, effects: EFFECTS }))
      .toMatchObject({ ok: true, doc: result.doc, lines: result.lines });
  });

  it.each(LANGUAGES)("rejects a %s callback edit that conflicts with an existing declaration name", (language) => {
    const path = { ...FEATURED, codeName: "My_Path" };
    const source = generatePathSource(path, language, EFFECTS).source;
    const typed = source.replace(language === "java" ? ".runBefore(intake)" : ".run_before(intake)",
      language === "java" ? ".runBefore(My_Path)" : ".run_before(My_Path)");
    expect(typed).not.toBe(source);
    expect(parsePathCode(typed, language, { current: path, effects: EFFECTS })).toMatchObject({ ok: false });
  });

  it.each(LANGUAGES)("refreshes a default %s auto name after its conflicting path is removed", (language) => {
    const auto = { ...DEPOT_SWEEP, name: "Depot Run" };
    const generated = generateRoutineSource(auto, language, AUTO_LOOKUP);
    if (!generated.ok) throw new Error(JSON.stringify(generated.issues));
    const source = generated.value.regions.find(region => region.kind === "authored")!.text;
    expect(source).toContain(`${S(language, "depotRun")}_2 =`);
    const typed = language === "cpp" ? source.split("\n").filter(line => !line.includes(".drive(depotRun)")).join("\n")
      : source.replace(`.drive(${S(language, "depotRun")})`, "");
    expect(typed).not.toBe(source);
    const context = { current: auto, paths: PATHS, autos: AUTOS, commands: COMMANDS };
    const result = parseAutoCode(typed, language, context);
    expect(result.ok).toBe(true);
    if (!result.ok) return;
    expect(result.doc.codeName).toBeUndefined();
    expect(result.authored).toContain(`${S(language, "depotRun")} =`);
    expect(parseAutoCode(result.authored!, language, { ...context, current: result.doc }))
      .toMatchObject({ ok: true, doc: result.doc, lines: result.lines });
  });
});

describe("generated definition names", () => {
  const path = { ...COLLECT_BALLS, codeName: "CenterPath_2" };
  const auto = { ...EVERYTHING_AUTO, codeName: "CenterAuto_2" };
  const paths = { ...PATHS, [path.id]: path };
  const autos = { ...AUTOS, [auto.id]: auto };
  const lookup = { ...AUTO_LOOKUP, composer: (id: string) => paths[id], setlist: (id: string) => autos[id] };

  it.each(LANGUAGES)("uses the exact %s path code name without changing its saved name", (language) => {
    const generated = generatePathSource(path, language);
    expect(generated.source).toContain("CenterPath_2 = ");
    const parsed = parsePathCode(generated.source, language, { current: path, effects: EFFECTS });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(parsed.doc).toEqual(path);
    expect(path.name).toBe(COLLECT_BALLS.name);
  });

  it.each(LANGUAGES)("keeps %s auto dependencies and runtime references on the chosen names", (language) => {
    const generated = generateRoutineSource(auto, language, lookup);
    expect(generated.ok).toBe(true);
    if (!generated.ok) return;
    const source = generated.value.source;
    for (const name of [auto.codeName, path.codeName]) expect(source).toContain(`${name} = `);
    expect(source).toContain(".drive(CenterPath_2)");
    expect(source).toContain(language === "java" ? `Setlist.named("${auto.name}")` : language === "cpp" ? `tempo::Setlist::named("${auto.name}")` : `(Setlist.named("${auto.name}")`);
    const authored = generated.value.regions.find(region => region.kind === "authored")!;
    const parsed = parseAutoCode(authored.text, language, { current: auto, paths, autos, commands: COMMANDS });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(parsed.doc).toEqual(auto);
  });

  it.each(LANGUAGES)("rejects %s duplicate exact names instead of silently renaming a definition", (language) => {
    const duplicate = { ...BACK_OUT_AUTO, codeName: path.codeName };
    const configured = { ...lookup, setlist: (id: string) => id === BACK_OUT_AUTO.id ? duplicate : autos[id] };
    const embedded = generateRoutineSource(auto, language, configured);
    expect(embedded.ok).toBe(false);
    if (!embedded.ok) expect(embedded.issues.some(issue => issue.code === "duplicate-code-name")).toBe(true);
  });

  it.each(["bad name", "1path", "class", "Composer", "tempo", "bad();", "_Private", "a".repeat(129)])("rejects unsafe code name %s", (codeName) => {
    expect(() => generatePathSource({ ...path, codeName }, "java")).toThrow(/code name/i);
    expect(generateRoutineSource({ ...auto, codeName }, "java", lookup).ok).toBe(false);
  });

  it.each(LANGUAGES)("restores the default %s spelling when an override is cleared", (language) => {
    expect(generatePathSource({ ...path, codeName: undefined }, language).source)
      .toBe(generatePathSource(COLLECT_BALLS, language).source);
    expect(generateRoutineSource({ ...auto, codeName: undefined }, language, lookup))
      .toEqual(generateRoutineSource(EVERYTHING_AUTO, language, lookup));
  });
});

describe("export symbol collisions", () => {
  it.each(LANGUAGES.flatMap(language => ["intake", "backup", "hopperFull"].map(codeName => ({ language, codeName }))))(
    "rejects a $language path name that shadows its $codeName callback", ({ language, codeName }) => {
      expect(() => generatePathSource({ ...FEATURED, codeName }, language, EFFECTS)).toThrow(/code name.*already used/i);
    },
  );

  it.each(LANGUAGES)("disambiguates a default %s path name from a callback", (language) => {
    const path = { ...FEATURED, name: "Intake" };
    expect(pathCodeName(path, language)).toBe("intake_2");
    const generated = generatePathSource(path, language, EFFECTS);
    expect(generated.source).toContain("intake_2 = ");
    expect(generated.source).toContain(language === "java" ? ".runBefore(intake)" : ".run_before(intake)");
    const parsed = parsePathCode(generated.source, language, { current: path, effects: EFFECTS });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(parsed.doc).toEqual(path);
  });

  it.each(LANGUAGES.flatMap(language => ["Arrival", "CurveStyle", "Region", "List"].map(codeName => ({ language, codeName }))))(
    "reserves the $codeName API type for $language", ({ language, codeName }) => {
      expect(() => generatePathSource({ ...FEATURED, codeName }, language)).toThrow(/code name.*reserved/i);
      expect(generateRoutineSource({ ...EVERYTHING_AUTO, codeName }, language, AUTO_LOOKUP).ok).toBe(false);
    },
  );

  it.each(LANGUAGES)("reserves raw path callbacks throughout a %s auto export", (language) => {
    const first = { ...COLLECT_BALLS, codeName: "intake" };
    const paths = { ...PATHS, [first.id]: first, [FEATURED.id]: FEATURED };
    const auto = { ...DEPOT_SWEEP, root: { ...DEPOT_SWEEP.root, children: [
      { kind: "composer" as const, id: "first", composerId: first.id },
      { kind: "composer" as const, id: "second", composerId: FEATURED.id },
    ] } };
    const generated = generateRoutineSource(auto, language, { ...AUTO_LOOKUP, composer: id => paths[id] });
    expect(generated.ok).toBe(false);
    if (!generated.ok) expect(generated.issues.some(issue => issue.code === "duplicate-code-name")).toBe(true);
  });

  it("preserves an exact C++ auto name that collides with a command local", () => {
    const codeName = "intakeCommand_2";
    const auto = { ...EVERYTHING_AUTO, codeName };
    const generated = generateRoutineSource(auto, "cpp", AUTO_LOOKUP);
    expect(generated.ok).toBe(true);
    if (!generated.ok) return;
    expect(generated.value.source.match(new RegExp(`auto ${codeName} =`, "g"))).toHaveLength(1);
    expect(generated.value.source).toContain("auto intakeCommand_3 = ");
    const authored = generated.value.regions.find(region => region.kind === "authored")!;
    const parsed = parseAutoCode(authored.text, "cpp", { current: auto, paths: PATHS, autos: AUTOS, commands: COMMANDS });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(parsed.doc).toEqual(auto);
  });

  it.each(LANGUAGES)("allocates an exact %s auto name before a default dependency name", (language) => {
    const auto = { ...EVERYTHING_AUTO, codeName: S(language, "collectBalls") };
    const generated = generateRoutineSource(auto, language, AUTO_LOOKUP);
    expect(generated.ok).toBe(true);
    if (!generated.ok) return;
    expect(generated.value.source).toContain(`${S(language, "collectBalls")}_2 = `);
    expect(generated.value.source).toContain(`${S(language, "collectBalls")} = `);
    const authored = generated.value.regions.find(region => region.kind === "authored")!;
    const parsed = parseAutoCode(authored.text, language, { current: auto, paths: PATHS, autos: AUTOS, commands: COMMANDS });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(parsed.doc).toEqual(auto);
  });

  it.each(LANGUAGES)("keeps %s parsing independent of an unused path's exact name", (language) => {
    const unused = { ...FEATURED, codeName: S(language, "backOutAuto") };
    const paths = { ...PATHS, [unused.id]: unused };
    const generated = generateRoutineSource(EVERYTHING_AUTO, language, { ...AUTO_LOOKUP, composer: id => paths[id] });
    expect(generated.ok).toBe(true);
    if (!generated.ok) return;
    expect(generated.value.source).toContain(`.then(${S(language, "backOutAuto")})`);
    const authored = generated.value.regions.find(region => region.kind === "authored")!;
    const parsed = parseAutoCode(authored.text, language, { current: EVERYTHING_AUTO, paths, autos: AUTOS, commands: COMMANDS });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(parsed.doc).toEqual(EVERYTHING_AUTO);
  });
});

describe("names robot code declares for commands and sensors", () => {
  // Intake is a method in Java and Python; Shoot and Spin up are command values.
  const robotCommands: NamedCommand[] = [
    { id: "intake", label: "Intake", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "intake()", python: "intake()", cpp: "makeIntake" } },
    { id: "shoot", label: "Shoot", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "shootCommand", python: "shoot_command", cpp: "makeShoot" } },
    { id: "spin", label: "Spin up", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "spinUpCommand", python: "spin_up_command", cpp: "makeSpinUp" } },
  ];
  // Has note is a Java method; Hopper full is a Java supplier value.
  const robotSensors = [
    { id: "note", label: "Has note", codeRefs: { java: "hasNote()", python: "has_note", cpp: "hasNote" } },
    { id: "hopper", label: "Hopper full", codeRefs: { java: "hopperFull", python: "hopper_full", cpp: "hopperFull" } },
  ];
  const calls = buildCommandCallMap(robotCommands, robotSensors);
  const sensors = buildSensorLookup(robotSensors);
  /** Collect Balls renamed, with hooks on its first leg that run each alias in `hooks`. */
  const named = (name: string, hooks: string[] = [], codeName?: string): PathProject => ({
    ...COLLECT_BALLS, name, ...(codeName ? { codeName } : {}),
    waypoints: COLLECT_BALLS.waypoints.map((waypoint, index) => index !== 1 ? waypoint
      : { ...waypoint, events: hooks.map((alias, n) => ({ id: `e${n}`, name: alias, phase: "during" as const })) }),
  });
  /** the path's export in `language`, which reads back to the same path under the name it was given. */
  const exported = (path: PathProject, language: (typeof LANGUAGES)[number]) => {
    const source = generatePathSource(path, language, EFFECTS, calls, sensors).source;
    const parsed = parsePathCode(source, language, { current: path, effects: EFFECTS, calls, sensors });
    if (!parsed.ok) throw new QuantityError(parsed.message);
    expect(parsed.doc).toEqual(path);
    return source;
  };

  it("keeps a Python path off a command's function and value names", () => {
    const hooked = exported(named("Intake", ["Intake"]), "python");
    expect(hooked).toMatch(/^intake_2 = \(Composer\n/);
    expect(hooked).toContain(".run(0, 1, intake())");
    expect(exported(named("Shoot command"), "python")).toMatch(/^shoot_command_2 = \(Composer\n/);
  });

  it("keeps a Java path off a command value's field name, and lets it share a method's name", () => {
    expect(exported(named("Shoot command"), "java")).toMatch(/^Composer shootCommand_2 = Composer\n/);
    const hooked = exported(named("Intake", ["Intake"]), "java");
    expect(hooked).toMatch(/^Composer intake = Composer\n/);
    expect(hooked).toContain(".run(0, 1, intake())");
  });

  it("keeps a C++ path off every command's factory and handle", () => {
    expect(exported(named("Make intake"), "cpp")).toMatch(/^auto makeIntake_2 = tempo::Composer\n/);
    // Spin up's handle is a member pointer even where this path does not run it.
    expect(exported(named("Spin up"), "cpp")).toMatch(/^auto spinUp_2 = tempo::Composer\n/);
    expect(exported(named("Spin up", ["Spin up"]), "cpp")).toContain(".run(0, 1, spinUp)");
  });

  it("names each path as before in the languages it does not collide in", () => {
    expect(exported(named("Shoot command"), "cpp")).toMatch(/^auto shootCommand = /);
    expect(exported(named("Make intake"), "python")).toMatch(/^make_intake = /);
    expect(exported(named("Spin up"), "java")).toMatch(/^Composer spinUp = /);
  });

  it("keeps a path off every sensor's own name, even one it does not check", () => {
    expect(exported(named("Has note"), "python")).toMatch(/^has_note_2 = \(Composer\n/);
    expect(exported(named("Has note"), "cpp")).toMatch(/^auto hasNote_2 = tempo::Composer\n/);
    // a Java method can share a variable's name; a Java supplier value cannot.
    expect(exported(named("Has note"), "java")).toMatch(/^Composer hasNote = Composer\n/);
    expect(exported(named("Hopper full"), "java")).toMatch(/^Composer hopperFull_2 = Composer\n/);
    expect(exported(named("Hopper full"), "python")).toMatch(/^hopper_full_2 = \(Composer\n/);
    expect(exported(named("Hopper full"), "cpp")).toMatch(/^auto hopperFull_2 = tempo::Composer\n/);
  });

  it("keeps a C++ path off a macro the preprocessor would replace", () => {
    expect(exported(named("Stdin"), "cpp")).toMatch(/^auto stdin_2 = tempo::Composer\n/);
    expect(exported(named("Stdin"), "java")).toMatch(/^Composer stdin = Composer\n/);
    expect(exported(named("Stdin"), "python")).toMatch(/^stdin = \(Composer\n/);
  });

  it("refuses a path code name that is a command's own name in that language", () => {
    const conflict = /Code name '(intake|shoot_command|makeIntake|spinUp)' is already used in this export/;
    expect(() => generatePathSource(named("Route", [], "intake"), "python", EFFECTS, calls)).toThrow(conflict);
    expect(() => generatePathSource(named("Route", [], "shoot_command"), "python", EFFECTS, calls)).toThrow(conflict);
    expect(() => generatePathSource(named("Route", [], "makeIntake"), "cpp", EFFECTS, calls)).toThrow(conflict);
    expect(() => generatePathSource(named("Route", [], "spinUp"), "cpp", EFFECTS, calls)).toThrow(conflict);
    expect(generatePathSource(named("Route", [], "intake"), "java", EFFECTS, calls).source).toMatch(/^Composer intake = /);
    // typing the name into the declaration is refused the same way.
    const source = generatePathSource(named("Route"), "python", EFFECTS, calls).source.replace(/^route =/, "intake =");
    expect(parsePathCode(source, "python", { current: named("Route"), effects: EFFECTS, calls }))
      .toMatchObject({ ok: false, message: "Code name 'intake' is already used in this export. Choose another name." });
  });

  it.each(LANGUAGES)("keeps a %s auto's variables off every command's and sensor's own names", (language) => {
    const commands = buildNamedCommandLookup(robotCommands);
    const intakePath = named("Intake", ["Intake"]), spinPath = { ...named("Spin up"), id: "spin-path" };
    const notePath = { ...named("Has note"), id: "note-path" }, stdinPath = { ...named("Stdin"), id: "stdin-path" };
    const paths = { ...PATHS, [intakePath.id]: intakePath, [spinPath.id]: spinPath, [notePath.id]: notePath, [stdinPath.id]: stdinPath };
    const auto = { ...DEPOT_SWEEP, root: { ...DEPOT_SWEEP.root, children: [intakePath, spinPath, notePath, stdinPath]
      .map((path) => ({ kind: "composer" as const, id: `step-${path.id}`, composerId: path.id })) } };
    const generated = generateRoutineSource(auto, language, { ...AUTO_LOOKUP, composer: (id) => paths[id], namedCommands: commands, sensors });
    if (!generated.ok) throw new Error(JSON.stringify(generated.issues));
    const intake = language === "java" ? "Composer intake_2 = " : language === "python" ? "intake_2 = (" : "auto intake_2 = ";
    expect(generated.value.source).toContain(intake);
    expect(generated.value.source).toContain(`.drive(${S(language, "hasNote")}_2)`);
    // only C++ declares Spin up's handle spinUp and has the macro stdin.
    expect(generated.value.source).toContain(language === "cpp" ? ".drive(spinUp_2)" : `.drive(${S(language, "spinUp")})`);
    expect(generated.value.source).toContain(language === "cpp" ? ".drive(stdin_2)" : ".drive(stdin)");
    const authored = generated.value.regions.find(region => region.kind === "authored")!;
    const parsed = parseAutoCode(authored.text, language, { current: auto, paths, autos: AUTOS, commands, sensors });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(parsed.doc).toEqual(auto);
  });
});
