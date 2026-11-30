import { expect, it, vi } from "vitest";
import { PRACTICE_TEMPLATE } from "../../tutorial/practiceProject";
import { gradleRioVersion, readProjectFacts, robotpyVersion, wpilibYearOf, withoutComments } from "./projectFacts";
import { descriptorFor, gradleArea, gradleFile, insertProcessor, processorDescriptor, processorLines, processorState, removeProcessor, tempoLines } from "./buildGradle";
import { ownFileDestinations } from "../../test/destinations";

vi.mock("virtual:tempo-vendordeps", () => ({ default: { version: "1.0.0", pythonVersion: "1.0.0", defaultBundle: "alpha7",
  bundles: [{ id: "alpha6", wpilibVersion: "2027.0.0-alpha-6", fileName: "Tempo-wpilib2027-alpha6.json" },
    { id: "alpha7", wpilibVersion: "2027.0.0-alpha-7", fileName: "Tempo-wpilib2027-alpha7.json" }], descriptors: {} } }));

const template = PRACTICE_TEMPLATE.find((file) => file.path.endsWith("/build.gradle"))!.contents;

it("reads the GradleRIO version a Groovy or Kotlin build script applies, not a commented-out one", () => {
  expect(gradleRioVersion(template)).toBe("2026.2.1");
  expect(gradleRioVersion('plugins {\n    id("java")\n    id("org.wpilib.GradleRIO") version "2027.0.0-alpha-7"\n}')).toBe("2027.0.0-alpha-7");
  expect(gradleRioVersion('plugins {\n    // id "edu.wpi.first.GradleRIO" version "2025.1.1"\n    id "edu.wpi.first.GradleRIO" version "2026.2.1"\n}')).toBe("2026.2.1");
  expect(gradleRioVersion("/* id \"edu.wpi.first.GradleRIO\" version \"2025.1.1\" */")).toBeNull();
  expect(wpilibYearOf("2027.0.0-alpha-6")).toBe("2027");
  expect(wpilibYearOf("2025.3.2")).toBeNull();
  expect(withoutComments('a // "b"\n"c // d"')).toBe(`a${" ".repeat(7)}\n"c // d"`);
});

it("reads robotpy_version from pyproject.toml's [tool.robotpy] table only", () => {
  const pyproject = '[project]\nrobotpy_version = "2020.1"\n\n[tool.robotpy]\nrobotpy_version = "2026.2.1.1"\nrequires = []\n';
  expect(robotpyVersion(pyproject)).toBe("2026.2.1.1");
  expect(robotpyVersion("[project]\nname = \"x\"\n")).toBeNull();
});

it("adds Tempo's 2 lines right after the WPILib annotation processor, as the docs spell them", () => {
  const { text, line } = insertProcessor(template, "build.gradle", "Tempo.json");
  const lines = text.split("\n");
  expect(lines[line - 1].trim()).toBe("annotationProcessor wpi.java.deps.wpilibAnnotations()");
  expect(lines.slice(line, line + 2)).toEqual([
    '    def tempoJson = new groovy.json.JsonSlurper().parseText(file("vendordeps/Tempo.json").text)',
    '    annotationProcessor "com.tempo:tempo-java:$tempoJson.version"']);
  expect(processorState(text, "build.gradle")).toBe("tempo");
  expect(tempoLines(text, "build.gradle")).toEqual({ line, descriptor: "Tempo.json" });
  expect(removeProcessor(text, "build.gradle")).toBe(template);
});

it("writes the Kotlin form in build.gradle.kts and keeps CRLF line ends", () => {
  const kts = "plugins {\r\n    id(\"org.wpilib.GradleRIO\") version \"2027.0.0-alpha-7\"\r\n}\r\n\r\ndependencies {\r\n\timplementation(wpi.java.deps.wpilib())\r\n}\r\n";
  const { text } = insertProcessor(kts, "build.gradle.kts", "Tempo-wpilib2027-alpha7.json");
  expect(text).toContain([
    "\timplementation(wpi.java.deps.wpilib())",
    '\tval tempoJson = groovy.json.JsonSlurper().parseText(file("vendordeps/Tempo-wpilib2027-alpha7.json").readText()) as Map<*, *>',
    '\tannotationProcessor("com.tempo:tempo-java:${tempoJson["version"]}")',
    "}"].join("\r\n"));
  expect(processorState(text, "build.gradle.kts")).toBe("tempo");
  expect(removeProcessor(text, "build.gradle.kts")).toBe(kts);
});

it("puts the lines in the top-level dependencies block, never a nested one, and refuses a file without one", () => {
  const nested = "buildscript {\n    dependencies {\n        classpath 'x'\n    }\n}\ndependencies { }\n";
  const { text } = insertProcessor(nested, "build.gradle", "Tempo.json");
  expect(text.indexOf("tempoJson")).toBeGreaterThan(text.indexOf("dependencies { "));
  expect(text).toMatch(/dependencies \{ \n {4}def tempoJson[^\n]*\n {4}annotationProcessor[^\n]*\n\}/);
  expect(() => insertProcessor("plugins { }\n", "build.gradle", "Tempo.json")).toThrow(/no dependencies block/);
  const commented = "dependencies {\n    /*\n    annotationProcessor wpi.java.deps.wpilibAnnotations()\n    */\n    implementation 'x'\n}\n";
  const placed = insertProcessor(commented, "build.gradle", "Tempo.json").text;
  expect(placed).toMatch(/implementation 'x'\n {4}def tempoJson[^\n]*\n {4}annotationProcessor[^\n]*\n\}/);
  expect(processorState(placed, "build.gradle")).toBe("tempo");
  expect(processorState(`/*\n${processorLines("build.gradle", "Tempo.json").join("\n")}\n*/\n`, "build.gradle")).toBe("missing");
  const closing = `dependencies {\n/* why\n */${processorLines("build.gradle", "Tempo.json", " ").join("\n")}\n}\n`;
  expect(tempoLines(closing, "build.gradle")).toBeNull();
});

it("tells Tempo's lines from a processor the project wrote itself, and leaves the project's own alone", () => {
  const own = `${template}\ndependencies { annotationProcessor "com.tempo:tempo-java:1.0.0" }\n`;
  expect(processorState(own, "build.gradle")).toBe("present");
  expect(processorState(template, "build.gradle")).toBe("missing");
  expect(processorState(`${template}\n// annotationProcessor "com.tempo:tempo-java:1.0.0"\n`, "build.gradle")).toBe("missing");
  expect(() => removeProcessor(own, "build.gradle")).toThrow(/no longer in build.gradle/);
  const moved = processorLines("build.gradle", "Tempo.json", "  ").join("\n");
  expect(tempoLines(`x\n${moved}\ny`, "build.gradle")).toEqual({ line: 1, descriptor: "Tempo.json" });
});

it("names the artifact's own descriptor: Tempo.json for 2026, the GradleRIO alpha's bundle for 2027", () => {
  expect(descriptorFor("2026", "2026.2.1")).toBe("Tempo.json");
  expect(descriptorFor("2027", "2027.0.0-alpha-6")).toBe("Tempo-wpilib2027-alpha6.json");
  expect(descriptorFor("2027", "2027.0.0-alpha-9")).toBe("Tempo-wpilib2027-alpha7.json");
  expect(processorDescriptor({ vendordeps: ["Tempo-wpilib2027-alpha6.json"], year: "2027", gradleRio: "2027.0.0-alpha-7" }, "2027"))
    .toBe("Tempo-wpilib2027-alpha6.json");
  expect(processorDescriptor({ vendordeps: [], year: null, gradleRio: null }, "2027")).toBe("Tempo-wpilib2027-alpha7.json");
});

it("offers the lines only once the project has the vendordep they read", async () => {
  const files: Record<string, string> = { "build.gradle": template };
  const lister = { list: async (root: string) => root.endsWith("vendordeps") ? ["Tempo.json"] : ["build.gradle", "vendordeps/", "src/"] };
  const facts = await readProjectFacts("/robot/src/main/java", "java", ownFileDestinations().java, lister,
    async (_root, path) => { if (!(path in files)) throw new Error("no such file"); return files[path]; });
  expect(facts).toMatchObject({ root: "/robot", gradleRio: "2026.2.1", year: "2026", vendordeps: ["Tempo.json"] });
  const offered = gradleFile(facts, "2026", false)!;
  expect(offered).toMatchObject({ id: "gradle", chip: { text: "Offer" }, changes: 0 });
  expect(offered.card?.actions.find((action) => action.id === "add-processor")?.disabled).toBe(false);
  expect(offered.after).toContain("tempoJson");
  const without = gradleFile({ ...facts, vendordeps: [] }, "2026", false)!;
  expect(without.card?.actions.find((action) => action.id === "add-processor")?.disabled).toBe(true);
  expect(without.card?.lines.at(-1)?.text).toMatch(/vendordeps\/Tempo.json, which this project doesn't have yet/);
  expect(gradleFile(facts, "2026", true)).toMatchObject({ chip: { text: "Not added" }, card: null, after: template });
  expect(gradleFile({ ...facts, lang: "cpp" }, "2026", false)).toBeNull();
});

it("draws Tempo's 2 lines as Tempo's under a band, and as additions while offered", () => {
  const added = insertProcessor(template, "build.gradle", "Tempo.json");
  const file = { name: "build.gradle", before: template, after: added.text } as Parameters<typeof gradleArea>[0];
  const offer = gradleArea(file)!;
  expect(offer.diff.added).toEqual([added.line, added.line + 1]);
  expect(offer.diff.owned).toEqual([added.line, added.line + 1]);
  expect(offer.diff.bands).toEqual([{ before: added.line, title: "Tempo's annotation processor", where: "2 lines, written once" }]);
  const done = gradleArea({ ...file, before: added.text })!;
  expect(done.diff.added).toEqual([]);
  expect(done.diff.owned).toEqual([added.line, added.line + 1]);
});
