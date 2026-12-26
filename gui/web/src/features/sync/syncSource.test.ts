import { beforeEach, describe, expect, it } from "vitest";
import { sourceMask } from "../../code/existing";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { EMPTY_WORKSPACE_BINDINGS } from "../bindings/bindingsModel";
import { useBindingsStore } from "../bindings/bindingsStore";
import { usePackStore } from "../packs/packStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { findSourceDestinations, initializeAtDestination } from "./sourceDestinations";
import { convertManagedSource, inspectPlainSource, patchPlainSource, type PlainSlice } from "./plainSource";
import { autosFileCode } from "./syncPayload";
import { prepareSyncSections, type SourcePlacement } from "./syncSource";
import type { ManagedSection, SourceLanguage } from "./managedSource";

const sources: Record<SourceLanguage, string> = {
  java: "package frc.robot;\n\nclass Drive {\n    Drive(int count) {\n        if (count < 1) throw new IllegalArgumentException();\n        initializeHardware();\n    }\n    void periodic() { readSensors(); }\n}\n",
  python: 'class Drive:\n    """Drive subsystem."""\n    def __init__(self):\n        self.initialize_hardware()\n\n    def periodic(self):\n        self.read_sensors()\n',
  cpp: '#include "Drive.h"\n\nDrive::Drive() {\n  initializeHardware();\n}\n\nvoid Drive::Periodic() { readSensors(); }\n',
};

beforeEach(() => {
  localStorage.clear();
  useProjectStore.setState({ paths: {}, autos: {} });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  useBindingsStore.setState({ bindings: structuredClone(EMPTY_WORKSPACE_BINDINGS) });
  usePackStore.setState(usePackStore.getInitialState(), true);
});

/** what a Robot Code write does with a file's tracked blocks: adapt the sections to the file, then replace the blocks. */
function updateSyncSource(source: string, target: { language: SourceLanguage; slices: PlainSlice[] } & SourcePlacement, sections: ManagedSection[]) {
  return patchPlainSource(source, target.language, prepareSyncSections(source, target.language, sections, target), target.slices);
}

/** the autos blocks for one route whose speed limit is `velocity`. */
function sections(language: SourceLanguage, velocity = 4.5): ManagedSection[] {
  const route: PathProject = { id: "route", name: "Route", createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069,
    maxV: velocity, maxA: 4, maxC: 5, robotLimits: false, waypoints: [{ x: 1, y: 2, heading: { fixedRad: 0 } }, { x: 3, y: 2, heading: "any" }] };
  useProjectStore.setState({ paths: { route }, autos: {} });
  const generated = autosFileCode(language);
  expect(generated.body).toContain(`.limits(${velocity}, 4, 5)`);
  return [{ id: "autos-imports", text: generated.imports }, { id: "autos", text: generated.body }];
}

/** the autos placed in the constructor of a class that holds none of Tempo's code. */
function connect(source: string, language: SourceLanguage) {
  const [destination] = findSourceDestinations(source, language, "autos");
  expect(destination?.kind).toBe("constructor");
  const prepared = prepareSyncSections(source, language, sections(language));
  const marked = initializeAtDestination(source, language, prepared, destination);
  const plain = convertManagedSource(marked.contents, language, prepared.map((section) => section.id), marked.baseline);
  return { source: plain.contents, target: { language, slices: plain.slices } };
}

const routeDefinitions = (source: string) => source.match(/\broute\s*=/g);

describe.each(["java", "python", "cpp"] as const)("%s robot source integration", (language) => {
  it("places the autos below the imports and updates them without comments", () => {
    const original = sources[language];
    const connected = connect(original, language);
    const regions = inspectPlainSource(connected.source, language, connected.target.slices);
    const imports = regions.find((region) => region.id === "autos-imports")!;
    const body = regions.find((region) => region.id === "autos")!;
    expect(imports.start).toBeLessThan(body.start);
    expect(body.body).toContain(".limits(4.5, 4, 5)");
    expect(body.body).not.toMatch(/^\s*(?:import|from|#include)\b/m);
    expect(sourceMask(connected.source, language).lineComments.size).toBe(0);
    const next = updateSyncSource(connected.source, connected.target, sections(language, 3.7));
    expect(next.contents).toContain(".limits(3.7, 4, 5)");
    expect(next.contents).not.toContain(".limits(4.5, 4, 5)");
    expect(routeDefinitions(next.contents)).toHaveLength(1);
    expect(next.contents).not.toContain("tempo:begin");
    const repeated = updateSyncSource(next.contents, { ...connected.target, slices: next.slices }, sections(language, 3.7));
    expect(repeated.contents).toBe(next.contents);
  });

  it("preserves unrelated runtime code edits", () => {
    const connected = connect(sources[language], language);
    const edited = connected.source.replace(/readSensors|read_sensors/, "readUpdatedSensors");
    expect(updateSyncSource(edited, connected.target, sections(language, 3)).contents).toContain("readUpdatedSensors");
  });

  it("blocks edits to the saved autos", () => {
    const connected = connect(sources[language], language);
    const edited = connected.source.replace(".limits(4.5, 4, 5)", ".limits(4.5, 4, 6)");
    expect(edited).not.toBe(connected.source);
    expect(() => updateSyncSource(edited, connected.target, sections(language))).toThrow();
  });

  it("updates a block written with other text without duplication", () => {
    const connected = connect(sources[language], language);
    const previous = sections(language).map((section) => section.id === "autos"
      ? { ...section, text: section.text.replace(".limits(4.5, 4, 5)", ".limits(4.5, 4, 5)\n    .heading(0)") } : section);
    const old = patchPlainSource(connected.source, language, previous, connected.target.slices);
    expect(old.contents).toContain(".heading(0)");
    const updated = updateSyncSource(old.contents, { ...connected.target, slices: old.slices }, sections(language));
    expect(updated.contents).not.toContain(".heading(0)");
    expect(routeDefinitions(updated.contents)).toHaveLength(1);
    expect(updateSyncSource(updated.contents, { ...connected.target, slices: updated.slices }, sections(language)).contents).toBe(updated.contents);
  });

  it("refuses a file whose own code defines the same route", () => {
    const definition = language === "java" ? "Composer route = Composer.startAt(start);"
      : language === "python" ? "route = Composer.start_at(start)" : "auto route = tempo::Composer::start_at(start);";
    expect(() => connect(`${sources[language]}\n${definition}\n`, language)).toThrow("Definitions already exist outside Tempo sections: route");
    const connected = connect(sources[language], language);
    expect(() => updateSyncSource(`${connected.source}\n${definition}\n`, connected.target, sections(language))).toThrow("Definitions already exist outside Tempo sections: route");
  });
});

it("deduplicates existing Java imports and keeps them handwritten", () => {
  const source = "package frc.robot;\nimport static edu.wpi.first.units.Units.*;\nimport com.tempo.*;\n" + sources.java.split("\n").slice(2).join("\n");
  const connected = connect(source, "java");
  for (const declaration of ["import static edu.wpi.first.units.Units.*;", "import com.tempo.*;"]) {
    expect(connected.source.split(declaration)).toHaveLength(2);
    expect(connected.target.slices.find((slice) => slice.id === "autos-imports")!.text).not.toContain(declaration);
  }
  // the imports the route names, and no others: it starts no Setlist and runs no command.
  expect(connected.target.slices.find((slice) => slice.id === "autos-imports")!.text)
    .toBe("import edu.wpi.first.math.geometry.Pose2d;\nimport edu.wpi.first.math.geometry.Rotation2d;\n");
  expect(updateSyncSource(connected.source, connected.target, sections("java")).contents).toBe(connected.source);
});
