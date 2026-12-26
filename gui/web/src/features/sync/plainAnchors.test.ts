import { describe, expect, it } from "vitest";
import { inspectPlainSource, locatePlainSource, LostBlockError, pointPlainSource, adoptPlainSourceEdit, trackPlainSource, type OwnedRange, type PlainSlice } from "./plainSource";

const range = (source: string, id: OwnedRange["id"], text: string, indent = "    "): OwnedRange => {
  const start = source.indexOf(text);
  return { id, start, end: start + text.length, indent, newline: "\n" };
};
const anchored = (slices: PlainSlice[]): PlainSlice[] => slices.map((slice) => ({ ...slice, anchor: { region: "file" } }));

const IMPORTS = "import com.tempo.*;\nimport com.tempo.wpi.Setlist;\n";
const BLOCK = "    Composer a = Composer.startAt(0, 0, 0);\n    Composer b = Composer.startAt(1, 0, 0);\n";
const FILE = `package frc.robot;\n\n${IMPORTS}import x.Y;\n\nclass C {\n  C() {\n    first();\n${BLOCK}  }\n}\n`;
const tracked = () => trackPlainSource(FILE, "java", [range(FILE, "autos-imports", IMPORTS, ""), range(FILE, "autos", BLOCK)]).slices;
/** the code on both sides of the block changed. */
const moved = FILE.replace("    first();\n", "    zero();\n    first();\n    second();\n").replace("  }\n}\n", "    third();\n  }\n}\n");

describe("anchored tracking", () => {
  it("leaves records without anchors to the context they were tracked with", () => {
    expect(() => inspectPlainSource(moved, "java", tracked())).toThrow("was edited, moved, or is ambiguous");
  });

  it("finds a block by its text alone when the code on both sides changed", () => {
    const { regions, moved: found } = locatePlainSource(moved, "java", anchored(tracked()));
    expect(found).toEqual(["autos"]);
    expect(regions.find((region) => region.id === "autos")!.body).toBe(BLOCK);
  });

  it("refuses to choose between two copies of the block", () => {
    const copied = moved.replace("    third();\n", `    third();\n${BLOCK}`);
    expect(() => locatePlainSource(copied, "java", anchored(tracked()))).toThrow(LostBlockError);
  });

  it("starts an imports block again at the default import line when its lines were sorted among the file's", () => {
    const sorted = moved.replace(`${IMPORTS}import x.Y;\n`, "import com.tempo.*;\nimport x.Y;\nimport com.tempo.wpi.Setlist;\n");
    const { regions, moved: found } = locatePlainSource(sorted, "java", anchored(tracked()));
    const imports = regions.find((region) => region.id === "autos-imports")!;
    expect(found).toEqual(["autos-imports", "autos"]);
    expect(imports.start).toBe(imports.end);
    expect(imports.start).toBeLessThanOrEqual(sorted.indexOf("import com.tempo.*;"));
  });

  it("starts an imports block again, with or without anchors, when a formatter sorted its lines and removed an unused one", () => {
    const sorted = FILE.replace(`${IMPORTS}import x.Y;\n`, "import com.tempo.*;\nimport x.Y;\n");
    for (const slices of [tracked(), anchored(tracked())]) {
      const { regions } = locatePlainSource(sorted, "java", slices);
      const imports = regions.find((region) => region.id === "autos-imports")!;
      expect(imports.start).toBe(imports.end);
      expect(imports.start).toBeLessThanOrEqual(sorted.indexOf("import com.tempo.*;"));
      expect(regions.find((region) => region.id === "autos")!.body).toBe(BLOCK);
    }
  });

  it("does not start an imports block again when the file holds its text twice", () => {
    const copied = moved.replace("class C {", `${IMPORTS}class C {`);
    expect(() => locatePlainSource(copied, "java", tracked())).toThrow();
    expect(() => locatePlainSource(copied, "java", anchored(tracked()))).toThrow(LostBlockError);
  });

  it("puts an empty legacy declaration with the setup block", () => {
    const setup = "    Tempo.configure(this::getPose, this::resetPose, this::getSpeeds, this::drive, TEMPO_CONFIG, this);\n";
    const source = `class D {\n  D() {\n${setup}  }\n}\n`;
    const slices = anchored(trackPlainSource(source, "java", [
      { id: "config-declaration", start: 0, end: 0, indent: "  ", newline: "\n" }, range(source, "config", setup)]).slices);
    const shifted = source.replace("class D {\n", "class D {\n  private int moved;\n\n").replace("  }\n}\n", "    other();\n  }\n}\n");
    const regions = locatePlainSource(shifted, "java", slices).regions;
    const at = shifted.indexOf(setup);
    expect(regions.map((region) => [region.id, region.start, region.end])).toEqual([["config-declaration", at, at], ["config", at, at + setup.length]]);
  });

  it("takes an edited block found in its region, and a block pointed to with its last text kept", () => {
    const edited = moved.replace("startAt(1, 0, 0)", "startAt(2, 0, 0)");
    const slices = anchored(tracked());
    const finder = { find: () => [{ start: edited.indexOf("    Composer a"), end: edited.indexOf("    third();") }], holds: () => true };
    const adopted = adoptPlainSourceEdit(edited, "java", slices, "autos", finder)!;
    expect(adopted.moved).toBe(true);
    expect(adopted.slices.find((slice) => slice.id === "autos")!.text).toContain("startAt(2, 0, 0)");
    const pointed = pointPlainSource(edited, "java", slices, "autos", finder.find()[0]);
    const block = pointed.find((slice) => slice.id === "autos")!;
    expect(block.text).toBe(BLOCK);
    expect(adoptPlainSourceEdit(edited, "java", pointed, "autos")!.slices.find((slice) => slice.id === "autos")!.text).toContain("startAt(2, 0, 0)");
  });
});
