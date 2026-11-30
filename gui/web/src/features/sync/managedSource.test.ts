import { describe, expect, it } from "vitest";
import { initializeManagedSource, inspectManagedSource, patchManagedSource, type ManagedSection, type SourceLanguage } from "./managedSource";

const section: ManagedSection = { id: "autos", text: "first();\nsecond();" };

describe.each<SourceLanguage>(["java", "python", "cpp"])("managed %s source", (language) => {
  const prefix = language === "python" ? "#" : "//";

  it("inserts before the selected line and preserves the surrounding source", () => {
    const source = "header\n    handwritten();\nfooter";
    const result = initializeManagedSource(source, language, [{ ...section, line: 1 }]);
    expect(result.contents).toBe(`header\n    ${prefix} tempo:begin autos\n    first();\n    second();\n    ${prefix} tempo:end autos\n    handwritten();\nfooter`);
    expect(result.baseline).toEqual({ autos: "    first();\n    second();\n" });
    expect(inspectManagedSource(result.contents, language)).toEqual([{
      id: "autos", body: result.baseline.autos, indent: "    ", startLine: 1, endLine: 4,
    }]);
  });

  it("replaces only the owned body and preserves external edits outside it", () => {
    const initial = initializeManagedSource("before\n\tafter", language, [{ ...section, line: 1 }]);
    const source = initial.contents.replace("before", "outside edit").replace("\tafter", "\tmore outside edits");
    const updated = patchManagedSource(source, language, [{ id: "autos", text: "replacement();" }], initial.baseline);
    expect(updated.contents).toBe(`outside edit\n\t${prefix} tempo:begin autos\n\treplacement();\n\t${prefix} tempo:end autos\n\tmore outside edits`);
    expect(updated.baseline).toEqual({ autos: "\treplacement();\n" });
  });

  it("refuses a changed body without overwriting any source", () => {
    const initial = initializeManagedSource("", language, [{ ...section, line: 0 }]);
    const source = initial.contents.replace("first();", "handwritten();");
    expect(() => patchManagedSource(source, language, [section], initial.baseline)).toThrow("edited outside the GUI");
  });

  it("requires a baseline for existing content, unless the new body is already present", () => {
    const initial = initializeManagedSource("", language, [{ ...section, line: 0 }]);
    expect(() => patchManagedSource(initial.contents, language, [{ id: "autos", text: "changed();" }], {})).toThrow("edited outside the GUI");
    expect(patchManagedSource(initial.contents, language, [section], {})).toEqual(initial);
  });

  it("recovers idempotently after the file write precedes baseline persistence", () => {
    const initial = initializeManagedSource("", language, [{ ...section, line: 0 }]);
    const next = { id: "autos" as const, text: "changed();" };
    const updated = patchManagedSource(initial.contents, language, [next], initial.baseline);
    expect(patchManagedSource(updated.contents, language, [next], initial.baseline)).toEqual(updated);
    expect(patchManagedSource(updated.contents, language, [next], updated.baseline)).toEqual(updated);
  });

  it("preserves BOM, CRLF, tabs, and relative generated indentation", () => {
    const initial = initializeManagedSource("\uFEFFheader\r\n\t\texisting\r\n", language, [{ id: "autos", text: "first\n  nested\n", line: 1 }]);
    expect(initial.contents).toBe(`\uFEFFheader\r\n\t\t${prefix} tempo:begin autos\r\n\t\tfirst\r\n\t\t  nested\r\n\t\t${prefix} tempo:end autos\r\n\t\texisting\r\n`);
    const updated = patchManagedSource(initial.contents, language, [{ id: "autos", text: "next\n" }], initial.baseline);
    expect(updated.baseline.autos).toBe("\t\tnext\r\n");
    expect(updated.contents.startsWith("\uFEFFheader\r\n")).toBe(true);
    expect(updated.contents.replace(/\r\n/g, "")).not.toContain("\n");
  });

  it("keeps a leading BOM before an insertion on the first line", () => {
    const initial = initializeManagedSource("\uFEFFhandwritten\n", language, [{ ...section, line: 0 }]);
    expect(initial.contents.startsWith(`\uFEFF${prefix} tempo:begin autos\n`)).toBe(true);
    expect(initial.contents.endsWith("handwritten\n")).toBe(true);
    expect(inspectManagedSource(initial.contents, language)).toHaveLength(1);
  });

  it("appends at EOF with or without an existing terminal newline", () => {
    for (const source of ["existing", "existing\n"]) {
      const initial = initializeManagedSource(source, language, [{ ...section, line: 1 }]);
      expect(initial.contents).toBe(`existing\n${prefix} tempo:begin autos\nfirst();\nsecond();\n${prefix} tempo:end autos\n`);
    }
  });

  it("supports an empty generated section", () => {
    const initial = initializeManagedSource("", language, [{ id: "autos", text: "", line: 0 }]);
    expect(initial.contents).toBe(`${prefix} tempo:begin autos\n${prefix} tempo:end autos\n`);
    expect(initial.baseline.autos).toBe("");
    expect(patchManagedSource(initial.contents, language, [{ id: "autos", text: "" }], initial.baseline)).toEqual(initial);
  });

  it("accepts explicit indentation for a block inserted before a closing scope", () => {
    const result = initializeManagedSource("class A {\n}\n", language, [{ ...section, line: 1, indent: "    " }]);
    expect(result.baseline.autos).toBe("    first();\n    second();\n");
    expect(result.contents.endsWith("}\n")).toBe(true);
    expect(() => initializeManagedSource("", language, [{ ...section, line: 0, indent: "code" }])).toThrow("spaces or tabs");
  });

  it("inserts multiple sections at original line numbers and keeps their order", () => {
    const initial = initializeManagedSource("header\n    body\nfooter", language, [
      { id: "autos", text: "auto();", line: 1 },
      { id: "autos-imports", text: "import source", line: 0 },
      { id: "config", text: "configure();", line: 1 },
    ]);
    expect(inspectManagedSource(initial.contents, language).map((region) => region.id)).toEqual(["autos-imports", "autos", "config"]);
    expect(initial.contents.endsWith("    body\nfooter")).toBe(true);
    expect(initial.contents).not.toContain("\n\n");
  });

  it("tracks a configuration declaration separately from constructor setup", () => {
    const initial = initializeManagedSource("class Drive {\n  void setup() {\n  }\n}\n", language, [
      { id: "config-declaration", text: "config = create();", line: 1 },
      { id: "config", text: "setup(config);", line: 2 },
    ]);
    expect(inspectManagedSource(initial.contents, language).map((region) => region.id)).toEqual(["config-declaration", "config"]);
    expect(patchManagedSource(initial.contents, language, [{ id: "config-declaration", text: "config = update();" }], initial.baseline).contents).toContain("config = update();");
  });

  it("inserts multiple EOF sections without adding a gap", () => {
    const result = initializeManagedSource("existing", language, [
      { id: "autos", text: "", line: 1 }, { id: "config", text: "", line: 1 },
    ]);
    expect(result.contents).toBe(`existing\n${prefix} tempo:begin autos\n${prefix} tempo:end autos\n${prefix} tempo:begin config\n${prefix} tempo:end config\n`);
  });

  it("patches multiple independent sections even when the replacement lengths change", () => {
    const initial = initializeManagedSource("", language, [
      { id: "autos", text: "first();", line: 0 }, { id: "config", text: "configure();", line: 0 },
    ]);
    const next = patchManagedSource(initial.contents, language, [
      { id: "autos", text: "next();\nsecond();\nthird();" }, { id: "config", text: "newConfig();" },
    ], initial.baseline);
    expect(inspectManagedSource(next.contents, language).map(({ id, body }) => ({ id, body }))).toEqual([
      { id: "autos", body: "next();\nsecond();\nthird();\n" }, { id: "config", body: "newConfig();\n" },
    ]);
  });

  it("keeps unselected sections and their baselines unchanged", () => {
    const initial = initializeManagedSource("", language, [
      { ...section, line: 0 }, { id: "config", text: "configure();", line: 0 },
    ]);
    const next = patchManagedSource(initial.contents, language, [{ id: "config", text: "updated();" }], initial.baseline);
    expect(next.baseline.autos).toBe(initial.baseline.autos);
    expect(inspectManagedSource(next.contents, language)[0].body).toBe(initial.baseline.autos);
  });

  it.each([-1, 0.5, 3, NaN, Infinity])("rejects invalid insertion line %s", (line) => {
    expect(() => initializeManagedSource("first\nsecond", language, [{ ...section, line }])).toThrow("Invalid insertion line");
  });

  it("rejects duplicate requested and existing section IDs", () => {
    expect(() => initializeManagedSource("", language, [{ ...section, line: 0 }, { ...section, line: 0 }])).toThrow("Duplicate requested");
    const initial = initializeManagedSource("", language, [{ ...section, line: 0 }]);
    expect(() => initializeManagedSource(initial.contents, language, [{ ...section, line: 0 }])).toThrow("already exists");
    expect(() => inspectManagedSource(initial.contents + initial.contents, language)).toThrow("Duplicate Tempo");
    expect(() => patchManagedSource(initial.contents, language, [section, section], initial.baseline)).toThrow("Duplicate requested");
  });

  it("refuses missing markers and deleted sections", () => {
    expect(() => patchManagedSource("handwritten", language, [section], { autos: "first();\n" })).toThrow("Missing Tempo section");
    expect(() => inspectManagedSource(`${prefix} tempo:begin autos\nbody`, language)).toThrow("Missing end marker");
    expect(() => inspectManagedSource(`${prefix} tempo:end autos\n`, language)).toThrow("Mismatched");
  });

  it("refuses nested markers, mismatched names and mismatched indentation", () => {
    expect(() => inspectManagedSource(`${prefix} tempo:begin autos\n${prefix} tempo:begin config\n`, language)).toThrow("Nested");
    expect(() => inspectManagedSource(`${prefix} tempo:begin autos\n${prefix} tempo:end config\n`, language)).toThrow("Mismatched");
    expect(() => inspectManagedSource(`${prefix} tempo:begin autos\n  ${prefix} tempo:end autos\n`, language)).toThrow("Mismatched");
  });

  it.each(["tempo:begin unknown", "tempo:begin autos extra", "tempo:begin", "tempo:BEgin autos", "tempo:end"])("refuses malformed marker %s", (marker) => {
    expect(() => inspectManagedSource(`${prefix} ${marker}\n`, language)).toThrow("Malformed");
  });

  it("ignores marker text in quoted strings and inline comments", () => {
    const source = `value = "${prefix} tempo:begin autos"\nvalue = '${prefix} tempo:end autos'\nvalue = 1 ${prefix} tempo:begin autos\n`;
    expect(inspectManagedSource(source, language)).toEqual([]);
  });

  it("refuses insertion inside a managed section", () => {
    const initial = initializeManagedSource("", language, [{ ...section, line: 0 }]);
    for (const line of [1, 2, 3]) {
      expect(() => initializeManagedSource(initial.contents, language, [{ id: "config", text: "config();", line }])).toThrow("inside another Tempo section");
    }
  });

  it("allows inserting next to an existing section without adopting its baseline", () => {
    const initial = initializeManagedSource("", language, [{ ...section, line: 0 }]);
    const next = initializeManagedSource(initial.contents, language, [{ id: "config", text: "config();", line: 0 }]);
    expect(next.baseline).toEqual({ config: "config();\n" });
    expect(inspectManagedSource(next.contents, language).map((region) => region.id)).toEqual(["config", "autos"]);
  });
});

describe("managed marker lexical boundaries", () => {
  const samples: Array<[SourceLanguage, string]> = [
    ["java", 'String text = """\n// tempo:begin autos\n// tempo:end autos\n""";\n'],
    ["cpp", 'auto text = u8R"field(\n// tempo:begin autos\n// tempo:end autos\n)field";\n'],
    ["python", 'text = r"""\n# tempo:begin autos\n# tempo:end autos\n"""\n'],
    ["python", "text = '''\n# tempo:begin autos\n# tempo:end autos\n'''\n"],
    ["java", '/*\n// tempo:begin autos\n// tempo:end autos\n*/\n'],
    ["cpp", '/*\n// tempo:begin autos\n// tempo:end autos\n*/\n'],
    ["cpp", '// continued \\\n// tempo:begin autos \\\n// tempo:end autos\n'],
  ];

  it.each(samples)("ignores fake markers inside %s multiline content", (language, source) => {
    expect(inspectManagedSource(source, language)).toEqual([]);
    expect(() => initializeManagedSource(source, language, [{ ...section, line: 1 }])).toThrow("inside a string or comment");
    const after = initializeManagedSource(source, language, [{ ...section, line: source.split("\n").length - 1 }]);
    expect(inspectManagedSource(after.contents, language)).toHaveLength(1);
  });

  it.each<SourceLanguage>(["java", "python", "cpp"])("refuses insertion at EOF of an unclosed %s literal", (language) => {
    expect(() => initializeManagedSource('text = "unterminated', language, [{ ...section, line: 1 }])).toThrow("inside a string or comment");
  });

  it("handles escaped quotes without treating literal marker text as a comment", () => {
    const source = 'String text = "escaped \\" + "// tempo:begin autos";\n';
    expect(inspectManagedSource(source, "java")).toEqual([]);
  });

  it("keeps C++ numeric separators out of character-literal handling", () => {
    const initial = initializeManagedSource("auto number = 1'000;\nauto hex = 0xAB'CD;\n", "cpp", [{ ...section, line: 2 }]);
    expect(inspectManagedSource(initial.contents, "cpp")).toHaveLength(1);
  });

  it("refuses appending to an unfinished C++ continued comment", () => {
    expect(() => initializeManagedSource("// continuation \\", "cpp", [{ ...section, line: 1 }])).toThrow("inside a string or comment");
  });

  it("rejects generated content that contains active nested markers", () => {
    expect(() => initializeManagedSource("", "java", [{ id: "autos", text: "// tempo:begin config\n", line: 0 }])).toThrow("Nested");
    const initial = initializeManagedSource("", "python", [{ ...section, line: 0 }]);
    expect(() => patchManagedSource(initial.contents, "python", [{ id: "autos", text: "# tempo:end config\n" }], initial.baseline)).toThrow("Mismatched");
  });

  it("preserves mixed source line endings outside an inserted or updated body", () => {
    const initial = initializeManagedSource("first\r\n    target\nlast\r", "java", [{ ...section, line: 1 }]);
    expect(initial.contents.startsWith("first\r\n")).toBe(true);
    expect(initial.contents.endsWith("    target\nlast\r")).toBe(true);
    expect(initial.baseline.autos).toBe("    first();\n    second();\n");
  });
});
