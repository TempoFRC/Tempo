import { describe, expect, it } from "vitest";
import { initializeManagedSource, inspectManagedSource, type ManagedSection, type SourceLanguage } from "./managedSource";
import { adoptPlainSourceEdit, convertManagedSource, inspectPlainSource, patchPlainSource, trackPlainSource, validPlainSlices, withoutPlainSource } from "./plainSource";

function source(language: SourceLanguage): string {
  return language === "python" ? "class Robot:\n    def build(self):\n        register()\n"
    : "class Robot {\n    void build() {\n        register();\n    }\n}\n";
}

function sections(language: SourceLanguage): Array<ManagedSection & { line: number }> {
  return [
    { id: "autos-imports", text: language === "java" ? "import com.tempo.*;" : language === "python" ? "from tempo import *" : "#include <tempo/Composer.h>", line: 0 },
    { id: "autos", text: language === "python" ? "route = build()" : "route = build();", line: 2 },
  ];
}

function initialized(language: SourceLanguage) {
  const marked = initializeManagedSource(source(language), language, sections(language));
  return convertManagedSource(marked.contents, language, ["autos-imports", "autos"], marked.baseline);
}

describe.each<SourceLanguage>(["java", "python", "cpp"])("plain %s source", (language) => {
  it("adopts an edited body only between both unchanged boundaries", () => {
    const first = initialized(language);
    const changed = first.contents.replace("route = build()", "route = changed()");
    const result = adoptPlainSourceEdit(changed, language, first.slices, "autos")!;
    expect(result.contents).toBe(changed);
    expect(result.baseline.autos).toContain("route = changed()");
    expect(result.baseline["autos-imports"]).toBe(first.baseline["autos-imports"]);
    expect(inspectPlainSource(changed, language, result.slices)).toHaveLength(2);
    expect(() => adoptPlainSourceEdit(changed.replace("register()", "registerElsewhere()"), language, first.slices, "autos")).toThrow();
    expect(() => adoptPlainSourceEdit(changed.replace("build() {", "other() {").replace("build(self)", "other(self)"), language, first.slices, "autos")).toThrow();
  });

  it("refuses edited anchors copied into a literal or comment", () => {
    const first = initialized(language);
    const changed = first.contents.replace("route = build()", "route = changed()");
    const hidden = language === "python" ? `text = '''\n${changed}'''\n` : `/*\n${changed}*/\n`;
    expect(() => adoptPlainSourceEdit(hidden, language, first.slices, "autos")).toThrow();
    expect(() => adoptPlainSourceEdit(changed + changed, language, first.slices, "autos")).toThrow();
  });

  it("requires context around an externally edited body", () => {
    const first = initialized(language);
    const changed = first.contents.replace("route = build()", "route = changed()");
    const slices = first.slices.map((slice) => slice.id === "autos" ? { ...slice, before: "", after: "" } : slice);
    expect(() => adoptPlainSourceEdit(changed, language, slices, "autos")).toThrow("both sides");
  });

  it("adopts an edited body that ends the file", () => {
    const first = initialized(language);
    const body = first.slices.find((slice) => slice.id === "autos")!;
    const end = first.contents.indexOf(body.text) + body.text.length;
    const source = first.contents.slice(0, end);
    const slices = first.slices.map((slice) => slice.id === "autos" ? { ...slice, after: "" } : slice);
    const changed = source.replace("route = build()", "route = changed()");
    const result = adoptPlainSourceEdit(changed, language, slices, "autos")!;
    expect(result.baseline.autos).toContain("route = changed()");
    expect(result.slices.find((slice) => slice.id === "autos")!.after).toBe("");
  });

  it("removes owned markers and preserves their exact generated bodies", () => {
    const marked = initializeManagedSource(source(language), language, sections(language));
    const converted = convertManagedSource(marked.contents, language, ["autos-imports", "autos"], marked.baseline);
    expect(converted.contents).not.toContain("tempo:");
    expect(converted.baseline).toEqual(marked.baseline);
    expect(converted.slices.map((slice) => slice.id)).toEqual(["autos-imports", "autos"]);
    expect(inspectPlainSource(converted.contents, language, converted.slices).map((region) => region.body)).toEqual([
      marked.baseline["autos-imports"], marked.baseline.autos,
    ]);
    expect(converted.contents).toContain("        register()");
  });

  it("updates only tracked code and refreshes anchors for all owned sections", () => {
    const first = initialized(language);
    const next = patchPlainSource(first.contents, language, [
      { id: "autos-imports", text: language === "python" ? "from tempo import Composer" : "updated_import;" },
      { id: "autos", text: "updated();\nnext();" },
    ], first.slices);
    expect(next.contents).toContain("        updated();\n        next();\n        register()");
    expect(next.contents).not.toContain("tempo:");
    expect(inspectPlainSource(next.contents, language, next.slices)).toHaveLength(2);
    expect(patchPlainSource(next.contents, language, [{ id: "autos", text: "updated();\nnext();" }], next.slices)).toEqual(next);
  });

  it("refuses modified owned code even when another position has the original body", () => {
    const first = initialized(language);
    const modified = first.contents.replace("route = build()", "route = handwritten()");
    const unrelated = language === "python" ? "\ndef other():\n" : "\nvoid other() {\n";
    const changed = modified + unrelated + first.baseline.autos + (language === "python" ? "    registerOther()\n" : "    registerOther();\n}\n");
    expect(() => patchPlainSource(changed, language, [{ id: "autos", text: "replace();" }], first.slices)).toThrow(/edited|ambiguous/);
  });

  it("rejects duplicate copies of an owned context", () => {
    const first = initialized(language);
    expect(() => inspectPlainSource(first.contents + first.contents, language, first.slices)).toThrow("ambiguous");
  });

  it("preserves handwritten edits beyond the tracked context", () => {
    const marked = initializeManagedSource("before\n" + "\n".repeat(90) + source(language) + "\n".repeat(90) + "after\n", language, [
      { id: "autos", text: "generated();", line: 93 },
    ]);
    const first = convertManagedSource(marked.contents, language, ["autos"], marked.baseline);
    const changed = first.contents.replace("before", "edited before").replace("after", "edited after");
    const next = patchPlainSource(changed, language, [{ id: "autos", text: "next();" }], first.slices);
    expect(next.contents.startsWith("edited before\n")).toBe(true);
    expect(next.contents.endsWith("edited after\n")).toBe(true);
  });

  it("preserves edits to the immediately following handwritten statement", () => {
    const first = initialized(language);
    const changed = first.contents.replace("register()", "registerHandwritten()");
    const next = patchPlainSource(changed, language, [{ id: "autos", text: "next();" }], first.slices);
    expect(next.contents).toContain("        registerHandwritten()");
    expect(next.contents).toContain("        next();\n");
  });

  it("keeps a unique owned import after another connection adds imports before it", () => {
    const first = initialized(language);
    const added = language === "python" ? "from another import Library\n" : language === "cpp" ? "#include <another/Library.h>\n" : "import another.Library;\n";
    const next = patchPlainSource(added + first.contents, language, [{ id: "autos", text: "updated();" }], first.slices);
    expect(next.contents.startsWith(added)).toBe(true);
    expect(next.contents).toContain(first.baseline["autos-imports"]);
  });

  it("keeps an import at the file boundary when adjacent peer imports change", () => {
    const before = language === "python" ? "from peer import Old\n" : language === "cpp" ? "#include <peer/Old.h>\n" : "import peer.Old;\n";
    const marked = initializeManagedSource(before + source(language), language, [{ ...sections(language)[0], line: 0 }]);
    const first = convertManagedSource(marked.contents, language, ["autos-imports"], marked.baseline);
    const changed = first.contents.replace("peer.Old", "peer.Updated").replace("peer/Old.h", "peer/Updated.h").replace("import Old", "import Updated");
    const next = patchPlainSource(changed, language, [{ id: "autos-imports", text: sections(language)[0].text }], first.slices);
    expect(next.contents).toBe(changed);
  });

  it("does not adopt an edited or unverified legacy section", () => {
    const marked = initializeManagedSource(source(language), language, sections(language));
    expect(() => convertManagedSource(marked.contents, language, ["autos"], {})).toThrow("saved source");
    expect(() => convertManagedSource(marked.contents.replace("route = build()", "route = manual()"), language, ["autos"], marked.baseline)).toThrow("saved source");
  });

  it("preserves another connection's markers and handwritten source", () => {
    const marked = initializeManagedSource(source(language), language, [
      ...sections(language), { id: "config", text: "configure();", line: 2 },
    ]);
    const converted = convertManagedSource(marked.contents, language, ["autos-imports", "autos"], marked.baseline);
    expect(inspectManagedSource(converted.contents, language).map((region) => region.id)).toEqual(["config"]);
    expect(inspectManagedSource(converted.contents, language)[0].body).toBe(marked.baseline.config);
    expect(converted.slices.map((slice) => slice.id)).not.toContain("config");
  });


  it("blanks owned bytes while preserving all offsets and line endings", () => {
    const first = initialized(language);
    const outside = withoutPlainSource(first.contents, language, first.slices);
    expect(outside.length).toBe(first.contents.length);
    expect(outside.match(/\r\n|\n|\r/g)).toEqual(first.contents.match(/\r\n|\n|\r/g));
    expect(outside).not.toContain("route = build()");
    expect(outside).toContain("register()");
    expect(withoutPlainSource(first.contents, language, first.slices, ["autos"])).toContain(first.baseline["autos-imports"]);
  });

  it("can clear and refill an empty owned section", () => {
    const first = initialized(language);
    const empty = patchPlainSource(first.contents, language, [{ id: "autos", text: "" }], first.slices);
    expect(empty.baseline.autos).toBe("");
    const filled = patchPlainSource(empty.contents, language, [{ id: "autos", text: "restored();" }], empty.slices);
    expect(filled.contents).toContain("        restored();\n        register()");
  });

  it("tracks initially empty sections without adding whitespace markers", () => {
    const marked = initializeManagedSource(source(language), language, [{ id: "autos", text: "", line: 2 }]);
    const first = convertManagedSource(marked.contents, language, ["autos"], marked.baseline);
    expect(first.contents).toBe(source(language));
    const filled = patchPlainSource(first.contents, language, [{ id: "autos", text: "newRoute();" }], first.slices);
    expect(filled.contents).toContain("        newRoute();\n        register()");
  });

  it("rejects a context-free empty file", () => {
    const marked = initializeManagedSource("", language, [{ id: "autos", text: "", line: 0 }]);
    expect(() => convertManagedSource(marked.contents, language, ["autos"], marked.baseline)).toThrow("identified uniquely");
  });

  it("preserves BOM, CRLF, and explicit indentation", () => {
    const original = "\uFEFF" + source(language).replace(/\n/g, "\r\n");
    const marked = initializeManagedSource(original, language, [
      { id: "autos-imports", text: "library", line: 0 }, { id: "autos", text: "generated();", line: 2, indent: "\t\t" },
    ]);
    const first = convertManagedSource(marked.contents, language, ["autos-imports", "autos"], marked.baseline);
    const next = patchPlainSource(first.contents, language, [{ id: "autos", text: "next();" }], first.slices);
    expect(next.contents.startsWith("\uFEFFlibrary\r\n")).toBe(true);
    expect(next.baseline.autos).toBe("\t\tnext();\r\n");
    expect(next.contents.replace(/\r\n/g, "")).not.toContain("\n");
  });

  it("supports class-scope configuration declarations", () => {
    const marked = initializeManagedSource(source(language), language, [
      { id: "config-imports", text: "library", line: 0 },
      { id: "config-declaration", text: "robotConfig = create();", line: 1, indent: "    " },
      { id: "config", text: "configure(robotConfig);", line: 2 },
    ]);
    const first = convertManagedSource(marked.contents, language, ["config-imports", "config-declaration", "config"], marked.baseline);
    const next = patchPlainSource(first.contents, language, [{ id: "config-declaration", text: "robotConfig = updated();" }], first.slices);
    expect(next.contents).toContain("    robotConfig = updated();\n");
    expect(next.contents).toContain("        configure(robotConfig);\n");
    expect(next.slices).toHaveLength(3);
  });
});

describe("plain source safeguards", () => {
  it.each<SourceLanguage>(["java", "python", "cpp"])("does not locate tracked %s code inside a literal or comment", (language) => {
    const first = initialized(language);
    const commented = language === "python" ? `text = '''\n${first.contents}'''\n` : `/*\n${first.contents}*/\n`;
    expect(() => inspectPlainSource(commented, language, first.slices)).toThrow(/edited|ambiguous/);
    expect(inspectPlainSource(commented + first.contents, language, first.slices)).toHaveLength(2);
  });

  it("rejects incomplete, duplicate, or corrupt saved tracking", () => {
    const first = initialized("java");
    expect(validPlainSlices(first.slices)).toBe(true);
    expect(validPlainSlices([])).toBe(true);
    for (const value of [null, {}, [first.slices[0], first.slices[0]], [{ ...first.slices[0], id: "other" }],
      [{ ...first.slices[0], before: 7 }], [{ ...first.slices[0], indent: "code" }], [{ ...first.slices[0], newline: "" }],
      [{ ...first.slices[0], text: "", before: "", after: "" }]]) expect(validPlainSlices(value)).toBe(false);
  });

  it("rejects unknown, duplicate, and missing requested sections", () => {
    const first = initialized("java");
    expect(() => patchPlainSource(first.contents, "java", [{ id: "config", text: "configure();" }], first.slices)).toThrow("Missing");
    expect(() => patchPlainSource(first.contents, "java", [{ id: "autos", text: "a();" }, { id: "autos", text: "b();" }], first.slices)).toThrow("unique");
    const duplicate = [{ ...first.slices[1], id: "config" as const }, first.slices[1]];
    expect(() => inspectPlainSource(first.contents, "java", duplicate)).toThrow("overlap");
  });
});

describe.each<SourceLanguage>(["java", "python", "cpp"])("%s blank-line ownership", (language) => {
  function connected(newline = "\n", generated?: string) {
    const text = generated ?? (language === "python" ? "route = build()\n\ncomplete(route)" : "route = build();\n\ncomplete(route);");
    const sections: Array<ManagedSection & { line: number }> = [{ id: "autos", text, line: 2 }];
    const marked = initializeManagedSource(source(language).replace(/\n/g, newline), language, sections);
    return { ...convertManagedSource(marked.contents, language, ["autos"], marked.baseline), sections };
  }

  it.each(["\n", "\r\n"])("writes interior blank lines empty and preserves surrounding ones with %j endings", (newline) => {
    const first = connected(newline);
    const original = first.baseline.autos!;
    expect(original).toContain(`${newline}${newline}`);
    expect(original).not.toMatch(/^[ \t]+\r?$/m);
    const editedBody = original;
    const edited = first.contents.replace(original, `${newline}${editedBody}${newline}`);
    const next = patchPlainSource(edited, language, first.sections, first.slices);
    expect(next.contents).toBe(edited);
    expect(next.baseline.autos).toBe(editedBody);
    expect(patchPlainSource(next.contents, language, first.sections, next.slices).contents).toBe(edited);
    const updated = patchPlainSource(next.contents, language, [{ id: "autos", text: first.sections[0].text.replace("build()", "updated()") }], next.slices);
    expect(updated.contents).toContain("route = updated()");
    const before = inspectPlainSource(next.contents, language, next.slices)[0];
    const after = inspectPlainSource(updated.contents, language, updated.slices)[0];
    expect(updated.contents.slice(0, after.start)).toBe(edited.slice(0, before.start));
    expect(updated.contents.slice(after.end)).toBe(edited.slice(before.end));
  });

  it.each(["\n", "\r\n"])("accepts inserted and removed interior blank lines with %j endings", (newline) => {
    const first = connected(newline);
    const original = first.baseline.autos!;
    for (const blank of ["", newline.repeat(3)]) {
      const edited = first.contents.replace(original, original.replace(`        ${newline}`, blank));
      expect(patchPlainSource(edited, language, first.sections, first.slices).contents).toBe(edited);
    }
  });

  it("rejects ambiguous copies that differ only in blank lines", () => {
    const first = connected();
    const spaced = first.contents.replace("        \n", "\n\n");
    for (const duplicated of [spaced + spaced, first.contents + spaced]) {
      expect(() => inspectPlainSource(duplicated, language, first.slices)).toThrow("ambiguous");
    }
  });

  it("rejects moving a body while changing its blank lines", () => {
    const first = connected();
    const moved = first.baseline.autos!.replace("        \n", "\n");
    const other = language === "python" ? `\ndef other():\n${moved}        unrelated()\n`
      : `\nvoid other() {\n${moved}        unrelated();\n}\n`;
    expect(() => inspectPlainSource(first.contents.replace(first.baseline.autos!, "") + other, language, first.slices)).toThrow("ambiguous");
  });

  it("rejects changing a nonblank comment while normalizing nearby blank lines", () => {
    const first = connected("\n", `${language === "python" ? "#" : "//"} measured value\n\nroute = build()${language === "python" ? "" : ";"}`);
    const edited = first.contents.replace("measured value", "different value").replace("        \n", "\n");
    expect(() => inspectPlainSource(edited, language, first.slices)).toThrow("ambiguous");
  });

  it("preserves blank lines inside multiline literals as exact content", () => {
    const literal = language === "cpp" ? 'auto message = R"(alpha\n\nbeta)";'
      : language === "java" ? 'String message = """\nalpha\n\nbeta\n""";' : 'message = """alpha\n\nbeta"""';
    const first = connected("\n", literal);
    expect(first.contents).toContain("alpha\n\n");
    const edited = first.contents.replace("alpha\n\n", "alpha\n        \n");
    expect(() => inspectPlainSource(edited, language, first.slices)).toThrow("ambiguous");
  });
});

describe("blank-line lexical safeguards", () => {
  it("rejects distinct exact and blank-line-normalized ownership candidates", () => {
    const source = "class Autos {\n    void build() {\n        prepareFirstHandwrittenSubsystem();\n        prepareSecondHandwrittenSubsystem();\n        registerFirstHandwrittenSubsystem();\n        registerSecondHandwrittenSubsystem();\n    }\n}\n";
    const marked = initializeManagedSource(source, "java", [{ id: "autos", text: "generated();\n\nfinishGenerated();", line: 4 }]);
    const first = convertManagedSource(marked.contents, "java", ["autos"], marked.baseline);
    const exact = first.contents.replace("prepareSecondHandwrittenSubsystem", "prepareChangedHandwrittenSubsystem");
    const normalized = first.contents.replace("class Autos", "class Other").replace("generated();\n\n", "generated();\n\n\n");
    expect(() => inspectPlainSource(exact + normalized, "java", first.slices)).toThrow("ambiguous");
  });

  it("accepts the same body when its exact range includes boundary blank lines", () => {
    const marked = initializeManagedSource(source("java"), "java", [{ id: "autos", text: "\ngenerated();\n\n", line: 2 }]);
    const first = convertManagedSource(marked.contents, "java", ["autos"], marked.baseline);
    expect(inspectPlainSource(first.contents, "java", first.slices)[0].body).toBe(first.baseline.autos);
  });

  it.each<SourceLanguage>(["java", "cpp"])("does not normalize blank lines inside a %s block comment", (language) => {
    const marked = initializeManagedSource(source(language), language, [{ id: "autos", text: "/* alpha\n\nbeta */\nroute = build();", line: 2 }]);
    const first = convertManagedSource(marked.contents, language, ["autos"], marked.baseline);
    expect(first.contents).toContain("alpha\n\n");
    const edited = first.contents.replace("alpha\n\n", "alpha\n        \n");
    expect(() => inspectPlainSource(edited, language, first.slices)).toThrow("ambiguous");
  });

  it.each<SourceLanguage>(["python", "cpp"])("does not ignore a blank line following a %s continuation", (language) => {
    const text = language === "python" ? "route = build() \\\n    + 1" : "route = build() \\\n    + 1;";
    const marked = initializeManagedSource(source(language), language, [{ id: "autos", text, line: 2 }]);
    const first = convertManagedSource(marked.contents, language, ["autos"], marked.baseline);
    const edited = first.contents.replace("\\\n", "\\\n\n");
    expect(() => inspectPlainSource(edited, language, first.slices)).toThrow("ambiguous");
  });

  it("keeps Python nonblank indentation exact", () => {
    const marked = initializeManagedSource(source("python"), "python", [{ id: "autos", text: "if ready:\n    route = build()\n\n    use(route)", line: 2 }]);
    const first = convertManagedSource(marked.contents, "python", ["autos"], marked.baseline);
    const edited = first.contents.replace("            route = build()", "        route = build()").replace("        \n", "\n");
    expect(() => inspectPlainSource(edited, "python", first.slices)).toThrow("ambiguous");
  });

  it("uses live lexical context when a saved prefix starts inside a literal", () => {
    const original = `class Robot {\n    String note = """\n${"a".repeat(80)}\n\nbeta\n""";\n    void build() {\n        register();\n    }\n}\n`;
    const marked = initializeManagedSource(original, "java", [{ id: "autos", text: "route = build();\n\nuse(route);", line: 7 }]);
    const first = convertManagedSource(marked.contents, "java", ["autos"], marked.baseline);
    expect(first.slices[0].before).not.toContain('String note = """');
    const edited = first.contents.replace("\n\nbeta", "\nbeta").replace("route = build();\n\n", "route = build();\n\n\n");
    expect(() => inspectPlainSource(edited, "java", first.slices)).toThrow("ambiguous");
  });
});

describe("blank lines that carry an indent in a tracked block", () => {
  const body = "        route = build();\n        \n        complete(route);\n";
  const file = (inner: string) => `class Autos {\n    void build() {\n${inner}    }\n}\n`;
  const sections: ManagedSection[] = [{ id: "autos", text: "route = build();\n\ncomplete(route);" }];
  const tracked = () => {
    const contents = file(body);
    const start = contents.indexOf(body);
    return { contents, slices: trackPlainSource(contents, "java", [{ id: "autos", start, end: start + body.length, indent: "        ", newline: "\n" }]).slices };
  };

  it("are found as tracked and emptied by the next write, which then changes nothing more", () => {
    const { contents, slices } = tracked();
    expect(inspectPlainSource(contents, "java", slices)[0].body).toBe(body);
    const next = patchPlainSource(contents, "java", sections, slices);
    expect(next.contents).toBe(file("        route = build();\n\n        complete(route);\n"));
    expect(patchPlainSource(next.contents, "java", sections, next.slices).contents).toBe(next.contents);
  });

  it("stay as they are inside a multi-line literal, which they are part of", () => {
    const held = '        String note = """\n        alpha\n           \n        beta\n        """;\n        \n        use(note);\n';
    const contents = file(held);
    const start = contents.indexOf(held);
    const slices = trackPlainSource(contents, "java", [{ id: "autos", start, end: start + held.length, indent: "        ", newline: "\n" }]).slices;
    const next = patchPlainSource(contents, "java", [{ id: "autos", text: 'String note = """\nalpha\n   \nbeta\n""";\n\nuse(note);' }], slices);
    expect(next.contents).toBe(file(held.replace('""";\n        \n', '""";\n\n')));
    expect(next.contents).toContain("alpha\n           \n");
  });
});
