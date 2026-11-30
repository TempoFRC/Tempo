import { describe, expect, it } from "vitest";
import { validateSourceDefinitions } from "./sourceValidation";
import { initializeManagedSource, type SourceLanguage } from "./managedSource";

const definitions: Record<SourceLanguage, string[]> = {
  java: ["Composer route = Composer.startAt(0, 0, 0);", "Setlist routine = Setlist.named(\"Auto\");"],
  python: ["route = (Composer.start_at(0, 0, 0))", "routine = (Setlist.named('Auto'))"],
  cpp: ["auto route = tempo::Composer::start_at(0, 0, 0);", 'auto routine = tempo::Setlist::named("Auto");'],
};

// handwritten definitions of the generated `routine`, with qualified factories
// and an unnamed C++ Setlist declared in place.
const otherForms: Record<SourceLanguage, string[]> = {
  java: ["Setlist routine = Setlist.named(\"Auto\");", "com.tempo.wpi.Setlist routine = com.tempo.wpi.Setlist.named(\"Auto\");"],
  python: ["routine = (tempo.wpi.Setlist.named('Auto')\n    .then(route))", "routine = tempo.Setlist.named('Auto')"],
  cpp: ['auto routine = tempo::wpi::Setlist::named("Auto");', 'tempo::Setlist routine = tempo::Setlist::named("Auto");', 'tempo::Setlist routine{};'],
};

describe.each<SourceLanguage>(["java", "python", "cpp"])("%s definitions in other forms", (language) => {
  it.each(otherForms[language])("rejects a handwritten duplicate written as %s", (handwritten) => {
    const generated = definitions[language][1];
    expect(() => validateSourceDefinitions(handwritten, language, [{ id: "autos", text: generated }]))
      .toThrow("Definitions already exist outside Tempo sections: routine.");
  });
});

describe.each<SourceLanguage>(["java", "python", "cpp"])("%s source definitions", (language) => {
  it.each([0, 1])("rejects handwritten duplicate definition %i", (index) => {
    const text = definitions[language][index];
    expect(() => validateSourceDefinitions(text, language, [{ id: "autos", text }])).toThrow("already exist outside");
  });
  it("ignores declarations inside comments and strings", () => {
    const text = definitions[language][0];
    const comment = language === "python" ? "#" : "//";
    expect(() => validateSourceDefinitions(`${comment} ${text}\n"${text}"`, language, [{ id: "autos", text }])).not.toThrow();
  });
  it("accepts definitions in the section being updated", () => {
    const text = definitions[language].join("\n");
    const source = initializeManagedSource("", language, [{ id: "autos", text, line: 0 }]).contents;
    expect(() => validateSourceDefinitions(source, language, [{ id: "autos", text }])).not.toThrow();
  });
});
