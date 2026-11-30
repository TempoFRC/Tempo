// a route that starts wherever the robot is, read back from code. A path
// definition written as one is no editor path, so it reads back as an error
// on its line that says so, and the code stays editable. A Setlist driving
// `Tempo.to(target)` inline reads back as its drive-to step, and one driving a
// longer inline route as an error on that route's line.
import { describe, expect, it } from "vitest";
import { parseAutoCode } from "./lowerSetlist";
import { parsePathCode, STARTLESS_ROUTE } from "./lowerComposer";
import type { CodeLang } from "./types";
import { AUTOS, COMMANDS, DEPOT_RUN, EFFECTS, PATHS } from "./testFixtures";
import type { AutoProject } from "../workspace/projectStore";

const PATH_CASES: readonly [CodeLang, string][] = [
  ["java", "Composer approach = Tempo.to(5.0, 2.0)\n    .to(6.0, 2.0);"],
  ["python", "approach = (Tempo.to(5.0, 2.0)\n    .to(6.0, 2.0))"],
  ["cpp", "auto approach = tempo::Tempo::to(5.0, 2.0)\n    .to(6.0, 2.0);"],
  ["java", 'Composer approach = Composer.named("Approach").to(5.0, 2.0).to(6.0, 2.0);'],
  ["python", 'approach = (Composer.named("Approach").to(5.0, 2.0).to(6.0, 2.0))'],
  ["cpp", 'auto approach = tempo::Composer::named("Approach").to(5.0, 2.0).to(6.0, 2.0);'],
];

const empty: AutoProject = { id: "typed", name: "Typed", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
  root: { kind: "group", id: "typed-root", type: "sequence", children: [] } };

describe("a route with no start pose read back from code", () => {
  it.each(PATH_CASES)("is no path in %s", (lang, text) => {
    expect(parsePathCode(text, lang, { current: DEPOT_RUN, effects: EFFECTS })).toEqual({ ok: false, line: 0, message: STARTLESS_ROUTE });
  });

  it.each<[CodeLang, string]>([
    ["java", 'Composer approach = Tempo.to(5.0, 2.0).named("Approach");'],
    ["python", 'approach = Tempo.to(5.0, 2.0).named("Approach")'],
    ["cpp", 'auto approach = tempo::Tempo::to(5.0, 2.0).named("Approach");'],
  ])("reports the unsupported live start regardless of later calls in %s", (lang, text) => {
    const parsed = parsePathCode(text, lang, { current: DEPOT_RUN, effects: EFFECTS });
    expect(parsed).toEqual({ ok: false, line: 0, message: STARTLESS_ROUTE });
    expect(parsePathCode(text.replace(".named(", ".unknown("), lang,
      { current: DEPOT_RUN, effects: EFFECTS })).toEqual(parsed);
  });

  it.each<[CodeLang, string]>([
    ["java", "Setlist typed = Setlist.named(\"Typed\")\n    .drive(Tempo.to(5.0, 2.0));"],
    ["python", "typed = (Setlist.named(\"Typed\")\n    .drive(Tempo.to(5.0, 2.0)))"],
  ])("driven inline by an auto in %s is a drive-to step", (lang, text) => {
    const parsed = parseAutoCode(text, lang, { current: empty, paths: PATHS, autos: AUTOS, commands: COMMANDS });
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(parsed.doc.root.children).toMatchObject([{ kind: "to", x: 5, y: 2 }]);
  });

  it.each<[CodeLang, string]>([
    ["java", "Setlist typed = Setlist.named(\"Typed\")\n    .drive(Tempo.to(5.0, 2.0).to(6.0, 2.0));"],
    ["python", "typed = (Setlist.named(\"Typed\")\n    .drive(Tempo.to(5.0, 2.0).to(6.0, 2.0)))"],
  ])("with more waypoints, driven inline by an auto in %s, is an error on its line", (lang, text) => {
    const parsed = parseAutoCode(text, lang, { current: empty, paths: PATHS, autos: AUTOS, commands: COMMANDS });
    expect(parsed).toMatchObject({ ok: false, line: 1 });
  });
});
