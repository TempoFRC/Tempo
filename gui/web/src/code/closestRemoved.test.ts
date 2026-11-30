// a closest spot call read back from code, in any spelling: a Setlist step, a
// Step in a group, on a Check's side or passed to `.drive`, and a Composer leg.
// Each is an error on its line that says closest spot was removed from Tempo
// and leaves the code editable, so the call can be taken out.
import { describe, expect, it } from "vitest";
import { authoredRegion, emitDocumentCode } from "./emit";
import { parseAutoCode } from "./lowerSetlist";
import { parsePathCode } from "./lowerComposer";
import type { CodeLang } from "./types";
import { AUTOS, COMMANDS, DEPOT_RUN, EFFECTS, PATHS } from "./testFixtures";
import type { AutoProject } from "../workspace/projectStore";

const REMOVED = "is not supported: closest spot was removed from Tempo.";

const empty: AutoProject = { id: "typed", name: "Typed", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
  root: { kind: "group", id: "typed-root", type: "sequence", children: [] } };
const autoCtx = { current: empty, paths: PATHS, autos: AUTOS, commands: COMMANDS };

/** 0-based index of the first line containing `needle`. */
function lineOf(text: string, needle: string): number {
  const index = text.split("\n").findIndex((line) => line.includes(needle));
  if (index < 0) throw new Error(`no line contains ${needle}`);
  return index;
}

/** code that reads back to nothing but the refusal, with the call it refuses as the code spells it. */
const AUTO_CASES: readonly [string, CodeLang, string, string][] = [
  ["a Setlist step", "java", "Setlist typed = Setlist.named(\"Typed\")\n    .driveToClosest(new Pose2d(2, 2, 0), new Pose2d(3, 5, 1.5));", ".driveToClosest"],
  ["a Setlist step", "python", "typed = (Setlist.named(\"Typed\")\n    .drive_to_closest(Pose2d(2, 2, 0), Pose2d(3, 5, 1.5)))", ".drive_to_closest"],
  ["a Setlist step", "cpp", "auto typed = tempo::Setlist::named(\"Typed\");\ntyped.drive_to_closest({tempo::Pose2d{2, 2, 0}, tempo::Pose2d{3, 5, 1.5}});", ".drive_to_closest"],
  ["a Step in a group", "java", "Setlist typed = Setlist.named(\"Typed\")\n    .parallel(Step.driveToClosest(new Pose2d(3, 1, new Rotation2d(0))), intakeCommand);", "Step.driveToClosest"],
  ["a Step in a group", "python", "typed = (Setlist.named(\"Typed\")\n    .parallel(Step.drive_to_closest(Pose2d(3, 1, 0)), intake_command))", "Step.drive_to_closest"],
  ["a Step in a group", "cpp", "auto typed = tempo::Setlist::named(\"Typed\");\nauto a = makeIntakeCommand();\ntyped.parallel(tempo::Step::drive_to_closest({tempo::Pose2d{3, 1, 0}}), std::move(a));", "tempo::Step::drive_to_closest"],
  ["a Step on a Check's side", "java", "Setlist typed = Setlist.named(\"Typed\")\n    .when(Condition.matchTime(Seconds.of(1)), Step.driveToClosest(new Pose2d(3, 1, new Rotation2d(0))));", "Step.driveToClosest"],
  ["a Step passed to .drive", "java", "Setlist typed = Setlist.named(\"Typed\")\n    .drive(Step.driveToClosest(new Pose2d(3, 1, new Rotation2d(0))));", "Step.driveToClosest"],
];

describe("a closest spot drive read back from code", () => {
  it.each(AUTO_CASES)("refuses %s in %s, naming the call as the code spells it", (_where, lang, text, written) => {
    const parsed = parseAutoCode(text, lang, autoCtx);
    expect(parsed).toEqual({
      ok: false, line: lineOf(text, written),
      message: `\`${written}(...)\` ${REMOVED} Drive a path instead.`,
    });
  });
});

function pathText(lang: CodeLang): string {
  const result = emitDocumentCode("path", DEPOT_RUN, lang, { effects: EFFECTS });
  if (!result.ok) throw new Error("path did not emit");
  return authoredRegion(result.regions).text;
}

describe("a closest spot leg read back from code", () => {
  it.each([
    ["java", ".toClosest(new Pose2d(3, 1, 0), new Pose2d(3, 5, 0))", ".toClosest"],
    ["python", ".to_closest(Pose2d(3, 1, 0), Pose2d(3, 5, 0))", ".to_closest"],
    ["cpp", ".to_closest({tempo::Pose2d{3, 1, 0}, tempo::Pose2d{3, 5, 0}})", ".to_closest"],
  ] as const)("refuses one in %s on its line and keeps the code editable", (lang, call, written) => {
    const lines = pathText(lang).split("\n");
    const after = lines.findIndex((line) => line.trimStart().startsWith(".to("));
    lines.splice(after + 1, 0, `        ${call}`);
    const parsed = parsePathCode(lines.join("\n"), lang, { current: DEPOT_RUN, effects: EFFECTS });
    expect(parsed).toEqual({
      ok: false, line: after + 1,
      message: `\`${written}(...)\` ${REMOVED} End the drive at one spot with \`.to(...)\` instead.`,
    });
  });

  it("refuses one that opens the route, before any .to(...)", () => {
    const parsed = parsePathCode("Composer.startAt(new Pose2d(1, 2, 0))\n    .toClosest(new Pose2d(3, 1, 0), new Pose2d(3, 5, 0));",
      "java", { current: DEPOT_RUN, effects: EFFECTS });
    expect(parsed).toMatchObject({ ok: false, line: 1 });
    if (!parsed.ok) expect(parsed.message).toContain(`\`.toClosest(...)\` ${REMOVED}`);
  });
});
