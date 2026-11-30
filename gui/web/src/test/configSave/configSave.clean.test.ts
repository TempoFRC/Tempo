import { describe, expect, it } from "vitest";
import { configureCalls, configureSnippet, type SetupReference } from "../../features/robotCode/configureCall";
import { ownFileDestinations } from "../destinations";
import { edit, file, frame, mass, M, read, swerve, write, type L } from "./harness";

const KEPT: Record<L, string> = {
  java: `.withTelemetry(new Foo<String, Integer>("a)b, // no", ')', () -> { return bar(1, 2); }, Bar::baz))`,
  python: `.with_telemetry(Foo("a)b # no", ')', lambda x: (x, 1), key=[1, 2]))`,
  cpp: `.with_telemetry(Foo{R"(a)b // no)", ')', 1'000, [&] { return bar(1, 2); }})`,
};
const OFFSETS: Record<L, string> = {
  java: ".withModuleOffsets(new Translation2d(Inches.of(11), Inches.of(-11)), new Translation2d(Inches.of(11), Inches.of(11)), new Translation2d(Inches.of(-11), Inches.of(-11)), new Translation2d(Inches.of(-11), Inches.of(11)))",
  python: ".with_module_offsets((units.inchesToMeters(11), -units.inchesToMeters(11)), (units.inchesToMeters(11), units.inchesToMeters(11)), (-units.inchesToMeters(11), -units.inchesToMeters(11)), (-units.inchesToMeters(11), units.inchesToMeters(11)))",
  cpp: ".with_module_offsets(frc::Translation2d{11_in, -11_in}, frc::Translation2d{11_in, 11_in}, frc::Translation2d{-11_in, -11_in}, frc::Translation2d{-11_in, 11_in})",
};
describe.each(["java", "python", "cpp"] as const)("%s", (lang) => {
  it("keeps a hand-added call with strings, comments-in-strings, lambdas and brackets byte for byte", () => {
    const s = read(file(lang, [...swerve(lang), KEPT[lang]]), lang);
    expect(s.cfg.keptCode?.[lang]?.calls.map((c) => c.text)).toEqual([KEPT[lang]]);
    expect(write(edit(s, { mass: "70 kg" })).config).toContain(KEPT[lang]);
  });
  it("reads negative unit offsets and keeps them byte for byte beside an edit", () => {
    const s = read(file(lang, [M[lang], OFFSETS[lang], mass(lang, 54), frame(lang)]), lang);
    expect(s.cfg.modules[0].y).toMatch(/^-0\.279/);
    expect(write(edit(s, { mass: "70 kg" })).config).toContain(OFFSETS[lang]);
  });
});
describe("configure call", () => {
  const ref: SetupReference = { expression: "C.CONFIG", imports: "", matches: /(?:^|\.|::)(?:C\.CONFIG|C::kConfig)$/ };
  it.each([
    ["java", "Tempo.configure(a, b, c, d, C.CONFIG, this::isRed, this);", "this::isRed"],
    ["java", "Tempo.configure(a, b, c, d, C.CONFIG, () -> red(1, 2), this);", "() -> red(1, 2)"],
    ["python", "Tempo.configure(a, b, c, d, C.CONFIG, lambda: red(1, 2), self)", "lambda: red(1, 2)"],
    ["python", "Tempo.configure(a, b, c, d, C.CONFIG, is_red_alliance=check, drive_subsystem=self)", "check"],
    ["cpp", "tempo::wpi::configure(a, b, c, d, C::kConfig, AllianceFlipUtil::ShouldFlip, {this});", "AllianceFlipUtil::ShouldFlip"],
    ["cpp", "tempo::wpi::configure(a, b, c, d, C::kConfig, [this] { return Red(1, 2); }, {this});", "[this] { return Red(1, 2); }"],
  ] as const)("%s reads the check in %s", (lang, source, code) => {
    expect(configureCalls(source, lang, ref)[0]).toMatchObject({ config: { kind: "gui" }, alliance: { kind: "check", code } });
  });
  it.each(["java", "python", "cpp"] as const)("%s shows the check after the config and before the subsystem", (lang) => {
    const check = lang === "java" ? "this::isRed" : lang === "python" ? "self.is_red" : "IsRed";
    const lines = configureSnippet(lang, "2026", ownFileDestinations()[lang], undefined, { code: check, imports: [] }).call.split("\n");
    const at = lines.findIndex((line) => line.trim() === `${check},`);
    expect(lines[at - 1]).toMatch(/CONFIG,|kConfig,/);
    expect(lines[at + 1]).toMatch(/this\);|self\)|\{this\}\);/);
  });
});
