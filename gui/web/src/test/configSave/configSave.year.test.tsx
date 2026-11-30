import { cleanup, fireEvent, render, screen, within } from "@testing-library/react";
import { describe, expect, it, vi } from "vitest";
vi.mock("../../features/robot/constantStore", async (original) => ({ ...(await original<typeof import("../../features/robot/constantStore")>()),
  readConnectedConstants: vi.fn(async () => null), sourceConstantValues: vi.fn(() => ({})) }));
import { RobotConfig } from "../../features/robot/RobotConfig";
import { fileYears } from "../../features/robot/code/yearSpelling";
import { checkConfigSave, ConfigSaveError } from "../../features/robotCode/configGuard";
import { RobotCodeSettings } from "../../features/robotCode/RobotCodeSettings";
import { changeWpilibYear, configKey, readTracking } from "../../features/robotCode/writtenFiles";
import { pathLimitsForCode } from "../../features/robot/defaultLimits";
import { checkReadBack, disk, installFlow, pathOf, setupFile, useRobotStore, useSettingsStore, writeCodeFileNow, writeRobotProject, type Lang } from "./flowHarness";
import { read } from "./harness";

type Year = "2026" | "2027";
const LANGUAGES: Lang[] = ["java", "python", "cpp"];
const OTHER = (year: Year): Year => year === "2026" ? "2027" : "2026";
const MASS: Record<Lang, RegExp> = { java: /\.withMass\([^)]*\)/, python: /\.with_mass\([^)]*\)/, cpp: /\.with_mass\([^)]*\)/ };
const massCall = (lang: Lang, value: number) => lang === "java" ? `.withMass(${value})` : `.with_mass(${value})`;

/** the team's frame call and the import it needs, in each year's names. */
const NAMES: Record<Lang, Record<Year, { line: string; frame: string }>> = {
  java: { 2026: { line: "import static edu.wpi.first.units.Units.Inches;", frame: ".withFrame(Inches.of(26), Inches.of(26))" },
    2027: { line: "import static org.wpilib.units.Units.Inches;", frame: ".withFrame(Inches.of(26), Inches.of(26))" } },
  python: { 2026: { line: "from wpimath import units", frame: ".with_frame(units.inchesToMeters(26), units.inchesToMeters(26))" },
    2027: { line: "from wpimath import units", frame: ".with_frame(units.inches_to_meters(26), units.inches_to_meters(26))" } },
  cpp: { 2026: { line: "#include <units/length.h>", frame: ".with_frame(units::inch_t{26}, units::inch_t{26})" },
    2027: { line: "#include <wpi/units/length.hpp>", frame: ".with_frame(wpi::units::inch_t{26}, wpi::units::inch_t{26})" } },
};
const IMPORT_AFTER: Record<Lang, RegExp> = { java: /^import com\.tempo\.config\.TempoConfig;$/m, python: /^from tempo import \($/m, cpp: /^#include <tempo\/TempoConfig\.h>$/m };

/** a project whose file is spelled for `spelled`, in a workspace set to `setting` with no change of year made. */
async function project(lang: Lang, spelled: Year, setting: Year): Promise<string> {
  useSettingsStore.getState().update({ defaultLang: lang, wpilibYear: spelled });
  const path = pathOf(lang);
  await writeRobotProject([setupFile()]);
  const { line, frame } = NAMES[lang][spelled];
  const frameCall = lang === "java" ? ".withFrame(0.66, 0.66)" : ".with_frame(0.66, 0.66)";
  disk.set(path, disk.get(path)!.replace(IMPORT_AFTER[lang], (found) => `${line}\n${found}`).replace(frameCall, frame));
  useSettingsStore.setState({ wpilibYear: setting });
  await checkReadBack(["config"]);
  return path;
}

describe.each(LANGUAGES)("%s", (lang) => {
  installFlow();
  describe.each([["2027", "2026"], ["2026", "2027"]] as const)("a %s file with the setting on %s", (spelled, setting) => {
    it("takes an unrelated edit with every other byte the same", async () => {
      const path = await project(lang, spelled, setting);
      const before = disk.get(path)!;
      useRobotStore.getState().setRobot({ mass: "70 kg" });
      await writeCodeFileNow(setupFile());
      expect(disk.get(path)).toBe(before.replace(MASS[lang], massCall(lang, 70)));
    });

    it("writes a new call and import in the spelling the file uses", async () => {
      const path = await project(lang, spelled, setting);
      const before = disk.get(path)!;
      useRobotStore.getState().setRobot((config) => ({ ...config, tuning: { ...config.tuning, toleranceM: 0.03, toleranceRad: 2 * Math.PI / 180 } }));
      await writeCodeFileNow(setupFile());
      const after = disk.get(path)!;
      expect(after).toContain(NAMES[lang][spelled].frame);
      expect(after).toContain(NAMES[lang][spelled].line);
      expect(fileYears(after, lang)).toEqual(fileYears(before, lang));
    });

    it("says so on the Robot screen and leaves the file", async () => {
      const path = await project(lang, spelled, setting);
      const before = disk.get(path)!;
      render(<RobotConfig />);
      expect(screen.getByText(new RegExp(`uses WPILib ${spelled} names, and Tempo is set to ${setting}`))).toBeInTheDocument();
      cleanup();
      expect(disk.get(path)).toBe(before);
    });

    it("has the guard refuse a respelling with no recorded change", async () => {
      const path = await project(lang, spelled, setting);
      const before = disk.get(path)!;
      const s = read(before, lang);
      const renamed = before.replace(NAMES[lang][spelled].frame, NAMES[lang][setting].frame).replace(NAMES[lang][spelled].line, NAMES[lang][setting].line);
      expect(renamed).not.toBe(before);
      expect(() => checkConfigSave({ file: "Setup", lang, year: setting, config: s.cfg, limits: pathLimitsForCode(s.limits, s.cfg), before, after: renamed, block: false, edit: null }))
        .toThrow(ConfigSaveError);
    });
  });

  describe.each(["2026", "2027"] as const)("a real change of year from %s", (from) => {
    const to = OTHER(from);
    it("translates the file once, and the next edit stays in the new names", async () => {
      const path = await project(lang, from, from);
      changeWpilibYear(to);
      expect(readTracking()[configKey()!].respellFrom).toBe(from);
      useRobotStore.getState().setRobot({ mass: "70 kg" });
      await writeCodeFileNow(setupFile());
      const moved = disk.get(path)!;
      expect(moved).toContain(NAMES[lang][to].frame);
      expect(moved).toContain(NAMES[lang][to].line);
      expect(fileYears(moved, lang)).toEqual([to]);
      expect(readTracking()[configKey()!].respellFrom).toBeUndefined();
      useRobotStore.getState().setRobot({ mass: "71 kg" });
      await writeCodeFileNow(setupFile());
      expect(disk.get(path)).toBe(moved.replace(MASS[lang], massCall(lang, 71)));
    });

    it("changes nothing when the year goes back before a save", async () => {
      const path = await project(lang, from, from);
      const before = disk.get(path)!;
      changeWpilibYear(to);
      changeWpilibYear(from);
      expect(readTracking()[configKey()!].respellFrom).toBeUndefined();
      useRobotStore.getState().setRobot({ mass: "70 kg" });
      await writeCodeFileNow(setupFile());
      expect(disk.get(path)).toBe(before.replace(MASS[lang], massCall(lang, 70)));
    });
  });

  it("records a change made with the year control in Settings", async () => {
    await project(lang, "2026", "2026");
    render(<RobotCodeSettings />);
    fireEvent.click(within(screen.getByRole("radiogroup", { name: "WPILib year" })).getByRole("radio", { name: "2027" }));
    cleanup();
    expect(useSettingsStore.getState().wpilibYear).toBe("2027");
    expect(readTracking()[configKey()!].respellFrom).toBe("2026");
  });

  it("does not count a year the project's build set as a change", async () => {
    const path = await project(lang, "2026", "2026");
    const before = disk.get(path)!;
    useSettingsStore.getState().update({ wpilibYear: "2027" });
    useRobotStore.getState().setRobot({ mass: "70 kg" });
    await writeCodeFileNow(setupFile());
    expect(disk.get(path)).toBe(before.replace(MASS[lang], massCall(lang, 70)));
  });
});
