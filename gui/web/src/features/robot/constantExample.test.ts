// The maintained Java example's constants files, as auto-find reads them.
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { describe, expect, it } from "vitest";
import { repoRoot } from "../../test/paths";
import { catalogConstantsFile, findConstantsFiles, mergeCatalogs } from "./constantStore";
import { suggestConstants } from "./constantSuggestions";
import { DEFAULT_ROBOT } from "./robotStore";

const ROBOT = join(repoRoot, "tests/robot/java_sim/src/main/java");
const read = async (_base: string, path: string) => readFileSync(join(ROBOT, path), "utf8");

describe("the swerve example's constants", () => {
  it("are found in Constants.java and CTRE's generated TunerConstants.java", async () => {
    const listed = ["frc/robot/Robot.java", "frc/robot/Constants.java", "frc/robot/FieldConstants.java",
      "frc/robot/generated/TunerConstants.java", "frc/robot/generated/CompTunerConstants.java"];
    const found = await findConstantsFiles(ROBOT, "java", { list: async () => listed }, read);
    expect(found.map((file) => file.path)).toContain("frc/robot/generated/TunerConstants.java");
    expect(found[0].path).toBe("frc/robot/Constants.java");
  });

  it("list TunerConstants' private values for suggestions without offering them for binding", () => {
    const path = "frc/robot/generated/TunerConstants.java";
    const catalog = mergeCatalogs([catalogConstantsFile(path, readFileSync(join(ROBOT, path), "utf8"))]);
    expect(catalog.privateConstants.find((entry) => entry.name === "TunerConstants.kSlipCurrent")?.value).toBe(100);
    const slip = suggestConstants(catalog, structuredClone(DEFAULT_ROBOT)).find((entry) => entry.field.key === "slip");
    expect(slip).toMatchObject({ name: "TunerConstants.kSlipCurrent", private: true, expression: undefined });
  });
});
