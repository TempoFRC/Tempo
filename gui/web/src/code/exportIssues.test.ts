import { describe, expect, it } from "vitest";
import { validateAuto, type AutoError } from "../features/autos/validate";
import type { AutoProject } from "../workspace/projectStore";
import { blocksLanguage, exportBlockers, isCodeBindingIssue } from "./exportIssues";
import { buildAutoCodegenIr } from "./autoIr";
import { AUTO_LOOKUP, BACK_OUT, COMMANDS, DEPOT_RUN } from "./testFixtures";

describe("exportBlockers", () => {
  const routeIssue: AutoError = {
    nodeId: "second", code: "route_frame_mismatch",
    message: "These paths use different runtime alliance sources. Use the same source before joining them.",
  };
  const commandRefIssue: AutoError = {
    nodeId: "shoot", code: "invalid_command_ref", language: "java",
    path: "commands.shoot.codeRefs.java",
    message: "This command is missing its Java code name, or the name has characters that aren't allowed. Set it in Robot Config > Commands.",
  };
  const commandPathIssue: AutoError = {
    nodeId: "shoot", code: "missing_identifier",
    path: "commands.shoot.codeRefs.cpp",
    message: "C++ command reference is missing, unsafe, or reserved.",
  };
  const storedBindingIssue: AutoError = {
    nodeId: "robot", code: "missing_identifier",
    path: "codeBindings.drive.java.driveSubsystem",
    message: "Java export needs the drive subsystem name.",
  };

  it("classifies per-language and command issues as code-only", () => {
    expect(isCodeBindingIssue(commandRefIssue)).toBe(true);
    expect(isCodeBindingIssue(commandPathIssue)).toBe(true);
    expect(isCodeBindingIssue(routeIssue)).toBe(false);
    expect(isCodeBindingIssue(storedBindingIssue)).toBe(false);
  });

  it("holds a language only for its own issues and for issues with no language", () => {
    expect(blocksLanguage(commandRefIssue, "java")).toBe(true);
    expect(blocksLanguage(commandRefIssue, "python")).toBe(false);
    expect(blocksLanguage(commandRefIssue, "cpp")).toBe(false);
    for (const language of ["java", "python", "cpp"] as const) {
      expect(blocksLanguage(routeIssue, language)).toBe(true);
      expect(blocksLanguage(storedBindingIssue, language)).toBe(true);
    }
  });

  it("keeps only issues that break every language", () => {
    expect(exportBlockers([routeIssue, commandRefIssue, commandPathIssue])).toEqual([routeIssue]);
    expect(exportBlockers([commandRefIssue, commandPathIssue])).toEqual([]);
    expect(exportBlockers([storedBindingIssue])).toEqual([storedBindingIssue]);
  });

  it("lets an auto whose next path starts away from the previous path's end export", () => {
    // Depot Run starts 7.49 m from where Back Out ends; the robot drives there first.
    const auto: AutoProject = {
      id: "gap", name: "Gap", createdAt: 0, updatedAt: 0, startPose: null, resetOdometry: true,
      root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "back", composerId: BACK_OUT.id },
        { kind: "composer", id: "depot", composerId: DEPOT_RUN.id },
      ] },
    };
    const issues = validateAuto(auto.root, {
      hostSetlistId: auto.id, language: "java", namedCommands: COMMANDS,
      composerRoute: (id) => {
        const path = AUTO_LOOKUP.composer(id);
        return path && {
          id, name: path.name, originAlliance: "blue", frameIdentity: "tempo-config-alliance",
          entry: { xM: path.waypoints[0].x, yM: path.waypoints[0].y, headingRad: 0 },
          exit: { xM: path.waypoints.at(-1)!.x, yM: path.waypoints.at(-1)!.y, headingRad: null },
        };
      },
      setlistRoot: (id) => AUTO_LOOKUP.setlist(id)?.root,
    });
    expect(exportBlockers(issues)).toEqual([]);
    expect(buildAutoCodegenIr(auto, AUTO_LOOKUP).ok).toBe(true);
  });
});
