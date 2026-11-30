import type { CodeDestinations, RobotCodeSettings } from "../features/robotCode/destinations";

/**
 * Homes that give every piece a whole file of its own: the robot config, the
 * autos and the waypoints each in a file Tempo writes, Java's in the WPILib
 * template's package. The test setup starts every test with these, so tests
 * of generated and written files have files to write; a test of pieces with
 * no file sets `defaultDestinations()` itself.
 */
export function ownFileDestinations(): RobotCodeSettings {
  return {
    java: { homes: {
      setup: { path: "frc/robot/TempoSetup.java", kind: "file", scope: "frc.robot" },
      autos: { path: "frc/robot/TempoPaths.java", kind: "file", scope: "frc.robot" },
      poses: { path: "frc/robot/FieldPoses.java", kind: "file", scope: "frc.robot" },
    } },
    python: { homes: {
      setup: { path: "tempo_setup.py", kind: "file" },
      autos: { path: "tempo_paths.py", kind: "file" },
      poses: { path: "FieldPoses.py", kind: "file" },
    } },
    cpp: { homes: {
      setup: { path: "TempoSetup.h", kind: "file" },
      autos: { path: "TempoPaths.h", kind: "file" },
      poses: { path: "FieldPoses.h", kind: "file" },
    } },
  };
}

/**
 * Homes that put the autos as a block in RobotContainer, for tests of how
 * Tempo's blocks are placed and tracked inside a team's own files.
 */
export function insertedDestinations(): RobotCodeSettings {
  const all = ownFileDestinations();
  all.java.homes.autos = { path: "frc/robot/RobotContainer.java", kind: "block" };
  all.python.homes.autos = { path: "robotcontainer.py", kind: "block" };
  all.cpp.homes.autos = { path: "RobotContainer.cpp", kind: "block" };
  return all;
}

/** Java homes as insertedDestinations() sets them, with every file at the top of the code folder and in no package. */
export const INSERTED_DESTINATIONS: CodeDestinations = { homes: {
  setup: { path: "TempoSetup.java", kind: "file" },
  autos: { path: "RobotContainer.java", kind: "block" },
  poses: { path: "FieldPoses.java", kind: "file" },
} };
