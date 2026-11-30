import { expect, it, vi } from "vitest";
import { libraryCheck, withRobotpyTempo } from "./vendordep";
import { robotpyTempo, type ProjectFacts } from "./projectFacts";

vi.mock("virtual:tempo-vendordeps", () => ({ default: { version: "1.0.0-rc.1.post14", pythonVersion: "1.0.0rc1.post14", defaultBundle: "alpha7",
  bundles: [{ id: "alpha7", wpilibVersion: "2027.0.0-alpha-7", fileName: "Tempo-wpilib2027-alpha7.json" }],
  descriptors: { "Tempo.json": "{}" } } }));

const facts = (change: Partial<ProjectFacts>): ProjectFacts => ({ root: "/robot", lang: "java", gradle: null, gradleRio: "2026.2.1", robotpy: null,
  year: "2026", vendordeps: [], pyproject: null, configure: null, ...change });

it("checks for the descriptor the project's WPILib needs, and whether this build carries it", () => {
  expect(libraryCheck(facts({ vendordeps: ["Tempo.json"] }), "2026")).toEqual({ state: "installed", value: "vendordeps/Tempo.json" });
  expect(libraryCheck(facts({}), "2026")).toEqual({ state: "missing", file: "Tempo.json", bundled: true });
  expect(libraryCheck(facts({ gradleRio: "2027.0.0-alpha-7", year: "2027" }), "2026"))
    .toEqual({ state: "missing", file: "Tempo-wpilib2027-alpha7.json", bundled: false });
  expect(libraryCheck(facts({ vendordeps: ["Tempo.json"], gradleRio: "2027.0.0-alpha-7", year: "2027" }), "2027"))
    .toMatchObject({ state: "mismatch", value: "Tempo.json", file: "Tempo-wpilib2027-alpha7.json" });
});

it("checks a RobotPy project's requirements for robotpy-tempo", () => {
  const pyproject = '[tool.robotpy]\nrobotpy_version = "2026.2.1"\nrequires = ["robotpy-tempo==1.0.0rc1.post14"]\n';
  expect(libraryCheck(facts({ lang: "python", pyproject }), "2026")).toEqual({ state: "installed", value: "robotpy-tempo==1.0.0rc1.post14" });
  expect(libraryCheck(facts({ lang: "python", pyproject: "[project]\n" }), "2026"))
    .toMatchObject({ state: "missing", reason: "pyproject.toml has no [tool.robotpy] table." });
  expect(robotpyTempo('[tool.other]\nrequires = ["robotpy-tempo"]\n[tool.robotpy]\nrequires = []\n')).toBeNull();
});

it("adds robotpy-tempo and commands2 to pyproject.toml, keeping each list's layout and the rest of the file", () => {
  const template = [
    "#", "[tool.robotpy]", "", "# Version of robotpy this project depends on", 'robotpy_version = "2026.2.1.1"', "",
    "# Which extra RobotPy components should be installed", "components = []", "",
    "# Other pip packages to install", "requires = []", "", "[tool.other]", "requires = []", ""].join("\n");
  const added = withRobotpyTempo(template);
  expect(added).toContain('components = ["commands2"]');
  expect(added).toContain('requires = ["robotpy-tempo==1.0.0rc1.post14"]');
  expect(added).toMatch(/\[tool\.other\]\nrequires = \[\]\n$/);
  expect(withRobotpyTempo(added)).toBe(added);

  const multiline = '[tool.robotpy]\nrobotpy_version = "2026.2.1"\ncomponents = ["commands2"]\nrequires = [\n    "numpy",\n    "photonlibpy"  # vision\n]\n';
  expect(withRobotpyTempo(multiline)).toBe('[tool.robotpy]\nrobotpy_version = "2026.2.1"\ncomponents = ["commands2"]\nrequires = [\n    "numpy",\n'
    + '    "photonlibpy",  # vision\n    "robotpy-tempo==1.0.0rc1.post14",\n]\n');
  expect(withRobotpyTempo('[tool.robotpy]\nrequires = ["numpy"]\n')).toBe('[tool.robotpy]\ncomponents = ["commands2"]\nrequires = ["numpy", "robotpy-tempo==1.0.0rc1.post14"]\n');
  expect(() => withRobotpyTempo("[project]\n")).toThrow(/no \[tool.robotpy\] table/);
});

it("reads brackets inside strings and comments as text, and a commented-out requirement as missing", () => {
  expect(withRobotpyTempo('[tool.robotpy]\ncomponents = ["commands2"]\nrequires = ["requests[socks]"]\n'))
    .toBe('[tool.robotpy]\ncomponents = ["commands2"]\nrequires = ["requests[socks]", "robotpy-tempo==1.0.0rc1.post14"]\n');
  expect(withRobotpyTempo('[tool.robotpy]\ncomponents = ["commands2"]\nrequires = [\n    "photonlibpy", # vision ]\n]\n'))
    .toBe('[tool.robotpy]\ncomponents = ["commands2"]\nrequires = [\n    "photonlibpy", # vision ]\n    "robotpy-tempo==1.0.0rc1.post14",\n]\n');
  expect(withRobotpyTempo('[tool.robotpy]\ncomponents = ["commands2"]\n[[tool.other]]\nrequires = ["numpy"]\n'))
    .toBe('[tool.robotpy]\nrequires = ["robotpy-tempo==1.0.0rc1.post14"]\ncomponents = ["commands2"]\n[[tool.other]]\nrequires = ["numpy"]\n');
  expect(withRobotpyTempo('[tool.robotpy] # robot\r\nrequires = []\r\n'))
    .toBe('[tool.robotpy] # robot\r\ncomponents = ["commands2"]\r\nrequires = ["robotpy-tempo==1.0.0rc1.post14"]\r\n');
  const commented = '[tool.robotpy]\n# requires = ["robotpy-tempo"]\nrequires = []\n';
  expect(robotpyTempo(commented)).toBeNull();
  expect(withRobotpyTempo(commented)).toContain('\nrequires = ["robotpy-tempo==1.0.0rc1.post14"]\n');
});
