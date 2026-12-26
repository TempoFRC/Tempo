import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { useState } from "react";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { PoseCodeView, declarationLine, poseConstantName, poseConstants, poseMembers, posesFile, readPoseConstants } from "./PoseCodeMode";
import { defaultDestinations } from "../robotCode/destinations";
import { ownFileDestinations } from "../../test/destinations";
import { workspaceRobotFiles } from "../robotCode/workspaceFiles";
import { usePoseStore, sortedPoses } from "./poseStore";
import { useProjectStore } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import type { Lang } from "../../planner/types";

const clipboardDescriptor = Object.getOwnPropertyDescriptor(navigator, "clipboard");
const writeText = vi.fn().mockResolvedValue(undefined);

beforeEach(() => {
  vi.useFakeTimers();
  vi.clearAllMocks();
  localStorage.clear();
  Object.defineProperty(navigator, "clipboard", { configurable: true, value: { writeText } });
  useSettingsStore.setState({ defaultLang: "java", wpilibYear: "2026", codebaseDir: "  robot/src  ", angularUnit: "rad", robotCode: ownFileDestinations() });
  usePoseStore.setState({ hydrated: true, poses: {
    z: { id: "z", name: "Zebra", kind: "waypoint", x: 3, y: 4, headingRad: 0, createdAt: 1, updatedAt: 1 },
    a: { id: "a", name: "Depot run", kind: "waypoint", x: 1.5, y: 2, headingRad: Math.PI / 2, createdAt: 2, updatedAt: 2 },
  } });
});

afterEach(() => {
  vi.clearAllTimers();
  vi.useRealTimers();
  if (clipboardDescriptor) Object.defineProperty(navigator, "clipboard", clipboardDescriptor);
  else Reflect.deleteProperty(navigator, "clipboard");
});

const languages: { lang: Lang; keyword: string; comment: string }[] = [
  { lang: "java", keyword: "public", comment: "/** Field poses in meters, blue-alliance origin. */" },
  { lang: "python", keyword: "from", comment: "# Field poses in meters, blue-alliance origin." },
  { lang: "cpp", keyword: "namespace", comment: "// Field poses in meters, blue-alliance origin." },
];

/** the poses file Live update writes for `lang` under the current settings. */
const writtenFile = (lang: Lang) => {
  const settings = useSettingsStore.getState();
  return posesFile(sortedPoses(usePoseStore.getState().poses), lang, settings.wpilibYear, settings.robotCode[lang], { angleUnit: settings.angularUnit })!;
};

/** the Code view with its language held as the Waypoints screen holds it, starting from the default language. */
function View({ selectedId = null }: { selectedId?: string | null }) {
  const [lang, setLang] = useState<Lang>(useSettingsStore.getState().defaultLang);
  return <PoseCodeView lang={lang} onLang={setLang} selectedId={selectedId} />;
}
/** the text the Code region shows, line by line. */
const shownCode = () => [...screen.getByRole("region", { name: "Code" }).querySelectorAll(".pose-code__text")].map((line) => line.textContent).join("\n");
/** a whole file as the view shows it: its numbered lines, and the newline the last of them ends with. */
const shownFile = () => `${shownCode()}\n`;
const chooseLanguage = (name: string) => fireEvent.click(within(screen.getByRole("radiogroup", { name: "Language" })).getByRole("radio", { name }));
const LANGUAGE_NAMES: Record<Lang, string> = { java: "Java", python: "Python", cpp: "C++" };

describe("the Waypoints Code view", () => {
  it.each(languages)("renders and copies the exact $lang constants", async ({ lang, keyword, comment }) => {
    useSettingsStore.setState({ defaultLang: lang });
    const expected = writtenFile(lang).text;
    render(<View />);
    const view = screen.getByRole("region", { name: "Generated waypoints code" });
    expect(view.querySelector(".pose-code__file")).toBeNull();
    expect(view.querySelector(".pose-code__bar")).not.toHaveTextContent("FieldPoses");
    expect(screen.queryByRole("button", { name: "Save file" })).not.toBeInTheDocument();
    expect(shownFile()).toBe(expected);
    const code = screen.getByRole("region", { name: "Code" });
    expect([...code.querySelectorAll('[data-token-kind="bool"]')].map((span) => span.textContent)).toContain(keyword);
    expect(code.querySelector('[data-token-kind="comment"]')?.textContent).toBe(comment);
    expect(code.querySelector('[data-token-kind="number"]')).not.toBeNull();
    expect(screen.queryByRole("textbox")).not.toBeInTheDocument();
    await act(async () => { fireEvent.click(screen.getByRole("button", { name: "Copy" })); });
    expect(writeText).toHaveBeenCalledTimes(1);
    expect(writeText).toHaveBeenCalledWith(expected);
    expect(screen.getByRole("status")).toHaveTextContent("Copied");
  });

  it.each(languages)("shows exactly the poses file the Code screen writes for a whole $lang file", ({ lang }) => {
    useSettingsStore.setState({ defaultLang: lang, angularUnit: "deg" });
    render(<View />);
    const written = workspaceRobotFiles().files.find((file) => file.id === "poses")!;
    expect(shownFile()).toBe(written.text);
    // a whole file named FieldPoses holds what the generator writes for that class in the file's package.
    expect(written.text).toBe(poseConstants(sortedPoses(usePoseStore.getState().poses), lang, "2026",
      { angleUnit: "deg", className: "FieldPoses", packageName: lang === "java" ? "frc.robot" : "" }));
  });

  it("follows the waypoints' file: its class and its package or module", () => {
    const robotCode = ownFileDestinations();
    robotCode.java.homes.poses = { path: "frc/robot/field/Spots.java", kind: "file", scope: "frc.robot.field" };
    robotCode.python.homes.poses = { path: "field/spots.py", kind: "file" };
    useSettingsStore.setState({ robotCode });
    render(<View />);
    expect(shownCode()).not.toContain("FieldPoses");
    expect(shownFile()).toBe(workspaceRobotFiles().files.find((file) => file.id === "poses")!.text);
    expect(shownCode().split("\n")).toEqual(expect.arrayContaining(["package frc.robot.field;", "public final class Spots {"]));
    chooseLanguage("Python");
    expect(shownFile()).toBe(writtenFile("python").text);
  });

  it.each(languages)("shows $lang constants with no class around them and no file name while the waypoints have no file", async ({ lang }) => {
    useSettingsStore.setState({ defaultLang: lang, robotCode: defaultDestinations() });
    render(<View />);
    const members = poseMembers(sortedPoses(usePoseStore.getState().poses), lang, "2026", { angleUnit: "rad" });
    expect(shownCode()).toBe(`${members.imports}\n\n${members.body}`);
    expect(shownCode()).not.toMatch(/FieldPoses|\bclass\b|\bnamespace\b|^package /m);
    const view = screen.getByRole("region", { name: "Generated waypoints code" });
    expect(view.querySelector(".pose-code__file")).toBeNull();
    expect(view.querySelector(".pose-code__bar")).not.toHaveTextContent(/\.(?:java|py|h)\b/);
    expect(screen.queryByRole("button", { name: "Save file" })).not.toBeInTheDocument();
    await act(async () => { fireEvent.click(screen.getByRole("button", { name: "Copy" })); });
    expect(writeText).toHaveBeenCalledWith(shownCode());
  });

  it("switches language in place and copies the selected source", async () => {
    const poses = usePoseStore.getState().poses;
    render(<View />);
    for (const { lang } of languages) {
      chooseLanguage(LANGUAGE_NAMES[lang]);
      const expected = writtenFile(lang).text;
      expect(shownFile()).toBe(expected);
      await act(async () => { fireEvent.click(screen.getByRole("button", { name: "Copy" })); });
      expect(writeText).toHaveBeenLastCalledWith(expected);
    }
    expect(usePoseStore.getState().poses).toBe(poses);
  });

  it.each(languages)("marks the selected entry's declaration in $lang", ({ lang }) => {
    useSettingsStore.setState({ defaultLang: lang });
    render(<View selectedId="a" />);
    const marked = [...screen.getByRole("region", { name: "Code" }).querySelectorAll("[data-marked]")];
    expect(marked).toHaveLength(1);
    expect(marked[0].textContent).toContain(lang === "cpp" ? "kDepotRun" : "DEPOT_RUN");
  });

  it("marks no line with nothing selected", () => {
    render(<View />);
    expect(screen.getByRole("region", { name: "Code" }).querySelector("[data-marked]")).toBeNull();
  });

  it("keeps Copy disabled for an empty pose library", () => {
    usePoseStore.setState({ poses: {} });
    render(<View />);
    expect(screen.getByText(/No saved waypoints yet\./)).toBeInTheDocument();
    expect(screen.queryByRole("region", { name: "Code" })).toBeNull();
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(writeText).not.toHaveBeenCalled();
  });

  it("copies edited source, keeps it on navigation and regeneration, and can reset", async () => {
    const poses = usePoseStore.getState().poses;
    useProjectStore.setState({ generation: useProjectStore.getState().generation + 1 });
    const view = render(<View />);
    fireEvent.click(screen.getByRole("button", { name: "Edit code" }));
    const draft = "/* custom waypoint export */\n";
    fireEvent.change(screen.getByRole("textbox", { name: "Edit waypoints code" }), { target: { value: draft } });
    await act(async () => { fireEvent.click(screen.getByRole("button", { name: "Copy" })); });
    expect(writeText).toHaveBeenLastCalledWith(draft);
    expect(usePoseStore.getState().poses).toBe(poses);
    chooseLanguage("Python");
    expect(screen.queryByRole("textbox")).not.toBeInTheDocument();
    chooseLanguage("Java");
    expect(screen.getByRole("textbox")).toHaveValue(draft);
    view.unmount();
    render(<View />);
    expect(screen.getByRole("textbox")).toHaveValue(draft);
    act(() => usePoseStore.setState({ poses: { ...poses, a: { ...poses.a, x: 9 } } }));
    expect(screen.getByRole("textbox")).toHaveValue(draft);
    expect(screen.getByText(/Generated code changed/)).toBeInTheDocument();
    fireEvent.click(screen.getByRole("button", { name: "Reset to generated" }));
    expect(shownFile()).toEqual(writtenFile("java").text);
  });

  it("does not expose a draft after another workspace replaces the project", () => {
    const scope = useProjectStore.getState().generation + 1;
    useProjectStore.setState({ generation: scope });
    render(<View />);
    fireEvent.click(screen.getByRole("button", { name: "Edit code" }));
    fireEvent.change(screen.getByRole("textbox"), { target: { value: "/* original workspace */" } });
    act(() => useProjectStore.setState({ generation: scope + 1 }));
    expect(screen.queryByRole("textbox")).not.toBeInTheDocument();
    expect(shownFile()).toEqual(writtenFile("java").text);
  });

  it("shows why a copy did not reach the clipboard and clears it on a language change", async () => {
    writeText.mockRejectedValueOnce(new Error("denied"));
    render(<View />);
    await act(async () => { fireEvent.click(screen.getByRole("button", { name: "Copy" })); });
    expect(screen.getByRole("alert")).toHaveTextContent("Copy failed. Select the code and copy it.");
    chooseLanguage("Python");
    expect(screen.queryByRole("alert")).not.toBeInTheDocument();
  });
});

/** the class a whole waypoints file named FieldPoses declares. */
const FIELD_POSES = { className: "FieldPoses" };

describe("a declaration line", () => {
  it("is found by the constant each language declares, and two names sharing a prefix stay apart", () => {
    const list = sortedPoses({
      a: { id: "a", name: "Hub", kind: "waypoint", x: 1, y: 2, headingRad: 0, createdAt: 1, updatedAt: 1 },
      b: { id: "b", name: "Hub shot", kind: "waypoint", x: 3, y: 4, headingRad: 0, createdAt: 2, updatedAt: 2 },
    });
    for (const lang of ["java", "python", "cpp"] as const) {
      const text = poseConstants(list, lang, "2026", FIELD_POSES);
      const hub = declarationLine(text, poseConstantName(list, "a", lang)!);
      const shot = declarationLine(text, poseConstantName(list, "b", lang)!);
      expect(hub).toBeGreaterThan(-1);
      expect(shot).toBeGreaterThan(-1);
      expect(hub).not.toBe(shot);
    }
  });
});

describe("landmark constants", () => {
  const library = () => sortedPoses({
    hub: { id: "hub", name: "Hub", kind: "landmark", x: 8.27, y: 4.035, createdAt: 3, updatedAt: 3 },
    depot: { id: "depot", name: "Depot run", kind: "waypoint", x: 1.5, y: 2, headingRad: Math.PI / 2, createdAt: 2, updatedAt: 2 },
    corner: { id: "corner", name: "Corner", kind: "waypoint", x: 0.5, y: -1.25, headingRad: -2.5, createdAt: 1, updatedAt: 1 },
  });

  it.each([
    ["java", "    public static final Translation2d HUB = new Translation2d(8.27, 4.035);"],
    ["python", "HUB = Translation2d(8.27, 4.035)"],
    ["cpp", "inline const frc::Translation2d kHub{units::meter_t{8.27}, units::meter_t{4.035}};"],
  ] as const)("declare a landmark in %s as a Translation2d", (lang, line) => {
    const code = poseConstants(library(), lang, "2026", FIELD_POSES);
    expect(code.split("\n")).toContain(line);
    expect(code).toContain(lang === "java" ? "import edu.wpi.first.math.geometry.Translation2d;"
      : lang === "python" ? "from wpimath.geometry import Pose2d, Rotation2d, Translation2d" : "#include <frc/geometry/Translation2d.h>");
  });

  it("import Translation2d only when the library holds a landmark", () => {
    const waypoints = library().filter((pose) => pose.kind === "waypoint");
    for (const lang of ["java", "python", "cpp"] as const) expect(poseConstants(waypoints, lang, "2026", FIELD_POSES)).not.toContain("Translation2d");
  });

  it.each(["java", "python", "cpp"] as const)("read back from %s as the same waypoints and landmarks", (lang) => {
    for (const year of ["2026", "2027"] as const) {
      for (const angleUnit of ["rad", "deg"] as const) {
        const read = readPoseConstants(poseConstants(library(), lang, year, { angleUnit, ...FIELD_POSES }), lang);
        expect(read.map(({ name: _name, ...rest }) => rest)).toEqual([
          { kind: "waypoint", x: 0.5, y: -1.25, headingRad: expect.closeTo(-2.5, 4) },
          { kind: "waypoint", x: 1.5, y: 2, headingRad: expect.closeTo(Math.PI / 2, 4) },
          { kind: "landmark", x: 8.27, y: 4.035 },
        ]);
        expect(read.map((entry) => entry.name)).toEqual(lang === "cpp" ? ["kCorner", "kDepotRun", "kHub"] : ["CORNER", "DEPOT_RUN", "HUB"]);
      }
    }
  });

  it("show a landmark in the Code view", () => {
    usePoseStore.getState().newLandmark("Hub", { x: 8, y: 4 });
    render(<View />);
    expect(shownCode()).toContain("public static final Translation2d HUB = new Translation2d(8, 4);");
  });
});

describe("waypoints as members of a team class", () => {
  const library = () => sortedPoses({
    hub: { id: "hub", name: "Hub", kind: "landmark", x: 8.27, y: 4.035, createdAt: 2, updatedAt: 2 },
    depot: { id: "depot", name: "Depot run", kind: "waypoint", x: 1.5, y: 2, headingRad: 0.5, createdAt: 1, updatedAt: 1 },
  });

  it("are Java public static final fields under a line comment, with their imports apart", () => {
    expect(poseMembers(library(), "java", "2026")).toEqual({
      imports: [
        "import edu.wpi.first.math.geometry.Pose2d;",
        "import edu.wpi.first.math.geometry.Rotation2d;",
        "import edu.wpi.first.math.geometry.Translation2d;",
      ].join("\n"),
      body: [
        "// Field poses in meters, blue-alliance origin.",
        "public static final Pose2d DEPOT_RUN = new Pose2d(1.5, 2, new Rotation2d(0.5));",
        "public static final Translation2d HUB = new Translation2d(8.27, 4.035);",
      ].join("\n"),
    });
  });

  it.each([["java", "// Field poses in meters, field-center origin."], ["python", "# Field poses in meters, field-center origin."],
    ["cpp", "// Field poses in meters, field-center origin."]] as const)("says where a field center pack measures from in %s", (lang, comment) => {
    expect(poseMembers(library(), lang, "2027", { origin: "fieldCenter" }).body.split("\n")[0]).toBe(comment);
  });

  it("are Python constants of the class's module", () => {
    expect(poseMembers(library(), "python", "2026")).toEqual({
      imports: "from wpimath.geometry import Pose2d, Rotation2d, Translation2d",
      body: [
        "# Field poses in meters, blue-alliance origin.",
        "DEPOT_RUN = Pose2d(1.5, 2, Rotation2d(0.5))",
        "HUB = Translation2d(8.27, 4.035)",
      ].join("\n"),
    });
  });

  it("are C++ static members in a public section", () => {
    expect(poseMembers(library(), "cpp", "2026")).toEqual({
      imports: [
        "#include <frc/geometry/Pose2d.h>",
        "#include <frc/geometry/Translation2d.h>",
        "#include <units/angle.h>",
        "#include <units/length.h>",
      ].join("\n"),
      body: [
        "// Field poses in meters, blue-alliance origin.",
        "public:",
        "static inline const frc::Pose2d kDepotRun{units::meter_t{1.5}, units::meter_t{2}, units::radian_t{0.5}};",
        "static inline const frc::Translation2d kHub{units::meter_t{8.27}, units::meter_t{4.035}};",
      ].join("\n"),
    });
  });

  it.each(["java", "python", "cpp"] as const)("read back from %s as the same waypoints and landmarks", (lang) => {
    const { body } = poseMembers(library(), lang, "2026", { angleUnit: "deg" });
    expect(readPoseConstants(body, lang).map(({ name: _name, ...rest }) => rest)).toEqual([
      { kind: "waypoint", x: 1.5, y: 2, headingRad: expect.closeTo(0.5, 4) },
      { kind: "landmark", x: 8.27, y: 4.035 },
    ]);
  });

  it.each([
    ["java", "frc/robot/Constants.java"], ["python", "constants.py"], ["cpp", "Constants.h"],
  ] as const)("are the text of a %s block home, with no class, namespace or package line", (lang, path) => {
    const file = posesFile(library(), lang, "2026", { homes: { poses: { path, kind: "block" } } }, { angleUnit: "rad" })!;
    const members = poseMembers(library(), lang, "2026", { angleUnit: "rad" });
    expect(file).toMatchObject({ name: path.split("/").at(-1), imports: members.imports, body: members.body, destination: { path, connected: true } });
    expect(file.text).toBe(`${members.imports}\n\n${members.body}`);
    expect(file.text).not.toMatch(/\bclass\b|\bnamespace\b|^package |#pragma once/m);
  });

  it("have no file text while the waypoints have no home", () => {
    expect(posesFile(library(), "java", "2026", { homes: {} })).toBeNull();
  });
});

describe("pose constant names", () => {
  it("keeps the exported Java and Python names for poses whose names have no letters or digits", () => {
    const poses = [
      { id: "a", name: "Depot run", x: 1, y: 2, headingRad: 0 },
      { id: "b", name: "!!", x: 3, y: 4, headingRad: 0 },
      { id: "c", name: "2nd ball", x: 5, y: 6, headingRad: 0 },
    ] as unknown as Parameters<typeof poseConstants>[0];
    const java = poseConstants(poses, "java", "2026", FIELD_POSES);
    expect(java).toContain(" DEPOT_RUN = ");
    expect(java).toContain(" STATE = ");
    expect(java).toContain(" S_2ND_BALL = ");
  });
});
