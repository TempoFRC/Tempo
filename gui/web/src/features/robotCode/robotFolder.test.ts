import { describe, expect, it } from "vitest";
import { resolveRobotFolder, type FolderLister } from "./robotFolder";

/** a lister over `files` under `/disk`, listing folders with a trailing `/` as the shell does. */
function disk(files: string[]): FolderLister & { calls: string[] } {
  const calls: string[] = [];
  return {
    calls,
    async list(root, depth) {
      calls.push(root);
      const prefix = root === "/disk" ? "" : `${root.slice("/disk/".length)}/`;
      const found = new Set<string>();
      for (const file of files) {
        if (!file.startsWith(prefix)) continue;
        const parts = file.slice(prefix.length).split("/");
        for (let level = 1; level <= Math.min(depth, parts.length); level++) {
          found.add(parts.slice(0, level).join("/") + (level < parts.length ? "/" : ""));
        }
      }
      return [...found].sort();
    },
  };
}

const JAVA = ["build.gradle", "src/main/java/frc/robot/Robot.java", "src/main/deploy/example.txt"];
const CPP = ["build.gradle", "src/main/cpp/Robot.cpp", "src/main/include/Robot.h"];
const PYTHON = ["pyproject.toml", "robot.py"];
const under = (folder: string, files: string[]) => files.map((file) => `${folder}/${file}`);

describe("resolveRobotFolder", () => {
  it("finds the Java source folder of a GradleRIO project", async () => {
    expect(await resolveRobotFolder("/disk/", disk(JAVA), "python"))
      .toEqual({ project: { path: "", codeDir: "/disk/src/main/java", lang: "java" } });
  });

  it("finds the C++ source folder of a GradleRIO project", async () => {
    expect(await resolveRobotFolder("/disk", disk(CPP), "java"))
      .toEqual({ project: { path: "", codeDir: "/disk/src/main/cpp", lang: "cpp" } });
  });

  it("takes the folder holding robot.py as a RobotPy project", async () => {
    expect(await resolveRobotFolder("/disk", disk(PYTHON), "java"))
      .toEqual({ project: { path: "", codeDir: "/disk", lang: "python" } });
  });

  it("keeps a code folder picked directly, without listing", async () => {
    const lister = disk(JAVA);
    expect(await resolveRobotFolder("/disk/src/main/java/frc/robot", lister, "cpp"))
      .toEqual({ project: { path: "", codeDir: "/disk/src/main/java/frc/robot", lang: "java" } });
    expect(await resolveRobotFolder("C:\\Robot\\src\\main\\cpp\\", lister, "java"))
      .toEqual({ project: { path: "", codeDir: "C:\\Robot\\src\\main\\cpp", lang: "cpp" } });
    expect(lister.calls).toEqual([]);
  });

  it("finds a single project one or two folders down", async () => {
    expect(await resolveRobotFolder("/disk", disk(under("FRC/Robot2026", CPP)), "java"))
      .toEqual({ project: { path: "FRC/Robot2026", codeDir: "/disk/FRC/Robot2026/src/main/cpp", lang: "cpp" } });
  });

  it("offers every project when a folder holds several", async () => {
    const found = await resolveRobotFolder("/disk", disk([...under("Comp", JAVA), ...under("old/Offseason", PYTHON)]), "java");
    expect(found).toEqual({ choices: [
      { path: "Comp", codeDir: "/disk/Comp/src/main/java", lang: "java" },
      { path: "old/Offseason", codeDir: "/disk/old/Offseason", lang: "python" },
    ] });
  });

  it("ignores projects nested in the picked project and files too deep or in build output", async () => {
    const lister = disk([...JAVA, ...under("vendor/sim", PYTHON), "a/b/c/robot.py", "build/robot.py"]);
    expect(await resolveRobotFolder("/disk", lister, "java"))
      .toEqual({ project: { path: "", codeDir: "/disk/src/main/java", lang: "java" } });
  });

  it("uses the preferred language when a project holds both source folders", async () => {
    const files = [...JAVA, "src/main/cpp/Robot.cpp"];
    expect(await resolveRobotFolder("/disk", disk(files), "cpp")).toMatchObject({ project: { lang: "cpp", codeDir: "/disk/src/main/cpp" } });
    expect(await resolveRobotFolder("/disk", disk(files), "python")).toMatchObject({ project: { lang: "java" } });
  });

  it("names what it looked for when no project is found", async () => {
    const found = await resolveRobotFolder("/disk/Documents", disk(["Documents/notes.txt", "Documents/tool/build.gradle"]), "java");
    expect(found).toEqual({ error: "No robot project in Documents: looked for build.gradle with src/main/java or src/main/cpp, or robot.py, up to two folders down." });
  });
});
