// The robot folder search: the folder a team picks (normally the robot project,
// possibly a folder holding several projects or the code folder itself) resolved
// to the code folder Tempo writes into.
import type { Lang } from "../../planner/types";
import { invoke } from "../../platform/tauriBridge";

/** Files and folders at most `depth` levels under `root`, relative with `/`; folders end in `/`. */
export interface FolderLister {
  list(root: string, depth: number): Promise<string[]>;
}

export const desktopFolderLister: FolderLister = {
  list: (root, depth) => invoke<string[]>("list_folder_entries", { root, depth }),
};

export interface RobotProject {
  /** the project folder relative to the picked folder with `/` separators; empty for the picked folder itself. */
  path: string;
  /** src/main/java or src/main/cpp of a GradleRIO project, the folder holding robot.py of a RobotPy one. */
  codeDir: string;
  lang: Lang;
}

export type RobotFolder = { project: RobotProject } | { choices: RobotProject[] } | { error: string };

/** How many folders below the picked folder a project folder may sit. */
const PROJECT_DEPTH = 2;
const GRADLE = /^(?:(.*)\/)?build\.gradle(?:\.kts)?$/;
const PYTHON = /^(?:(.*)\/)?robot\.py$/;
const CODE_FOLDER = /[\\/]src[\\/]main[\\/](java|cpp)(?:[\\/]|$)/;

/** the path separator a folder path already uses: a backslash only when it has no forward slash. */
export const folderSeparator = (folder: string) => folder.includes("\\") && !folder.includes("/") ? "\\" : "/";
const join = (folder: string, ...parts: string[]) => [folder, ...parts.filter(Boolean)].join(folderSeparator(folder));
const levels = (path: string) => path ? path.split("/").length : 0;

/**
 * The robot project under `picked`. A GradleRIO project is a folder holding
 * build.gradle and src/main/java (Java) or src/main/cpp (C++); a RobotPy project
 * is a folder holding robot.py. The picked folder and folders up to two levels
 * below it are searched; a project inside another project does not count. A
 * folder already inside src/main/java or src/main/cpp is taken as it is. When a
 * project holds both source folders, `preferred` decides.
 */
export async function resolveRobotFolder(picked: string, lister: FolderLister, preferred: Lang): Promise<RobotFolder> {
  const root = picked.replace(/[\\/]+$/, "") || picked;
  const inside = CODE_FOLDER.exec(root);
  if (inside) return { project: { path: "", codeDir: root, lang: inside[1] as Lang } };
  const entries = new Set(await lister.list(root, PROJECT_DEPTH + 1));
  const gradle = new Set<string>(), python = new Set<string>();
  for (const entry of entries) {
    const build = GRADLE.exec(entry), robot = PYTHON.exec(entry);
    if (build) gradle.add(build[1] ?? "");
    else if (robot) python.add(robot[1] ?? "");
  }
  const found: RobotProject[] = [];
  const gradleFound = new Set<string>();
  for (const path of gradle) {
    if (levels(path) > PROJECT_DEPTH) continue;
    const folder = join(root, ...path.split("/"));
    const below = path ? new Set(await lister.list(folder, 3)) : entries;
    const java = below.has("src/main/java/"), cpp = below.has("src/main/cpp/");
    if (!java && !cpp) continue;
    const lang: Lang = java && cpp ? (preferred === "cpp" ? "cpp" : "java") : java ? "java" : "cpp";
    found.push({ path, codeDir: join(folder, "src", "main", lang), lang });
    gradleFound.add(path);
  }
  for (const path of python) {
    if (levels(path) > PROJECT_DEPTH || gradleFound.has(path)) continue;
    found.push({ path, codeDir: join(root, ...path.split("/")), lang: "python" });
  }
  const outer = found.filter((project) => !found.some((other) => other !== project
    && (other.path === "" ? project.path !== "" : project.path.startsWith(`${other.path}/`))));
  outer.sort((a, b) => a.path.localeCompare(b.path));
  if (outer.length === 1) return { project: outer[0] };
  if (outer.length > 1) return { choices: outer };
  const name = root.split(/[\\/]/).at(-1) || root;
  return { error: `No robot project in ${name}: looked for build.gradle with src/main/java or src/main/cpp, or robot.py, up to two folders down.` };
}
