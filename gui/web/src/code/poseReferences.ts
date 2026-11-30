// how an auto's code names a saved waypoint: the constant the waypoints'
// file declares for it, as `FieldPoses.DEPOT_RUN` in Java, `DEPOT_RUN` in
// Python and `FieldPoses::kDepotRun` in C++ for a file named FieldPoses, with
// the line that brings the constants into the file the autos are written
// to. While the waypoints have no file, code names none of them and writes
// each pose out.
import type { Lang } from "../planner/types";
import { cppConstant, screamingSnake, uniqueNames } from "../features/poses/poseConstantNames";
import { destinationPoses, sortedPoses, usePoseStore, type NamedPose, type WaypointPose } from "../features/poses/poseStore";
import type { CodeDestinations } from "../features/robotCode/destinations";
import { includePath, placement, type Placement } from "../features/robotCode/where";
import { useSettingsStore } from "../features/settings/settingsStore";

/** the saved waypoints code can name, and where each language's poses file declares them. */
export interface PoseLibrary {
  /** every saved entry in the library's order, which decides the suffix of a repeated constant name. */
  readonly poses: readonly NamedPose[];
  /** each language's homes; where absent, the waypoints have no file and code names none of them. */
  readonly destinations?: Partial<Record<Lang, CodeDestinations>>;
}

/** the library and destinations the workspace holds. */
export function workspacePoseLibrary(): PoseLibrary {
  return { poses: sortedPoses(usePoseStore.getState().poses), destinations: useSettingsStore.getState().robotCode };
}

/**
 * the class or namespace the waypoints of `lang` are declared in, as code
 * outside it names it: the one a whole file is named for, or the class a
 * team file declares around the waypoints block, which the block's home
 * stores. Null while they have no file.
 */
function posesScope(library: PoseLibrary, lang: Lang): { name: string; packageName: string; path: string; at: Placement } | null {
  const at = placement("poses", lang, library.destinations?.[lang]);
  if (!at) return null;
  if (!at.connected) return { name: at.className!, packageName: at.packageName ?? "", path: at.path, at };
  const holder = at.holder;
  return { name: holder?.classes.join(lang === "cpp" ? "::" : ".") ?? at.className ?? "", packageName: holder?.scope.join(".") ?? "", path: at.path, at };
}

function constantNames(library: PoseLibrary, lang: Lang): Map<string, string> {
  return uniqueNames(library.poses, lang === "cpp" ? cppConstant : screamingSnake);
}

/**
 * what code in `lang` writes for the saved waypoint `poseId`: its constant,
 * under the waypoints' class in Java and under their namespace or class in
 * C++. Null for an entry the library lacks, for a landmark, which is no
 * destination, and while the waypoints have no file.
 */
export function poseReference(library: PoseLibrary, poseId: string, lang: Lang): string | null {
  const pose = library.poses.find((entry) => entry.id === poseId);
  const constant = pose?.kind === "waypoint" ? constantNames(library, lang).get(poseId) : undefined;
  if (!constant) return null;
  const scope = posesScope(library, lang);
  if (!scope) return null;
  if (lang === "python") return constant;
  return lang === "java" ? `${scope.name}.${constant}`
    : `${[scope.packageName.replaceAll(".", "::"), scope.name].filter(Boolean).join("::")}::${constant}`;
}

/**
 * the line that brings the constants `references` name into the autos file
 * of `lang`, or null where it needs none: a Java import when the poses class
 * is in another package than the autos, a Python import of the constants
 * themselves, and the C++ include of the poses header, which names a header
 * beside the sources by its path from the autos file's folder.
 */
export function poseImport(library: PoseLibrary, references: readonly string[], lang: Lang): string | null {
  if (references.length === 0) return null;
  const scope = posesScope(library, lang);
  const autos = placement("autos", lang, library.destinations?.[lang]);
  // autos in the waypoints' own file name the constants with nothing brought in.
  if (!scope || autos && autos.path === scope.path && !autos.beside === !scope.at.beside) return null;
  if (lang === "java") {
    // a team file's package is not known here, and an import of a class in the file's own package is allowed.
    return scope.packageName && scope.packageName !== (autos?.packageName ?? "") ? `import ${scope.packageName}.${scope.name.split(".")[0]};` : null;
  }
  if (lang === "python") {
    const module = scope.path.replace(/\.py$/, "").replaceAll("/", ".");
    return `from ${module} import ${[...new Set(references)].sort().join(", ")}`;
  }
  return `#include "${includePath(scope.at, autos ?? undefined)}"`;
}

/**
 * the saved waypoint the name `written` is in code of `lang`: its constant
 * alone, or under the poses class or namespace, with or without the package
 * before it. Undefined for any other name and for a landmark's constant.
 */
export function poseNamed(library: PoseLibrary, written: string, lang: Lang): WaypointPose | undefined {
  const parts = written.split(lang === "cpp" ? "::" : ".");
  const constant = parts.pop()!;
  const scope = posesScope(library, lang);
  if (!scope || parts.length > 0 && parts[parts.length - 1] !== scope.name.split(lang === "cpp" ? "::" : ".").at(-1)) return undefined;
  const names = constantNames(library, lang);
  return destinationPoses(library.poses).find((pose) => names.get(pose.id) === constant);
}
