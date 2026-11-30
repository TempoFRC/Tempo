// the constant names saved poses take in generated code, the Waypoints page's
// Code view writes: `FieldPoses.DEPOT_RUN` in Java, `DEPOT_RUN` in Python and
// `FieldPoses::kDepotRun` in C++, unique in the order the library lists them.
import type { NamedPose } from "./poseStore";
import type { Lang } from "../../planner/types";

/** `Depot run` -> `kDepotRun`, the C++ constant convention. */
export function cppConstant(name: string): string {
  const words = name.replace(/[^A-Za-z0-9]+/g, " ").trim().split(/\s+/).filter(Boolean);
  const pascal = words.map((w) => w[0].toUpperCase() + w.slice(1)).join("");
  return `k${/^[0-9]/.test(pascal) ? `P${pascal}` : pascal || "Pose"}`;
}

/** `Depot run` -> `DEPOT_RUN`, the Java and Python constant convention. */
export function screamingSnake(name: string): string {
  const cleaned = name
    .replace(/([a-z0-9])([A-Z])/g, "$1_$2")
    .replace(/[^A-Za-z0-9]+/g, "_")
    .replace(/^_+|_+$/g, "")
    .toUpperCase();
  const candidate = cleaned.length === 0 ? "STATE" : cleaned;
  return /^[0-9]/.test(candidate) ? `S_${candidate}` : candidate;
}

/** constant names that stay unique when two poses reduce to one identifier. */
export function uniqueNames(poses: readonly NamedPose[], make: (name: string) => string): Map<string, string> {
  const taken = new Set<string>();
  const out = new Map<string, string>();
  for (const pose of poses) {
    let candidate = make(pose.name), n = 2;
    while (taken.has(candidate)) candidate = `${make(pose.name)}_${n++}`;
    taken.add(candidate); out.set(pose.id, candidate);
  }
  return out;
}

/**
 * each saved pose by the constant code names it with in `lang`. `poses` is
 * in the library's order, which decides a suffix on a repeated name.
 */
export function poseConstantNames(poses: readonly NamedPose[], lang: Lang): Map<string, NamedPose> {
  const names = uniqueNames(poses, lang === "cpp" ? cppConstant : screamingSnake);
  const byName = new Map<string, NamedPose>();
  for (const pose of poses) {
    const name = names.get(pose.id)!;
    byName.set(name, pose);
  }
  return byName;
}
