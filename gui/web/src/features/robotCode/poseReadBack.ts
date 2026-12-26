// What an edit of the poses file outside Tempo changes in Waypoints. The file
// declares one constant per saved pose; a constant edited, renamed, added or
// removed in the file updates, renames, adds or removes its pose, the way the
// autos file's definitions read back into Paths and Autos.
import type { Lang } from "../../planner/types";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { practiceRealm } from "../../workspace/activity";
import { persistChecked } from "../../workspace/persist";
import { useEditorStore } from "../paths/pathEditorStore";
import { poseConstantSpans, type PoseConstant } from "../poses/PoseCodeMode";
import { cppConstant, screamingSnake, uniqueNames } from "../poses/poseConstantNames";
import { usePoseStore, usesOfPose, type NamedPose } from "../poses/poseStore";

/** where the library of saved poses is kept, as the poses store saves it. */
const POSES_KEY = "tempo.poses.v1", POSES_FILE = "tempo-poses-v1.json";

/** Why a poses file edit can't be imported: a conflict when both sides changed (`versions`), or an edit Tempo can't read. */
export class PoseReadBackError extends Error {
  constructor(readonly state: "conflict" | "blocked", message: string, readonly versions = false) { super(message); }
}

/** which waypoint a constant in the file stands for. */
export interface PoseLink { id: string; name: string }

export interface PosePlan {
  /** poses the file changed, as the file leaves them, by id; added poses carry ids not in the library yet. */
  poses: NamedPose[];
  /** poses the file no longer declares. */
  removed: string[];
  /** the constants the plan imports. */
  imported: string[];
  /** the constants whose import dropped a change Tempo made, because the file's version wins. */
  overrode: string[];
  /** whether Tempo changed a pose the plan leaves as it is, so the next write still changes the file. */
  tempoChanged: boolean;
  /** which pose each constant the file declares stands for once the plan applies, where that is known. */
  links: PoseLink[];
}

/** a constant's values agree with another's to the precision the file is written at. */
export function same(a: PoseConstant | undefined, b: PoseConstant | undefined): boolean {
  if (!a || !b) return a === b;
  if (a.kind !== b.kind || Math.abs(a.x - b.x) > 5e-4 || Math.abs(a.y - b.y) > 5e-4) return false;
  // a heading written in degrees with three decimals reads back within 1e-5 rad of the radians.
  return a.kind === "landmark" || b.kind === "landmark" || Math.abs(a.headingRad - b.headingRad) < 1e-4;
}

/**
 * The file without its constant declarations, the modifiers before them, its
 * imports and whitespace: what an import requires unchanged. The imports
 * follow the constants, since a landmark brings the Translation2d import.
 */
function skeleton(source: string, spans: readonly { start: number; end: number }[], lang: Lang): string {
  let text = source;
  for (const span of [...spans].sort((a, b) => b.start - a.start)) {
    const line = text.lastIndexOf("\n", span.start - 1) + 1;
    const start = /^[\t ]*(?:(?:public|private|protected)\s+)*$/.test(text.slice(line, span.start)) ? line : span.start;
    text = text.slice(0, start) + text.slice(span.end);
  }
  text = lang === "java" ? text.replace(/^\s*import\s[^;]*;/gm, "")
    : lang === "python" ? text.replace(/^(?:from|import)\s[^\n]*/gm, "") : text.replace(/^\s*#\s*include[^\n]*/gm, "");
  return text.replace(/\s+/g, "");
}

/**
 * A library name whose constant is `constant`: `HUB_SHOT` -> `Hub shot`,
 * `kHubShot` -> `Hub shot`. Null when no name gives that constant back.
 */
export function poseNameOf(constant: string, lang: Lang): string | null {
  const words = lang === "cpp" ? constant.replace(/^k(?=[A-Z0-9])/, "").replace(/([a-z0-9])([A-Z])/g, "$1 $2").split(/\s+/)
    : constant.split("_");
  const parts = words.filter(Boolean).map((word, index) => index === 0 ? word[0].toUpperCase() + word.slice(1).toLowerCase() : word.toLowerCase());
  const make = lang === "cpp" ? cppConstant : screamingSnake;
  for (const name of [parts.join(" "), constant]) if (name && make(name) === constant) return name;
  return null;
}

const values = (constant: PoseConstant) => constant.kind === "landmark"
  ? { kind: "landmark" as const, x: constant.x, y: constant.y }
  : { kind: "waypoint" as const, x: constant.x, y: constant.y, headingRad: constant.headingRad };

function readSpans(text: string, lang: Lang, file: string) {
  try { return poseConstantSpans(text, lang); }
  catch (error) { throw new PoseReadBackError("blocked", `${file}: ${error instanceof Error ? error.message : String(error)}`); }
}

/**
 * Decides what an edit of the poses file changes. `written` is what Tempo
 * wrote there, `generated` what the library generates now, and `poses` the
 * library in the order constants are named. A constant changes its pose only
 * when Tempo has not changed that pose since the file became Tempo's;
 * otherwise both changed and the edit is a conflict, unless `fileWins`. A
 * removed constant whose pose a path still uses is a conflict too.
 *
 * `links` is which pose each written constant was written for, as the record
 * of the write keeps it. Constants are named from the library as it is now, so
 * a name alone does not say which pose a written constant was: a rename in
 * Tempo hands a numbered name to another pose, and a copy can sit where a
 * moved pose was written. A constant the record does not name is matched by
 * its values where one pose fits, and refused where two do.
 */
export function planPoseReadBack(written: string, source: string, file: string, lang: Lang, generated: string,
  poses: readonly NamedPose[], paths: Readonly<Record<string, PathProject>>, fileWins: boolean, newId: (name: string) => string,
  links?: readonly PoseLink[]): PosePlan {
  const thenSpans = readSpans(written, lang, file), fileSpans = readSpans(source, lang, file);
  if (skeleton(written, thenSpans, lang) !== skeleton(source, fileSpans, lang)) {
    throw new PoseReadBackError("blocked", `Only the poses in ${file} can be edited outside Tempo.`);
  }
  const byName = (spans: readonly { constant: PoseConstant }[]) => new Map(spans.map((span) => [span.constant.name, span.constant]));
  const then = byName(thenSpans), edited = byName(fileSpans), now = byName(readSpans(generated, lang, file));
  const names = uniqueNames(poses, lang === "cpp" ? cppConstant : screamingSnake);
  const poseOf = new Map(poses.map((pose) => [names.get(pose.id)!, pose]));
  const plan: PosePlan = { poses: [], removed: [], imported: [], overrode: [], tempoChanged: false, links: [] };
  const linked = new Map((links ?? []).map((link) => [link.name, link.id]));
  const byId = new Map(poses.map((pose) => [pose.id, pose]));
  /**
   * Whether Tempo changed the pose written as `name`. For a pose the record names, that is the pose's own
   * constant now: gone, under another name, or with other values. Another pose under the written name
   * with the written values says nothing about it. With no record of the pose, the name is compared.
   */
  const tempoChanged = (name: string) => {
    if (!linked.has(name)) return !same(then.get(name), now.get(name));
    const current = names.get(linked.get(name)!);
    return current !== name || !same(then.get(name), now.get(current));
  };
  const take = (name: string, message: string) => {
    if (!tempoChanged(name)) return;
    if (!fileWins) throw new PoseReadBackError("conflict", `${message} Pick a version, or undo one of the two changes.`, true);
    plan.overrode.push(name);
  };
  const named = (constant: string) => {
    const name = poseNameOf(constant, lang);
    if (name === null) throw new PoseReadBackError("blocked", `${constant} in ${file} isn't a name Tempo writes. Name the waypoint in Waypoints.`);
    return name;
  };
  /** the pose Tempo renamed since writing `name`: the one constant Tempo generates now, under a name not written, with the values written. */
  const renamedInTempo = (name: string) => {
    const matches = [...now.keys()].filter((next) => !then.has(next) && same(then.get(name), now.get(next)));
    return matches.length === 1 ? poseOf.get(matches[0]) : undefined;
  };
  /**
   * The pose Tempo wrote as `name`: the one the record names, which may be gone since. With no record
   * of it, the pose under the name while that pose still has the values written; else the pose Tempo
   * renamed since. A pose written under another name that took this one is not it, and where both the
   * pose under the name and a renamed one fit, nothing says which it was.
   */
  const writtenPose = (name: string) => {
    if (linked.has(name)) return byId.get(linked.get(name)!);
    const holder = poseOf.get(name);
    if (holder && !tempoChanged(name)) return holder;
    const renamedPose = renamedInTempo(name);
    const took = [...then].some(([other, constant]) => other !== name && same(constant, now.get(name)) && !same(constant, now.get(other)));
    if (!holder || took) return renamedPose;
    if (renamedPose) throw new PoseReadBackError("conflict",
      `${name} was changed in ${file}, and Waypoints now has two waypoints it could be. Change it in Waypoints, or undo the edit in the file.`);
    return holder;
  };
  // poses that share a name are written HUB, HUB_2, ... in name order (HUB_2, HUB_2_2 for a name ending in
  // a number), so a rename or removal in Tempo hands those numbered names to other poses. Two of them
  // written with the same values leave nothing in the file that says which pose a constant was.
  const family = (name: string) => name.replace(/(?:_\d+)+$/, "");
  const ambiguous = (name: string) => !linked.has(name) && [...then].some(([other, constant]) => other !== name
    && family(other) === family(name) && same(constant, then.get(name)));
  // without the pose, the file's version could only add a second one beside a waypoint Tempo renamed and moved.
  const missing = (name: string) => new PoseReadBackError("conflict",
    `${name} was changed in ${file} but renamed or removed in Waypoints. Change it in Waypoints, or undo the edit in the file.`);
  const added = [...edited.keys()].filter((name) => !then.has(name));
  const gone = [...then.keys()].filter((name) => !edited.has(name));
  // a constant removed and one added with the same values are one rename.
  const renamed = new Map<string, string>();
  for (const previous of gone) {
    const matches = added.filter((name) => ![...renamed.values()].includes(name) && same(then.get(previous), edited.get(name)));
    if (matches.length === 1) renamed.set(previous, matches[0]);
  }
  /** the pose each constant the plan changes or adds stands for. */
  const stands = new Map<string, string>();
  for (const [name, constant] of edited) {
    if (!then.has(name) || same(then.get(name), constant)) continue;
    take(name, `${name} changed in both Tempo and ${file}.`);
    if (ambiguous(name)) throw missing(name);
    const pose = writtenPose(name);
    if (!pose) throw missing(name);
    if (pose && pose.kind !== constant.kind) {
      throw new PoseReadBackError("blocked", `${name} changed between a waypoint and a landmark in ${file}. Change its kind in Waypoints.`);
    }
    plan.poses.push(pose ? { ...pose, ...values(constant) } as NamedPose
      : { id: newId(name), name: named(name), createdAt: 0, updatedAt: 0, ...values(constant) } as NamedPose);
    plan.imported.push(name);
    stands.set(name, plan.poses.at(-1)!.id);
  }
  for (const [previous, next] of renamed) {
    take(previous, `${previous} was renamed in ${file} but changed in Tempo.`);
    if (ambiguous(previous)) throw missing(previous);
    const pose = writtenPose(previous);
    if (!pose) throw missing(previous);
    const holder = poseOf.get(next);
    if (holder && holder !== pose) throw new PoseReadBackError("conflict", `${next} in ${file} has the name of a waypoint added in Tempo. Rename one of them to continue.`);
    const constant = edited.get(next)!;
    plan.poses.push(pose ? { ...pose, ...values(constant), name: named(next) } as NamedPose
      : { id: newId(next), name: named(next), createdAt: 0, updatedAt: 0, ...values(constant) } as NamedPose);
    plan.imported.push(next);
    stands.set(next, plan.poses.at(-1)!.id);
  }
  for (const name of gone.filter((entry) => !renamed.has(entry))) {
    take(name, `${name} was removed from ${file} but changed in Tempo.`);
    if (ambiguous(name)) throw missing(name);
    const pose = writtenPose(name);
    if (!pose) throw missing(name);
    const uses = usesOfPose(paths as Record<string, PathProject>, pose.id);
    if (uses.length) {
      throw new PoseReadBackError("conflict", `${name} was removed from ${file} but ${uses.map((use) => use.name).join(" and ")} still ${uses.length === 1 ? "uses" : "use"} it. Remove it from the path or restore the constant to continue.`);
    }
    plan.removed.push(pose.id);
    plan.imported.push(name);
  }
  const renamedTo = new Set(renamed.values());
  const taken = new Set([...poseOf.keys()].filter((name) => !gone.includes(name)));
  for (const name of added.filter((entry) => !renamedTo.has(entry))) {
    if (taken.has(name)) throw new PoseReadBackError("conflict", `${name} in ${file} has the name of a waypoint added in Tempo. Rename one of them to continue.`);
    plan.poses.push({ id: newId(name), name: named(name), createdAt: 0, updatedAt: 0, ...values(edited.get(name)!) } as NamedPose);
    plan.imported.push(name);
    stands.set(name, plan.poses.at(-1)!.id);
  }
  // a constant the plan leaves alone keeps the pose the record names; one the record does not name is
  // the pose under its name while that pose has the values written and no other was written alike.
  for (const name of edited.keys()) {
    const id = stands.get(name) ?? linked.get(name)
      ?? (then.has(name) && !tempoChanged(name) && !ambiguous(name) ? poseOf.get(name)?.id : undefined);
    if (id !== undefined) plan.links.push({ id, name });
  }
  const left = (name: string) => !plan.imported.includes(name) && !renamed.has(name);
  plan.tempoChanged = [...then.keys()].some((name) => left(name) && tempoChanged(name))
    || [...now.keys()].some((name) => !then.has(name));
  return plan;
}

/**
 * Replaces the library with `next` in one checked save, then moves the path
 * waypoints linked to each moved pose and unlinks those of a removed one.
 * Nothing changes when the save fails, or when `ready` turns false while it
 * runs, which returns false. Practice keeps its library in memory.
 */
export async function savePoses(next: Record<string, NamedPose>, ready: () => boolean): Promise<boolean> {
  const before = usePoseStore.getState().poses;
  if (!practiceRealm()) {
    await persistChecked(POSES_KEY, POSES_FILE, next);
    if (!ready()) {
      await persistChecked(POSES_KEY, POSES_FILE, usePoseStore.getState().poses);
      return false;
    }
  }
  usePoseStore.setState({ poses: next });
  for (const [id, pose] of Object.entries(next)) {
    const then = before[id];
    if (!then || then.x === pose.x && then.y === pose.y && then.headingRad === pose.headingRad) continue;
    const moved = pose.kind === "landmark" ? { id, x: pose.x, y: pose.y } : pose;
    useProjectStore.getState().applyPose(moved);
    useEditorStore.getState().applyPose(moved);
  }
  for (const id of Object.keys(before)) {
    if (next[id]) continue;
    useProjectStore.getState().clearPose(id);
    useEditorStore.getState().clearPose(id);
  }
  return true;
}
