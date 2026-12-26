import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { planPoseReadBack, poseNameOf, PoseReadBackError } from "./poseReadBack";
import { checkReadBack, readBackPosesFile, takeFileVersion, useReadBackStore } from "./readBack";
import { writeCodeFileNow } from "./codeProject";
import { undoImport } from "./codeImports";
import { undoableImport, useImportStore } from "./importEvents";
import { useCodeActivity } from "./codeActivity";
import { workspaceRobotFiles } from "./workspaceFiles";
import { placement } from "./where";
import { trackingKey, writtenFile } from "./writtenFiles";
import { poseConstants } from "../poses/PoseCodeMode";
import { sortedPoses, usePoseStore, type NamedPose } from "../poses/poseStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { setWorkspaceActivity } from "../../workspace/activity";
import { DEPOT_RUN } from "../../code/testFixtures";

const HUB: NamedPose = { id: "hub", name: "Hub shot", kind: "waypoint", x: 3, y: 4, headingRad: 0.5, createdAt: 1, updatedAt: 1 };
const DEPOT: NamedPose = { id: "depot", name: "Depot", kind: "landmark", x: 1, y: 2, createdAt: 2, updatedAt: 2 };
const LIBRARY = [DEPOT, HUB];
/** The class a whole waypoints file declares. */
const FILE = { className: "FieldPoses" };

describe.each(["java", "python", "cpp"] as const)("%s poses file read-back plan", (lang) => {
  const written = poseConstants(LIBRARY, lang, "2026", FILE);
  const hub = lang === "cpp" ? "kHubShot" : "HUB_SHOT";
  const ids = (name: string) => `source-${name}`;
  const plan = (source: string, options: { generated?: string; poses?: NamedPose[]; paths?: Record<string, PathProject>; fileWins?: boolean } = {}) =>
    planPoseReadBack(written, source, "FieldPoses", lang, options.generated ?? written, options.poses ?? LIBRARY, options.paths ?? {}, options.fileWins ?? false, ids);
  const moved = (text: string) => text.replace(lang === "cpp" ? "meter_t{3}" : "(3, 4", lang === "cpp" ? "meter_t{3.5}" : "(3.5, 4");

  it("takes a moved constant into its pose", () => {
    expect(moved(written)).not.toBe(written);
    const result = plan(moved(written));
    expect(result.poses).toEqual([{ ...HUB, x: 3.5 }]);
    expect(result.imported).toEqual([hub]);
    expect(result.overrode).toEqual([]);
  });

  it("reports both sides changing a pose as a conflict with versions, and takes the file's with fileWins", () => {
    const generated = poseConstants([DEPOT, { ...HUB, y: 6 }], lang, "2026", FILE);
    const poses = [DEPOT, { ...HUB, y: 6 }];
    expect(() => plan(moved(written), { generated, poses })).toThrow(expect.objectContaining({ state: "conflict", versions: true }));
    const result = plan(moved(written), { generated, poses, fileWins: true });
    expect(result.poses).toEqual([{ ...HUB, x: 3.5, y: 4 }]);
    expect(result.overrode).toEqual([hub]);
  });

  it("adds, removes and renames poses", () => {
    const added = poseConstants([...LIBRARY, { id: "x", name: "Far post", kind: "waypoint", x: 8, y: 1, headingRad: 0, createdAt: 3, updatedAt: 3 }], lang, "2026", FILE);
    const addition = plan(added);
    expect(addition.poses).toMatchObject([{ name: "Far post", kind: "waypoint", x: 8, y: 1 }]);
    expect(addition.poses[0].id).toMatch(/^source-/);
    expect(plan(poseConstants([HUB], lang, "2026", FILE)).removed).toEqual(["depot"]);
    const renamed = plan(written.replace(hub, lang === "cpp" ? "kTowerShot" : "TOWER_SHOT"));
    expect(renamed.poses).toEqual([{ ...HUB, name: "Tower shot" }]);
  });

  it("asks instead of moving another pose when Tempo renamed one of two poses written alike", () => {
    const first: NamedPose = { ...HUB, id: "hub-a", name: "Hub" };
    const second: NamedPose = { ...HUB, id: "hub-b", name: "Hub", createdAt: 3, updatedAt: 3 };
    const twins = poseConstants([first, second], lang, "2026", FILE);
    const poses = [{ ...first, name: "Tower" }, second];
    const generated = poseConstants(poses, lang, "2026", FILE);
    const edited = twins.replace(lang === "cpp" ? "meter_t{3}" : "(3, 4", lang === "cpp" ? "meter_t{3.5}" : "(3.5, 4");
    expect(edited).not.toBe(twins);
    expect(() => planPoseReadBack(twins, edited, "FieldPoses", lang, generated, poses, {}, false, ids))
      .toThrow(expect.objectContaining({ state: "conflict" }));
    expect(() => planPoseReadBack(twins, edited, "FieldPoses", lang, generated, poses, {}, true, ids))
      .toThrow(expect.objectContaining({ state: "conflict" }));
    // twins named with a number take numbered names of their own.
    const numbered = [{ ...first, name: "Hub 2" }, { ...second, name: "Hub 2" }];
    const numberedTwins = poseConstants(numbered, lang, "2026", FILE);
    const renamed = [{ ...numbered[0], name: "Hub 2!" }, numbered[1]];
    const numberedEdit = numberedTwins.replace(lang === "cpp" ? "meter_t{3}" : "(3, 4", lang === "cpp" ? "meter_t{3.5}" : "(3.5, 4");
    expect(() => planPoseReadBack(numberedTwins, numberedEdit, "FieldPoses", lang, poseConstants(renamed, lang, "2026", FILE), renamed, {}, true, ids))
      .toThrow(expect.objectContaining({ state: "conflict" }));
    // a rename that keeps the constant's spelling still reorders the twins.
    const reordered = [{ ...first, name: "Hub!" }, second];
    expect(() => planPoseReadBack(twins, edited, "FieldPoses", lang, poseConstants(reordered, lang, "2026", FILE), reordered, {}, true, ids))
      .toThrow(expect.objectContaining({ state: "conflict" }));
  });

  it("takes an edit of one of two differently named poses written alike when Tempo renamed a third", () => {
    const alpha: NamedPose = { ...HUB, id: "alpha", name: "Alpha" };
    const bravo: NamedPose = { ...HUB, id: "bravo", name: "Bravo", createdAt: 3, updatedAt: 3 };
    const library = [alpha, bravo, DEPOT];
    const before = poseConstants(library, lang, "2026", FILE);
    const poses = [alpha, bravo, { ...DEPOT, name: "Depot two" }];
    const edited = before.replace(lang === "cpp" ? "meter_t{3}" : "(3, 4", lang === "cpp" ? "meter_t{3.5}" : "(3.5, 4");
    expect(edited).not.toBe(before);
    const result = planPoseReadBack(before, edited, "FieldPoses", lang, poseConstants(poses, lang, "2026", FILE), poses, {}, false, ids);
    expect(result.poses).toEqual([{ ...alpha, x: 3.5 }]);
  });

  it("refuses to remove a pose a path still uses", () => {
    const path = { ...structuredClone(DEPOT_RUN), name: "Depot Run" };
    path.waypoints[0] = { ...path.waypoints[0], poseId: "hub" };
    expect(() => plan(poseConstants([DEPOT], lang, "2026", FILE), { paths: { [path.id]: path } }))
      .toThrow(/still uses it/);
  });

  it("updates the pose Tempo renamed when the file's edit of its old constant wins", () => {
    const poses = [DEPOT, { ...HUB, name: "Tower shot" }];
    const generated = poseConstants(poses, lang, "2026", FILE);
    expect(() => plan(moved(written), { generated, poses })).toThrow(expect.objectContaining({ versions: true }));
    expect(plan(moved(written), { generated, poses, fileWins: true }).poses).toEqual([{ ...HUB, name: "Tower shot", x: 3.5 }]);
  });

  it("asks instead of adding a second pose when Tempo renamed and moved the one the file edited", () => {
    const poses = [DEPOT, { ...HUB, name: "Tower shot", y: 7 }];
    expect(() => plan(moved(written), { generated: poseConstants(poses, lang, "2026", FILE), poses, fileWins: true }))
      .toThrow(/renamed or removed in Waypoints/);
  });

  it("finds the pose Tempo renamed when the file renames or removes its old constant", () => {
    const poses = [DEPOT, { ...HUB, name: "Tower shot" }];
    const generated = poseConstants(poses, lang, "2026", FILE);
    const far = lang === "cpp" ? "kFarShot" : "FAR_SHOT";
    expect(plan(written.replace(hub, far), { generated, poses, fileWins: true }).poses).toEqual([{ ...HUB, name: "Far shot" }]);
    expect(plan(poseConstants([DEPOT], lang, "2026", FILE), { generated, poses, fileWins: true }).removed).toEqual(["hub"]);
  });

  it("keeps a file's change on the pose it was written for when another pose of that name took its constant", () => {
    const first: NamedPose = { ...HUB, id: "hub-a", name: "Hub" };
    const second: NamedPose = { ...HUB, id: "hub-b", name: "Hub", x: 6, y: 5, createdAt: 3, updatedAt: 3 };
    const before = poseConstants([first, second], lang, "2026", FILE);
    const [one, two] = lang === "cpp" ? ["kHub", "kHub_2"] : ["HUB", "HUB_2"];
    expect(before).toContain(two);
    // renaming the first in Tempo hands its constant to the second.
    const poses = [second, { ...first, name: "Tower" }];
    const generated = poseConstants(poses, lang, "2026", FILE);
    expect(generated).not.toContain(two);
    const read = (source: string, fileWins: boolean, library = poses) =>
      planPoseReadBack(before, source, "FieldPoses", lang, poseConstants(library, lang, "2026", FILE), library, {}, fileWins, ids);
    const edited = moved(before);
    expect(edited).not.toBe(before);
    expect(() => read(edited, false)).toThrow(expect.objectContaining({ state: "conflict", versions: true }));
    expect(read(edited, true).poses).toEqual([{ ...first, name: "Tower", x: 3.5 }]);
    const far = lang === "cpp" ? "kFarShot" : "FAR_SHOT";
    expect(read(before.replace(new RegExp(`\\b${one}\\b`), far), true).poses).toEqual([{ ...first, name: "Far shot" }]);
    const without = before.split("\n").filter((line) => !new RegExp(`\\b${one}\\b`).test(line)).join("\n");
    expect(without).toContain(two);
    expect(read(without, true).removed).toEqual(["hub-a"]);
    // with the first removed in Tempo, the constant's pose is gone and the second is not moved in its place.
    expect(() => read(edited, true, [second])).toThrow(/renamed or removed in Waypoints/);
  });

  it("takes a file's change into the pose the record says the constant was written for", () => {
    // a copy of the pose sits where the pose was written, and the pose itself was moved in Tempo.
    const copy: NamedPose = { ...HUB, id: "copy", name: "Hub shot copy", createdAt: 3, updatedAt: 3 };
    const poses = [DEPOT, { ...HUB, x: 6, y: 6 }, copy];
    const generated = poseConstants(poses, lang, "2026", FILE);
    const links = [{ id: "depot", name: lang === "cpp" ? "kDepot" : "DEPOT" }, { id: "hub", name: hub }];
    const read = (source: string, recorded?: typeof links) =>
      planPoseReadBack(written, source, "FieldPoses", lang, generated, poses, {}, true, ids, recorded);
    expect(read(moved(written), links).poses).toEqual([{ ...HUB, x: 3.5, y: 4 }]);
    const far = lang === "cpp" ? "kFarShot" : "FAR_SHOT";
    expect(read(written.replace(hub, far), links).poses).toEqual([{ ...HUB, name: "Far shot" }]);
    expect(read(poseConstants([DEPOT], lang, "2026", FILE), links).removed).toEqual(["hub"]);
    // the links the plan leaves name the pose under each constant the file declares.
    expect(read(moved(written), links).links).toEqual(links);
    expect(read(written.replace(hub, far), links).links).toEqual([links[0], { id: "hub", name: far }]);
    // a record that names no pose leaves two that fit, and neither is moved.
    expect(() => read(moved(written))).toThrow(expect.objectContaining({ state: "conflict", message: expect.stringContaining("two waypoints it could be") }));
    // a pose the record names that Waypoints no longer has is gone, whatever sits at its values.
    expect(() => planPoseReadBack(written, moved(written), "FieldPoses", lang, poseConstants([DEPOT, copy], lang, "2026", FILE), [DEPOT, copy], {}, true, ids, links))
      .toThrow(/renamed or removed in Waypoints/);
  });

  it("asks when Tempo changed the recorded pose and another pose stands under its name with the written values", () => {
    // the pose written as the constant was renamed and moved in Tempo, and a new pose took its name and place.
    const stand: NamedPose = { ...HUB, id: "stand-in", createdAt: 3, updatedAt: 3 };
    const poses = [DEPOT, stand, { ...HUB, name: "Moved", x: 6, y: 6 }];
    const generated = poseConstants(poses, lang, "2026", FILE);
    expect(generated).toContain(hub);
    const links = [{ id: "depot", name: lang === "cpp" ? "kDepot" : "DEPOT" }, { id: "hub", name: hub }];
    const read = (source: string, fileWins: boolean) =>
      planPoseReadBack(written, source, "FieldPoses", lang, generated, poses, {}, fileWins, ids, links);
    const far = lang === "cpp" ? "kFarShot" : "FAR_SHOT";
    const edits = { edited: moved(written), renamed: written.replace(hub, far), removed: poseConstants([DEPOT], lang, "2026", FILE) };
    for (const source of Object.values(edits)) {
      expect(() => read(source, false)).toThrow(expect.objectContaining({ state: "conflict", versions: true }));
    }
    // the file's version, once chosen, goes to the recorded pose and drops Tempo's change of it.
    expect(read(edits.edited, true)).toMatchObject({ poses: [{ ...HUB, name: "Moved", x: 3.5, y: 4 }], overrode: [hub] });
    expect(read(edits.renamed, true)).toMatchObject({ poses: [{ ...HUB, name: "Far shot" }], overrode: [hub] });
    expect(read(edits.removed, true)).toMatchObject({ removed: ["hub"], overrode: [hub] });
    // an edit of another constant leaves it as a change the next write still makes.
    const depot = lang === "cpp" ? "meter_t{1}" : "(1, 2";
    expect(written).toContain(depot);
    expect(read(written.replace(depot, lang === "cpp" ? "meter_t{1.5}" : "(1.5, 2"), false)).toMatchObject({ poses: [{ ...DEPOT, x: 1.5 }], tempoChanged: true });
  });

  it("tells two poses written alike apart by the record", () => {
    const first: NamedPose = { ...HUB, id: "hub-a", name: "Hub" };
    const second: NamedPose = { ...HUB, id: "hub-b", name: "Hub", createdAt: 3, updatedAt: 3 };
    const twins = poseConstants([first, second], lang, "2026", FILE);
    const [one, two] = lang === "cpp" ? ["kHub", "kHub_2"] : ["HUB", "HUB_2"];
    const poses = [second, { ...first, name: "Tower" }];
    const edited = moved(twins);
    expect(edited).not.toBe(twins);
    const plan = planPoseReadBack(twins, edited, "FieldPoses", lang, poseConstants(poses, lang, "2026", FILE), poses, {}, true, ids,
      [{ id: "hub-a", name: one }, { id: "hub-b", name: two }]);
    expect(plan.poses).toEqual([{ ...first, name: "Tower", x: 3.5 }]);
  });

  it("stops at edits outside the constants", () => {
    const comment = lang === "python" ? "\n# team note\n" : "\n// team note\n";
    expect(() => plan(written + comment)).toThrow(expect.objectContaining({ state: "blocked" }));
    expect(() => plan(written + comment)).toThrow(PoseReadBackError);
  });
});

it("stops at a C++ waypoint whose rotation was taken out", () => {
  const written = poseConstants(LIBRARY, "cpp", "2026", FILE);
  const edited = written.replace(/, units::radian_t\{0\.5\}/, "");
  expect(edited).not.toBe(written);
  expect(() => planPoseReadBack(written, edited, "FieldPoses.h", "cpp", written, LIBRARY, {}, false, (name) => name))
    .toThrow(expect.objectContaining({ state: "blocked" }));
});

it("names a pose so its constant comes back unchanged", () => {
  expect(poseNameOf("HUB_SHOT", "java")).toBe("Hub shot");
  expect(poseNameOf("kHubShot", "cpp")).toBe("Hub shot");
  expect(poseNameOf("S_1ST", "python")).toBe("S 1st");
});

describe("poses file read-back on disk", () => {
  const disk = new Map<string, string>();
  const bridge = vi.fn(async (command: string, args: Record<string, string>) => {
    if (command === "list_code_files") return [...disk.keys()];
    if (command === "read_code_file") {
      if (!disk.has(args.path)) throw new Error("missing");
      return disk.get(args.path);
    }
    if (command === "create_code_file" || command === "write_code_file") {
      if (command === "write_code_file") expect(disk.get(args.path)).toBe(args.expectedContents);
      disk.set(args.path, args.contents);
      return { changed: true, backupPath: null };
    }
    return undefined;
  });
  const posesPath = () => placement("poses", "java", useSettingsStore.getState().robotCode.java)!.path;
  const write = () => writeCodeFileNow(workspaceRobotFiles().files.find((file) => file.id === "poses")!);

  beforeEach(async () => {
    localStorage.clear(); disk.clear();
    vi.stubGlobal("__TAURI__", { core: { invoke: bridge } });
    setWorkspaceActivity("workspace");
    useSettingsStore.setState({ ...useSettingsStore.getInitialState(), codebaseDir: "/robot" }, true);
    useProjectStore.setState({ paths: {}, autos: {} });
    usePoseStore.setState({ poses: { hub: structuredClone(HUB), depot: structuredClone(DEPOT) } });
    useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {}, notices: [] });
    useReadBackStore.setState({ status: {}, removed: null });
    useImportStore.setState({ events: {}, toast: null, toastResult: null, askAgain: {} });
    useCodeActivity.setState({ entries: [] });
    await write();
  });
  afterEach(() => { vi.unstubAllGlobals(); });

  it("imports a moved waypoint into Waypoints, and Undo puts it back for the next write", async () => {
    disk.set(posesPath(), disk.get(posesPath())!.replace("new Pose2d(3, 4", "new Pose2d(3.25, 4"));
    const status = await readBackPosesFile();
    expect(status).toMatchObject({ state: "imported", message: "Imported 1 edit from FieldPoses.java." });
    expect(usePoseStore.getState().poses.hub.x).toBe(3.25);
    const id = (status as { importId: number }).importId;
    expect(undoableImport(id)).toMatchObject({ names: ["Hub shot"] });
    expect(await readBackPosesFile()).toBeNull();

    await undoImport(id);
    expect(usePoseStore.getState().poses.hub.x).toBe(3);
    await write();
    expect(disk.get(posesPath())).toContain("new Pose2d(3, 4");
  });

  it("asks when Waypoints changed the same pose, and takes the file's version on request", async () => {
    usePoseStore.getState().updatePose("hub", { y: 6 });
    disk.set(posesPath(), disk.get(posesPath())!.replace("new Pose2d(3, 4", "new Pose2d(3.25, 4"));
    await checkReadBack(["poses"]);
    expect(useReadBackStore.getState().status.poses).toMatchObject({ state: "conflict", versions: true });
    await takeFileVersion("poses");
    expect(usePoseStore.getState().poses.hub).toMatchObject({ x: 3.25, y: 4 });
    const id = useReadBackStore.getState().status.poses!.importId!;
    // a write after the import leaves the file as it is; Undo still shows the conflict again.
    await write();
    await undoImport(id);
    expect(usePoseStore.getState().poses.hub).toMatchObject({ x: 3, y: 6 });
    expect(useReadBackStore.getState().status.poses).toMatchObject({ state: "conflict", versions: true });
  });

  it("moves the waypoint a constant was written for when the file's version is taken after a rename in Waypoints", async () => {
    const first: NamedPose = { id: "first", name: "Hub", kind: "waypoint", x: 1, y: 2, headingRad: 0, createdAt: 1, updatedAt: 1 };
    const second: NamedPose = { id: "second", name: "Hub", kind: "waypoint", x: 4, y: 5, headingRad: 0, createdAt: 2, updatedAt: 2 };
    usePoseStore.setState({ poses: { first, second } });
    const route = structuredClone(DEPOT_RUN);
    route.waypoints[0] = { ...route.waypoints[0], x: second.x, y: second.y, poseId: second.id };
    useProjectStore.setState({ paths: { [route.id]: route } });
    await write();
    expect(disk.get(posesPath())).toContain("HUB_2");
    usePoseStore.getState().renamePose("first", "Tower");
    disk.set(posesPath(), disk.get(posesPath())!.replace("new Pose2d(1, 2", "new Pose2d(1.5, 2"));
    await checkReadBack(["poses"]);
    expect(useReadBackStore.getState().status.poses).toMatchObject({ state: "conflict", versions: true });
    await takeFileVersion("poses");
    const poses = usePoseStore.getState().poses;
    expect([poses.first, poses.second].map((pose) => [pose.name, pose.x])).toEqual([["Tower", 1.5], ["Hub", 4]]);
    expect(useProjectStore.getState().paths[route.id].waypoints[0].x).toBe(4);
  });

  it("records which waypoint each constant was written for, and follows a rename in the file", async () => {
    const record = () => writtenFile(trackingKey("/robot", "java", posesPath()), "poses");
    expect(record()?.poseLinks).toEqual([{ id: "depot", name: "DEPOT" }, { id: "hub", name: "HUB_SHOT" }]);
    disk.set(posesPath(), disk.get(posesPath())!.replace("HUB_SHOT", "FAR_SHOT"));
    expect(await readBackPosesFile()).toMatchObject({ state: "imported" });
    expect(usePoseStore.getState().poses.hub.name).toBe("Far shot");
    expect(record()?.poseLinks).toEqual([{ id: "depot", name: "DEPOT" }, { id: "hub", name: "FAR_SHOT" }]);
  });

  it("moves the waypoint a constant was written for when a copy of it sits where it was written", async () => {
    const copy: NamedPose = { ...structuredClone(HUB), id: "copy", name: "Hub shot copy", createdAt: 3, updatedAt: 3 };
    const route = structuredClone(DEPOT_RUN);
    route.waypoints[0] = { ...route.waypoints[0], x: copy.x, y: copy.y, poseId: copy.id };
    useProjectStore.setState({ paths: { [route.id]: route } });
    // the waypoint is duplicated and the original moved in Waypoints before the next write.
    usePoseStore.setState({ poses: { ...usePoseStore.getState().poses, copy } });
    usePoseStore.getState().updatePose("hub", { x: 6, y: 6 });
    disk.set(posesPath(), disk.get(posesPath())!.replace("new Pose2d(3, 4", "new Pose2d(3.25, 4"));
    await checkReadBack(["poses"]);
    expect(useReadBackStore.getState().status.poses).toMatchObject({ state: "conflict", versions: true });
    await takeFileVersion("poses");
    const poses = usePoseStore.getState().poses;
    expect([poses.hub, poses.copy].map((pose) => [pose.name, pose.x, pose.y])).toEqual([["Hub shot", 3.25, 4], ["Hub shot copy", 3, 4]]);
    expect(useProjectStore.getState().paths[route.id].waypoints[0].x).toBe(3);
  });

  it("asks before a file edit replaces a waypoint Tempo renamed and moved, though another now has its name and place", async () => {
    usePoseStore.getState().renamePose("hub", "Moved");
    usePoseStore.getState().updatePose("hub", { x: 6, y: 6 });
    const stand: NamedPose = { ...structuredClone(HUB), id: "stand-in", createdAt: 3, updatedAt: 3 };
    usePoseStore.setState({ poses: { ...usePoseStore.getState().poses, [stand.id]: stand } });
    disk.set(posesPath(), disk.get(posesPath())!.replace("new Pose2d(3, 4", "new Pose2d(3.5, 4"));
    await checkReadBack(["poses"]);
    expect(useReadBackStore.getState().status.poses).toMatchObject({ state: "conflict", versions: true });
    const poses = usePoseStore.getState().poses;
    expect([poses.hub, poses[stand.id]].map((pose) => [pose.name, pose.x, pose.y])).toEqual([["Moved", 6, 6], ["Hub shot", 3, 4]]);
  });

  it("adds a constant written in the file as a new pose, which Undo removes", async () => {
    const text = disk.get(posesPath())!;
    disk.set(posesPath(), text.replace(/}\n$/, "    public static final Pose2d FAR_POST = new Pose2d(8, 1, Rotation2d.fromRadians(0));\n}\n"));
    const status = await readBackPosesFile();
    expect(status, JSON.stringify(status)).toMatchObject({ state: "imported" });
    const added = sortedPoses(usePoseStore.getState().poses).find((pose) => pose.name === "Far post");
    expect(added).toMatchObject({ kind: "waypoint", x: 8, y: 1 });
    await undoImport((status as { importId: number }).importId);
    expect(Object.values(usePoseStore.getState().poses).map((pose) => pose.name).sort()).toEqual(["Depot", "Hub shot"]);
  });
});
