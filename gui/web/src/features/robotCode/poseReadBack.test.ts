import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { planPoseReadBack, poseNameOf, PoseReadBackError } from "./poseReadBack";
import { checkReadBack, readBackPosesFile, takeFileVersion, useReadBackStore } from "./readBack";
import { writeCodeFileNow } from "./codeProject";
import { undoImport } from "./codeImports";
import { undoableImport, useImportStore } from "./importEvents";
import { useCodeActivity } from "./codeActivity";
import { workspaceRobotFiles } from "./workspaceFiles";
import { placement } from "./where";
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
