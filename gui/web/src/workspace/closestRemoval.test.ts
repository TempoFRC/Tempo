// a saved project with closest spot items loads without them: closest spot
// steps leave its autos wherever they sat, a waypoint whose leg ended at the
// closest spot keeps its own pose and heading, and spot sets leave the
// bindings. The stores and the saved files hold the project without them,
// and one notice names each auto, path and spot set they were taken from.
import { beforeEach, describe, expect, it } from "vitest";
import { migrateAuto, migratePath, storedAutos, useProjectStore, type PathProject } from "./projectStore";
import { buildWorkspace, parseWorkspace } from "./workspace";
import { hydrateBindings } from "./hydrateBindings";
import { BINDINGS_STORAGE_KEY, useBindingsStore } from "../features/bindings/bindingsStore";
import { migrateWorkspaceBindings } from "../features/bindings/migration";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { closestRemovalNotice, dismissClosestRemovals, hydrateClosestRemovals, noteClosestRemoval, useClosestRemovalStore, withoutClosestSpots } from "./closestRemoval";

const removals = () => useClosestRemovalStore.getState().removals;
const notice = () => closestRemovalNotice(removals());

/** an auto as a build with closest spot steps saved it: one at the top, one in a group, one on each side of a Check. */
const savedAuto = () => ({
  id: "two-piece", name: "Two Piece", createdAt: 1, updatedAt: 2, semanticRevision: 3, startPose: null, resetOdometry: true,
  root: { kind: "group", id: "root", type: "sequence", children: [
    { kind: "composer", id: "d1", composerId: "score-left" },
    { kind: "closest", id: "c1", spots: [{ x: 3, y: 2, headingRad: 0 }, { x: 3, y: 6, headingRad: 0 }],
      commands: [{ id: "r1", leg: "spot", phase: "during", commandId: "intake" }] },
    { kind: "group", id: "g", type: "parallel", children: [
      { kind: "closest", id: "c2", spots: [], spotSetId: "shots" },
      { kind: "command", id: "k1", commandId: "intake" },
    ] },
    { kind: "check", id: "check", condition: { kind: "sensor", sensorId: "full" },
      yes: { kind: "closest", id: "c3", spots: [], spotSetCode: "kShots", spotSetFrame: "field" },
      no: { kind: "closest", id: "c4", spots: [{ x: 1, y: 1, headingRad: 0 }] } },
  ] },
});

/** a path as a build with closest spot legs saved it: waypoint 2's leg ended at the closest of three spots. */
const savedPath = (): PathProject => ({
  id: "score-left", name: "Score Left", createdAt: 1, updatedAt: 2, thumb: null,
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [
    { id: "w0", x: 1, y: 1, heading: { fixedRad: 0 } },
    { id: "w1", x: 4, y: 4, heading: "any" },
    { id: "w2", x: 6, y: 2, heading: { facePoint: { x: 8, y: 4 } }, spotHeadingRad: 0.9,
      spots: [{ x: 6, y: 6, headingRad: 1.5 }, { x: 7, y: 4, headingRad: 0 }] } as PathProject["waypoints"][number],
  ],
});

/** bindings as a build with spot sets saved them. */
const savedBindings = () => ({
  version: 1, commands: [], sensors: [],
  spotSets: [
    { id: "shots", label: "Shooting spots", codeRefs: { java: "shootingSpots", python: "shooting_spots", cpp: "shootingSpots" },
      frame: "blue", previewPoses: [{ x: 3, y: 2, headingRad: 0 }], previewSource: "code" },
    { id: "feeder", label: " ", codeRefs: { java: "feederSpots()", python: "", cpp: "" }, frame: "field", previewPoses: [], previewSource: "typed" },
  ],
});

beforeEach(() => {
  localStorage.clear();
  dismissClosestRemovals();
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
});

describe("an auto saved with closest spot steps", () => {
  it("loads without them, wherever they sat, and keeps every other step", () => {
    const loaded = migrateAuto(savedAuto());
    expect(loaded.root.children).toEqual([
      { kind: "composer", id: "d1", composerId: "score-left" },
      { kind: "group", id: "g", type: "parallel", children: [{ kind: "command", id: "k1", commandId: "intake" }] },
      { kind: "check", id: "check", condition: { kind: "sensor", sensorId: "full" }, yes: null, no: null },
    ]);
    expect(JSON.stringify(storedAutos({ [loaded.id]: loaded }))).not.toMatch(/closest|spot/i);
    expect(removals()).toEqual([{ kind: "auto", id: "two-piece", name: "Two Piece", steps: 4 }]);
    expect(notice()).toBe("Closest spot was removed from Tempo. This project's closest spot items were taken out: auto \"Two Piece\": 4 closest spot steps.");
  });

  it("names one step in the singular", () => {
    const saved = savedAuto();
    saved.root.children = saved.root.children.slice(0, 2);
    migrateAuto(saved);
    expect(notice()).toBe("Closest spot was removed from Tempo. This project's closest spot items were taken out: auto \"Two Piece\": 1 closest spot step.");
  });
});

describe("an Until the leader finishes group a closest spot step led", () => {
  const ledByClosest = () => ({
    ...savedAuto(),
    root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "group", id: "until", type: "deadline", children: [
        { kind: "closest", id: "c1", spots: [{ x: 3, y: 2, headingRad: 0 }, { x: 3, y: 6, headingRad: 0 }] },
        { kind: "composer", id: "d1", composerId: "score-left" },
        { kind: "command", id: "k1", commandId: "intake" },
      ] },
    ] },
  });

  it("loads with its next step leading, and the notice says the group now ends with that step", () => {
    const loaded = migrateAuto(ledByClosest());
    expect(loaded.root.children).toEqual([{ kind: "group", id: "until", type: "deadline", children: [
      { kind: "composer", id: "d1", composerId: "score-left" },
      { kind: "command", id: "k1", commandId: "intake" },
    ] }]);
    expect(removals()).toEqual([{ kind: "auto", id: "two-piece", name: "Two Piece", steps: 1,
      leaders: [{ kind: "composer", ref: "score-left" }] }]);
    expect(notice()).toBe("Closest spot was removed from Tempo. This project's closest spot items were taken out: "
      + "auto \"Two Piece\": 1 closest spot step; a group led by a closest spot step now ends when a path drive finishes.");
    expect(closestRemovalNotice(removals(), (leader) => `Drive ${leader.ref}`)).toContain(
      "a group led by a closest spot step now ends when Drive score-left finishes.");
  });

  it("is not listed when a closest spot step was one of its other steps", () => {
    const saved = ledByClosest();
    const [closest, drive, command] = saved.root.children[0].children;
    saved.root.children[0].children = [drive, closest, command];
    migrateAuto(saved);
    expect(removals()).toEqual([{ kind: "auto", id: "two-piece", name: "Two Piece", steps: 1 }]);
  });
});

describe("the notice", () => {
  /** a reload: the store starts empty and reads what was saved. */
  const reload = async () => {
    useClosestRemovalStore.setState({ removals: [] });
    await hydrateClosestRemovals();
  };

  it("is saved, so a reload before it is dismissed still shows it", async () => {
    migrateAuto(savedAuto());
    migratePath(savedPath());
    const shown = notice();
    await reload();
    expect(notice()).toBe(shown);
  });

  it("stays gone after a reload once it is dismissed", async () => {
    migrateAuto(savedAuto());
    dismissClosestRemovals();
    await reload();
    expect(removals()).toEqual([]);
  });

  it("keeps a saved entry ahead of this run's, and this run's entry for the same item replaces it", async () => {
    noteClosestRemoval({ kind: "spotSet", id: "shots", name: "Shooting spots" });
    noteClosestRemoval({ kind: "auto", id: "a", name: "Two Piece", steps: 1 });
    useClosestRemovalStore.setState({ removals: [{ kind: "auto", id: "a", name: "Two Piece", steps: 2 }] });
    await hydrateClosestRemovals();
    expect(removals()).toEqual([
      { kind: "spotSet", id: "shots", name: "Shooting spots" },
      { kind: "auto", id: "a", name: "Two Piece", steps: 2 },
    ]);
  });

  it("drops a saved entry it cannot read", async () => {
    localStorage.setItem("tempo.closestRemovals.v1", JSON.stringify([
      { kind: "auto", id: "a", name: "Two Piece", steps: 0 },
      { kind: "orbit", id: "x", name: "X" },
      { kind: "path", id: "p", name: "Score Left", waypoints: [2] },
    ]));
    await hydrateClosestRemovals();
    expect(removals()).toEqual([{ kind: "path", id: "p", name: "Score Left", waypoints: [2] }]);
  });
});

describe("a path saved with a waypoint that ends at the closest spot", () => {
  it("loads with that waypoint at its own pose and heading, the first spot, and its other spots gone", () => {
    const loaded = migratePath(savedPath());
    expect(loaded.waypoints[2]).toEqual({ id: "w2", x: 6, y: 2, heading: { facePoint: { x: 8, y: 4 } } });
    expect(loaded.waypoints.slice(0, 2)).toEqual(savedPath().waypoints.slice(0, 2));
    expect(notice()).toBe("Closest spot was removed from Tempo. This project's closest spot items were taken out: path \"Score Left\": waypoint 2 now ends at its own pose.");
  });

  it("drops an empty list of other spots, which ended the leg at the waypoint already, without a notice", () => {
    const path = savedPath();
    path.waypoints[2] = { ...path.waypoints[2], spots: [] } as PathProject["waypoints"][number];
    expect(migratePath(path).waypoints[2]).toEqual({ id: "w2", x: 6, y: 2, heading: { facePoint: { x: 8, y: 4 } } });
    expect(removals()).toEqual([]);
  });

  it("names every waypoint that ended at the closest spot", () => {
    const path = savedPath();
    path.waypoints[1] = { ...path.waypoints[1], spots: [{ x: 5, y: 5, headingRad: 0 }] } as PathProject["waypoints"][number];
    migratePath(path);
    expect(notice()).toBe("Closest spot was removed from Tempo. This project's closest spot items were taken out: path \"Score Left\": waypoints 1 and 2 now end at their own poses.");
    expect(withoutClosestSpots({ x: 1, y: 1, spots: "unreadable" })).toEqual({ waypoint: { x: 1, y: 1 }, ended: true });
  });
});

describe("bindings saved with spot sets", () => {
  it("load without them and are written again, naming each set by its label, or its id when the label is blank", () => {
    const migrated = migrateWorkspaceBindings(savedBindings(), DEFAULT_ROBOT);
    expect(migrated).toEqual({ bindings: { version: 1, commands: [], sensors: [] }, changed: true });
    expect(notice()).toBe("Closest spot was removed from Tempo. This project's closest spot items were taken out: spot set \"Shooting spots\"; spot set \"feeder\".");
  });

  it("hydrate without them and save the file without them", async () => {
    localStorage.setItem(BINDINGS_STORAGE_KEY, JSON.stringify(savedBindings()));
    await hydrateBindings();
    expect(useBindingsStore.getState().bindings).toEqual({ version: 1, commands: [], sensors: [] });
    expect(JSON.parse(localStorage.getItem(BINDINGS_STORAGE_KEY)!)).toEqual({ version: 1, commands: [], sensors: [] });
    expect(removals().map((removal) => removal.kind)).toEqual(["spotSet", "spotSet"]);
  });
});

describe("a saved project with every kind of closest spot item", () => {
  it("hydrates without them, writes its files again, and lists them once: the next load finds nothing to take out", async () => {
    localStorage.setItem("tempo.paths.v2", JSON.stringify({ "score-left": savedPath() }));
    localStorage.setItem("tempo.autos.v2", JSON.stringify({ "two-piece": savedAuto() }));
    localStorage.setItem(BINDINGS_STORAGE_KEY, JSON.stringify(savedBindings()));
    await useProjectStore.getState().hydrate();
    await hydrateBindings();
    expect(notice()).toBe("Closest spot was removed from Tempo. This project's closest spot items were taken out: "
      + "auto \"Two Piece\": 4 closest spot steps; path \"Score Left\": waypoint 2 now ends at its own pose; "
      + "spot set \"Shooting spots\"; spot set \"feeder\".");
    const state = useProjectStore.getState();
    expect(state.paths["score-left"].waypoints[2]).not.toHaveProperty("spots");
    expect(state.autos["two-piece"].root.children).toHaveLength(3);
    for (const key of ["tempo.paths.v2", "tempo.autos.v2", BINDINGS_STORAGE_KEY]) {
      expect(localStorage.getItem(key), key).not.toMatch(/closest|spotSet|"spots"|spotHeadingRad/);
    }
    dismissClosestRemovals();
    useProjectStore.setState(useProjectStore.getInitialState(), true);
    await useProjectStore.getState().hydrate();
    await hydrateBindings();
    expect(removals()).toEqual([]);
  });

  it("imports from a workspace file without them and names each one", () => {
    const raw = { ...buildWorkspace(0), paths: { "score-left": savedPath() }, autos: { "two-piece": savedAuto() }, bindings: savedBindings() };
    const parsed = parseWorkspace(JSON.stringify(raw));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    expect(JSON.stringify({ paths: parsed.bundle.paths, autos: parsed.bundle.autos, bindings: parsed.bundle.bindings }))
      .not.toMatch(/closest|spotSet|"spots"|spotHeadingRad/);
    expect(parsed.bundle.paths["score-left"].waypoints[2]).toMatchObject({ x: 6, y: 2, heading: { facePoint: { x: 8, y: 4 } } });
    expect(notice()).toBe("Closest spot was removed from Tempo. This project's closest spot items were taken out: "
      + "auto \"Two Piece\": 4 closest spot steps; path \"Score Left\": waypoint 2 now ends at its own pose; "
      + "spot set \"Shooting spots\"; spot set \"feeder\".");
  });

  it("lists nothing from a workspace file that is refused", () => {
    const raw = { ...buildWorkspace(0), paths: { "score-left": savedPath() }, autos: { "two-piece": savedAuto() }, packs: { bad: { id: "other" } } };
    const parsed = parseWorkspace(JSON.stringify(raw));
    // the packs load after the paths and autos, so those were read before the file was refused.
    expect(parsed.ok ? "" : parsed.error).toMatch(/Pack registry key 'bad'/);
    expect(removals()).toEqual([]);
  });
});

describe("a saved project without closest spot items", () => {
  it("loads unchanged and shows no notice", async () => {
    const path: PathProject = { ...savedPath(), waypoints: savedPath().waypoints.map(({ id, x, y, heading }) => ({ id, x, y, heading })) };
    expect(migratePath(path)).toBe(path);
    const auto = { ...savedAuto(), root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "d1", composerId: "score-left" },
      { kind: "check", id: "check", condition: { kind: "sensor", sensorId: "full" }, yes: { kind: "command", id: "y", commandId: "intake" }, no: null },
    ] } };
    expect(migrateAuto(auto).root).toEqual(auto.root);
    localStorage.setItem(BINDINGS_STORAGE_KEY, JSON.stringify({ version: 1, commands: [], sensors: [] }));
    await hydrateBindings();
    const raw = { ...buildWorkspace(0), paths: { [path.id]: path }, autos: { [auto.id]: auto } };
    expect(parseWorkspace(JSON.stringify(raw)).ok).toBe(true);
    expect(removals()).toEqual([]);
    expect(notice()).toBeNull();
  });
});
