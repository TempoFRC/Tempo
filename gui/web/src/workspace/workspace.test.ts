import { quantizeDocument } from "../units/documentPrecision";
import { describe, it, expect, beforeEach, afterEach, vi } from "vitest";
import { useProjectStore, type PathProject, type AutoProject } from "./projectStore";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { DEFAULT_ACTIVE_PACK_ID, usePackStore, packDocFromGamePack } from "../features/packs/packStore";
import { PRESET_DOCS } from "../features/packs/presets";
import { serializeWorkspace, parseWorkspace, applyWorkspace, buildWorkspace, recoverWorkspaceImport, WORKSPACE_JOURNAL_KEY } from "./workspace";
import { footprintConfigCode, robotConfigCode } from "../features/robot/code/robotCodegen";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { hydrateBindings } from "./hydrateBindings";
import { save } from "./persist";
import { parsePackToml } from "../features/packs/toml/parseToml";
import { useSettingsStore } from "../features/settings/settingsStore";
import { defaultPathLimits } from "../features/robot/defaultLimits";
import { deriveConstraints } from "../features/robot/deriveConstraints";
import { resolvedPathLimits } from "../features/paths/pathLimits";

const path = (id: string, name: string): PathProject => ({
  id, name, createdAt: 0, updatedAt: 0, waypoints: [{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 2, y: 2, heading: { fixedRad: 0 } }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1, thumb: null,
});

it("persists custom and named zones and rejects malformed zone settings before applying a workspace", () => {
  const route = { ...path("zones", "Zones"), avoidZones: [{ kind: "circle" as const, cx: 4, cy: 3, r: 1 }, { kind: "zone" as const, id: "bumpRight" }],
    enableZones: ["left"], disableZones: ["right"] };
  route.waypoints[1].keepIn = { kind: "rect", minX: 0, minY: 0, maxX: 8, maxY: 8 };
  useProjectStore.setState({ paths: { zones: route } });
  const parsed = parseWorkspace(serializeWorkspace(123));
  expect(parsed.ok).toBe(true);
  if (parsed.ok) expect(parsed.bundle.paths.zones).toEqual(route);
  for (const extra of [{ avoidZones: ["bad"] }, { avoidZones: [{ kind: "circle", cx: null, cy: 2, r: 1 }] },
    ...["", "   ", 42, null, "x".repeat(4097)].map((id) => ({ avoidZones: [{ kind: "zone", id }] })),
    { enableZones: [42] }, { disableZones: Array(65).fill("right") }]) {
    expect(parseWorkspace(JSON.stringify({ ...buildWorkspace(0), paths: { zones: { ...route, ...extra } } })).ok).toBe(false);
    expect(useProjectStore.getState().paths.zones).toEqual(route);
  }
});
it("keeps the sensor a leg ends on and loads a file whose sensor id is not text without it", () => {
  const route = path("sensing", "Sensing");
  route.waypoints[1].untilSensor = "sensor-full";
  useProjectStore.setState({ paths: { sensing: route } });
  const parsed = parseWorkspace(serializeWorkspace(123));
  expect(parsed.ok).toBe(true);
  if (parsed.ok) expect(parsed.bundle.paths.sensing.waypoints[1].untilSensor).toBe("sensor-full");
  for (const untilSensor of [42, {}, "", "   ", "x".repeat(4097)]) {
    const waypoints = [route.waypoints[0], { ...route.waypoints[1], untilSensor }];
    const loaded = parseWorkspace(JSON.stringify({ ...buildWorkspace(0), paths: { sensing: { ...route, waypoints } } }));
    expect(loaded.ok, JSON.stringify(untilSensor)).toBe(true);
    if (loaded.ok) {
      expect(loaded.bundle.paths.sensing.waypoints[1]).not.toHaveProperty("untilSensor");
      expect(loaded.bundle.paths.sensing.waypoints[1].x).toBe(route.waypoints[1].x);
    }
  }
  const padded = [route.waypoints[0], { ...route.waypoints[1], untilSensor: " sensor-full " }];
  const trimmed = parseWorkspace(JSON.stringify({ ...buildWorkspace(0), paths: { sensing: { ...route, waypoints: padded } } }));
  expect(trimmed.ok && trimmed.bundle.paths.sensing.waypoints[1].untilSensor).toBe("sensor-full");
});
it("keeps a typed End when that is a name or a method's name(), and rejects any other expression", () => {
  const route = path("typed", "Typed");
  for (const until of ["atSpeed", "atSpeed()", "a".repeat(129), `${"a".repeat(129)}()`]) {
    const waypoints = [route.waypoints[0], { ...route.waypoints[1], until }];
    const loaded = parseWorkspace(JSON.stringify({ ...buildWorkspace(0), paths: { typed: { ...route, waypoints } } }));
    expect(loaded.ok && loaded.bundle.paths.typed.waypoints[1].until).toBe(until);
  }
  for (const until of ["robot.ready()", "ready(1)", "not ready", 4]) {
    const waypoints = [route.waypoints[0], { ...route.waypoints[1], until }];
    expect(parseWorkspace(JSON.stringify({ ...buildWorkspace(0), paths: { typed: { ...route, waypoints } } })).ok).toBe(false);
  }
});
const auto = (id: string, name: string, pathId: string): AutoProject => ({
  id, name, createdAt: 0, updatedAt: 0,
  root: { kind: "group", id: `r-${id}`, type: "sequence", children: [{ kind: "composer", id: `n-${id}`, composerId: pathId }] },
  startPose: null, resetOdometry: true,
});

/** a state-machine document as older builds stored it; the editor does not load these. */
const legacyFsm = () => ({
  id: "fsm-legacy",
  name: "Legacy",
  createdAt: 1,
  updatedAt: 2,
  origin: "blue",
  startIn: "Missing start",
  states: [
    {
      id: "state-a",
      name: "Collect",
      pathId: "path-a",
      command: "intake",
      transitions: [
        { id: "transition-a", target: "Missing target", condition: "pieceSeen" },
      ],
    },
  ],
  robotBindings: {
    java: { drive: "javaDrive", scheduler: "javaScheduler" },
    python: { drive: "python_drive" },
    cpp: { requirements: ["drive"] },
  },
});

beforeEach(() => {
  vi.restoreAllMocks();
  localStorage.clear();
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  usePackStore.setState({ packs: {}, activePackId: null });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
});

afterEach(() => { delete (window as unknown as { __TAURI__?: unknown }).__TAURI__; });

describe("workspace game pack selection", () => {
  const packs = Object.fromEntries(PRESET_DOCS.map(doc => [doc.id, doc]));

  it.each([...PRESET_DOCS.map(doc => doc.id), null])("restores %s across import and startup", async activePackId => {
    usePackStore.setState({ packs, activePackId });
    const parsed = parseWorkspace(serializeWorkspace(12));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    expect(parsed.bundle.activePackId).toBe(activePackId);
    usePackStore.setState({ activePackId: PRESET_DOCS.find(doc => doc.id !== activePackId)!.id });
    await applyWorkspace(parsed.bundle);
    expect(usePackStore.getState().activePackId).toBe(activePackId);
    usePackStore.setState(usePackStore.getInitialState(), true);
    await usePackStore.getState().hydrate();
    // startup always makes a pack active, so no selection becomes the default.
    expect(usePackStore.getState().activePackId).toBe(activePackId ?? DEFAULT_ACTIVE_PACK_ID);
  });

  it.each([1, 2])("keeps the current choice only when present in an older version %i file", async version => {
    const activePackId = PRESET_DOCS[0].id;
    usePackStore.setState({ packs, activePackId });
    const older = buildWorkspace(12);
    delete older.activePackId;
    const parsed = parseWorkspace(JSON.stringify({ ...older, version }));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    await applyWorkspace(parsed.bundle);
    expect(usePackStore.getState().activePackId).toBe(activePackId);
    await applyWorkspace({ ...parsed.bundle, packs: {} });
    expect(usePackStore.getState().activePackId).toBeNull();
  });

  it("rejects a missing or malformed selection before replacing any data", async () => {
    const old = useProjectStore.getState();
    const registry = usePackStore.getState();
    for (const activePackId of ["missing", "constructor", " ", "x".repeat(4097), 10, {}]) {
      const candidate = { ...buildWorkspace(1), packs, activePackId };
      expect(parseWorkspace(JSON.stringify(candidate))).toMatchObject({ ok: false, error: expect.stringMatching(/active game pack/i) });
      await expect(applyWorkspace(candidate as ReturnType<typeof buildWorkspace>)).rejects.toThrow(/active game pack/i);
      expect(useProjectStore.getState()).toBe(old);
      expect(usePackStore.getState()).toBe(registry);
      expect(localStorage.length).toBe(0);
    }
  });

  it("does not replay a journal under a different field", async () => {
    const bundle = { ...buildWorkspace(12), packs, activePackId: PRESET_DOCS[0].id };
    localStorage.setItem(WORKSPACE_JOURNAL_KEY, JSON.stringify({ version: 1, bundle, activePackId: null }));
    await expect(recoverWorkspaceImport()).rejects.toThrow();
    expect(localStorage.getItem(WORKSPACE_JOURNAL_KEY)).not.toBeNull();
    expect(localStorage.length).toBe(1);
  });
});

describe("default path limits in workspace files", () => {
  it("preserves path, leg and zone angular limits including explicit zero resets", () => {
    const route = { ...path("angular", "Angular"), maxOmega: 2, maxAlpha: 4,
      constraintZones: [{ id: "z", name: "Z", startT: 0, endT: 1, maxAngVel: 1, maxAngAccel: 3 }] };
    route.waypoints[1] = { ...route.waypoints[1], maxAngVel: 0, maxAngAccel: 2 };
    useProjectStore.setState({ paths: { angular: route } });
    const parsed = parseWorkspace(serializeWorkspace(0));
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(parsed.bundle.paths.angular).toEqual(route);
  });
  it("restores independent sources and inherited path limits without changing UI preferences", async () => {
    const defaults = { maxV: 2.5, maxA: 3, maxC: 6, autoPathLimits: { maxV: false, maxA: true, maxC: false } };
    useSettingsStore.setState(defaults);
    useProjectStore.setState({ paths: { route: { ...path("route", "Route"), robotLimits: true } } });
    const bundle = buildWorkspace(0);
    expect(bundle.pathLimits).toEqual(defaults);
    useSettingsStore.setState(useSettingsStore.getInitialState(), true);
    useSettingsStore.getState().update({ team: "3847", units: "m", codebaseDir: "robot/src" });
    const parsed = parseWorkspace(JSON.stringify(bundle));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    await applyWorkspace(parsed.bundle);
    expect(useSettingsStore.getState()).toMatchObject({ ...defaults, team: "3847", units: "m", codebaseDir: "robot/src" });
    expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!)).toMatchObject({ ...defaults, team: "3847", units: "m", codebaseDir: "robot/src" });
    expect(resolvedPathLimits(useProjectStore.getState().paths.route)).toEqual(quantizeDocument({
      maxV: 2.5, maxA: deriveConstraints(DEFAULT_ROBOT).maxAccelerationMps2, maxC: 6,
    }));
    await useSettingsStore.getState().hydrate();
    expect(buildWorkspace(1).pathLimits).toEqual(defaults);
  });

  it.each([true, false])("imports a legacy cap while preserving existing custom defaults (calculated velocity: %s)", async (calculated) => {
    useSettingsStore.setState({ maxV: 1.5, maxA: 4, maxC: 7,
      autoPathLimits: { maxV: calculated, maxA: false, maxC: true } });
    const legacy = { ...buildWorkspace(0), pathLimits: undefined, robot: { ...DEFAULT_ROBOT, maxV: "3 m/s" } };
    await applyWorkspace(legacy);
    expect(useSettingsStore.getState()).toMatchObject({ maxV: calculated ? 3 : 1.5, maxA: 4,
      autoPathLimits: { maxV: false, maxA: false, maxC: true } });
    expect(defaultPathLimits(useSettingsStore.getState(), useRobotStore.getState().config)).toEqual(quantizeDocument({
      maxV: calculated ? 3 : 1.5, maxA: 4, maxC: deriveConstraints(DEFAULT_ROBOT).maxCentripetalMps2,
    }));
  });

  it("keeps imported calculated velocity independent of the retained legacy cap", async () => {
    const bundle = { ...buildWorkspace(0), robot: { ...DEFAULT_ROBOT, maxV: "1 m/s" } };
    await applyWorkspace(bundle);
    await useSettingsStore.getState().hydrate();
    expect(useSettingsStore.getState().autoPathLimits).toEqual({ maxV: true, maxA: true, maxC: true });
    expect(defaultPathLimits(useSettingsStore.getState(), bundle.robot).maxV).toBeGreaterThan(1);
  });

  it.each([
    { maxV: 0 }, { maxA: -1 }, { maxC: null }, { maxV: "3" },
    { autoPathLimits: true }, { autoPathLimits: { maxV: true, maxA: false } },
    { autoPathLimits: { maxV: "false", maxA: true, maxC: true } },
  ])("rejects malformed path defaults before any store or file changes: %j", async (patch) => {
    const before = buildWorkspace(0);
    const invalid = { ...before, pathLimits: { ...before.pathLimits, ...patch } };
    expect(parseWorkspace(JSON.stringify(invalid)).ok).toBe(false);
    await expect(applyWorkspace(invalid as never)).rejects.toThrow(/path limit/i);
    expect(buildWorkspace(0)).toEqual(before);
    expect(localStorage.length).toBe(0);
  });

  it("recovers interrupted default-limit writes through the workspace journal", async () => {
    useSettingsStore.getState().update({ team: "3847", units: "m" });
    const before = buildWorkspace(0).pathLimits;
    const defaults = { maxV: 2, maxA: 5, maxC: 8, autoPathLimits: { maxV: false, maxA: true, maxC: false } };
    const imported = { ...buildWorkspace(0), pathLimits: defaults };
    const setItem = Storage.prototype.setItem;
    vi.spyOn(Storage.prototype, "setItem").mockImplementation(function (this: Storage, key, value) {
      if (key === "tempo.settings.v2") throw new Error("settings write failed");
      setItem.call(this, key, value);
    });
    await expect(applyWorkspace(imported)).rejects.toThrow("settings write failed");
    expect(buildWorkspace(0).pathLimits).toEqual(before);
    vi.restoreAllMocks();
    await recoverWorkspaceImport();
    expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!)).toMatchObject({ ...defaults, team: "3847", units: "m" });
    await useSettingsStore.getState().hydrate();
    expect(buildWorkspace(1).pathLimits).toEqual(defaults);
  });

  it("preserves stored defaults when replaying a legacy journal before settings hydration", async () => {
    const saved = { team: "3847", maxV: 2, maxA: 4, maxC: 6, autoPathLimits: false };
    localStorage.setItem("tempo.settings.v2", JSON.stringify(saved));
    localStorage.setItem(WORKSPACE_JOURNAL_KEY, JSON.stringify({ version: 1, activePackId: null,
      bundle: { ...buildWorkspace(0), pathLimits: undefined, robot: { ...DEFAULT_ROBOT, maxV: "3 m/s" } },
    }));
    await recoverWorkspaceImport();
    expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!)).toEqual(saved);
    await useRobotStore.getState().hydrate();
    await useSettingsStore.getState().hydrate();
    expect(defaultPathLimits(useSettingsStore.getState(), useRobotStore.getState().config)).toEqual({ maxV: 2, maxA: 4, maxC: 6 });
  });
});

describe("code names in workspace files", () => {
  it("preserves mirrorH in structured pack migration and later workspace exports", async () => {
    const legacy = {
      id: "mirrors", name: "Mirrors", year: 2026, version: 1,
      fieldLen: 16, fieldWid: 8, origin: "alwaysBlue", symmetry: "rotational",
      shapes: [{ id: "left", bucket: "terrain", alliance: "blue", mirrorH: "right",
        geom: { kind: "rect", minM: [4, 5], maxM: [5, 7] } }],
      createdAt: 0, updatedAt: 0,
    };
    const source = { ...buildWorkspace(0), packs: { mirrors: legacy } };
    const parsed = parseWorkspace(JSON.stringify(source));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    expect(parsed.bundle.packs.mirrors.toml).toContain('mirrorH = "right"');
    await applyWorkspace(parsed.bundle);
    const restored = parseWorkspace(serializeWorkspace(0));
    expect(restored.ok).toBe(true);
    if (restored.ok) expect(restored.bundle.packs.mirrors).toEqual(parsed.bundle.packs.mirrors);
    legacy.shapes[0].mirrorH = "";
    expect(parseWorkspace(JSON.stringify(source)).ok).toBe(false);
  });

  it.each(["purePursuit", "regulatedPursuit", "stanley", "adaptive", "decoupled", "governed", "learning", "selfTuning", "advanced"])(
    "retains saved %s settings until explicit conversion", async (follow) => {
      const route = path("route", "Route");
      route.waypoints[1] = { ...route.waypoints[1], follow, followArg: 0.7 };
      useProjectStore.setState({ paths: { route } });
      const parsed = parseWorkspace(serializeWorkspace(123));
      expect(parsed.ok).toBe(true);
      if (!parsed.ok) return;
      await applyWorkspace(parsed.bundle);
      expect(useProjectStore.getState().paths.route.waypoints).toEqual(route.waypoints);
    },
  );

  it("retains exact names for paths and autos across save and import", async () => {
    useProjectStore.setState({ paths: { route: { ...path("route", "Route"), codeName: "My_Path" } },
      autos: { routine: { ...auto("routine", "Routine", "route"), codeName: "My_Auto" } } });
    const parsed = parseWorkspace(serializeWorkspace(123));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    await applyWorkspace(parsed.bundle);
    expect(useProjectStore.getState().paths.route).toMatchObject({ name: "Route", codeName: "My_Path" });
    expect(useProjectStore.getState().autos.routine).toMatchObject({ name: "Routine", codeName: "My_Auto" });
    expect(parseWorkspace(serializeWorkspace(123))).toEqual(parsed);
  });

  it("imports path commands that name a Commands entry whose name holds spaces, as the command picker stores them", async () => {
    useBindingsStore.getState().replaceAll({ version: 1, sensors: [], commands: [{
      id: "intake", label: "Intake Piece", effect: { kind: "none" }, driveOwnership: "none",
      codeRefs: { java: "intakePiece()", python: "intake_piece", cpp: "IntakePiece" },
    }] });
    const route = path("route", "Route");
    route.waypoints[1] = { ...route.waypoints[1], events: [{ id: "grab", name: "Intake Piece", phase: "at", fraction: 0.5 }],
      failCase: { timeoutSec: 2, command: "Intake Piece" }, arriveWith: { command: "Intake Piece" } };
    useProjectStore.setState({ paths: { route } });
    const parsed = parseWorkspace(serializeWorkspace(0));
    if (!parsed.ok) throw new Error(parsed.error);
    useProjectStore.setState({ paths: {} });
    await applyWorkspace(parsed.bundle);
    expect(useProjectStore.getState().paths.route.waypoints[1]).toEqual(route.waypoints[1]);
  });

  it.each(["isReady(); System.exit(0)", "a b", ""])("refuses a command condition whose code is %j, which is not a condition name", (name) => {
    const route = path("route", "Route");
    route.waypoints[1] = { ...route.waypoints[1], events: [{ id: "go", name: "shoot", phase: "at", condition: { kind: "when", name } }] };
    const file = JSON.stringify({ ...buildWorkspace(0), paths: { route } });
    expect(parseWorkspace(file).ok).toBe(name === "");
  });

  it.each((["paths", "autos"] as const).flatMap(section =>
    ["a();", 42, null, false].map(codeName => ({ section, codeName })),
  ))("rejects invalid $section code name $codeName before writing anything", async ({ section, codeName }) => {
    const doc = section === "paths" ? path("route", "Route") : auto("routine", "Routine", "route");
    const before = buildWorkspace(0);
    const invalid = { ...before, [section]: { [doc.id]: { ...doc, codeName } } };
    expect(parseWorkspace(JSON.stringify(invalid)).ok).toBe(false);
    await expect(applyWorkspace(invalid)).rejects.toThrow(/code name/i);
    expect(buildWorkspace(0)).toEqual(before);
    expect(localStorage.length).toBe(0);
  });
});

describe("project folders in workspace files", () => {
  it("round-trips folder membership and empty folders for every collection", async () => {
    useProjectStore.setState({
      paths: { route: { ...path("route", "Route"), folder: "Routes" } },
      autos: { routine: { ...auto("routine", "Routine", "route"), folder: "Routines" } },
      folders: { paths: ["Routes", "Empty paths"], autos: ["Routines", "Empty autos"] },
    });
    const parsed = parseWorkspace(serializeWorkspace(123));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    const folders = structuredClone(useProjectStore.getState().folders);
    useProjectStore.setState({ folders: { paths: ["Old"], autos: ["Old"] } });
    await applyWorkspace(parsed.bundle);
    expect(useProjectStore.getState().folders).toEqual(folders);
    expect(JSON.parse(localStorage.getItem("tempo.folders.v1")!)).toEqual(folders);
    expect(JSON.parse(serializeWorkspace(124)).folders).toEqual(folders);
    expect(useProjectStore.getState().autos.routine.folder).toBe("Routines");
  });

  it("imports older files without a folder registry using their document membership", async () => {
    const older = { ...buildWorkspace(0), folders: undefined,
      paths: { route: { ...path("route", "Route"), folder: "Routes" } },
      autos: { routine: { ...auto("routine", "Routine", "route"), folder: "Routines" } },
    };
    const parsed = parseWorkspace(JSON.stringify(older));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    expect(parsed.bundle.folders).toEqual({ paths: ["Routes"], autos: ["Routines"] });
    await applyWorkspace(parsed.bundle);
    expect(useProjectStore.getState().folders).toEqual(parsed.bundle.folders);
  });

  it("rejects malformed folder metadata before changing live or persisted data", async () => {
    const before = buildWorkspace(0);
    const broken = { ...before, folders: { paths: [], autos: [42] } };
    expect(parseWorkspace(JSON.stringify(broken)).ok).toBe(false);
    await expect(applyWorkspace(broken as never)).rejects.toThrow(/folders/);
    expect(buildWorkspace(0)).toEqual(before);
    expect(localStorage.length).toBe(0);
  });

  it("recovers folder persistence through the workspace import journal", async () => {
    const imported = { ...buildWorkspace(0), folders: { paths: [], autos: ["Empty autos"] } };
    const setItem = Storage.prototype.setItem;
    vi.spyOn(Storage.prototype, "setItem").mockImplementation(function (this: Storage, key, value) {
      if (key === "tempo.folders.v1") throw new Error("folder write failed");
      setItem.call(this, key, value);
    });
    await expect(applyWorkspace(imported)).rejects.toThrow("folder write failed");
    expect(useProjectStore.getState().folders.autos).toEqual([]);
    vi.restoreAllMocks();
    await recoverWorkspaceImport();
    expect(JSON.parse(localStorage.getItem("tempo.folders.v1")!)).toEqual(imported.folders);
    await useProjectStore.getState().hydrate();
    expect(useProjectStore.getState().folders.autos).toEqual(["Empty autos"]);
  });
});

describe("crossing targets in workspace files", () => {
  it.each([false, true])("rejects negative stored crossing amounts before canonicalization (target: %s)", (targeted) => {
    const saved = path("crossing", "Crossing");
    saved.waypoints[1].crossings = [{ terrainId: "bump", allowanceM: -1,
      ...(targeted ? { target: { xM: 4, yM: 2, headingRad: 0, poseId: "center", usePoseHeading: true } } : {}),
    }];
    const parsed = parseWorkspace(JSON.stringify({ ...buildWorkspace(1), paths: { crossing: saved } }));
    expect(parsed.ok).toBe(false);
    if (!parsed.ok) expect(parsed.error).toMatch(/allowanceM.*nonnegative/i);
    expect(saved.waypoints[1].crossings[0].allowanceM).toBe(-1);
  });

  it("rejects automatic crossing amounts without an exact half and leaves live paths untouched", () => {
    const saved = path("crossing", "Crossing");
    saved.waypoints[1].crossings = [{ terrainId: "bump", allowanceM: Number.MIN_VALUE }];
    const unrelated = path("unrelated", "Unrelated");
    useProjectStore.setState({ paths: { unrelated } });
    const parsed = parseWorkspace(JSON.stringify({ ...buildWorkspace(1), paths: { crossing: saved } }));
    expect(parsed.ok).toBe(false);
    if (!parsed.ok) expect(parsed.error).toMatch(/cannot be represented as a crossing depth/i);
    expect(useProjectStore.getState().paths).toEqual({ unrelated });
    expect(saved.waypoints[1].crossings[0].allowanceM).toBe(Number.MIN_VALUE);
  });

  it("keeps representable subnormal automatic amounts and valid targeted metadata", () => {
    const saved = path("crossing", "Crossing");
    saved.waypoints[1].crossings = [
      { terrainId: "bump", allowanceM: Number.MIN_VALUE * 2 },
      { terrainId: "ramp", allowanceM: Number.MIN_VALUE, target: { xM: 6.123456, yM: 2.123456, headingRad: 0.123456, poseId: "center", usePoseHeading: true } },
    ];
    const parsed = parseWorkspace(JSON.stringify({ ...buildWorkspace(1), paths: { crossing: saved } }));
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(parsed.bundle.paths.crossing.waypoints[1].crossings).toEqual(quantizeDocument([
      saved.waypoints[1].crossings[0], { ...saved.waypoints[1].crossings[1], allowanceM: 0 },
    ]));
  });

  it("canonicalizes ignored target depth on import and export without changing automatic crossing amounts", () => {
    const saved = path("crossing", "Crossing");
    saved.waypoints[1].crossings = [
      { terrainId: "bump", allowanceM: 0.123456789 },
      { terrainId: "ramp", allowanceM: 0.0004, target: { xM: 6, yM: 2, headingRad: 0, poseId: "center", usePoseHeading: false } },
    ];
    useProjectStore.setState({ paths: { crossing: saved } });
    const expected = [saved.waypoints[1].crossings[0], { ...saved.waypoints[1].crossings[1], allowanceM: 0 }];
    expect(JSON.parse(serializeWorkspace(1)).paths.crossing.waypoints[1].crossings).toEqual(quantizeDocument(expected));
    const parsed = parseWorkspace(JSON.stringify({ ...buildWorkspace(1), paths: { crossing: saved } }));
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(parsed.bundle.paths.crossing.waypoints[1].crossings).toEqual(quantizeDocument(expected));
    expect(saved.waypoints[1].crossings[1].allowanceM).toBe(0.0004);
  });

  it("round-trips linked positions, heading provenance and explicit zero overrides", () => {
    const saved = path("crossing", "Crossing");
    saved.waypoints[1].crossings = [
      { terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2, poseId: "center" } },
      { terrainId: "ramp", allowanceM: 0, target: { xM: 6, yM: 2, headingRad: 0, poseId: null } },
      { terrainId: "ramp", allowanceM: 0, target: { xM: 6, yM: 2, headingRad: 0.7, poseId: "center", usePoseHeading: true } },
      { terrainId: "ramp", allowanceM: 0, target: { xM: 6, yM: 2, headingRad: 0, poseId: "center", usePoseHeading: false } },
    ];
    useProjectStore.setState({ paths: { crossing: saved } });
    const parsed = parseWorkspace(serializeWorkspace(1));
    expect(parsed.ok).toBe(true);
    if (parsed.ok) expect(parsed.bundle.paths.crossing.waypoints[1].crossings).toEqual(saved.waypoints[1].crossings);
  });

  it.each([null, {}, { xM: 4, yM: null }, { xM: 4, yM: 2, headingRad: "0" }, { xM: 4, yM: 2, poseId: 4 },
    { xM: 4, yM: 2, poseId: "center", headingRad: 0, usePoseHeading: "true" },
    { xM: 4, yM: 2, poseId: "center", usePoseHeading: true },
    { xM: 4, yM: 2, headingRad: 0, usePoseHeading: true },
  ])("rejects malformed crossing target %j", (target) => {
    const saved = path("crossing", "Crossing");
    const malformed = { ...saved, waypoints: [saved.waypoints[0], { ...saved.waypoints[1], crossings: [{ terrainId: "bump", allowanceM: 0, target }] }] };
    const parsed = parseWorkspace(JSON.stringify({ ...buildWorkspace(0), paths: { crossing: malformed } }));
    expect(parsed.ok).toBe(false);
  });
});

describe("region enabled in workspace packs", () => {
  const legacyPack = (enabled: unknown) => ({
    id: "field", name: "Field", year: 2026, version: 1,
    fieldLen: 16, fieldWid: 8, origin: "alwaysBlue", symmetry: "none", createdAt: 0, updatedAt: 0,
    shapes: [{
      id: "keepOut", bucket: "region", alliance: "neutral",
      geom: { kind: "rect", minM: [1, 1], maxM: [2, 2] }, region: { effect: "avoid", enabled },
    }],
  });

  it.each([true, false])("preserves legacy region enabled = %s through import and re-export", async (enabled) => {
    const parsed = parseWorkspace(JSON.stringify({ ...buildWorkspace(0), packs: { field: legacyPack(enabled) } }));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) throw new Error(parsed.error);
    const doc = parsed.bundle.packs.field;
    expect(doc.toml).toContain(`enabled = ${enabled}`);
    expect(parsePackToml(doc.toml).shapes[0].region).toEqual({ effect: "avoid", enabled });

    await applyWorkspace(parsed.bundle);
    const restored = parseWorkspace(serializeWorkspace(1));
    expect(restored.ok).toBe(true);
    if (!restored.ok) throw new Error(restored.error);
    expect(restored.bundle.packs.field.toml).toBe(doc.toml);
    expect(parsePackToml(restored.bundle.packs.field.toml).shapes[0].region?.enabled).toBe(enabled);
  });

  it("preserves authored disabled-region TOML byte for byte", async () => {
    const toml = '[field]\nlengthM = 16\nwidthM = 8\n\n[[regions]]\nid = "keepOut"\nshape = "rectangle"\nminM = [1, 1]\nmaxM = [2, 2]\neffect = "avoid"\nenabled   = false # temporary route option\n';
    const doc = { id: "field", toml, createdAt: 0, updatedAt: 0 };
    const parsed = parseWorkspace(JSON.stringify({ ...buildWorkspace(0), packs: { field: doc } }));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) throw new Error(parsed.error);
    await applyWorkspace(parsed.bundle);
    const restored = parseWorkspace(serializeWorkspace(1));
    expect(restored.ok).toBe(true);
    if (!restored.ok) throw new Error(restored.error);
    expect(restored.bundle.packs.field).toEqual(doc);
    expect(parsePackToml(restored.bundle.packs.field.toml).shapes[0].region?.enabled).toBe(false);
  });

  it.each([{ enabled: "false" }, { enabled: 0 }, { enabled: null }, { enabled: [] }])("rejects invalid legacy region enabled %j without mutation", async ({ enabled }) => {
    const before = buildWorkspace(0);
    const candidate = { ...before, packs: { field: legacyPack(enabled) } };
    const parsed = parseWorkspace(JSON.stringify(candidate));
    expect(parsed.ok).toBe(false);
    if (!parsed.ok) expect(parsed.error).toMatch(/region\.enabled.*boolean/i);
    await expect(applyWorkspace(candidate as never)).rejects.toThrow(/region\.enabled.*boolean/i);
    expect(buildWorkspace(0)).toEqual(before);
    expect(localStorage.length).toBe(0);
  });

  it.each(["obstacle", "terrain"])("rejects legacy region enabled metadata on %s", (bucket) => {
    const pack = legacyPack(false);
    pack.shapes[0].bucket = bucket;
    const parsed = parseWorkspace(JSON.stringify({ ...buildWorkspace(0), packs: { field: pack } }));
    expect(parsed.ok).toBe(false);
    if (!parsed.ok) expect(parsed.error).toMatch(/region\.enabled.*only valid for region shapes/i);
  });
});

describe("workspace bundle", () => {
  it("rejects an oversized poses section before changing live or persisted data", async () => {
    const before = buildWorkspace(0);
    const poses = Object.fromEntries(Array.from({ length: 5000 }, (_, i) =>
      [`p${i}`, { id: `p${i}`, name: `Pose ${i}`, x: 1, y: 2, headingRad: 0, createdAt: 0, updatedAt: 0 }]));
    const oversized = { ...before, poses };
    const parsed = parseWorkspace(JSON.stringify(oversized));
    expect(parsed.ok).toBe(false);
    if (!parsed.ok) expect(parsed.error).toMatch(/Workspace poses/);
    await expect(applyWorkspace(oversized as never)).rejects.toThrow(/Workspace poses/);
    expect(buildWorkspace(0)).toEqual(before);
    expect(localStorage.length).toBe(0);
    const infinite = { ...before, poses: { p: { id: "p", name: "P", x: Infinity, y: 2, headingRad: 0, createdAt: 0, updatedAt: 0 } } };
    expect(parseWorkspace(JSON.stringify(infinite).replace('"x":null', '"x":1e999')).ok).toBe(false);
  });

  it("loads poses saved before landmarks existed as waypoints that keep their heading", () => {
    const before = buildWorkspace(0);
    const parsed = parseWorkspace(JSON.stringify({ ...before, poses: {
      depot: { id: "depot", name: "Depot", x: 1, y: 2, headingRad: 1.25, createdAt: 3, updatedAt: 4 },
      hub: { id: "hub", name: "Hub", kind: "landmark", x: 8, y: 4, headingRad: 2, createdAt: 5, updatedAt: 6 },
    } }));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    expect(parsed.bundle.poses).toEqual({
      depot: { id: "depot", name: "Depot", kind: "waypoint", x: 1, y: 2, headingRad: 1.25, createdAt: 3, updatedAt: 4 },
      hub: { id: "hub", name: "Hub", kind: "landmark", x: 8, y: 4, createdAt: 5, updatedAt: 6 },
    });
    const unknown = parseWorkspace(JSON.stringify({ ...before, poses: { p: { id: "p", name: "P", kind: "beacon", x: 1, y: 2 } } }));
    expect(unknown.ok).toBe(false);
    if (!unknown.ok) expect(unknown.error).toMatch(/Workspace poses\.p\.kind/);
  });

  it("imports a workspace whose robot carries drivetrain method names and loads the robot without them", async () => {
    const methods = { poseGetter: "getPose", poseSetter: "resetPose", speedsGetter: "getRobotRelativeSpeeds", velocityRunner: "driveRobotRelative" };
    for (const driveSetup of [
      { java: methods, python: { ...methods, poseSetter: " reset_pose " }, cpp: { ...methods, velocityRunner: "x".repeat(129) } },
      Object.fromEntries(["java", "python", "cpp"].map((language) => [language, { poseGetter: "getPose", poseSetter: "resetPose", velocityRunner: "driveRobotRelative" }])),
    ]) {
      useRobotStore.getState().setRobot({ mass: "61 kg" });
      const bundle = JSON.parse(serializeWorkspace(1234));
      expect(bundle.robot).not.toHaveProperty("driveSetup");
      const expected = parseWorkspace(JSON.stringify(bundle));
      const parsed = parseWorkspace(JSON.stringify({ ...bundle, robot: { ...bundle.robot, driveSetup } }));
      expect(parsed.ok).toBe(true);
      if (!parsed.ok || !expected.ok) throw new Error("workspace did not parse");
      expect(parsed.bundle.robot).not.toHaveProperty("driveSetup");
      expect(parsed.bundle.robot).toEqual(expected.bundle.robot);
      useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
      await applyWorkspace(parsed.bundle);
      expect(useRobotStore.getState().config).not.toHaveProperty("driveSetup");
      expect(useRobotStore.getState().config.mass).toBe("61 kg");
      expect(JSON.parse(localStorage.getItem("tempo.robot.v3")!)).not.toHaveProperty("driveSetup");
      expect(JSON.parse(serializeWorkspace(1235)).robot).not.toHaveProperty("driveSetup");
    }
  });

  it("round-trips physical speed calibration without changing the chosen speed cap", () => {
    useRobotStore.setState({ config: { ...DEFAULT_ROBOT, maxV: "3 m/s", driveSpeedAt12V: "5.45 m/s" } });
    const bundle = buildWorkspace(0);
    const parsed = parseWorkspace(JSON.stringify(bundle));
    expect(parsed.ok && parsed.bundle.robot).toMatchObject({ maxV: "3 m/s", driveSpeedAt12V: "5.45 m/s" });
    delete bundle.robot.driveSpeedAt12V;
    const legacy = parseWorkspace(JSON.stringify(bundle));
    expect(legacy.ok && legacy.bundle.robot.driveSpeedAt12V).toBeUndefined();
    for (const invalid of [null, 5.45, {}]) {
      expect(parseWorkspace(JSON.stringify({ ...bundle, robot: { ...bundle.robot, driveSpeedAt12V: invalid } })).ok).toBe(false);
    }
  });

  it("round-trips the drive supply current limit and reads its absence as none", () => {
    useRobotStore.setState({ config: { ...DEFAULT_ROBOT, supplyCurrentLimit: "50" } });
    const bundle = buildWorkspace(0);
    const parsed = parseWorkspace(JSON.stringify(bundle));
    expect(parsed.ok && parsed.bundle.robot.supplyCurrentLimit).toBe("50");
    delete bundle.robot.supplyCurrentLimit;
    const legacy = parseWorkspace(JSON.stringify(bundle));
    expect(legacy.ok && legacy.bundle.robot.supplyCurrentLimit).toBeUndefined();
    for (const invalid of [null, 50, {}]) {
      expect(parseWorkspace(JSON.stringify({ ...bundle, robot: { ...bundle.robot, supplyCurrentLimit: invalid } })).ok).toBe(false);
    }
  });

  it("round-trips paths/autos/robot/packs through serialize, parse and apply", async () => {
    useProjectStore.setState({ paths: { p1: path("p1", "Out") }, autos: { a1: auto("a1", "Run", "p1") } });
    useRobotStore.getState().setRobot((c) => ({ ...c, mass: "55" }));

    const json = serializeWorkspace(1234);
    // wipe, then restore from the file
    useProjectStore.setState({ paths: {}, autos: {} });

    const res = parseWorkspace(json);
    expect(res.ok).toBe(true);
    if (!res.ok) return;
    expect(res.bundle.exportedAt).toBe(1234);

    const counts = await applyWorkspace(res.bundle);
    expect(counts).toEqual({ paths: 1, autos: 1, packs: 0, poses: 0 });
    expect(useProjectStore.getState().paths.p1.name).toBe("Out");
    expect(useProjectStore.getState().autos.a1.name).toBe("Run");
    expect(useRobotStore.getState().config.mass).toBe("55");
  });

  it("round-trips a realistically sized image-backed pack through serialize, parse, and apply", async () => {
    const dataUrl = `data:image/png;base64,${"A".repeat(256 * 1024)}`;
    usePackStore.setState({ packs: { field: {
      id: "field",
      toml: `[meta]\nname = "Image field"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 16.541\nwidthM = 8.069\norigin = "alwaysBlue"\nsymmetry = "rotational"\n`,
      fieldImage: { dataUrl, align: { p0: [0, 0], p1: [16.541, 8.069] }, opacity: 0.55, locked: true },
      createdAt: 0, updatedAt: 0,
    } }, activePackId: "field" });

    const parsed = parseWorkspace(serializeWorkspace(99));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    usePackStore.setState({ packs: {}, activePackId: null });
    await applyWorkspace(parsed.bundle);

    expect(usePackStore.getState().activePackId).toBe("field");
    expect(usePackStore.getState().packs.field.fieldImage).toEqual({
      dataUrl, align: { p0: [0, 0], p1: [16.541, 8.069] }, opacity: 0.55, locked: true,
    });
  });

  it("stamps the bundle with format + version", () => {
    expect(buildWorkspace(7).format).toBe("tempo-workspace");
    expect(buildWorkspace(7).version).toBe(2);
  });

  it("migrates version 1 commands into a round-trippable shared registry", async () => {
    const command = {
      id: "cmd-intake", name: "intake", label: "Collect piece", driveOwnership: "none" as const,
      codeRefs: { java: "intake", python: "intake", cpp: "makeIntake" }, effect: { kind: "none" as const },
    };
    const parsed = parseWorkspace(JSON.stringify({
      format: "tempo-workspace", version: 1, exportedAt: 0, paths: {}, autos: {}, packs: {},
      robot: { ...DEFAULT_ROBOT, commands: [command] },
    }));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    expect(parsed.bundle.version).toBe(2);
    expect(parsed.bundle.robot.commands).toBeUndefined();
    expect(parsed.bundle.bindings).toEqual({ version: 1, commands: [command], sensors: [] });
    await applyWorkspace(parsed.bundle);
    const restored = parseWorkspace(serializeWorkspace(42));
    expect(restored.ok).toBe(true);
    if (!restored.ok) return;
    expect(restored.bundle.bindings).toEqual(parsed.bundle.bindings);
  });

  it("keeps an explicit version 2 empty registry authoritative over robot declarations", async () => {
    const parsed = parseWorkspace(JSON.stringify({
      format: "tempo-workspace", version: 2, exportedAt: 0, paths: {}, autos: {}, packs: {},
      bindings: { version: 1, commands: [], sensors: [] },
      robot: { ...DEFAULT_ROBOT, commands: [{ id: "old", name: "old", label: "Old", effect: { kind: "none" }, codeRefs: { java: "old", python: "old", cpp: "makeOld" }, driveOwnership: "none" }] },
    }));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    await applyWorkspace(parsed.bundle);
    expect(useBindingsStore.getState().bindings.commands).toEqual([]);
    expect(useRobotStore.getState().config.commands).toBeUndefined();
  });

  it("rejects missing version 2 bindings and malformed registries without live or durable mutation", async () => {
    const before = buildWorkspace(0);
    const missing = { ...before, bindings: undefined };
    expect(parseWorkspace(JSON.stringify(missing)).ok).toBe(false);
    const broken = { ...before, bindings: { version: 1, sensors: [], commands: [
      { id: "bad", label: "Bad", codeRefs: null, effect: { kind: "none" }, driveOwnership: "none" },
    ] } };
    await expect(applyWorkspace(broken as never)).rejects.toThrow(/codeRefs/);
    expect(buildWorkspace(0)).toEqual(before);
    expect(localStorage.length).toBe(0);
  });

  it("journals the complete workspace before any section and recovers late persistence failures", async () => {
    const original = buildWorkspace(0);
    const imported = { ...original, paths: { imported: path("imported", "New path") }, robot: { ...original.robot, mass: "73 kg" } };
    const setItem = Storage.prototype.setItem;
    vi.spyOn(Storage.prototype, "setItem").mockImplementation(function (this: Storage, key, value) {
      if (key === "tempo.robot.v3") throw new Error("robot write failed");
      setItem.call(this, key, value);
    });
    await expect(applyWorkspace(imported)).rejects.toThrow("robot write failed");
    expect(buildWorkspace(0)).toEqual(original);
    expect(JSON.parse(localStorage.getItem(WORKSPACE_JOURNAL_KEY)!).bundle.robot.mass).toBe("73 kg");
    expect(useBindingsStore.getState().recoveryRequired).toBe(true);
    vi.restoreAllMocks();
    await recoverWorkspaceImport();
    expect(JSON.parse(localStorage.getItem("tempo.paths.v2")!).imported.name).toBe("New path");
    expect(JSON.parse(localStorage.getItem("tempo.robot.v3")!).mass).toBe("73 kg");
    expect(JSON.parse(localStorage.getItem("tempo.packs.v3")!)).toEqual(imported.packs);
    expect(localStorage.getItem("tempo.fsms.v1")).toBeNull();
    expect(localStorage.getItem(WORKSPACE_JOURNAL_KEY)).toBe("null");
    expect(useBindingsStore.getState().recoveryRequired).toBe(false);
    expect(buildWorkspace(0)).toEqual(original);
  });

  it("publishes success without duplicate best-effort section writes", async () => {
    const calls = vi.spyOn(Storage.prototype, "setItem");
    await applyWorkspace(buildWorkspace(0));
    for (const key of ["tempo.paths.v2", "tempo.autos.v2", "tempo.robot.v3", "tempo.packs.v3", "tempo.poses.v1"]) {
      expect(calls.mock.calls.filter(([written]) => written === key)).toHaveLength(1);
    }
    expect(calls.mock.calls[0][0]).toBe(WORKSPACE_JOURNAL_KEY);
    expect(calls.mock.calls.at(-1)).toEqual([WORKSPACE_JOURNAL_KEY, "null"]);
  });

  it("rejects invalid recovery journals before overwriting any normal section", async () => {
    localStorage.setItem(WORKSPACE_JOURNAL_KEY, JSON.stringify({ version: 99 }));
    await expect(recoverWorkspaceImport()).rejects.toThrow("journal version");
    expect(localStorage.getItem("tempo.paths.v2")).toBeNull();
    expect(useBindingsStore.getState().recoveryRequired).toBe(true);
  });

  it("waits for older physical-file writes before starting the import journal", async () => {
    const writes: { path: string; contents: string }[] = [];
    let finishOld!: () => void;
    (window as unknown as { __TAURI__: unknown }).__TAURI__ = { core: { invoke: async (command: string, args: { path: string; contents: string }) => {
      if (command === "read_file" && args.path === "tempo-settings-v2.json") return null;
      if (command !== "write_file") throw new Error("Unexpected read");
      writes.push(args);
      if (writes.length === 1) await new Promise<void>(resolve => { finishOld = resolve; });
    } } };
    save("tempo.robot.v3", "tempo-robot-v3.json", { ...DEFAULT_ROBOT, mass: "old" });
    await vi.waitFor(() => expect(finishOld).toBeTypeOf("function"));
    const imported = { ...buildWorkspace(0), robot: { ...DEFAULT_ROBOT, mass: "81 kg" } };
    const pending = applyWorkspace(imported);
    await Promise.resolve();
    expect(writes).toHaveLength(1);
    finishOld();
    await pending;
    expect(writes[1].path).toBe("tempo-workspace-import-v1.json");
    const robotWrites = writes.filter(write => write.path === "tempo-robot-v3.json");
    expect(robotWrites.map(write => JSON.parse(write.contents).mass)).toEqual(["old", "81 kg"]);
    expect(useRobotStore.getState().config.mass).toBe("81 kg");
  });

  it("rejects non-workspace JSON", () => {
    const res = parseWorkspace(JSON.stringify({ hello: "world" }));
    expect(res.ok).toBe(false);
    if (!res.ok) expect(res.error).toMatch(/tempo workspace/i);
  });

  it("rejects invalid JSON", () => {
    const res = parseWorkspace("{not json");
    expect(res.ok).toBe(false);
    if (!res.ok) expect(res.error).toMatch(/valid json/i);
  });

  it("rejects unsupported workspace versions before migrating or publishing sections", async () => {
    const parsed = parseWorkspace(JSON.stringify({
      format: "tempo-workspace", version: 3,
      paths: { broken: { waypoints: "this must not be inspected" } },
    }));
    expect(parsed.ok).toBe(false);
    if (!parsed.ok) expect(parsed.error).toMatch(/unsupported workspace version '3'/i);

    const oldPath = path("old", "Old");
    useProjectStore.setState({ paths: { old: oldPath }, autos: {} });
    await expect(applyWorkspace({
      format: "tempo-workspace", version: 3, exportedAt: 0,
      paths: { neu: path("neu", "New") }, autos: {},
      robot: structuredClone(DEFAULT_ROBOT), packs: {},
    } as never)).rejects.toThrow(/unsupported workspace version '3'/i);
    expect(useProjectStore.getState().paths).toEqual({ old: oldPath });
  });

  it("migrates a legacy pathRefs auto on import", async () => {
    const legacy = { id: "a9", name: "Legacy", createdAt: 0, updatedAt: 0, pathRefs: ["p1"] };
    const json = JSON.stringify({ format: "tempo-workspace", version: 1, exportedAt: 0,
      paths: { p1: path("p1", "Out") }, autos: { a9: legacy }, packs: {} });
    const res = parseWorkspace(json);
    expect(res.ok).toBe(true);
    if (!res.ok) return;
    await applyWorkspace(res.bundle);
    const root = useProjectStore.getState().autos.a9.root;
    expect(root.kind).toBe("group");
    if (root.kind === "group") expect(root.children[0]).toMatchObject({ kind: "composer", composerId: "p1" });
  });

  it("replaceAll swaps the whole project set", () => {
    useProjectStore.setState({ paths: { old: path("old", "Old") }, autos: {} });
    useProjectStore.getState().replaceAll({ neu: path("neu", "New") }, {});
    expect(useProjectStore.getState().paths.old).toBeUndefined();
    expect(useProjectStore.getState().paths.neu.name).toBe("New");
  });

  it("rejects mismatched registry keys before definition lookup identity can diverge", () => {
    const parsedSetlist = parseWorkspace(JSON.stringify({
      format: "tempo-workspace", version: 1, paths: {}, packs: {},
      autos: { "outer-auto": auto("inner-auto", "Mismatch", "missing") },
    }));
    expect(parsedSetlist.ok).toBe(false);
    if (!parsedSetlist.ok) expect(parsedSetlist.error).toMatch(/outer-auto.*inner-auto/i);
  });

  it("validates robot, path, and pack sections instead of trusting JSON object shapes", () => {
    const envelope = { format: "tempo-workspace", version: 1, paths: {}, autos: {}, packs: {} };
    const malformedRobot = parseWorkspace(JSON.stringify({ ...envelope, robot: { modules: [] } }));
    expect(malformedRobot.ok).toBe(false);
    if (!malformedRobot.ok) expect(malformedRobot.error).toMatch(/robot (drivetrain|modules)/i);

    const malformedPath = parseWorkspace(JSON.stringify({
      ...envelope,
      paths: { broken: { ...path("broken", "Broken"), waypoints: {} } },
    }));
    expect(malformedPath.ok).toBe(false);
    if (!malformedPath.ok) expect(malformedPath.error).toMatch(/waypoints.*array/i);

    const malformedPack = parseWorkspace(JSON.stringify({
      ...envelope,
      packs: { broken: {
        id: "broken", name: "Broken", year: 2026, version: 1,
        fieldLen: 16, fieldWid: 8, origin: "alwaysBlue", symmetry: "none",
        shapes: [{ id: "shape", bucket: "obstacle", alliance: "neutral", geom: { kind: "circle" } }],
        createdAt: 0, updatedAt: 0,
      } },
    }));
    expect(malformedPack.ok).toBe(false);
    if (!malformedPack.ok) expect(malformedPack.error).toMatch(/centerM.*point/i);
  });

  it("validates every direct-apply section before publishing any store", async () => {
    const oldPath = path("old", "Old");
    useProjectStore.setState({ paths: { old: oldPath }, autos: {} });
    usePackStore.setState({ packs: {}, activePackId: null });
    const oldRobot = structuredClone(useRobotStore.getState().config);

    await expect(applyWorkspace({
      format: "tempo-workspace",
      version: 1,
      exportedAt: 0,
      paths: { neu: path("neu", "New") },
      autos: {},
      robot: oldRobot,
      packs: { broken: {
        id: "broken", name: "Broken", year: 2026, version: 1,
        fieldLen: 16, fieldWid: 8, origin: "alwaysBlue", symmetry: "none",
        shapes: null,
        createdAt: 0, updatedAt: 0,
      } },
    } as never)).rejects.toThrow(/shapes.*array/i);

    expect(useProjectStore.getState().paths).toEqual({ old: oldPath });
    expect(usePackStore.getState().packs).toEqual({});
    expect(useRobotStore.getState().config).toEqual(oldRobot);
  });

  it("carries a mecanum robot and its strafe efficiency through a workspace file, and defaults it for older files", () => {
    const mecanum = { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "mecanum" as const, strafeEfficiency: "0.72" };
    const parsed = parseWorkspace(JSON.stringify({ format: "tempo-workspace", version: 1, exportedAt: 0, paths: {}, autos: {}, packs: {}, robot: mecanum }));
    expect(parsed.ok && parsed.bundle.robot).toMatchObject({ drivetrainType: "mecanum", strafeEfficiency: "0.72" });
    const older = structuredClone(DEFAULT_ROBOT) as unknown as Record<string, unknown>;
    delete older.strafeEfficiency;
    delete older.mecanumWheelOffsets;
    const migrated = parseWorkspace(JSON.stringify({ format: "tempo-workspace", version: 1, exportedAt: 0, paths: {}, autos: {}, packs: {}, robot: older }));
    expect(migrated.ok && migrated.bundle.robot).toMatchObject({ drivetrainType: "swerve", strafeEfficiency: "0.8", mecanumWheelOffsets: false });
    const offsets = parseWorkspace(JSON.stringify({ format: "tempo-workspace", version: 1, exportedAt: 0, paths: {}, autos: {}, packs: {},
      robot: { ...mecanum, mecanumWheelOffsets: true } }));
    expect(offsets.ok && offsets.bundle.robot).toMatchObject({ drivetrainType: "mecanum", mecanumWheelOffsets: true });
  });

  it("reconstructs the complete nested robot schema and rejects malformed differential data atomically", async () => {
    const oldPath = path("old", "Old");
    useProjectStore.setState({ paths: { old: oldPath }, autos: {} });
    const malformedRobot = { ...structuredClone(DEFAULT_ROBOT), drivetrainType: "differential", differential: {} };

    await expect(applyWorkspace({
      format: "tempo-workspace", version: 1, exportedAt: 0,
      paths: { neu: path("neu", "New") }, autos: {}, packs: {},
      robot: malformedRobot,
    } as never)).rejects.toThrow(/differential\.left/i);
    expect(useProjectStore.getState().paths).toEqual({ old: oldPath });

    const completeRobot = {
      ...structuredClone(DEFAULT_ROBOT),
      drivetrainType: "differential" as const,
      differential: {
        left: { motor: "Kraken X60 (FOC)", count: 2, gearing: "8.45", wheel: "3 in" },
        right: { motor: "Kraken X60 (FOC)", count: 2, gearing: "8.45", wheel: "3 in" },
      },
      bumper: { ...structuredClone(DEFAULT_ROBOT.bumper), perCorner: true,
        corners: { fl: "round" as const, fr: "square" as const, bl: "chamfer" as const, br: "square" as const } },
      extensions: [{ id: "ext-intake", name: "Intake", extension: { frontM: 0.3, backM: 0, leftM: 0.1, rightM: 0.1 } }],
      commands: [{
        id: "cmd-intake", label: "Intake", driveOwnership: "none" as const,
        codeRefs: { java: "intakeCommand", python: "intake_command", cpp: "makeIntakeCommand" },
        effect: { kind: "set" as const, target: { ref: "ext-intake" } },
      }],
      swervePreset: { label: "SDS MK4i", ratio: "L3" },
    };
    const parsed = parseWorkspace(JSON.stringify({
      format: "tempo-workspace", version: 1, exportedAt: 0,
      paths: {}, autos: {}, packs: {}, robot: completeRobot,
    }));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    await applyWorkspace(parsed.bundle);
    const accepted = useRobotStore.getState().config;
    expect(accepted.differential.left.count).toBe(2);
    expect(accepted.bumper.corners.bl).toBe("chamfer");
    expect(accepted.extensions?.[0].extension.frontM).toBe(0.3);
    expect(accepted.commands).toBeUndefined();
    expect(useBindingsStore.getState().bindings.commands[0].effect).toEqual({ kind: "set", target: { ref: "ext-intake" } });
    for (const language of ["java", "python", "cpp"] as const) {
      expect(() => robotConfigCode(accepted, language)).not.toThrow();
      expect(() => footprintConfigCode(accepted, language)).not.toThrow();
    }
  });

  it("round-trips complete path and pack values without dropping typed authoring metadata", async () => {
    const completePath: PathProject = {
      ...path("complete", "Complete"),
      lang: "java",
      origin: "red",
      resetOdometry: false,
      mirrorOf: "original",
      folder: "Qualification",
      endVel: 0.25,
      thumb: { samples: [0, 1, 2] },
      waypoints: [
        { id: "start", x: 1, y: 1, heading: { fixedRad: 0 }, poseId: "pose-start" },
        {
          id: "finish", x: 4, y: 2, heading: { facePoint: { x: 8, y: 4 } },
          curve: "straight", follow: "regulatedPursuit", followArg: 0.7,
          junction: { type: "smooth", fraction: 0.6 }, preset: "HALF", maxVel: 2.5, endVel: 0.25,
          keepIn: { kind: "near", id: "safe", distM: 0.4 },
          events: [{ id: "event", name: "intake", phase: "at", fraction: 0.5 }],
          failCase: { timeoutSec: 2, command: "recover" }, until: "pieceSeen", timeout: 3,
          tolerance: { transM: 0.05, rotRad: 5 * (Math.PI / 180) }, crossings: [{ terrainId: "bump", allowanceM: 0.1 }],
          extension: { frontM: 0.2, backM: 0, leftM: 0, rightM: 0 }, extensionMode: "custom",
        },
        { id: "sensor-leg", x: 6, y: 2, heading: "any", endVel: 0.25, untilSensor: "sensor-full", until: null,
          arriveWith: { command: "align", fraction: 0.85 } },
        { id: "align-leg", x: 8, y: 2, heading: "any", endVel: 0.25, arriveWith: { command: "align" } },
      ],
      rotTargets: [{ id: "turn", segment: 1, at: 0.5, kind: "aim", until: 1, aimX: 8, aimY: 4, turnRateRadPerSec: 180 * (Math.PI / 180) }],
      constraintZones: [{ id: "slow", name: "Slow", startT: 0.25, endT: 0.75, maxVel: 1.5, maxAccel: null, maxAngVel: 2 }],
    };
    const completePack = {
      id: "complete-pack", name: "Complete pack", year: 2026, version: 1 as const,
      fieldLen: 16, fieldWid: 8, origin: "fieldCenter" as const, symmetry: "mirror" as const,
      fieldCenter: [0, 0] as [number, number],
      fieldImage: { dataUrl: "data:image/png;base64,AA==", align: { p0: [0, 0] as [number, number], p1: [16, 8] as [number, number] }, opacity: 0.4, locked: true },
      shapes: [
        { id: "wall", bucket: "obstacle" as const, alliance: "blue" as const, mirror: false, geom: { kind: "rect" as const, minM: [1, 1] as [number, number], maxM: [2, 2] as [number, number] } },
        { id: "safe", bucket: "region" as const, alliance: "neutral" as const, geom: { kind: "poly" as const, verticesM: [[0, 0], [1, 0], [0, 1]] as [number, number][] }, region: { effect: "avoid" as const } },
      ],
      paint: { cellM: 0.5, cells: [{ ix: 1, iy: 2, sub: [true, false, true, false] as [boolean, boolean, boolean, boolean] }] },
      createdAt: 1, updatedAt: 2,
    };
    useProjectStore.setState({ paths: { complete: completePath }, autos: {} });
    const completeDoc = packDocFromGamePack(completePack);
    usePackStore.setState({ packs: { "complete-pack": completeDoc }, activePackId: "complete-pack" });

    const parsed = parseWorkspace(serializeWorkspace(42));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    await applyWorkspace(parsed.bundle);

    expect(useProjectStore.getState().paths.complete).toEqual(quantizeDocument(completePath));
    // the document is the pack, so the round-trip is the text plus the
    // editor-only backdrop, byte for byte.
    expect(usePackStore.getState().packs["complete-pack"]).toEqual(completeDoc);
  });

  it("silently discards stored Bézier tangents from older workspaces on load", async () => {
    useProjectStore.setState({ paths: { p1: path("p1", "Out") }, autos: {} });
    // inject a legacy per-waypoint tangent into the serialized bundle.
    const raw = JSON.parse(serializeWorkspace(1));
    raw.paths.p1.waypoints[1].tangent = { dx: 1, dy: 0 };
    raw.paths.p1.waypoints[0].tangent = null;
    const parsed = parseWorkspace(JSON.stringify(raw));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    await applyWorkspace(parsed.bundle);
    const waypoints = useProjectStore.getState().paths.p1.waypoints;
    expect(waypoints.every((w) => !("tangent" in w))).toBe(true);
  });

  it("keeps a valid bias, the start pose's too, and drops one the core rejects", async () => {
    const route = { ...path("p1", "Out"), waypoints: [...path("p1", "Out").waypoints, { x: 5, y: 3, heading: "any" as const }] };
    useProjectStore.setState({ paths: { p1: route }, autos: {} });
    const raw = JSON.parse(serializeWorkspace(1));
    raw.paths.p1.waypoints[0].bias = { dirRad: 0.5, reachM: 1 };
    raw.paths.p1.waypoints[1].bias = { dirRad: 0.5235987755982988, reachM: 0.8 };
    raw.paths.p1.waypoints[2].bias = { dirRad: 1, reachM: 0 };
    const parsed = parseWorkspace(JSON.stringify(raw));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    await applyWorkspace(parsed.bundle);
    const waypoints = useProjectStore.getState().paths.p1.waypoints;
    expect(waypoints.map((w) => w.bias)).toEqual([{ dirRad: 0.5, reachM: 1 }, { dirRad: 0.5236, reachM: 0.8 }, undefined]);
    for (const bias of [{ dirRad: "x", reachM: 1 }, { dirRad: 0, reachM: -0.3 }, { dirRad: 0 }, null, 3]) {
      raw.paths.p1.waypoints[1].bias = bias;
      const again = parseWorkspace(JSON.stringify(raw));
      expect(again.ok).toBe(true);
      if (!again.ok) return;
      await applyWorkspace(again.bundle);
      expect(useProjectStore.getState().paths.p1.waypoints[1]).not.toHaveProperty("bias");
    }
  });

  it("rejects hostile reset, preset, follower, and region effect values failure-atomically", async () => {
    const oldPath = path("old", "Old");
    const oldPack = {
      id: "old-pack", name: "Old pack", year: 2026, version: 1 as const,
      fieldLen: 16, fieldWid: 8, origin: "alwaysBlue" as const, symmetry: "none" as const,
      shapes: [], createdAt: 0, updatedAt: 0,
    };
    useProjectStore.setState({ paths: { old: oldPath }, autos: {} });
    const oldDoc = packDocFromGamePack(oldPack);
    usePackStore.setState({ packs: { "old-pack": oldDoc }, activePackId: "old-pack" });
    const newPath = path("new", "New");
    const newPack = packDocFromGamePack({ ...oldPack, id: "new-pack", name: "New pack" });
    const envelope = {
      format: "tempo-workspace", version: 1, exportedAt: 0, autos: {},
      robot: structuredClone(DEFAULT_ROBOT),
    };
    const cases: { pattern: RegExp; paths: Record<string, unknown>; packs: Record<string, unknown> }[] = [
      { pattern: /robotLimits.*boolean/i, paths: { new: { ...newPath, robotLimits: "true" } }, packs: { "new-pack": newPack } },
      { pattern: /resetOdometry.*boolean/i, paths: { new: { ...newPath, resetOdometry: "true); injected(); //" } }, packs: { "new-pack": newPack } },
      { pattern: /preset.*invalid/i, paths: { new: { ...newPath, waypoints: [newPath.waypoints[0], { ...newPath.waypoints[1], preset: "FULL); injected(); //" }] } }, packs: { "new-pack": newPack } },
      { pattern: /follow.*invalid/i, paths: { new: { ...newPath, waypoints: [newPath.waypoints[0], { ...newPath.waypoints[1], follow: "trajectory); injected(); //" }] } }, packs: { "new-pack": newPack } },
      { pattern: /toml.*string/i, paths: { new: newPath }, packs: { "new-pack": { ...newPack, toml: 17 } } },
      { pattern: /toml exceeds/i, paths: { new: newPath }, packs: { "new-pack": { ...newPack, toml: "#".repeat(1024 * 1024 + 1) } } },
    ];

    for (const hostile of cases) {
      const candidate = { ...envelope, paths: hostile.paths, packs: hostile.packs };
      const parsed = parseWorkspace(JSON.stringify(candidate));
      expect(parsed.ok).toBe(false);
      if (!parsed.ok) expect(parsed.error).toMatch(hostile.pattern);
      await expect(applyWorkspace(candidate as never)).rejects.toThrow(hostile.pattern);
      expect(useProjectStore.getState().paths).toEqual({ old: oldPath });
      expect(usePackStore.getState().packs).toEqual({ "old-pack": oldDoc });
      expect(usePackStore.getState().activePackId).toBe("old-pack");
    }
  });

  it("clears a waypoint's link to a landmark and keeps its coordinates and heading", () => {
    const saved = path("saved", "Saved");
    const linked = { ...saved, waypoints: [saved.waypoints[0], { ...saved.waypoints[1], poseId: "hub" }] };
    const parsed = parseWorkspace(JSON.stringify({ format: "tempo-workspace", version: 1, exportedAt: 0, autos: {}, packs: {},
      robot: structuredClone(DEFAULT_ROBOT), paths: { saved: linked },
      poses: { hub: { id: "hub", name: "Hub", kind: "landmark", x: 8, y: 4, createdAt: 0, updatedAt: 0 } } }));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    const { poseId, ...rest } = parsed.bundle.paths.saved.waypoints[1];
    expect(poseId).toBeNull();
    const { poseId: _, ...expected } = linked.waypoints[1];
    expect(rest).toMatchObject(expected);
  });

  it("loads leg speeds saved under the Speed enum's earlier names as their replacements", () => {
    const saved = path("saved", "Saved");
    const envelope = { format: "tempo-workspace", version: 1, exportedAt: 0, autos: {}, packs: {},
      robot: structuredClone(DEFAULT_ROBOT) };
    for (const [stored, loaded] of [["FAST", "FULL"], ["SMOOTH", "CAREFUL"], ["PRECISE", "HALF"], ["GENTLE", "CRAWL"]]) {
      const parsed = parseWorkspace(JSON.stringify({ ...envelope,
        paths: { saved: { ...saved, waypoints: [saved.waypoints[0], { ...saved.waypoints[1], preset: stored }] } } }));
      expect(parsed.ok).toBe(true);
      if (parsed.ok) expect(parsed.bundle.paths.saved.waypoints[1].preset).toBe(loaded);
    }
  });
});

describe("workspace files that carry reactive autos", () => {
  const command = {
    id: "cmd-intake", name: "intake", label: "Collect piece", driveOwnership: "none" as const,
    codeRefs: { java: "intake", python: "intake", cpp: "makeIntake" }, effect: { kind: "none" as const },
  };
  const perAutoBindings = { conductor: {
    java: { driveSubsystem: "drive", poseGetter: "getPose", velocityRunner: "runVelocity" },
    python: { driveSubsystem: "drive", poseGetter: "get_pose", velocityRunner: "run_velocity" },
    cpp: {
      poseGetter: "getPose", velocityRunner: "runVelocity", allianceSupplier: "alliance", nowSSource: "nowS",
      isScheduled: "isScheduled", schedule: "schedule", cancel: "cancel", requirementPointers: ["driveRequirement"],
    },
  } };
  const routine = {
    id: "routine", name: "Routine", createdAt: 0, updatedAt: 0, folder: "Routines",
    root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "drive", composerId: "route" },
      { kind: "conductor", id: "reactive", conductorId: "fsm-legacy" },
      { kind: "group", id: "together", type: "parallel", children: [
        { kind: "conductor", id: "nested-reactive", conductorId: "missing" },
        { kind: "wait", id: "pause", seconds: 1 },
      ] },
    ] },
  };
  const migratedRoot = { kind: "group", id: "root", type: "sequence", children: [
    { kind: "composer", id: "drive", composerId: "route" },
    { kind: "command", id: "reactive", commandId: "fsm-legacy" },
    { kind: "group", id: "together", type: "parallel", children: [
      { kind: "command", id: "nested-reactive", commandId: "missing" },
      { kind: "wait", id: "pause", seconds: 1 },
    ] },
  ] };
  const olderFile = (version: 1 | 2) => ({
    format: "tempo-workspace", version, exportedAt: 0,
    paths: { route: path("route", "Route") },
    autos: { routine },
    robot: { ...structuredClone(DEFAULT_ROBOT), codeBindings: perAutoBindings, ...(version === 1 ? { commands: [command] } : {}) },
    packs: {},
    fsms: {
      "fsm-legacy": legacyFsm(),
      future: { version: 99, id: "future" },
      "outer-key": { id: "inner-key", codeName: "a();" },
      nonsense: 42,
    },
    fsmMigrationIssues: { "fsm-legacy": [{ code: "legacy-sensor", message: "Check the sensor." }] },
    folders: { paths: [], autos: ["Routines"], fsms: ["Cycles", 42] },
    ...(version === 2 ? { bindings: { version: 1, commands: [command], sensors: [storedSensor, { id: "", label: 7, codeRefs: null }] } } : {}),
  });
  const storedSensor = {
    id: "legacy-sensor:ready", label: "Ready", codeRefs: { java: "isReady", python: "", cpp: "" },
    legacy: { documentId: "fsm-legacy", sensorId: "ready", predicate: "isReady", unverified: true as const },
  };

  it.each([1, 2] as const)("a version %i file loads its paths, autos, commands, sensors and folders and leaves the rest out", async (version) => {
    const sensors = version === 2 ? [storedSensor] : [];
    const parsed = parseWorkspace(JSON.stringify(olderFile(version)));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    expect(parsed.bundle.autos.routine.root).toEqual(migratedRoot);
    expect(parsed.bundle.robot).not.toHaveProperty("codeBindings");
    expect(parsed.bundle.robot.commands).toBeUndefined();
    expect(parsed.bundle.bindings).toEqual({ version: 1, commands: [command], sensors });
    expect(parsed.bundle.folders).toEqual({ paths: [], autos: ["Routines"] });
    expect(parsed.bundle).not.toHaveProperty("fsms");
    expect(parsed.bundle).not.toHaveProperty("fsmMigrationIssues");

    const setItem = vi.spyOn(Storage.prototype, "setItem");
    const counts = await applyWorkspace(parsed.bundle);
    expect(counts).toEqual({ paths: 1, autos: 1, packs: 0, poses: 0 });
    expect(setItem.mock.calls.map(([key]) => key)).not.toContain("tempo.fsms.v1");
    expect(localStorage.getItem("tempo.fsms.v1")).toBeNull();
    expect(useProjectStore.getState().autos.routine.root).toEqual(migratedRoot);
    expect(useProjectStore.getState().folders).toEqual({ paths: [], autos: ["Routines"] });
    expect(useRobotStore.getState().config).not.toHaveProperty("codeBindings");
    // the editor holds the imported sensor with its blank code names spelled from its name.
    const loaded = sensors.map((sensor) => ({ ...sensor, codeRefs: { java: "isReady", python: "ready", cpp: "ready" } }));
    expect(useBindingsStore.getState().bindings).toEqual({ version: 1, commands: [command], sensors: loaded });

    const exported = JSON.parse(serializeWorkspace(1));
    expect(exported.bindings.sensors).toEqual(loaded);
    expect(exported).not.toHaveProperty("fsms");
    // older builds require this block on import; it is written blank
    expect(exported.robot.codeBindings).toEqual({ conductor: {
      java: { driveSubsystem: "", poseGetter: "", velocityRunner: "" },
      python: { driveSubsystem: "", poseGetter: "", velocityRunner: "" },
      cpp: { poseGetter: "", velocityRunner: "", allianceSupplier: "", nowSSource: "", isScheduled: "", schedule: "", cancel: "", requirementPointers: [] },
    } });
    expect(exported.folders).toEqual({ paths: [], autos: ["Routines"] });
    expect(exported.autos.routine.root).toEqual(migratedRoot);
  });

  it("applying a file directly takes the same path as parsing it first", async () => {
    const setItem = vi.spyOn(Storage.prototype, "setItem");
    await applyWorkspace(olderFile(2) as never);
    expect(setItem.mock.calls.map(([key]) => key)).not.toContain("tempo.fsms.v1");
    expect(useProjectStore.getState().autos.routine.root).toEqual(migratedRoot);
    expect(useBindingsStore.getState().bindings.commands).toEqual([command]);
    expect(useRobotStore.getState().config).not.toHaveProperty("codeBindings");
  });

  it("does not read the state-machine section, however hostile it is", async () => {
    let nested: unknown = { version: 2 };
    for (let index = 0; index < 70; index += 1) nested = { child: nested };
    const deep = parseWorkspace(JSON.stringify({ ...olderFile(2), fsms: { hostile: nested } }));
    expect(deep.ok).toBe(true);

    const polluted = Object.create({ injected: true }) as Record<string, unknown>;
    Object.assign(polluted, legacyFsm());
    await applyWorkspace({ ...olderFile(2), fsms: { hostile: polluted } } as never);
    expect(useProjectStore.getState().paths.route.name).toBe("Route");

    const guarded = olderFile(2) as Record<string, unknown>;
    for (const key of ["fsms", "fsmMigrationIssues"]) {
      Object.defineProperty(guarded, key, { enumerable: true, get() { throw new Error(`${key} was read`); } });
    }
    useProjectStore.setState(useProjectStore.getInitialState(), true);
    await applyWorkspace(guarded as never);
    expect(useProjectStore.getState().autos.routine.root).toEqual(migratedRoot);
  });

  it("recovers an interrupted import journal that carries state machines without writing them", async () => {
    const bundle = olderFile(2);
    localStorage.setItem(WORKSPACE_JOURNAL_KEY, JSON.stringify({ version: 1, bundle, activePackId: null }));
    const setItem = vi.spyOn(Storage.prototype, "setItem");
    await recoverWorkspaceImport();
    expect(setItem.mock.calls.map(([key]) => key)).not.toContain("tempo.fsms.v1");
    expect(localStorage.getItem("tempo.fsms.v1")).toBeNull();
    expect(localStorage.getItem(WORKSPACE_JOURNAL_KEY)).toBe("null");
    expect(JSON.parse(localStorage.getItem("tempo.autos.v2")!).routine.root).toEqual(migratedRoot);
    expect(JSON.parse(localStorage.getItem("tempo.robot.v3")!)).not.toHaveProperty("codeBindings");
    expect(JSON.parse(localStorage.getItem("tempo.folders.v1")!)).toEqual({ paths: [], autos: ["Routines"] });
    expect(useBindingsStore.getState().recoveryRequired).toBe(false);
  });

  it("leaves stored state machines untouched when bindings hydrate", async () => {
    const raw = JSON.stringify({ [legacyFsm().id]: legacyFsm() });
    localStorage.setItem("tempo.fsms.v1", raw);
    await hydrateBindings();
    expect(useBindingsStore.getState().migrationError).toBeNull();
    expect(localStorage.getItem("tempo.fsms.v1")).toBe(raw);
  });
});

it("loads a save with the removed narrow-spot switch and drops it", () => {
  const route = path("timing", "Turn timing");
  const waypoints = [route.waypoints[0], { ...route.waypoints[1], noNarrowTurns: true, turnTiming: "before" }];
  const parsed = parseWorkspace(JSON.stringify({ ...buildWorkspace(0), paths: { timing: { ...route, waypoints } } }));
  expect(parsed.ok).toBe(true);
  if (!parsed.ok) return;
  const loaded = parsed.bundle.paths.timing.waypoints[1] as unknown as Record<string, unknown>;
  expect(loaded.noNarrowTurns).toBeUndefined();
  expect(loaded.turnTiming).toBeUndefined();
});

