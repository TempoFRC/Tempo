import { beforeEach, describe, expect, test } from "vitest";
import { useEditorStore, selectPathItem, type PathItem, type Waypoint } from "./pathEditorStore";
import { deletePathItem, itemExists, itemLeg, pathItemRows, placeItemAt, routeSpotAt } from "./pathItems";
import { usePackStore, selectActivePack } from "../packs/packStore";
import { PATH_DOCUMENT } from "./pathDocument";
import { PACK_TOML } from "../../test/itemsPack";


const waypoints: Waypoint[] = [
  { id: "start", x: 0, y: 0, heading: { fixedRad: 0 } },
  { id: "one", x: 4, y: 0, heading: "any" },
  { id: "two", x: 4, y: 4, heading: "any" },
];
const names = { angle: (rad: number) => `${Math.round(rad * 180 / Math.PI)}°`, speed: (v: number) => `${v} m/s`, command: (id: string) => id.toUpperCase(), keepIn: "Keep-in", differential: false };
const pack = () => selectActivePack(usePackStore.getState());
type State = ReturnType<typeof useEditorStore.getState>;

beforeEach(() => {
  usePackStore.setState(usePackStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useEditorStore.setState({ waypoints: structuredClone(waypoints) });
});

describe("routeSpotAt", () => {
  test("finds the leg, the fraction of its distance, the path-wide fraction and the heading nearest a point", () => {
    expect(routeSpotAt(null, waypoints, 2, 0.3)).toMatchObject({ leg: 1, pathT: 0.25, heading: 0 });
    expect(routeSpotAt(null, waypoints, 2, 0.3)!.at).toBeCloseTo(0.5);
    const late = routeSpotAt(null, waypoints, 4.2, 3)!;
    expect(late.leg).toBe(2);
    expect(late.at).toBeCloseTo(0.75);
    expect(late.pathT).toBeCloseTo(0.875);
    expect(late.heading).toBeCloseTo(Math.PI / 2);
  });

  test("has no spot on a path with no leg", () => {
    expect(routeSpotAt(null, waypoints.slice(0, 1), 1, 1)).toBeNull();
  });
});

describe("placeItemAt", () => {
  const selected = () => selectPathItem(useEditorStore.getState());

  test("an avoid zone is a 2 m square area centered on the click", () => {
    expect(placeItemAt("avoid", 6.123, 2.5, null)).toBe(true);
    expect(useEditorStore.getState().avoidZones).toEqual([{ kind: "rect", minX: 5.12, minY: 1.5, maxX: 7.12, maxY: 3.5 }]);
    expect(selected()).toEqual({ kind: "avoid", index: 0 });
  });

  test("a keep-in goes on the nearest leg around the click and a second click keeps it", () => {
    placeItemAt("keepIn", 4.2, 3, null);
    expect(useEditorStore.getState().waypoints[2].keepIn).toEqual({ kind: "rect", minX: 3.2, minY: 2, maxX: 5.2, maxY: 4 });
    expect(selected()).toEqual({ kind: "keepIn", waypointId: "two" });
    placeItemAt("keepIn", 4, 1, null);
    expect(useEditorStore.getState().waypoints[2].keepIn).toMatchObject({ minX: 3.2 });
  });

  test("a speed zone spans the path around the click as one undo step", () => {
    placeItemAt("speed", 2, 0, null);
    const [zone] = useEditorStore.getState().constraintZones;
    expect(zone).toMatchObject({ startT: 0.15, endT: 0.35 });
    expect(selected()).toEqual({ kind: "zone", id: zone.id });
    useEditorStore.getState().undo();
    expect(useEditorStore.getState().constraintZones).toEqual([]);
  });

  test("a crossing takes the pack's terrain nearest the click, or asks for one without a pack", () => {
    placeItemAt("crossing", 2, 0, null);
    expect(useEditorStore.getState().waypoints[1].crossings).toEqual([{ terrainId: "", allowanceM: 0 }]);
    const doc = usePackStore.getState().addPackToml(PACK_TOML);
    usePackStore.getState().setActivePack(doc.id);
    placeItemAt("crossing", 4, 3, pack());
    expect(useEditorStore.getState().waypoints[2].crossings).toEqual([{ terrainId: "bumpHigh", allowanceM: 0 }]);
    expect(selected()).toEqual({ kind: "crossing", waypointId: "two", index: 0 });
  });

  test("an aim looks at the click from where the route passes it, to the leg's end", () => {
    placeItemAt("aim", 2, 0.4, null);
    const [aim] = useEditorStore.getState().rotTargets;
    expect(aim).toMatchObject({ kind: "aim", segment: 1, at: 0.5, until: 1, aimX: 2, aimY: 0.4 });
    expect(selected()).toEqual({ kind: "rot", id: aim.id });
    useEditorStore.getState().undo();
    expect(useEditorStore.getState().rotTargets).toEqual([]);
  });

  test("a rotation target takes the route's heading where it is placed", () => {
    placeItemAt("rotation", 4.1, 2, null);
    const [target] = useEditorStore.getState().rotTargets;
    expect(target).toMatchObject({ kind: "angle", segment: 2, at: 0.5 });
    expect((target as { rad: number }).rad).toBeCloseTo(Math.PI / 2, 3);
  });

  test("the first marker is a Lock and one after it a Key", () => {
    placeItemAt("lock", 2, 0, null);
    placeItemAt("lock", 4, 2, null);
    expect(useEditorStore.getState().rotTargets.map((r) => [r.kind, r.segment])).toEqual([["lock", 1], ["key", 2]]);
  });

  test("an extension makes the leg's extension custom and keeps one already there", () => {
    placeItemAt("extension", 2, 0, null);
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ extensionMode: "custom", extension: { frontM: 0, backM: 0, leftM: 0, rightM: 0 } });
    useEditorStore.getState().updateWaypoint(2, { extensionMode: "none" });
    placeItemAt("extension", 4, 2, null);
    expect(useEditorStore.getState().waypoints[2].extensionMode).toBe("none");
    expect(selected()).toEqual({ kind: "extension", waypointId: "two" });
  });

  test("an item that rides a leg needs one", () => {
    useEditorStore.setState({ waypoints: waypoints.slice(0, 1) });
    expect(placeItemAt("rotation", 1, 1, null)).toBe(false);
    expect(useEditorStore.getState().rotTargets).toEqual([]);
  });
});

describe("pathItemRows", () => {
  test("lists the pack's defaults, each leg's items in route order, then avoid and speed zones", () => {
    const doc = usePackStore.getState().addPackToml(PACK_TOML);
    usePackStore.getState().setActivePack(doc.id);
    const st = useEditorStore.getState();
    st.updateWaypoint(1, { crossings: [{ terrainId: "bumpLow", allowanceM: 0 }], keepIn: { kind: "zone", id: "protected" },
      extensionMode: "none", events: [{ id: "e", name: "intake", phase: "during" }, { id: "u", name: "", phase: "after" }] });
    st.addRotTarget(2, 0.5, Math.PI / 2);
    st.setAvoidance({ avoidZones: [{ kind: "rect", minX: 0, minY: 0, maxX: 1, maxY: 1 }] });
    st.addZone();
    const zone = useEditorStore.getState().constraintZones[0];
    st.updateZone(zone.id, { maxVel: 1.5, startT: 0.1, endT: 0.9 });
    const rows = pathItemRows(useEditorStore.getState(), pack(), names);
    expect(rows.map((row) => [row.label, row.scope])).toEqual([
      ["Game-pack defaults", "1 region"],
      ["Cross bumpLow", "leg 1"],
      ["Keep-in · protected", "leg 1"],
      ["No extension", "leg 1"],
      ["INTAKE", "leg 1"],
      ["Unassigned command", "leg 1"],
      ["Rotation target · 90°", "leg 2"],
      ["Avoid · Rectangle", "path"],
      ["Speed zone · 1.5 m/s", "legs 1–2"],
    ]);
  });

  test("a Lock lists with the Key that releases it, an unpaired Key on its own, and a differential drive lists no rotation", () => {
    useEditorStore.setState({ rotTargets: [
      { id: "l", kind: "lock", segment: 1, at: 0.2 }, { id: "k", kind: "key", segment: 2, at: 0.5 },
      { id: "k2", kind: "key", segment: 2, at: 0.9 }, { id: "a", kind: "aim", segment: 1, at: 0, until: 1, aimX: 1, aimY: 1 },
    ] });
    const rows = pathItemRows(useEditorStore.getState(), null, names);
    expect(rows.map((row) => [row.label, row.scope])).toEqual([["Aim · custom point", "leg 1"], ["Lock → Key", "leg 1–2"], ["Key", "leg 2"]]);
    expect(pathItemRows(useEditorStore.getState(), null, { ...names, differential: true })).toEqual([]);
  });
});

describe("deletePathItem", () => {
  const setup = () => {
    const st = useEditorStore.getState();
    st.updateWaypoint(1, { crossings: [{ terrainId: "a", allowanceM: 0 }, { terrainId: "b", allowanceM: 0 }],
      keepIn: { kind: "rect", minX: 0, minY: 0, maxX: 1, maxY: 1 }, extensionMode: "custom",
      extension: { frontM: 0.1, backM: 0, leftM: 0, rightM: 0 }, events: [{ id: "e", name: "x", phase: "after" }] });
    st.addRotTarget(1, 0.5, 0);
    st.addZone();
    st.setAvoidance({ avoidZones: [{ kind: "circle", cx: 1, cy: 1, r: 1 }, { kind: "circle", cx: 2, cy: 2, r: 1 }],
      enableZones: ["protected"], disableZones: ["other"] });
    const s = useEditorStore.getState();
    return { rot: s.rotTargets[0].id, zone: s.constraintZones[0].id };
  };

  test.each([
    ["packDefaults", (s: State) => [s.enableZones, s.disableZones], [[], []]],
    ["avoid", (s: State) => s.avoidZones, [{ kind: "circle", cx: 2, cy: 2, r: 1 }]],
    ["keepIn", (s: State) => s.waypoints[1].keepIn, null],
    ["crossing", (s: State) => s.waypoints[1].crossings, [{ terrainId: "a", allowanceM: 0 }]],
    ["extension", (s: State) => [s.waypoints[1].extensionMode, s.waypoints[1].extension], [undefined, undefined]],
    ["command", (s: State) => s.waypoints[1].events, []],
    ["rot", (s: State) => s.rotTargets, []],
    ["zone", (s: State) => s.constraintZones, []],
  ] as const)("removes a %s as one undo step and clears the selection", (kind, read, after) => {
    const ids = setup();
    const item: PathItem = ({
      packDefaults: { kind: "packDefaults" }, avoid: { kind: "avoid", index: 0 }, keepIn: { kind: "keepIn", waypointId: "one" },
      crossing: { kind: "crossing", waypointId: "one", index: 1 }, extension: { kind: "extension", waypointId: "one" },
      command: { kind: "command", index: 1, eventId: "e" }, rot: { kind: "rot", id: ids.rot }, zone: { kind: "zone", id: ids.zone },
    } as const)[kind];
    useEditorStore.getState().selectItem(item);
    const before = structuredClone(read(useEditorStore.getState()));
    deletePathItem(item);
    expect(read(useEditorStore.getState())).toEqual(after);
    expect(selectPathItem(useEditorStore.getState())).toBeNull();
    useEditorStore.getState().undo();
    expect(read(useEditorStore.getState())).toEqual(before);
  });

  test("Delete on the page removes the selected item", () => {
    const { zone } = setup();
    useEditorStore.getState().selectItem({ kind: "zone", id: zone });
    const event = new KeyboardEvent("keydown", { key: "Delete", cancelable: true });
    PATH_DOCUMENT.onKey!(event);
    expect(event.defaultPrevented).toBe(true);
    expect(useEditorStore.getState().constraintZones).toEqual([]);
  });

  test("itemLeg and itemExists follow the item's waypoint by id", () => {
    setup();
    const item: PathItem = { kind: "keepIn", waypointId: "one" };
    expect(itemLeg(useEditorStore.getState(), item)).toBe(1);
    useEditorStore.getState().reorderWaypoint(1, 1);
    expect(itemLeg(useEditorStore.getState(), item)).toBe(2);
    useEditorStore.getState().deleteWaypoint(2);
    expect(itemExists(useEditorStore.getState(), item, null, useEditorStore.getState())).toBe(false);
  });
});
