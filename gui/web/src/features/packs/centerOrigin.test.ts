// the editor's helpers that place things on the field take the active pack's
// origin: on a center-origin pack the field runs from (-L/2, -W/2) to
// (+L/2, +W/2), and on a corner-origin pack from (0, 0) to (L, W) as before.
import { afterEach, beforeEach, describe, expect, it } from "vitest";
import { activePackOrigin, bundledFieldImage, defaultFieldImage, packDocFromGamePack, usePackStore, type GamePack } from "./packStore";
import { selectDerivedOrigin } from "./packEditorStore";
import { emitPackToml } from "./toml/emitToml";
import { CENTER_LEN, CENTER_WID, centerPack, cornerPack } from "./centerPackFixture";
import { alignFromFieldCorners } from "./images/fieldCalibration";
import { BUILTIN_FIELD_2026_CORNERS } from "./images/fieldImages";
import { useEditorStore } from "../paths/pathEditorStore";
import { addWaypointAfterSelection } from "../paths/WaypointList";
import { defaultRegion } from "../paths/RegionSourceSelect";
import { pathRoute } from "../autos/pathRoute";
import { pointInAlliance, pathInAlliance } from "../../planner/allianceFrame";
import { thumbTransform } from "../home/FieldThumb";
import type { PathProject } from "../../workspace/projectStore";

const activate = (pack: GamePack) => usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
const halfL = CENTER_LEN / 2, halfW = CENTER_WID / 2;

beforeEach(() => {
  usePackStore.setState(usePackStore.getInitialState(), true);
  useEditorStore.setState({ ...useEditorStore.getInitialState(), fieldLen: CENTER_LEN, fieldWid: CENTER_WID }, true);
});
afterEach(() => usePackStore.setState(usePackStore.getInitialState(), true));

describe("the active pack's origin", () => {
  it("is the corner origin with no pack, and the pack's own otherwise", () => {
    expect(activePackOrigin()).toBe("alwaysBlue");
    activate(cornerPack());
    expect(activePackOrigin()).toBe("alwaysBlue");
    activate(centerPack());
    expect(activePackOrigin()).toBe("fieldCenter");
  });

  it("is read from the TOML the pack editor last parsed", () => {
    expect(selectDerivedOrigin({ derivedToml: null })).toBe("alwaysBlue");
    expect(selectDerivedOrigin({ derivedToml: emitPackToml(cornerPack()) })).toBe("alwaysBlue");
    expect(selectDerivedOrigin({ derivedToml: emitPackToml(centerPack()) })).toBe("fieldCenter");
    expect(selectDerivedOrigin({ derivedToml: "not a pack" })).toBe("alwaysBlue");
  });
});

describe("a new waypoint", () => {
  const extend = (x0: number, y0: number, x1: number, y1: number) => {
    useEditorStore.setState({ waypoints: [
      { id: "a", x: x0, y: y0, heading: { fixedRad: 0 } }, { id: "b", x: x1, y: y1, heading: "any" },
    ] });
    addWaypointAfterSelection();
    return useEditorStore.getState().waypoints[2];
  };

  it("continues into negative coordinates on a center-origin pack", () => {
    activate(centerPack());
    expect(extend(-2, -1, -3, -1)).toMatchObject({ x: -4, y: -1 });
  });

  it("stays 0.3 m inside each edge of a center-origin field", () => {
    activate(centerPack());
    const low = extend(-halfL + 1, -halfW + 0.1, -halfL + 0.1, -halfW + 0.1);
    // stored positions keep millimetres.
    expect(low.x).toBeCloseTo(-halfL + 0.3, 2);
    expect(low.y).toBeCloseTo(-halfW + 0.3, 2);
    const high = extend(halfL - 1, halfW - 0.1, halfL - 0.1, halfW - 0.1);
    expect(high.x).toBeCloseTo(halfL - 0.3, 2);
    expect(high.y).toBeCloseTo(halfW - 0.3, 2);
  });

  it("keeps the corner-origin clamp", () => {
    activate(cornerPack());
    const low = extend(1, 0.1, 0.1, 0.1);
    expect(low.x).toBeCloseTo(0.3, 2);
    expect(low.y).toBeCloseTo(0.3, 2);
  });
});

describe("a new region", () => {
  const editorField = () => useEditorStore.getState();
  it("starts at the middle of a center-origin field, and a keep-in covers it", () => {
    activate(centerPack());
    expect(defaultRegion("rect")).toEqual({ kind: "rect", minX: -1, minY: -1, maxX: 1, maxY: 1 });
    expect(defaultRegion("circle")).toEqual({ kind: "circle", cx: 0, cy: 0, r: 1 });
    expect(defaultRegion("square")).toEqual({ kind: "square", cx: 0, cy: 0, side: 2 });
    const { fieldLen, fieldWid } = editorField();
    expect(defaultRegion("rect", true)).toEqual({ kind: "rect", minX: -fieldLen / 2, minY: -fieldWid / 2, maxX: fieldLen / 2, maxY: fieldWid / 2 });
  });

  it("starts at the middle of a corner-origin field", () => {
    activate(cornerPack());
    const { fieldLen, fieldWid } = editorField();
    expect(defaultRegion("rect", true)).toEqual({ kind: "rect", minX: 0, minY: 0, maxX: fieldLen, maxY: fieldWid });
    expect(defaultRegion("circle")).toEqual({ kind: "circle", cx: fieldLen / 2, cy: fieldWid / 2, r: 1 });
  });
});

describe("the alliance flip without a declared field center", () => {
  it("turns about (0, 0) on a center-origin field and about (L/2, W/2) on a corner-origin one", () => {
    const geometry = { fieldLen: CENTER_LEN, fieldWid: CENTER_WID };
    expect(pointInAlliance({ x: 5, y: -1 }, "blue", "red", { ...geometry, origin: "fieldCenter" })).toEqual({ x: -5, y: 1 });
    expect(pointInAlliance({ x: 5, y: -1 }, "blue", "red", { ...geometry, origin: "alwaysBlue" })).toEqual({ x: CENTER_LEN - 5, y: CENTER_WID + 1 });
    expect(pointInAlliance({ x: 5, y: -1 }, "blue", "red", geometry)).toEqual({ x: CENTER_LEN - 5, y: CENTER_WID + 1 });
  });

  it("reads a path's own alliance origin as the corner origin", () => {
    const path: PathProject = { id: "p", name: "p", origin: "blue", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 3, maxA: 3, maxC: 3,
      waypoints: [{ x: 1, y: 2, heading: { fixedRad: 0 } }, { x: 3, y: 2, heading: "any" }] };
    expect(pathInAlliance(path, "red").waypoints.map(({ x, y }) => [x, y])).toEqual([[15, 6], [13, 6]]);
  });

  it("gives the route check the active pack's origin", () => {
    activate(centerPack());
    const path: PathProject = { id: "p", name: "p", createdAt: 0, updatedAt: 0, fieldLen: CENTER_LEN, fieldWid: CENTER_WID, maxV: 3, maxA: 3, maxC: 3,
      waypoints: [{ x: 6, y: 1, heading: { fixedRad: Math.PI } }, { x: 5, y: -1, heading: "any" }] };
    const route = pathRoute(path)!;
    expect(route.allianceGeometry).toEqual({ fieldLen: CENTER_LEN, fieldWid: CENTER_WID, origin: "fieldCenter" });
    expect(pointInAlliance({ x: 6, y: 1 }, "blue", "red", route.allianceGeometry!)).toEqual({ x: -6, y: -1 });
  });
});

describe("the bundled field image", () => {
  it("is offered to a corner-origin pack and not to a center-origin one", () => {
    expect(bundledFieldImage(CENTER_LEN, CENTER_WID)).toEqual(defaultFieldImage(CENTER_LEN, CENTER_WID));
    expect(defaultFieldImage(CENTER_LEN, CENTER_WID).align).toEqual(alignFromFieldCorners(BUILTIN_FIELD_2026_CORNERS, CENTER_LEN, CENTER_WID));
    expect(bundledFieldImage(CENTER_LEN, CENTER_WID, "fieldCenter")).toBeNull();
  });

  it("does not go on a center-origin pack added from TOML, whose blue wall it could not know", () => {
    expect(usePackStore.getState().addPackToml(emitPackToml(centerPack())).fieldImage).toBeNull();
    expect(usePackStore.getState().addPackToml(emitPackToml(cornerPack())).fieldImage?.align)
      .toEqual(defaultFieldImage(CENTER_LEN, CENTER_WID).align);
  });
});

describe("a thumbnail", () => {
  it("draws a center-origin field around (0, 0) and a corner-origin one from (0, 0)", () => {
    const center = thumbTransform(216, 116, 16, 8, "fieldCenter");
    expect(center.fieldToPx(0, 0)).toEqual([108, 58]);
    expect(center).toMatchObject({ minX: -8, maxX: 8, minY: -4, maxY: 4, scale: 12.5 });
    const corner = thumbTransform(216, 116, 16, 8);
    expect(corner.fieldToPx(0, 0)).toEqual([8, 108]);
    expect(corner.fieldToPx(8, 4)).toEqual([108, 58]);
    expect(corner).toMatchObject({ minX: 0, maxX: 16, minY: 0, maxY: 8 });
  });
});
