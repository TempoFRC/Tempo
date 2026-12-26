import { describe, expect, it } from "vitest";
import { blueEnd, fieldFrame, fieldMidpoint, fieldPivot } from "./fieldFrame";
import { cameraTransform, fitFieldCamera, type CameraFrame } from "./fieldCamera";
import { CENTER_LEN, CENTER_WID, centerPack, cornerPack } from "../../features/packs/centerPackFixture";
import { PRESETS } from "../../features/packs/presets";
import { packView } from "../../features/packs/packDoc";
import type { PackShape } from "../../features/packs/packStore";

// a corner-origin pack with no symmetry whose untagged shapes, blue by the
// TOML default, sit mostly in the high-x half.
const CORNER_HIGH_UNTAGGED = `[meta]
name = "Corner asym"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[obstacles]]
id = "a"
shape = "rectangle"
minM = [1.0, 1.0]
maxM = [2.0, 2.0]

[[obstacles]]
id = "b"
shape = "rectangle"
minM = [10.0, 1.0]
maxM = [11.0, 2.0]

[[obstacles]]
id = "c"
shape = "rectangle"
minM = [12.0, 5.0]
maxM = [13.0, 6.0]
`;

const tagged = (id: string, alliance: PackShape["alliance"], x: number): PackShape =>
  ({ id, bucket: "obstacle", alliance, geom: { kind: "rect", minM: [x - 0.5, -0.5], maxM: [x + 0.5, 0.5] } });

describe("a pack's field frame", () => {
  it("puts the field's middle where the origin puts it", () => {
    expect(fieldMidpoint(16, 8)).toEqual([8, 4]);
    expect(fieldMidpoint(16, 8, "alwaysBlue")).toEqual([8, 4]);
    expect(fieldMidpoint(16, 8, "fieldCenter")).toEqual([0, 0]);
    expect(fieldPivot({ fieldLen: 16, fieldWid: 8, origin: "fieldCenter" })).toEqual([0, 0]);
    expect(fieldPivot({ fieldLen: 16, fieldWid: 8, fieldCenter: [7, 4] })).toEqual([7, 4]);
  });

  it("finds blue at low x on the corner-origin field and at high x on its center-origin twin", () => {
    expect(blueEnd(cornerPack())).toBe("low");
    expect(blueEnd(centerPack())).toBe("high");
    expect(fieldFrame(centerPack())).toEqual({ origin: "fieldCenter", blueEnd: "high" });
    expect(fieldFrame(cornerPack())).toEqual({ origin: "alwaysBlue", blueEnd: "low" });
  });

  it("puts blue at low x with no pack, no shapes, or no blue shape off the pivot", () => {
    expect(fieldFrame(null)).toEqual({ origin: "alwaysBlue", blueEnd: "low" });
    expect(blueEnd({ ...centerPack(), shapes: [] })).toBe("low");
    const neutralOnly = centerPack();
    neutralOnly.shapes = neutralOnly.shapes.filter((shape) => shape.alliance !== "blue");
    expect(blueEnd(neutralOnly)).toBe("low");
  });

  it("keeps blue at low x on a corner-origin pack whatever its shapes are tagged", () => {
    const pack = packView(CORNER_HIGH_UNTAGGED)!;
    expect(pack.origin).toBe("alwaysBlue");
    expect(pack.shapes.every((shape) => shape.alliance === "blue")).toBe(true);
    expect(blueEnd(pack)).toBe("low");
    const f: CameraFrame = { width: 1000, height: 600, fieldLen: 16, fieldWid: 8, margin: 10, ...fieldFrame(pack) };
    expect(fitFieldCamera(f, "alliance", "blue").x).toBeCloseTo(4, 12);
  });

  it("counts red-tagged shapes on a center-origin pack as votes for the other end", () => {
    expect(blueEnd({ ...centerPack(), shapes: [tagged("r", "red", -5)] })).toBe("high");
    expect(blueEnd({ ...centerPack(), shapes: [tagged("r", "red", 5), tagged("s", "red", 3)] })).toBe("low");
    expect(blueEnd({ ...centerPack(), shapes: [tagged("b", "blue", 5), tagged("r", "red", -6)] })).toBe("high");
  });

  it("puts blue at low x on a center-origin pack whose tags tie", () => {
    expect(blueEnd({ ...centerPack(), shapes: [tagged("b1", "blue", 5), tagged("b2", "blue", -5)] })).toBe("low");
    expect(blueEnd({ ...centerPack(), shapes: [tagged("b", "blue", 5), tagged("r", "red", 5)] })).toBe("low");
  });

  it("finds blue at low x on the bundled corner packs and at high x on the field center ones", () => {
    expect(PRESETS.filter((pack) => pack.origin === "fieldCenter")).toHaveLength(3);
    for (const pack of PRESETS) expect([pack.id, blueEnd(pack)]).toEqual([pack.id, pack.origin === "fieldCenter" ? "high" : "low"]);
  });
});

describe("the blue-side focus", () => {
  const frame = (pack: ReturnType<typeof centerPack>): CameraFrame => ({ width: 800, height: 800, fieldLen: CENTER_LEN, fieldWid: CENTER_WID,
    margin: 16, ...fieldFrame(pack) });

  it("centers on the quarter of the field the blue shapes are on", () => {
    expect(fitFieldCamera(frame(cornerPack()), "alliance", "blue").x).toBeCloseTo(CENTER_LEN / 4, 12);
    expect(fitFieldCamera(frame(cornerPack()), "alliance", "red").x).toBeCloseTo(3 * CENTER_LEN / 4, 12);
    expect(fitFieldCamera(frame(centerPack()), "alliance", "blue").x).toBeCloseTo(CENTER_LEN / 4, 12);
    expect(fitFieldCamera(frame(centerPack()), "alliance", "red").x).toBeCloseTo(-CENTER_LEN / 4, 12);
  });

  it("frames the center-origin hub on the blue side", () => {
    const f = frame(centerPack());
    const t = cameraTransform(f, fitFieldCamera(f, "alliance", "blue"));
    const [hx] = t.fieldToPx(3.64, 0);
    expect(hx).toBeGreaterThan(0);
    expect(hx).toBeLessThan(800);
    expect(t.fieldToPx(-3.64, 0)[0]).toBeLessThan(0);
    expect(t).toMatchObject({ minX: -CENTER_LEN / 2, maxX: CENTER_LEN / 2, minY: -CENTER_WID / 2, maxY: CENTER_WID / 2 });
  });

  it("keeps the corner-origin focus where it was without a blue end", () => {
    const plain: CameraFrame = { width: 800, height: 800, fieldLen: 16, fieldWid: 8, margin: 16 };
    expect(fitFieldCamera({ ...plain, blueEnd: "low" }, "alliance", "blue")).toEqual(fitFieldCamera(plain, "alliance", "blue"));
    expect(fitFieldCamera({ ...plain, blueEnd: "low" }, "alliance", "red")).toEqual(fitFieldCamera(plain, "alliance", "red"));
  });
});
