// a REBUILT 2026 field written in a center-origin frame turned a half turn from
// the shipped pack (x' = L/2 - x, y' = W/2 - y), so its blue structures sit at
// +x, and the same field in the shipped corner frame. Tests use the pair to
// show that each view places the field by the pack's origin and finds blue
// from its tagged shapes.
import type { GamePack, PackShape } from "./packStore";

export const CENTER_LEN = 16.541;
export const CENTER_WID = 8.0693;

const rect = (id: string, bucket: PackShape["bucket"], alliance: PackShape["alliance"],
  minM: [number, number], maxM: [number, number]): PackShape => ({ id, bucket, alliance, geom: { kind: "rect", minM, maxM } });

const CENTER_SHAPES: PackShape[] = [
  rect("hub", "obstacle", "blue", [3.0455, -0.59835], [4.2405, 0.59865]),
  rect("tower", "obstacle", "blue", [7.1455, -0.36535], [7.2705, 0.93465]),
  rect("depot", "terrain", "blue", [7.5885, -2.46535], [8.2705, -1.39535]),
  rect("neutralZone", "region", "neutral", [-3.0414, -4.03465], [3.0414, 4.03465]),
  rect("allianceZone", "region", "blue", [4.2487, -4.03465], [8.2705, 4.03465]),
];

/** the shape turned a half turn into the corner frame: x = L/2 - x', y = W/2 - y'. */
const toCorner = (shape: PackShape): PackShape => {
  if (shape.geom.kind !== "rect") return shape;
  const { minM, maxM } = shape.geom;
  return { ...shape, geom: { kind: "rect",
    minM: [CENTER_LEN / 2 - maxM[0], CENTER_WID / 2 - maxM[1]],
    maxM: [CENTER_LEN / 2 - minM[0], CENTER_WID / 2 - minM[1]] } };
};

const base = {
  name: "REBUILT 2026", year: 2026, version: 1 as const, fieldLen: CENTER_LEN, fieldWid: CENTER_WID,
  symmetry: "rotational" as const, createdAt: 0, updatedAt: 0,
};

/** the center-origin pack, blue at +x. */
export const centerPack = (): GamePack => ({ ...base, id: "center", origin: "fieldCenter", fieldCenter: [0, 0],
  shapes: CENTER_SHAPES.map((shape) => structuredClone(shape)) });

/** its corner-origin twin, blue at low x. */
export const cornerPack = (): GamePack => ({ ...base, id: "corner", origin: "alwaysBlue", fieldCenter: [CENTER_LEN / 2, CENTER_WID / 2],
  shapes: CENTER_SHAPES.map(toCorner) });
