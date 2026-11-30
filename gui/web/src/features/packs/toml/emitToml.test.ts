import { describe, it, expect } from "vitest";
import { emitPackToml, mergePaintToRects } from "./emitToml";
import { parsePackToml } from "./parseToml";
import type { GamePack } from "../packStore";

test("mergePaintToRects coalesces adjacent whole cells in a row", () => {
  const rects = mergePaintToRects({ cellM: 1, cells: [{ ix: 0, iy: 0 }, { ix: 1, iy: 0 }, { ix: 3, iy: 0 }] });
  // (0,0)+(1,0) merge into one 2-wide rect; (3,0) is separate
  expect(rects).toContainEqual({ minM: [0, 0], maxM: [2, 1] });
  expect(rects).toContainEqual({ minM: [3, 0], maxM: [4, 1] });
});

test("split quarters become quarter-size rects", () => {
  const rects = mergePaintToRects({ cellM: 2, cells: [{ ix: 0, iy: 0, sub: [true, false, false, false] }] });
  // quarter 0 = lower-left of the [0,0]-[2,2] cell -> [0,0]-[1,1]
  expect(rects).toContainEqual({ minM: [0, 0], maxM: [1, 1] });
});

const pack: GamePack = {
  id: "p", name: "T", year: 2026, version: 1, fieldLen: 16, fieldWid: 8,
  origin: "alwaysBlue", symmetry: "rotational", createdAt: 0, updatedAt: 0,
  shapes: [
    { id: "o1", bucket: "obstacle", alliance: "blue", geom: { kind: "rect", minM: [1, 2], maxM: [3, 4] } },
    { id: "c1", bucket: "obstacle", alliance: "blue", geom: { kind: "circle", centerM: [5, 5], radiusM: 0.5 } },
    { id: "t1", bucket: "terrain", alliance: "blue", geom: { kind: "rect", minM: [6, 0], maxM: [7, 1] } },
    { id: "r1", bucket: "region", alliance: "neutral", geom: { kind: "rect", minM: [0, 0], maxM: [16, 8] }, region: { effect: "avoid" } },
  ],
};

test("emitPackToml escapes quotes/backslashes in string values", () => {
  const p = { ...pack, name: 'My "Field"\\line\nnext', shapes: [{ id: 'a"b', bucket: "obstacle" as const, alliance: "blue" as const, geom: { kind: "rect" as const, minM: [0,0] as [number,number], maxM: [1,1] as [number,number] } }] };
  const toml = emitPackToml(p);
  expect(toml).toContain('name = "My \\"Field\\"\\\\line\\nnext"');
  expect(toml).not.toContain("line\nnext");
  expect(toml).toContain('id = "a\\"b"');
});

test("emitPackToml emits polygon shape + verticesM for poly geom", () => {
  const p = { ...pack, shapes: [{ id: "hex", bucket: "obstacle" as const, alliance: "blue" as const, geom: { kind: "poly" as const, verticesM: [[0,0],[2,0],[1,2]] as [number,number][] } }] };
  const toml = emitPackToml(p);
  expect(toml).toContain('shape = "polygon"');
  expect(toml).toContain('verticesM = [[0, 0], [2, 0], [1, 2]]');
});

test("emitPackToml emits meta/field + each bucket/geom (terrain is geometry-only) + region effect", () => {
  const toml = emitPackToml(pack);
  expect(toml).toContain('[meta]');
  expect(toml).toContain('symmetry = "rotational"');
  expect(toml).not.toContain("fieldCenterM");
  expect(parsePackToml(toml).fieldCenter).toEqual([8, 4]);
  expect(toml).toContain('[[obstacles]]');
  expect(toml).toContain('shape = "rectangle"');
  expect(toml).toContain('shape = "circle"');
  expect(toml).toContain('[[terrain]]');
  expect(toml).not.toContain('heightM');
  expect(toml).not.toContain('maxCrossSpeedMps');
  expect(toml).toContain('[[regions]]');
  expect(toml).toContain('effect = "avoid"');
});

test("emitPackToml omits redundant zero center for fieldCenter packs", () => {
  const p: GamePack = { ...pack, origin: "fieldCenter", fieldCenter: [0, 0], shapes: [] };
  const toml = emitPackToml(p);
  expect(toml).toContain('origin = "fieldCenter"');
  expect(toml).not.toContain("fieldCenterM");
});

test.each([true, false])("emitPackToml preserves explicit region enabled = %s", (enabled) => {
  const region = { effect: "avoid" as const, enabled };
  const toml = emitPackToml({ ...pack, shapes: [{ ...pack.shapes[3], region }] });
  expect(toml).toContain(`enabled = ${enabled}`);
  expect(parsePackToml(toml).shapes[0].region).toEqual(region);
});

test("emitPackToml leaves omitted region enabled at the core default", () => {
  expect(emitPackToml(pack)).not.toContain("enabled =");
});

test.each([{ enabled: "false" }, { enabled: 0 }, { enabled: null }, { enabled: [] }])("emitPackToml rejects non-boolean region enabled %j", ({ enabled }) => {
  const invalid = { ...pack, shapes: [{ ...pack.shapes[3], region: { enabled } }] } as unknown as GamePack;
  expect(() => emitPackToml(invalid)).toThrow(/region\.enabled.*boolean/i);
});

test.each(["obstacle", "terrain"] as const)("emitPackToml rejects region enabled on %s", (bucket) => {
  const invalid: GamePack = { ...pack, shapes: [{ ...pack.shapes[0], bucket, region: { enabled: false } }] };
  expect(() => emitPackToml(invalid)).toThrow(/region is only valid for region shapes/i);
});

test("emitPackToml rejects hostile region effects before TOML publication", () => {
  const hostile = {
    ...pack,
    shapes: [{
      id: "unsafe", bucket: "region", alliance: "neutral",
      geom: { kind: "rect", minM: [0, 0], maxM: [1, 1] },
      region: { effect: 'avoid"\n[[obstacles]]\nid="injected' },
    }],
  } as unknown as GamePack;
  expect(() => emitPackToml(hostile)).toThrow(/region\.effect.*unsupported/i);
});

test("emitPackToml validates shape and image options even when called outside workspace import", () => {
  expect(() => emitPackToml({
    ...pack,
    shapes: [{ ...pack.shapes[0], mirror: "false" }],
  } as unknown as GamePack)).toThrow(/mirror.*boolean/i);
  expect(() => emitPackToml({
    ...pack,
    fieldImage: { dataUrl: "data:image/png;base64,AA==", align: { p0: [0, 0], p1: [1, 1] }, opacity: 2, locked: false },
  })).toThrow(/opacity.*between 0 and 1/i);
  expect(() => emitPackToml({
    ...pack,
    fieldImage: { dataUrl: "data:image/png;base64,AA==", align: { p0: [0, 0], p1: [1, 1] }, opacity: 0.5, locked: "yes" },
  } as unknown as GamePack)).toThrow(/locked.*boolean/i);
});

test("a regular polygon survives the round trip as a regular polygon", () => {
  // Saving the regular-polygon form preserves its authored diameter and the
  // circle the editor draws from that diameter.
  const toml = [
    '[meta]', 'name = "Poly"', "year = 2026", "version = 1", "",
    "[field]", "lengthM = 16.541", "widthM = 8.0693",
    'origin = "alwaysBlue"', 'symmetry = "none"', "",
    "[[obstacles]]", 'id = "hub"', 'shape = "polygon"',
    "sides = 6", "centerM = [8.0, 4.0]", "diameterM = 1.2", "rotationDeg = 30", "",
  ].join("\n");

  const parsed = parsePackToml(toml);
  const shape = parsed.shapes[0];
  expect(shape.geom.kind).toBe("poly");
  if (shape.geom.kind !== "poly") throw new Error("not a polygon");
  expect(shape.geom.verticesM).toHaveLength(6);
  expect(shape.geom.authored).toEqual({ as: "regular", sides: 6, centerM: [8, 4], diameterM: 1.2, rotationDeg: 30 });

  const out = emitPackToml(parsed);
  expect(out).toContain("sides = 6");
  expect(out).toContain("diameterM = 1.2");
  expect(out).not.toContain("verticesM");
  // Parsing the saved text reproduces the same geometry.
  expect(parsePackToml(out).shapes[0].geom).toEqual(shape.geom);
});

test("saves an explicit polygon outline as vertices", () => {
  const toml = [
    '[meta]', 'name = "Poly"', "year = 2026", "version = 1", "",
    "[field]", "lengthM = 16.541", "widthM = 8.0693",
    'origin = "alwaysBlue"', 'symmetry = "none"', "",
    "[[obstacles]]", 'id = "wedge"', 'shape = "polygon"',
    "verticesM = [[1.0, 1.0], [2.0, 1.0], [1.0, 2.0]]", "",
  ].join("\n");
  const out = emitPackToml(parsePackToml(toml));
  expect(out).toContain("verticesM");
  expect(out).not.toContain("sides =");
});

describe("shape rotation", () => {
  const pack = (...shape: string[]) => [
    '[meta]', 'name = "Turn"', "year = 2026", "version = 1", "",
    "[field]", "lengthM = 16.541", "widthM = 8.0693",
    'origin = "alwaysBlue"', 'symmetry = "none"', "",
    "[[obstacles]]", 'id = "s"', ...shape, "",
  ].join("\n");

  it("reads a rotated rectangle as a polygon and saves it as a rectangle with its angle", () => {
    const geom = parsePackToml(pack('shape = "rectangle"', "minM = [3.0, 3.0]", "maxM = [5.0, 5.0]", "rotationDeg = 45")).shapes[0].geom;
    expect(geom.kind).toBe("poly");
    if (geom.kind !== "poly") throw new Error("not a polygon");
    // corners of a turned 2x2 square sit a half-diagonal from its centre.
    for (const [x, y] of geom.verticesM) {
      expect(Math.hypot(x - 4, y - 4)).toBeCloseTo(Math.SQRT2, 9);
    }
    // Saving preserves the authored rectangle form and its rotation.
    const out = emitPackToml(parsePackToml(pack('shape = "rectangle"', "minM = [3.0, 3.0]", "maxM = [5.0, 5.0]", "rotationDeg = 45")));
    expect(out).toContain('shape = "rectangle"');
    expect(out).toContain("rotationDeg = 45");
    expect(out).not.toContain("verticesM");
  });

  it("leaves an unturned rectangle as a rectangle", () => {
    // An omitted or zero rotation retains the axis-aligned rectangle form.
    for (const extra of [[], ["rotationDeg = 0"]]) {
      const geom = parsePackToml(pack('shape = "rectangle"', "minM = [3.0, 3.0]", "maxM = [5.0, 4.0]", ...extra)).shapes[0].geom;
      expect(geom.kind).toBe("rect");
    }
  });

  it("turns an explicit outline about the middle of its extent", () => {
    const geom = parsePackToml(pack('shape = "polygon"', "verticesM = [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]]", "rotationDeg = 90")).shapes[0].geom;
    if (geom.kind !== "poly") throw new Error("not a polygon");
    // A quarter turn of that square about (1, 1) is the same square back.
    // || 0 folds the -0 a quarter turn produces into plain 0.
    const got = geom.verticesM.map(([x, y]) => [Math.round(x * 1e6) || 0, Math.round(y * 1e6) || 0]).sort();
    expect(got).toEqual([[0, 0], [0, 2e6], [2e6, 0], [2e6, 2e6]].sort());
  });

  it("rejects non-zero rotation on a circle", () => {
    expect(() => parsePackToml(pack('shape = "circle"', "centerM = [4.0, 4.0]", "radiusM = 0.5", "rotationDeg = 30")))
      .toThrow(/same at every angle/);
    // A zero angle asks for no turn, so it is accepted.
    expect(parsePackToml(pack('shape = "circle"', "centerM = [4.0, 4.0]", "radiusM = 0.5", "rotationDeg = 0")).shapes[0].geom.kind)
      .toBe("circle");
  });
});

describe("cRectangle places a box by its centre", () => {
  const pack = (...shape: string[]) => [
    '[meta]', 'name = "C"', "year = 2026", "version = 1", "",
    "[field]", "lengthM = 16.541", "widthM = 8.0693",
    'origin = "alwaysBlue"', 'symmetry = "none"', "",
    "[[obstacles]]", 'id = "trenchLeft"', ...shape, "",
  ].join("\n");

  const spec = ['shape = "cRectangle"', "centerM = [4.655, 6.6]", "lengthM = 1.21", "widthM = 0.3"];

  it("means the same box as the corners it replaces", () => {
    const geom = parsePackToml(pack(...spec)).shapes[0].geom;
    if (geom.kind !== "rect") throw new Error("expected a rectangle");
    expect(geom.minM[0]).toBeCloseTo(4.05, 9);
    expect(geom.maxM[0]).toBeCloseTo(5.26, 9);
    expect(geom.minM[1]).toBeCloseTo(6.45, 9);
    expect(geom.maxM[1]).toBeCloseTo(6.75, 9);
  });

  it("saves back as a centre and a size, not as corners", () => {
    // converting would delete the two numbers the author is nudging.
    const out = emitPackToml(parsePackToml(pack(...spec)));
    expect(out).toContain('shape = "cRectangle"');
    expect(out).toContain("lengthM = 1.21");
    expect(out).not.toContain("minM");
    expect(parsePackToml(out).shapes[0].geom).toEqual(parsePackToml(pack(...spec)).shapes[0].geom);
  });

  it("turns like any other box, and still saves as a cRectangle", () => {
    const geom = parsePackToml(pack(...spec, "rotationDeg = 90")).shapes[0].geom;
    expect(geom.kind).toBe("poly");
    const out = emitPackToml(parsePackToml(pack(...spec, "rotationDeg = 90")));
    expect(out).toContain('shape = "cRectangle"');
    expect(out).toContain("rotationDeg = 90");
  });

  it("refuses to borrow the other spelling's keys", () => {
    expect(() => parsePackToml(pack(...spec, "minM = [1.0, 1.0]"))).toThrow(/belong to a rectangle/);
    expect(() => parsePackToml(pack('shape = "rectangle"', "minM = [1.0, 1.0]", "maxM = [2.0, 2.0]", "lengthM = 1.0")))
      .toThrow(/belong to a cRectangle/);
  });

  it("needs a real size", () => {
    expect(() => parsePackToml(pack('shape = "cRectangle"', "centerM = [4.0, 4.0]", "widthM = 0.3")))
      .toThrow(/lengthM/);
    expect(() => parsePackToml(pack('shape = "cRectangle"', "centerM = [4.0, 4.0]", "lengthM = 0", "widthM = 0.3")))
      .toThrow(/lengthM/);
  });
});
