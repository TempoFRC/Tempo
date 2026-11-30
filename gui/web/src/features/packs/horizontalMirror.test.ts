import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { wasmPackageDir } from "../../test/paths";
import { beforeAll, expect, test } from "vitest";
import { parsePackToml } from "./toml/parseToml";
import { emitPackToml } from "./toml/emitToml";
import { packTomlForCore } from "./toml/forCore";
import { resolvedPackShapes } from "./resolveShapes";
import { buildRoutedPlanRequest } from "../../planner/buildRoutedPlanRequest";
import { blockLinesForShape, usePackEditorStore } from "./packEditorStore";
import { PREVIEW_STRIDE, type PackReceipt } from "../../planner/types";
import type { Geom } from "./packStore";

let parseCore: (toml: string) => string;
beforeAll(async () => {
  const generated = await import("@pkg/wasm.js");
  generated.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
  parseCore = generated.parse_pack;
});

const HEADER = `[meta]
name = "Mirrors"
year = 2026
version = 1
[field]
lengthM = 16
widthM = 8
origin = "alwaysBlue"
symmetry = "rotational"
`;
const ELEMENT = `[[terrain]]
id = "bumpLeft"
shape = "rectangle"
minM = [4, 5]
maxM = [5, 7]
mirrorH = "bumpRight"
`;
const TOML = HEADER + ELEMENT;

function core(toml: string): PackReceipt {
  return JSON.parse(parseCore(packTomlForCore(toml))) as PackReceipt;
}

function wireShape(geom: Geom) {
  if (geom.kind === "rect") return { kind: "rect", min: geom.minM, max: geom.maxM };
  if (geom.kind === "circle") return { kind: "circle", c: geom.centerM, r: geom.radiusM };
  return { kind: "poly", pts: geom.verticesM };
}

test("mirrorH remains one authored block through parse and export", () => {
  const parsed = parsePackToml(TOML);
  const authored = JSON.stringify(parsed);
  expect(resolvedPackShapes(parsed)).toHaveLength(4);
  expect(JSON.stringify(parsed)).toBe(authored);
  expect(parsed.shapes).toHaveLength(1);
  expect(parsed.shapes[0]).toMatchObject({ id: "bumpLeft", mirrorH: "bumpRight" });
  const exported = emitPackToml(parsed);
  expect(exported).toContain('mirrorH = "bumpRight"');
  expect(exported.match(/\[\[terrain\]\]/g)).toHaveLength(1);
  expect(core(exported).shapes).toEqual(core(TOML).shapes);
});

test("mirrorH derives exact rectangle coordinates in the real wasm parser", () => {
  expect(core(TOML).shapes.map(({ id, alliance, shape }) => ({ id, alliance, shape }))).toEqual([
    { id: "bumpLeft", alliance: "Blue", shape: { kind: "rect", min: [4, 5], max: [5, 7] } },
    { id: "bumpRight", alliance: "Blue", shape: { kind: "rect", min: [4, 1], max: [5, 3] } },
    { id: "bumpLeft", alliance: "Red", shape: { kind: "rect", min: [11, 1], max: [12, 3] } },
    { id: "bumpRight", alliance: "Red", shape: { kind: "rect", min: [11, 5], max: [12, 7] } },
  ]);
});

test("the planner routes around a generated bump and crosses it when its new id is requested", async () => {
  const generated = await import("@pkg/wasm.js");
  const handle = new generated.PackHandle(TOML, 0.15);
  try {
    for (const crossing of [false, true]) {
      const request = buildRoutedPlanRequest({
        waypoints: [
          { x: 3, y: 2, heading: { fixedRad: 0 } },
          { x: 6, y: 2, heading: "any", ...(crossing ? { crossings: [
            { terrainId: "bumpRight", allowanceM: 0, target: { xM: 4.5, yM: 2 } },
          ] } : {}) },
        ],
        maxV: 2, maxA: 2, maxC: 2,
      }, 1000);
      const samples = generated.plan_preview_routed(handle, JSON.stringify(request));
      expect(samples.length).toBeGreaterThan(PREVIEW_STRIDE);
      let nearest = Infinity;
      for (let i = 0; i < samples.length; i += PREVIEW_STRIDE) {
        const x = samples[i + 1], y = samples[i + 2];
        nearest = Math.min(nearest, Math.hypot(x - 4.5, y - 2));
        if (!crossing) expect(x > 4 && x < 5 && y > 1 && y < 3).toBe(false);
      }
      if (crossing) expect(nearest).toBeLessThan(0.03);
      else expect(nearest).toBeGreaterThan(0.5);
    }
  } finally {
    handle.free();
  }
});

const GEOMETRIES = [
  'shape = "rectangle"\nminM = [3, 1]\nmaxM = [5, 2]',
  'shape = "circle"\ncenterM = [3, 1]\nradiusM = 0.5',
  'shape = "rectangle"\nminM = [3, 1]\nmaxM = [5, 2]\nrotationDeg = 20',
  'shape = "cRectangle"\ncenterM = [3, 1]\nlengthM = 1\nwidthM = 0.5\nrotationDeg = -15',
  'shape = "polygon"\nverticesM = [[2, 1], [3, 1], [2.5, 2]]',
  'shape = "polygon"\nsides = 5\ncenterM = [3, 1]\ndiameterM = 0.5\nrotationDeg = 30',
];

test.each(["rotational", "mirror", "none"])("rendered %s copies match the real core for every shape and alliance", (symmetry) => {
  for (const geometry of GEOMETRIES) {
    for (const alliance of ["blue", "red", "neutral"]) {
      for (const origin of ["alwaysBlue", "fieldCenter"]) {
        const header = HEADER.replace('"rotational"', `"${symmetry}"`).replace('"alwaysBlue"', `"${origin}"`);
        const source = `${header}[[terrain]]\nid = "left"\n${geometry}\nalliance = "${alliance}"\nmirrorH = "right"\n`;
        const drawn = resolvedPackShapes(parsePackToml(source)).map((shape) => ({
          id: shape.id, alliance: shape.alliance.toLowerCase(), shape: wireShape(shape.geom),
        }));
        const native = core(source).shapes.map(({ id, alliance: a, shape }) => ({ id, alliance: a?.toLowerCase(), shape }));
        expect(drawn, `${symmetry} ${origin} ${alliance} ${geometry}`).toEqual(native);
      }
    }
  }
});

test("mirrorH is preserved with inch dimensions and editor slash comments", () => {
  const source = TOML.replace('minM = [4, 5]', 'minIn = [40, 50]')
    .replace('maxM = [5, 7]', 'maxIn = [50, 70]')
    .replace('mirrorH = "bumpRight"', 'mirrorH = "bumpRight" // same alliance');
  expect(packTomlForCore(source)).toContain('mirrorH = "bumpRight" #  same alliance');
  expect(core(source).shapes).toHaveLength(4);
  expect(core(emitPackToml(parsePackToml(source))).shapes).toEqual(core(source).shapes);
});

test.each(['""', '"  "', '"bumpLeft"', "true", "42", '["right"]'])("mirrorH rejects invalid target %s", (target) => {
  const source = TOML.replace('mirrorH = "bumpRight"', `mirrorH = ${target}`);
  expect(() => parsePackToml(source)).toThrow(/mirrorH/);
  expect(() => core(source)).toThrow();
});

test("structured export validates and escapes mirrorH names", () => {
  const pack = parsePackToml(TOML);
  pack.shapes[0].mirrorH = 'right "quoted"';
  const exported = emitPackToml(pack);
  expect(parsePackToml(exported).shapes[0].mirrorH).toBe('right "quoted"');
  expect(core(exported).shapes[1].id).toBe('right "quoted"');
  expect(blockLinesForShape(exported, 'right "quoted"')).not.toBeNull();
  pack.shapes[0].mirrorH = "";
  expect(() => emitPackToml(pack)).toThrow(/mirrorH/);
});

test("mirrorH rejects authored and generated duplicate names regardless of table order", () => {
  for (const other of [
    ELEMENT.replace('id = "bumpLeft"', 'id = "bumpRight"').replace('mirrorH = "bumpRight"', ""),
    ELEMENT.replace('id = "bumpLeft"', 'id = "another"'),
  ]) {
    for (const source of [HEADER + ELEMENT + other, HEADER + other + ELEMENT]) {
      expect(() => parsePackToml(source)).toThrow(/bumpRight/);
      expect(() => core(source)).toThrow();
    }
  }
});

test("an explicit red copy overrides alliance derivation for a mirrorH target", () => {
  const source = TOML + ELEMENT.replace('id = "bumpLeft"', 'id = "bumpRight"')
    .replace('mirrorH = "bumpRight"', 'alliance = "red"')
    .replace('minM = [4, 5]', 'minM = [10, 5]').replace('maxM = [5, 7]', 'maxM = [11, 7]');
  expect(core(source).shapes).toHaveLength(4);
  const drawn = resolvedPackShapes(parsePackToml(source));
  expect(drawn).toHaveLength(4);
  expect(drawn.find(({ id, alliance }) => id === "bumpRight" && alliance === "red")?.geom)
    .toEqual({ kind: "rect", minM: [10, 5], maxM: [11, 7] });
});

test.each(["obstacles", "terrain", "regions"])("resolved %s names and custom field center match the core without synthetic suffixes", (bucket) => {
  const source = TOML.replace('symmetry = "rotational"', 'symmetry = "rotational"\nfieldCenterM = [8.1, 4.1]')
    .replace("[[terrain]]", `[[${bucket}]]`).replaceAll('"bumpLeft"', '"bump~twin"');
  const resolved = resolvedPackShapes(parsePackToml(source)).map(({ id, alliance, geom }) => ({
    id, alliance, shape: wireShape(geom),
  }));
  const native = core(source).shapes.map(({ id, alliance, shape }) => ({ id, alliance: alliance?.toLowerCase(), shape }));
  expect(resolved).toEqual(native);
});

test("clicking a mirrorH copy locates the source block and undo restores its declaration", () => {
  expect(blockLinesForShape(TOML, "bumpRight")).toEqual(blockLinesForShape(TOML, "bumpLeft"));
  expect(blockLinesForShape(TOML, "bumpRight")).not.toBeNull();
  usePackEditorStore.getState().load({ id: "mirror-test", toml: TOML, createdAt: 0, updatedAt: 0 });
  usePackEditorStore.getState().setToml(TOML.replace('mirrorH = "bumpRight"', '# mirrorH = "bumpRight"'));
  expect(core(usePackEditorStore.getState().toml).shapes).toHaveLength(2);
  usePackEditorStore.getState().undo();
  expect(core(usePackEditorStore.getState().toml).shapes).toHaveLength(4);
  usePackEditorStore.getState().redo();
  expect(blockLinesForShape(usePackEditorStore.getState().toml, "bumpRight")).toBeNull();
});

test("mirrorH text inside a note does not claim another element's copy", () => {
  const note = ELEMENT.replace('id = "bumpLeft"', 'id = "withNote"')
    .replace('mirrorH = "bumpRight"', 'note = """\nmirrorH = "bumpRight"\n"""');
  const source = HEADER + note + ELEMENT;
  expect(core(source).shapes).toHaveLength(6);
  expect(blockLinesForShape(source, "bumpRight")).toEqual(blockLinesForShape(source, "bumpLeft"));
});
