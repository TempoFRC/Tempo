import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { wasmPackageDir } from "../../../test/paths";
import { beforeAll, expect, test } from "vitest";
import { packTomlForCore } from "./forCore";
import { parsePackToml } from "./parseToml";
import { REFERENCE } from "./packReference";
import type { PackReceipt } from "../../../planner/types";

const META = '[meta]\nname = "Reference test"\nyear = 2027\nversion = 1\n';
const FIELD = '[field]\nlengthM = 16.541\nwidthM = 8.0693\norigin = "alwaysBlue"\nsymmetry = "rotational"\n';
const ELEMENT_KEYS = ["id", "shape", "rotationDeg", "alliance", "mirror", "mirrorH", "note"];
const REQUIRED_EXAMPLE_KEYS: Record<string, string[]> = {
  meta: ["name", "year", "version", "tempoVersion", "fieldImage", "fieldImageCorners"],
  field: ["lengthM", "widthM", "origin", "symmetry", "fieldCenterM", "lengthIn", "widthIn", "fieldCenterIn"],
  obstacles: ELEMENT_KEYS,
  terrain: ELEMENT_KEYS,
  regions: [...ELEMENT_KEYS, "effect", "enabled"],
  rectangle: ["shape", "minM", "maxM"],
  circle: ["shape", "centerM", "radiusM"],
  polygon: ["shape", "verticesM"],
  "c-rectangle": ["shape", "centerM", "lengthM", "widthM"],
  rotation: ["shape", "minM", "maxM", "rotationDeg"],
  "regular-polygon": ["shape", "sides", "centerM", "diameterM", "rotationDeg"],
};

let parseCore: (toml: string) => string;

beforeAll(async () => {
  const generated = await import("@pkg/wasm.js");
  generated.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
  parseCore = generated.parse_pack;
});

function example(id: string): string {
  const snippet = REFERENCE.find((section) => section.id === id)?.snippet;
  expect(snippet, `${id} has an example`).toBeTruthy();
  return snippet!;
}

function withPackContext(snippet: string): string {
  if (/^\[meta\]$/m.test(snippet)) return /^\[field\]$/m.test(snippet) ? snippet : `${snippet}\n${FIELD}`;
  if (/^\[field\]$/m.test(snippet)) return `${META}\n${snippet}`;
  const block = /^\[\[(?:obstacles|terrain|regions)\]\]$/m.test(snippet)
    ? snippet
    : `[[obstacles]]\nid = "example"\n${snippet}`;
  return `${META}\n${FIELD}\n${block}`;
}

function overlay(snippet: string) {
  return JSON.parse(parseCore(packTomlForCore(withPackContext(snippet)))) as PackReceipt;
}

test.each(REFERENCE)("$label includes an assignment for every field it documents", (section) => {
  const snippet = example(section.id);
  const keys = new Set([...(section.keys?.map(({ key }) => key) ?? []), ...(REQUIRED_EXAMPLE_KEYS[section.id] ?? [])]);
  for (const key of keys) {
    expect(snippet, `${section.label}: ${key}`).toMatch(new RegExp(`^(?:# )?${key}\\s*=`, "m"));
  }
});

test.each(REFERENCE)("$label example loads in the editor and the real wasm parser", (section) => {
  const snippet = example(section.id);
  expect(() => parsePackToml(withPackContext(snippet))).not.toThrow();
  expect(() => overlay(snippet)).not.toThrow();
});

test.each(["obstacles", "terrain", "regions"])("%s lists the shared element options", (id) => {
  const fields = REFERENCE.find((section) => section.id === id)!.keys!.map(({ key }) => key);
  expect(fields).toEqual(expect.arrayContaining(ELEMENT_KEYS));
});

test("field settings show distinct inch alternatives without duplicate measurements", () => {
  const snippet = example("field");
  const alternatives = ["lengthIn", "widthIn", "fieldCenterIn"];
  const fields = REFERENCE.find((section) => section.id === "field")!.keys!.map(({ key }) => key);
  expect(fields).toEqual(expect.arrayContaining(alternatives));
  for (const key of alternatives) expect(snippet).toMatch(new RegExp(`^# ${key} =`, "m"));
  const inches = snippet
    .replace(/^(lengthM|widthM|fieldCenterM) =.*\n/gm, "")
    .replace(/^# (lengthIn|widthIn|fieldCenterIn) =/gm, "$1 =");
  const parsed = overlay(inches);
  const editable = parsePackToml(withPackContext(inches));
  expect(parsed.length).toBe(editable.fieldLen);
  expect(parsed.width).toBe(editable.fieldWid);
  parsed.fieldCenter.forEach((value, index) => expect(value).toBe(editable.fieldCenter![index]));
  expect(parsed.length).toBeGreaterThan(0);
  expect(parsed.width).toBeGreaterThan(0);
  const duplicate = snippet.replace(/^# lengthIn =/m, "lengthIn =");
  expect(() => parsePackToml(withPackContext(duplicate))).toThrow(/same measurement twice/);
  expect(() => overlay(duplicate)).toThrow();
});

test("the alternate field-center origin uses zero as its symmetry pivot", () => {
  const centered = example("field")
    .replace(/^origin = "alwaysBlue"\n/m, "")
    .replace(/^fieldCenterM =.*\n/m, "")
    .replace(/^# origin =/m, "origin =");
  expect(parsePackToml(withPackContext(centered)).origin).toBe("fieldCenter");
  expect(overlay(centered).fieldCenter).toEqual([0, 0]);
});

test("the pack structure example includes all three element groups", () => {
  expect([...new Set(parsePackToml(example("shape")).shapes.map(({ bucket }) => bucket))])
    .toEqual(["obstacle", "terrain", "region"]);
  const parsed = overlay(example("shape"));
  expect(parsed.shapes.map(({ cat }) => cat)).toEqual(["obstacle", "obstacle", "terrain", "terrain", "zone", "zone"]);
});

test("the field-bounds example's derived copy matches its annotated coordinates", () => {
  const parsed = overlay(example("bounds"));
  expect(parsed.shapes).toHaveLength(2);
  expect(parsed.shapes.find(({ alliance }) => alliance === "Red")?.shape)
    .toEqual({ kind: "rect", min: [13, 5], max: [15, 7] });
});

test("the duplicate-ID example keeps the explicit red obstacle and the separate region namespace", () => {
  const parsed = overlay(example("ids"));
  const obstacles = parsed.shapes.filter(({ cat }) => cat === "obstacle");
  expect(obstacles.map(({ id, alliance }) => [id, alliance])).toEqual([["tower", "Blue"], ["tower", "Red"]]);
  expect(obstacles[1].shape).toEqual({ kind: "rect", min: [13, 5], max: [14, 6] });
  expect(parsed.shapes.filter(({ cat }) => cat === "zone")).toHaveLength(2);
});

test("the limits example counts derived terrain and avoid regions separately", () => {
  const parsed = overlay(example("limits"));
  expect(parsed.shapes.map(({ cat, alliance }) => [cat, alliance])).toEqual([
    ["terrain", "Blue"], ["terrain", "Red"], ["avoid", "Blue"], ["avoid", "Red"],
  ]);
});

test("the same-alliance example creates both bumps on each alliance", () => {
  expect(overlay(example("horizontal-mirror")).shapes.map(({ id, alliance }) => [id, alliance])).toEqual([
    ["bumpLeft", "Blue"], ["bumpRight", "Blue"], ["bumpLeft", "Red"], ["bumpRight", "Red"],
  ]);
});

test.each([
  { symmetry: "rotational", code: 0, min: [13, 6], max: [14, 7] },
  { symmetry: "mirror", code: 1, min: [13, 1], max: [14, 2] },
  { symmetry: "none", code: 2, min: null, max: null },
])("the $symmetry example produces its documented red geometry", ({ symmetry, code, min, max }) => {
  const snippet = example("symmetry").replace('symmetry = "rotational"', `symmetry = "${symmetry}"`);
  expect(parsePackToml(withPackContext(snippet)).symmetry).toBe(symmetry);
  const parsed = overlay(snippet);
  expect(parsed.symmetry).toBe(code);
  expect(parsed.shapes).toHaveLength(symmetry === "none" ? 1 : 2);
  const red = parsed.shapes.find(({ alliance }) => alliance === "Red");
  if (symmetry === "none") expect(red).toBeUndefined();
  else {
    expect(red?.id).toBe("tower");
    expect(red?.shape).toEqual({ kind: "rect", min, max });
  }
});
