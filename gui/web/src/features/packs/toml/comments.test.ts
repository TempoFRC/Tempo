import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { wasmPackageDir } from "../../../test/paths";
import { beforeAll, expect, test } from "vitest";
import { parsePackToml } from "./parseToml";
import { packTomlForCore } from "./forCore";
import { normalizeTomlComments } from "./tomlSyntax";
import { packView } from "../packDoc";
import { usePackStore } from "../packStore";
import type { PackReceipt } from "../../../planner/types";

const FIELD = '[meta]\nname = "Comments"\nyear = 2026\nversion = 1\n[field]\nlengthM = 16\nwidthM = 8\norigin = "alwaysBlue"\nsymmetry = "none"\n';
const BLOCK = '[[obstacles]]\nid = "wall"\nshape = "rectangle"\nminM = [1, 1]\nmaxM = [2, 2]\n';
let parseCore: (toml: string) => string;

beforeAll(async () => {
  const generated = await import("@pkg/wasm.js");
  generated.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
  parseCore = generated.parse_pack;
});

test.each(["#", "//"])("%s comments remove whole shapes from editor, thumbnails, active packs, and wasm", marker => {
  const commented = FIELD + BLOCK.replace(/^(?=.)/gm, `${marker} `);
  expect(parsePackToml(commented).shapes).toEqual([]);
  expect(packView(commented)?.shapes).toEqual([]);
  usePackStore.setState({ packs: { field: { id: "field", toml: commented, createdAt: 0, updatedAt: 0 } }, activePackId: "field" });
  const active = usePackStore.getState().getActivePackToml()!;
  expect((JSON.parse(parseCore(active)) as PackReceipt).shapes).toEqual([]);
  expect((JSON.parse(parseCore(packTomlForCore(FIELD + BLOCK))) as PackReceipt).shapes).toHaveLength(1);
});

test("slash comments are accepted after headers, values, and multiline array entries", () => {
  const source = FIELD.replace('[meta]', '[meta] // details').replace('[field]', '[field] // field')
    + '[[obstacles]] // polygon\nid = "poly" // name\nshape = "polygon"\nverticesM = [\n [1, 1], // first\n [3, 1], # second\n [2, 3], // third\n] // end\n';
  expect(parsePackToml(source).shapes[0].geom).toEqual({ kind: "poly", verticesM: [[1, 1], [3, 1], [2, 3]] });
  const receipt = JSON.parse(parseCore(packTomlForCore(source))) as PackReceipt;
  expect(receipt.shapes).toHaveLength(1);
});

test("commented headers retain metadata and inch conversion without scaling numbers inside comments", () => {
  const source = FIELD.replace('[meta]', '[meta] // details')
    .replace('[field]', 'fieldImage = "/fields/example.png" // image 2026\n[field] // dimensions')
    .replace('lengthM = 16', 'lengthIn = 600 // 600 inches')
    .replace('widthM = 8', 'widthIn = 300 # 300 inches');
  const converted = packTomlForCore(source);
  expect(converted).toContain('# fieldImage = "/fields/example.png" #  image 2026');
  expect(converted).toContain('lengthM = 15.24 #  600 inches');
  expect(converted).toContain('widthM = 7.62 # 300 inches');
  expect(converted.split('\n')).toHaveLength(source.split('\n').length);
  const receipt = JSON.parse(parseCore(converted)) as PackReceipt;
  expect(receipt.length).toBeCloseTo(parsePackToml(source).fieldLen);
  expect(receipt.width).toBeCloseTo(parsePackToml(source).fieldWid);
});

test("exported comments are accepted as standard TOML without changing string contents", () => {
  const source = FIELD.replace('"Comments"', '"https://example.com/#field"') + '// hidden\n' + BLOCK.replace(/^(?=.)/gm, '// ');
  const exported = normalizeTomlComments(source);
  expect(exported).toContain('"https://example.com/#field"');
  expect(exported).not.toMatch(/^\s*\/\//m);
  expect((JSON.parse(parseCore(exported)) as PackReceipt).shapes).toEqual([]);
  expect(parsePackToml(source).name).toBe('https://example.com/#field');
});

test("parse errors still identify the authored line after slash comments", () => {
  const source = FIELD + '// first\n// second\n[[obstacles]]\nid = "wall"\nshape = "circle"\ncenterM = [1, 2]\nradiusM = nope\n';
  const line = source.split('\n').findIndex(line => line.startsWith('radiusM')) + 1;
  expect(() => parseCore(packTomlForCore(source))).toThrow(new RegExp(`line ${line}\\b`));
  expect(() => parsePackToml(source)).toThrow(new RegExp(`Line ${line}\\b`));
});
