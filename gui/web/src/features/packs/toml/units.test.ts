import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { beforeAll, describe, it, expect } from "vitest";
import { wasmPackageDir } from "../../../test/paths";
import { parsePackToml } from "./parseToml";
import { packTomlForCore } from "./forCore";
import type { PackReceipt } from "../../../planner/types";

let parseCore: (toml: string) => string;

beforeAll(async () => {
  const generated = await import("@pkg/wasm.js");
  generated.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
  parseCore = generated.parse_pack;
});

const pack = (fieldBlock: string, shape: string) => `[meta]
name = "Units"
year = 2027
version = 1

[field]
${fieldBlock}
origin = "alwaysBlue"

[[obstacles]]
id = "hub"
shape = "rectangle"
${shape}
`;

// The test field measures 651.22 x 317.677 in.
const IN_FIELD = `lengthIn = 651.22\nwidthIn = 317.677`;
const M_FIELD = `lengthM = 16.541\nwidthM = 8.0690`;

describe("authoring in inches", () => {
  it("reads a field given in inches as the same field given in metres", () => {
    const a = parsePackToml(pack(IN_FIELD, `minIn = [159.449, 135.039]\nmaxIn = [206.693, 182.677]`));
    const b = parsePackToml(pack(M_FIELD, `minM = [4.05, 3.43]\nmaxM = [5.25, 4.64]`));
    expect(a.fieldLen).toBeCloseTo(b.fieldLen, 4);
    expect(a.fieldWid).toBeCloseTo(b.fieldWid, 4);
    expect(a.shapes[0].geom).toEqual(
      expect.objectContaining({ kind: "rect" }),
    );
    const ga = a.shapes[0].geom as { minM: [number, number]; maxM: [number, number] };
    const gb = b.shapes[0].geom as { minM: [number, number]; maxM: [number, number] };
    for (const i of [0, 1]) {
      expect(ga.minM[i]).toBeCloseTo(gb.minM[i], 3);
      expect(ga.maxM[i]).toBeCloseTo(gb.maxM[i], 3);
    }
  });

  it("refuses the same measurement given twice", () => {
    expect(() => parsePackToml(pack(`lengthIn = 651.22\nlengthM = 16.541\nwidthM = 8.069`, `minM = [1, 1]\nmaxM = [2, 2]`)))
      .toThrow(/both "lengthM" and "lengthIn"/);
  });

  it("hands the core metres, with the editor's own meta links removed", () => {
    const authored = `[meta]\nname = "X"\nyear = 2027\nversion = 1\nfieldImage = "/fields/x.png"\nfieldImageCorners = [1, 2, 3, 4]\n\n[field]\nlengthIn = 651.22\nwidthIn = 317.677\norigin = "alwaysBlue"\n`;
    const forCore = packTomlForCore(authored);
    // commented out, not deleted: the core ignores a comment, and the line
    // count stays the same so a core error still names the right line.
    expect(forCore).not.toMatch(/^\s*(fieldImage|fieldImageCorners)\s*=/m);
    expect(forCore).toMatch(/^# fieldImage = /m);
    expect(forCore.split("\n")).toHaveLength(authored.split("\n").length);
    expect(forCore).not.toMatch(/^\s*\w+In\s*=/m);
    // Unit conversion preserves the full authored measurement.
    expect(forCore).toContain(`lengthM = ${651.22 * 0.0254}`);
    expect(forCore).toContain(`widthM = ${317.677 * 0.0254}`);
    // comments and untouched lines survive byte-for-byte.
    expect(forCore).toMatch(/name = "X"/);
  });

  it("leaves a metres-only pack exactly as authored", () => {
    const authored = `[meta]\nname = "X"\nyear = 2027\nversion = 1\n\n# a comment\n[field]\nlengthM = 16.541\nwidthM = 8.069\norigin = "alwaysBlue"\n`;
    expect(packTomlForCore(authored)).toBe(authored);
  });

  it("scales every line of an inch array that spans several lines", () => {
    const authored = `[meta]\nname = "X"\nyear = 2027\nversion = 1\n\n[field]\nlengthM = 16.541\nwidthM = 8.069\norigin = "alwaysBlue"\nsymmetry = "none"\n\n[[obstacles]]\nid = "tri"\nshape = "polygon"\nverticesIn = [\n  [100, 100], # a\n  [200, 100],\n  [200, 200]\n]\n`;
    const forCore = packTomlForCore(authored);
    expect(forCore.split("\n")).toHaveLength(authored.split("\n").length);
    expect(forCore).toMatch(/^verticesM = \[$/m);
    expect(forCore).toContain("  [2.54, 2.54], # a");
    expect(forCore).toContain("  [5.08, 2.54],");
    expect(forCore).toContain("  [5.08, 5.08]\n]");
    const editor = parsePackToml(authored).shapes[0].geom as { verticesM: [number, number][] };
    const receipt = JSON.parse(parseCore(forCore)) as PackReceipt;
    expect(receipt.shapes).toHaveLength(1);
    const core = receipt.shapes[0].shape as { kind: string; pts: [number, number][] };
    expect(core.kind).toBe("poly");
    for (const [i, [x, y]] of editor.verticesM.entries()) {
      expect(core.pts[i][0]).toBeCloseTo(x, 6);
      expect(core.pts[i][1]).toBeCloseTo(y, 6);
    }
  });
});
