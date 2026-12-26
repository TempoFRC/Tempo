import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { beforeAll } from "vitest";
import { parsePackToml } from "./parseToml";
import { repoRoot, wasmPackageDir } from "../../../test/paths";
import { emitPackToml } from "./emitToml";
import { PRESETS } from "../presets";
import type { GamePack } from "../packStore";

const FIELD_TOML = `
# comment lines and "quoted # hashes" survive
[meta]
name = "REBUILT 2026 (field)"
year = 2026
version = 1

[field]
lengthM = 16.541
widthM = 8.0693
origin = "alwaysBlue"
symmetry = "rotational"
fieldCenterM = [8.2705, 4.03465] # exact half of widthM

[[obstacles]]
id = "hub"
shape = "rectangle"
minM = [4.0005, 3.4312]
maxM = [5.2292, 4.6380]

[[obstacles]]
id = "trenchRightRed"
shape = "rectangle"
minM = [11.2428, 1.2791]
maxM = [12.5890, 1.5839]
alliance = "red"
mirror = false

[[terrain]]
id = "depot"
shape = "rectangle"
minM = [0.0, 5.4299]
maxM = [0.6858, 6.4967]

[[regions]]
id = "neutralZone"
shape = "rectangle"
minM = [5.2291, 0.0]
maxM = [11.3119, 8.0693]
alliance = "neutral"
effect = "avoid"
`;

test("parsePackToml reads a version 1 field pack into an editable GamePack", () => {
  const p = parsePackToml(FIELD_TOML);
  expect(p.name).toBe("REBUILT 2026 (field)");
  expect(p.year).toBe(2026);
  expect(p.version).toBe(1);
  expect(p.fieldLen).toBe(16.541);
  expect(p.fieldWid).toBe(8.0693);
  expect(p.origin).toBe("alwaysBlue");
  expect(p.symmetry).toBe("rotational");
  expect(p.fieldCenter).toEqual([8.2705, 4.03465]);
  expect(p.shapes.map((s) => [s.id, s.bucket])).toEqual([
    ["hub", "obstacle"], ["trenchRightRed", "obstacle"], ["depot", "terrain"], ["neutralZone", "region"],
  ]);
  const red = p.shapes.find((s) => s.id === "trenchRightRed")!;
  expect(red.alliance).toBe("red");
  expect(red.mirror).toBe(false);
  expect(red.geom).toEqual({ kind: "rect", minM: [11.2428, 1.2791], maxM: [12.589, 1.5839] });
  const region = p.shapes.find((s) => s.id === "neutralZone")!;
  expect(region.alliance).toBe("neutral");
  expect(region.region).toEqual({ effect: "avoid" });
});

test("emitPackToml then parsePackToml round-trips the builtin preset's shapes", () => {
  const preset = PRESETS[0];
  const p = parsePackToml(emitPackToml(preset));
  expect(p.name).toBe(preset.name);
  expect(p.fieldLen).toBe(preset.fieldLen);
  expect(p.fieldWid).toBe(preset.fieldWid);
  expect(p.fieldCenter).toEqual([p.fieldLen / 2, p.fieldWid / 2]);
  expect(p.shapes.map((s) => ({ id: s.id, bucket: s.bucket, alliance: s.alliance, mirror: s.mirror, geom: s.geom })))
    .toEqual(preset.shapes.map((s) => ({ id: s.id, bucket: s.bucket, alliance: s.alliance, mirror: s.mirror, geom: s.geom })));
});

test("circle and polygon shapes parse, including multi-line vertex arrays", () => {
  const p = parsePackToml(`
[field]
lengthM = 16
widthM = 8

[[obstacles]]
id = "post"
shape = "circle"
centerM = [3, 4]
radiusM = 0.5

[[obstacles]]
id = "wedge"
shape = "polygon"
verticesM = [
  [0, 0],
  [2, 0],
  [1, 2],
]
`);
  expect(p.shapes[0].geom).toEqual({ kind: "circle", centerM: [3, 4], radiusM: 0.5 });
  expect(p.shapes[1].geom).toEqual({ kind: "poly", verticesM: [[0, 0], [2, 0], [1, 2]] });
});

test("missing [field] section reads as a plain-language error", () => {
  expect(() => parsePackToml('[meta]\nname = "x"\n')).toThrow(/missing its \[field\] section/i);
});

test("empty input asks for a TOML file", () => {
  expect(() => parsePackToml("   \n")).toThrow(/paste or open a game-pack TOML/i);
});

test("syntax problems point at the line in plain language", () => {
  expect(() => parsePackToml("[field]\nlengthM = 16\nwidthM 8\n")).toThrow(/Line 3: expected "key = value"/);
  expect(() => parsePackToml("[field]\nlengthM = sixteen\nwidthM = 8\n")).toThrow(/Line 2: could not read the value of "lengthM"/);
  expect(() => parsePackToml("[banana]\nx = 1\n")).toThrow(/unknown section \[banana\]/i);
});

test("shape problems name the offending shape", () => {
  const base = "[field]\nlengthM = 16\nwidthM = 8\n\n[[obstacles]]\n";
  expect(() => parsePackToml(base + 'id = "hub"\nshape = "rectangle"\nminM = [1, 1]\n')).toThrow(/"hub".*maxM.*\[x, y\] pair/i);
  expect(() => parsePackToml(base + 'id = "hub"\nshape = "blob"\n')).toThrow(/"hub".*"blob".*rectangle/i);
  expect(() => parsePackToml(base + 'shape = "rectangle"\nminM = [0, 0]\nmaxM = [1, 1]\n')).toThrow(/needs an id/i);
  expect(() => parsePackToml(base + 'id = "hub"\nshape = "rectangle"\nminM = [0, 0]\nmaxM = [1, 1]\nalliance = "green"\n')).toThrow(/"green".*must be "blue", "red", or "neutral"/i);
});

test("version mismatch is refused up front", () => {
  expect(() => parsePackToml('[meta]\nversion = 99\n[field]\nlengthM = 16\nwidthM = 8\n')).toThrow(/version 1.*version 99/i);
});

test("parsed packs are normalized (fieldCenter defaulted for alwaysBlue)", () => {
  const p: GamePack = parsePackToml("[field]\nlengthM = 16\nwidthM = 8\n");
  expect(p.origin).toBe("alwaysBlue");
  expect(p.fieldCenter).toEqual([8, 4]);
  expect(p.name).toBe("Imported pack");
});

describe("region enabled", () => {
  test.each([true, false])("preserves an explicit enabled = %s with an avoid effect", (enabled) => {
    const pack = parsePackToml(`${FIELD_TOML}enabled = ${enabled}\n`);
    expect(pack.shapes.find((shape) => shape.bucket === "region")?.region).toEqual({ effect: "avoid", enabled });
  });

  test.each([true, false])("accepts enabled = %s on a label-only region", (enabled) => {
    const pack = parsePackToml(FIELD_TOML.replace('effect = "avoid"', `enabled = ${enabled}`));
    expect(pack.shapes.find((shape) => shape.bucket === "region")?.region).toEqual({ enabled });
  });

  test.each(['"false"', "1", "[]"])("rejects non-boolean enabled = %s", (value) => {
    expect(() => parsePackToml(`${FIELD_TOML}enabled = ${value}\n`)).toThrow(/enabled must be true or false/i);
  });

  test.each(["obstacles", "terrain"])("rejects enabled on %s", (bucket) => {
    const toml = FIELD_TOML.replace("[[regions]]", `[[${bucket}]]`).replace('effect = "avoid"', "enabled = false");
    expect(() => parsePackToml(toml)).toThrow(/only regions can have.*enabled/i);
  });
});

describe("a mistyped key is refused, not ignored", () => {
  const pack = (...shape: string[]) => [
    '[meta]', 'name = "T"', "year = 2026", "version = 1", "",
    "[field]", "lengthM = 16.541", "widthM = 8.0693",
    'origin = "alwaysBlue"', 'symmetry = "none"', "",
    "[[obstacles]]", 'id = "trenchLeft"', 'shape = "rectangle"',
    "minM = [4.05, 6.45]", "maxM = [5.26, 6.75]", ...shape, "",
  ].join("\n");

  it("names the near miss rather than drawing an unturned shape and calling it fine", () => {
    // the core refuses this key. Accepting and ignoring it here would draw a
    // shape the planner then refuses to load.
    expect(() => parsePackToml(pack("rotateDeg = 90"))).toThrow(/unknown key "rotateDeg".*did you mean "rotationDeg"/);
  });

  it("lists the valid keys when nothing is close", () => {
    expect(() => parsePackToml(pack("wobble = 3"))).toThrow(/Valid keys: id, shape/);
  });

  it("still accepts every key the core accepts", () => {
    expect(() => parsePackToml(pack("rotationDeg = 90", 'alliance = "blue"', "mirror = false", 'note = "hi"'))).not.toThrow();
  });
});

describe("import reads the packs the core loads", () => {
  let parseCore: (toml: string) => string;
  beforeAll(async () => {
    const generated = await import("@pkg/wasm.js");
    generated.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
    parseCore = generated.parse_pack;
  });
  const HEAD = '[meta]\nname = "T"\nyear = 2026\nversion = 1\n[field]\nlengthM = 16.541\nwidthM = 8.0693\norigin = "alwaysBlue"\nsymmetry = "rotational"\n';
  const loaded: [string, string][] = [
    ["literal strings", `${HEAD}[[obstacles]]\nid = 'c'\nshape = 'circle'\ncenterM = [4, 4]\nradiusM = 1\nnote = 'C:\\no escapes "here"'\n`],
    ["quoted keys", `${HEAD}[[obstacles]]\n"id" = "c"\n'shape' = "circle"\ncenterM = [4, 4]\nradiusM = 1\n`],
    ["type for shape", `${HEAD}[[obstacles]]\nid = "c"\ntype = "circle"\ncenterM = [4, 4]\nradiusM = 0.5\n`],
    ["the terrain keys the core ignores", `${HEAD}[[terrain]]\nid = "bump"\nshape = "rectangle"\nminM = [6.0, 3.0]\nmaxM = [7.0, 4.0]\n`
      + "crossHeadingRad = 0.0\ncrossToleranceRad = 0.35\nrampUpM = 0.45\nflatM = 0.1\nrampDownM = 0.45\nheightM = 0.12\nmaxCrossSpeedMps = 1.5\ncrossable = true\n"],
    ["the derived REBUILT fixture", readFileSync(resolve(repoRoot, "tests/fixtures/planning/fields/rebuilt2026Derived.toml"), "utf8")],
  ];
  test.each(loaded)("%s", (_, toml) => {
    expect(() => parseCore(toml)).not.toThrow();
    const view = parsePackToml(toml);
    expect(view.shapes.map((shape) => shape.id)).toEqual(JSON.parse(parseCore(toml)).shapes
      .filter((shape: { alliance: string }) => shape.alliance !== "Red").map((shape: { id: string }) => shape.id));
  });
  test("a literal string is read as written", () => {
    expect(parsePackToml(loaded[0][1]).shapes[0]).toMatchObject({ id: "c", geom: { kind: "circle", radiusM: 1 } });
  });
  const refused: [string, string][] = [
    ["shape and type together", `${HEAD}[[obstacles]]\nid = "c"\nshape = "circle"\ntype = "circle"\ncenterM = [4, 4]\nradiusM = 1\n`],
    ["an ignored terrain key on an obstacle", `${HEAD}[[obstacles]]\nid = "c"\nshape = "circle"\ncenterM = [4, 4]\nradiusM = 1\nheightM = 0.1\n`],
    ["an ignored terrain key on a region", `${HEAD}[[regions]]\nid = "c"\nshape = "circle"\ncenterM = [4, 4]\nradiusM = 1\nheightM = 0.1\n`],
  ];
  test.each(refused)("refuses %s, as the core does", (_, toml) => {
    expect(() => parseCore(toml)).toThrow();
    expect(() => parsePackToml(toml)).toThrow();
  });
});
