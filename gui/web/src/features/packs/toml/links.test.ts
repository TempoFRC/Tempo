import { describe, it, expect } from "vitest";
import { parsePackToml } from "./parseToml";
import { emitPackToml } from "./emitToml";
import { BUNDLED_TOML } from "../presets";
import { BUILTIN_FIELD_2026_CORNERS as C } from "../images/fieldImages";
import { packTomlForCore } from "./forCore";

const withLinks = `[meta]
name = "Links"
year = 2027
version = 1
fieldImage = "/fields/x.png"
fieldImageCorners = [10, 20, 300, 400]

[field]
lengthM = 16
widthM = 8
origin = "alwaysBlue"
symmetry = "rotational"

[[obstacles]]
id = "a"
shape = "rectangle"
minM = [1, 1]
maxM = [2, 2]
`;

describe("the optional [meta] links", () => {
  it("survive a parse and emit round trip", () => {
    const back = parsePackToml(emitPackToml(parsePackToml(withLinks)));
    expect(back.links).toEqual({
      fieldImage: "/fields/x.png",
      fieldImageCorners: [10, 20, 300, 400],
    });
  });

  it("are absent from a pack that declares none", () => {
    const bare = withLinks.split("\n").filter((l) => !/^(fieldImage|fieldImageCorners)/.test(l)).join("\n");
    expect(parsePackToml(bare).links).toBeUndefined();
    expect(emitPackToml(parsePackToml(bare))).not.toMatch(/fieldImage/);
  });

  it("never reach the core", () => {
    const forCore = packTomlForCore(withLinks);
    expect(forCore).not.toMatch(/^\s*(fieldImage|fieldImageCorners)\s*=/m);
    // line numbers survive, so a core error still points at the right line.
    expect(forCore.split("\n")).toHaveLength(withLinks.split("\n").length);
  });

  it("catches four numbers written wrong", () => {
    expect(() => parsePackToml(withLinks.replace("[10, 20, 300, 400]", "[10, 20, 300]")))
      .toThrow(/four numbers/);
  });

  it("the bundled preset carries its own backdrop and calibration", () => {
    const p = parsePackToml(BUNDLED_TOML["rebuilt-2026"]);
    expect(p.links?.fieldImage).toBe("/fields/field-2026.png");
    expect(p.links?.fieldImageCorners).toEqual([C.left, C.top, C.right, C.bottom]);
  });
});
