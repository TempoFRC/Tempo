import { describe, expect, it } from "vitest";
import type { FieldFrameSource } from "../../canvas/view/fieldFrame";
import { BUNDLED_PACKS } from "../packs/bundledRegistry";
import { packView } from "../packs/packDoc";
import { packOriginProblem } from "./projectFacts";

const java = (gradleRio: string) => ({ gradleRio, robotpy: null });
const beta = java("2027.1-1.0-beta");
/** a field center pack whose one tagged shape puts blue at `x`. */
const center = (x: number, alliance: "blue" | "red" | "none" = "blue"): FieldFrameSource => ({
  fieldLen: 16, fieldWid: 8, origin: "fieldCenter",
  shapes: [{ id: "hub", alliance: alliance === "none" ? undefined : alliance, geom: { kind: "circle", centerM: [x, 0], radiusM: 0.5 } }] as unknown as FieldFrameSource["shapes"],
});

describe("packOriginProblem", () => {
  it("names a pack measured from the other origin", () => {
    expect(packOriginProblem(beta, { fieldLen: 16, fieldWid: 8 })).toBe("The field starts at the blue corner, but this WPILib measures from the field center");
    expect(packOriginProblem(java("2026.2.1"), center(4))).toBe("The field starts at its center, but this WPILib measures from the blue corner");
  });

  it("names a field center pack turned half way round from WPILib's", () => {
    const turned = "The field's +X points at the red wall, but this WPILib's points at the blue wall";
    expect(packOriginProblem(beta, center(-4))).toBe(turned);
    expect(packOriginProblem(beta, center(4, "red"))).toBe(turned);
    expect(packOriginProblem(beta, center(4))).toBeNull();
  });

  it("says nothing when the pack doesn't say where blue is, or the release isn't known", () => {
    expect(packOriginProblem(beta, center(-4, "none"))).toBeNull();
    expect(packOriginProblem(beta, center(0))).toBeNull();
    expect(packOriginProblem(null, center(-4))).toBeNull();
    expect(packOriginProblem(beta, null)).toBeNull();
  });

  it.each(BUNDLED_PACKS.map((pack) => [pack.id, pack] as const))("passes both copies of %s on their own WPILib", (_id, pack) => {
    expect(packOriginProblem(beta, packView(pack.centerToml))).toBeNull();
    expect(packOriginProblem(java("2026.2.1"), packView(pack.toml))).toBeNull();
  });
});
