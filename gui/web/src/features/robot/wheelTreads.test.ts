import { describe, expect, it } from "vitest";
import { normalizeWheelTread, WHEEL_TREADS, wheelTreadPatch } from "./wheelTreads";

describe("wheel tread catalog", () => {
  it("preserves the named specimen coefficients exactly", () => {
    expect(WHEEL_TREADS).toEqual([
      { id: "spikeGrip", label: "Spike Grip (SDS)", cof: 1.6, member: "SPIKE_GRIP", cppMember: "SpikeGrip" },
      { id: "vexGripV2", label: "VEX Grip V2", cof: 1.916, member: "VEX_GRIP_V2", cppMember: "VexGripV2" },
      { id: "blackNitrile", label: "Black nitrile", cof: 1.542, member: "BLACK_NITRILE", cppMember: "BlackNitrile" },
      { id: "slickNeoprene", label: "Slick neoprene", cof: 0.978, member: "SLICK_NEOPRENE", cppMember: "SlickNeoprene" },
      { id: "colson", label: "Colson", cof: 0.899, member: "COLSON", cppMember: "Colson" },
    ]);
  });

  it.each(WHEEL_TREADS)("applies only identity and COF for $id", ({ id, cof }) => {
    expect(wheelTreadPatch(id)).toEqual({ wheelTread: id, cof: String(cof), autoCof: true });
    expect(normalizeWheelTread(id)).toBe(id);
  });

  it.each([null, undefined, "", "unknown", 1.6, "SDS MK5n"])("keeps custom numeric values independent of %s", (value) => {
    expect(wheelTreadPatch(value)).toEqual({ wheelTread: null, autoCof: false });
    expect(normalizeWheelTread(value)).toBeNull();
  });
});
