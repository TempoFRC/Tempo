import { describe, it, expect, beforeEach } from "vitest";
import { usePackStore } from "./packStore";
import { PRESETS } from "./presets";

const preset = PRESETS[0];

// every install saved before the calibration existed stores the builtin
// backdrop with align p0 [0,0] p1 [len,wid], i.e. "the picture is exactly the
// field", which draws the field about 3% out.
const legacyDoc = (align: { p0: [number, number]; p1: [number, number] }) => ({
  [preset.id]: {
    id: preset.id, toml: "[meta]\nname = \"REBUILT 2026\"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 16.541\nwidthM = 8.0693\n",
    fieldImage: { dataUrl: "data:image/png;base64,zzz", align, opacity: 0.6, locked: false },
    createdAt: 0, updatedAt: 0,
  },
});

describe("backdrop calibration migration", () => {
  beforeEach(() => { localStorage.clear(); usePackStore.setState({ packs: {}, hydrated: false }); });

  it.each([false, true])("corrects an unchanged builtin backdrop with source tracking %s", async (tracked) => {
    const doc = legacyDoc({ p0: [0, 0], p1: [16.541, 8.0693] })[preset.id];
    doc.fieldImage.dataUrl = preset.fieldImage!.dataUrl;
    localStorage.setItem("tempo.packs.v3", JSON.stringify({
      [preset.id]: tracked ? { ...doc, presetSource: doc.toml } : doc,
    }));
    await usePackStore.getState().hydrate();
    const align = usePackStore.getState().packs[preset.id]!.fieldImage!.align;
    expect(align).toEqual(preset.fieldImage!.align);
    expect(align.p0[0]).toBeCloseTo(-0.5, 2);
  });

  it("leaves a backdrop the owner has adjusted alone", async () => {
    const mine = { p0: [-0.25, -0.3] as [number, number], p1: [17, 8.5] as [number, number] };
    localStorage.setItem("tempo.packs.v3", JSON.stringify(legacyDoc(mine)));
    await usePackStore.getState().hydrate();
    expect(usePackStore.getState().packs[preset.id]!.fieldImage!.align).toEqual(mine);
  });
});
