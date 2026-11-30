import { describe, it, expect, beforeEach } from "vitest";
import { useSettingsStore } from "./settingsStore";

describe("settings origin", () => {
  beforeEach(() => { localStorage.clear(); });
  it("defaults to alwaysBlue and round-trips via update", () => {
    expect(useSettingsStore.getState().origin).toBe("alwaysBlue");
    useSettingsStore.getState().update({ origin: "fieldCenter" });
    expect(useSettingsStore.getState().origin).toBe("fieldCenter");
    expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).origin).toBe("fieldCenter");
  });
});
