import { act, render, screen } from "@testing-library/react";
import { beforeEach, expect, it } from "vitest";
import { openSensors } from "../../app/router";
import { useBindingsStore } from "./bindingsStore";
import { useSettingsStore } from "../settings/settingsStore";
import { SensorsScreen } from "./SensorsScreen";

beforeEach(() => {
  localStorage.clear();
  useSettingsStore.setState({ defaultLang: "java" });
  useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true, migrationError: null });
});

it("retains imported source metadata without displaying code excerpts", () => {
  const legacy = { documentId: "auto", sensorId: "old", predicate: "robot.isReady()", unverified: true as const };
  useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [{ id: "ready", label: "Ready", codeRefs: { java: "", python: "", cpp: "" }, legacy }] } });
  openSensors("ready");
  render(<SensorsScreen />);
  for (const defaultLang of ["java", "python", "cpp"] as const) {
    act(() => useSettingsStore.setState({ defaultLang }));
    expect(screen.queryByText(legacy.predicate)).toBeNull();
    expect(screen.queryByRole("region", { name: "Imported sensor declaration" })).toBeNull();
    expect(screen.queryByRole("button", { name: /Copy .* declaration/ })).toBeNull();
    expect(useBindingsStore.getState().bindings.sensors[0].legacy).toEqual(legacy);
  }
});
