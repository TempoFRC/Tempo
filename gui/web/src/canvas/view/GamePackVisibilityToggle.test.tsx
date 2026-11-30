import { beforeEach, expect, test } from "vitest";
import { fireEvent, render, screen } from "@testing-library/react";
import { GamePackVisibilityToggle } from "./GamePackVisibilityToggle";
import { useSettingsStore } from "../../features/settings/settingsStore";
import { usePackStore } from "../../features/packs/packStore";
import { usePackEditorStore } from "../../features/packs/packEditorStore";

beforeEach(() => {
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  localStorage.clear();
});

test("the shared visibility control changes display settings without editing the game pack", () => {
  const packs = usePackStore.getState();
  const editor = usePackEditorStore.getState();
  render(<GamePackVisibilityToggle />);
  const toggle = screen.getByRole("button", { name: "Game pack overlays" });
  expect(toggle).toHaveAttribute("aria-pressed", "true");
  fireEvent.click(toggle);
  expect(toggle).toHaveAttribute("aria-pressed", "false");
  expect(useSettingsStore.getState().showFieldOverlays).toBe(false);
  expect(usePackStore.getState()).toBe(packs);
  expect(usePackEditorStore.getState()).toBe(editor);
  fireEvent.click(toggle);
  expect(useSettingsStore.getState().showFieldOverlays).toBe(true);
});
