import { afterEach, beforeEach, vi } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { SettingsModal } from "./SettingsModal";
import { useSettingsStore } from "./settingsStore";
import { useUiZoomStore } from "../../platform/uiZoom";

const settle = () => act(() => new Promise((resolve) => setTimeout(resolve, 0)));

beforeEach(() => {
  localStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useUiZoomStore.setState(useUiZoomStore.getInitialState(), true);
});
afterEach(() => { vi.unstubAllGlobals(); });

test("the browser build has no zoom setting", () => {
  render(<SettingsModal initialTab="appearance" onClose={() => {}} />);
  expect(screen.queryByRole("group", { name: "Zoom" })).toBeNull();
});

test("Settings and the zoom keys show and set one level", async () => {
  const invoke = vi.fn(async (cmd: string, args?: { level?: number }) => (cmd === "ui_zoom" ? 1.1 : args?.level));
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  await useUiZoomStore.getState().hydrate();
  render(<SettingsModal initialTab="appearance" onClose={() => {}} />);
  const interfaceGroup = within(screen.getByRole("region", { name: "Interface" }));
  expect(interfaceGroup.getByText("Zoom")).toBeInTheDocument();
  expect(interfaceGroup.getByText("Ctrl+= and Ctrl+- zoom, Ctrl+0 resets")).toBeInTheDocument();
  const zoom = within(screen.getByRole("group", { name: "Zoom" }));
  expect(zoom.getByText("110%")).toBeInTheDocument();

  fireEvent.click(zoom.getByRole("button", { name: "Zoom in" }));
  await settle();
  expect(invoke).toHaveBeenLastCalledWith("set_ui_zoom", { level: 1.25 });
  expect(zoom.getByText("125%")).toBeInTheDocument();

  // a shortcut elsewhere moves the same store, and the row follows.
  await act(() => useUiZoomStore.getState().zoom("out"));
  expect(zoom.getByText("110%")).toBeInTheDocument();

  fireEvent.click(zoom.getByRole("button", { name: "Reset" }));
  await settle();
  expect(useUiZoomStore.getState().level).toBe(1);
  expect(zoom.getByRole("button", { name: "Reset" })).toBeDisabled();
});
