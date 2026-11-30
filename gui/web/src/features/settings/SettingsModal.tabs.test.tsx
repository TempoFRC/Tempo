import { beforeEach, vi } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { SettingsModal } from "./SettingsModal";
import { useSettingsStore } from "./settingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";

beforeEach(() => {
  localStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
});

const openTab = (name: string) => fireEvent.click(screen.getByRole("tab", { name }));

test("settings open on General, a tab that controls the panel holding its settings", () => {
  render(<SettingsModal onClose={() => {}} />);
  const tabs = within(screen.getByRole("tablist", { name: "Settings sections" })).getAllByRole("tab");
  expect(tabs.map((tab) => tab.textContent)).toEqual(["General", "Units", "Robot code", "Appearance", "Shortcuts", "Workspace"]);
  const general = screen.getByRole("tab", { name: "General" });
  expect(general).toHaveAttribute("aria-selected", "true");
  expect(general).toHaveAttribute("tabindex", "0");
  const panel = screen.getByRole("tabpanel", { name: "General" });
  expect(general).toHaveAttribute("aria-controls", panel.id);
  for (const name of ["Team", "Editor", "Home screen"]) {
    expect(within(panel).getByRole("region", { name })).toBeInTheDocument();
  }
  expect(within(panel).getByLabelText("Team number")).toBeInTheDocument();
});

test("the footer holds only Done", () => {
  render(<SettingsModal onClose={() => {}} />);
  const footer = document.querySelector(".tempo-modal__footer")!;
  expect(footer.textContent).toBe("Done");
  expect(within(footer as HTMLElement).getAllByRole("button").map((button) => button.textContent)).toEqual(["Done"]);
});

test("the tab list stays outside the dialog's scrolling body", () => {
  render(<SettingsModal onClose={() => {}} />);
  const list = screen.getByRole("tablist", { name: "Settings sections" });
  expect(list.closest(".tempo-modal__toolbar")).not.toBeNull();
  expect(list.closest(".tempo-modal__body")).toBeNull();
  expect(screen.getByRole("tabpanel", { name: "General" }).closest(".tempo-modal__body")).not.toBeNull();
  openTab("Units");
  const units = within(screen.getByRole("region", { name: "Units" }));
  expect(units.queryByRole("tablist")).toBeNull();
  expect(units.getAllByRole("region").map((group) => group.getAttribute("aria-labelledby") && document.getElementById(group.getAttribute("aria-labelledby")!)?.textContent))
    .toEqual(["Paths and field", "Robot configuration"]);
  for (const group of units.getAllByRole("region")) expect(group.closest(".tempo-modal__body")).not.toBeNull();
});

test("the Paths and autos control writes through and persists both choices", () => {
  render(<SettingsModal onClose={() => {}} />);
  const home = within(screen.getByRole("region", { name: "Home screen" }));
  const layout = within(home.getByRole("radiogroup", { name: "Paths and autos" }));
  expect(layout.getByRole("radio", { name: "Together" })).toHaveAttribute("aria-checked", "true");
  fireEvent.click(layout.getByRole("radio", { name: "Separate tabs" }));
  expect(useSettingsStore.getState().homeLayout).toBe("tabs");
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).homeLayout).toBe("tabs");
  expect(layout.getByRole("radio", { name: "Separate tabs" })).toHaveAttribute("aria-checked", "true");
  fireEvent.click(layout.getByRole("radio", { name: "Together" }));
  expect(useSettingsStore.getState().homeLayout).toBe("together");
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).homeLayout).toBe("together");
});

test("a held Code draft holds the settings but leaves the tabs usable", () => {
  act(() => {
    useEditorStore.getState().setScreen({ view: "auto", id: "open" });
    useAutoEditorStore.getState().setCodeBlocked(true);
  });
  render(<SettingsModal onClose={() => {}} />);
  expect(screen.getByRole("group", { name: "Settings" })).toBeDisabled();
  const general = screen.getByRole("tab", { name: "General" });
  expect(general).toBeEnabled();
  general.focus();
  fireEvent.keyDown(general, { key: "End" });
  const workspace = screen.getByRole("tab", { name: "Workspace" });
  expect(workspace).toHaveFocus();
  expect(workspace).toHaveAttribute("aria-selected", "true");
  expect(within(screen.getByRole("tabpanel", { name: "Workspace" })).getByRole("group", { name: "Settings" })).toBeDisabled();
  // shortcuts and colours change no generated code, so a held draft leaves them free.
  fireEvent.keyDown(workspace, { key: "ArrowLeft" });
  expect(screen.getByRole("tab", { name: "Shortcuts" })).toHaveAttribute("aria-selected", "true");
  expect(screen.queryByRole("group", { name: "Settings" })).toBeNull();
  fireEvent.keyDown(screen.getByRole("tab", { name: "Shortcuts" }), { key: "ArrowLeft" });
  expect(screen.getByRole("tab", { name: "Appearance" })).toHaveAttribute("aria-selected", "true");
  expect(within(screen.getByRole("tabpanel", { name: "Appearance" })).getByRole("combobox", { name: "Theme" })).toBeEnabled();
});

test("the arrow keys move between tabs and each shows its own panel", () => {
  render(<SettingsModal onClose={() => {}} />);
  const general = screen.getByRole("tab", { name: "General" });
  general.focus();
  const expectations: [string, () => void][] = [
    ["Units", () => expect(screen.getByRole("region", { name: "Paths and field" })).toBeInTheDocument()],
    ["Robot code", () => expect(screen.getByRole("region", { name: "Robot project" })).toBeInTheDocument()],
    ["Appearance", () => expect(screen.getByRole("combobox", { name: "Theme" })).toBeInTheDocument()],
    ["Shortcuts", () => expect(screen.getByRole("textbox", { name: "Search shortcuts" })).toBeInTheDocument()],
    ["Workspace", () => expect(screen.getByRole("region", { name: "Backup" })).toBeInTheDocument()],
  ];
  let current = general;
  for (const [name, check] of expectations) {
    fireEvent.keyDown(current, { key: "ArrowRight" });
    current = screen.getByRole("tab", { name });
    expect(current).toHaveFocus();
    const panel = screen.getByRole("tabpanel", { name });
    expect(current).toHaveAttribute("aria-controls", panel.id);
    expect(within(panel).queryByLabelText("Team number")).toBeNull();
    check();
  }
  fireEvent.keyDown(current, { key: "ArrowRight" });
  expect(general).toHaveFocus();
  expect(screen.getByRole("tabpanel", { name: "General" })).toContainElement(screen.getByLabelText("Team number"));
});

test("Import workspace's confirmation takes focus and gives it back, so Escape still closes the dialog", () => {
  const close = vi.fn();
  render(<SettingsModal onClose={close} />);
  openTab("Workspace");
  fireEvent.click(screen.getByRole("button", { name: "Import" }));
  const confirm = screen.getByRole("group", { name: "Replace workspace" });
  expect(within(confirm).getByRole("button", { name: "Cancel" })).toHaveFocus();
  fireEvent.click(within(confirm).getByRole("button", { name: "Cancel" }));
  const importButton = screen.getByRole("button", { name: "Import" });
  expect(importButton).toHaveFocus();
  fireEvent.keyDown(importButton, { key: "Escape" });
  expect(close).toHaveBeenCalled();
});

test("Escape in Import workspace's confirmation cancels it and keeps the dialog", () => {
  const close = vi.fn();
  render(<SettingsModal onClose={close} />);
  openTab("Workspace");
  fireEvent.click(screen.getByRole("button", { name: "Import" }));
  const cancel = within(screen.getByRole("group", { name: "Replace workspace" })).getByRole("button", { name: "Cancel" });
  fireEvent.keyDown(cancel, { key: "Escape" });
  expect(close).not.toHaveBeenCalled();
  expect(screen.queryByRole("group", { name: "Replace workspace" })).toBeNull();
  expect(screen.getByRole("button", { name: "Import" })).toHaveFocus();
});

test("the desktop dialog lists Robot code after Units: the arrow keys go from Shortcuts to Workspace", () => {
  Object.assign(window, { __TAURI__: { core: { invoke: vi.fn().mockResolvedValue(undefined) } } });
  try {
    render(<SettingsModal initialTab="shortcuts" onClose={() => {}} />);
    expect(screen.getAllByRole("tab").map((tab) => tab.textContent)).toEqual(["General", "Units", "Robot code", "Appearance", "Shortcuts", "Workspace"]);
    const shortcuts = screen.getByRole("tab", { name: "Shortcuts" });
    shortcuts.focus();
    fireEvent.keyDown(shortcuts, { key: "ArrowRight" });
    expect(screen.getByRole("tab", { name: "Workspace" })).toHaveFocus();
  } finally {
    delete (window as unknown as { __TAURI__?: unknown }).__TAURI__;
  }
});

test("an initial tab opens the dialog on that tab, titled Settings", () => {
  render(<SettingsModal initialTab="shortcuts" onClose={() => {}} />);
  expect(screen.getByRole("dialog", { name: "Settings" })).toBeInTheDocument();
  expect(screen.getByRole("tab", { name: "Shortcuts" })).toHaveAttribute("aria-selected", "true");
  expect(screen.getByRole("tabpanel", { name: "Shortcuts" })).toBeInTheDocument();
});
