import { useSettingsStore } from "../settings/settingsStore";
import { beforeEach, describe, expect, test, vi } from "vitest";
import { act, fireEvent, render, screen, waitFor, within } from "@testing-library/react";
import { KeybindSettings } from "./KeybindSettings";
import { KEYBINDS_KEY, commandFor, commandIn, useKeybindStore } from "./keybindStore";
import { COMMANDS, CONTEXTS } from "./commands";
import { parseChord } from "./chord";
import { SettingsModal } from "../settings/SettingsModal";

beforeEach(() => {
  localStorage.clear();
  useKeybindStore.setState(useKeybindStore.getInitialState(), true);
  vi.unstubAllGlobals();
});

const row = (id: string) => document.querySelector<HTMLElement>(`[data-command="${id}"]`)!;
const slotOf = (id: string, slot: 0 | 1) => row(id).querySelector<HTMLButtonElement>(`[data-slot="${slot}"]`)!;
const record = (id: string, slot: 0 | 1, key: string, init: KeyboardEventInit = {}) => {
  fireEvent.click(slotOf(id, slot));
  const recorder = within(row(id)).getByRole("button", { name: /^Press the new keys/ });
  expect(recorder).toHaveFocus();
  fireEvent.keyDown(recorder, { key, ...init });
  return recorder;
};
const press = (key: string, init: KeyboardEventInit = {}) => new KeyboardEvent("keydown", { key, ...init });
const shownIds = () => [...document.querySelectorAll<HTMLElement>("[data-command]")].map((e) => e.dataset.command);

describe("the list", () => {
  test("every command appears once, grouped under its context", () => {
    render(<KeybindSettings />);
    for (const context of CONTEXTS) {
      const group = screen.getByRole("region", { name: context.label });
      const ids = [...group.querySelectorAll<HTMLElement>("[data-command]")].map((element) => element.dataset.command);
      expect(ids).toEqual(COMMANDS.filter((command) => command.context === context.id).map((command) => command.id));
    }
    expect(document.querySelectorAll("[data-command]")).toHaveLength(COMMANDS.length);
  });

  test("defaults read as this platform names them, and each control names its command's group", () => {
    render(<KeybindSettings />);
    expect(screen.getByRole("button", { name: "Redo (Global) shortcut: Ctrl+Y" })).toBeInTheDocument();
    expect(screen.getByRole("button", { name: "Redo (Global) second shortcut: Ctrl+Shift+Z" })).toBeInTheDocument();
    expect(screen.getByRole("button", { name: "Zoom in (Field) shortcut: +" })).toBeInTheDocument();
    expect(screen.getByRole("button", { name: "Pan mode (Field) shortcut: Space" })).toHaveTextContent("Space");
    expect(screen.getByRole("button", { name: "Pan mode (Field) second shortcut: none" })).toHaveTextContent("Add");
    expect(screen.getByRole("button", { name: "Nudge up 0.05 m (Paths) shortcut: Up" })).toBeInTheDocument();
    expect(screen.getByRole("button", { name: "Nudge up 0.05 m (Waypoints) shortcut: Up" })).toBeInTheDocument();
    expect(screen.getByRole("button", { name: "Remove Up from Nudge up 0.05 m (Waypoints)" })).toBeInTheDocument();
    const names = screen.getAllByRole("button").map((button) => button.getAttribute("aria-label")).filter(Boolean);
    expect(new Set(names).size).toBe(names.length);
  });

  test("on macOS Ctrl-or-Cmd reads as Cmd", () => {
    vi.stubGlobal("navigator", { ...navigator, platform: "MacIntel", userAgentData: undefined });
    render(<KeybindSettings />);
    expect(screen.getByRole("button", { name: "Undo (Global) shortcut: Cmd+Z" })).toBeInTheDocument();
    expect(screen.getByRole("button", { name: "Redo (Global) second shortcut: Shift+Cmd+Z" })).toBeInTheDocument();
  });

  test("Escape on each Deselect is fixed and read as such, and its second shortcut can be set", () => {
    render(<KeybindSettings />);
    const deselect = row("paths.deselect");
    expect(deselect.querySelector(".keybinds__key--fixed")).toHaveTextContent("EscDeselect (Paths) shortcut: Esc, always");
    expect(within(deselect).getByText("Esc")).toHaveAttribute("aria-hidden", "true");
    record("paths.deselect", 1, "q");
    expect(screen.getByRole("button", { name: "Deselect (Paths) second shortcut: Q" })).toBeInTheDocument();
  });

  test("search matches a command's name, its context or its keys", () => {
    render(<KeybindSettings />);
    const search = screen.getByRole("textbox", { name: "Search shortcuts" });
    fireEvent.change(search, { target: { value: "ctrl+shift+z" } });
    expect(shownIds()).toEqual(["redo"]);
    fireEvent.change(search, { target: { value: "waypoints delete" } });
    expect(shownIds()).toEqual(["waypoints.delete"]);
    fireEvent.change(search, { target: { value: "nothing like this" } });
    expect(screen.getByText('No shortcuts match "nothing like this".')).toBeInTheDocument();
  });

  test("a keybinds file from a newer Tempo is named", () => {
    act(() => useKeybindStore.setState({ newerFile: true }));
    render(<KeybindSettings />);
    expect(screen.getByText("A newer version of Tempo saved these keybinds. Changes made here are not saved.")).toBeInTheDocument();
  });
});

describe("recording", () => {
  test("any mix of Ctrl, Alt, Shift and Cmd with any key binds and persists", () => {
    render(<KeybindSettings />);
    record("paths.copy", 0, "X", { code: "KeyX", ctrlKey: true, shiftKey: true });
    expect(screen.getByRole("button", { name: "Copy waypoints (Paths) shortcut: Ctrl+Shift+X" })).toHaveFocus();
    record("paths.paste", 0, "ß", { code: "KeyS", altKey: true, ctrlKey: true });
    expect(screen.getByRole("button", { name: "Paste waypoints (Paths) shortcut: Ctrl+Alt+S" })).toBeInTheDocument();
    record("paths.nudgeUp", 1, "i", { code: "KeyI", metaKey: true });
    expect(JSON.parse(localStorage.getItem(KEYBINDS_KEY)!).bindings).toEqual({
      "paths.copy": { 0: "Ctrl+Shift+x" }, "paths.paste": { 0: "Ctrl+Alt+s" }, "paths.nudgeUp": { 1: "Meta+i" },
    });
    expect(commandFor(press("s", { code: "KeyS", ctrlKey: true, altKey: true }), ["paths.paste"])).toBe("paths.paste");
  });

  test("the held modifiers show while recording, and Escape cancels without closing the dialog", () => {
    const close = vi.fn();
    render(<SettingsModal onClose={close} />);
    fireEvent.click(screen.getByRole("tab", { name: "Shortcuts" }));
    fireEvent.click(screen.getByRole("button", { name: "Undo (Global) shortcut: Ctrl+Z" }));
    const recorder = screen.getByRole("button", { name: "Press the new keys for Undo (Global)" });
    fireEvent.keyDown(recorder, { key: "Control", ctrlKey: true });
    fireEvent.keyDown(recorder, { key: "Shift", ctrlKey: true, shiftKey: true });
    expect(recorder).toHaveTextContent("Ctrl+Shift+…");
    fireEvent.keyDown(recorder, { key: "Escape", ctrlKey: true, shiftKey: true });
    expect(close).not.toHaveBeenCalled();
    expect(screen.getByRole("button", { name: "Undo (Global) shortcut: Ctrl+Z" })).toBeInTheDocument();
    expect(useKeybindStore.getState().overrides).toEqual({});
  });

  test("recording the default again is the default, not a copy of it", () => {
    render(<KeybindSettings />);
    record("undo", 0, "u", { code: "KeyU", ctrlKey: true });
    record("undo", 0, "z", { code: "KeyZ", ctrlKey: true });
    expect(useKeybindStore.getState().overrides).toEqual({});
    expect(within(row("undo")).queryByRole("button", { name: /^Reset/ })).toBeNull();
  });

  test("a command's other shortcut is not recorded twice", () => {
    render(<KeybindSettings />);
    record("redo", 1, "y", { code: "KeyY", ctrlKey: true });
    expect(screen.getByRole("alert")).toHaveTextContent("Already this command's shortcut.");
    expect(useKeybindStore.getState().overrides).toEqual({});
  });

  test.each([
    ["Enter presses the focused button.", "Enter", {}, "autos.delete"],
    ["Space presses the focused button.", " ", { shiftKey: true }, "autos.delete"],
    ["Add Ctrl or Cmd, so typing in a text field is left alone.", "u", {}, "undo"],
    ["Ctrl+Alt types characters on many keyboards.", "u", { ctrlKey: true, altKey: true, code: "KeyU" }, "undo"],
    ["Text and code editors use this for their own editing.", "a", { ctrlKey: true, code: "KeyA" }, "code.comment"],
    ["Text and code editors use this for their own editing.", "z", { metaKey: true, code: "KeyZ" }, "code.comment"],
  ] as const)("a chord that cannot be bound says why: %s", (message, key, init, id) => {
    render(<KeybindSettings />);
    record(id, id === "code.comment" ? 0 : 1, key, init);
    expect(screen.getByRole("alert")).toHaveTextContent(message);
    expect(useKeybindStore.getState().overrides).toEqual({});
  });

  test("Tab leaves the recorder without binding", () => {
    render(<KeybindSettings />);
    record("autos.delete", 0, "Tab");
    expect(screen.getByRole("button", { name: "Delete step (Autos) shortcut: Delete" })).toBeInTheDocument();
    expect(useKeybindStore.getState().overrides).toEqual({});
  });

  test("a slot can be emptied and a changed command reset, and focus stays on its shortcut", async () => {
    render(<KeybindSettings />);
    fireEvent.click(screen.getByRole("button", { name: "Remove Ctrl+Shift+Z from Redo (Global)" }));
    const second = screen.getByRole("button", { name: "Redo (Global) second shortcut: none" });
    expect(second).toHaveTextContent("Add");
    await waitFor(() => expect(second).toHaveFocus());
    fireEvent.click(screen.getByRole("button", { name: "Reset Redo (Global)" }));
    expect(screen.getByRole("button", { name: "Redo (Global) second shortcut: Ctrl+Shift+Z" })).toBeInTheDocument();
    expect(within(row("redo")).queryByRole("button", { name: /^Reset/ })).toBeNull();
    await waitFor(() => expect(slotOf("redo", 0)).toHaveFocus());
  });
});

describe("conflicts", () => {
  test("a chord another command of the page has asks first, announced, and Replace moves it", async () => {
    render(<KeybindSettings />);
    record("paths.copy", 1, "Delete");
    const prompt = within(row("paths.copy")).getByRole("group", { name: "Delete is taken" });
    expect(within(prompt).getByRole("alert")).toHaveTextContent("Delete is already Delete selection (Paths).");
    // both run from one listener, so only one of them can keep it.
    expect(within(prompt).queryByRole("button", { name: "Keep both" })).toBeNull();
    expect(within(prompt).getByRole("button", { name: "Replace" })).toHaveFocus();
    fireEvent.click(within(prompt).getByRole("button", { name: "Replace" }));
    expect(commandIn(press("Delete"), "paths")).toBe("paths.copy");
    expect(screen.getByRole("button", { name: "Delete selection (Paths) shortcut: none" })).toBeInTheDocument();
    expect(document.querySelector("[data-conflict]")).toBeNull();
    await waitFor(() => expect(slotOf("paths.copy", 1)).toHaveFocus());
  });

  test("a chord the field and a page share can be kept by both, marked on each row until one changes", async () => {
    render(<KeybindSettings />);
    record("field.zoomIn", 1, "ArrowUp");
    const prompt = within(row("field.zoomIn")).getByRole("group", { name: "Up is taken" });
    fireEvent.click(within(prompt).getByRole("button", { name: "Keep both" }));
    await waitFor(() => expect(slotOf("field.zoomIn", 1)).toHaveFocus());
    expect(row("field.zoomIn")).toHaveTextContent("Same shortcut as Nudge up 0.05 m (Paths), Nudge up 0.05 m (Waypoints).");
    expect(row("paths.nudgeUp")).toHaveTextContent("Same shortcut as Zoom in (Field).");
    fireEvent.click(screen.getByRole("button", { name: "3 in conflict" }));
    expect(shownIds()).toEqual(["paths.nudgeUp", "waypoints.nudgeUp", "field.zoomIn"]);
    fireEvent.click(screen.getByRole("button", { name: "Reset Zoom in (Field)" }));
    expect(document.querySelector("[data-conflict]")).toBeNull();
    expect(screen.queryByRole("button", { name: /in conflict/ })).toBeNull();
    expect(document.querySelectorAll("[data-command]")).toHaveLength(COMMANDS.length);
  });

  test("a chord a focused list row takes from the page can be kept by both", () => {
    render(<KeybindSettings />);
    // a waypoint row walks the list with Up, and its grip moves the row, both with Cmd held too.
    record("paths.nudgeUp", 1, "ArrowUp", { metaKey: true });
    const prompt = within(row("paths.nudgeUp")).getByRole("group", { name: "Meta+Up is taken" });
    expect(within(prompt).getByRole("alert"))
      .toHaveTextContent("Meta+Up is already Select previous waypoint (Paths: waypoint list), Move waypoint up (Paths: waypoint list).");
    fireEvent.click(within(prompt).getByRole("button", { name: "Keep both" }));
    expect(row("paths.nudgeUp")).toHaveTextContent("Same shortcut as Select previous waypoint (Paths: waypoint list), Move waypoint up (Paths: waypoint list).");
    expect(row("pathList.previous")).toHaveTextContent("Same shortcut as Nudge up 0.05 m (Paths).");
    expect(row("pathList.moveUp")).toHaveTextContent("Same shortcut as Nudge up 0.05 m (Paths).");
  });

  test("Cancel leaves the bindings as they were and focus on the shortcut", async () => {
    render(<KeybindSettings />);
    record("paths.paste", 0, "c", { ctrlKey: true });
    fireEvent.click(within(row("paths.paste")).getByRole("button", { name: "Cancel" }));
    expect(useKeybindStore.getState().overrides).toEqual({});
    await waitFor(() => expect(slotOf("paths.paste", 0)).toHaveFocus());
  });
});

test("Reset all asks first, then puts every shortcut back, and Escape still closes the dialog", async () => {
  act(() => {
    useKeybindStore.getState().setChord("undo", 0, parseChord("Ctrl+u"));
    useKeybindStore.getState().setChord("paths.delete", 1, null);
  });
  const close = vi.fn();
  render(<SettingsModal onClose={close} />);
  fireEvent.click(screen.getByRole("tab", { name: "Shortcuts" }));
  fireEvent.click(screen.getByRole("button", { name: "Reset all" }));
  const confirm = screen.getByRole("group", { name: "Reset all shortcuts" });
  expect(within(confirm).getByRole("button", { name: "Cancel" })).toHaveFocus();
  fireEvent.click(within(confirm).getByRole("button", { name: "Reset all" }));
  expect(useKeybindStore.getState().overrides).toEqual({});
  expect(screen.getByRole("button", { name: "Reset all" })).toBeDisabled();
  // the disabled button cannot hold focus; the search field takes it.
  await waitFor(() => expect(screen.getByRole("textbox", { name: "Search shortcuts" })).toHaveFocus());
  fireEvent.keyDown(document.activeElement!, { key: "Escape" });
  expect(close).toHaveBeenCalled();
});

test("cancelling Reset all puts focus back on it", async () => {
  act(() => useKeybindStore.getState().setChord("undo", 0, parseChord("Ctrl+u")));
  render(<KeybindSettings />);
  fireEvent.click(screen.getByRole("button", { name: "Reset all" }));
  fireEvent.click(within(screen.getByRole("group", { name: "Reset all shortcuts" })).getByRole("button", { name: "Cancel" }));
  await waitFor(() => expect(screen.getByRole("button", { name: "Reset all" })).toHaveFocus());
});

describe("Escape inside the tab", () => {
  test("dismisses the conflict prompt and keeps the dialog", () => {
    const close = vi.fn();
    render(<SettingsModal onClose={close} />);
    fireEvent.click(screen.getByRole("tab", { name: "Shortcuts" }));
    record("paths.copy", 1, "Delete");
    const replace = within(row("paths.copy")).getByRole("button", { name: "Replace" });
    expect(replace).toHaveFocus();
    fireEvent.keyDown(replace, { key: "Escape" });
    expect(close).not.toHaveBeenCalled();
    expect(within(row("paths.copy")).queryByRole("group", { name: "Delete is taken" })).toBeNull();
    expect(useKeybindStore.getState().overrides).toEqual({});
  });

  test("cancels Reset all and keeps the dialog", async () => {
    act(() => useKeybindStore.getState().setChord("undo", 0, parseChord("Ctrl+u")));
    const close = vi.fn();
    render(<SettingsModal onClose={close} />);
    fireEvent.click(screen.getByRole("tab", { name: "Shortcuts" }));
    fireEvent.click(screen.getByRole("button", { name: "Reset all" }));
    const cancel = within(screen.getByRole("group", { name: "Reset all shortcuts" })).getByRole("button", { name: "Cancel" });
    fireEvent.keyDown(cancel, { key: "Escape" });
    expect(close).not.toHaveBeenCalled();
    expect(screen.queryByRole("group", { name: "Reset all shortcuts" })).toBeNull();
    expect(useKeybindStore.getState().overrides).toEqual({ undo: { 0: "Ctrl+u" } });
    await waitFor(() => expect(screen.getByRole("button", { name: "Reset all" })).toHaveFocus());
  });

  test("names the list that keeps a shared key while focused", () => {
    render(<KeybindSettings />);
    record("paths.nudgeUp", 1, "ArrowUp", { metaKey: true });
    const prompt = within(row("paths.nudgeUp")).getByRole("group", { name: "Meta+Up is taken" });
    expect(within(prompt).getByRole("note")).toHaveAttribute("title",
      "A focused waypoint row runs Select previous waypoint, and a focused reorder grip runs Move waypoint up; Nudge up 0.05 m runs everywhere else.");
  });

  test("says once which handler keeps a key taken by several commands, and lists them", () => {
    render(<KeybindSettings />);
    record("field.fit", 1, "Delete");
    const prompt = within(row("field.fit")).getByRole("group", { name: "Delete is taken" });
    expect(within(prompt).getByRole("note")).toHaveAttribute("title",
      "The focused field runs Fit field or route, and Delete selection, Delete step and Delete waypoint run everywhere else.");
  });
});

beforeEach(() => useSettingsStore.setState({ units: "m" }));
