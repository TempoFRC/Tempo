import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { act, fireEvent, render, screen, waitFor, within } from "@testing-library/react";
import { RobotCodeSettings } from "./RobotCodeSettings";
import { useSettingsStore } from "../settings/settingsStore";
import { useCodeScreenStore } from "./codeScreenStore";
import { useProjectStore } from "../../workspace/projectStore";

// the robot code folder is chosen in Settings > Robot code.
const native = vi.fn();
beforeEach(() => {
  localStorage.clear();
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), codebaseDir: "/robot" }, true);
  native.mockReset().mockResolvedValue(undefined);
  useCodeScreenStore.setState(useCodeScreenStore.getInitialState(), true);
  Object.assign(window, { __TAURI__: { core: { invoke: native } } });
});
afterEach(() => { delete (window as unknown as { __TAURI__?: unknown }).__TAURI__; });

const change = () => fireEvent.click(screen.getByRole("button", { name: "Change…" }));

/** the shell's picker answers with `answer`; the screen's own reads of the project get nothing. */
const picker = (answer: () => Promise<unknown>) => native.mockImplementation((command: string) =>
  command === "pick_codebase_path" ? answer() : Promise.resolve(undefined));

/** the shell's picker returns `picked`; the folder listing reads `entries` per listed folder. */
const shell = (picked: string, entries: Record<string, string[]>) => native.mockImplementation((command: string, args: { root?: string }) =>
  Promise.resolve(command === "pick_codebase_path" ? picked : command === "list_folder_entries" ? entries[args.root!] ?? [] : undefined));

test("choosing a robot project saves its code folder and language", async () => {
  useSettingsStore.setState({ defaultLang: "python" });
  shell("/other robot", { "/other robot": ["build.gradle", "src/", "src/main/", "src/main/cpp/"] });
  render(<RobotCodeSettings />);
  change();
  await waitFor(() => expect(useSettingsStore.getState().codebaseDir).toBe("/other robot/src/main/cpp"));
  expect(useSettingsStore.getState().defaultLang).toBe("cpp");
  expect(native).toHaveBeenCalledWith("pick_codebase_path", { directory: true, codebaseDir: "/robot" });
  expect(screen.getByTitle("/other robot/src/main/cpp")).toHaveTextContent("other robot");
});

test("a source folder picked directly is kept", async () => {
  shell("/robots/Comp/src/main/java", {});
  render(<RobotCodeSettings />);
  change();
  await waitFor(() => expect(useSettingsStore.getState().codebaseDir).toBe("/robots/Comp/src/main/java"));
  // no project search: the screen reads only the project's own top level (depth 1).
  expect(native).not.toHaveBeenCalledWith("list_folder_entries", expect.objectContaining({ depth: 3 }));
});

test("a folder holding several projects asks which one", async () => {
  shell("/robots", {
    "/robots": ["Comp/", "Comp/build.gradle", "Practice/", "Practice/robot.py"],
    "/robots/Comp": ["build.gradle", "src/", "src/main/", "src/main/java/"],
  });
  render(<RobotCodeSettings />);
  change();
  const group = await screen.findByRole("group", { name: "Robot projects found" });
  expect(useSettingsStore.getState().codebaseDir).toBe("/robot");
  fireEvent.click(within(group).getByRole("button", { name: "Practice" }));
  expect(useSettingsStore.getState()).toMatchObject({ codebaseDir: "/robots/Practice", defaultLang: "python" });
  expect(screen.queryByRole("group", { name: "Robot projects found" })).toBeNull();
});

test("a folder with no robot project says what was looked for", async () => {
  shell("/home/team/Documents", { "/home/team/Documents": ["notes.txt"] });
  render(<RobotCodeSettings />);
  change();
  expect(await screen.findByText(/No robot project in Documents: looked for build.gradle/)).toHaveAttribute("role", "alert");
  expect(useSettingsStore.getState().codebaseDir).toBe("/robot");
});

test("cancelling the picker keeps the folder", async () => {
  picker(() => Promise.resolve(null));
  render(<RobotCodeSettings />);
  change();
  await waitFor(() => expect(screen.getByRole("button", { name: "Change…" })).toBeEnabled());
  expect(useSettingsStore.getState().codebaseDir).toBe("/robot");
});

test("native errors are surfaced without changing the folder", async () => {
  picker(() => Promise.reject("The selected folder is unavailable."));
  render(<RobotCodeSettings />);
  change();
  expect(await screen.findByText("The selected folder is unavailable.")).toHaveAttribute("role", "alert");
  expect(useSettingsStore.getState().codebaseDir).toBe("/robot");
});

test("a pending pick cannot overwrite a folder changed meanwhile", async () => {
  let resolve!: (value: string) => void;
  picker(() => new Promise<string>((done) => { resolve = done; }));
  render(<RobotCodeSettings />);
  change();
  expect(screen.getByRole("button", { name: "Change…" })).toBeDisabled();
  act(() => useSettingsStore.setState({ codebaseDir: "/replacement" }));
  await act(async () => { resolve("/new robot/src/main/java"); });
  expect(useSettingsStore.getState().codebaseDir).toBe("/replacement");
});


test("a pending pick cannot link a replacement workspace with the same folder setting", async () => {
  let resolve!: (value: string) => void;
  picker(() => new Promise<string>((done) => { resolve = done; }));
  useSettingsStore.setState({ codebaseDir: "" });
  render(<RobotCodeSettings />);
  fireEvent.click(screen.getByRole("button", { name: "Choose…" }));
  act(() => useProjectStore.setState((state) => ({ generation: state.generation + 1 })));
  await act(async () => { resolve("/old selection/src/main/java"); });
  expect(useSettingsStore.getState().codebaseDir).toBe("");
});
