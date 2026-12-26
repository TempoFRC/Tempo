import { act, cleanup, renderHook, waitFor } from "@testing-library/react";
import { afterEach, expect, test, vi } from "vitest";
import { useProjectStore } from "../../workspace/projectStore";
import { usePackStore } from "../packs/packStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useConstantStore } from "../robot/constantStore";
import { useCodeProject } from "./codeProject";

const pack = usePackStore.getState().getActivePackToml;
const files = [] as const;
afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  usePackStore.setState({ getActivePackToml: pack });
  useConstantStore.setState(useConstantStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
});

test("a pending project read does not show another project's field as its own", async () => {
  let finish!: (value: string | null) => void;
  const invoke = (command: string, args?: Record<string, unknown>) => {
    if (command !== "read_deploy_pack") return Promise.resolve(undefined);
    return args?.root === "/first" ? Promise.resolve("first field") : new Promise<string | null>((resolve) => { finish = resolve; });
  };
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  usePackStore.setState({ getActivePackToml: () => "current field" });
  useSettingsStore.setState({ codebaseDir: "/first/src/main/java", defaultLang: "java" });
  const { result } = renderHook(() => useCodeProject(files));
  await waitFor(() => expect(result.current.deploy?.copy).toBe("first field"));
  act(() => useSettingsStore.setState({ codebaseDir: "/second/src/main/java" }));
  expect(result.current.deploy).toMatchObject({ root: "/second", copy: undefined });
  await waitFor(() => expect(finish).toBeTypeOf("function"));
  await act(async () => finish("second field"));
  expect(result.current.deploy?.copy).toBe("second field");
});

test("replacing the workspace clears field and constants receipts until both are read again", async () => {
  let finishField!: (value: string | null) => void;
  let finishConstants!: (value: string) => void;
  let replaced = false;
  const invoke = (command: string) => {
    if (command === "read_deploy_pack") return !replaced ? Promise.resolve("old field")
      : new Promise<string | null>((resolve) => { finishField = resolve; });
    if (command === "read_code_file") return !replaced ? Promise.resolve("old constants")
      : new Promise<string>((resolve) => { finishConstants = resolve; });
    return Promise.resolve(undefined);
  };
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  usePackStore.setState({ getActivePackToml: () => "current field" });
  const root = "/project/src/main/java";
  useSettingsStore.setState({ codebaseDir: root, defaultLang: "java" });
  useConstantStore.setState({ connection: { root, paths: ["Constants.java"], auto: false } });
  const { result } = renderHook(() => useCodeProject(files));
  await waitFor(() => expect(result.current.constants[0]?.source).toBe("old constants"));
  expect(result.current.deploy?.copy).toBe("old field");
  replaced = true;
  act(() => useProjectStore.setState((state) => ({ generation: state.generation + 1 })));
  expect(result.current.deploy?.copy).toBeUndefined();
  expect(result.current.constants[0]?.source).toBeNull();
  await waitFor(() => { expect(finishField).toBeTypeOf("function"); expect(finishConstants).toBeTypeOf("function"); });
  await act(async () => { finishField("new field"); finishConstants("new constants"); });
  expect(result.current.deploy?.copy).toBe("new field");
  expect(result.current.constants[0]?.source).toBe("new constants");
});
