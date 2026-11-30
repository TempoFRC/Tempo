import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { isTauri } from "../../platform/tauriBridge";
import { readCodeFile, writeCodeFile } from "../sync/sourceFiles";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "./robotStore";
import { bindRobotConstant } from "./constantBindings";
import { connectRobotConstants, constantsBlocker, disconnectRobotConstants, mergeCatalogs, refreshRobotConstants,
  sourceConstantValues, useConstantStore } from "./constantStore";
import { catalogRobotConstants } from "./constantCatalog";

vi.mock("../sync/sourceFiles", () => ({ readCodeFile: vi.fn(), writeCodeFile: vi.fn() }));
vi.mock("../../platform/tauriBridge", () => ({ isTauri: vi.fn(), readFile: vi.fn(), writeFile: vi.fn() }));
vi.mock("../../workspace/persist", () => ({ save: vi.fn(), loadPersisted: vi.fn() }));

const ROOT = "/robot", PATH = "src/main/java/frc/robot/Constants.java";
const source = (mass = "54", extra = "") => `package frc.robot;\npublic class Constants {\n  public static final double mass = ${mass};\n${extra}\n}`;
const deferred = <T,>() => {
  let resolve!: (value: T) => void, reject!: (reason: unknown) => void;
  const promise = new Promise<T>((yes, no) => { resolve = yes; reject = no; });
  return { promise, resolve, reject };
};
const bindMass = (value = 54) => useRobotStore.getState().setRobot((cfg) => bindRobotConstant(cfg, "mass", { expression: "frc.robot.Constants.mass", value }));

beforeEach(() => {
  vi.resetAllMocks();
  localStorage.clear();
  vi.mocked(isTauri).mockReturnValue(true);
  vi.mocked(readCodeFile).mockResolvedValue(source());
  useSettingsStore.setState({ codebaseDir: ROOT, defaultLang: "java" });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  disconnectRobotConstants();
  useConstantStore.setState({ connection: null, catalog: null, error: null, loading: false });
});
afterEach(() => vi.restoreAllMocks());

describe("robot constants connection", () => {
  it("connects using reads and persists the exact project and file", async () => {
    await connectRobotConstants({ root: ROOT, path: PATH });
    expect(useConstantStore.getState().connection).toEqual({ root: ROOT, paths: [PATH], auto: false });
    expect(useConstantStore.getState().catalog!.constants[0].value).toBe(54);
    expect(JSON.parse(localStorage.getItem("tempo.constants.v2")!)).toEqual({ root: ROOT, paths: [PATH], auto: false });
    expect(readCodeFile).toHaveBeenCalledWith(ROOT, PATH);
    expect(writeCodeFile).not.toHaveBeenCalled();
  });

  it("requires a Java, Python or C++ file before reading source", async () => {
    await expect(connectRobotConstants({ root: ROOT, path: "Constants.txt" })).rejects.toThrow(/Java, Python or C\+\+/);
    expect(readCodeFile).not.toHaveBeenCalled();
    expect(useConstantStore.getState().connection).toBeNull();
  });

  it("updates bound values after a source save and preserves references", async () => {
    await connectRobotConstants({ root: ROOT, path: PATH });
    bindMass();
    vi.mocked(readCodeFile).mockResolvedValue(source("60"));
    await refreshRobotConstants();
    expect(useRobotStore.getState().config.mass).toBe("60 kg");
    expect(useRobotStore.getState().config.constantBindings!.mass).toEqual({ expression: "frc.robot.Constants.mass", value: 60 });
    expect(useConstantStore.getState().error).toBeNull();
    expect(writeCodeFile).not.toHaveBeenCalled();
  });

  it("refreshes an explicitly converted pounds binding", async () => {
    vi.mocked(readCodeFile).mockResolvedValue(source("120"));
    await connectRobotConstants({ root: ROOT, path: PATH });
    useRobotStore.getState().setRobot((cfg) => bindRobotConstant(cfg, "mass", { expression: "(frc.robot.Constants.mass * 0.45359237)", value: 54.4310844 }));
    vi.mocked(readCodeFile).mockResolvedValue(source("130"));
    await refreshRobotConstants();
    expect(useRobotStore.getState().config.mass).toBe("58.967 kg");
  });

  it.each(["removed", "unresolved", "invalid"])("retains last valid values when a binding becomes %s", async (kind) => {
    await connectRobotConstants({ root: ROOT, path: PATH });
    bindMass();
    const previous = useRobotStore.getState().config;
    vi.mocked(readCodeFile).mockResolvedValue(kind === "removed" ? "package frc.robot; public class Constants {}"
      : source(kind === "unresolved" ? "readHardware()" : "-1"));
    await refreshRobotConstants();
    expect(useRobotStore.getState().config).toBe(previous);
    expect(constantsBlocker()).toMatch(/last valid values|unavailable/i);
  });

  it("retains the last catalog and robot values after a source read failure", async () => {
    await connectRobotConstants({ root: ROOT, path: PATH });
    bindMass();
    const previous = useRobotStore.getState().config, catalog = useConstantStore.getState().catalog;
    vi.mocked(readCodeFile).mockRejectedValue(new Error("Source file not found"));
    await refreshRobotConstants();
    expect(useRobotStore.getState().config).toBe(previous);
    expect(useConstantStore.getState().catalog).toBe(catalog);
    expect(constantsBlocker()).toBe("Source file not found");
  });

  it("does not partially update multiple bindings when one cannot resolve", async () => {
    vi.mocked(readCodeFile).mockResolvedValue(source("54", "public static final double current = 80;"));
    await connectRobotConstants({ root: ROOT, path: PATH });
    bindMass();
    useRobotStore.getState().setRobot((cfg) => bindRobotConstant(cfg, "slip", { expression: "frc.robot.Constants.current", value: 80 }));
    const previous = useRobotStore.getState().config;
    vi.mocked(readCodeFile).mockResolvedValue(source("60", "public static final double current = hardware.current();"));
    await refreshRobotConstants();
    expect(useRobotStore.getState().config).toBe(previous);
    expect(useConstantStore.getState().error).toMatch(/slip/);
  });

  it("discards a pending refresh when the project changes", async () => {
    await connectRobotConstants({ root: ROOT, path: PATH });
    bindMass();
    const catalog = useConstantStore.getState().catalog, pending = deferred<string>();
    vi.mocked(readCodeFile).mockReturnValueOnce(pending.promise);
    const refresh = refreshRobotConstants();
    useSettingsStore.setState({ codebaseDir: "/different-robot" });
    pending.resolve(source("70"));
    await refresh;
    expect(useConstantStore.getState().catalog).toBe(catalog);
    expect(useRobotStore.getState().config.mass).toBe("54 kg");
    expect(constantsBlocker()).toMatch(/Reconnect/);
  });

  it("rejects a pending connection when its project changes", async () => {
    const pending = deferred<string>();
    vi.mocked(readCodeFile).mockReturnValueOnce(pending.promise);
    const connect = connectRobotConstants({ root: ROOT, path: PATH });
    useSettingsStore.setState({ codebaseDir: "/different-robot" });
    pending.resolve(source());
    await expect(connect).rejects.toThrow(/project.*changed/);
    expect(useConstantStore.getState().connection).toBeNull();
    expect(localStorage.getItem("tempo.constants.v2")).toBeNull();
  });

  it("lets the latest refresh win when source reads resolve out of order", async () => {
    await connectRobotConstants({ root: ROOT, path: PATH });
    bindMass();
    const old = deferred<string>();
    vi.mocked(readCodeFile).mockReturnValueOnce(old.promise).mockResolvedValueOnce(source("61"));
    const oldRefresh = refreshRobotConstants();
    await refreshRobotConstants();
    old.resolve(source("59"));
    await oldRefresh;
    expect(useRobotStore.getState().config.mass).toBe("61 kg");
  });

  it("retains the latest connection when an older request resolves later", async () => {
    const old = deferred<string>();
    vi.mocked(readCodeFile).mockReturnValueOnce(old.promise);
    const oldConnection = connectRobotConstants({ root: ROOT, path: PATH }).catch(() => undefined);
    await connectRobotConstants({ root: ROOT, path: "src/Other.java" });
    old.resolve(source("59"));
    await oldConnection;
    expect(useConstantStore.getState().connection!.paths).toEqual(["src/Other.java"]);
  });

  it("disconnects without changing numeric values or editing the source", async () => {
    await connectRobotConstants({ root: ROOT, path: PATH });
    bindMass();
    const pending = deferred<string>();
    vi.mocked(readCodeFile).mockReturnValueOnce(pending.promise);
    const refresh = refreshRobotConstants();
    disconnectRobotConstants();
    pending.resolve(source("70"));
    await refresh;
    expect(useRobotStore.getState().config.mass).toBe("54 kg");
    expect(useRobotStore.getState().config.constantBindings).toBeUndefined();
    expect(useConstantStore.getState().connection).toBeNull();
    expect(localStorage.getItem("tempo.constants.v1")).toBeNull();
    expect(localStorage.getItem("tempo.constants.v2")).toBeNull();
    expect(writeCodeFile).not.toHaveBeenCalled();
  });

  it("keeps the previous connection if persistent storage rejects the new file", async () => {
    await connectRobotConstants({ root: ROOT, path: PATH });
    const previous = useConstantStore.getState().connection;
    vi.spyOn(Storage.prototype, "setItem").mockImplementation(() => { throw new Error("Storage full"); });
    await expect(connectRobotConstants({ root: ROOT, path: "src/Other.java" })).rejects.toThrow(/Storage full/);
    expect(useConstantStore.getState().connection).toBe(previous);
  });

  it("adds short references only when source imports or package membership establish them", () => {
    const catalog = mergeCatalogs([{ path: PATH, lang: "java", catalog: catalogRobotConstants(source()) }]);
    expect(sourceConstantValues("package other;", catalog)).toEqual({ "frc.robot.Constants.mass": 54 });
    expect(sourceConstantValues("package frc.robot;", catalog)["Constants.mass"]).toBe(54);
    expect(sourceConstantValues("import frc.robot.Constants;", catalog)["Constants.mass"]).toBe(54);
    expect(sourceConstantValues("import static frc.robot.Constants.mass;", catalog).mass).toBe(54);
    expect(sourceConstantValues("// import static frc.robot.Constants.mass;", catalog).mass).toBeUndefined();
    expect(sourceConstantValues('class Drive { String text = "import frc.robot.Constants;"; }', catalog)["Constants.mass"]).toBeUndefined();
    expect(sourceConstantValues("import frc.robot.Constants.*;", catalog).mass).toBeUndefined();
  });
});
