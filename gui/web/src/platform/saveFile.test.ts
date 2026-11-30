import { afterEach, expect, test, vi } from "vitest";
import { safeFilename, saveTextFile } from "./saveFile";

afterEach(() => { delete (window as any).__TAURI__; vi.restoreAllMocks(); });

test("a failed desktop write rejects with the shell's message", async () => {
  const invoke = vi.fn().mockRejectedValue("write /robot/code/Auto.java: Permission denied (os error 13)");
  (window as any).__TAURI__ = { core: { invoke } };
  await expect(saveTextFile("/robot/code", "Auto.java", "class Auto {}")).rejects.toBe("write /robot/code/Auto.java: Permission denied (os error 13)");
  expect(invoke).toHaveBeenCalledWith("write_file", { path: "/robot/code/Auto.java", contents: "class Auto {}" });
});

test("a successful desktop write resolves after the shell confirms it", async () => {
  const invoke = vi.fn().mockResolvedValue(undefined);
  (window as any).__TAURI__ = { core: { invoke } };
  await expect(saveTextFile("code", "Auto.java", "x")).resolves.toBeUndefined();
  expect(invoke).toHaveBeenCalledOnce();
});

test("the browser downloads the file and resolves", async () => {
  // jsdom has no object URLs; the anchor path only needs them to exist.
  const create = vi.fn(() => "blob:tempo"), revoke = vi.fn();
  Object.assign(URL, { createObjectURL: create, revokeObjectURL: revoke });
  const click = vi.spyOn(HTMLAnchorElement.prototype, "click").mockImplementation(() => {});
  try {
    await expect(saveTextFile("code", "Auto.java", "x")).resolves.toBeUndefined();
    expect(create).toHaveBeenCalledOnce();
    expect(click).toHaveBeenCalledOnce();
    expect(revoke).toHaveBeenCalledWith("blob:tempo");
  } finally {
    delete (URL as Partial<typeof URL>).createObjectURL; delete (URL as Partial<typeof URL>).revokeObjectURL;
  }
});

test("safeFilename keeps a basename and replaces characters a filesystem rejects", () => {
  expect(safeFilename("../dir/My Auto?.java")).toBe("My-Auto-.java");
  expect(safeFilename("   ")).toBe("tempo-source.txt");
  expect(safeFilename("C:\\robot\\Auto.java")).toBe("Auto.java");
});
