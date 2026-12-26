import { afterEach, vi } from "vitest";
import { isTauri, invoke } from "./tauriBridge";

afterEach(() => { delete (window as any).__TAURI__; });

test("isTauri is false without the global", () => {
  expect(isTauri()).toBe(false);
});

test("isTauri true and invoke forwards to __TAURI__.core.invoke", async () => {
  const spy = vi.fn().mockResolvedValue("ok");
  (window as any).__TAURI__ = { core: { invoke: spy } };
  expect(isTauri()).toBe(true);
  await expect(invoke("read_file", { path: "tempo-paths-v2.json" })).resolves.toBe("ok");
  expect(spy).toHaveBeenCalledWith("read_file", { path: "tempo-paths-v2.json" });
});

test("invoke throws when not in Tauri", async () => {
  await expect(invoke("read_file")).rejects.toThrow(/not in Tauri/);
});
