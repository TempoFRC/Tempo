import { afterEach, expect, test, vi } from "vitest";
import { pickWorkspaceFile } from "./workspaceIo";

afterEach(() => vi.restoreAllMocks());

function capturePicker() {
  const create = document.createElement.bind(document);
  let input: HTMLInputElement | undefined;
  vi.spyOn(document, "createElement").mockImplementation((tag: string) => {
    const element = create(tag);
    if (tag === "input") { input = element as HTMLInputElement; input.click = vi.fn(); }
    return element;
  });
  return () => input!;
}

test("a cancelled file dialog resolves null", async () => {
  const picker = capturePicker();
  const result = pickWorkspaceFile();
  const input = picker();
  expect(input.type).toBe("file");
  expect(input.click).toHaveBeenCalledOnce();
  input.dispatchEvent(new Event("cancel"));
  await expect(result).resolves.toBeNull();
});

test("a change without a file resolves null", async () => {
  const picker = capturePicker();
  const result = pickWorkspaceFile();
  picker().dispatchEvent(new Event("change"));
  await expect(result).resolves.toBeNull();
});

test("a malformed file resolves an error result", async () => {
  const picker = capturePicker();
  const result = pickWorkspaceFile();
  const input = picker();
  Object.defineProperty(input, "files", { value: [new File(["not json"], "w.json", { type: "application/json" })] });
  input.dispatchEvent(new Event("change"));
  await expect(result).resolves.toMatchObject({ ok: false });
});
