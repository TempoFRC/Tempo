import { afterEach, expect, test, vi } from "vitest";
import { downloadTextFile, safeFilename } from "./saveFile";

afterEach(() => { vi.restoreAllMocks(); });

test("a text file leaves through an anchor download", () => {
  // jsdom has no object URLs; the anchor path only needs them to exist.
  const create = vi.fn(() => "blob:tempo"), revoke = vi.fn();
  Object.assign(URL, { createObjectURL: create, revokeObjectURL: revoke });
  const click = vi.spyOn(HTMLAnchorElement.prototype, "click").mockImplementation(() => {});
  try {
    downloadTextFile("Auto.java", "x");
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
