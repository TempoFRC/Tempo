import { describe, expect, it } from "vitest";
import { copyName, uniqueName } from "./names";
import { MAX_SETLIST_STRING_LENGTH } from "../features/autos/tree";

describe("project names", () => {
  it("number a taken name from 2", () => {
    expect(uniqueName("New Path", [])).toBe("New Path");
    expect(uniqueName("New Path", ["New Path", "New Path 2"])).toBe("New Path 3");
  });
  it("name a copy, then number later copies", () => {
    expect(copyName("Depot Run", ["Depot Run"])).toBe("Depot Run copy");
    expect(copyName("Depot Run", ["Depot Run", "Depot Run copy"])).toBe("Depot Run copy 2");
  });
  it("shorten a long name so the copy's name still loads", () => {
    const long = "x".repeat(MAX_SETLIST_STRING_LENGTH);
    const first = copyName(long, [long]);
    const second = copyName(long, [long, first]);
    expect(first).toHaveLength(MAX_SETLIST_STRING_LENGTH);
    expect(first.endsWith(" copy")).toBe(true);
    expect(second).toHaveLength(MAX_SETLIST_STRING_LENGTH);
    expect(second.endsWith(" copy 2")).toBe(true);
  });
});
