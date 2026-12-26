import { describe, it } from "vitest";
import { packName, renameToml, newPackToml, packView, clearPackViewCache } from "./packDoc";

beforeEach(() => clearPackViewCache());

test("a pack's name is read out of the document, not stored beside it", () => {
  expect(packName(newPackToml("Verify Field"))).toBe("Verify Field");
});

test("a leading blank line does not hide [meta]", () => {
  // the name lives in [meta], which a document may open a blank line ahead
  // of.
  expect(packName('\n[meta]\nname = "Late Start"\nyear = 2026\n')).toBe("Late Start");
});

test("a document with no name falls back rather than showing an empty title", () => {
  expect(packName("[field]\nlengthM = 16.0\n")).toBe("Untitled pack");
});

test("renaming rewrites the name line and leaves the rest of the document alone", () => {
  const before = newPackToml("Old");
  const after = renameToml(before, "New");
  expect(packName(after)).toBe("New");
  expect(after.split("\n").length).toBe(before.split("\n").length);
  expect(after).toContain("origin =");
});

test("renaming a document that has no [meta] name adds one", () => {
  const after = renameToml("[meta]\nyear = 2026\n\n[field]\n", "Fresh");
  expect(packName(after)).toBe("Fresh");
});

test("a quote in a name is escaped, so renaming cannot break the document", () => {
  const after = renameToml(newPackToml("Old"), 'The "Real" Field');
  expect(packView(after)).not.toBeNull();
  expect(packName(after)).toBe('The "Real" Field');
});

test("a new pack parses", () => {
  const view = packView(newPackToml("Verify Field"));
  expect(view).not.toBeNull();
  expect(view!.name).toBe("Verify Field");
  expect(view!.shapes).toEqual([]);
});

test("a document that does not parse views as null rather than throwing", () => {
  expect(packView("[field]\nlengthM = oops\n")).toBeNull();
});

test("the same text views to the same object, so re-renders do not re-parse", () => {
  const toml = newPackToml("Cached");
  expect(packView(toml)).toBe(packView(toml));
});

describe("a [meta] name written as a quoted key or a literal string", () => {
  const field = '\n[field]\nlengthM = 16.0\nwidthM = 8.0\norigin = "alwaysBlue"\nsymmetry = "rotational"\n';
  it.each([
    ['"name" = "Practice"', "Practice"],
    ["'name' = \"Practice\"", "Practice"],
    ["name = 'Practice'", "Practice"],
    ["name = 'C:\\fields\\practice'", "C:\\fields\\practice"],
  ])("reads %s", (line, name) => {
    expect(packName(`[meta]\n${line}\nyear = 2026\nversion = 1\n${field}`)).toBe(name);
  });

  it.each(['"name" = "Practice"', "name = 'Practice'", "'name' = 'Practice' # the practice field"])("renames %s in place, with one name key", (line) => {
    const renamed = renameToml(`[meta]\n${line}\nyear = 2026\nversion = 1\n${field}`, "Week 1");
    expect(renamed.match(/name/g)).toHaveLength(1);
    expect(packName(renamed)).toBe("Week 1");
    expect(packView(renamed)?.name).toBe("Week 1");
  });
});
