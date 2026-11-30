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
