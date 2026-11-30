import { describe, it, expect } from "vitest";
import { fieldImageSourceIssue } from "./packStore";
import { BUILTIN_FIELD_IMAGE_2026 } from "./images/fieldImages";

describe("what a backdrop may be named by", () => {
  it("refuses a web link, and says what to do instead", () => {
    // A served path keeps the 475 KB of image bytes out of the pack text and
    // needs no network at a competition.
    expect(fieldImageSourceIssue("https://raw.githubusercontent.com/x/y/2027-field.png")).toMatch(/cannot be a web link/);
    expect(fieldImageSourceIssue("http://example.test/f.png")).toMatch(/Choose image/);
  });

  it("takes the bundled render and any path the app serves", () => {
    expect(fieldImageSourceIssue(BUILTIN_FIELD_IMAGE_2026)).toBeNull();
    expect(fieldImageSourceIssue("/fields/mine.png")).toBeNull();
  });

  it("still takes an embedded picture, within the size limit", () => {
    expect(fieldImageSourceIssue("data:image/png;base64,iVBORw0KGgo=")).toBeNull();
    expect(fieldImageSourceIssue("data:image/png;base64," + "A".repeat(9_000_000))).toMatch(/limit/);
  });

  it("refuses what cannot be loaded", () => {
    expect(fieldImageSourceIssue("")).toMatch(/path or a data URL/);
    expect(fieldImageSourceIssue("C:\\\\Users\\\\me\\\\field.png")).toMatch(/path the app serves/);
    expect(fieldImageSourceIssue(42)).toMatch(/path or a data URL/);
  });
});
