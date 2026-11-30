import { it, expect } from "vitest";
import { applyTheme } from "../styles/themes";

it("preserves the live scale when applying the fixed 10219 palette", () => {
  const root = document.documentElement.style;
  const previous = root.getPropertyValue("--ui-scale");
  try {
    root.setProperty("--ui-scale", "1.2");
    applyTheme();
    expect(root.getPropertyValue("--ui-scale")).toBe("1.2");
  } finally {
    if (previous) root.setProperty("--ui-scale", previous);
    else root.removeProperty("--ui-scale");
  }
});
