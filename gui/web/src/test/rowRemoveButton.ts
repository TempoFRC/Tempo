import { expect } from "vitest";

export function expectRowRemoveButton(button: HTMLElement) {
  expect(button).toHaveAttribute("aria-label", expect.stringMatching(/^Remove /));
  expect(button).toHaveAttribute("title", expect.stringMatching(/^Remove/));
  expect(button).toHaveStyle({ width: "28px", height: "28px" });
  const icon = button.querySelector("[data-icon]");
  expect(icon).toHaveAttribute("data-icon", "close");
  expect(icon).toHaveAttribute("aria-hidden", "true");
  expect(icon).toHaveStyle({ width: "14px", height: "14px" });
  expect(icon?.querySelector("svg")).toBeInTheDocument();
}
