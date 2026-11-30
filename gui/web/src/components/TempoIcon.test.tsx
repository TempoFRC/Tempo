import { expect, test } from "vitest";
import { render, screen } from "@testing-library/react";
import icon from "@assets/brand/tempoIcon.svg?raw";
import { TempoIcon } from "./TempoIcon";
import { Wordmark } from "./Wordmark";

test("the shared icon preserves the supplied geometry and editable colors", () => {
  const { container } = render(<TempoIcon size={24} />);
  const mark = container.querySelector(".tempo-brand-icon")!;
  expect(mark).toHaveAttribute("aria-hidden", "true");
  expect(mark).toHaveStyle({ width: "24px", height: "24px" });
  expect(mark.querySelector("svg")).toHaveAttribute("viewBox", "0 0 32 32");
  const rects = [...mark.querySelectorAll("rect")];
  expect(rects).toHaveLength(4);
  expect(rects[0]).toHaveAttribute("rx", "6");
  expect(rects.slice(1).map((rect) => [rect.getAttribute("x"), rect.getAttribute("y"), rect.getAttribute("height")]))
    .toEqual([["7", "8", "16"], ["14", "11", "10"], ["21", "6", "20"]]);
  expect(icon).toContain("var(--tempo-icon-accent, #ffc544)");
  expect(icon).toContain("var(--tempo-icon-background, #161616)");
});

test("the wordmark draws the name and the shared icon, without SVG text", () => {
  const { container } = render(<Wordmark />);
  const name = screen.getByLabelText("Tempo");
  expect(name).toHaveTextContent(/^Tempo$/);
  expect(name.nextElementSibling).toHaveClass("tempo-brand-icon");
  expect(name.nextElementSibling?.nextElementSibling).toBeNull();
  expect(screen.queryByText("GUI")).toBeNull();
  expect(container.querySelector("svg text")).toBeNull();
});
