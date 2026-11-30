import { expect, test, vi } from "vitest";
import { render, screen, fireEvent } from "@testing-library/react";
import { Disclosure } from "./Disclosure";

test("collapsed by default; toggles open/closed and reports via aria-expanded", () => {
  render(<Disclosure title="Motion"><div>inner body</div></Disclosure>);
  const trigger = screen.getByRole("button", { name: /motion/i });
  expect(trigger).toHaveAttribute("aria-expanded", "false");
  fireEvent.click(trigger);
  expect(trigger).toHaveAttribute("aria-expanded", "true");
});

test("defaultOpen renders expanded", () => {
  render(<Disclosure title="Motion" defaultOpen><div>inner body</div></Disclosure>);
  expect(screen.getByRole("button", { name: /motion/i })).toHaveAttribute("aria-expanded", "true");
});

test("can be controlled via open + onToggle", () => {
  const onToggle = vi.fn();
  render(<Disclosure title="Constraints" open={false} onToggle={onToggle}><div>x</div></Disclosure>);
  fireEvent.click(screen.getByRole("button", { name: /constraints/i }));
  expect(onToggle).toHaveBeenCalledWith(true);
});

test("the trigger identifies its panel and collapsing preserves unfinished input", () => {
  render(<Disclosure title="Region" summary="Rectangle" marked defaultOpen><input aria-label="region name" /></Disclosure>);
  const trigger = screen.getByRole("button", { name: "Region Rectangle" });
  const input = screen.getByRole("textbox", { name: "region name" });
  const body = document.getElementById(trigger.getAttribute("aria-controls")!);
  expect(body).toContainElement(input);
  expect(body).toBeVisible();
  fireEvent.change(input, { target: { value: "Pickup" } });
  fireEvent.click(trigger);
  expect(body).not.toBeVisible();
  expect(screen.queryByRole("textbox", { name: "region name" })).not.toBeInTheDocument();
  expect(trigger).toHaveTextContent("Rectangle");
  fireEvent.click(trigger);
  expect(input).toBeVisible();
  expect(input).toHaveValue("Pickup");
});

test("help has its own focus target outside the disclosure trigger", () => {
  render(<Disclosure title="Region" hint="The route stays inside this region."><div>body</div></Disclosure>);
  const trigger = screen.getByRole("button", { name: "Region" });
  const help = screen.getByRole("note");
  expect(trigger).not.toContainElement(help);
  fireEvent.click(help);
  expect(trigger).toHaveAttribute("aria-expanded", "false");
});
