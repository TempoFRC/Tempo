import { fireEvent, render, screen, within } from "@testing-library/react";
import { expect, test, vi } from "vitest";
import { ChoiceCards, InspectorRow, InspectorSection } from "./InspectorSection";

test("choice cards expose one checked radio and report a pick", () => {
  const onChange = vi.fn();
  render(<ChoiceCards ariaLabel="Heading" value="hold" onChange={onChange} choices={[
    { value: "hold", title: "Hold", desc: "Keep the last heading." },
    { value: "fixed", title: "Fixed", desc: "Turn to an angle." },
    { value: "face", title: "Face", desc: "Aim at a point.", disabled: true },
  ]} />);
  const group = screen.getByRole("radiogroup", { name: "Heading" });
  expect(within(group).getByRole("radio", { name: /Hold/ })).toHaveAttribute("aria-checked", "true");
  expect(within(group).getByRole("radio", { name: /Fixed/ })).toHaveAttribute("aria-checked", "false");
  expect(within(group).getByRole("radio", { name: /Face/ })).toBeDisabled();
  fireEvent.click(within(group).getByRole("radio", { name: /Fixed/ }));
  expect(onChange).toHaveBeenCalledWith("fixed");
  fireEvent.click(within(group).getByRole("radio", { name: /Face/ }));
  expect(onChange).toHaveBeenCalledOnce();
});

test("a section shows its string hint behind the title and any other hint as text", () => {
  render(<>
    <InspectorSection title="Motion" hint="Limits for this leg." testid="motion"><span>body</span></InspectorSection>
    <InspectorSection hint={<em>Only when empty.</em>} error="Too fast"><span>body</span></InspectorSection>
  </>);
  const titled = screen.getByTestId("motion");
  expect(within(titled).getByRole("note", { name: "Limits for this leg." })).toBeInTheDocument();
  expect(within(titled).queryByText("Limits for this leg.")).toBeNull();
  expect(screen.getByText("Only when empty.")).toBeVisible();
  expect(screen.getByRole("alert")).toHaveTextContent("Too fast");
  expect(screen.getByRole("region", { name: "Motion" })).toBe(titled);
  // the hint sits beside the heading, so the heading's name is the title alone.
  const heading = within(titled).getByRole("heading", { level: 3 });
  expect(heading).toHaveAccessibleName("Motion");
  expect(heading).not.toContainElement(within(titled).getByRole("note"));
  expect(heading.parentElement).toHaveClass("isec__title");
});

test("a section without a string hint keeps its title as the heading element itself", () => {
  render(<InspectorSection title="Position" testid="position"><span>body</span></InspectorSection>);
  const heading = within(screen.getByTestId("position")).getByRole("heading", { level: 3, name: "Position" });
  expect(heading).toHaveClass("isec__title");
});

test("a row keeps its control's own accessible name", () => {
  render(<InspectorRow label="Speed" stack><input aria-label="max speed" /></InspectorRow>);
  expect(screen.getByLabelText("max speed")).toBeInTheDocument();
  expect(screen.getByText("Speed").closest(".irow")).toHaveClass("irow--stack");
});
