import { useState } from "react";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { expect, test, vi } from "vitest";
import { OptionalNumberField } from "./OptionalNumberField";

test("rounded display preserves the stored number when focused and blurred without an edit", () => {
  const change = vi.fn();
  render(<OptionalNumberField ariaLabel="Acceleration" value={8.84702373} displayPrecision={2} onChange={change} />);
  const input = screen.getByLabelText("Acceleration");
  expect(input).toHaveValue("8.85");
  act(() => input.focus());
  expect(input).toHaveValue("8.85");
  act(() => input.blur());
  expect(input).toHaveValue("8.85");
  expect(change).not.toHaveBeenCalled();
});

test("precise edits, arithmetic and empty values retain their stored meaning", () => {
  const change = vi.fn();
  function Example() {
    const [value, setValue] = useState<number | null>(8.84702373);
    return <OptionalNumberField ariaLabel="Acceleration" value={value} displayPrecision={2}
      onChange={(next) => { setValue(next); change(next); }} />;
  }
  render(<Example />);
  const input = screen.getByLabelText("Acceleration");
  act(() => input.focus());
  fireEvent.change(input, { target: { value: "10/3" } });
  fireEvent.keyDown(input, { key: "Enter" });
  expect(change).toHaveBeenLastCalledWith(3.3333);
  expect(input).toHaveValue("3.33");
  act(() => input.focus());
  expect(input).toHaveValue("3.33");
  fireEvent.change(input, { target: { value: "" } });
  fireEvent.keyDown(input, { key: "Enter" });
  expect(change).toHaveBeenLastCalledWith(null);
  expect(input).toHaveValue("");
});

test("Escape discards the draft without committing a rounded or edited value", () => {
  const change = vi.fn();
  render(<OptionalNumberField ariaLabel="Acceleration" value={8.84702373} displayPrecision={2} onChange={change} />);
  const input = screen.getByLabelText("Acceleration");
  act(() => input.focus());
  fireEvent.change(input, { target: { value: "2" } });
  fireEvent.keyDown(input, { key: "Escape" });
  expect(input).toHaveValue("8.85");
  expect(change).not.toHaveBeenCalled();
  act(() => input.focus());
  expect(input).toHaveValue("8.85");
});
