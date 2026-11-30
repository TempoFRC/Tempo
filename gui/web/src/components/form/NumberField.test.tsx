import { fireEvent, render, screen } from "@testing-library/react";
import { describe, expect, it, vi } from "vitest";
import { NumberField } from "./NumberField";

describe("calculated number fields", () => {
  it("keeps read-only values visible without accepting typing or stepping", () => {
    const onChange = vi.fn();
    render(<NumberField ariaLabel="Calculated" value={1.23456} displayPrecision={2} readOnly onChange={onChange} />);
    const input = screen.getByLabelText("Calculated");
    expect(input).toHaveAttribute("readonly");
    expect(input).toHaveValue("1.23");
    fireEvent.focus(input);
    fireEvent.change(input, { target: { value: "8" } });
    fireEvent.keyDown(input, { key: "ArrowUp" });
    fireEvent.keyDown(input, { key: "ArrowDown" });
    fireEvent.blur(input);
    expect(input).toHaveValue("1.23");
    expect(onChange).not.toHaveBeenCalled();
  });

  it("discards an unfinished custom draft when the source becomes calculated", () => {
    const onChange = vi.fn();
    const { rerender } = render(<NumberField ariaLabel="Value" value={2} onChange={onChange} />);
    const input = screen.getByLabelText("Value");
    fireEvent.focus(input);
    fireEvent.change(input, { target: { value: "3+" } });
    rerender(<NumberField ariaLabel="Value" value={4} readOnly onChange={onChange} />);
    fireEvent.blur(input);
    expect(input).toHaveValue("4");
    expect(onChange).not.toHaveBeenCalled();
    rerender(<NumberField ariaLabel="Value" value={4} onChange={onChange} />);
    fireEvent.change(input, { target: { value: "3*2" } });
    fireEvent.blur(input);
    expect(onChange).toHaveBeenCalledWith(6);
  });
});
