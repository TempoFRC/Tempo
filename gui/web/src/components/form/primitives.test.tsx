import { describe, it, expect, vi } from "vitest";
import { useState } from "react";
import { act, render, screen, fireEvent } from "@testing-library/react";
import { FormRow } from "./FormRow";
import { NumberField } from "./NumberField";
import { SearchInput } from "./SearchInput";
import { Toggle } from "./Toggle";
import { MassField } from "./Controls";
import { parseMass } from "../../units/measurements";
import { selectOption } from "../../test/select";

function EditableMass({ initial = "135 lb", onChange = () => {} }: { initial?: string; onChange?: (value: string) => void }) {
  const [mass, setMass] = useState(initial);
  return <MassField label="Mass" value={mass} onChange={(value) => { setMass(value); onChange(value); }} />;
}

describe("primitives", () => {
  it("MassField commits a changed mass with three canonical decimals", () => {
    const onChange = vi.fn();
    render(<EditableMass onChange={onChange} />);
    const input = screen.getByLabelText("Mass");
    const unit = screen.getByLabelText("Mass unit");
    expect(input).toHaveValue("61.23");
    expect(unit).toHaveValue("kg");
    expect(Number((input as HTMLInputElement).value)).toBeCloseTo(61.23496995, 2);
    expect(onChange).not.toHaveBeenCalled();
    selectOption(unit, "lb");
    expect(input).toHaveValue("135");
    fireEvent.change(input, { target: { value: "140" } });
    expect(onChange).not.toHaveBeenCalled();
    fireEvent.blur(input);
    expect(parseMass(onChange.mock.lastCall![0])).toBe(63.503);
  });
  it.each([
    ["135 pounds", "61.23", "kg"], ["135LBS", "61.23", "kg"],
    ["54000 grams", "54", "kg"], ["16 ounces", "0.45", "kg"],
    ["54", "54", "kg"],
  ])("MassField displays an existing %s value without writing on mount", (initial, value, unit) => {
    const onChange = vi.fn();
    render(<EditableMass initial={initial} onChange={onChange} />);
    expect(screen.getByLabelText("Mass")).toHaveValue(value);
    expect(screen.getByLabelText("Mass unit")).toHaveValue(unit);
    expect(onChange).not.toHaveBeenCalled();
  });
  it.each(["", "-", "wrong", "135 lbf"])("MassField discards the invalid %s draft without writing on unit changes", (draft) => {
    const onChange = vi.fn();
    render(<EditableMass onChange={onChange} />);
    const input = screen.getByLabelText("Mass");
    fireEvent.change(input, { target: { value: draft } });
    expect(input).toHaveValue(draft);
    expect(input).toHaveAttribute("aria-invalid", "true");
    selectOption(screen.getByLabelText("Mass unit"), "lb");
    expect(Number((input as HTMLInputElement).value)).toBe(135);
    expect(input).not.toHaveAttribute("aria-invalid");
    expect(onChange).not.toHaveBeenCalled();
  });
  it("MassField accepts explicit units pasted over the selected unit", () => {
    const onChange = vi.fn();
    render(<EditableMass initial="54 kg" onChange={onChange} />);
    const input = screen.getByLabelText("Mass");
    fireEvent.change(input, { target: { value: "135 lbs" } });
    expect(input).toHaveValue("135 lbs");
    expect(onChange).not.toHaveBeenCalled();
    fireEvent.blur(input);
    expect(screen.getByLabelText("Mass unit")).toHaveValue("kg");
    expect(parseMass(onChange.mock.lastCall![0])).toBe(61.235);
    fireEvent.change(input, { target: { value: "6e1 kg" } });
    expect(input).toHaveValue("6e1 kg");
    expect(onChange).toHaveBeenLastCalledWith("61.235 kg");
    fireEvent.blur(input);
    expect(screen.getByLabelText("Mass unit")).toHaveValue("kg");
    expect(onChange).toHaveBeenLastCalledWith("60 kg");
  });
  it("MassField follows the preferred unit without rewriting mass on mount or blur", () => {
    const onChange = vi.fn();
    const rendered = render(<MassField label="Mass" value="61.23496995 kg" defaultUnit="lb" onChange={onChange} />);
    const input = screen.getByLabelText("Mass");
    expect(Number((input as HTMLInputElement).value)).toBeCloseTo(135, 12);
    expect(screen.getByLabelText("Mass unit")).toHaveValue("lb");
    fireEvent.blur(input);
    rendered.rerender(<MassField label="Mass" value="61.23496995 kg" defaultUnit="kg" onChange={onChange} />);
    expect(input).toHaveValue("61.23");
    expect(screen.getByLabelText("Mass unit")).toHaveValue("kg");
    expect(onChange).not.toHaveBeenCalled();
  });
  it("MassField retains a local unit choice until the preferred unit changes", () => {
    const onChange = vi.fn();
    const rendered = render(<MassField label="Mass" value="135 lb" defaultUnit="lb" onChange={onChange} />);
    selectOption(screen.getByLabelText("Mass unit"), "kg");
    expect(onChange).not.toHaveBeenCalled();
    rendered.rerender(<MassField label="Mass" value="61.23496995 kg" defaultUnit="lb" onChange={onChange} />);
    expect(screen.getByLabelText("Mass unit")).toHaveValue("kg");
    expect(screen.getByLabelText("Mass")).toHaveValue("61.23");
    expect(onChange).not.toHaveBeenCalled();
  });
  it("MassField preserves invalid drafts when the preferred unit changes", () => {
    const onChange = vi.fn();
    const rendered = render(<MassField label="Mass" value="- lb" defaultUnit="lb" onChange={onChange} />);
    rendered.rerender(<MassField label="Mass" value="- lb" defaultUnit="kg" onChange={onChange} />);
    expect(screen.getByLabelText("Mass")).toHaveValue("-");
    expect(screen.getByLabelText("Mass")).toHaveAttribute("aria-invalid", "true");
    expect(screen.getByLabelText("Mass unit")).toHaveValue("kg");
    expect(onChange).not.toHaveBeenCalled();
  });
  it("FormRow renders label + control", () => {
    render(<FormRow label="Mass"><input aria-label="mass" /></FormRow>);
    expect(screen.getByText("Mass")).toBeTruthy();
    expect(screen.getByLabelText("mass")).toBeTruthy();
  });
  it("NumberField fires onChange with a number + honors ariaLabel", () => {
    const on = vi.fn();
    render(<NumberField label="mass" ariaLabel="robot mass kg" value={5} onChange={on} />);
    fireEvent.change(screen.getByLabelText("robot mass kg"), { target: { value: "7" } });
    fireEvent.blur(screen.getByLabelText("robot mass kg"));
    expect(on).toHaveBeenCalledWith(7);
  });
  it("NumberField displays rounded limits without committing the rounded value", () => {
    const onChange = vi.fn();
    render(<NumberField ariaLabel="Acceleration" value={8.84702373} displayPrecision={2} onChange={onChange} />);
    const input = screen.getByLabelText("Acceleration");
    expect(input).toHaveValue("8.85");
    act(() => input.focus());
    expect(input).toHaveValue("8.85");
    act(() => input.blur());
    expect(input).toHaveValue("8.85");
    expect(onChange).not.toHaveBeenCalled();
  });
  it("NumberField Escape cancels drafts while Enter commits rounded arithmetic", () => {
    const onChange = vi.fn();
    render(<NumberField ariaLabel="Acceleration" value={8.84702373} displayPrecision={2} onChange={onChange} />);
    const input = screen.getByLabelText("Acceleration");
    act(() => input.focus());
    fireEvent.change(input, { target: { value: "2" } });
    fireEvent.keyDown(input, { key: "Escape" });
    expect(onChange).not.toHaveBeenCalled();
    expect(input).toHaveValue("8.85");
    act(() => input.focus());
    fireEvent.change(input, { target: { value: "10/3" } });
    fireEvent.keyDown(input, { key: "Enter" });
    expect(onChange).toHaveBeenCalledWith(3.3333);
  });
  it("SearchInput fires onChange with the text", () => {
    const on = vi.fn();
    render(<SearchInput value="" onChange={on} placeholder="Search" />);
    fireEvent.change(screen.getByPlaceholderText("Search"), { target: { value: "ab" } });
    fireEvent.blur(screen.getByPlaceholderText("Search"));
    expect(on).toHaveBeenCalledWith("ab");
  });
  it("Toggle fires onChange with the checked state + honors ariaLabel", () => {
    const on = vi.fn();
    render(<Toggle label="Reset odometry" ariaLabel="reset odometry" checked={false} onChange={on} />);
    fireEvent.click(screen.getByLabelText("reset odometry"));
    expect(on).toHaveBeenCalledWith(true);
  });
});
