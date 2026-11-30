import { expect, test, vi } from "vitest";
import { render, screen, fireEvent } from "@testing-library/react";
import { UnitLengthField } from "./UnitLengthField";

const input = () => screen.getByLabelText("len") as HTMLInputElement;

test("an inline coordinate label names its input and preserves unit conversion", () => {
  const onChange = vi.fn();
  render(<UnitLengthField label="X" inlineLabel valueM={0.254} onChangeM={onChange} unit="in" />);
  const field = screen.getByLabelText("X") as HTMLInputElement;
  expect(field.value).toBe("10");
  expect(field.labels?.[0]).toHaveAttribute("for", field.id);
  fireEvent.change(field, { target: { value: "20" } });
  fireEvent.blur(field);
  expect(onChange).toHaveBeenCalledWith(0.508);
});

test("displays rounded lengths", () => {
  const { rerender } = render(<UnitLengthField ariaLabel="len" valueM={1.5875} onChangeM={() => {}} unit="in" />);
  expect(input().value).toBe("62.5");
  rerender(<UnitLengthField ariaLabel="len" valueM={0.6604} onChangeM={() => {}} unit="m" />);
  expect(input().value).toBe("0.66");
});

test("bare number commits in the active unit (inches to meters) on blur", () => {
  const fn = vi.fn();
  render(<UnitLengthField ariaLabel="len" valueM={0} onChangeM={fn} unit="in" />);
  fireEvent.change(input(), { target: { value: "62.5" } });
  fireEvent.blur(input());
  expect(fn).toHaveBeenCalledTimes(1);
  expect(fn.mock.calls[0][0]).toBe(1.588);
});

test("explicit suffix wins over the active unit", () => {
  const fn = vi.fn();
  render(<UnitLengthField ariaLabel="len" valueM={0} onChangeM={fn} unit="m" />);
  fireEvent.change(input(), { target: { value: "62.5 in" } });
  fireEvent.keyDown(input(), { key: "Enter" });
  fireEvent.blur(input()); // jsdom does not blur on Enter's .blur() reliably across versions; force commit
  expect(fn.mock.calls[0][0]).toBe(1.588);
});

test("invalid input reverts to the stored value without committing", () => {
  const fn = vi.fn();
  render(<UnitLengthField ariaLabel="len" valueM={2} onChangeM={fn} unit="m" />);
  fireEvent.change(input(), { target: { value: "not a length" } });
  fireEvent.blur(input());
  expect(fn).not.toHaveBeenCalled();
  expect(input().value).toBe("2");
});

test("Escape cancels the edit even though blur follows", () => {
  const fn = vi.fn();
  render(<UnitLengthField ariaLabel="len" valueM={2} onChangeM={fn} unit="m" />);
  fireEvent.change(input(), { target: { value: "9" } });
  fireEvent.keyDown(input(), { key: "Escape" });
  fireEvent.blur(input());
  expect(fn).not.toHaveBeenCalled();
  expect(input().value).toBe("2");
});

test("an invalid value is marked on the input, described by its message, and bordered in red until focused", () => {
  const { rerender } = render(<>
    <UnitLengthField ariaLabel="len" valueM={20} onChangeM={() => {}} unit="m" invalid describedBy="len-error" />
    <p id="len-error">Waypoint 1 is off the field.</p>
  </>);
  expect(input()).toHaveAttribute("aria-invalid", "true");
  expect(input()).toHaveAccessibleDescription("Waypoint 1 is off the field.");
  const box = input().parentElement!;
  expect(box.style.border).toBe("1px solid var(--tempo-red)");
  fireEvent.focus(input());
  expect(box.style.border).toBe("1px solid var(--tempo-accent)");
  fireEvent.blur(input());
  rerender(<UnitLengthField ariaLabel="len" valueM={2} onChangeM={() => {}} unit="m" />);
  expect(input()).not.toHaveAttribute("aria-invalid");
  expect(input()).not.toHaveAttribute("aria-describedby");
  expect(input().parentElement!.style.border).toBe("1px solid var(--tempo-line)");
});

test("minM clamps the committed value", () => {
  const fn = vi.fn();
  render(<UnitLengthField ariaLabel="len" valueM={1} onChangeM={fn} unit="m" minM={0} />);
  fireEvent.change(input(), { target: { value: "-4" } });
  fireEvent.blur(input());
  expect(fn).toHaveBeenCalledWith(0);
});
