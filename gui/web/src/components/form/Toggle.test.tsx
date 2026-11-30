import { expect, test, vi } from "vitest";
import { fireEvent, render, screen } from "@testing-library/react";
import { Toggle } from "./Toggle";

test("unset values are visibly and accessibly mixed without invoking onChange", () => {
  const onChange = vi.fn();
  const { rerender } = render(<Toggle label="Drive command" checked={false} indeterminate onChange={onChange} />);
  const input = screen.getByRole("checkbox", { name: "Drive command" });
  expect(input).toBePartiallyChecked();
  expect(input).toHaveAttribute("aria-checked", "mixed");
  expect(onChange).not.toHaveBeenCalled();
  fireEvent.click(input);
  expect(onChange).toHaveBeenLastCalledWith(true);
  rerender(<Toggle label="Drive command" checked onChange={onChange} />);
  expect(input).toBeChecked();
  expect(input).not.toBePartiallyChecked();
  fireEvent.click(input);
  expect(onChange).toHaveBeenLastCalledWith(false);
});

test("ordinary unchecked toggles remain unchecked and disabled mixed toggles cannot change", () => {
  const onChange = vi.fn();
  const { rerender } = render(<Toggle label="Example" checked={false} onChange={onChange} />);
  expect(screen.getByRole("checkbox")).not.toBeChecked();
  expect(screen.getByRole("checkbox")).not.toBePartiallyChecked();
  rerender(<Toggle label="Example" checked={false} indeterminate disabled onChange={onChange} />);
  expect(screen.getByRole("checkbox")).toBeDisabled();
  expect(screen.getByRole("checkbox")).toBePartiallyChecked();
  expect(onChange).not.toHaveBeenCalled();
});
