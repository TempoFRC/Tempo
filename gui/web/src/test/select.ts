import { fireEvent, within } from "@testing-library/react";

export function openSelect(control: HTMLElement): HTMLElement {
  if (control.getAttribute("aria-expanded") !== "true") fireEvent.click(control);
  const listId = control.getAttribute("aria-controls");
  const list = listId && document.getElementById(listId);
  if (!list) throw new Error(`Select did not open: ${control.getAttribute("aria-label") ?? control.textContent}`);
  return list;
}

export function selectOption(control: HTMLElement, value: string): void {
  const option = within(openSelect(control)).getAllByRole("option").find((item) => item.getAttribute("data-value") === value);
  if (!option) throw new Error(`Select has no option with value ${value}`);
  if (option.getAttribute("aria-disabled") === "true") throw new Error(`Select option is disabled: ${value}`);
  fireEvent.click(option);
}

export function selectOptions(control: HTMLElement): HTMLElement[] {
  const options = within(openSelect(control)).getAllByRole("option");
  fireEvent.keyDown(control, { key: "Escape" });
  return options;
}

export function selectedOption(control: HTMLElement): HTMLElement {
  const option = selectOptions(control).find((item) => item.getAttribute("aria-selected") === "true");
  if (!option) throw new Error("Select has no selected option");
  return option;
}
