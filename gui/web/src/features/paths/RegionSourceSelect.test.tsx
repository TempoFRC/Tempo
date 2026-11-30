import { act, render, screen } from "@testing-library/react";
import { beforeEach, expect, test, vi } from "vitest";
import { RegionSourceSelect } from "./RegionSourceSelect";
import { usePackStore } from "../packs/packStore";
import { selectOption, selectOptions } from "../../test/select";

beforeEach(() => {
  usePackStore.setState(usePackStore.getInitialState(), true);
  const pack = usePackStore.getState().addPackToml(`[meta]
name = "Areas"
year = 2026
version = 1
[field]
lengthM = 16
widthM = 8
origin = "alwaysBlue"
symmetry = "rotational"
[[obstacles]]
id = "hub"
shape = "rectangle"
minM = [4, 3]
maxM = [5, 4]
[[terrain]]
id = "bumpLeft"
mirrorH = "bumpRight"
shape = "rectangle"
minM = [4, 5]
maxM = [5, 6]
[[regions]]
id = "scoringLeft"
mirrorH = "scoringRight"
shape = "rectangle"
minM = [0, 5]
maxM = [3, 7]
[[regions]]
id = "protected"
shape = "circle"
centerM = [7, 4]
radiusM = 1
effect = "avoid"
`);
  usePackStore.getState().setActivePack(pack.id);
});

test.each([true, false])("area choices include only regions and custom geometry (keep=%s)", (keep) => {
  const onChange = vi.fn();
  render(<RegionSourceSelect ariaLabel="Area" keep={keep} value={{ kind: "zone", id: "scoringLeft" }} onChange={onChange} />);
  const picker = screen.getByRole("combobox", { name: "Area" });
  expect(selectOptions(picker).map((option) => option.textContent)).toEqual([
    "scoringLeft", "scoringRight", "protected", "Custom rectangle", "Custom circle", ...(!keep ? ["Custom square"] : []),
  ]);
  selectOption(picker, "zone:scoringRight");
  expect(onChange).toHaveBeenCalledWith({ kind: "zone", id: "scoringRight" });
});

test.each(["hub", "bumpLeft", "bumpRight"])("a stored non-region reference %s remains visible but cannot be chosen", (id) => {
  const onChange = vi.fn();
  render(<RegionSourceSelect ariaLabel="Area" value={{ kind: "zone", id }} onChange={onChange} />);
  const picker = screen.getByRole("combobox", { name: "Area" });
  expect(picker).toHaveTextContent(`${id} (not a region)`);
  expect(selectOptions(picker)[0]).toHaveAttribute("aria-disabled", "true");
  expect(onChange).not.toHaveBeenCalled();
  selectOption(picker, "zone:protected");
  expect(onChange).toHaveBeenCalledWith({ kind: "zone", id: "protected" });
});

test("a missing pack leaves the selected region marked missing and keeps custom shapes available", () => {
  const onChange = vi.fn();
  render(<RegionSourceSelect ariaLabel="Area" value={{ kind: "zone", id: "scoringLeft" }} onChange={onChange} />);
  act(() => usePackStore.setState({ packs: {}, activePackId: null }));
  const picker = screen.getByRole("combobox", { name: "Area" });
  expect(selectOptions(picker).map((option) => option.textContent)).toEqual([
    "scoringLeft (missing)", "Custom rectangle", "Custom circle", "Custom square",
  ]);
  expect(onChange).not.toHaveBeenCalled();
});
