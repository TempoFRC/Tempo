import { quantizeDocument } from "../../units/documentPrecision";
import { useSettingsStore } from "../settings/settingsStore";
import { beforeEach } from "vitest";
import { render, screen, fireEvent, within } from "@testing-library/react";
import { SegmentTolerance } from "./SegmentCommands";
import { useEditorStore } from "./pathEditorStore";

beforeEach(() => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
});
function seed() {
  useEditorStore.setState({ waypoints: [
    { id: "a", x: 0, y: 0, heading: { fixedRad: 0 } },
    { id: "b", x: 1, y: 1, heading: "any" },
  ] });
}

test("arrival tolerance: Custom adds the starting values, edits write through, Default clears", () => {
  seed();
  render(<SegmentTolerance index={1} />);
  const group = within(screen.getByRole("radiogroup", { name: "Arrive within" }));
  expect(group.getByRole("radio", { name: "Default" })).toHaveAttribute("aria-checked", "true");
  expect(screen.queryByLabelText("Arrive within position error")).toBeNull();
  fireEvent.click(group.getByRole("radio", { name: "Custom" }));
  expect(useEditorStore.getState().waypoints[1].tolerance).toEqual(quantizeDocument({ transM: 0.05, rotRad: 2 * (Math.PI / 180) }));
  fireEvent.change(screen.getByLabelText("Arrive within position error"), { target: { value: "0.2" } });
  fireEvent.blur(screen.getByLabelText("Arrive within position error"));
  fireEvent.change(screen.getByLabelText("Arrive within rotation error"), { target: { value: "10" } });
  fireEvent.blur(screen.getByLabelText("Arrive within rotation error"));
  expect(useEditorStore.getState().waypoints[1].tolerance).toEqual({ transM: 0.2, rotRad: 0.1745, });
  fireEvent.click(group.getByRole("radio", { name: "Custom" }));
  expect(useEditorStore.getState().waypoints[1].tolerance).toEqual({ transM: 0.2, rotRad: 0.1745, });
  fireEvent.click(group.getByRole("radio", { name: "Default" }));
  expect(useEditorStore.getState().waypoints[1].tolerance).toBeNull();
});

test("the default tolerance reads to each unit's decimals, so radians do not round to zero", () => {
  seed();
  const { unmount } = render(<SegmentTolerance index={1} />);
  expect(screen.getByTestId("tolerance-default")).toHaveTextContent("0.05 m · 3°");
  unmount();
  useSettingsStore.setState({ angularUnit: "rad" });
  render(<SegmentTolerance index={1} />);
  expect(screen.getByTestId("tolerance-default")).toHaveTextContent("0.05 m · 0.052 rad");
});

test("the custom errors size to their boxes and units, outside the fixed-width X and Y pair", () => {
  seed();
  useEditorStore.getState().updateWaypoint(1, { tolerance: { transM: 0.05, rotRad: 0.035 } });
  render(<SegmentTolerance index={1} />);
  const position = screen.getByLabelText("Arrive within position error");
  const rotation = screen.getByLabelText("Arrive within rotation error");
  expect(position.closest(".waypoint-panel__tolerance")).toBe(rotation.closest(".waypoint-panel__tolerance"));
  expect(position.closest(".waypoint-panel__tolerance")).not.toBeNull();
  expect(position.closest(".waypoint-panel__pair")).toBeNull();
});
