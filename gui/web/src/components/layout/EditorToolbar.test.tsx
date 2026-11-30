import { fireEvent, render, screen, within } from "@testing-library/react";
import { expect, test, vi } from "vitest";
import { EditorShell } from "../../app/EditorShell";
import { FieldViewBar } from "../../canvas/view/FieldViewControls";
import { FieldKeyToggle } from "../../canvas/view/FieldKey";
import type { FieldView } from "../../canvas/view/useFieldView";
import { Button } from "../Button";
import { EditorToolbar } from "./EditorToolbar";

const view: FieldView = {
  getTransform: () => null as never, focusOn: vi.fn(), zoomBy: vi.fn(), fitPoints: vi.fn(), togglePan: vi.fn(), setPan: vi.fn(),
  focus: "full", zoom: 1, pan: false, alliance: "blue", hasPoints: true,
};

test("document actions and field controls remain keyboard controls in their regions", () => {
  const mirror = vi.fn();
  render(<EditorShell header={<EditorToolbar edit={<Button size="sm" aria-label="Mirror left/right" title="Mirror the path" onClick={mirror}>Mirror</Button>} />}
    mode="list" onModeChange={vi.fn()} listLabel="Waypoints" outline={<button>Start</button>} code={<textarea />}
    canvas={<><div className="field-canvas-stack"><canvas tabIndex={0} aria-label="Path field" />
      <FieldViewBar view={view} fieldKey={<FieldKeyToggle entries={[]} />} /></div></>}
    inspectorTitle="Waypoint" inspector={<p>Select a waypoint.</p>} />);
  const header = within(screen.getByTestId("editor-header"));
  const flip = header.getByRole("button", { name: "Mirror left/right" });
  expect(flip).toHaveTextContent(/^Mirror$/);
  expect(flip).toHaveAttribute("title", "Mirror the path");
  fireEvent.click(flip);
  expect(mirror).toHaveBeenCalledOnce();
  const canvas = within(screen.getByTestId("editor-canvas"));
  const controls = within(canvas.getByRole("toolbar", { name: "View controls" }));
  fireEvent.click(controls.getByRole("button", { name: "Blue side" }));
  expect(view.focusOn).toHaveBeenCalledWith("blue");
  fireEvent.click(controls.getByRole("button", { name: "Zoom in" }));
  expect(view.zoomBy).toHaveBeenCalledWith(1.25);
  const display = controls;
  const key = display.getByRole("button", { name: "Field key" });
  fireEvent.click(key);
  expect(display.getByRole("dialog", { name: "Field key" })).toBeVisible();
  fireEvent.keyDown(key, { key: "Escape" });
  expect(key).toHaveFocus();
  expect(key).toHaveAttribute("aria-expanded", "false");
  expect(display.getByRole("button", { name: "Game pack overlays" })).toBeVisible();
});
