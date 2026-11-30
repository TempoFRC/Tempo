import { describe, expect, it } from "vitest";
import { fireEvent, render, screen, within } from "@testing-library/react";
import { FieldKey } from "./FieldKey";
import { STEP_PALETTE } from "./stepStyle";
import { DEFAULT_COLORS } from "../colors/palette";
import { PLATE_EDGE, PLATE_FILL, inkOn } from "../../canvas/stepMarkerArt";
import { fieldViewHint } from "../../canvas/view/FieldViewControls";

/** each section's heading and its entries' labels, in order. */
function sections(key: HTMLElement) {
  return within(key).getAllByRole("region").map((section) => [
    section.querySelector("h4")?.textContent,
    within(section).getAllByRole("listitem").map((entry) => entry.querySelector(":scope > span")?.textContent),
  ]);
}

describe("the auto field's key", () => {
  it("labels each line style and mark under Routes, Markers, Commands, Timeline and Field", () => {
    render(<FieldKey />);
    const button = screen.getByRole("button", { name: "Field key" });
    expect(button).toHaveAttribute("aria-expanded", "false");
    expect(button).toHaveAttribute("title", "Key");
    fireEvent.click(button);
    expect(button).toHaveAttribute("aria-expanded", "true");
    const key = screen.getByRole("dialog", { name: "Field key" });
    expect(button).toHaveAttribute("aria-controls", key.id);
    expect(sections(key)).toEqual([
      ["Routes", ["Drive route", "Step number, on hover or selection", "Waypoint", "Robot at a waypoint", "Drive to path start", "When's Otherwise side", "Step under the pointer"]],
      ["Markers", ["Auto start", "Robot at the playhead", "Command or auto", "Wait", "Steps at one place, in order"]],
      ["Commands", ["Command start, running, finish", "Command at a point", "Command along a stretch", "Arrival hold", "End condition", "Terrain crossing", "Speed zone", "Step's own command"]],
      ["Timeline", ["Drive to start, or cut short"]],
      ["Field", ["Terrain"]],
    ]);
    // labels, not sentences.
    for (const entry of within(key).getAllByRole("listitem")) expect(entry.textContent).not.toMatch(/[.:;]/);
    // how the view moves closes the panel, in place of a separate hint button.
    expect(key.querySelector(".field-key__hint")?.textContent).toBe(fieldViewHint("route"));
  });

  it("draws its samples as the field draws them", () => {
    render(<FieldKey />);
    fireEvent.click(screen.getByRole("button", { name: "Field key" }));
    const key = screen.getByRole("dialog", { name: "Field key" });
    const sample = (entry: string) => key.querySelector(`[data-entry="${entry}"] svg`)!;
    // a step that does not drive is its kind's icon on a dark plate with a faint light edge; steps at one place share one plate, in order.
    for (const entry of ["marker", "wait", "stack"]) {
      const plate = sample(entry).querySelector(":scope > rect")!;
      expect(plate, entry).toHaveAttribute("fill", PLATE_FILL);
      expect(plate, entry).toHaveAttribute("stroke", PLATE_EDGE);
      expect(sample(entry).querySelector("text"), entry).toBeNull();
    }
    const kinds = (entry: string) => [...sample(entry).querySelectorAll("[data-icon]")].map((icon) => icon.getAttribute("data-icon"));
    expect(kinds("marker")).toEqual(["command"]);
    expect(kinds("wait")).toEqual(["wait"]);
    expect(kinds("stack")).toEqual(["command", "wait"]);
    // a drive's number sits in a dot of its color, in the ink that reads on it.
    expect(sample("route-number").querySelector("circle")).toHaveAttribute("fill", STEP_PALETTE[1]);
    expect(sample("route-number").querySelector("text")).toHaveAttribute("fill", inkOn(STEP_PALETTE[1]));
    // a robot outline stands at a waypoint in its route's color; the playback robot is the selection gold.
    expect(sample("waypoint").querySelector("rect")).toBeNull();
    expect(sample("waypoint-robot").querySelector("rect")).toHaveAttribute("stroke", STEP_PALETTE[1]);
    expect(sample("playback").querySelector("rect")).toHaveAttribute("stroke", DEFAULT_COLORS.selection);
    // terrain is dashed in the robot orange, with no front edge, so it does not read as a robot.
    const terrain = sample("terrain").querySelector("rect")!;
    expect([terrain.getAttribute("stroke"), terrain.getAttribute("stroke-dasharray")]).toEqual([DEFAULT_COLORS.robot, "5 4"]);
    expect(sample("terrain").querySelector("line")).toBeNull();
    // the hover ring is the step's own color outside a dark gap.
    const hover = [...sample("hover").querySelectorAll("line")].map((line) => [line.getAttribute("stroke"), line.getAttribute("stroke-width")]);
    expect(hover).toEqual([[STEP_PALETTE[1], "8"], ["rgba(8,10,14,0.55)", "5"], [STEP_PALETTE[1], "3"]]);
    // the connecting drive's sample is dashed, the No side's dotted, as the field draws them.
    expect(sample("connect").querySelector("line:last-of-type")).toHaveAttribute("stroke-dasharray", "7 6");
    expect(sample("no-side").querySelector("line:last-of-type")).toHaveAttribute("stroke-dasharray", "1.5 5");
    // a command's chip carries the terminal icon; the step's own command is edged in the step's color.
    expect(sample("event-point").querySelector("g rect")).toHaveAttribute("rx", "2");
    expect(sample("event-own").querySelector(":scope > rect")).toHaveAttribute("stroke", STEP_PALETTE[1]);
    // a band is 2 px at 60%, 6 px off the route's center line.
    const band = sample("event-span").querySelector("line:last-of-type")!;
    expect([band.getAttribute("stroke-width"), band.getAttribute("stroke-opacity"), band.getAttribute("y1")]).toEqual(["2", "0.6", "4"]);
    // the hatch is the timeline's alone.
    expect(within(within(key).getByRole("region", { name: "Timeline" })).getByText("Drive to start, or cut short")).toBeTruthy();
    expect(key.querySelectorAll("pattern")).toHaveLength(1);
    // every sample is 56 by 20 px, so a dot's number reads at 9.5 px; the icons inside a plate are 16 px.
    for (const svg of key.querySelectorAll("svg.field-key__sample")) expect(svg).toHaveAttribute("viewBox", "0 0 56 20");
  });

  it("closes on Escape, giving the button its focus back, and on a press outside", () => {
    render(<><FieldKey /><button type="button">Elsewhere</button></>);
    const button = screen.getByRole("button", { name: "Field key" });
    fireEvent.click(button);
    const escape = fireEvent.keyDown(screen.getByRole("dialog", { name: "Field key" }), { key: "Escape" });
    // the page's own Escape, which clears the selection, leaves this one alone.
    expect(escape).toBe(false);
    expect(screen.queryByRole("dialog")).toBeNull();
    expect(document.activeElement).toBe(button);
    fireEvent.click(button);
    fireEvent.pointerDown(screen.getByRole("button", { name: "Elsewhere" }));
    expect(screen.queryByRole("dialog")).toBeNull();
  });
});
