import { describe, expect, it } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { activeTheme, useColorStore } from "../colors/colorStore";
import { PATH_KEY_HINT, PathFieldKey } from "./PathFieldKey";
import { nameOf } from "../../vocabulary/names";

describe("the path field's key", () => {
  it("lists the path field's lines and marks in one list under its title, then where the coordinates are", () => {
    render(<PathFieldKey />);
    const button = screen.getByRole("button", { name: "Field key" });
    expect(button).toHaveAttribute("title", "Key");
    fireEvent.click(button);
    expect(button).toHaveAttribute("aria-expanded", "true");
    const key = screen.getByRole("dialog", { name: "Field key" });
    expect(within(key).getByRole("heading", { name: "Key" })).toBeTruthy();
    expect(within(key).queryAllByRole("region")).toHaveLength(0);
    const entries = within(key).getAllByRole("listitem");
    expect(entries.map((entry) => [entry.getAttribute("data-entry"), entry.querySelector(":scope > span")?.textContent])).toEqual([
      ["route", "Route, slow red to fast green"], ["waypoints", "Start, waypoint, end"], ["saved-waypoint", "Saved waypoint"],
      ["heading", "Robot front"], ["rotation", "Rotation target"], ["avoid", "Avoid region"], ["keep-in", `${nameOf("zone.keepIn")} region`],
      ["commands", "Commands"],
    ]);
    for (const entry of entries) expect(entry.querySelector(":scope > span")?.textContent).not.toMatch(/[.:;]/);
    // the route's speed colors run from slow red to fast green.
    const lines = [...key.querySelectorAll('[data-entry="route"] line')].map((line) => line.getAttribute("stroke"));
    expect(lines).toHaveLength(4);
    expect(new Set(lines).size).toBe(4);
    expect(key.querySelector(".field-key__hint")?.textContent).toBe(PATH_KEY_HINT);
    expect(PATH_KEY_HINT).toBe("Hold Ctrl over the field for coordinates.");
  });

  it("draws the command sample's route and the label text in the theme's colours", () => {
    render(<PathFieldKey />);
    fireEvent.click(screen.getByRole("button", { name: "Field key" }));
    const key = screen.getByRole("dialog", { name: "Field key" });
    const route = () => key.querySelector('[data-entry="commands"] line')?.getAttribute("stroke");
    const aim = () => key.querySelector('[data-entry="commands"] text')?.getAttribute("fill");
    expect([route(), aim()]).toEqual(["#8fa3b8", "#e2e8f0"]);
    try {
      act(() => useColorStore.getState().choose("highContrast"));
      const high = activeTheme();
      expect([route(), aim()]).toEqual([high.keyRoute, high.colors.text]);
      expect(high.keyRoute).not.toBe("#8fa3b8");
    } finally {
      act(() => useColorStore.setState(useColorStore.getInitialState(), true));
    }
  });

  it("closes on Escape, giving the button its focus back, and on a press outside", () => {
    render(<><PathFieldKey /><button type="button">Elsewhere</button></>);
    const button = screen.getByRole("button", { name: "Field key" });
    fireEvent.click(button);
    fireEvent.keyDown(screen.getByRole("dialog", { name: "Field key" }), { key: "Escape" });
    expect(screen.queryByRole("dialog")).toBeNull();
    expect(document.activeElement).toBe(button);
    fireEvent.click(button);
    fireEvent.pointerDown(screen.getByRole("button", { name: "Elsewhere" }));
    expect(screen.queryByRole("dialog")).toBeNull();
  });
});
