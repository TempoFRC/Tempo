import { describe, expect, it } from "vitest";
import { draggedBias, grabOffset } from "./biasDrag";

describe("a bias handle drag", () => {
  const w = { x: 2, y: 3 };

  it("keeps the handle where it sat from the pointer at the press, so a press moves nothing", () => {
    const shown = { dirRad: 0, reachM: 1 };
    const offset = grabOffset(w, shown, "ahead", { x: 2.95, y: 3.04 });
    expect(offset.x).toBeCloseTo(0.05, 12); expect(offset.y).toBeCloseTo(-0.04, 12);
    const still = draggedBias(w, "ahead", { x: 2.95, y: 3.04 }, offset);
    expect(still.dirRad).toBeCloseTo(0, 12); expect(still.reachM).toBeCloseTo(1, 12);
    // the behind end mirrors: its pointer sets the opposite direction, one linked reach
    const back = grabOffset(w, shown, "behind", { x: 1, y: 3 });
    const moved = draggedBias(w, "behind", { x: 2, y: 1 }, back);
    expect(moved.dirRad).toBeCloseTo(Math.PI / 2, 12); expect(moved.reachM).toBeCloseTo(2, 12);
  });

  it("depends only on the waypoint and the pointer, every move", () => {
    const offset = { x: 0, y: 0 };
    const path = Array.from({ length: 20 }, (_, k) => ({ x: 3 + k * 0.05, y: 3 + k * 0.1 }));
    const first = path.map((p) => draggedBias(w, "ahead", p, offset));
    const again = path.map((p) => draggedBias(w, "ahead", p, offset));
    expect(again).toEqual(first);
    first.forEach((bias, k) => {
      expect(w.x + bias.reachM * Math.cos(bias.dirRad)).toBeCloseTo(path[k].x, 12);
      expect(w.y + bias.reachM * Math.sin(bias.dirRad)).toBeCloseTo(path[k].y, 12);
    });
  });

  it("snaps only the direction, so the reach follows the pointer without steps", () => {
    const reaches = [1, 1.01, 1.02, 1.03].map((d) => draggedBias(w, "ahead", { x: w.x + d * Math.cos(0.3), y: w.y + d * Math.sin(0.3) },
      { x: 0, y: 0 }, { snap: true }));
    expect(reaches.map((bias) => bias.dirRad)).toEqual(reaches.map(() => reaches[0].dirRad));
    expect(reaches[0].dirRad).toBeCloseTo(Math.PI / 12, 12);
    reaches.forEach((bias, k) => expect(bias.reachM).toBeCloseTo(1 + k * 0.01, 12));
  });

  it("keeps a differential drive's start bias on its heading", () => {
    expect(draggedBias(w, "ahead", { x: 3, y: 4 }, { x: 0, y: 0 }, { headingRad: 0 })).toEqual({ dirRad: 0, reachM: expect.closeTo(1, 12) });
  });
});
