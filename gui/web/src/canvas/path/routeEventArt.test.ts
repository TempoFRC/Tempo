import { describe, expect, it } from "vitest";
import { drawEventMarks, fieldBoxPx, hitEventMark, layoutRouteEvents, placeChip, type EventMark } from "./routeEventArt";
import { chordPlan, type RouteEvent } from "./routeEvents";
import { makeTransform } from "../view/transform";

const overlaps = (a: { x0: number; y0: number; x1: number; y1: number }, b: typeof a) => a.x0 < b.x1 && b.x0 < a.x1 && a.y0 < b.y1 && b.y0 < a.y1;
const bounds = { x0: 0, y0: 0, x1: 800, y1: 600 };

describe("an event's chip", () => {
  it("sits clear of its tick on the normal's side, then the other side, then slid along the route", () => {
    // a route running right on screen, its normal pointing up: the chip goes above.
    const up = placeChip(400, 300, 0, -1, 60, 16, 1, [], bounds);
    expect(up).toEqual({ x0: 370, y0: 274, x1: 430, y1: 290 });
    // with that taken, under.
    const down = placeChip(400, 300, 0, -1, 60, 16, 1, [up], bounds);
    expect(down).toEqual({ x0: 370, y0: 310, x1: 430, y1: 326 });
    // with a dot above the tick and one under it, above and slid along the route by half the chip.
    const dots = [{ x0: 385, y0: 276, x1: 395, y1: 286 }, { x0: 385, y0: 312, x1: 395, y1: 322 }];
    expect(placeChip(400, 300, 0, -1, 60, 16, 1, dots, bounds)).toEqual({ x0: 400, y0: 274, x1: 460, y1: 290 });
    // with both whole places taken, twice as far out above.
    expect(placeChip(400, 300, 0, -1, 60, 16, 1, [up, down], bounds).y0).toBe(256);
  });

  it("stays inside the field, and covers the least of what it cannot clear", () => {
    const edge = placeChip(10, 5, 0, -1, 60, 16, 1, [], bounds);
    expect(edge.x0).toBeGreaterThanOrEqual(0);
    expect(edge.y0).toBeGreaterThanOrEqual(0);
    const everywhere = [{ x0: 0, y0: 0, x1: 800, y1: 299 }, { x0: 0, y0: 301, x1: 800, y1: 600 }];
    const least = placeChip(400, 300, 0, -1, 60, 16, 1, everywhere, bounds);
    expect(least.x1 - least.x0).toBe(60);
  });
});

describe("the event marks", () => {
  // a route across the middle of an 800 by 400 view of a 16 by 8 field.
  const t = makeTransform(800, 400, 16, 8, 16);
  const plan = chordPlan([{ x: 2, y: 4 }, { x: 8, y: 4 }, { x: 14, y: 4 }]);
  const options = { dpr: 1, full: () => true, avoid: [], bounds, textWidth: (text: string) => text.length * 6 };
  // a command and a speed zone carry their names; the other kinds none.
  const event = (key: string, from: number, to = from, kind: RouteEvent["kind"] = "command"): RouteEvent =>
    ({ key, kind, label: kind === "command" || kind === "zone" ? key : undefined, from, to, owner: "leg:1" });

  it("share one mark for events of one kind at one spot, counted on the chip", () => {
    const marks = layoutRouteEvents([event("Intake", 1), event("Aim", 1), event("Slow", 1, 1, "zone"), event("Last", 1, 1, "zone")], plan, t, options);
    expect(marks.map((m) => [m.kind, m.label, m.keys])).toEqual([["command", "2 commands", ["Intake", "Aim"]], ["zone", "2 speed zones", ["Slow", "Last"]]]);
    // their chips keep off each other.
    expect(overlaps(marks[0].chip!, marks[1].chip!)).toBe(false);
  });

  it("give a hold, an end condition and a crossing no chip, in full or not, and keep their icons' plates", () => {
    const marks = layoutRouteEvents([event("stop", 1, 1, "hold"), event("giveUp", 1, 1, "end"), event("end2", 1, 1, "end"), event("bump", 0.5, 0.5, "crossing")], plan, t, options);
    expect(marks.map((m) => [m.kind, m.label, m.keys, m.chip])).toEqual([
      ["hold", undefined, ["stop"], null], ["end", undefined, ["giveUp", "end2"], null], ["crossing", undefined, ["bump"], null],
    ]);
    expect(marks.every((m) => m.plate != null)).toBe(true);
  });

  it("give a span a band beside the route, a second band further out where two spans overlap, and a chip at its start", () => {
    const marks = layoutRouteEvents([event("Intake", 0, 1.5), event("Aim", 1, 2)], plan, t, options);
    const [ix, iy] = t.fieldToPx(2, 4);
    expect(marks[0].band!.slice(0, 2)).toEqual([ix, iy - 6]);
    // the second band stacks outside the first where they overlap.
    const [ax, ay] = t.fieldToPx(8, 4);
    expect(marks[1].band!.slice(0, 2)).toEqual([ax, ay - 11]);
    expect(marks[0].chip).not.toBeNull();
  });

  it("show a span as a tick at its start where it draws no band", () => {
    const marks = layoutRouteEvents([event("Intake", 0.5, 1.5)], plan, t, { ...options, band: () => false });
    expect(marks[0].band).toBeNull();
    const [x, y] = t.fieldToPx(5, 4);
    expect([marks[0].x, marks[0].y]).toEqual([x, y]);
  });

  it("show a chip only for the events that are in full, and hit a chip, a tick and a band", () => {
    const marks = layoutRouteEvents([event("Intake", 1), event("Aim", 0, 2)], plan, t, { ...options, full: (e: RouteEvent) => e.key === "Aim" });
    expect(marks.map((m) => [m.label, m.chip != null])).toEqual([["Intake", false], ["Aim", true]]);
    const [tx, ty] = t.fieldToPx(8, 4);
    expect(hitEventMark(marks, tx, ty + 3, 4)?.label).toBe("Intake");
    const chip = marks[1].chip!;
    expect(hitEventMark(marks, (chip.x0 + chip.x1) / 2, (chip.y0 + chip.y1) / 2, 4)?.label).toBe("Aim");
    const [bx, by] = t.fieldToPx(11, 4);
    expect(hitEventMark(marks, bx, by - 6, 4)?.label).toBe("Aim");
    expect(hitEventMark(marks, 5, 5, 4)).toBeNull();
  });
});

describe("drawing the event marks", () => {
  const recorder = () => {
    // each stroked line with the style it was stroked in.
    const segments: { from: [number, number]; to: [number, number]; style: string }[] = [];
    let at: [number, number] = [0, 0];
    let path: { from: [number, number]; to: [number, number] }[] = [];
    const ctx = new Proxy({ strokeStyle: "" } as Record<string, unknown>, {
      get: (target, p) => p === "moveTo" ? (x: number, y: number) => { at = [x, y]; }
        : p === "lineTo" ? (x: number, y: number) => { path.push({ from: at, to: [x, y] }); at = [x, y]; }
        : p === "beginPath" ? () => { path = []; }
        : p === "stroke" ? () => { for (const segment of path) segments.push({ ...segment, style: String(target.strokeStyle) }); }
        : p === "measureText" ? () => ({ width: 0 }) : p in target ? target[p as string] : () => undefined,
      set: (target, p, value) => { target[p as string] = value; return true; },
    });
    return { ctx: ctx as unknown as CanvasRenderingContext2D, segments };
  };
  const mark = (chip: EventMark["chip"], accent?: string): EventMark => ({ keys: ["k"], kind: "command", owner: "o", label: "Aim",
    x: 100, y: 100, nx: 0, ny: -1, band: null, chip, accent, plate: null });
  const options = { dpr: 1, selected: new Set<string>(), hovered: null, alpha: () => 1 };

  it("draws a leader from the tick to a chip moved off it, and none to a chip beside it", () => {
    const far = recorder();
    drawEventMarks(far.ctx, [mark({ x0: 150, y0: 40, x1: 200, y1: 56 }, "#e737d4")], options);
    // the leader runs from the tick to the chip's nearest point, in the step's color.
    expect(far.segments).toContainEqual({ from: [100, 100], to: [150, 56], style: "#e737d4" });
    const near = recorder();
    drawEventMarks(near.ctx, [mark({ x0: 75, y0: 74, x1: 125, y1: 90 })], options);
    expect(near.segments.some((segment) => segment.from[0] === 100 && segment.from[1] === 100 && segment.to[1] === 90)).toBe(false);
  });
});

describe("the box event chips stay inside", () => {
  it("is the field rectangle as drawn, on a corner-origin and on a center-origin field", () => {
    const corner = makeTransform(1000, 600, 16, 8, 20, "alwaysBlue");
    const center = makeTransform(1000, 600, 16, 8, 20, "fieldCenter");
    expect(fieldBoxPx(center)).toEqual(fieldBoxPx(corner));
    const [lx, ty] = center.fieldToPx(-8, 4), [rx, by] = center.fieldToPx(8, -4);
    expect(fieldBoxPx(center)).toEqual({ x0: lx, y0: ty, x1: rx, y1: by });
  });

  it("keeps a chip at the low-x, low-y corner of a center-origin field where it lands", () => {
    const center = makeTransform(1000, 600, 16, 8, 20, "fieldCenter");
    const [x, y] = center.fieldToPx(-7, -3);
    const chip = placeChip(x, y, 0, -1, 60, 16, 1, [], fieldBoxPx(center));
    expect((chip.x0 + chip.x1) / 2).toBeCloseTo(x, 9);
    expect(chip.y1).toBeLessThan(y);
  });
});
