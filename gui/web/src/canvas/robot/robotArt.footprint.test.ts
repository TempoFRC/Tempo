import { describe, expect, it } from "vitest";
import { draw, parse, type DrawOpts, type RobotSnap } from "./robotArt";

type Command = [string, ...number[]];
type Paint = { path: Command[]; color: unknown; width: unknown; clipped: boolean };

const robot = (): RobotSnap => parse({
  drivetrain: { length: "2 m", width: "1 m" },
  bumper: {
    front: "0.4 m", back: "0.1 m", left: "0.3 m", right: "0.2 m",
    style: "square", radius: "0.2 m", chamfer: "0.15 m", perCorner: false,
    corners: { fl: "square", fr: "square", bl: "square", br: "square" },
  },
  modules: [],
});

function capture(R: RobotSnap, options: DrawOpts = {}, scale = 100, heading = 0) {
  const fills: Paint[] = [], strokes: Paint[] = [], calls: Command[] = [];
  let path: Command[] = [];
  let state: Record<string, unknown> = { clipped: false };
  const stack: typeof state[] = [];
  const ctx = new Proxy({} as CanvasRenderingContext2D, {
    get: (_target, key: string) => key in state ? state[key] : (...args: number[]) => {
      if (key === "measureText") return { width: 0 };
      const command: Command = [key, ...args.map((n) => typeof n === "number" ? Number(n.toFixed(8)) : n)];
      calls.push(command);
      if (key === "save") stack.push({ ...state });
      else if (key === "restore") state = stack.pop()!;
      else if (key === "beginPath") path = [];
      else if (["moveTo", "lineTo", "arcTo", "closePath", "rect"].includes(key)) path.push(command);
      else if (key === "clip") state.clipped = true;
      else if (key === "fill" || key === "stroke") {
        (key === "fill" ? fills : strokes).push({
          path: [...path], color: state[key === "fill" ? "fillStyle" : "strokeStyle"],
          width: key === "stroke" ? state.lineWidth : undefined, clipped: Boolean(state.clipped),
        });
      }
    },
    set: (_target, key: string, value: unknown) => { state[key] = value; return true; },
  });
  draw(ctx, 320, 240, scale, heading, R, { view: "footprint", ...options });
  return { fills, strokes, calls };
}

describe("field robot outline", () => {
  it("draws one silhouette at the asymmetric outer bumper bounds", () => {
    const { fills, strokes, calls } = capture(robot(), { team: "10219", chassisFill: "#123456", chassisStroke: "#abcdef" });
    expect(fills).toHaveLength(1);
    expect(strokes).toHaveLength(1);
    expect(fills[0].color).toBe("#123456");
    expect(strokes[0]).toMatchObject({ color: "#abcdef", clipped: true });
    expect(fills[0].path).toEqual([
      ["moveTo", -110, -80], ["lineTo", 140, -80], ["lineTo", 140, -80],
      ["lineTo", 140, 70], ["lineTo", 140, 70],
      ["lineTo", -110, 70], ["lineTo", -110, 70],
      ["lineTo", -110, -80], ["lineTo", -110, -80], ["closePath"],
    ]);
    expect(calls.some(([name]) => name === "fillText")).toBe(false);
  });

  it.each([20, 100, 400])("scales the configured radius at %s pixels per metre", (scale) => {
    const R = robot();
    R.bumper.style = "round";
    const { fills } = capture(R, {}, scale);
    expect(fills).toHaveLength(1);
    expect(fills[0].path.filter(([name]) => name === "arcTo")).toEqual([
      ["arcTo", 1.4 * scale, -0.8 * scale, 1.4 * scale, -0.6 * scale, 0.2 * scale],
      ["arcTo", 1.4 * scale, 0.7 * scale, 1.2 * scale, 0.7 * scale, 0.2 * scale],
      ["arcTo", -1.1 * scale, 0.7 * scale, -1.1 * scale, 0.5 * scale, 0.2 * scale],
      ["arcTo", -1.1 * scale, -0.8 * scale, -0.9 * scale, -0.8 * scale, 0.2 * scale],
    ].map((command) => command.map((n) => typeof n === "number" ? Number(n.toFixed(8)) : n)));
  });

  it("uses diagonal cuts for the configured chamfer distance", () => {
    const R = robot();
    R.bumper.style = "chamfer";
    const { fills } = capture(R);
    expect(fills).toHaveLength(1);
    expect(fills[0].path).toEqual([
      ["moveTo", -95, -80], ["lineTo", 125, -80], ["lineTo", 140, -65],
      ["lineTo", 140, 55], ["lineTo", 125, 70],
      ["lineTo", -95, 70], ["lineTo", -110, 55],
      ["lineTo", -110, -65], ["lineTo", -95, -80], ["closePath"],
    ]);
  });

  it("maps independent corner styles to the correct robot corners", () => {
    const R = robot();
    R.bumper.perCorner = true;
    R.bumper.corners = { fl: "round", fr: "chamfer", bl: "square", br: "round" };
    const { fills } = capture(R);
    expect(fills).toHaveLength(1);
    expect(fills[0].path).toEqual([
      ["moveTo", -110, -80], ["lineTo", 120, -80], ["arcTo", 140, -80, 140, -60, 20],
      ["lineTo", 140, 55], ["lineTo", 125, 70],
      ["lineTo", -90, 70], ["arcTo", -110, 70, -110, 50, 20],
      ["lineTo", -110, -80], ["lineTo", -110, -80], ["closePath"],
    ]);
  });

  it.each(["round", "chamfer"])("keeps a maximum-size %s corner proportional when zooming", (style) => {
    const R = robot();
    R.bumper.style = style;
    R.bumper.radiusM = R.bumper.chamferM = 0.75;
    for (const scale of [10, 100, 400]) {
      const { fills } = capture(R, {}, scale);
      expect(fills[0].path[0]).toEqual(["moveTo", -0.35 * scale, -0.8 * scale]);
    }
  });

  it("keeps the front highlight inside the outer edge and between its corner cuts", () => {
    const R = robot();
    R.bumper.perCorner = true;
    R.bumper.corners = { fl: "round", fr: "chamfer", bl: "square", br: "square" };
    const { strokes } = capture(R, { front: true, frontColor: "#ffbb22" });
    expect(strokes).toHaveLength(2);
    expect(strokes[1]).toMatchObject({ color: "#ffbb22", clipped: true });
    const [[, x0, y0], [, x1, y1]] = strokes[1].path;
    expect(x0).toBe(140);
    expect(x1).toBe(140);
    expect(y0).toBeGreaterThan(-60);
    expect(y0).toBeLessThan(55);
    expect(y1).toBeGreaterThan(-60);
    expect(y1).toBeLessThan(55);
  });

  it("attaches extensions to the visible bumper sides between corner cuts", () => {
    const R = robot();
    R.bumper.perCorner = true;
    R.bumper.corners = { fl: "round", fr: "chamfer", bl: "square", br: "round" };
    const { calls } = capture(R, { extension: { frontM: 0.4, backM: 0.2, leftM: 0.3, rightM: 0.1 } });
    expect(calls.filter(([name]) => name === "rect")).toEqual([
      ["rect", 140, -60, 40, 115], ["rect", -130, -80, 20, 130],
      ["rect", -110, -110, 230, 30], ["rect", -90, 70, 215, 10],
    ]);
  });

  it.each([0, Math.PI / 2, -Math.PI / 3, Math.PI])("rotates around the drivetrain origin at heading %s", (heading) => {
    const { calls } = capture(robot(), {}, 100, heading);
    expect(calls.slice(0, 3)).toEqual([["save"], ["translate", 320, 240], ["rotate", Number((-heading).toFixed(8))]]);
    expect(calls.filter(([name]) => name === "translate")).toHaveLength(1);
  });

  it.each(["swerve", "differential"])("keeps %s wheel marks at their chassis positions", (type) => {
    const R = robot();
    if (type === "swerve") R.modules = [{ id: "FL", xM: 0.6, yM: 0.2, gearing: 6, wheelDiameterM: 0.1 }];
    else R.tank = { wheels: [{ xM: 0.6, yM: 0.2, wheelDiameterM: 0.1 }] };
    const full = capture(R, { view: "diagram" });
    const footprint = capture(R);
    expect(footprint.fills.at(-1)).toEqual(full.fills.at(-1));
    expect(footprint.calls.filter(([name]) => name === "translate"))
      .toEqual(full.calls.filter(([name]) => name === "translate"));
  });
});
