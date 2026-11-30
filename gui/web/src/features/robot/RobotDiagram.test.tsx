import { afterEach, describe, it, expect, vi } from "vitest";
import { render, screen, fireEvent } from "@testing-library/react";
import { RobotDiagram, type RobotDiagramProps } from "./RobotDiagram";
import { DEFAULT_ROBOT } from "./robotStore";
import * as robotArt from "../../canvas/robot/robotArt";

afterEach(() => { vi.restoreAllMocks(); });

function renderSized(props: Partial<RobotDiagramProps> = {}, width = 480, height = 360) {
  const container = document.createElement("div");
  Object.defineProperties(container, {
    clientWidth: { value: width }, clientHeight: { value: height },
  });
  document.body.appendChild(container);
  return render(<RobotDiagram cfg={DEFAULT_ROBOT} sel="FL" onPick={() => {}} {...props} />, { container });
}

function movePointer(canvas: HTMLElement, clientX: number, clientY: number) {
  fireEvent(canvas, new MouseEvent("pointermove", { bubbles: true, clientX, clientY }));
}

describe("RobotDiagram", () => {
  it("renders a canvas with data-testid='robot-diagram'", () => {
    render(
      <RobotDiagram cfg={DEFAULT_ROBOT} sel="FL" team="10219" onPick={() => {}} />
    );
    const canvas = screen.getByTestId("robot-diagram");
    expect(canvas).toBeTruthy();
    expect(canvas.tagName.toLowerCase()).toBe("canvas");
  });

  it("does not throw on render with valid DEFAULT_ROBOT", () => {
    expect(() =>
      render(<RobotDiagram cfg={DEFAULT_ROBOT} sel="FL" team="10219" onPick={() => {}} />)
    ).not.toThrow();
  });

  it("a click with no module under it does not call onPick", () => {
    const onPick = vi.fn();
    render(<RobotDiagram cfg={DEFAULT_ROBOT} sel="FL" team="10219" onPick={onPick} />);
    const canvas = screen.getByTestId("robot-diagram");
    // jsdom gives the canvas no layout, so the module map is empty and the
    // click finds nothing.
    fireEvent.click(canvas, { clientX: 50, clientY: 50 });
    expect(onPick).not.toHaveBeenCalled();
  });

  it("retains selectable modules in the default diagram", () => {
    const draw = vi.spyOn(robotArt, "draw");
    const onPick = vi.fn();
    renderSized({ onPick });
    const [, cx, cy, scale, heading, robot, options] = draw.mock.calls.at(-1)!;
    expect(options).toMatchObject({ moduleHandles: true, selId: "FL" });
    expect(cx).toBe(240);
    expect(cy).toBe(180);
    const module = robot.modules[0];
    const [clientX, clientY] = robotArt.modScreen(cx, cy, scale, heading, module.xM, module.yM);
    fireEvent.click(screen.getByTestId("robot-diagram"), { clientX, clientY });
    expect(onPick).toHaveBeenCalledWith(module.id);
    expect(screen.getByTestId("robot-diagram")).toHaveStyle({ cursor: "pointer" });
  });

  it("reports module hover from canvas coordinates without selecting or editing the robot", () => {
    const context = document.createElement("canvas").getContext("2d")!;
    const arc = vi.spyOn(context, "arc");
    vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context);
    const draw = vi.spyOn(robotArt, "draw");
    const onPick = vi.fn(), onModuleHover = vi.fn();
    const cfg = structuredClone(DEFAULT_ROBOT), before = structuredClone(cfg);
    renderSized({ cfg, onPick, onModuleHover });
    const [, cx, cy, scale, heading, robot] = draw.mock.calls.at(-1)!;
    const canvas = screen.getByTestId("robot-diagram");
    vi.spyOn(canvas, "getBoundingClientRect").mockReturnValue({ left: 40, top: 30 } as DOMRect);
    for (const module of robot.modules) {
      const [x, y] = robotArt.modScreen(cx, cy, scale, heading, module.xM, module.yM);
      arc.mockClear();
      movePointer(canvas, x + 40, y + 30);
      expect(onModuleHover).toHaveBeenLastCalledWith(module.id);
      expect(arc).toHaveBeenCalledWith(x, y, 22, 0, Math.PI * 2);
      expect(draw.mock.calls.at(-1)![6]?.selId).toBe("FL");
    }
    expect(onModuleHover).toHaveBeenCalledTimes(robot.modules.length);
    expect(onPick).not.toHaveBeenCalled();
    expect(cfg).toEqual(before);
    fireEvent.pointerLeave(canvas);
    expect(onModuleHover).toHaveBeenLastCalledWith(null);
  });

  it.each(["bumper", "frame", "background", "leave"])("clears module hover on %s", (destination) => {
    const context = document.createElement("canvas").getContext("2d")!;
    const arc = vi.spyOn(context, "arc");
    vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context);
    const draw = vi.spyOn(robotArt, "draw");
    const onPick = vi.fn(), onPickPart = vi.fn(), onPickFrame = vi.fn(), onModuleHover = vi.fn();
    renderSized({ selectionMode: "all", onPick, onPickPart, onPickFrame, onModuleHover });
    const [, cx, cy, scale, heading, robot] = draw.mock.calls.at(-1)!;
    const canvas = screen.getByTestId("robot-diagram");
    const [x, y] = robotArt.modScreen(cx, cy, scale, heading, robot.modules[0].xM, robot.modules[0].yM);
    movePointer(canvas, x, y);
    movePointer(canvas, x, y);
    expect(onModuleHover).toHaveBeenCalledTimes(1);
    expect(onModuleHover).toHaveBeenCalledWith(robot.modules[0].id);
    arc.mockClear();
    if (destination === "leave") fireEvent.pointerLeave(canvas);
    else if (destination === "frame") movePointer(canvas, cx, cy);
    else if (destination === "background") movePointer(canvas, 0, 0);
    else {
      const [bx, by] = robotArt.modScreen(cx, cy, scale, heading, robot.driveLenM / 2 + robot.bumper.front, 0);
      movePointer(canvas, bx, by);
    }
    expect(onModuleHover).toHaveBeenLastCalledWith(null);
    expect(arc).not.toHaveBeenCalledWith(x, y, 22, 0, Math.PI * 2);
    expect(onPick).not.toHaveBeenCalled();
    expect(onPickPart).not.toHaveBeenCalled();
    expect(onPickFrame).not.toHaveBeenCalled();
  });

  it("draws externally hovered modules separately from the selected module", () => {
    const context = document.createElement("canvas").getContext("2d")!;
    const arc = vi.spyOn(context, "arc");
    vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context);
    const draw = vi.spyOn(robotArt, "draw");
    const onPick = vi.fn(), onModuleHover = vi.fn();
    const props = { cfg: DEFAULT_ROBOT, sel: "FL", selectionMode: "all" as const, onPick, onModuleHover };
    const { rerender } = renderSized({ ...props, hoveredModule: "BR" });
    const [, cx, cy, scale, heading, robot, options] = draw.mock.calls.at(-1)!;
    const module = robot.modules.find((item) => item.id === "BR")!;
    const [x, y] = robotArt.modScreen(cx, cy, scale, heading, module.xM, module.yM);
    expect(arc).toHaveBeenCalledWith(x, y, 22, 0, Math.PI * 2);
    expect(options?.selId).toBe("FL");
    arc.mockClear();
    rerender(<RobotDiagram {...props} hoveredModule={null} />);
    expect(arc).not.toHaveBeenCalledWith(x, y, 22, 0, Math.PI * 2);
    expect(onPick).not.toHaveBeenCalled();
    expect(onModuleHover).not.toHaveBeenCalled();
  });

  it.each(["read-only", "differential", "bumper-only"])("suppresses module hover in %s diagrams", (mode) => {
    const context = document.createElement("canvas").getContext("2d")!;
    const arc = vi.spyOn(context, "arc");
    vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context);
    const draw = vi.spyOn(robotArt, "draw");
    const onPick = vi.fn(), onModuleHover = vi.fn();
    const cfg = { ...DEFAULT_ROBOT, drivetrainType: mode === "differential" ? "differential" as const : "swerve" as const };
    renderSized({ cfg, readOnly: mode === "read-only", bumperMode: mode === "bumper-only",
      selectionMode: mode === "bumper-only" ? undefined : "all", hoveredModule: "BR", onPick, onModuleHover });
    const [, cx, cy, scale, heading, robot] = draw.mock.calls.at(-1)!;
    const module = robot.modules.find((item) => item.id === "BR")!;
    const [x, y] = robotArt.modScreen(cx, cy, scale, heading, module.xM, module.yM);
    movePointer(screen.getByTestId("robot-diagram"), x, y);
    fireEvent.pointerLeave(screen.getByTestId("robot-diagram"));
    expect(arc).not.toHaveBeenCalledWith(x, y, 22, 0, Math.PI * 2);
    expect(onModuleHover).not.toHaveBeenCalled();
    expect(onPick).not.toHaveBeenCalled();
  });

  it("clears active module hover when the preview becomes read-only", () => {
    const draw = vi.spyOn(robotArt, "draw");
    const onPick = vi.fn(), onModuleHover = vi.fn();
    const props = { cfg: DEFAULT_ROBOT, sel: "FL", onPick, onModuleHover };
    const { rerender } = renderSized(props);
    const [, cx, cy, scale, heading, robot] = draw.mock.calls.at(-1)!;
    const [x, y] = robotArt.modScreen(cx, cy, scale, heading, robot.modules[0].xM, robot.modules[0].yM);
    movePointer(screen.getByTestId("robot-diagram"), x, y);
    expect(onModuleHover).toHaveBeenLastCalledWith(robot.modules[0].id);
    rerender(<RobotDiagram {...props} readOnly />);
    expect(onModuleHover).toHaveBeenLastCalledWith(null);
    expect(screen.getByTestId("robot-diagram")).toHaveStyle({ cursor: "default" });
  });

  it("retains bumper selection in the default diagram", () => {
    const draw = vi.spyOn(robotArt, "draw");
    const onPickPart = vi.fn();
    renderSized({ bumperMode: true, onPickPart });
    const [, cx, cy, scale, heading, robot] = draw.mock.calls.at(-1)!;
    const [clientX, clientY] = robotArt.modScreen(cx, cy, scale, heading,
      robot.driveLenM / 2 + robot.bumper.front, robot.driveWidM / 2 + robot.bumper.left);
    fireEvent.click(screen.getByTestId("robot-diagram"), { clientX, clientY });
    expect(onPickPart).toHaveBeenCalledWith("corner:fl");
  });

  it("selects modules, bumper parts, and the frame from the same diagram", () => {
    const draw = vi.spyOn(robotArt, "draw");
    const onPick = vi.fn(), onPickPart = vi.fn(), onPickFrame = vi.fn();
    renderSized({ selectionMode: "all", onPick, onPickPart, onPickFrame });
    const [, cx, cy, scale, heading, robot] = draw.mock.calls.at(-1)!;
    const canvas = screen.getByTestId("robot-diagram");
    const clickAt = (x: number, y: number) => {
      const [clientX, clientY] = robotArt.modScreen(cx, cy, scale, heading, x, y);
      fireEvent.click(canvas, { clientX, clientY });
    };
    clickAt(robot.modules[0].xM, robot.modules[0].yM);
    expect(onPick).toHaveBeenCalledWith(robot.modules[0].id);
    expect(onPickFrame).not.toHaveBeenCalled();
    clickAt(robot.driveLenM / 2 + robot.bumper.front, 0);
    expect(onPickPart).toHaveBeenCalledWith("side:front");
    expect(onPickFrame).not.toHaveBeenCalled();
    clickAt(0, 0);
    expect(onPickFrame).toHaveBeenCalledOnce();
    clickAt(5, 5);
    expect(onPick).toHaveBeenCalledOnce();
    expect(onPickPart).toHaveBeenCalledOnce();
    expect(onPickFrame).toHaveBeenCalledOnce();
  });

  it("prioritizes a module over an overlapping bumper corner", () => {
    const draw = vi.spyOn(robotArt, "draw");
    const cfg = structuredClone(DEFAULT_ROBOT);
    cfg.modules[0].x = "16.25 in";
    cfg.modules[0].y = "16.25 in";
    const onPick = vi.fn(), onPickPart = vi.fn(), onPickFrame = vi.fn();
    renderSized({ cfg, selectionMode: "all", bumperMode: true, onPick, onPickPart, onPickFrame });
    const [, cx, cy, scale, heading, robot] = draw.mock.calls.at(-1)!;
    const [clientX, clientY] = robotArt.modScreen(cx, cy, scale, heading, robot.modules[0].xM, robot.modules[0].yM);
    fireEvent.click(screen.getByTestId("robot-diagram"), { clientX, clientY });
    expect(onPick).toHaveBeenCalledWith("FL");
    expect(onPickPart).not.toHaveBeenCalled();
    expect(onPickFrame).not.toHaveBeenCalled();
  });

  it("prioritizes bumper sides over the frame where their hit areas overlap", () => {
    const draw = vi.spyOn(robotArt, "draw");
    const cfg = structuredClone(DEFAULT_ROBOT);
    cfg.bumper.front = "0 m";
    const onPickPart = vi.fn(), onPickFrame = vi.fn();
    renderSized({ cfg, selectionMode: "all", onPickPart, onPickFrame });
    const [, cx, cy, scale, heading, robot] = draw.mock.calls.at(-1)!;
    const [clientX, clientY] = robotArt.modScreen(cx, cy, scale, heading, robot.driveLenM / 2, 0);
    fireEvent.click(screen.getByTestId("robot-diagram"), { clientX, clientY });
    expect(onPickPart).toHaveBeenCalledWith("side:front");
    expect(onPickFrame).not.toHaveBeenCalled();
  });

  it("keeps differential bumpers and frame selectable without selecting stored swerve modules", () => {
    const draw = vi.spyOn(robotArt, "draw");
    const cfg = { ...DEFAULT_ROBOT, drivetrainType: "differential" as const };
    const onPick = vi.fn(), onPickPart = vi.fn(), onPickFrame = vi.fn();
    renderSized({ cfg, selectionMode: "all", onPick, onPickPart, onPickFrame });
    const [, cx, cy, scale, heading, robot, options] = draw.mock.calls.at(-1)!;
    expect(options).toMatchObject({ moduleHandles: false, selId: undefined });
    const canvas = screen.getByTestId("robot-diagram");
    const [moduleX, moduleY] = robotArt.modScreen(cx, cy, scale, heading, robot.modules[0].xM, robot.modules[0].yM);
    fireEvent.click(canvas, { clientX: moduleX, clientY: moduleY });
    expect(onPick).not.toHaveBeenCalled();
    expect(onPickFrame).toHaveBeenCalledOnce();
    const [cornerX, cornerY] = robotArt.modScreen(cx, cy, scale, heading,
      robot.driveLenM / 2 + robot.bumper.front, robot.driveWidM / 2 + robot.bumper.left);
    fireEvent.click(canvas, { clientX: cornerX, clientY: cornerY });
    expect(onPickPart).toHaveBeenCalledWith("corner:fl");
  });

  it("removes selection handles and interactions from read-only previews", () => {
    const draw = vi.spyOn(robotArt, "draw");
    const onPick = vi.fn(), onPickPart = vi.fn(), onPickFrame = vi.fn();
    renderSized({ readOnly: true, selectionMode: "all", dimensionMode: "footprint", bumperMode: true, bumperSel: "corner:fl", onPick, onPickPart, onPickFrame });
    const [, cx, cy, scale, heading, robot, options] = draw.mock.calls.at(-1)!;
    expect(options?.moduleHandles).toBe(false);
    expect(options?.selId).toBeUndefined();
    const canvas = screen.getByTestId("robot-diagram");
    const module = robot.modules[0];
    const [moduleX, moduleY] = robotArt.modScreen(cx, cy, scale, heading, module.xM, module.yM);
    const [cornerX, cornerY] = robotArt.modScreen(cx, cy, scale, heading,
      robot.driveLenM / 2 + robot.bumper.front, robot.driveWidM / 2 + robot.bumper.left);
    fireEvent.pointerMove(canvas, { clientX: cornerX, clientY: cornerY });
    fireEvent.click(canvas, { clientX: moduleX, clientY: moduleY });
    fireEvent.click(canvas, { clientX: cornerX, clientY: cornerY });
    fireEvent.click(canvas, { clientX: cx, clientY: cy });
    expect(onPick).not.toHaveBeenCalled();
    expect(onPickPart).not.toHaveBeenCalled();
    expect(onPickFrame).not.toHaveBeenCalled();
    expect(canvas).toHaveStyle({ cursor: "default" });
  });

  it("omits coordinate labels only in read-only previews and retains the robot art", () => {
    const context = document.createElement("canvas").getContext("2d")!;
    const fillText = vi.spyOn(context, "fillText");
    vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context);
    const { rerender } = renderSized({ readOnly: true, team: "10219" });
    const previewLabels = fillText.mock.calls.map(([label]) => label);
    for (const label of ["front", "+x", "+y"]) expect(previewLabels).not.toContain(label);
    expect(previewLabels).toContain("10219");

    fillText.mockClear();
    rerender(<RobotDiagram cfg={DEFAULT_ROBOT} sel="FL" team="10219" onPick={() => {}} />);
    const editorLabels = fillText.mock.calls.map(([label]) => label);
    for (const label of ["front", "+x", "+y", "10219"]) expect(editorLabels).toContain(label);
  });

  it.each(["frontM", "backM", "leftM", "rightM"] as const)("centers and fits a one-sided %s extension", (direction) => {
    const draw = vi.spyOn(robotArt, "draw");
    const extension = { frontM: 0, backM: 0, leftM: 0, rightM: 0, [direction]: 3 };
    renderSized({ readOnly: true, extension });
    const [, cx, cy, scale, heading, robot, options] = draw.mock.calls.at(-1)!;
    const xMin = -(robot.driveLenM / 2 + robot.bumper.back + extension.backM);
    const xMax = robot.driveLenM / 2 + robot.bumper.front + extension.frontM;
    const yMin = -(robot.driveWidM / 2 + robot.bumper.right + extension.rightM);
    const yMax = robot.driveWidM / 2 + robot.bumper.left + extension.leftM;
    const corners = [[xMin, yMin], [xMin, yMax], [xMax, yMin], [xMax, yMax]]
      .map(([x, y]) => robotArt.modScreen(cx, cy, scale, heading, x, y));
    const xs = corners.map(([x]) => x), ys = corners.map(([, y]) => y);
    expect(Math.min(...xs)).toBeGreaterThanOrEqual(0);
    expect(Math.max(...xs)).toBeLessThanOrEqual(480);
    expect(Math.min(...ys)).toBeGreaterThanOrEqual(0);
    expect(Math.max(...ys)).toBeLessThanOrEqual(360);
    expect((Math.min(...xs) + Math.max(...xs)) / 2).toBeCloseTo(240);
    expect((Math.min(...ys) + Math.max(...ys)) / 2).toBeCloseTo(180);
    expect(options?.extension).toEqual(extension);
  });

  it.each([
    ["frame", "m", "Frame length 1 m", "Frame width 0.6 m"],
    ["frame", "in", "Frame length 39.4 in", "Frame width 23.6 in"],
    ["footprint", "m", "Footprint length 2.4 m", "Footprint width 2.8 m"],
    ["footprint", "in", "Footprint length 94.5 in", "Footprint width 110.2 in"],
  ] as const)("labels %s dimensions in %s outside an asymmetric footprint", (dimensionMode, units, lengthLabel, widthLabel) => {
    const context = document.createElement("canvas").getContext("2d")!;
    const fillText = vi.spyOn(context, "fillText"), translate = vi.spyOn(context, "translate");
    vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context);
    const draw = vi.spyOn(robotArt, "draw");
    const cfg = structuredClone(DEFAULT_ROBOT);
    cfg.drivetrain = { length: "1 m", width: "0.6 m" };
    cfg.bumper = { ...cfg.bumper, front: "0.1 m", back: "0.2 m", left: "0.3 m", right: "0.4 m" };
    const extension = { frontM: 0.5, backM: 0.6, leftM: 0.7, rightM: 0.8 };
    renderSized({ cfg, dimensionMode, units, extension });
    const [, cx, cy, scale, heading] = draw.mock.calls.at(-1)!;
    const [left, top] = robotArt.modScreen(cx, cy, scale, heading, 1.1, 1.3);
    const [right, bottom] = robotArt.modScreen(cx, cy, scale, heading, -1.3, -1.5);
    expect(left).toBeGreaterThan(0);
    expect(right).toBeLessThan(480);
    expect(top).toBeGreaterThan(0);
    expect(bottom).toBeLessThan(360);
    expect((left + right) / 2).toBeCloseTo(240);
    expect((top + bottom) / 2).toBeCloseTo(180);
    const widthCall = fillText.mock.calls.find(([label]) => label === widthLabel)!;
    const lengthCall = fillText.mock.calls.find(([label]) => label === lengthLabel)!;
    expect(widthCall).toBeDefined();
    expect(lengthCall).toBeDefined();
    expect(widthCall[2]).toBeGreaterThan(bottom);
    expect(widthCall[2]).toBeLessThan(360 - 5);
    expect(widthCall[1] - widthCall[3]! / 2).toBeGreaterThanOrEqual(8);
    expect(widthCall[1] + widthCall[3]! / 2).toBeLessThanOrEqual(472);
    const [lengthX, lengthY] = translate.mock.calls.at(-1)!;
    expect(lengthX).toBeGreaterThan(5);
    expect(lengthX).toBeLessThan(left);
    expect(lengthY - lengthCall[3]! / 2).toBeGreaterThanOrEqual(8);
    expect(lengthY + lengthCall[3]! / 2).toBeLessThanOrEqual(352);
  });

  it("clears selection targets when footprint bounds become nonfinite", () => {
    const draw = vi.spyOn(robotArt, "draw");
    const onPick = vi.fn(), onPickPart = vi.fn(), onPickFrame = vi.fn();
    const props = { cfg: DEFAULT_ROBOT, sel: "FL", selectionMode: "all" as const, dimensionMode: "footprint" as const, onPick, onPickPart, onPickFrame };
    const { rerender } = renderSized(props);
    const [, cx, cy, scale, heading, robot] = draw.mock.calls.at(-1)!;
    const [clientX, clientY] = robotArt.modScreen(cx, cy, scale, heading, robot.modules[0].xM, robot.modules[0].yM);
    draw.mockClear();
    rerender(<RobotDiagram {...props} extension={{ frontM: Infinity, backM: 0, leftM: 0, rightM: 0 }} />);
    expect(draw).not.toHaveBeenCalled();
    fireEvent.click(screen.getByTestId("robot-diagram"), { clientX, clientY });
    fireEvent.click(screen.getByTestId("robot-diagram"), { clientX: cx, clientY: cy });
    expect(onPick).not.toHaveBeenCalled();
    expect(onPickPart).not.toHaveBeenCalled();
    expect(onPickFrame).not.toHaveBeenCalled();
  });

  it.each([
    { readOnly: true },
    { dimensionMode: "frame" as const },
    { dimensionMode: "footprint" as const },
  ])("fits very large finite dimensions without imposing a minimum scale (%j)", (mode) => {
    const context = document.createElement("canvas").getContext("2d")!;
    const labelFonts = new Map<string, number>();
    const fillText = vi.spyOn(context, "fillText").mockImplementation((label) => { labelFonts.set(label, parseFloat(context.font)); });
    const translate = vi.spyOn(context, "translate");
    vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context);
    const draw = vi.spyOn(robotArt, "draw");
    const extension = { frontM: 1_000_000, backM: 0, leftM: 0, rightM: 0 };
    renderSized({ ...mode, extension }, 64, 48);
    const [, cx, cy, scale, heading, robot] = draw.mock.calls.at(-1)!;
    const [x, y] = robotArt.modScreen(cx, cy, scale, heading,
      robot.driveLenM / 2 + robot.bumper.front + extension.frontM, 0);
    expect([cx, cy, scale].every(Number.isFinite)).toBe(true);
    expect(scale).toBeGreaterThan(0);
    expect(scale).toBeLessThan(1);
    expect(x).toBeGreaterThanOrEqual(0);
    expect(x).toBeLessThanOrEqual(64);
    expect(y).toBeGreaterThanOrEqual(0);
    expect(y).toBeLessThanOrEqual(48);
    if ("dimensionMode" in mode) {
      const widthCall = fillText.mock.calls.find(([label]) => label.includes(" width "))!;
      const lengthCall = fillText.mock.calls.find(([label]) => label.includes(" length "))!;
      expect(widthCall[2] + labelFonts.get(widthCall[0])! / 2).toBeLessThan(48);
      expect(translate.mock.calls.at(-1)![0] - labelFonts.get(lengthCall[0])! / 2).toBeGreaterThan(0);
    }
  });

  it("keeps zero dimensions finite without substituting a robot footprint", () => {
    const draw = vi.spyOn(robotArt, "draw");
    const cfg = structuredClone(DEFAULT_ROBOT);
    cfg.drivetrain.length = "0 m";
    cfg.drivetrain.width = "0 m";
    cfg.bumper.front = cfg.bumper.back = cfg.bumper.left = cfg.bumper.right = "0 m";
    cfg.modules = [];
    const extension = { frontM: 0, backM: 0, leftM: 0, rightM: 0 };
    renderSized({ cfg, readOnly: true, extension });
    const [, cx, cy, scale, , robot, options] = draw.mock.calls.at(-1)!;
    expect([cx, cy, scale].every(Number.isFinite)).toBe(true);
    expect(scale).toBeGreaterThan(0);
    expect(robot.driveLenM).toBe(0);
    expect(robot.driveWidM).toBe(0);
    expect(options?.extension).toEqual(extension);
  });
});
