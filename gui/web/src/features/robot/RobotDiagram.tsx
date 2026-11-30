import { formatMeasurement } from "../../units/measurements";
// Top-down robot diagram with module, bumper, and frame selection.

import { useRef, useEffect, useState } from "react";
import { observeCanvasSize } from "../../canvas/view/observeCanvasSize";
import * as robotArt from "../../canvas/robot/robotArt";
import { MONO_FONT_FAMILY } from "../../styles/fonts";
import { type RobotConfig, type RobotExtensionCfg } from "./robotStore";
import { activeTheme, useTheme } from "../colors/colorStore";
import { labelInk, quietInk } from "../colors/theme";

export interface RobotDiagramProps {
  cfg: RobotConfig;
  sel: string;
  team?: string;
  onPick: (id: string) => void;
  hoveredModule?: string | null;
  onModuleHover?: (id: string | null) => void;
  /** select bumper corners and sides; selectionMode="all" also enables modules. */
  bumperMode?: boolean;
  /** currently-selected bumper part, e.g. "corner:fl" / "side:front". */
  bumperSel?: string | null;
  onPickPart?: (part: string) => void;
  /** allow modules, bumper parts, and the frame to be selected together. */
  selectionMode?: "all";
  onPickFrame?: () => void;
  /** show frame measurements or the complete bumper and extension footprint. */
  dimensionMode?: "frame" | "footprint";
  units?: "in" | "m";
  /** optional directional footprint extension included in the preview. */
  extension?: RobotExtensionCfg | null;
  /** fit the complete footprint without selection controls. */
  readOnly?: boolean;
}


const CORNERS = ["fl", "fr", "bl", "br"] as const;
const SIDES = ["front", "back", "left", "right"] as const;
// which two corners bound each side edge.
const SIDE_EDGE: Record<string, [string, string]> = { front: ["fl", "fr"], back: ["bl", "br"], left: ["fl", "bl"], right: ["fr", "br"] };

/** distance from point p to segment a->b. */
function segDist(px: number, py: number, a: [number, number], b: [number, number]): number {
  const vx = b[0] - a[0], vy = b[1] - a[1];
  const len2 = vx * vx + vy * vy || 1;
  let t = ((px - a[0]) * vx + (py - a[1]) * vy) / len2;
  t = Math.max(0, Math.min(1, t));
  return Math.hypot(px - (a[0] + t * vx), py - (a[1] + t * vy));
}

type Parts = { corners: Record<string, [number, number]>; sides: Record<string, [number, number]> };
type FrameBounds = { left: number; right: number; top: number; bottom: number };

export function RobotDiagram({ cfg, sel, team, onPick, hoveredModule = null, onModuleHover, bumperMode = false, bumperSel = null, onPickPart, selectionMode, onPickFrame, dimensionMode, units = "m", extension = null, readOnly = false }: RobotDiagramProps) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const modsRef = useRef<Record<string, [number, number]>>({});
  const partsRef = useRef<Parts>({ corners: {}, sides: {} });
  const frameRef = useRef<FrameBounds | null>(null);
  const renderRef = useRef<() => void>(() => {});
  const [hover, setHover] = useState<string | null>(null);
  const moduleHoverRef = useRef<string | null>(null);
  const moduleHoverEnabled = !readOnly && cfg.drivetrainType !== "differential" && (!bumperMode || selectionMode === "all");

  // build the render fn fresh each component render so it closes over current props + hover,
  // and stash it on a ref so the ResizeObserver always calls the latest.
  renderRef.current = () => {
    modsRef.current = {};
    partsRef.current = { corners: {}, sides: {} };
    frameRef.current = null;
    const cv = canvasRef.current;
    // measure the nearest positioned ancestor: the canvas is absolutely
    // positioned, so unconstrained wrappers between it and the sized
    // container never inflate the measurement.
    const parent = (cv?.offsetParent as HTMLElement | null) ?? cv?.parentElement;
    if (!cv || !parent) return;
    const w = parent.clientWidth, h = parent.clientHeight;
    const dpr = window.devicePixelRatio || 1;
    if (w < 8 || h < 8) return;
    cv.width = w * dpr; cv.height = h * dpr; cv.style.width = w + "px"; cv.style.height = h + "px";
    const ctx = cv.getContext("2d");
    if (!ctx) return;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    const R = robotArt.parse(cfg);
    const b = R.bumper;
    const ext = extension ?? null;
    const frontM = R.driveLenM / 2 + b.front + (ext?.frontM ?? 0);
    const backM = R.driveLenM / 2 + b.back + (ext?.backM ?? 0);
    const leftM = R.driveWidM / 2 + b.left + (ext?.leftM ?? 0);
    const rightM = R.driveWidM / 2 + b.right + (ext?.rightM ?? 0);
    const xs = [
      frontM,
      -backM,
      ...R.modules.map((m) => m.xM),
    ];
    const ys = [
      leftM,
      -rightM,
      ...R.modules.map((m) => m.yM),
    ];
    const minX = Math.min(...xs), maxX = Math.max(...xs);
    const minY = Math.min(...ys), maxY = Math.max(...ys);
    const spanX = maxX - minX + 0.2, spanY = maxY - minY + 0.2;
    if (![minX, maxX, minY, maxY, spanX, spanY].every(Number.isFinite) || spanX <= 0 || spanY <= 0) return;
    const fitBounds = readOnly || Boolean(dimensionMode);
    const pad = dimensionMode ? Math.min(60, w * 0.2, h * 0.2) : readOnly ? Math.min(48, w * 0.15, h * 0.15) : 48;
    const fitScale = Math.min((h - pad * 2) / spanX, (w - pad * 2) / spanY);
    const s2 = fitBounds ? fitScale : Math.max(1, fitScale);
    // an asymmetric footprint is centered by its bounds, not the drivetrain origin.
    const [offsetX, offsetY] = fitBounds
      ? robotArt.modScreen(0, 0, s2, Math.PI / 2, minX / 2 + maxX / 2, minY / 2 + maxY / 2)
      : [0, 0];
    const cx = w / 2 - offsetX, cy = h / 2 - offsetY;
    const theme = activeTheme(), accent = theme.colors.selection;

    // faint 1 m grid (25 cm cells)
    ctx.strokeStyle = "#ffffff08"; ctx.lineWidth = 1;
    for (let g = -8; g <= 8; g++) {
      const gv = g * 0.25 * s2;
      ctx.beginPath(); ctx.moveTo(cx + gv, 0); ctx.lineTo(cx + gv, h); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(0, cy + gv); ctx.lineTo(w, cy + gv); ctx.stroke();
    }

    robotArt.draw(ctx, cx, cy, s2, Math.PI / 2, R, {
      team,
      selId: readOnly || (bumperMode && selectionMode !== "all") || (selectionMode === "all" && R.tank) ? undefined : sel,
      accent,
      view: "diagram",
      moduleHandles: !readOnly && !(selectionMode === "all" && R.tank),
      extension: ext,
    });

    // module screen positions for click hit-testing.
    const mods: Record<string, [number, number]> = {};
    R.modules.forEach((m) => { mods[m.id] = robotArt.modScreen(cx, cy, s2, Math.PI / 2, m.xM, m.yM); });
    modsRef.current = mods;
    const moduleHover = moduleHoverEnabled ? hoveredModule ?? (hover?.startsWith("module:") ? hover.slice(7) : null) : null;
    if (moduleHover && mods[moduleHover]) {
      const [x, y] = mods[moduleHover];
      ctx.save();
      ctx.beginPath(); ctx.arc(x, y, 22, 0, Math.PI * 2);
      ctx.fillStyle = "rgba(255,255,255,0.08)";
      ctx.fill();
      ctx.strokeStyle = "rgba(255,255,255,0.7)";
      ctx.lineWidth = 2;
      ctx.stroke();
      ctx.restore();
    }

    // bumper corner + side screen positions.
    const sp = (xM: number, yM: number) => robotArt.modScreen(cx, cy, s2, Math.PI / 2, xM, yM);
    const [frameLeft, frameTop] = sp(R.driveLenM / 2, R.driveWidM / 2);
    const [frameRight, frameBottom] = sp(-R.driveLenM / 2, -R.driveWidM / 2);
    frameRef.current = { left: frameLeft, right: frameRight, top: frameTop, bottom: frameBottom };
    const fxE = R.driveLenM / 2 + b.front, bxE = R.driveLenM / 2 + b.back;
    const lyE = R.driveWidM / 2 + b.left, ryE = R.driveWidM / 2 + b.right;
    const corners: Record<string, [number, number]> = {
      fl: sp(fxE, lyE), fr: sp(fxE, -ryE), bl: sp(-bxE, lyE), br: sp(-bxE, -ryE),
    };
    const sides: Record<string, [number, number]> = {
      front: sp(fxE, 0), back: sp(-bxE, 0), left: sp(0, lyE), right: sp(0, -ryE),
    };
    partsRef.current = { corners, sides };

    if ((bumperMode || selectionMode === "all") && !readOnly) {
      // side edge highlights (hovered = white, selected = accent).
      for (const k of SIDES) {
        const part = `side:${k}`;
        const on = hover === part, picked = bumperSel === part;
        if (!on && !picked) continue;
        const [a, c] = SIDE_EDGE[k];
        ctx.strokeStyle = picked ? accent : "rgba(255,255,255,0.7)";
        ctx.lineWidth = picked ? 5 : 4;
        ctx.beginPath(); ctx.moveTo(corners[a][0], corners[a][1]); ctx.lineTo(corners[c][0], corners[c][1]); ctx.stroke();
      }
      // corner handles: always faintly shown so they read as clickable; emphasized on hover/select.
      for (const k of CORNERS) {
        const part = `corner:${k}`;
        const on = hover === part, picked = bumperSel === part;
        const [px, py] = corners[k];
        ctx.beginPath(); ctx.arc(px, py, picked ? 9 : on ? 8 : 5, 0, Math.PI * 2);
        ctx.fillStyle = picked ? accent : on ? "rgba(255,255,255,0.85)" : "rgba(255,255,255,0.35)";
        ctx.fill();
      }
    }

    if (dimensionMode) {
      const [measureLeft, measureTop] = dimensionMode === "frame" ? [frameLeft, frameTop] : sp(frontM, leftM);
      const [measureRight, measureBottom] = dimensionMode === "frame" ? [frameRight, frameBottom] : sp(-backM, -rightM);
      const [outerLeft] = sp(0, maxY);
      const [, outerBottom] = sp(minX, 0);
      const gap = Math.min(24, pad * 0.45);
      const labelGap = Math.min(16, pad * 0.3);
      const lengthX = outerLeft - gap;
      const widthY = outerBottom + gap;
      const lengthM = dimensionMode === "frame" ? R.driveLenM : frontM + backM;
      const widthM = dimensionMode === "frame" ? R.driveWidM : leftM + rightM;
      const format = (value: number) => formatMeasurement(value, "m", { units, angularUnit: "rad" }, units === "in" ? 1 : 3);
      const kind = dimensionMode === "frame" ? "Frame" : "Footprint";
      const widthCenter = (measureLeft + measureRight) / 2;
      const lengthCenter = (measureTop + measureBottom) / 2;
      ctx.save();
      ctx.strokeStyle = "rgba(255,255,255,0.4)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(lengthX, measureTop); ctx.lineTo(lengthX, measureBottom);
      ctx.moveTo(lengthX - 4, measureTop); ctx.lineTo(measureLeft - 4, measureTop);
      ctx.moveTo(lengthX - 4, measureBottom); ctx.lineTo(measureLeft - 4, measureBottom);
      ctx.moveTo(measureLeft, widthY); ctx.lineTo(measureRight, widthY);
      ctx.moveTo(measureLeft, measureBottom + 4); ctx.lineTo(measureLeft, widthY + 4);
      ctx.moveTo(measureRight, measureBottom + 4); ctx.lineTo(measureRight, widthY + 4);
      ctx.stroke();
      ctx.fillStyle = labelInk(theme, "rgba(255,255,255,0.8)");
      ctx.font = `${Math.min(11, pad * 0.4)}px ${MONO_FONT_FAMILY}`;
      ctx.textAlign = "center"; ctx.textBaseline = "middle";
      ctx.fillText(`${kind} width ${format(widthM)}`, widthCenter, widthY + labelGap, Math.max(1, 2 * Math.min(widthCenter - 8, w - widthCenter - 8)));
      ctx.translate(lengthX - labelGap, lengthCenter);
      ctx.rotate(-Math.PI / 2);
      ctx.fillText(`${kind} length ${format(lengthM)}`, 0, 0, Math.max(1, 2 * Math.min(lengthCenter - 8, h - lengthCenter - 8)));
      ctx.restore();
    }

    if (readOnly) return;

    // "front" marker: front faces up here; light text, no arrow.
    const frontEdgeY = cy - (dimensionMode ? maxX : R.driveLenM / 2 + b.front) * s2;
    ctx.fillStyle = quietInk(theme, "rgba(255,255,255,0.55)");
    ctx.font = `11px ${MONO_FONT_FAMILY}`;
    ctx.textAlign = "center"; ctx.textBaseline = "alphabetic";
    ctx.fillText("front", cx, Math.max(16, frontEdgeY - 9));

    if (dimensionMode) return;

    // axes gizmo, top-right: +x forward (up), +y left.
    const gx = w - 66, gy = 64, AL = 34, AH = 8;
    ctx.strokeStyle = "rgba(255,255,255,0.5)"; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(gx, gy); ctx.lineTo(gx, gy - AL); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(gx, gy); ctx.lineTo(gx - AL, gy); ctx.stroke();
    ctx.fillStyle = "rgba(255,255,255,0.75)";
    ctx.beginPath(); ctx.moveTo(gx, gy - AL); ctx.lineTo(gx - AH / 2, gy - AL + AH); ctx.lineTo(gx + AH / 2, gy - AL + AH); ctx.closePath(); ctx.fill();
    ctx.beginPath(); ctx.moveTo(gx - AL, gy); ctx.lineTo(gx - AL + AH, gy - AH / 2); ctx.lineTo(gx - AL + AH, gy + AH / 2); ctx.closePath(); ctx.fill();
    ctx.font = `13px ${MONO_FONT_FAMILY}`; ctx.fillStyle = labelInk(theme, "rgba(255,255,255,0.7)");
    ctx.textAlign = "center"; ctx.textBaseline = "alphabetic"; ctx.fillText("+x", gx, gy - AL - 6);
    ctx.textAlign = "right"; ctx.fillText("+y", gx - AL - 6, gy + 4);
  };

  // redraw whenever inputs change, the colour theme among them.
  useTheme();
  useEffect(() => { renderRef.current(); });

  useEffect(() => {
    if (moduleHoverEnabled) return;
    setHover(null);
    if (moduleHoverRef.current !== null) {
      moduleHoverRef.current = null;
      onModuleHover?.(null);
    }
  }, [moduleHoverEnabled, onModuleHover]);

  // observe the same container used by the renderer.
  useEffect(() => {
    const cv = canvasRef.current;
    const parent = (cv?.offsetParent as HTMLElement | null) ?? cv?.parentElement;
    if (!parent) return;
    return observeCanvasSize(parent, () => renderRef.current());
  }, []);

  const local = (e: React.PointerEvent<HTMLCanvasElement>): [number, number] => {
    const rect = canvasRef.current!.getBoundingClientRect();
    return [e.clientX - rect.left, e.clientY - rect.top];
  };
  const hitPart = (mx: number, my: number): string | null => {
    const { corners } = partsRef.current;
    for (const k of CORNERS) { const p = corners[k]; if (p && Math.hypot(p[0] - mx, p[1] - my) < 16) return `corner:${k}`; }
    let best: string | null = null, bd = 12;
    for (const k of SIDES) { const [a, c] = SIDE_EDGE[k]; if (!corners[a] || !corners[c]) continue; const d = segDist(mx, my, corners[a], corners[c]); if (d < bd) { bd = d; best = `side:${k}`; } }
    return best;
  };
  const hitModule = (mx: number, my: number): string | null => {
    let best: string | null = null, bd = 26;
    for (const id in modsRef.current) { const [x, y] = modsRef.current[id]; const d = Math.hypot(x - mx, y - my); if (d < bd) { bd = d; best = id; } }
    return best;
  };

  const hitTarget = (mx: number, my: number): string | null => {
    if ((!bumperMode || selectionMode === "all") && !(selectionMode === "all" && cfg.drivetrainType === "differential")) {
      const module = hitModule(mx, my);
      if (module) return `module:${module}`;
    }
    if (bumperMode || selectionMode === "all") {
      const part = hitPart(mx, my);
      if (part) return part;
    }
    const frame = frameRef.current;
    if (onPickFrame && frame && mx >= frame.left && mx <= frame.right && my >= frame.top && my <= frame.bottom) return "frame";
    return null;
  };

  const onPointerMove = (e: React.PointerEvent<HTMLCanvasElement>) => {
    if (readOnly) return;
    const [mx, my] = local(e);
    const target = hitTarget(mx, my);
    setHover(target);
    const module = moduleHoverEnabled && target?.startsWith("module:") ? target.slice(7) : null;
    if (module !== moduleHoverRef.current) {
      moduleHoverRef.current = module;
      onModuleHover?.(module);
    }
  };
  const onPointerLeave = () => {
    setHover(null);
    if (moduleHoverRef.current !== null) {
      moduleHoverRef.current = null;
      onModuleHover?.(null);
    }
  };
  const onClick = (e: React.PointerEvent<HTMLCanvasElement>) => {
    if (readOnly) return;
    const [mx, my] = local(e);
    const target = hitTarget(mx, my);
    if (target?.startsWith("module:")) onPick(target.slice(7));
    else if (target === "frame") onPickFrame?.();
    else if (target) onPickPart?.(target);
  };

  return (
    <canvas
      ref={canvasRef}
      data-testid="robot-diagram"
      aria-label="Top-down robot diagram"
      onClick={readOnly ? undefined : onClick}
      onPointerMove={readOnly ? undefined : onPointerMove}
      onPointerLeave={readOnly ? undefined : onPointerLeave}
      style={{ position: "absolute", inset: 0, display: "block", width: "100%", height: "100%", cursor: readOnly ? "default" : bumperMode || selectionMode === "all" ? (hover ? "pointer" : "default") : "pointer" }}
    />
  );
}
