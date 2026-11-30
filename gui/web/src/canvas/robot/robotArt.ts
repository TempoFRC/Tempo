// Top-down robot renderer: bumpers, frame, team number on all four faces,
// and compact module marks.

import type { CommandFlashState } from "../path/commandFlash";
import { UI_FONT_FAMILY } from "../../styles/fonts";
import { parseLen } from "../../units/measurements";
import type { RobotExtensionSpec } from "../../features/paths/pathEditorStore";
import { activeTheme } from "../../features/colors/colorStore";

// input / output types

/** structural shape of the cfg object that parse() reads. */
export interface RobotArtInput {
  drivetrain: { length: string; width: string };
  bumper: {
    front: string;
    back: string;
    left: string;
    right: string;
    style: string;
    radius: string;
    chamfer: string;
    perCorner: boolean;
    corners: { fl: string; fr: string; bl: string; br: string };
  };
  modules: Array<{ id: string; x: string; y: string; gearing: string | number; wheel?: string }>;
  drivetrainType?: "swerve" | "mecanum" | "differential";
  trackWidth?: string;
  differential?: { left: { count: number; wheel?: string }; right: { count: number; wheel?: string } };
}

/** metres snapshot produced by parse(). */
export interface RobotSnap {
  driveLenM: number;
  driveWidM: number;
  bumper: {
    front: number;
    back: number;
    left: number;
    right: number;
    style: string;
    radiusM: number;
    chamferM: number;
    perCorner: boolean;
    corners: { fl: string; fr: string; bl: string; br: string };
  };
  modules: Array<{ id: string; xM: number; yM: number; gearing: string | number; wheelDiameterM: number }>;
  /** differential/tank rendering: per-side wheel positions (drawn instead of swerve modules). */
  tank?: { wheels: Array<{ xM: number; yM: number; wheelDiameterM: number }> };
}

interface CornerDesc {
  style: "round" | "chamfer" | "square";
  size: number;
}

interface CornerDescs {
  tl: CornerDesc;
  tr: CornerDesc;
  br: CornerDesc;
  bl: CornerDesc;
}

// private helpers

function rrect(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  w: number,
  h: number,
  r: number
): void {
  r = Math.max(0, Math.min(r, Math.abs(w) / 2, Math.abs(h) / 2));
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.arcTo(x + w, y, x + w, y + h, r);
  ctx.arcTo(x + w, y + h, x, y + h, r);
  ctx.arcTo(x, y + h, x, y, r);
  ctx.arcTo(x, y, x + w, y, r);
  ctx.closePath();
}

function cornerSeg(
  ctx: CanvasRenderingContext2D,
  c: CornerDesc,
  cornerX: number,
  cornerY: number,
  bx: number,
  by: number
): void {
  if (c.style === "round") ctx.arcTo(cornerX, cornerY, bx, by, c.size);
  else if (c.style === "chamfer") ctx.lineTo(bx, by);
  else ctx.lineTo(cornerX, cornerY);
}

function cornerPath(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  w: number,
  h: number,
  c: CornerDescs
): void {
  const sz = (k: keyof CornerDescs) => c[k].size;
  ctx.beginPath();
  ctx.moveTo(x + sz("tl"), y);
  ctx.lineTo(x + w - sz("tr"), y);
  cornerSeg(ctx, c.tr, x + w, y, x + w, y + sz("tr"));
  ctx.lineTo(x + w, y + h - sz("br"));
  cornerSeg(ctx, c.br, x + w, y + h, x + w - sz("br"), y + h);
  ctx.lineTo(x + sz("bl"), y + h);
  cornerSeg(ctx, c.bl, x, y + h, x, y + h - sz("bl"));
  ctx.lineTo(x, y + sz("tl"));
  cornerSeg(ctx, c.tl, x, y, x + sz("tl"), y);
  ctx.closePath();
}

function cornerDescs(b: RobotSnap["bumper"], s: number, minEdge: number): CornerDescs {
  const clamp = (v: number) => Math.max(0, Math.min(v, minEdge / 2));
  const r = clamp(b.radiusM * s), ch = clamp(b.chamferM * s);
  const one = (st: string): CornerDesc =>
    st === "round"
      ? { style: "round", size: r }
      : st === "chamfer"
      ? { style: "chamfer", size: ch }
      : { style: "square", size: 0 };
  if (b.perCorner) {
    // map robot corners -> canvas rect corners: front=+x(right), left=+y(up->top)
    // tl=back-left(bl), tr=front-left(fl), br=front-right(fr), bl=back-right(br)
    return {
      tl: one(b.corners.bl),
      tr: one(b.corners.fl),
      br: one(b.corners.fr),
      bl: one(b.corners.br),
    };
  }
  const u = one(b.style);
  return { tl: u, tr: u, br: u, bl: u };
}

function num(
  ctx: CanvasRenderingContext2D,
  lx: number,
  ly: number,
  along: number,
  thickPx: number,
  lenPx: number,
  text: string | undefined
): void {
  if (!text) return;
  ctx.save();
  ctx.translate(lx, ly);
  ctx.rotate(along);
  let fs = Math.max(7, thickPx * 0.62);
  ctx.font = `800 ${fs}px ${UI_FONT_FAMILY}`;
  const tw = ctx.measureText(text).width, maxW = lenPx * 0.84;
  if (tw > maxW) {
    fs = Math.max(7, (fs * maxW) / tw);
    ctx.font = `800 ${fs}px ${UI_FONT_FAMILY}`;
  }
  ctx.fillStyle = "#ffffff";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(text, 0, 0);
  ctx.restore();
}

function darken(hex: string, amount: number): string {
  const m = /^#?([0-9a-f]{6})$/i.exec(hex.trim());
  if (!m) return hex;
  const n = parseInt(m[1], 16);
  const mix = (v: number) => Math.round(v * (1 - amount));
  return `rgb(${mix((n >> 16) & 255)}, ${mix((n >> 8) & 255)}, ${mix(n & 255)})`;
}

function colorToRgb(color?: string): [number, number, number] | undefined {
  if (!color) return undefined;
  const hex = /^#?([0-9a-f]{6})$/i.exec(color.trim());
  if (hex) {
    const n = parseInt(hex[1], 16);
    return [(n >> 16) & 255, (n >> 8) & 255, n & 255];
  }
  const rgb = /^rgba?\(\s*(\d+(?:\.\d+)?)\s*,\s*(\d+(?:\.\d+)?)\s*,\s*(\d+(?:\.\d+)?)/i.exec(color.trim());
  if (!rgb) return undefined;
  return [
    Math.max(0, Math.min(255, Number(rgb[1]))),
    Math.max(0, Math.min(255, Number(rgb[2]))),
    Math.max(0, Math.min(255, Number(rgb[3]))),
  ];
}

function oppositeColor(color?: string, fallback = "#ffffff"): string {
  const rgb = colorToRgb(color);
  if (!rgb) return fallback;
  return `rgb(${255 - rgb[0]}, ${255 - rgb[1]}, ${255 - rgb[2]})`;
}

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}

function clampCenter(v: number, lo: number, hi: number): number {
  return hi < lo ? (lo + hi) / 2 : clamp(v, lo, hi);
}

function drawExtensionSlab(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  w: number,
  h: number
): void {
  if (Math.abs(w) < 1e-6 || Math.abs(h) < 1e-6) return;
  ctx.beginPath();
  ctx.rect(x, y, w, h);
  ctx.fill();
  ctx.stroke();
}

// public API

const snapshots = new WeakMap<RobotArtInput, RobotSnap>();

/** parse a Robot-Configuration cfg into a metres snapshot. Store configs are
 *  replaced, never mutated, so one snapshot per config object serves every
 *  frame and pointer move that reads it. */
export function parse(cfg: RobotArtInput): RobotSnap {
  const cached = snapshots.get(cfg);
  if (cached) return cached;
  const snap = parseSnapshot(cfg);
  snapshots.set(cfg, snap);
  return snap;
}

function parseSnapshot(cfg: RobotArtInput): RobotSnap {
  const b = cfg.bumper;
  return {
    driveLenM: parseLen(cfg.drivetrain.length),
    driveWidM: parseLen(cfg.drivetrain.width),
    bumper: {
      front: parseLen(b.front),
      back: parseLen(b.back),
      left: parseLen(b.left),
      right: parseLen(b.right),
      style: b.style,
      radiusM: parseLen(b.radius),
      chamferM: parseLen(b.chamfer),
      perCorner: b.perCorner,
      corners: b.corners,
    },
    modules: cfg.modules.map((m) => ({
      id: m.id,
      xM: parseLen(m.x),
      yM: parseLen(m.y),
      gearing: m.gearing,
      wheelDiameterM: parseLen(m.wheel ?? "2 in") * 2,
    })),
    tank: cfg.drivetrainType === "differential" ? tankWheels(cfg) : undefined,
  };
}

/** wheel centers for a tank: `count` wheels per side at ±trackWidth/2, spread along the frame. */
function tankWheels(cfg: RobotArtInput): { wheels: Array<{ xM: number; yM: number; wheelDiameterM: number }> } {
  const halfTrack = parseLen(cfg.trackWidth ?? "24 in") / 2;
  const lenM = parseLen(cfg.drivetrain.length);
  const spread = lenM * 0.3; // how far fore/aft the outer wheels sit
  const leftDiameter = parseLen(cfg.differential?.left.wheel ?? "3 in") * 2;
  const rightDiameter = parseLen(cfg.differential?.right.wheel ?? "3 in") * 2;
  const along = (count: number) =>
    count <= 1 ? [0] : Array.from({ length: count }, (_, i) => -spread + (2 * spread * i) / (count - 1));
  const wheels: Array<{ xM: number; yM: number; wheelDiameterM: number }> = [];
  for (const x of along(Math.max(1, cfg.differential?.left.count ?? 2))) {
    wheels.push({ xM: x, yM: halfTrack, wheelDiameterM: leftDiameter });
  }
  for (const x of along(Math.max(1, cfg.differential?.right.count ?? 2))) {
    wheels.push({ xM: x, yM: -halfTrack, wheelDiameterM: rightDiameter });
  }
  return { wheels };
}

/** screen position of a module (for hit-testing) given the same placement. */
export function modScreen(
  cx: number,
  cy: number,
  s: number,
  headingRad: number,
  xM: number,
  yM: number
): [number, number] {
  const lx = xM * s, ly = -yM * s;
  const c = Math.cos(-headingRad), sn = Math.sin(-headingRad);
  return [cx + lx * c - ly * sn, cy + lx * sn + ly * c];
}

export interface DrawOpts {
  team?: string;
  selId?: string;
  accent?: string;
  bumperFill?: string;
  /** field views show the outer bumper shape; diagrams also show the frame and team numbers. */
  view?: "diagram" | "footprint";
  /** override the body outline and fill. */
  chassisStroke?: string;
  chassisFill?: string;
  commandFlash?: CommandFlashState;
  /** highlight the front edge of the body. */
  front?: boolean;
  /** override the front-edge colour. By default path preview robots use the inverse of their outline. */
  frontColor?: string;
  /** emphasize selectable module markers for the Robot Config diagram. */
  moduleHandles?: boolean;
  /** per-module wheel azimuth in robot coordinates, radians from +x forward toward +y left. */
  moduleAngles?: Record<string, number>;
  /** directional effective-footprint extension to outline in previews. */
  extension?: RobotExtensionSpec | null;
}

/**
 * draw the robot about its drivetrain origin at (cx,cy); s = px/metre;
 * headingRad uses the field convention (0 = +x).
 */
export function draw(
  ctx: CanvasRenderingContext2D,
  cx: number,
  cy: number,
  s: number,
  headingRad: number,
  R: RobotSnap,
  opts: DrawOpts = {}
): void {
  const b = R.bumper, L = R.driveLenM, W = R.driveWidM;
  const accent = opts.accent || activeTheme().colors.selection;
  const footprint = opts.view === "footprint";
  const RX = (x: number) => x * s;
  const RY = (y: number) => -y * s;
  ctx.save();
  ctx.translate(cx, cy);
  ctx.rotate(-headingRad);

  const frameX = RX(-L / 2), frameY = RY(W / 2), frameW = L * s, frameH = W * s;
  const minFrame = Math.min(Math.abs(frameW), Math.abs(frameH));
  const frameR = Math.max(2, Math.min(6, minFrame * 0.08));
  const frontStroke = opts.frontColor || (opts.chassisStroke ? oppositeColor(opts.chassisStroke, accent) : accent);
  const ox = RX(-(L / 2 + b.back)), oy = RY(W / 2 + b.left);
  const ow = (L + b.front + b.back) * s, oh = (W + b.left + b.right) * s;
  const corners = cornerDescs(b, s, Math.min(ow, oh));

  if (!footprint) {
    const bumperColor = opts.bumperFill || activeTheme().bumper;
    cornerPath(ctx, ox, oy, ow, oh, corners);
    ctx.fillStyle = bumperColor;
    ctx.fill();
    ctx.lineWidth = Math.max(1.2, Math.min(2.4, Math.min(ow, oh) * 0.026));
    ctx.strokeStyle = darken(bumperColor, 0.32);
    ctx.stroke();
  }

  ctx.save();
  if (footprint) {
    cornerPath(ctx, ox, oy, ow, oh, corners);
    // the stroke stays inside the physical boundary at every zoom level.
    ctx.clip();
    ctx.lineJoin = "miter";
    ctx.lineCap = "butt";
  } else {
    rrect(ctx, frameX, frameY, frameW, frameH, frameR);
  }
  ctx.fillStyle = opts.chassisFill || "#20242c";
  ctx.strokeStyle = opts.chassisStroke || "#d4d8e2";
  const outlineWidth = opts.chassisStroke
    ? Math.max(1.4, Math.min(2.4, minFrame * 0.032))
    : Math.max(1.1, Math.min(2, minFrame * 0.026));
  ctx.lineWidth = outlineWidth * (footprint ? 2 : 1);
  ctx.fill();
  ctx.stroke();
  if (opts.commandFlash && opts.commandFlash.alpha > 0) {
    ctx.save();
    ctx.globalAlpha *= opts.commandFlash.alpha;
    ctx.fillStyle = opts.commandFlash.color;
    ctx.fill();
    ctx.restore();
  }

  if (opts.front) {
    const fx = footprint ? ox + ow : RX(L / 2);
    const top = footprint ? oy + corners.tr.size : frameY;
    const bottom = footprint ? oy + oh - corners.br.size : frameY + frameH;
    const pad = Math.max(0, bottom - top) * 0.12;
    ctx.strokeStyle = frontStroke;
    ctx.lineWidth = Math.max(2, Math.min(3.2, minFrame * 0.045)) * (footprint ? 2 : 1);
    ctx.beginPath();
    ctx.moveTo(fx, bottom - pad);
    ctx.lineTo(fx, top + pad);
    ctx.stroke();
  } else if (!footprint) {
    const fx = RX(L / 2 + b.front * 0.18);
    ctx.strokeStyle = "rgba(255,255,255,0.78)";
    ctx.lineWidth = Math.max(1, Math.min(1.8, minFrame * 0.026));
    ctx.beginPath();
    ctx.moveTo(fx, RY(-W / 2 + 0.16 * W));
    ctx.lineTo(fx, RY(W / 2 - 0.16 * W));
    ctx.stroke();
  }
  ctx.restore();

  if (opts.extension && (opts.extension.frontM > 0 || opts.extension.backM > 0 || opts.extension.leftM > 0 || opts.extension.rightM > 0)) {
    const ex = opts.extension;
    ctx.save();
    ctx.fillStyle = "rgba(255,255,255,0.055)";
    ctx.strokeStyle = opts.frontColor || opts.chassisStroke || accent;
    ctx.lineWidth = Math.max(1.2, Math.min(2.2, minFrame * 0.03));
    ctx.setLineDash([Math.max(4, minFrame * 0.05), Math.max(3, minFrame * 0.035)]);
    drawExtensionSlab(ctx, ox + ow, oy + corners.tr.size, ex.frontM * s, Math.max(0, oh - corners.tr.size - corners.br.size));
    drawExtensionSlab(ctx, ox - ex.backM * s, oy + corners.tl.size, ex.backM * s, Math.max(0, oh - corners.tl.size - corners.bl.size));
    drawExtensionSlab(ctx, ox + corners.tl.size, oy - ex.leftM * s, Math.max(0, ow - corners.tl.size - corners.tr.size), ex.leftM * s);
    drawExtensionSlab(ctx, ox + corners.bl.size, oy + oh, Math.max(0, ow - corners.bl.size - corners.br.size), ex.rightM * s);
    ctx.restore();
  }

  if (!footprint) {
    const t = opts.team;
    // each number is painted upright when read from outside its own face, so on a
    // top-down view the back reads upside-down and the two sides mirror each other.
    num(ctx, RX(L / 2 + b.front / 2), 0, Math.PI / 2, b.front * s, W * s, t);     // front
    num(ctx, RX(-(L / 2 + b.back / 2)), 0, -Math.PI / 2, b.back * s, W * s, t);   // back (upside-down)
    num(ctx, 0, RY(W / 2 + b.left / 2), 0, b.left * s, L * s, t);                  // left
    num(ctx, 0, RY(-(W / 2 + b.right / 2)), Math.PI, b.right * s, L * s, t);       // right (mirrored)
  }

  if (R.tank) {
    // differential: individual wheel bars at the configured tank wheel centers.
    const handleMode = Boolean(opts.moduleHandles);
    const maxLen = minFrame * (handleMode ? 0.2 : 0.16);
    const minLen = handleMode ? 18 : 4.5;
    const edgePad = handleMode ? 1 : clamp(minFrame * 0.09, 3, 8);
    R.tank.wheels.forEach((w) => {
      const len = clamp(w.wheelDiameterM * s, minLen, maxLen);
      const thick = clamp(len * 0.3, handleMode ? 10 : 3, handleMode ? 22 : 5);
      const wl = len / 2, ww = thick / 2;
      const corner = clamp(ww * 0.45, 0.8, handleMode ? 3.2 : 1.5);
      const mx = clampCenter(RX(w.xM), frameX + wl + edgePad, frameX + frameW - wl - edgePad);
      const my = clampCenter(RY(w.yM), frameY + ww + edgePad, frameY + frameH - ww - edgePad);
      rrect(ctx, mx - wl, my - ww, len, thick, corner);
      ctx.fillStyle = "#0b0f16";
      ctx.fill();
      ctx.strokeStyle = "rgba(255,255,255,0.82)";
      ctx.lineWidth = Math.max(1, Math.min(1.5, minFrame * 0.018));
      ctx.stroke();
    });
  } else {
    // swerve modules: compact wheel bars at real module coordinates.
    const handleMode = Boolean(opts.moduleHandles);
    const maxLen = minFrame * (handleMode ? 0.18 : 0.14);
    const minLen = handleMode ? 18 : 4.5;
    const edgePad = handleMode ? 1 : clamp(minFrame * 0.09, 3, 8);
    R.modules.forEach((m) => {
      const len = clamp(m.wheelDiameterM * s, minLen, maxLen);
      const thick = clamp(len * 0.3, handleMode ? 10 : 3, handleMode ? 22 : 5);
      const wl = len / 2, ww = thick / 2;
      const corner = clamp(ww * 0.45, 0.8, handleMode ? 3.2 : 1.5);
      const mx = clampCenter(RX(m.xM), frameX + wl + edgePad, frameX + frameW - wl - edgePad);
      const my = clampCenter(RY(m.yM), frameY + ww + edgePad, frameY + frameH - ww - edgePad);
      const on = m.id === opts.selId;
      const azimuth = opts.moduleAngles?.[m.id] ?? 0;
      ctx.save();
      ctx.translate(mx, my);
      ctx.rotate(-azimuth);
      rrect(ctx, -wl, -ww, len, thick, corner);
      ctx.fillStyle = on ? accent : "#0b0f16";
      ctx.fill();
      ctx.strokeStyle = on ? "#ffffff" : "rgba(255,255,255,0.82)";
      ctx.lineWidth = on ? Math.max(1.6, Math.min(2.2, minFrame * 0.028)) : Math.max(1, Math.min(1.5, minFrame * 0.018));
      ctx.stroke();
      ctx.restore();
      if (on) {
        ctx.fillStyle = accent;
        ctx.font = `700 9px ${UI_FONT_FAMILY}`;
        ctx.textAlign = "center";
        ctx.fillText(m.id, mx, my + ww + 12);
      }
    });
  }
  ctx.restore();
}
