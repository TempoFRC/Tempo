// how both fields mark what happens along a route (routeEvents.ts). A command
// that fires at a point is a short tick across the route; one that runs along
// a stretch is a thin, faint band beside the selected route, and a tick at its
// start on any other. The other events are ticks too, each with a small icon:
// an arrival hold, an end condition, a terrain crossing, and a speed zone,
// which is a band like a command's. A command or a speed zone shown in full
// carries a chip with its icon and its name, placed off the route's waypoints
// and the other chips (placeChip), with a leader back to its tick where it had
// to move off it; several of one kind at one spot share a chip that counts
// them. The other kinds keep their icon on a small plate and carry no words. A
// drive step's own command edges its chip in the step's color, and beside
// those the path's own commands edge theirs dashed. Commands share
// their icon color with the playback robot's activity cue.
import { commandColor, commandIdentity } from "../../features/bindings/commandColor";
import { useBindingsStore } from "../../features/bindings/bindingsStore";
import type { PlanResult } from "../../planner/types";
import type { FieldTransform } from "../view/transform";
import type { Box } from "../autoStepMarkers";
import { UI_FONT_FAMILY } from "../../styles/fonts";
import { routePoint, type RouteEvent, type RouteEventKind } from "./routeEvents";
import { activeTheme } from "../../features/colors/colorStore";
import { labelInk, type Theme } from "../../features/colors/theme";

/** CSS px: the tick's length across the route, a band's width and its offset from the route's center line, and a chip's height and padding. */
const TICK = 12, BAND = 2, BAND_GAP = 6, CHIP_H = 16, CHIP_PAD = 5, ICON = 10, CHIP_GAP = 4;
/** a band's opacity: it reads as a stretch of the route, not a second route. */
const BAND_ALPHA = 0.6;
/** a chip set further from its tick than this gets a leader back to it, CSS px. */
const LEADER_AFTER = 6;
/** point events of one kind closer than this share a mark, CSS px. */
const SAME_SPOT = 4;

/** each kind's accent in `theme`: the command marker's shade, the robot colour for a speed zone, and a light grey for the rest. */
export function eventInk(theme: Theme = activeTheme()): Record<RouteEventKind, string> {
  return { command: theme.commandMark, hold: "#d4d4d4", end: "#d4d4d4", crossing: "#d4d4d4", zone: theme.colors.robot };
}
const CASING = "rgba(8,10,14,0.7)";
/** the plate under a chip and an icon, opaque so the inks keep their contrast over bright field art. Mirrors --tempo-panel. */
export const CHIP_PLATE = "#161616";
const TEXT = "#e2e8f0";
const SELECTED = "#efefef";

/** what a shared chip counts for several named events of one kind at one spot. */
const COUNT_WORDS: Partial<Record<RouteEventKind, string>> = { command: "commands", zone: "speed zones" };

export interface EventMark {
  /** the events the mark stands for, one or several of one kind at one spot. */
  readonly keys: readonly string[];
  readonly kind: RouteEventKind;
  readonly ink?: string;
  readonly owner: string;
  /** the chip's words; none for a mark its icon stands for alone. */
  readonly label?: string;
  /** the tick's center, px, and the route's normal there, a unit vector in px. */
  readonly x: number;
  readonly y: number;
  readonly nx: number;
  readonly ny: number;
  /** a span's band, px, x then y, beside the route; null for a point, and for a span shown as a tick. */
  readonly band: readonly number[] | null;
  /** the chip, when a mark with words shows in full. */
  readonly chip: Box | null;
  /** the color that edges the chip: a drive step's own command's step color. */
  readonly accent?: string;
  /** a path's own command beside an auto's: the chip's edge is dashed. */
  readonly dashed?: boolean;
  /** where the icon's plate sits past the tick's end while the mark has no chip; null for a command, which has none. */
  readonly plate: { readonly x: number; readonly y: number; readonly r: number } | null;
}

export interface EventLayoutOptions {
  readonly dpr: number;
  /** whether an event with words shows its chip; the rest keep their tick and, for kinds other than a command, their icon. */
  full(event: RouteEvent): boolean;
  /** whether a span draws its band, on the selected route; the rest show a tick at their start. All do when omitted. */
  band?(event: RouteEvent): boolean;
  /** what chips keep off, px: waypoint dots, badges, labels. */
  readonly avoid: readonly Box[];
  /** where chips stay, px: the field. */
  readonly bounds: Box;
  /** a chip text's width at the chip's font, px. */
  textWidth(text: string): number;
  /** chips already placed on this field by another route's layout, which these keep off too. */
  readonly placed?: Box[];
}

const overlapArea = (a: Box, b: Box) =>
  Math.max(0, Math.min(a.x1, b.x1) - Math.max(a.x0, b.x0)) * Math.max(0, Math.min(a.y1, b.y1) - Math.max(a.y0, b.y0));

/** the field rectangle in canvas px, from the transform's own bounds, so a center-origin field is boxed where it is drawn. */
export function fieldBoxPx(t: FieldTransform): Box {
  const [ax, ay] = t.fieldToPx(t.minX, t.minY), [bx, by] = t.fieldToPx(t.maxX, t.maxY);
  return { x0: Math.min(ax, bx), y0: Math.min(ay, by), x1: Math.max(ax, bx), y1: Math.max(ay, by) };
}

/**
 * where a `w` by `h` chip goes for a mark at (x, y) px on a route whose normal
 * there is (nx, ny): clear of the tick on the normal's side, then on the other
 * side, then either of those slid along the route by half the chip, then twice
 * as far out. The first place inside `bounds` that covers none of `taken`
 * wins; otherwise the place inside `bounds` that covers the least of them.
 */
export function placeChip(x: number, y: number, nx: number, ny: number, w: number, h: number, dpr: number,
  taken: readonly Box[], bounds: Box): Box {
  const clear = (TICK / 2 + CHIP_GAP) * dpr;
  // how far the box's center sits from the tick so its near edge clears it along the normal.
  const reach = Math.abs(nx) * w / 2 + Math.abs(ny) * h / 2;
  const tx = -ny, ty = nx;
  const at = (side: number, slide: number, out: number): Box => {
    const cx = x + nx * side * (clear + reach) * out + tx * slide, cy = y + ny * side * (clear + reach) * out + ty * slide;
    return { x0: cx - w / 2, y0: cy - h / 2, x1: cx + w / 2, y1: cy + h / 2 };
  };
  const half = w / 2;
  const places = [at(1, 0, 1), at(-1, 0, 1), at(1, half, 1), at(1, -half, 1), at(-1, half, 1), at(-1, -half, 1), at(1, 0, 2), at(-1, 0, 2)];
  const inside = (box: Box) => box.x0 >= bounds.x0 && box.y0 >= bounds.y0 && box.x1 <= bounds.x1 && box.y1 <= bounds.y1;
  const clamp = (box: Box): Box => {
    const dx = Math.max(bounds.x0 - box.x0, Math.min(0, bounds.x1 - box.x1));
    const dy = Math.max(bounds.y0 - box.y0, Math.min(0, bounds.y1 - box.y1));
    return { x0: box.x0 + dx, y0: box.y0 + dy, x1: box.x1 + dx, y1: box.y1 + dy };
  };
  const covered = (box: Box) => taken.reduce((sum, other) => sum + overlapArea(box, other), 0);
  const free = places.find((box) => inside(box) && covered(box) === 0);
  if (free) return free;
  return places.map(clamp).reduce((best, box) => covered(box) < covered(best) - 1e-9 ? box : best);
}

/** a chip's width for `text`: padding, the icon, a gap and the words. */
function chipWidth(text: string, textWidth: (text: string) => number, dpr: number): number {
  return (CHIP_PAD * 2 + ICON + 4) * dpr + textWidth(text);
}

function commandInk(event: RouteEvent): string | undefined {
  return event.kind === "command" && event.label
    ? commandColor(commandIdentity(event.label, useBindingsStore.getState().bindings.commands)) : undefined;
}

/**
 * the marks for one route's events, in `t`'s px: point events of one kind
 * within SAME_SPOT px of each other share a mark, and each span has a band
 * beside the route, stacked outward where spans overlap. A mark with words
 * shows its chip when `full` holds for any of its events; chips are placed in
 * order, each off the ones before it.
 */
export function layoutRouteEvents(events: readonly RouteEvent[], plan: PlanResult, t: FieldTransform, options: EventLayoutOptions): EventMark[] {
  const { dpr } = options;
  if (plan.count < 2 || events.length === 0) return [];
  const px = (index: number) => {
    const p = routePoint(plan, index);
    const [x, y] = t.fieldToPx(p.x, p.y);
    const [ax, ay] = t.fieldToPx(p.x + p.dx, p.y + p.dy);
    const len = Math.hypot(ax - x, ay - y) || 1;
    // the normal to the left of the direction of travel, as the screen shows it.
    return { x, y, nx: (ay - y) / len, ny: -(ax - x) / len };
  };
  const groups: { events: RouteEvent[]; x: number; y: number; nx: number; ny: number }[] = [];
  const spans: { event: RouteEvent; lane: number }[] = [];
  for (const event of events) {
    if (event.to > event.from + 1e-9 && (options.band?.(event) ?? true)) {
      const lane = [0, 1, 2, 3].find((candidate) => !spans.some((s) => s.lane === candidate
        && s.event.from < event.to - 1e-9 && event.from < s.event.to - 1e-9)) ?? 0;
      spans.push({ event, lane });
      continue;
    }
    const at = px(event.from);
    const group = groups.find((g) => g.events[0].kind === event.kind && g.events[0].accent === event.accent && g.events[0].dashed === event.dashed
      && Math.hypot(g.x - at.x, g.y - at.y) < SAME_SPOT * dpr);
    if (group) group.events.push(event);
    else groups.push({ events: [event], ...at });
  }
  const taken = [...options.avoid, ...(options.placed ?? [])];
  const marks: EventMark[] = [];
  const chipFor = (events: readonly RouteEvent[], label: string | undefined, x: number, y: number, nx: number, ny: number) => {
    if (label == null || !events.some((event) => options.full(event))) return null;
    const box = placeChip(x, y, nx, ny, chipWidth(label, options.textWidth, dpr), CHIP_H * dpr, dpr, taken, options.bounds);
    taken.push(box);
    options.placed?.push(box);
    return box;
  };
  for (const g of groups) {
    const kind = g.events[0].kind;
    const count = COUNT_WORDS[kind];
    const label = g.events[0].label == null ? undefined : g.events.length === 1 ? g.events[0].label : count && `${g.events.length} ${count}`;
    marks.push({ keys: g.events.map((event) => event.key), kind, owner: g.events[0].owner, label, x: g.x, y: g.y, nx: g.nx, ny: g.ny,
      ink: commandInk(g.events[0]), band: null, chip: chipFor(g.events, label, g.x, g.y, g.nx, g.ny), accent: g.events[0].accent, dashed: g.events[0].dashed, plate: plateAt(kind, g.x, g.y, g.nx, g.ny, dpr) });
  }
  for (const { event, lane } of spans) {
    const offset = (BAND_GAP + lane * (BAND + 3)) * dpr;
    const band: number[] = [];
    const first = Math.floor(event.from), last = Math.ceil(event.to);
    for (let i = first; i <= last; i++) {
      const p = px(Math.max(event.from, Math.min(event.to, i)));
      band.push(p.x + p.nx * offset, p.y + p.ny * offset);
    }
    const start = px(event.from);
    const x = start.x + start.nx * offset, y = start.y + start.ny * offset;
    marks.push({ keys: [event.key], kind: event.kind, owner: event.owner, label: event.label, x, y, nx: start.nx, ny: start.ny,
      ink: commandInk(event), band, chip: chipFor([event], event.label, x, y, start.nx, start.ny), accent: event.accent, dashed: event.dashed, plate: plateAt(event.kind, x, y, start.nx, start.ny, dpr) });
  }
  return marks;
}

/** a mark's icon plate past the tick's end along the normal, for a kind other than a command. */
function plateAt(kind: RouteEventKind, x: number, y: number, nx: number, ny: number, dpr: number): EventMark["plate"] {
  if (kind === "command") return null;
  const r = 6.5 * dpr, out = TICK / 2 * dpr + r + 1 * dpr;
  return { x: x + nx * out, y: y + ny * out, r };
}

/** the mark under (x, y) px: its chip, its tick, its band, or its icon's plate, within `slop` px. */
export function hitEventMark(marks: readonly EventMark[], x: number, y: number, slop: number): EventMark | null {
  for (const mark of [...marks].reverse()) {
    const c = mark.chip;
    if (c && x >= c.x0 - slop && x <= c.x1 + slop && y >= c.y0 - slop && y <= c.y1 + slop) return mark;
  }
  let best: EventMark | null = null, bestD = slop;
  for (const mark of marks) {
    const d = mark.band ? distanceToPolyline(mark.band, x, y) : Math.hypot(mark.x - x, mark.y - y) - TICK / 2;
    if (d <= bestD) { bestD = d; best = mark; }
    // a mark without a chip, other than a command's, also takes a press on its icon's plate.
    if (mark.plate && !mark.chip) {
      const dp = Math.hypot(mark.plate.x - x, mark.plate.y - y) - mark.plate.r;
      if (dp <= bestD) { bestD = dp; best = mark; }
    }
  }
  return best;
}

function distanceToPolyline(points: readonly number[], x: number, y: number): number {
  let best = Infinity;
  for (let i = 2; i + 1 < points.length; i += 2) {
    const ax = points[i - 2], ay = points[i - 1], bx = points[i], by = points[i + 1];
    const dx = bx - ax, dy = by - ay, len2 = dx * dx + dy * dy;
    const u = len2 === 0 ? 0 : Math.max(0, Math.min(1, ((x - ax) * dx + (y - ay) * dy) / len2));
    best = Math.min(best, Math.hypot(x - (ax + u * dx), y - (ay + u * dy)));
  }
  return best;
}

export interface EventDrawOptions {
  readonly dpr: number;
  /** events selected, and the one under the pointer, by key. */
  readonly selected: ReadonlySet<string>;
  readonly hovered: string | null;
  /** how strongly each mark draws, as its route does: faded while playback runs another step. */
  alpha(mark: EventMark): number;
}

/** the chip's font, for measuring and drawing alike. */
export function eventChipFont(dpr: number): string {
  return `600 ${10.5 * dpr}px ${UI_FONT_FAMILY}`;
}

/** draws the marks: bands first, then ticks, then chips over both. */
export function drawEventMarks(ctx: CanvasRenderingContext2D, marks: readonly EventMark[], options: EventDrawOptions) {
  const { dpr } = options;
  const theme = activeTheme(), ink = eventInk(theme), text = labelInk(theme, TEXT);
  const lit = (mark: EventMark) => mark.keys.some((key) => options.selected.has(key) || key === options.hovered);
  ctx.save();
  ctx.lineCap = "round"; ctx.lineJoin = "round"; ctx.setLineDash([]);
  for (const mark of marks) {
    if (!mark.band) continue;
    ctx.globalAlpha = options.alpha(mark) * (lit(mark) ? 1 : BAND_ALPHA);
    ctx.beginPath();
    for (let i = 0; i + 1 < mark.band.length; i += 2) {
      if (i === 0) ctx.moveTo(mark.band[i], mark.band[i + 1]); else ctx.lineTo(mark.band[i], mark.band[i + 1]);
    }
    ctx.strokeStyle = lit(mark) ? SELECTED : mark.accent ?? (mark.ink ?? ink[mark.kind]); ctx.lineWidth = BAND * dpr; ctx.stroke();
  }
  for (const mark of marks) {
    ctx.globalAlpha = options.alpha(mark);
    const half = TICK / 2 * dpr;
    const x0 = mark.x - mark.nx * half, y0 = mark.y - mark.ny * half, x1 = mark.x + mark.nx * half, y1 = mark.y + mark.ny * half;
    ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1);
    ctx.strokeStyle = CASING; ctx.lineWidth = 4.5 * dpr; ctx.stroke();
    ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1);
    ctx.strokeStyle = lit(mark) ? SELECTED : (mark.ink ?? ink[mark.kind]); ctx.lineWidth = 2 * dpr; ctx.stroke();
    // a mark that is not a command keeps its icon when it has no chip, on a small plate past the tick's end.
    if (!mark.chip && mark.plate) {
      const { x: cx, y: cy, r } = mark.plate;
      ctx.beginPath(); ctx.arc(cx, cy, r, 0, Math.PI * 2);
      ctx.fillStyle = CHIP_PLATE; ctx.fill();
      ctx.strokeStyle = lit(mark) ? SELECTED : (mark.ink ?? ink[mark.kind]); ctx.lineWidth = 1 * dpr; ctx.stroke();
      drawEventIcon(ctx, mark.kind, cx, cy, ICON * 0.8 * dpr, (mark.ink ?? ink[mark.kind]), dpr);
    }
  }
  // a chip moved off its tick keeps a thin leader back to it.
  for (const mark of marks) {
    const chip = mark.chip;
    if (!chip) continue;
    const ex = Math.max(chip.x0, Math.min(chip.x1, mark.x)), ey = Math.max(chip.y0, Math.min(chip.y1, mark.y));
    if (Math.hypot(ex - mark.x, ey - mark.y) <= (TICK / 2 + LEADER_AFTER) * dpr) continue;
    ctx.globalAlpha = options.alpha(mark) * 0.8;
    ctx.beginPath(); ctx.moveTo(mark.x, mark.y); ctx.lineTo(ex, ey);
    ctx.strokeStyle = mark.accent ?? (mark.ink ?? ink[mark.kind]); ctx.lineWidth = 1 * dpr; ctx.stroke();
  }
  ctx.font = eventChipFont(dpr); ctx.textAlign = "left"; ctx.textBaseline = "middle";
  for (const mark of marks) {
    const chip = mark.chip;
    if (!chip) continue;
    ctx.globalAlpha = options.alpha(mark);
    const r = 4 * dpr;
    plate(ctx, chip, r);
    ctx.fillStyle = CHIP_PLATE; ctx.fill();
    // a drive step's own command is edged in its step's color, so two chips that read alike are told apart.
    ctx.strokeStyle = lit(mark) ? SELECTED : mark.accent ?? (mark.ink ?? ink[mark.kind]); ctx.lineWidth = (lit(mark) || mark.accent ? 1.5 : 1) * dpr;
    if (mark.dashed) ctx.setLineDash([3 * dpr, 2 * dpr]);
    ctx.stroke();
    ctx.setLineDash([]);
    const iconX = chip.x0 + (CHIP_PAD + ICON / 2) * dpr, midY = (chip.y0 + chip.y1) / 2;
    drawEventIcon(ctx, mark.kind, iconX, midY, ICON * dpr, (mark.ink ?? ink[mark.kind]), dpr);
    ctx.fillStyle = text;
    ctx.fillText(mark.label ?? "", chip.x0 + (CHIP_PAD + ICON + 4) * dpr, midY + 0.5 * dpr);
  }
  ctx.restore();
}

function plate(ctx: CanvasRenderingContext2D, { x0, y0, x1, y1 }: Box, r: number) {
  ctx.beginPath();
  ctx.moveTo(x0 + r, y0);
  ctx.arcTo(x1, y0, x1, y1, r);
  ctx.arcTo(x1, y1, x0, y1, r);
  ctx.arcTo(x0, y1, x0, y0, r);
  ctx.arcTo(x0, y0, x1, y0, r);
  ctx.closePath();
}

/**
 * each kind's icon, `size` px across, centered on (x, y): a command the
 * terminal prompt the editor's command icon draws (icons/command.svg), a hold
 * two bars, an end condition an arrow into a bar, a terrain crossing a bump
 * over a ground line, and a speed zone two chevrons.
 */
export function drawEventIcon(ctx: CanvasRenderingContext2D, kind: RouteEventKind, x: number, y: number, size: number, color: string, dpr: number) {
  const h = size / 2;
  ctx.save();
  ctx.fillStyle = color; ctx.strokeStyle = color; ctx.lineWidth = 1.4 * dpr; ctx.lineCap = "round"; ctx.lineJoin = "round";
  ctx.beginPath();
  switch (kind) {
    case "command": {
      // icons/command.svg on its 16 px grid, scaled to `size`.
      const k = size / 16, at = (u: number, v: number): [number, number] => [x + (u - 8) * k, y + (v - 8) * k];
      ctx.lineWidth = 1.2 * dpr;
      const [rx, ry] = at(1.5, 2.5);
      plate(ctx, { x0: rx, y0: ry, x1: rx + 13 * k, y1: ry + 11 * k }, 2 * k);
      ctx.moveTo(...at(4.5, 6)); ctx.lineTo(...at(6.5, 8)); ctx.lineTo(...at(4.5, 10));
      ctx.moveTo(...at(8.5, 10.5)); ctx.lineTo(...at(11.5, 10.5)); ctx.stroke();
      break;
    }
    case "hold":
      ctx.rect(x - h * 0.8, y - h, h * 0.55, 2 * h); ctx.rect(x + h * 0.25, y - h, h * 0.55, 2 * h); ctx.fill();
      break;
    case "end":
      ctx.moveTo(x - h, y); ctx.lineTo(x + h * 0.4, y);
      ctx.moveTo(x - h * 0.1, y - h * 0.5); ctx.lineTo(x + h * 0.4, y); ctx.lineTo(x - h * 0.1, y + h * 0.5);
      ctx.moveTo(x + h * 0.9, y - h); ctx.lineTo(x + h * 0.9, y + h); ctx.stroke();
      break;
    case "crossing":
      ctx.moveTo(x - h, y + h * 0.7); ctx.lineTo(x + h, y + h * 0.7);
      ctx.moveTo(x - h * 0.7, y + h * 0.7); ctx.quadraticCurveTo(x, y - h * 1.3, x + h * 0.7, y + h * 0.7); ctx.stroke();
      break;
    case "zone":
      ctx.moveTo(x - h, y - h * 0.8); ctx.lineTo(x - h * 0.1, y); ctx.lineTo(x - h, y + h * 0.8);
      ctx.moveTo(x, y - h * 0.8); ctx.lineTo(x + h * 0.9, y); ctx.lineTo(x, y + h * 0.8); ctx.stroke();
      break;
  }
  ctx.restore();
}
