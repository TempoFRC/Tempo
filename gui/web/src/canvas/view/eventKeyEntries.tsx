// the Key's entries for what happens along a route, drawn as routeEventArt.ts
// draws it on both fields: a tick across the route with its chip, a band
// beside a stretch, and each other event's icon.
import type { ReactNode } from "react";
import type { FieldKeyEntry } from "./FieldKey";
import { eventInk } from "../path/routeEventArt";
import { labelInk, type Theme } from "../../features/colors/theme";
import type { RouteEventKind } from "../path/routeEvents";

const CASING = "rgba(8,10,14,0.7)";
const PLATE = "#161616";
const TEXT = "#e2e8f0";

type Ink = Record<RouteEventKind, string>;

/** each kind's icon at (x, y), `s` px across, as drawEventIcon draws it. */
function Icon({ kind, x, y, s, inks }: { kind: RouteEventKind; x: number; y: number; s: number; inks: Ink }) {
  const h = s / 2, ink = inks[kind];
  const line = { stroke: ink, strokeWidth: 1.4, strokeLinecap: "round" as const, strokeLinejoin: "round" as const, fill: "none" };
  switch (kind) {
    // icons/command.svg on its 16 px grid.
    case "command": return <g transform={`translate(${x - h} ${y - h}) scale(${s / 16})`} {...line} strokeWidth={1.5}>
      <rect x={1.5} y={2.5} width={13} height={11} rx={2} />
      <path d="m4.5 6 2 2-2 2M8.5 10.5h3" />
    </g>;
    case "hold": return <><rect x={x - h * 0.8} y={y - h} width={h * 0.55} height={2 * h} fill={ink} />
      <rect x={x + h * 0.25} y={y - h} width={h * 0.55} height={2 * h} fill={ink} /></>;
    case "end": return <path d={`M${x - h} ${y} L${x + h * 0.4} ${y} M${x - h * 0.1} ${y - h * 0.5} L${x + h * 0.4} ${y} L${x - h * 0.1} ${y + h * 0.5} M${x + h * 0.9} ${y - h} L${x + h * 0.9} ${y + h}`} {...line} />;
    case "crossing": return <path d={`M${x - h} ${y + h * 0.7} L${x + h} ${y + h * 0.7} M${x - h * 0.7} ${y + h * 0.7} Q${x} ${y - h * 1.3} ${x + h * 0.7} ${y + h * 0.7}`} {...line} />;
    case "zone": return <path d={`M${x - h} ${y - h * 0.8} L${x - h * 0.1} ${y} L${x - h} ${y + h * 0.8} M${x} ${y - h * 0.8} L${x + h * 0.9} ${y} L${x} ${y + h * 0.8}`} {...line} />;
  }
}

/** the Key's samples in one theme: the inks of each kind, the route and the label text. */
interface Look { inks: Ink; route: string; text: string }

/** a tick across a route running left to right at y = 10, at x. */
function Tick({ x, kind, inks }: { x: number; kind: RouteEventKind; inks: Ink }) {
  return <>
    <line x1={x} y1={4} x2={x} y2={16} stroke={CASING} strokeWidth={4.5} strokeLinecap="round" />
    <line x1={x} y1={4} x2={x} y2={16} stroke={inks[kind]} strokeWidth={2} strokeLinecap="round" />
  </>;
}

/** the route the samples mark, left to right. */
function Route({ color }: { color: string }) {
  return <line x1={3} y1={10} x2={53} y2={10} stroke={color} strokeWidth={2.5} strokeLinecap="round" />;
}

/** a band 2 px wide at 60% beside the route, 6 px off its center line. */
function Band({ kind, look }: { kind: RouteEventKind; look: Look }) {
  return <><Route color={look.route} /><line x1={10} y1={4} x2={46} y2={4} stroke={look.inks[kind]} strokeOpacity={0.6} strokeWidth={2} strokeLinecap="round" /></>;
}

/** a tick with its icon on a small plate, as a mark shows without its chip. */
function IconTick({ kind, look }: { kind: RouteEventKind; look: Look }): ReactNode {
  const { inks } = look;
  return <><Route color={look.route} /><Tick x={20} kind={kind} inks={inks} />
    <circle cx={32} cy={10} r={6.5} fill={PLATE} stroke={inks[kind]} strokeWidth={1} />
    <Icon kind={kind} x={32} y={10} s={7.2} inks={inks} /></>;
}

/** a command's tick and its chip, the chip's edge in `edge`. */
function CommandChip({ look, edge = look.inks.command, width = 1 }: { look: Look; edge?: string; width?: number }) {
  const { inks } = look;
  return <><Route color={look.route} /><Tick x={8} kind="command" inks={inks} />
    <rect x={15} y={2} width={39} height={16} rx={4} fill={PLATE} stroke={edge} strokeWidth={width} />
    <Icon kind="command" x={23} y={10} s={9} inks={inks} />
    <text x={30} y={13.5} className="field-key__digit" fill={look.text}>Aim</text></>;
}

const lookOf = (theme: Theme): Look => ({ inks: eventInk(theme), route: theme.keyRoute, text: labelInk(theme, TEXT) });

/** the Key's entries for what happens along a route, in `theme`'s colours. */
export function eventKeyEntries(theme: Theme): readonly FieldKeyEntry[] {
  const look = lookOf(theme);
  return [
    { key: "command-flash", words: "Command start, running, finish",
      title: "Preview timing. Sensor and failure commands need live input.", sample: <>
      <rect x={19} y={2} width={16} height={16} rx={2} fill={theme.commandMark} fillOpacity={0.45} stroke={theme.commandMark} />
      <line x1={35} y1={4} x2={35} y2={16} stroke={theme.colors.selection} strokeWidth={2} />
    </> },
    { key: "event-point", words: "Command at a point", sample: <CommandChip look={look} /> },
    { key: "event-span", words: "Command along a stretch", sample: <Band kind="command" look={look} /> },
    { key: "event-hold", words: "Arrival hold", sample: <IconTick kind="hold" look={look} /> },
    { key: "event-end", words: "End condition", sample: <IconTick kind="end" look={look} /> },
    { key: "event-crossing", words: "Terrain crossing", sample: <IconTick kind="crossing" look={look} /> },
    { key: "event-zone", words: "Speed zone", sample: <Band kind="zone" look={look} /> },
  ];
}

/** a command a step runs itself, its chip edged in the step's color. */
export function ownCommandEntry(color: string, theme: Theme): FieldKeyEntry {
  return { key: "event-own", words: "Step's own command", sample: <CommandChip look={lookOf(theme)} edge={color} width={1.5} /> };
}
