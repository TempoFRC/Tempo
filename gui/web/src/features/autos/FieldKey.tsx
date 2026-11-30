// what the auto field's line styles and marks mean, for the Key among the
// field's view controls (canvas/view/FieldKey.tsx). Each entry draws its
// sample as the field draws it (AutoCanvas.tsx).
import { nameIn, type NameKey } from "../../vocabulary/names";
import { useSettingsStore } from "../settings/settingsStore";
import { useMemo } from "react";
import { SvgIcon } from "../../components/Icon";
import { PLATE_EDGE, PLATE_FILL, inkOn } from "../../canvas/stepMarkerArt";
import { FieldKeyToggle, type FieldKeyEntry, type FieldKeySection } from "../../canvas/view/FieldKey";
import { eventKeyEntries, ownCommandEntry } from "../../canvas/view/eventKeyEntries";
import { useFieldViewHint } from "../../canvas/view/FieldViewControls";
import { useTheme } from "../colors/colorStore";
import type { Theme } from "../colors/theme";

const CASING = "rgba(8,10,14,0.55)";

/** a robot outline as the field draws one at a waypoint: its footprint in `color` over a faint fill. */
function Robot({ x, color, fill = 0.24 }: { x: number; color: string; fill?: number }) {
  return <g>
    <rect x={x - 8} y={2} width={16} height={16} rx={2} fill={color} fillOpacity={fill} stroke={color} strokeWidth={1.5} />
    <line x1={x + 4} y1={5} x2={x + 4} y2={15} stroke={color} strokeWidth={1.5} />
  </g>;
}

/** a marker plate holding one icon per step, in each step's color, as the field draws steps that do not drive. */
function Plate({ x, icons }: { x: number; icons: readonly { name: "command" | "wait" | "auto"; color: string }[] }) {
  const width = icons.length * 16 + 2;
  const left = x - width / 2;
  return <>
    <rect x={left} y={1} width={width} height={18} rx={4} fill={PLATE_FILL} stroke={PLATE_EDGE} strokeWidth={1} />
    {icons.map((icon, i) => <g key={i} data-icon={icon.name} transform={`translate(${left + 2 + i * 16} 3) scale(0.875)`} style={{ color: icon.color }}>
      <SvgIcon name={icon.name} size={16} />
    </g>)}
  </>;
}

/** a drive's step number in a dot of the step's color, as a hovered or selected route shows it. */
function NumberDot({ x, text, color }: { x: number; text: string; color: string }) {
  return <>
    <circle cx={x} cy={10} r={8} fill={color} stroke="rgba(8,10,14,0.85)" strokeWidth={1.2} />
    <text x={x} y={13.5} textAnchor="middle" className="field-key__digit" fill={inkOn(color)}>{text}</text>
  </>;
}

/** the auto field's Key sections in `theme`'s colours, a route drawn in its second route colour. */
function sections(theme: Theme, name: (key: NameKey) => string): readonly FieldKeySection[] {
  const ROUTE = theme.steps[1], START = theme.steps[0];
  const line = (color = ROUTE) => <line x1={3} y1={10} x2={53} y2={10} stroke={color} strokeWidth={3} strokeLinecap="round" />;

  const ROUTES: readonly FieldKeyEntry[] = [
    { key: "route", words: "Drive route", sample: line() },
    { key: "route-number", words: "Step number, on hover or selection", sample: <>{line()}<NumberDot x={28} text="2" color={ROUTE} /></> },
    { key: "waypoint", words: "Waypoint",
      sample: <>{line()}<circle cx={28} cy={10} r={3.5} fill={ROUTE} stroke={CASING} strokeWidth={1} /></> },
    { key: "waypoint-robot", words: "Robot at a waypoint",
      sample: <>{line()}<Robot x={28} color={ROUTE} /><circle cx={28} cy={10} r={3.5} fill={ROUTE} stroke={CASING} strokeWidth={1} /></> },
    { key: "connect", words: "Drive to path start",
      sample: <>
        <line x1={3} y1={10} x2={47} y2={10} stroke={CASING} strokeWidth={5} strokeDasharray="7 6" />
        <line x1={3} y1={10} x2={47} y2={10} stroke={ROUTE} strokeWidth={2.5} strokeDasharray="7 6" />
        <path d="M53 10 L45 6 L45 14 Z" fill={ROUTE} />
      </> },
    { key: "no-side", words: `${name("check.step")}'s ${name("check.no")} side`,
      sample: <line x1={3} y1={10} x2={53} y2={10} stroke={ROUTE} strokeOpacity={0.55} strokeWidth={3} strokeDasharray="1.5 5" strokeLinecap="round" /> },
    { key: "hover", words: "Step under the pointer",
      sample: <>
        <line x1={3} y1={10} x2={53} y2={10} stroke={ROUTE} strokeWidth={8} strokeLinecap="round" />
        <line x1={3} y1={10} x2={53} y2={10} stroke={CASING} strokeWidth={5} strokeLinecap="round" />
        <line x1={3} y1={10} x2={53} y2={10} stroke={ROUTE} strokeWidth={3} strokeLinecap="round" />
      </> },
  ];

  const MARKERS: readonly FieldKeyEntry[] = [
    { key: "start", words: "Auto start",
      sample: <>
        <line x1={24} y1={19} x2={24} y2={2} stroke={CASING} strokeWidth={3.5} strokeLinecap="round" />
        <line x1={24} y1={19} x2={24} y2={2} stroke={START} strokeWidth={1.5} strokeLinecap="round" />
        <path d="M24 2 H35 L32 6 L35 10 H24 Z" fill={START} stroke={CASING} strokeWidth={1} />
      </> },
    { key: "playback", words: "Robot at the playhead", sample: <Robot x={28} color={theme.colors.selection} fill={0.14} /> },
    { key: "marker", words: "Command or auto", sample: <Plate x={28} icons={[{ name: "command", color: theme.commandMark }]} /> },
    { key: "wait", words: "Wait", sample: <Plate x={28} icons={[{ name: "wait", color: theme.stepNeutral }]} /> },
    { key: "stack", words: "Steps at one place, in order",
      sample: <Plate x={28} icons={[{ name: "command", color: theme.commandMark }, { name: "wait", color: theme.stepNeutral }]} /> },
  ];

  const TIMELINE: readonly FieldKeyEntry[] = [
    { key: "hatch", words: "Drive to start, or cut short",
      sample: <>
        <defs>
          <pattern id="field-key-hatch" width="5" height="5" patternUnits="userSpaceOnUse" patternTransform="rotate(-45)">
            <line x1="0" y1="0" x2="0" y2="5" stroke={ROUTE} strokeWidth="2.5" />
          </pattern>
        </defs>
        <rect x={3} y={3} width={50} height={14} rx={3} fill="url(#field-key-hatch)" />
      </> },
  ];

  // the game pack's terrain, as fieldRender.ts draws it: a dashed outline over a faint wash.
  const FIELD: readonly FieldKeyEntry[] = [
    { key: "terrain", words: "Terrain",
      sample: <rect x={10} y={3} width={36} height={14} fill={theme.colors.robot} fillOpacity={0.08}
        stroke={theme.colors.robot} strokeWidth={1.5} strokeDasharray="5 4" /> },
  ];

  return [
    { heading: "Routes", entries: ROUTES },
    { heading: "Markers", entries: MARKERS },
    { heading: "Commands", entries: [...eventKeyEntries(theme), ownCommandEntry(ROUTE, theme)] },
    { heading: "Timeline", entries: TIMELINE },
    { heading: "Field", entries: FIELD },
  ];
}

/** the auto field's Key: routes, markers, what happens along a route, the timeline's hatch and the pack's terrain, then how the view moves. */
export function FieldKey() {
  const theme = useTheme();
  const simple = useSettingsStore((s) => s.simpleNames);
  const shown = useMemo(() => sections(theme, (key) => nameIn(key, simple)), [theme, simple]);
  return <FieldKeyToggle sections={shown} hint={useFieldViewHint("route")} />;
}
