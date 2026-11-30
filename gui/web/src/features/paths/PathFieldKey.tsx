// what the path field's line styles and marks mean, for the Key among the
// field's view controls (canvas/view/FieldKey.tsx). Each entry draws its
// sample as the path field draws it (CanvasStage.tsx and canvas/path).
import { nameIn, type NameKey } from "../../vocabulary/names";
import { useSettingsStore } from "../settings/settingsStore";
import { FieldKeyToggle, type FieldKeyEntry } from "../../canvas/view/FieldKey";
import { eventKeyEntries } from "../../canvas/view/eventKeyEntries";
import { speedColorNorm } from "../../canvas/colors";
import { useMemo } from "react";
import { useTheme } from "../colors/colorStore";
import { rgba, type Theme } from "../colors/theme";


/** a robot's footprint outline as the field draws one at a waypoint, its front edge on the right. */
function Robot({ x, color, opacity = 1 }: { x: number; color: string; opacity?: number }) {
  return <g opacity={opacity}>
    <rect x={x - 7} y={3} width={14} height={14} rx={2} fill={color} fillOpacity={0.24} stroke={color} strokeWidth={1.5} />
    <line x1={x + 7} y1={4} x2={x + 7} y2={16} stroke={color} strokeWidth={3} />
  </g>;
}

/** the path field's Key entries in `theme`'s colours, one flat list. */
export function pathKeyEntries(theme: Theme, name: (key: NameKey) => string): readonly FieldKeyEntry[] {
  const { pathStart: START, pathEnd: END, trajectory: MIDDLE, selection: START_DOT, rotation: TEAL } = theme.colors;
  const command = eventKeyEntries(theme).find((entry) => entry.key === "event-point")!;
  return [
    { key: "route", words: theme.isDefault ? "Route, slow red to fast green" : "Route, slow to fast",
      sample: <>{[0, 0.25, 0.5, 0.75].map((u, i) => <line key={u} x1={3 + i * 12.5} y1={10} x2={15.5 + i * 12.5} y2={10}
        stroke={speedColorNorm(u + 0.125, theme)} strokeWidth={3} strokeLinecap="round" />)}</> },
    { key: "waypoints", words: "Start, waypoint, end",
      sample: <><Robot x={9} color={START} /><Robot x={28} color={MIDDLE} /><Robot x={47} color={END} />
        <circle cx={9} cy={10} r={3} fill={START_DOT} /><circle cx={28} cy={10} r={3} fill={MIDDLE} /><circle cx={47} cy={10} r={3} fill={MIDDLE} /></> },
    { key: "saved-waypoint", words: "Saved waypoint",
      sample: <><circle cx={28} cy={10} r={3.5} fill={MIDDLE} /><circle cx={28} cy={10} r={6} fill="none" stroke={TEAL} strokeWidth={1.2} />
        <circle cx={28} cy={10} r={8.5} fill="none" stroke={TEAL} strokeWidth={1.2} /></> },
    { key: "heading", words: "Robot front", sample: <Robot x={28} color={MIDDLE} /> },
    { key: "rotation", words: "Rotation target",
      sample: <><Robot x={24} color="#9aa3b2" opacity={0.55} /><line x1={24} y1={10} x2={40} y2={3} stroke={TEAL} strokeWidth={2.5} strokeLinecap="round" /></> },
    { key: "avoid", words: "Avoid region",
      sample: <rect x={14} y={3} width={28} height={14} fill={rgba(theme.avoid, 0.09)} stroke={rgba(theme.avoid, 0.9)} strokeWidth={1.5} strokeDasharray="3 3" /> },
    { key: "keep-in", words: `${name("zone.keepIn")} region`,
      sample: <rect x={14} y={3} width={28} height={14} fill={rgba(START_DOT, 0.035)} stroke={rgba(START_DOT, 0.8)} strokeWidth={1.5} strokeDasharray="6 4" /> },
    { key: "commands", words: "Commands", sample: command.sample },
  ];
}

/** the path field's Key: what its lines and marks mean, then where the coordinates are. */
export function PathFieldKey() {
  const theme = useTheme();
  const simple = useSettingsStore((s) => s.simpleNames);
  const entries = useMemo(() => pathKeyEntries(theme, (key) => nameIn(key, simple)), [theme, simple]);
  return <FieldKeyToggle entries={entries} hint={PATH_KEY_HINT} />;
}

/** the line under the path field's Key. */
export const PATH_KEY_HINT = "Hold Ctrl over the field for coordinates.";
