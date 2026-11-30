// a small field and chrome drawn in a theme's colours: a route coloured by
// speed with its waypoints and a rotation target, a command along it, an
// obstacle and a region on the alliance halves, three auto steps with one
// selected, and a button with text and a border.
import { useId } from "react";
import { speedColorNorm } from "../../canvas/colors";
import { labelInk, resolveTheme, rgba, withAlpha, type Theme } from "./theme";
import type { ThemeColors } from "./palette";

const CASING = "rgba(8,10,14,0.55)";

export function ThemePreview({ colors, label = "Preview" }: { colors: ThemeColors; label?: string }) {
  const theme: Theme = resolveTheme(colors);
  const c = theme.colors;
  const id = useId();
  const route = [[34, 120], [74, 96], [112, 100], [150, 74], [196, 62]] as const;
  const robot = (x: number, y: number, stroke: string, fill = 0.24) => <g>
    <rect x={x - 9} y={y - 9} width={18} height={18} rx={2} fill={rgba(stroke, fill)} stroke={stroke} strokeWidth={1.6} />
    <line x1={x + 9} y1={y - 8} x2={x + 9} y2={y + 8} stroke={stroke} strokeWidth={3} />
  </g>;
  return (
    <figure className="theme-preview" aria-label={label} role="img">
      <svg viewBox="0 0 240 200" width="100%" aria-hidden="true">
        <defs>
          <clipPath id={`${id}-field`}><rect x={6} y={6} width={228} height={138} rx={6} /></clipPath>
        </defs>
        <rect x={0} y={0} width={240} height={200} rx={8} fill="#0b0b0b" />
        <rect x={6} y={6} width={228} height={138} rx={6} fill="#111214" />
        <g clipPath={`url(#${id}-field)`}>
          <rect x={6} y={6} width={114} height={138} fill={withAlpha(c.allianceBlue, "16")} />
          <rect x={120} y={6} width={114} height={138} fill={withAlpha(c.allianceRed, "16")} />
          <line x1={120} y1={6} x2={120} y2={144} stroke="#ffffff26" strokeWidth={1.2} />
          <rect x={88} y={22} width={24} height={30} fill={rgba(c.allianceBlue, 0.18)} stroke={rgba(c.allianceBlue, 0.85)} strokeWidth={1.4} />
          <rect x={170} y={104} width={26} height={28} fill={rgba(c.allianceRed, 0.18)} stroke={rgba(c.allianceRed, 0.85)} strokeWidth={1.4} />
          <rect x={132} y={16} width={40} height={26} fill={rgba(c.trajectory, 0.05)} stroke={rgba(c.trajectory, 0.22)} />
          <rect x={20} y={20} width={40} height={30} fill={rgba(c.robot, 0.08)} stroke={c.robot} strokeWidth={1.4} strokeDasharray="5 4" />
          <rect x={196} y={16} width={30} height={30} fill={rgba(theme.avoid, 0.09)} stroke={rgba(theme.avoid, 0.9)} strokeWidth={1.4} strokeDasharray="3 3" />
          {route.slice(1).map(([x, y], i) => <line key={i} x1={route[i][0]} y1={route[i][1]} x2={x} y2={y}
            stroke={speedColorNorm((i + 0.5) / (route.length - 1), theme)} strokeWidth={3.5} strokeLinecap="round" />)}
          {robot(route[0][0], route[0][1], c.pathStart, 0.28)}
          {robot(route[2][0], route[2][1], c.trajectory)}
          {robot(route[4][0], route[4][1], c.pathEnd, 0.28)}
          <circle cx={route[0][0]} cy={route[0][1]} r={3.5} fill={c.selection} />
          <circle cx={route[2][0]} cy={route[2][1]} r={3.5} fill={c.trajectory} />
          <circle cx={route[2][0]} cy={route[2][1]} r={7} fill="none" stroke="#efefef" strokeWidth={1.6} />
          <circle cx={route[4][0]} cy={route[4][1]} r={3.5} fill={c.trajectory} />
          <line x1={150} y1={74} x2={164} y2={94} stroke={c.rotation} strokeWidth={2.5} strokeLinecap="round" />
          <line x1={92} y1={92} x2={96} y2={104} stroke={CASING} strokeWidth={4.5} strokeLinecap="round" />
          <line x1={92} y1={92} x2={96} y2={104} stroke={theme.commandMark} strokeWidth={2} strokeLinecap="round" />
          <rect x={60} y={108} width={30} height={13} rx={3.5} fill="#161616" stroke={theme.commandMark} strokeWidth={1} />
          <text x={75} y={117.5} textAnchor="middle" fontSize={8} fill={labelInk(theme, "#e2e8f0")}>Aim</text>
        </g>
        {theme.steps.slice(0, 3).map((color, i) => <g key={i}>
          <rect x={8 + i * 58} y={156} width={52} height={14} rx={3} fill={color}
            stroke={i === 1 ? "#efefef" : "none"} strokeWidth={1.5} />
          <text x={16 + i * 58} y={166} fontSize={8.5} fontWeight={700} fill={theme.onAccent}>{i + 1}</text>
        </g>)}
        <rect x={182} y={156} width={50} height={14} rx={3} fill={theme.stepNeutral} />
        <text x={190} y={166} fontSize={8.5} fontWeight={700} fill={theme.onAccent}>4</text>
        <rect x={8} y={178} width={48} height={16} rx={4} fill={c.selection} />
        <text x={32} y={189} textAnchor="middle" fontSize={8.5} fontWeight={600} fill={theme.onAccent}>Export</text>
        <text x={66} y={189} fontSize={8.5} fill={c.text}>Depot Run</text>
        <text x={116} y={189} fontSize={8.5} fill={c.mutedText}>3 waypoints</text>
        <line x1={170} y1={186} x2={232} y2={186} stroke={c.line} strokeWidth={1.5} />
        <circle cx={182} cy={186} r={3} fill={c.success} />
        <circle cx={194} cy={186} r={3} fill={c.obstacle} />
      </svg>
    </figure>
  );
}
