// the path's timeline under the field. The first row holds the transport, the
// clock and the readouts, then the time left, the plan's length, Loop and the
// playback speed.
// The second row has one bar per leg, as wide as its share of the plan's time
// and named for the waypoint it ends at, under a playhead. Clicking a bar
// selects its waypoint; dragging along the row or the playhead seeks. Until a
// plan lands the bars share the width evenly and the readouts stay blank.
import { useMemo, useRef, useState, type CSSProperties, type KeyboardEvent, type PointerEvent } from "react";
import { useEditorStore } from "./pathEditorStore";
import { interpAtTime } from "../../canvas/path/trajectory";
import { legBarsFor } from "./legBars";
import { waypointLabel } from "./pathFormat";
import { fmtSeconds } from "../autos/labels";
import { formatNumber } from "../../units/measurements";
import { PlaybackClock, PlaybackOptions, PlaybackPoseStats, PlaybackRemaining, PlaybackTransport } from "../../components/playback/PlaybackControls";
import { usePoseStore } from "../poses/poseStore";
import { useSteadyWaypoints } from "./useSteadyWaypoints";
import "./timeline.css";

/** the gap between two leg bars, CSS px. */
const GAP = 2;
/** a drag shorter than this along the row is a click on its bar, CSS px. */
const DRAG_PX = 3;
/** a keypress on the playhead moves it this far, and ten times as far with Shift, s. */
const KEY_STEP_S = 0.1;

export function PlaybackBar({ enabled = true, onAction }: {
  enabled?: boolean;
  onAction?: (kind: "play" | "pause" | "seek") => void;
} = {}) {
  const plan = useEditorStore((s) => s.plan);
  const cursorT = useEditorStore((s) => s.cursorT);
  const playing = useEditorStore((s) => s.playing);
  const waypoints = useSteadyWaypoints();
  const selected = useEditorStore((s) => s.selected);
  const multi = useEditorStore((s) => s.multi);
  const hover = useEditorStore((s) => s.hover);
  const poses = usePoseStore((s) => s.poses);
  const store = useEditorStore.getState();

  const duration = plan?.duration ?? 0;
  const has = enabled && !!plan && plan.count > 1;
  const pose = has ? interpAtTime(plan!, cursorT) : { x: 0, y: 0, speed: 0 };
  const bars = useMemo(() => legBarsFor(has ? plan : null, waypoints), [plan, has, waypoints]);
  const total = bars.length ? bars[bars.length - 1].endS : 0;
  const t = has ? Math.min(Math.max(cursorT, 0), duration) : 0;

  const seek = (s: number) => {
    store.setPlaying(false);
    store.setCursorT(Math.min(duration, Math.max(0, s)));
    onAction?.("seek");
  };
  const row = useRef<HTMLDivElement>(null);
  const drag = useRef<{ pointer: number; x: number; scrubbing: boolean } | null>(null);
  const suppressClick = useRef(false);
  const [scrubbing, setScrubbing] = useState(false);
  // a point along the row as a time: the bars share the row's width less their gaps.
  const timeAt = (clientX: number) => {
    const r = row.current?.getBoundingClientRect();
    if (!r || r.width <= 0 || duration <= 0) return 0;
    const share = Math.min(1, Math.max(0, (clientX - r.left) / r.width));
    return share * duration;
  };
  const startScrub = (e: PointerEvent<HTMLElement>, now: boolean) => {
    if (!has || duration <= 0 || e.button !== 0) return;
    drag.current = { pointer: e.pointerId, x: e.clientX, scrubbing: now };
    // the row captures the pointer only once a drag scrubs: a capture from the
    // press would send a plain click to the row instead of the bar under it.
    if (now) { row.current?.setPointerCapture?.(e.pointerId); setScrubbing(true); seek(timeAt(e.clientX)); return; }
    // without a capture, a release outside the row never reaches it; the window still sees it.
    const pointer = e.pointerId;
    const release = (event: globalThis.PointerEvent) => {
      if (event.pointerId !== pointer) return;
      window.removeEventListener("pointerup", release);
      window.removeEventListener("pointercancel", release);
      const pending = drag.current;
      if (pending && pending.pointer === pointer && !pending.scrubbing) drag.current = null;
    };
    window.addEventListener("pointerup", release);
    window.addEventListener("pointercancel", release);
  };
  const onMove = (e: PointerEvent<HTMLDivElement>) => {
    const d = drag.current;
    if (!d || d.pointer !== e.pointerId) return;
    if (!d.scrubbing && Math.abs(e.clientX - d.x) < DRAG_PX) return;
    if (!d.scrubbing) { d.scrubbing = true; setScrubbing(true); row.current?.setPointerCapture?.(e.pointerId); }
    seek(timeAt(e.clientX));
  };
  const onUp = () => {
    if (drag.current?.scrubbing) suppressClick.current = true;
    drag.current = null;
    setScrubbing(false);
  };
  const onKey = (e: KeyboardEvent<HTMLDivElement>) => {
    if (!has || duration <= 0) return;
    const step = e.shiftKey ? KEY_STEP_S * 10 : KEY_STEP_S;
    const to = e.key === "ArrowLeft" || e.key === "ArrowDown" ? t - step
      : e.key === "ArrowRight" || e.key === "ArrowUp" ? t + step
      : e.key === "PageDown" ? t - 1 : e.key === "PageUp" ? t + 1
      : e.key === "Home" ? 0 : e.key === "End" ? duration : null;
    if (to == null) return;
    e.preventDefault(); seek(to);
  };
  // the playhead sits over the bar it is in, so the gaps before that bar count.
  const at = has && duration > 0 ? Math.max(0, bars.findIndex((b) => t <= b.endS)) : 0;
  const share = has && duration > 0 ? t / duration : 0;
  const playheadLeft = `calc((100% - ${GAP * Math.max(bars.length - 1, 0)}px) * ${share} + ${GAP * at}px)`;
  // the step buttons stop at the start and at each waypoint's arrival.
  const marks = useMemo(() => has ? [0, ...bars.map((bar) => bar.endS)] : [], [has, bars]);

  return (
    <section className="path-timeline" aria-label="Timeline" data-testid="path-timeline">
      <div className="path-timeline__bar">
        <PlaybackTransport has={has} playing={playing} t={t} marks={marks} onSeek={seek}
          onToggle={() => { if (cursorT >= duration) store.setCursorT(0); store.setPlaying(!playing); onAction?.(playing ? "pause" : "play"); }}
          playLabel="play" pauseLabel="pause" playTitle="Play" pauseTitle="Pause playback" />
        <PlaybackClock has={has} t={t} total={duration} />
        <span className="path-timeline__stats" data-testid="playback-stats">
          {has && <PlaybackPoseStats pose={pose} />}
        </span>
        <span className="path-timeline__spacer" />
        {has && <PlaybackRemaining t={t} total={duration} />}
        <PlaybackOptions kind="path" disabled={!has} />
      </div>
      <div ref={row} className="path-timeline__legs" data-testid="playback-track" data-scrubbing={scrubbing || undefined}
        onPointerDown={(e) => startScrub(e, !(e.target as Element).closest("[data-bar]"))}
        onPointerMove={onMove} onPointerUp={onUp} onPointerCancel={onUp} onLostPointerCapture={onUp}>
        {bars.length > 0 && <div role="listbox" aria-label="Waypoints" data-testid="leg-bars" data-skeleton={has ? undefined : "true"}
          className="path-timeline__list">
          {bars.map((b) => {
            const span = Math.max(b.endS - b.startS, 0);
            const on = selected === b.index || multi.includes(b.index);
            const hot = hover?.kind === "wp" && hover.index === b.index;
            const poseId = waypoints[b.index]?.poseId;
            const name = (poseId ? poses[poseId]?.name : undefined) ?? waypointLabel(b.index);
            const seconds = has ? fmtSeconds(span) : "";
            return (
              <button key={b.index} type="button" role="option" aria-selected={on ? "true" : "false"} data-bar="leg"
                title={seconds ? `${name} · ${seconds}` : name} data-testid={`leg-bar-${b.index}`}
                className="path-timeline__leg" data-hot={hot || undefined}
                onClick={() => {
                  if (suppressClick.current) { suppressClick.current = false; return; }
                  store.select(b.index);
                }}
                onMouseEnter={() => store.setHover({ kind: "wp", index: b.index })} onMouseLeave={() => store.setHover(null)}
                style={{ "--start": total > 0 ? b.startS / total : 0, "--span": total > 0 ? span / total : 0,
                  flexGrow: total > 0 && span > 0 ? span : 1 } as CSSProperties}>
                <span className="path-timeline__leg-name">{name}</span>
                {seconds && <span className="path-timeline__mono path-timeline__leg-time">{seconds}</span>}
              </button>
            );
          })}
        </div>}
        {has && duration > 0 && <div className="path-timeline__playhead" role="slider" tabIndex={0} aria-label="playback position"
          aria-valuemin={0} aria-valuemax={Number(formatNumber(duration, 1))} aria-valuenow={Number(formatNumber(t, 1))}
          aria-valuetext={`${formatNumber(t, 1)} s`} style={{ left: playheadLeft }}
          onPointerDown={(e) => { e.stopPropagation(); startScrub(e, true); }} onKeyDown={onKey} />}
      </div>
    </section>
  );
}
