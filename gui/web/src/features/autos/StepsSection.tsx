// the Steps section under the field: a head with the section's toggle, Add
// step, Arrange and Fit, the step canvas (StepCanvas.tsx) at a height of its
// own, the playback row and the step bar. The canvas is as tall as its steps
// need, up to a share of the window past which it scrolls. A drag on the
// section's top edge sets a height for the open auto; another auto, or the
// same one opened again, sizes to its steps. A collapsed section leaves the
// field, the playback row and the bar.
import { useCallback, useEffect, useLayoutEffect, useMemo, useRef, useState, type CSSProperties, type KeyboardEvent as ReactKeyboardEvent, type PointerEvent } from "react";
import { useAutoEditorStore } from "./autoEditorStore";
import { fmtSeconds } from "./labels";
import { useNames } from "../../vocabulary/names";
import { findNode, sideSteps, type CheckLane, type CheckNode, type SetlistNode } from "./tree";
import { useStepStyles } from "./stepDescribe";
import { useAutoSchedule } from "./useAutoSchedule";
import { stepSeconds, useStepName } from "./stepNames";
import { AddStepMenu, insertPlace } from "./AddStepMenu";
import { StepCanvas, useBranches } from "./StepCanvas";
import { readPreference, writePreference } from "../../workspace/preferences";
import { useAutoPlayback } from "./useAutoPlayback";
import { ariaShortcuts, useChords } from "../keybinds/keybindStore";
import { formatNumber } from "../../units/measurements";
import { Icon } from "../../components/Icon";
import type { LaneSchedule } from "./timelineLanes";
import { PlaybackClock, PlaybackOptions, PlaybackPoseStats, PlaybackRemaining, PlaybackTransport } from "../../components/playback/PlaybackControls";
import { autoWaypointTimes } from "./playbackTimeline";
import "../paths/timeline.css";
import "./stepsSection.css";

/** a drag shorter than this along the bar is a click on its segment, CSS px. */
const DRAG_PX = 3;
/** a Check's segment in the step bar, CSS px. */
const CHECK_SEGMENT_PX = 150;

const OPEN_KEY = "tempo-auto-steps:open";
/**
 * the canvas's height limits, CSS px: at least MIN_HEIGHT, which holds the
 * Start node alone with its padding, and at most MAX_SHARE of the window so
 * the field keeps its room.
 */
const MIN_HEIGHT = 80, MAX_SHARE = 0.55;

const windowHeight = () => typeof window === "undefined" ? 1000 : window.innerHeight;
function clampHeight(value: number): number {
  return Math.round(Math.max(MIN_HEIGHT, Math.min(windowHeight() * MAX_SHARE, value)));
}

function storedOpen(): boolean {
  try { return readPreference(OPEN_KEY) !== "false"; } catch { return true; }
}

export function StepsSection({ blocked }: { blocked: boolean }) {
  const root = useAutoEditorStore((s) => s.auto?.root);
  const selectedId = useAutoEditorStore((s) => s.selectedNodeId);
  const codeInvalid = useAutoEditorStore((s) => s.codeInvalid);
  const pinned = useAutoEditorStore((s) => s.auto?.stepLayout != null);
  const styles = useStepStyles();
  const [adding, setAdding] = useState(false);
  const [fit, setFit] = useState(false);
  const [open, setOpenState] = useState(storedOpen);
  const autoId = useAutoEditorStore((s) => s.auto?.id);
  // the height a drag set, or null while the canvas sizes to its steps.
  const [chosen, setChosen] = useState<number | null>(null);
  useEffect(() => { setChosen(null); }, [autoId]);
  const [content, setContent] = useState<number | null>(null);
  const height = chosen ?? clampHeight(content ?? MIN_HEIGHT);
  const opener = useRef<HTMLButtonElement>(null);
  const close = useCallback((refocus: boolean) => {
    setAdding(false);
    if (refocus) opener.current?.focus();
  }, []);
  const setOpen = (next: boolean) => {
    setOpenState(next);
    try { writePreference(OPEN_KEY, String(next)); } catch { /* storage may be unavailable */ }
  };
  const setHeight = (next: number) => setChosen(clampHeight(next));
  const place = root ? insertPlace(root, selectedId, (id) => styles?.byId.get(id)?.number) : "at the end of the auto";
  return (
    <section className="auto-steps" aria-label="Steps" data-testid="auto-steps" data-open={open || undefined}>
      {open && <HeightHandle height={height} onHeight={setHeight} onCommit={setHeight} />}
      {adding && !codeInvalid && <AddStepMenu place={place} opener={opener} onClose={close} />}
      <div className="auto-steps__head">
        <button type="button" className="auto-steps__toggle" aria-expanded={open} aria-controls="auto-step-canvas"
          title={open ? "Hide the steps" : "Show the steps"} onClick={() => setOpen(!open)}>
          <Icon name={open ? "chevron-down" : "chevron-right"} size={14} /><span className="auto-steps__title">Steps</span>
        </button>
        <span className="auto-steps__spacer" />
        <button ref={opener} type="button" className="auto-steps__icon" aria-label="Add step" title="Add step" aria-expanded={adding}
          aria-haspopup="menu" disabled={codeInvalid} data-tutorial="add-step" onClick={() => setAdding((on) => !on)}><Icon name="plus" /></button>
        {open && <>
          <button type="button" className="auto-steps__icon" aria-label="Arrange steps" title="Arrange: put every step back in its row"
            disabled={codeInvalid || !pinned} onClick={() => useAutoEditorStore.getState().setStepLayout(undefined)}><Icon name="grid" /></button>
          <button type="button" className="auto-steps__icon" aria-label="Fit steps" title="Fit" aria-pressed={fit}
            onClick={() => setFit((on) => !on)}><Icon name="fit" /></button>
        </>}
      </div>
      {open && <div id="auto-step-canvas" className="auto-steps__body" style={{ height }}>
        <StepCanvas fit={fit} onAdd={() => setAdding(true)} onContentHeight={setContent} />
      </div>}
      <StepTimeline blocked={blocked} />
    </section>
  );
}

/** the section's top edge: dragging it up makes the canvas taller; arrow keys do the same in steps. */
function HeightHandle({ height, onHeight, onCommit }: { height: number; onHeight: (height: number) => void; onCommit: (height: number) => void }) {
  const drag = useRef<{ pointer: number; y: number; height: number; last: number } | null>(null);
  return <div className="auto-steps__handle" role="separator" aria-orientation="horizontal" aria-label="Steps height" tabIndex={0}
    aria-valuemin={MIN_HEIGHT} aria-valuemax={Math.round(windowHeight() * MAX_SHARE)} aria-valuenow={height}
    onPointerDown={(event) => {
      if (event.button !== 0) return;
      event.currentTarget.setPointerCapture?.(event.pointerId);
      drag.current = { pointer: event.pointerId, y: event.clientY, height, last: height };
    }}
    onPointerMove={(event) => {
      const current = drag.current;
      if (!current || current.pointer !== event.pointerId) return;
      current.last = clampHeight(current.height + current.y - event.clientY);
      onHeight(current.last);
    }}
    onPointerUp={(event) => {
      const current = drag.current;
      if (!current || current.pointer !== event.pointerId) return;
      drag.current = null;
      onCommit(current.last);
    }}
    onKeyDown={(event: ReactKeyboardEvent<HTMLDivElement>) => {
      const by = event.shiftKey ? 80 : 20;
      const next = event.key === "ArrowUp" ? height + by : event.key === "ArrowDown" ? height - by : null;
      if (next == null) return;
      event.preventDefault();
      onCommit(next);
    }} />;
}

/** a column of the step bar: one step on the previewed path, any step running beside it under it, or a Check. */
type Column =
  | { kind: "step"; id: string; node: SetlistNode; startS: number; endS: number; seconds: number | null;
      lane: { id: string; node: SetlistNode; untilStopped: boolean; seconds: number | null }[] }
  | { kind: "check"; id: string; node: CheckNode; startS: number; endS: number };

/** the steps the previewed path runs, in order, with the steps that run alongside a group's leader. */
function barColumns(root: SetlistNode, schedule: LaneSchedule, branch: (id: string) => CheckLane): Column[] {
  const columns: Column[] = [];
  const times = (node: SetlistNode): { startS: number; endS: number } => {
    const bar = schedule.bars.find((candidate) => candidate.nodeId === node.id && !candidate.alternative);
    if (bar) return { startS: bar.startS, endS: bar.endS };
    const group = schedule.groups.find((candidate) => candidate.nodeId === node.id);
    return group ? { startS: group.startS, endS: group.endS } : { startS: columns.at(-1)?.endS ?? 0, endS: columns.at(-1)?.endS ?? 0 };
  };
  const step = (node: SetlistNode, lane: Extract<Column, { kind: "step" }>["lane"] = []) => {
    const at = times(node);
    columns.push({ kind: "step", id: node.id, node, ...at, seconds: stepSeconds(node, schedule), lane });
  };
  const visit = (node: SetlistNode) => {
    if (node.kind === "check") {
      const at = times(node);
      columns.push({ kind: "check", id: node.id, node, startS: at.startS, endS: at.startS });
      sideSteps(node[branch(node.id)]).forEach(visit);
      return;
    }
    if (node.kind === "group" && node.type === "sequence") { node.children.forEach(visit); return; }
    if (node.kind === "group") {
      const [leader, ...rest] = node.children;
      if (!leader) return;
      const lane = rest.map((member) => ({ id: member.id, node: member, untilStopped: node.type === "deadline",
        seconds: stepSeconds(member, schedule) }));
      // the column spans the whole group, so every moment of it has a place on the bar.
      const at = times(node);
      const own = leader.kind === "group" || leader.kind === "check";
      columns.push({ kind: "step", id: own ? node.id : leader.id, node: own ? node : leader, ...at,
        seconds: own ? at.endS - at.startS : stepSeconds(leader, schedule), lane });
      return;
    }
    step(node);
  };
  if (root.kind === "group" && root.type === "sequence") root.children.forEach(visit);
  else visit(root);
  return columns;
}

/** the playback row and the step bar under it. */
function StepTimeline({ blocked }: { blocked: boolean }) {
  const root = useAutoEditorStore((s) => s.auto?.root);
  const timeline = useAutoEditorStore((s) => s.timeline);
  const cursorS = useAutoEditorStore((s) => s.cursorS);
  const playing = useAutoEditorStore((s) => s.playing);
  const selectedId = useAutoEditorStore((s) => s.selectedNodeId);
  const hoverId = useAutoEditorStore((s) => s.hoverNodeId);
  const length = useAutoSchedule();
  const styles = useStepStyles();
  const branch = useBranches();
  const stepName = useStepName();
  const vocab = useNames();
  const store = useAutoEditorStore.getState();
  const total = length?.totalS ?? 0;
  const toggle = useAutoPlayback(total, blocked);
  const playbackKeys = ariaShortcuts(useChords("autos.playback"));
  const [scrubbing, setScrubbing] = useState(false);
  const row = useRef<HTMLDivElement>(null);
  const drag = useRef<{ pointer: number; x: number; scrubbing: boolean } | null>(null);
  const suppressClick = useRef(false);
  // where the playhead stood when the selection last changed; once it moves, the Step readout follows the playhead.
  const anchor = useRef({ id: selectedId, cursorS });
  if (anchor.current.id !== selectedId) anchor.current = { id: selectedId, cursorS };
  const columns = useMemo(() => root && length ? barColumns(root, length.schedule, branch) : [], [root, length, branch]);
  const playhead = useRef<HTMLDivElement>(null);
  // the playhead stands over the column that runs at the cursor, at the cursor's share of its time.
  const activeId = useRef<string | null>(null);
  const place = useCallback(() => {
    const line = playhead.current, bar = row.current;
    const cell = activeId.current ? bar?.querySelector<HTMLElement>(`[data-column="${CSS.escape(activeId.current)}"]`) : null;
    if (!line || !cell) return;
    const start = Number(cell.dataset.start), end = Number(cell.dataset.end);
    const now = useAutoEditorStore.getState().cursorS;
    const share = end > start ? Math.min(1, Math.max(0, (now - start) / (end - start))) : 0;
    line.style.left = `${cell.offsetLeft + share * cell.offsetWidth}px`;
  }, []);
  useLayoutEffect(place);
  useEffect(() => {
    const bar = row.current;
    if (!bar || typeof ResizeObserver === "undefined") return;
    const observer = new ResizeObserver(place);
    observer.observe(bar);
    return () => observer.disconnect();
  }, [place, root]);

  if (!root) return null;
  const has = total > 0 || timeline.commands.length > 0;
  const t = has ? Math.min(Math.max(cursorS, 0), total) : 0;
  // before the first drive the robot stands where that drive starts.
  const firstMove = [...timeline.drives, ...timeline.connectors.filter((c) => c.plan != null)].sort((a, b) => a.startS - b.startS)[0];
  const waiting = firstMove ? timeline.poseAt(firstMove.startS) : null;
  const pose = has ? timeline.poseAt(t) ?? (waiting && { ...waiting, speed: 0 }) : null;
  const active = columns.find((column) => column.kind === "step" && t >= column.startS && t < column.endS)
    ?? [...columns].reverse().find((column) => column.kind === "step" && column.startS <= t);
  activeId.current = active?.id ?? null;
  const selectedNode = selectedId ? findNode(root, selectedId) : null;
  const showSelected = selectedNode != null && selectedNode.id !== root.id && !playing && !scrubbing && anchor.current.cursorS === cursorS;
  const shown = showSelected ? selectedNode : active ? findNode(root, active.id) : null;
  const number = shown ? styles?.byId.get(shown.id)?.number : undefined;
  const readout = shown ? `${number != null ? `${number} · ` : ""}${stepName(shown)}` : null;

  const seek = (s: number) => { store.setPlaying(false); store.setCursorS(Math.min(total, Math.max(0, s))); };
  const marks = autoWaypointTimes(timeline);
  // a point along the bar as a time, inside the step column under it; a Check's column takes no time.
  const timeAt = (clientX: number): number => {
    const cells = [...row.current?.querySelectorAll<HTMLElement>("[data-column]") ?? []];
    for (const cell of cells) {
      const r = cell.getBoundingClientRect();
      if (clientX < r.left || clientX > r.right) continue;
      const start = Number(cell.dataset.start), end = Number(cell.dataset.end);
      return start + (r.width > 0 ? (clientX - r.left) / r.width : 0) * (end - start);
    }
    const first = cells[0]?.getBoundingClientRect();
    return first && clientX < first.left ? 0 : total;
  };
  const startScrub = (e: PointerEvent<HTMLElement>) => {
    if (!has || total <= 0 || e.button !== 0) return;
    drag.current = { pointer: e.pointerId, x: e.clientX, scrubbing: false };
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
  const pick = (id: string) => {
    if (suppressClick.current) { suppressClick.current = false; return; }
    store.selectNode(id);
  };
  const grow = (column: Column): CSSProperties => column.kind === "check" ? { flex: `0 0 ${CHECK_SEGMENT_PX}px` }
    : column.endS > column.startS ? { flex: `${column.endS - column.startS} 1 0` } : { flex: "0 0 72px" };
  const color = (id: string) => styles?.byId.get(id)?.color;

  return (
    <div className="path-timeline auto-timeline" data-testid="auto-timeline">
      <div className="path-timeline__bar">
        <PlaybackTransport has={has && !blocked} playing={playing} t={t} marks={marks} onSeek={seek} onToggle={toggle}
          playLabel="Play auto" pauseLabel="Pause auto" playTitle="Play auto" pauseTitle="Pause auto"
          playProps={{ "aria-keyshortcuts": playbackKeys || undefined, "data-tutorial": "play-auto" }} />
        <PlaybackClock has={has} t={t} total={total} />
        <span className="path-timeline__stats" data-testid="playback-stats">
          <span className="path-timeline__stat auto-timeline__step" data-testid="timeline-step"><span className="path-timeline__label">Step</span>
            <span className="path-timeline__mono auto-timeline__step-value" title={readout ?? undefined}>{readout ?? "–"}</span></span>
          {pose && <PlaybackPoseStats pose={pose} />}
        </span>
        <span className="path-timeline__spacer" />
        {has && <PlaybackRemaining t={t} total={total} />}
        <PlaybackOptions kind="auto" disabled={!has || blocked} />
      </div>
      <div ref={row} className="auto-bar" data-testid="playback-track" data-scrubbing={scrubbing || undefined}
        onPointerDown={startScrub} onPointerMove={onMove} onPointerUp={onUp} onPointerCancel={onUp} onLostPointerCapture={onUp}>
        {columns.length === 0 && <div className="auto-bar__empty">No steps</div>}
        {columns.map((column) => <div key={column.id} className="auto-bar__column" style={grow(column)} data-column={column.id}
          data-start={column.startS} data-end={column.endS}>
          {column.kind === "check"
            ? <label className="auto-bar__seg auto-bar__seg--check" data-testid={`bar-${column.id}`}>
              <Icon name="check-step" size={12} />
              <span className="auto-bar__label">{stepName(column.node)}</span>
              <select className="auto-bar__branch" aria-label="Branch to preview" value={branch(column.id)}
                onPointerDown={(event) => event.stopPropagation()}
                onChange={(event) => store.setBranchPreview(column.id, event.target.value as CheckLane)}>
                <option value="yes">{vocab("check.yes")}</option>
                <option value="no">{vocab("check.no")}</option>
              </select>
            </label>
            : <button type="button" className="auto-bar__seg" data-testid={`bar-${column.id}`} aria-pressed={selectedId === column.id}
              data-hot={hoverId === column.id || undefined} title={`${stepName(column.node)}${column.seconds != null ? ` · ${fmtSeconds(column.seconds)}` : ""}`}
              onClick={() => pick(column.id)} onMouseEnter={() => store.setHover(column.id)} onMouseLeave={() => store.setHover(null)}>
              {(column.node.kind === "composer" || column.node.kind === "to") && <span className="auto-graph__swatch" style={{ background: color(column.id) }} />}
              <span className="auto-bar__label">{stepName(column.node)}</span>
              <span className="auto-bar__time">{column.seconds != null ? fmtSeconds(column.seconds) : ""}</span>
            </button>}
          {columns.some((other) => other.kind === "step" && other.lane.length > 0) && <div className="auto-bar__lane" aria-label={column.kind === "step" && column.lane.length > 0 ? "Parallel lane" : undefined}>
            {column.kind === "step" && column.lane.map((member) => <button key={member.id} type="button" className="auto-bar__seg auto-bar__seg--lane"
              data-testid={`bar-${member.id}`} aria-pressed={selectedId === member.id} data-hot={hoverId === member.id || undefined}
              title={member.untilStopped ? `Runs alongside ${stepName(column.node)}; stopped when the leader finishes` : `Runs alongside ${stepName(column.node)}`}
              onClick={() => pick(member.id)} onMouseEnter={() => store.setHover(member.id)} onMouseLeave={() => store.setHover(null)}>
              <span className="auto-bar__label">{stepName(member.node)}</span>
              <span className="auto-bar__time">{member.untilStopped ? "until stopped" : member.seconds != null ? fmtSeconds(member.seconds) : ""}</span>
            </button>)}
          </div>}
        </div>)}
        {/* one playhead across the bar, so focus stays on it as it moves from step to step. */}
        {has && total > 0 && active && <div ref={playhead} className="auto-bar__playhead" role="slider" tabIndex={0} aria-label="playback position"
          aria-valuemin={0} aria-valuemax={Number(formatNumber(total, 1))} aria-valuenow={Number(formatNumber(t, 1))}
          aria-valuetext={`${formatNumber(t, 1)} s`}
          onPointerDown={(e) => { e.stopPropagation(); drag.current = { pointer: e.pointerId, x: e.clientX, scrubbing: true }; setScrubbing(true); row.current?.setPointerCapture?.(e.pointerId); }}
          onKeyDown={(e) => {
            const stepS = e.shiftKey ? 1 : 0.1;
            const to = e.key === "ArrowLeft" || e.key === "ArrowDown" ? t - stepS : e.key === "ArrowRight" || e.key === "ArrowUp" ? t + stepS
              : e.key === "Home" ? 0 : e.key === "End" ? total : null;
            if (to == null) return;
            e.preventDefault(); seek(to);
          }} />}
      </div>
    </div>
  );
}
