// the transport, readouts and options every timeline shares: back to the
// start, the waypoint before, play or pause, the next waypoint; the clock,
// position and speed, which keep their width as they change; then Loop and
// the playback speed. The Paths and Autos timelines both use them.
import type { ButtonHTMLAttributes } from "react";
import { Icon } from "../Icon";
import { Select } from "../form/Select";
import { measurementUnit } from "../../units/measurements";
import { useMeasurements } from "../../units/useMeasurements";
import { nextMark, previousMark, steadyNumber } from "./playbackMarks";
import { PLAYBACK_SPEEDS, usePlaybackPrefs, type PlaybackKind, type PlaybackSpeed } from "./playbackPrefs";
import "./playback.css";

export function PlaybackTransport({ has, playing, t, marks, onSeek, onToggle, playLabel, pauseLabel, playTitle, pauseTitle, playProps }: {
  /** there is something to play. */
  has: boolean;
  playing: boolean;
  /** the playhead, s. */
  t: number;
  /** the waypoint times the step buttons stop at, s. */
  marks: readonly number[];
  onSeek: (s: number) => void;
  onToggle: () => void;
  playLabel: string; pauseLabel: string; playTitle: string; pauseTitle: string;
  /** more attributes for the play button, such as its shortcut. */
  playProps?: ButtonHTMLAttributes<HTMLButtonElement> & Record<`data-${string}`, string | undefined>;
}) {
  const previous = has ? previousMark(marks, t) : null;
  const next = has ? nextMark(marks, t) : null;
  return <>
    <button type="button" className="path-timeline__icon" aria-label="Back to start" title="Back to start" disabled={!has}
      onClick={() => onSeek(0)}><Icon name="skip-back" size={14} /></button>
    <button type="button" className="path-timeline__icon" aria-label="Previous waypoint" title="Previous waypoint" disabled={previous == null}
      onClick={() => { if (previous != null) onSeek(previous); }}><Icon name="previous-waypoint" size={14} /></button>
    <button type="button" className="path-timeline__icon" aria-label={playing ? pauseLabel : playLabel} title={playing ? pauseTitle : playTitle}
      disabled={!has} onClick={onToggle} {...playProps}>
      {playing ? <Icon name="pause" /> : <Icon name="play" />}
    </button>
    <button type="button" className="path-timeline__icon" aria-label="Next waypoint" title="Next waypoint" disabled={next == null}
      onClick={() => { if (next != null) onSeek(next); }}><Icon name="next-waypoint" size={14} /></button>
  </>;
}

/** Loop, on or off for this kind of timeline, and the speed every timeline plays at. */
export function PlaybackOptions({ kind, disabled = false }: { kind: PlaybackKind; disabled?: boolean }) {
  const loop = usePlaybackPrefs((state) => state.loop[kind]);
  const speed = usePlaybackPrefs((state) => state.speed);
  return <span className="playback-options">
    <button type="button" className="path-timeline__icon playback-options__loop" aria-label="Loop" aria-pressed={loop}
      title={loop ? "Loop: on" : "Loop: off"} disabled={disabled}
      onClick={() => usePlaybackPrefs.getState().setLoop(kind, !loop)}><Icon name="loop" size={14} /></button>
    <Select aria-label="Playback speed" title="Playback speed" className="playback-options__speed" value={String(speed)} menuMinWidth={72}
      disabled={disabled} options={PLAYBACK_SPEEDS.map((value) => ({ value: String(value), label: `${value}×` }))}
      onChange={(value) => usePlaybackPrefs.getState().setSpeed(Number(value) as PlaybackSpeed)} />
  </span>;
}

/** decimal places of every readout that changes during playback. */
export const READOUT_DECIMALS = 3;
/** the farthest a readout's position runs from the origin, m: past either FRC field's length. */
const WIDEST_POSITION_M = 99;
/** the fastest a readout's speed runs, m/s. */
const WIDEST_SPEED_MPS = 99;

/** a number set right in a box as wide as the widest it reaches, so the text after it holds still. */
function Steady({ value, widest, signed = false }: { value: number; widest: number; signed?: boolean }) {
  const { text, width } = steadyNumber(value, READOUT_DECIMALS, widest, signed);
  return <span className="playback-steady" style={{ minWidth: `${width}ch` }}>{text}</span>;
}

/** the playhead's time, as wide as the total. */
export function PlaybackClock({ has, t, total }: { has: boolean; t: number; total: number }) {
  return <span className="path-timeline__clock" data-testid="playback-clock">
    {has && <><Steady value={t} widest={total} /> s</>}</span>;
}

/** where the robot is and how fast it goes at the playhead, each at a fixed width. */
export function PlaybackPoseStats({ pose }: { pose: { x: number; y: number; speed: number } }) {
  const measure = useMeasurements();
  const length = measurementUnit("m", measure.preferences), speed = measurementUnit("m/s", measure.preferences);
  const widest = WIDEST_POSITION_M * length.scale;
  return <>
    <span className="path-timeline__stat path-timeline__stat--position"><span className="path-timeline__label">Position</span>
      <span className="path-timeline__mono"><Steady value={pose.x * length.scale} widest={widest} signed />, <Steady
        value={pose.y * length.scale} widest={widest} signed /> {length.unit}</span></span>
    <span className="path-timeline__stat path-timeline__stat--speed"><span className="path-timeline__label">Speed</span>
      <span className="path-timeline__mono"><Steady value={pose.speed * speed.scale} widest={WIDEST_SPEED_MPS * speed.scale} /> {speed.unit}</span></span>
  </>;
}

/** the time left and the total, at the right of the top row. */
export function PlaybackRemaining({ t, total }: { t: number; total: number }) {
  return <>
    <span className="path-timeline__mono path-timeline__left" data-testid="playback-left">
      <Steady value={Math.max(0, total - t)} widest={total} /> s left</span>
    <span className="path-timeline__mono path-timeline__total" data-testid="playback-total"><Steady value={total} widest={total} /> s</span>
  </>;
}
