import { formatNumber } from "../../units/measurements";
import { useMeasurements } from "../../units/useMeasurements";
// how one drive in an auto can end before its path does, set on the drive
// step so the same path can end differently in different autos. Each row is a
// whole-run entry of the step's commands (endWhen, giveUpAfter, onFailure),
// which the bindings write after .drive(path).
import { useAutoEditorStore } from "./autoEditorStore";
import type { AutoError } from "./validate";
import { NAMES, useNames } from "../../vocabulary/names";
import { nodeId, type RunCommand, type RunPhase, type RunStep } from "./tree";
import { useBindingsStore } from "../bindings/bindingsStore";
import { PanelNote, PanelRow, PanelSection } from "../../components/panel/RightPanel";
import { Select } from "../../components/form/Select";
import { Button } from "../../components/Button";
import { Icon } from "../../components/Icon";
import { EndConditionPicker, type EndConditionChange } from "../paths/EndConditionPicker";
import { OptionalNumberField } from "../paths/OptionalNumberField";

type DriveStep = RunStep;

/** the End when picker's empty and typed options. */
const PICKER_WORDS = { none: "None", typed: "Type a code name…" } as const;

/** the phases this block owns on the whole run; the Waypoint commands list leaves them to it. */
export const ENDING_PHASES: ReadonlySet<RunPhase> = new Set<RunPhase>(["endWhen", "giveUpAfter", "onFailure"]);

/** whether a drive step's command is one of the whole run's ending entries this block edits. */
export const isRunEnding = (entry: RunCommand): boolean => entry.leg == null && ENDING_PHASES.has(entry.phase);

/** an ending in words: "until Has piece · 4 s limit · then Stow" with Simple names on, else in
 *  the code's names, "End when Has piece · Give up after 4 s · Run on failure Stow". */
export function endingWords({ until, seconds, fallback }: { until: string | null; seconds: number | null; fallback: string | null }, simple: boolean): string | null {
  const parts: string[] = [];
  const time = seconds == null ? null : `${formatNumber(seconds)} s`;
  if (until) parts.push(simple ? `until ${until}` : `${NAMES["end.until"].code} ${until}`);
  if (time) parts.push(simple ? `${time} limit` : `${NAMES["end.limit"].code} ${time}`);
  if (fallback) parts.push(simple ? `then ${fallback}` : `${NAMES["end.fallback"].code} ${fallback}`);
  return parts.length ? parts.join(" · ") : null;
}

/** `issues` are the step's; the ones about its ending entries show in the section, as the
 *  Waypoint commands list shows each entry's under it. */
export function DriveEnding({ step, issues = [] }: { step: DriveStep; issues?: readonly AutoError[] }) {
  const measure = useMeasurements();
  const name = useNames();
  const commands = useBindingsStore((s) => s.bindings.commands);
  const whole = (step.commands ?? []).filter((entry) => entry.leg == null);
  const until = whole.find((entry) => entry.phase === "endWhen");
  const limit = whole.find((entry) => entry.phase === "giveUpAfter");
  const fallback = whole.find((entry) => entry.phase === "onFailure");
  const count = [until, limit, fallback].filter(Boolean).length;
  // a loaded step can hold more than one entry for a row; the row edits the first, and
  // each other one is listed here with its issue, since nowhere else shows it.
  const endings = whole.filter(isRunEnding);
  const extras = endings.filter((entry) => entry !== until && entry !== limit && entry !== fallback);
  const ids = new Set(endings.map((entry) => entry.id));
  const messages = [...new Set(issues.filter((issue) => issue.runCommand != null && ids.has(issue.runCommand)).map((issue) => measure.text(issue.message)))];
  const sensors = useBindingsStore((s) => s.bindings.sensors);
  const extraWords = (entry: RunCommand): string => {
    if (entry.phase === "giveUpAfter") return `time limit${entry.seconds != null ? `, ${formatNumber(entry.seconds)} s` : ""}`;
    if (entry.phase === "onFailure") {
      const label = entry.commandId ? commands.find((command) => command.id === entry.commandId)?.label ?? "a missing command" : "no command";
      return `fallback command, ${label}`;
    }
    const condition = entry.untilSensor ? sensors.find((sensor) => sensor.id === entry.untilSensor)?.label ?? "a missing sensor"
      : entry.until?.trim() || "no condition";
    return `end condition, ${condition}`;
  };

  // a row with a value writes its entry; a row set back to nothing removes it. Adding
  // opens nothing in the Waypoint commands list: the value is edited here.
  const put = (current: RunCommand | undefined, next: Omit<RunCommand, "id"> | null, typing = false) => {
    const store = useAutoEditorStore.getState();
    if (next === null) { if (current) store.removeRunCommand(current.id); return; }
    if (current) { store.putRunCommand(step.id, { id: current.id, ...next }, typing); return; }
    store.addRunCommand(step.id, { id: nodeId(), ...next });
    store.selectRunCommand(null);
  };

  const changeUntil = ({ commit, untilSensor, until: typed }: EndConditionChange) => {
    if (untilSensor) { put(until, { phase: "endWhen", untilSensor }); return; }
    if (typed === undefined && commit) { put(until, { phase: "endWhen", until: until?.until ?? "" }); return; }
    if (typed === null && commit) { put(until, null); return; }
    put(until, { phase: "endWhen", until: typed ?? "" }, !commit);
  };

  return (
    <PanelSection title="Ending early" sectionId="auto.ending" count={count ? String(count) : undefined} testid="drive-ending">
      <PanelNote>{step.kind === "to" ? "Ways this drive can end before it reaches its target."
        : "Ways this drive can end before its path does, in this auto only."}</PanelNote>
      {messages.map((message) => <p key={message} className="isec__error" role="alert">{message}</p>)}
      {extras.map((entry, index) => {
        const words = extraWords(entry);
        const removeLabel = `Remove ${words} (extra ${index + 1})`;
        return <div key={entry.id} className="drive-ending__extra" data-testid={`drive-ending-extra-${entry.id}`}>
          <span>Another {words}</span>
          <Button size="sm" variant="ghost" aria-label={removeLabel} title={removeLabel} iconLeft={<Icon name="close" size={14} />}
            onClick={() => useAutoEditorStore.getState().removeRunCommand(entry.id)}>Remove</Button>
        </div>;
      })}
      <PanelRow row="end-until" label={<span title="Ends the drive as soon as the condition is true, then the auto goes on. Pick a sensor, or type the code name of a condition.">{name("end.until")}</span>}>
        <EndConditionPicker key={step.id} sensorId={until?.untilSensor} typed={until?.until} ariaLabel={name("end.until")}
          inputLabel={`${name("end.until")} code name`} onChange={changeUntil} words={PICKER_WORDS} />
      </PanelRow>
      <PanelRow row="end-limit" label={<span title="Ends the drive after this many seconds of driving, counts it as failed, and the auto goes on. Leave it blank for no limit.">{name("end.limit")} (s)</span>}>
        <OptionalNumberField ariaLabel={name("end.limit")} si="s" placeholder="None" min={0.01} width={120}
          value={limit?.seconds ?? null} onChange={(seconds) => put(limit, seconds == null ? null : { phase: "giveUpAfter", seconds })} />
      </PanelRow>
      <PanelRow row="end-fallback" label={<span title="Runs this command if the robot stalls on the drive or reaches its time limit; the auto then goes on. None runs nothing.">{name("end.fallback")}</span>}>
        <Select aria-label={name("end.fallback")} value={fallback?.commandId ?? ""} className="auto-panel__select"
          options={[
            { value: "", label: "None" },
            ...(fallback?.commandId && !commands.some((command) => command.id === fallback.commandId)
              ? [{ value: fallback.commandId, label: "Missing command", disabled: true }] : []),
            ...commands.map((command) => ({ value: command.id, label: command.label })),
          ]}
          onChange={(commandId) => put(fallback, commandId ? { phase: "onFailure", commandId } : null)} />
      </PanelRow>
    </PanelSection>
  );
}
