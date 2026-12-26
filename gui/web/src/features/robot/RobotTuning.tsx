import { useMemo } from "react";
import { configKey, configSpelling, useConfigSpelling } from "../robotCode/writtenFiles";
import { Button } from "../../components/Button";
import { InfoHint } from "../../components/InfoHint";
import { NumberField } from "../../components/form/NumberField";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { Select } from "../../components/form/Select";
import { Field } from "../../components/form/Field";
import { OptionalNumberField } from "../paths/OptionalNumberField";
import { BUNDLED_PACKS } from "../packs/bundledRegistry";
import { bundledPackLabel, robotPackOverride } from "../packs/deployPack";
import { selectActivePackDoc, usePackStore } from "../packs/packStore";
import { useSettingsStore } from "../settings/settingsStore";
import { importsFor } from "../sync/sourceImports";
import { HeldValue, useHeldSettings } from "./HeldSetting";
import { robotSetupCode } from "./code/robotSetupCode";
import { useRobotStore, type RobotConfig } from "./robotStore";
import { compactTuning, DEFAULT_PID, DEFAULT_TOLERANCE_M, DEFAULT_TOLERANCE_RAD, heldTerrainCaps, type KeptCall, type MeasuredTuning, type PidGains, type ReplanningTuning, type RobotTuning, type TerrainCap } from "./tuning";
import "./robotTuning.css";

type TuningUpdate = (tuning: RobotTuning) => RobotTuning;

function useTuning() {
  const setRobot = useRobotStore((state) => state.setRobot);
  return (update: TuningUpdate) => setRobot((config) => {
    const tuning = compactTuning(update(config.tuning ?? {}));
    const next = { ...config };
    if (tuning) next.tuning = tuning; else delete next.tuning;
    return next;
  });
}

const positive = (value: number | null) => value === null || Number.isFinite(value) && value > 0;
const nonnegative = (value: number | null) => value === null || Number.isFinite(value) && value >= 0;

function Row({ label, hint, children }: { label: string; hint?: string; children: React.ReactNode }) {
  return <div className="robot-tuning__row"><span>{label}{hint && <InfoHint text={hint} />}</span>{children}</div>;
}

function NumberRow({ label, value, si, placeholder, accept = positive, held = false, onChange }: {
  label: string; value: number | undefined; si?: string; placeholder?: string;
  accept?: (value: number | null) => boolean; held?: boolean; onChange: (value: number | undefined) => void;
}) {
  return <Row label={label}>{held ? <HeldValue label={label} /> : <span className="robot-tuning__number" data-unit={si ? "" : undefined}>
    <OptionalNumberField ariaLabel={label} si={si} value={value ?? null} placeholder={placeholder}
      onChange={(next) => { if (accept(next)) onChange(next ?? undefined); }} /></span>}</Row>;
}

/** A setting that is on or off, stating only a change from its default. */
function SwitchRow({ label, value, standard, held = false, onChange }: { label: string; value: boolean | undefined; standard: boolean; held?: boolean; onChange: (value: boolean | undefined) => void }) {
  return <Row label={label}>{held ? <HeldValue label={label} /> : <SegmentedControl ariaLabel={label} size="sm" value={(value ?? standard) ? "on" : "off"}
    options={[{ value: "on", label: "On" }, { value: "off", label: "Off" }]}
    onChange={(choice) => { const next = choice === "on"; onChange(next === standard ? undefined : next); }} />}</Row>;
}

const GAINS = [["p", "kP"], ["i", "kI"], ["d", "kD"]] as const;

function PidRow({ axis, label, tuning, held, update }: { axis: "translation" | "rotation"; label: string; tuning: RobotTuning; held: ReadonlySet<string>; update: (update: TuningUpdate) => void }) {
  const setGain = (key: keyof PidGains, value: number | null) => {
    if (value !== null && !Number.isFinite(value)) return;
    update((current) => {
      const pid = structuredClone(current.pid ?? DEFAULT_PID);
      pid[axis][key] = value ?? DEFAULT_PID[axis][key];
      // a gain the team's code holds keeps its call, whatever the others go back to.
      const anyHeld = [...held].some((name) => name.startsWith("pid."));
      return { ...current, pid: !anyHeld && JSON.stringify(pid) === JSON.stringify(DEFAULT_PID) ? undefined : pid };
    });
  };
  return <div className="robot-tuning__table-row" style={{ "--columns": 3 } as React.CSSProperties} role="group" aria-label={`${label} PID`}>
    <span>{label}</span>
    {GAINS.every(([key]) => held.has(`pid.${axis}.${key}`))
      ? <span className="robot-tuning__held-row"><HeldValue label={`${label} PID`} /></span>
      : GAINS.map(([key, name]) => held.has(`pid.${axis}.${key}`) ? <HeldValue key={key} label={`${label} ${name}`} />
        : <OptionalNumberField key={key} ariaLabel={`${label} ${name}`} width={64} value={tuning.pid?.[axis][key] ?? null}
          placeholder={String(DEFAULT_PID[axis][key])} onChange={(value) => setGain(key, value)} />)}
  </div>;
}

export function RobotFollowing({ cfg }: { cfg: RobotConfig }) {
  const update = useTuning();
  const tuning = cfg.tuning ?? {};
  const held = useHeldSettings(cfg);
  return <div className="robot-tuning">
    <div className="robot-tuning__table">
      <div className="robot-tuning__table-row robot-tuning__table-head" style={{ "--columns": 3 } as React.CSSProperties} aria-hidden="true">
        <span>PID</span>{GAINS.map(([key, name]) => <span key={key}>{name}</span>)}
      </div>
      <PidRow axis="translation" label="Translation" tuning={tuning} held={held} update={update} />
      <PidRow axis="rotation" label="Rotation" tuning={tuning} held={held} update={update} />
    </div>
    <div className="robot-tuning__group">
      <NumberRow label="Position tolerance" si="m" value={tuning.toleranceM} placeholder={String(DEFAULT_TOLERANCE_M)} held={held.has("toleranceM")} onChange={(toleranceM) => update((t) => ({ ...t, toleranceM }))} />
      <NumberRow label="Heading tolerance" si="rad" value={tuning.toleranceRad} placeholder={String(DEFAULT_TOLERANCE_RAD)} held={held.has("toleranceRad")} onChange={(toleranceRad) => update((t) => ({ ...t, toleranceRad }))} />
      <NumberRow label="Lag" si="s" value={tuning.lagS} placeholder="None" accept={nonnegative} held={held.has("lagS")} onChange={(lagS) => update((t) => ({ ...t, lagS }))} />
    </div>
  </div>;
}

const MEASURED_FIELDS = [
  { key: "maxVelocity", label: "Top speed", si: "m/s" },
  { key: "maxAcceleration", label: "Acceleration", si: "m/s²" },
  { key: "maxDeceleration", label: "Braking", si: "m/s²" },
  { key: "maxAngularVelocity", label: "Turn rate", si: "rad/s" },
  { key: "maxAngularAcceleration", label: "Turn acceleration", si: "rad/s²" },
] as const;

/** Table of curve points: each row edits one point, and points stay in the order entered. */
function CurveTable<Point extends object>({ title, columns, points, blank, held = false, onChange }: {
  title: string;
  held?: boolean;
  columns: readonly { key: keyof Point & string; label: string; si: string }[];
  points: readonly Point[];
  blank: (last: Point | undefined) => Point;
  onChange: (points: Point[]) => void;
}) {
  const style = { "--columns": columns.length } as React.CSSProperties;
  if (held) return <Row label={title}><HeldValue label={title} /></Row>;
  return <div className="robot-tuning__table" role="group" aria-label={title}>
    <div className="robot-tuning__table-row robot-tuning__table-row--curve robot-tuning__table-head" style={style} aria-hidden="true">
      <span>{title}</span>{columns.map((column) => <span key={column.key}>{column.label}</span>)}<span />
    </div>
    {points.map((point, index) => <div key={index} className="robot-tuning__table-row robot-tuning__table-row--curve" style={style}>
      <span>{index + 1}</span>
      {columns.map((column) => <NumberField key={column.key} ariaLabel={`${title} ${index + 1} ${column.label}`} si={column.si} width={64} value={point[column.key] as number}
        onChange={(value) => { if (Number.isFinite(value) && value >= 0) onChange(points.map((entry, at) => at === index ? { ...entry, [column.key]: value } : entry)); }} />)}
      <Button size="sm" aria-label={`Remove ${title} ${index + 1}`} onClick={() => onChange(points.filter((_, at) => at !== index))}>Remove</Button>
    </div>)}
    <Button size="sm" onClick={() => onChange([...points, blank(points.at(-1))])}>Add point</Button>
  </div>;
}

export function RobotMeasured({ cfg }: { cfg: RobotConfig }) {
  const update = useTuning();
  const held = useHeldSettings(cfg);
  const measured = cfg.tuning?.measured ?? {};
  const set = (patch: Partial<MeasuredTuning>) => update((tuning) => ({ ...tuning, measured: { ...tuning.measured, ...patch } }));
  return <div className="robot-tuning">
    <div className="robot-tuning__group">
      {MEASURED_FIELDS.map(({ key, label, si }) => <NumberRow key={key} label={label} si={si} value={measured[key]} placeholder="None" held={held.has(`measured.${key}`)}
        onChange={(value) => set({ [key]: value })} />)}
      <NumberRow label="Command lag" si="s" value={measured.lag} placeholder="None" accept={nonnegative} held={held.has("measured.lag")} onChange={(lag) => set({ lag })} />
      <NumberRow label="Steering lag" si="s" value={measured.steeringLag} placeholder="None" accept={nonnegative} held={held.has("measured.steeringLag")} onChange={(steeringLag) => set({ steeringLag })} />
    </div>
    <CurveTable title="Acceleration curve" held={held.has("measured.acceleration")} points={measured.acceleration ?? []} onChange={(acceleration) => set({ acceleration })}
      columns={[{ key: "speed", label: "Speed", si: "m/s" }, { key: "acceleration", label: "Accel", si: "m/s²" }]}
      blank={(last) => ({ speed: (last?.speed ?? 0) + 1, acceleration: last?.acceleration ?? 5 })} />
    <CurveTable title="Turning curve" held={held.has("measured.turning")} points={measured.turning ?? []} onChange={(turning) => set({ turning })}
      columns={[{ key: "speed", label: "Speed", si: "m/s" }, { key: "rate", label: "Rate", si: "rad/s" }, { key: "acceleration", label: "Accel", si: "rad/s²" }]}
      blank={(last) => ({ speed: (last?.speed ?? 0) + 1, rate: last?.rate ?? 5, acceleration: last?.acceleration ?? 10 })} />
  </div>;
}

export function RobotPlanning({ cfg }: { cfg: RobotConfig }) {
  const update = useTuning();
  const held = useHeldSettings(cfg);
  const planning = cfg.tuning?.planning ?? {};
  const set = (patch: Partial<NonNullable<RobotTuning["planning"]>>) => update((tuning) => ({ ...tuning, planning: { ...tuning.planning, ...patch } }));
  return <div className="robot-tuning__group">
    <NumberRow label="Preplan ahead" value={planning.preplanAhead} placeholder="2" held={held.has("planning.preplanAhead")}
      accept={(value) => value === null || Number.isInteger(value) && value >= 0} onChange={(preplanAhead) => set({ preplanAhead })} />
    <SwitchRow label="Plan in background" value={planning.inBackground} standard held={held.has("planning.inBackground")} onChange={(inBackground) => set({ inBackground })} />
    <SwitchRow label="Warm while disabled" value={planning.warmWhileDisabled} standard held={held.has("planning.warmWhileDisabled")} onChange={(warmWhileDisabled) => set({ warmWhileDisabled })} />
  </div>;
}

const DRIFT_OPTIONS = [{ value: "default", label: "Default" }, { value: "high", label: "High" }, { value: "low", label: "Low" }, { value: "distance", label: "Distance" }];

export function RobotReplanning({ cfg }: { cfg: RobotConfig }) {
  const update = useTuning();
  const held = useHeldSettings(cfg);
  const replanning = cfg.tuning?.replanning ?? {};
  const set = (patch: Partial<ReplanningTuning>) => update((tuning) => ({ ...tuning, replanning: { ...tuning.replanning, ...patch } }));
  const drift = replanning.drift;
  const driftChoice = drift === undefined ? "default" : typeof drift === "number" ? "distance" : drift;
  return <div className="robot-tuning__group">
    <Row label="Replanning"><SegmentedControl ariaLabel="Replanning" size="sm" value={replanning.off ? "off" : "on"}
      options={[{ value: "on", label: "On" }, { value: "off", label: "Off" }]}
      onChange={(choice) => update((tuning) => {
        // the settings stay while replanning is off, so turning it back on restores them.
        const { off: _off, ...kept } = tuning.replanning ?? {};
        return { ...tuning, replanning: choice === "off" ? { ...kept, off: true } : Object.keys(kept).length ? kept : undefined };
      })} /></Row>
    {!replanning.off && <>
      <Row label="Replan after">{held.has("replanning.mode") ? <HeldValue label="Replan after" /> : <SegmentedControl ariaLabel="Replan mode" size="sm" value={replanning.mode === "new" ? "new" : "rejoin"}
        options={[{ value: "rejoin", label: "Rejoin path" }, { value: "new", label: "New path" }]}
        onChange={(choice) => set({ mode: choice === "new" ? "new" : undefined })} />}</Row>
      <Row label="Drift">{held.has("replanning.drift") ? <HeldValue label="Drift" /> : <Select aria-label="Replan drift" value={driftChoice} options={DRIFT_OPTIONS} style={{ width: 120 }}
        onChange={(choice) => set({ drift: choice === "default" ? undefined : choice === "distance" ? 0.25 : choice as "high" | "low" })} />}</Row>
      {typeof drift === "number" && !held.has("replanning.drift") && <NumberRow label="Drift distance" si="m" value={drift} onChange={(value) => set({ drift: value })} />}
      <NumberRow label="Rate" si="Hz" value={replanning.rate} placeholder="10" held={held.has("replanning.rate")} onChange={(rate) => set({ rate })} />
      <NumberRow label="Blend" si="s" value={replanning.blend} placeholder="0.25" accept={nonnegative} held={held.has("replanning.blend")} onChange={(blend) => set({ blend })} />
      <SwitchRow label="Plan opening first" value={replanning.openingFirst} standard={false} held={held.has("replanning.openingFirst")} onChange={(openingFirst) => set({ openingFirst })} />
    </>}
  </div>;
}

export function RobotTerrain({ cfg }: { cfg: RobotConfig }) {
  const update = useTuning();
  const held = useHeldSettings(cfg);
  const lang = useSettingsStore((state) => state.defaultLang);
  const terrain = cfg.tuning?.terrain ?? {};
  const caps = terrain.caps ?? [];
  const setCaps = (next: TerrainCap[]) => update((tuning) => ({ ...tuning, terrain: { ...tuning.terrain, caps: next } }));
  return <div className="robot-tuning">
    <NumberRow label="Default cap" si="m/s" value={terrain.defaultCap} placeholder="None" held={held.has("terrain.defaultCap")}
      onChange={(defaultCap) => update((tuning) => ({ ...tuning, terrain: { ...tuning.terrain, defaultCap } }))} />
    <div className="robot-tuning__table" role="group" aria-label="Terrain caps">
      {heldTerrainCaps(cfg.keptCode, lang).map((id) => <div key={id} className="robot-tuning__table-row robot-tuning__cap">
        <span>{id}</span><HeldValue label={`Terrain ${id} cap`} />
      </div>)}
      {caps.map((cap, index) => held.has(`terrain.cap.${cap.id}`) ? <div key={index} className="robot-tuning__table-row robot-tuning__cap">
        <span>{cap.id}</span><HeldValue label={`Terrain ${cap.id} cap`} />
      </div> : <div key={index} className="robot-tuning__table-row robot-tuning__cap">
        <Field label="" value={cap.id} placeholder="Terrain id" inputProps={{ "aria-label": `Terrain ${index + 1} id`, spellCheck: false }}
          bad={!cap.id.trim()} onChange={(id) => setCaps(caps.map((entry, at) => at === index ? { ...entry, id } : entry))} />
        <NumberField ariaLabel={`Terrain ${index + 1} cap`} si="m/s" width={64} value={cap.mps}
          onChange={(mps) => { if (Number.isFinite(mps) && mps > 0) setCaps(caps.map((entry, at) => at === index ? { ...entry, mps } : entry)); }} />
        <Button size="sm" aria-label={`Remove terrain ${index + 1}`} onClick={() => setCaps(caps.filter((_, at) => at !== index))}>Remove</Button>
      </div>)}
      <Button size="sm" onClick={() => setCaps([...caps, { id: "", mps: terrain.defaultCap ?? 2 }])}>Add terrain</Button>
    </div>
  </div>;
}

export function RobotGamePack({ cfg }: { cfg: RobotConfig }) {
  const update = useTuning();
  const override = robotPackOverride(cfg.tuning?.gamePack, usePackStore(selectActivePackDoc));
  const options = [{ value: "", label: "Default" }, ...BUNDLED_PACKS.map((pack) => ({ value: pack.id, label: bundledPackLabel(pack) }))];
  return <>
    <Row label="Game pack"><Select aria-label="Game pack" value={cfg.tuning?.gamePack ?? ""} options={options} style={{ width: 180 }}
      onChange={(gamePack) => update((tuning) => ({ ...tuning, gamePack: gamePack || undefined }))} /></Row>
    {override && <div className="robot-tuning__row robot-tuning__withheld" role="alert">
      <span>The robot plans on {bundledPackLabel(override)}, not the active field in Field.<InfoHint text={`The config loads ${bundledPackLabel(override)} and ignores the field copied to the robot project, while paths and autos here plan on the active field. Default loads the copied field.`} /></span>
      <Button size="sm" onClick={() => update((tuning) => ({ ...tuning, gamePack: undefined }))}>Set to Default</Button>
    </div>}
  </>;
}

/** The kept code without one line, and without the imports only that line used. */
function withoutKept(config: RobotConfig, lang: "java" | "python" | "cpp", call: KeptCall): RobotConfig {
  const source = config.keptCode?.[lang];
  if (!source) return config;
  const calls = source.calls.filter((entry) => entry !== call);
  const keptCode = { ...config.keptCode };
  if (calls.length) {
    const text = calls.filter((entry) => entry.name).map((entry) => entry.text).join("\n");
    keptCode[lang] = { calls, imports: importsFor(text, source.imports.join("\n"), lang).filter((line) => source.imports.includes(line)) };
  } else delete keptCode[lang];
  const next = { ...config };
  if (Object.keys(keptCode).length) next.keptCode = keptCode; else delete next.keptCode;
  return next;
}

/** The WPILib names in the team's config text that have no spelling for this project's year. */
export function useUntranslated(cfg: RobotConfig): string[] {
  const lang = useSettingsStore((state) => state.defaultLang);
  const year = useSettingsStore((state) => state.wpilibYear);
  return useMemo(() => cfg.writtenCode?.[lang] || cfg.keptCode?.[lang] ? robotSetupCode(cfg, lang, year, undefined, configSpelling()).untranslated : [], [cfg, lang, year]);
}

/** Says so when the config's file is spelled for another WPILib year than the one set, which Tempo leaves as it is. */
export function RobotYearNotice() {
  const year = useSettingsStore((state) => state.wpilibYear);
  useSettingsStore((state) => state.robotCode);
  const { key, file, years } = useConfigSpelling();
  const other = years.find((entry) => entry !== year);
  if (!other || !file || key !== configKey() || configSpelling().respell) return null;
  return <div className="robot-tuning__row robot-tuning__withheld" role="status">
    <span>{file} uses WPILib {other} names, and Tempo is set to {year}.<InfoHint text="Tempo keeps the names in the file and writes new code to match them. Set the year to the one the project builds for." /></span>
  </div>;
}

/** The team's own chain lines Tempo keeps as written. Shown only when there are some. */
export function RobotKeptCode({ cfg }: { cfg: RobotConfig }) {
  const lang = useSettingsStore((state) => state.defaultLang);
  const year = useSettingsStore((state) => state.wpilibYear);
  const setRobot = useRobotStore((state) => state.setRobot);
  const calls = cfg.keptCode?.[lang]?.calls ?? [];
  const untranslated = useUntranslated(cfg);
  return <>
    {!!untranslated.length && <div className="robot-tuning__row robot-tuning__withheld" role="alert">
      <span>Not updated for WPILib {year}: {untranslated.join(", ")}<InfoHint text="Tempo changed the names it knows. Change these in your code, or the config won't compile." /></span>
    </div>}
    {cfg.keptCodeWithheld && <div className="robot-tuning__row robot-tuning__withheld" role="status">
      <span>Waiting to read your code lines from the project.<InfoHint text="This workspace left out lines written by hand. Tempo holds off writing the robot config until it reads them from the project." /></span>
      <Button size="sm" onClick={() => setRobot(({ keptCodeWithheld: _withheld, ...config }) => config)}>Write without them</Button>
    </div>}
    {!!calls.length && <ul className="robot-tuning__kept" aria-label="Lines kept from your code">
      {calls.map((call, index) => <li key={`${index}-${call.text}`}>
        <code>{call.group ? `${call.group} ` : ""}{call.text}</code>
        <Button size="sm" aria-label={`Remove ${call.text}`} onClick={() => setRobot((config) => withoutKept(config, lang, config.keptCode?.[lang]?.calls[index] ?? call))}>Remove</Button>
      </li>)}
    </ul>}
  </>;
}
