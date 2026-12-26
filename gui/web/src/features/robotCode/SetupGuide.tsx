import { useContext, useId, useState, type ReactNode } from "react";
import { changeWpilibYear } from "./writtenFiles";
import { Button } from "../../components/Button";
import { Icon } from "../../components/Icon";
import { Switch } from "../../components/form/Switch";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import type { Lang } from "../../planner/types";
import { useSettingsStore } from "../settings/settingsStore";
import { useConstantStore } from "../robot/constantStore";
import { robotProjectRoot } from "../bindings/codeImport";
import { setLiveUpdate } from "../sync/liveUpdate";
import { autosRegister, CHOOSER_LOCKED, chooserOptional } from "./destinations";
import { setChooser } from "./destinationEdits";
import { HomeRows } from "./CodeHomes";
import { useCodeScreenStore } from "./codeScreenStore";
import { openCodeFromSetup } from "./setupCodeNavigation";
import { addedArea } from "./codeRows";
import { CodeAreaView } from "./CodeFileView";
import { useCopyText } from "../../components/code/useCopyText";
import { copyField, writeCodeFiles, writeTarget } from "./codeProject";
import type { CodeFile, DeployState } from "./codeFiles";
import type { RobotCodeFile } from "./projectFiles";
import { useRobotFolderPicker } from "./useRobotFolderPicker";
import { packOriginProblem, type ProjectFacts } from "./projectFacts";
import { selectActivePack, usePackStore } from "../packs/packStore";
import { navigate } from "../../app/router";
import { addProcessor, processorDescriptor, processorState } from "./buildGradle";
import { addTempoLibrary, bundledReason, libraryCheck } from "./vendordep";
import { ConnectDrivetrain } from "./ConnectDrivetrain";
import { spotWords } from "./blockPlacement";
import { PlannerContext } from "../../planner/plannerContext";

const STEPS = ["Project", "Files", "Drivetrain", "Field & sensors", "Review"] as const;
const LANG_NAME: Record<Lang, string> = { java: "Java", python: "Python", cpp: "C++" };

function Row({ label, hint, hintTone, children, labelId }: { label: string; hint?: ReactNode; hintTone?: "success"; children?: ReactNode; labelId?: string }) {
  return <div className="rcode-guide__row">
    <span className="rcode-row__label"><span id={labelId}>{label}</span>{hint && <span className="rcode-row__hint" data-tone={hintTone}>{hint}</span>}</span>
    {children}
  </div>;
}

function SwitchRow({ label, hint, checked, disabled, onChange }: { label: string; hint?: string; checked: boolean; disabled?: boolean; onChange?: (next: boolean) => void }) {
  const id = useId();
  return <Row label={label} hint={hint} labelId={id}><Switch checked={checked} disabled={disabled} labelledBy={id} onChange={(next) => onChange?.(next)} /></Row>;
}

/** the first lines of a generated file, as the lines a write adds. */
function Preview({ file, lang }: { file: RobotCodeFile; lang: Lang }) {
  const text = file.text.split("\n").slice(0, 14).join("\n");
  return <div className="rcode-guide__preview">
    <div className="rcode-guide__preview-head rcode-call__head">
      <span className="rcode-muted">Preview · {file.destination.file}</span>
      <Button size="sm" onClick={() => openCodeFromSetup(file.id)}>Open full code</Button>
    </div>
    <CodeAreaView area={addedArea(text)} language={lang} label={`Preview of ${file.destination.file}`} />
  </div>;
}

/** The line that creates a whole autos file's class, with Copy, and whether the project has it yet. */
function CreateAutos({ row, lang }: { row: CodeFile; lang: Lang }) {
  const copy = useCopyText(row.after ?? "");
  return <>
    <div className="rcode-guide__preview">
      <div className="rcode-guide__preview-head rcode-call__head">
        <span className="rcode-muted">{lang === "cpp" ? "Add this to the class that holds your drivetrain" : "Add this after the configure call runs"}</span>
        <span className="rcode-code-actions">
          <Button size="sm" onClick={() => openCodeFromSetup("create")}>Open autos creation code</Button>
          <Button size="sm" onClick={() => void copy.copy()}>{copy.copied ? "Copied" : "Copy"}</Button>
        </span>
      </div>
      <CodeAreaView area={{ text: (row.after ?? "").trimEnd(), diff: { added: [], removed: [] } }} language={lang} label="The line that creates the autos" />
      {copy.error && <p className="rcode-error" role="alert">{copy.error}</p>}
    </div>
    {row.what && <Row label="In your project" hint={row.needs ? row.card?.title ?? row.what : `✓ ${row.what}`} hintTone={row.needs ? undefined : "success"} />}
  </>;
}

/**
 * The setup guide: five steps that choose the robot project, give each piece
 * of generated code its file, show the call that connects the drivetrain,
 * choose the field copy, then write what is waiting. Creating a file or
 * adding a block to one writes it in that step; the rest is written by the
 * last step.
 */
export function SetupGuide({ generated, files, deploy, facts, onMigrate }: {
  generated: readonly RobotCodeFile[]; files: readonly CodeFile[]; deploy: DeployState | null; facts: ProjectFacts | null;
  /** opens the migration of an old setup block, which the Review step offers. */
  onMigrate?: () => void;
}) {
  const step = useCodeScreenStore((state) => state.setupStep);
  const setStep = useCodeScreenStore((state) => state.setSetupStep);
  const settings = useSettingsStore();
  const lang = settings.defaultLang;
  const destinations = settings.robotCode[lang];
  const constants = useConstantStore((state) => state.connection?.root === settings.codebaseDir ? state.connection : null);
  const folder = useRobotFolderPicker();
  const [copyFieldOn, setCopyField] = useState(true);
  const [liveOn, setLive] = useState(true);
  const [processorOn, setProcessorOn] = useState(true);
  const [fieldLive, setFieldLive] = useState(false);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const planner = useContext(PlannerContext);
  const root = settings.codebaseDir;
  const year = settings.wpilibYear;
  const library = facts ? libraryCheck(facts, year) : null;
  const origin = packOriginProblem(facts, usePackStore(selectActivePack));
  const processor = lang === "java" && facts?.gradle ? processorState(facts.gradle.text, facts.gradle.path) : null;
  const descriptor = facts ? processorDescriptor(facts, year) : "Tempo.json";
  // the 2 lines read the vendordep's version, so they wait until the project has it.
  const processorReady = processor === "missing" && descriptor !== null && !!facts?.vendordeps.includes(descriptor);
  const addsProcessor = processorOn && processorReady;
  const runAdd = (work: () => Promise<void>) => {
    setBusy(true); setError(null);
    void work().catch((cause: unknown) => setError(cause instanceof Error ? cause.message : String(cause))).finally(() => setBusy(false));
  };
  const autos = generated.find((file) => file.id === "autos");
  const setup = generated.find((file) => file.id === "setup");
  const setupRow = files.find((file) => file.id === "setup");
  const oldSetup = setupRow?.oldSetup;
  const poses = generated.find((file) => file.id === "poses");
  const fieldOn = copyFieldOn && !!deploy;
  // the setup file waits for the migration of an old setup block.
  const writable = generated.filter((file) => file.ready && !(file.id === "setup" && oldSetup));
  const count = writable.length + (fieldOn ? 1 : 0) + (addsProcessor ? 1 : 0);
  const lines = (file?: RobotCodeFile) => file ? `+${file.text.split("\n").filter((line) => line.trim()).length}` : "";
  const autosRow = files.find((file) => file.id === "autos");
  const create = files.find((file) => file.id === "create");
  const map = [
    autos && { from: "Paths & Autos", file: autos.destination.file, what: autos.wholeFile ? "whole file"
      : autosRow?.spot ? `autos block ${spotWords(autosRow.spot.next, lang) ?? "where it is now"}`
      : autos.destination.spot === "class" ? "autos block of fields at the end of the class" : "autos block at the end of the constructor", lines: lines(autos) },
    poses && { from: "Waypoints", file: poses.destination.file, what: poses.wholeFile ? "whole file" : "waypoints block", lines: lines(poses) },
    setup && { from: "Robot", file: setup.destination.file, what: setup.wholeFile ? "whole file" : "config block", lines: lines(setup) },
    fieldOn && deploy && { from: "Field", file: deploy.path, what: "whole file", lines: `+${deploy.contents.split("\n").filter((line) => line.trim()).length}` },
    addsProcessor && facts?.gradle && { from: "Library", file: facts.gradle.path, what: "annotation processor, 2 lines", lines: "+2" },
  ].filter(Boolean) as { from: string; file: string; what: string; lines: string }[];
  const blocked = files.some((file) => file.needs && file.group === "writes" && !file.copyOnly);
  const finish = async () => {
    setBusy(true); setError(null);
    const target = writeTarget();
    const checkTarget = () => {
      if (writeTarget() !== target) throw new Error("The project changed. Review the files again.");
    };
    try {
      const report = await writeCodeFiles(writable);
      if (report.failed.length) throw new Error(report.failed.map((entry) => `${entry.file}: ${entry.message}`).join("\n"));
      checkTarget();
      if (fieldOn && deploy) await copyField(deploy, planner, checkTarget);
      checkTarget();
      if (addsProcessor && facts) await addProcessor(facts, year, checkTarget);
      checkTarget();
      if (liveOn) for (const file of generated) await setLiveUpdate(file.id, true);
      if (fieldOn && fieldLive) await setLiveUpdate("deploy", true);
      useCodeScreenStore.getState().closeSetup();
    } catch (cause) { setError(cause instanceof Error ? cause.message : String(cause)); }
    finally { setBusy(false); }
  };
  const body = [
    <>
      <Row label="Robot project" hint={root ? <span className="rcode-mono">{robotProjectRoot(root)}</span> : "No folder selected"}>
        <Button size="sm" disabled={folder.busy} onClick={() => void folder.browse()}>{root ? "Change…" : "Choose…"}</Button>
      </Row>
      {folder.choices && <div className="rcode-choices" role="group" aria-label="Robot projects found">
        <span>Several robot projects found:</span>
        {folder.choices.projects.map((project) => <Button key={project.path} size="sm" onClick={() => folder.choose(folder.choices!.from, project)}>{project.path}</Button>)}
      </div>}
      {folder.error && <p className="rcode-error" role="alert">{folder.error}</p>}
      {root && <Row label="Project type" hint={`✓ ${lang === "python" ? "RobotPy" : "Gradle"} · ${LANG_NAME[lang]}${facts?.year ? ` · WPILib ${facts.year}` : ""}`} hintTone="success" />}
      <Row label="WPILib" hint={facts?.year ? facts.year === year ? `From ${facts.gradleRio ? `GradleRIO ${facts.gradleRio}` : `RobotPy ${facts.robotpy}`}`
        : `The project builds for ${facts.year}` : undefined}>
        {facts?.year && facts.year !== year ? <Button size="sm" onClick={() => changeWpilibYear(facts.year!)}>Use {facts.year}</Button>
          : <SegmentedControl ariaLabel="WPILib year" size="sm" value={year} options={["2026", "2027"]}
            onChange={(value) => changeWpilibYear(value as "2026" | "2027")} />}
      </Row>
      {root && library && <Row label="Tempo library" hintTone={library.state === "installed" ? "success" : undefined}
        hint={library.state === "installed" ? `✓ ${lang === "python" ? "robotpy-tempo in pyproject.toml" : "vendordep installed"}`
          : library.state === "unsupported" ? library.reason
            : library.state === "mismatch" ? `${library.value} is for another WPILib; this project needs ${library.file}`
            : library.state === "missing" && library.reason ? library.reason
              : lang === "python" ? "Tempo needs robotpy-tempo in pyproject.toml." : bundledReason(library.file) ?? `Tempo needs vendordeps/${library.file} to build.`}>
        {library.state === "missing" && library.bundled && !library.reason
          && <Button size="sm" disabled={busy} onClick={() => runAdd(() => addTempoLibrary(facts, year))}>Add it</Button>}
      </Row>}
    </>,
    <>
      <HomeRows />
      <SwitchRow label="Add autos to the chooser" hint={chooserOptional(destinations, lang) ? undefined : CHOOSER_LOCKED}
        checked={autosRegister(destinations, lang)} disabled={!chooserOptional(destinations, lang)} onChange={setChooser} />
      <Row label="Constant names"><span className="rcode-muted rcode-mono">{lang === "cpp" ? "kCamelCase (kHubShot)" : "UPPER_SNAKE (HUB_SHOT)"}</span></Row>
    </>,
    <>
      <ConnectDrivetrain lang={lang} facts={root ? facts?.configure ?? null : undefined} />
      {create && <CreateAutos row={create} lang={lang} />}
    </>,
    <>
      <SwitchRow label="Copy the field to the robot" hint={`${deploy?.path ?? "deploy/tempo/game.toml"}, read when the robot boots`}
        checked={fieldOn} disabled={!deploy} onChange={setCopyField} />
      {origin && <Row label="Field origin" hint={origin}>
        <Button size="sm" onClick={() => navigate({ view: "packs" })}>Choose a field</Button>
      </Row>}
      <SwitchRow label="Keep the field copy live" checked={fieldOn && fieldLive} disabled={!fieldOn} onChange={setFieldLive} />
      <Row label="Read robot settings from" hint={constants ? undefined : "Connect a constants file on the Robot screen"}>
        <span className="rcode-muted rcode-mono">{constants ? constants.paths.map((path) => path.split("/").at(-1)).join(", ") : "None"}</span>
      </Row>
      <SwitchRow label="Find @TempoCommand and @TempoSensor" hint="They show up in Library" checked disabled />
      {processor && library?.state === "unsupported" ? <Row label="Tempo's annotation processor" hint={library.reason} />
        : processor === "missing" ? <SwitchRow label="Add Tempo's annotation processor to build.gradle"
        hint={processorReady ? "2 lines. A backup is kept." : `Needs vendordeps/${descriptor} first`}
        checked={addsProcessor} disabled={!processorReady} onChange={setProcessorOn} />
        : processor && <Row label="Tempo's annotation processor" hint={`✓ in ${facts?.gradle?.path ?? "build.gradle"}`} hintTone="success" />}
    </>,
    <>
      {map.map((row) => <div key={row.from} className="rcode-guide__map">
        <span className="rcode-guide__map-from">{row.from}</span>
        <Icon name="chevron-right" size={16} className="rcode-guide__arrow rcode-muted" />
        <span className="rcode-guide__map-file"><span className="rcode-mono">{row.file}</span><span className="rcode-muted">{row.what}</span></span>
        <span className="rcode-mono" data-tone="success">{row.lines}</span>
      </div>)}
      <SwitchRow label="Turn on Live update after writing" hint="Tempo rewrites these as you edit" checked={liveOn} onChange={setLive} />
      {!map.length && <p className="rcode-muted">Nothing to write</p>}
      {oldSetup && <Row label={`${oldSetup.name} still has Tempo's old setup block`} hint="Split it into the call and a config block before writing">
        <Button size="sm" disabled={busy} onClick={onMigrate}>Split the block…</Button>
      </Row>}
      {blocked && !oldSetup && <p className="rcode-error" role="alert">A file needs you on the Code tab. Writing skips it.</p>}
    </>,
  ];
  const titles = ["Find your robot project", "Files for Tempo's code", "Connect the drivetrain", "Field, constants and sensors", "What Tempo will write"];
  const blurbs = [
    "",
    "Tempo can write each piece to a new file, or keep it as a block in one of yours.",
    "",
    "",
    "Nothing else in the project changes. A backup of each file replaced is kept.",
  ];
  const last = step === STEPS.length - 1;
  return <div className="rcode-guide">
    <ol className="rcode-guide__steps" aria-label="Setup steps">
      {STEPS.map((name, index) => <li key={name}>
        <button type="button" className="rcode-guide__pill" data-state={index < step ? "done" : index === step ? "current" : "future"}
          aria-current={index === step ? "step" : undefined} onClick={() => setStep(index)}>
          <span className="rcode-guide__num">{index < step ? "✓" : index + 1}</span>{name}
        </button>
      </li>)}
    </ol>
    <div>
      <h2 className="rcode-guide__title">{titles[step]}</h2>
      {blurbs[step] && <p className="rcode-muted rcode-guide__blurb">{blurbs[step]}</p>}
    </div>
    <div className="rcode-guide__rows">{body[step]}</div>
    {step === 1 && autos?.ready && <Preview file={autos} lang={lang} />}
    {error && <p className="rcode-error" role="alert">{error}</p>}
    <div className="rcode-guide__foot">
      <Button disabled={busy} onClick={() => step === 0 ? useCodeScreenStore.getState().closeSetup() : setStep(step - 1)}>{step === 0 ? "Cancel" : "Back"}</Button>
      <span className="rcode-spacer" />
      {!last && <span className="rcode-muted rcode-guide__note">{step === 1 ? "Creating a file or adding to one writes it now." : "Nothing else is written until the last step."}</span>}
      <Button variant="primary" disabled={busy || last && (!root || !count)} onClick={() => last ? void finish() : setStep(step + 1)}>
        {last ? `Write ${count} ${count === 1 ? "file" : "files"}` : `Next: ${STEPS[step + 1]}`}
      </Button>
    </div>
  </div>;
}
