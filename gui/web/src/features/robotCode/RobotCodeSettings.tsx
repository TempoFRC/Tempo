import { useState, type ReactNode } from "react";
import type { Lang } from "../../planner/types";
import { Button } from "../../components/Button";
import { Switch } from "../../components/form/Switch";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { desktopHost, isTauri } from "../../platform/tauriBridge";
import { SettingsHold, SettingsRow, SettingsSection } from "../settings/SettingsLayout";
import { useSettingsStore } from "../settings/settingsStore";
import { robotProjectRoot } from "../bindings/codeImport";
import { useScanSettings } from "../bindings/foundInCode";
import { liveOn, useCodeSyncStore, type SyncFileId } from "../sync/syncStore";
import { setMasterLive } from "../sync/liveUpdate";
import { autosRegister, CHOOSER_LOCKED, chooserOptional, type CodeDestinations } from "./destinations";
import { setChooser } from "./destinationEdits";
import { useCodeScreenStore } from "./codeScreenStore";
import { navigate } from "../../app/router";
import { useAppUiStore } from "../../app/appUiStore";
import { useProjectFacts } from "./projectFacts";
import { setNewCodeTracking, changeWpilibYear } from "./writtenFiles";
import { useRobotFolderPicker } from "./useRobotFolderPicker";

const LANGS = [{ value: "java", label: "Java" }, { value: "python", label: "Python" }, { value: "cpp", label: "C++" }];

const PAUSE_HINT = "Changing the folder or the language pauses Live update until the files it writes are checked.";
const LIVE_HINT = "Writes each change into the robot project's files as it is made. Each file also has its own switch on the Code screen.";
const WINS_HINT = {
  ask: "Tempo stops writing that file and asks which version to keep. Other files keep updating.",
  code: "Tempo imports the edit made in the robot code and drops its own change, with Undo in Activity. An edit Tempo can't read waits and shows why.",
} as const;
const COMMANDS_HINT = "The WPILib command framework the robot code uses. The generated autos take its Command type. A Java project on 2027 sets it from its vendordeps.";
const TRACKING_HINT = "What Tempo last wrote to each robot file. On keeps it with the workspace, so a workspace export carries it. Off keeps it on this computer.";

/** how many of the three pieces have a file. */
const fileSummary = (destinations: CodeDestinations) => `${Object.keys(destinations.homes).length} of 3`;

/**
 * Add autos to the chooser. Off writes each auto unnamed, so robot code runs it
 * from the field or member that holds it; autos in a Python or C++
 * constructor are locals there, which only the chooser keeps.
 */
function ChooserRow({ lang, destinations }: { lang: Lang; destinations: CodeDestinations }) {
  const optional = chooserOptional(destinations, lang);
  const on = autosRegister(destinations, lang);
  const hint = !optional ? CHOOSER_LOCKED : on ? undefined
    : `Robot code runs each auto from the ${destinations.homes.autos?.kind === "file" ? "member of the autos class that holds it" : "field that holds it"}.`;
  return <SettingsRow label="Add autos to the chooser" hint={hint} inline>
    {({ labelId }) => <Switch checked={on} disabled={!optional} labelledBy={labelId} onChange={setChooser} />}
  </SettingsRow>;
}

/** the switch for Live update of every file; on while any file is written live. */
function LiveRow() {
  const on = useCodeSyncStore((state) => Object.keys(state.live).some((id) => liveOn(state, id as SyncFileId)));
  const root = useSettingsStore((state) => state.codebaseDir);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const toggle = (next: boolean) => {
    setBusy(true); setError(null);
    void setMasterLive(next).catch((cause: unknown) => setError(cause instanceof Error ? cause.message : String(cause))).finally(() => setBusy(false));
  };
  return <SettingsRow label="Live update" hint={LIVE_HINT} inline note={error ? <span className="app-settings-tone" data-tone="danger" role="alert">{error}</span> : undefined}>
    {({ labelId }) => <Switch checked={on} labelledBy={labelId} disabled={busy || !root && !on} onChange={toggle} />}
  </SettingsRow>;
}

/**
 * Settings > Robot code: the robot project, the language of the code Tempo
 * writes, the way to the Code screen where each piece gets its file, and how Live update treats edits made in
 * the robot code. The browser build keeps the settings that shape the code
 * and drops the ones about a robot project folder.
 */
export function RobotCodeSettings() {
  const settings = useSettingsStore();
  const lang = settings.defaultLang;
  const destinations = settings.robotCode[lang];
  const desktop = isTauri();
  const browser = !desktopHost();
  const facts = useProjectFacts();
  const folder = useRobotFolderPicker();
  const scan = useScanSettings();
  const root = settings.codebaseDir;
  let projectNote: ReactNode = undefined;
  if (root) projectNote = <span className="app-settings-mono" title={root}>{robotProjectRoot(root)}</span>;
  else if (desktop) projectNote = "No folder selected";
  return <SettingsHold>
    <SettingsSection title="Robot project" hint={browser ? undefined : PAUSE_HINT}>
      {desktop && <SettingsRow label="Folder" note={projectNote}>
        <Button size="sm" data-tutorial="robot-folder" disabled={folder.busy} onClick={() => void folder.browse()}>{root ? "Change…" : "Choose…"}</Button>
      </SettingsRow>}
      {folder.choices && <SettingsRow label="Several robot projects found" stack>
        <div className="app-settings-choices" role="group" aria-label="Robot projects found">
          {folder.choices.projects.map((project) => <Button key={project.path} size="sm" onClick={() => folder.choose(folder.choices!.from, project)}>{project.path}</Button>)}
        </div>
      </SettingsRow>}
      {folder.error && <p className="app-settings-error" role="alert">{folder.error}</p>}
      <SettingsRow label="Language">
        <SegmentedControl ariaLabel="Robot code language" value={lang} options={LANGS}
          onChange={(value) => settings.update({ defaultLang: value as Lang })} />
      </SettingsRow>
      <SettingsRow label="WPILib" note={facts?.year ? `${facts.gradleRio ? `GradleRIO ${facts.gradleRio}` : `RobotPy ${facts.robotpy}`} in the project` : undefined}>
        <SegmentedControl ariaLabel="WPILib year" value={settings.wpilibYear} options={["2026", "2027"]}
          onChange={(value) => changeWpilibYear(value as "2026" | "2027")} />
      </SettingsRow>
      {lang === "java" && settings.wpilibYear === "2027" && <SettingsRow label="Commands" hint={COMMANDS_HINT}
        note={facts?.commands ? `${facts.commands === "v3" ? "CommandsV3" : "CommandsV2"}.json in the project` : undefined}>
        <SegmentedControl ariaLabel="Command framework" value={settings.commandsVersion} options={[{ value: "v2", label: "v2" }, { value: "v3", label: "v3" }]}
          onChange={(value) => settings.update({ commandsVersion: value === "v3" ? "v3" : "v2" })} />
      </SettingsRow>}
      {desktop && <LiveRow />}
    </SettingsSection>

    <SettingsSection title="Generated code">
      {!browser && <SettingsRow label="Files" note={fileSummary(destinations)}>
        <Button size="sm" onClick={() => { useAppUiStore.getState().closeSettings(); useCodeScreenStore.getState().setTab("files"); navigate({ view: "code" }); }}>Open Code</Button>
      </SettingsRow>}
      <ChooserRow lang={lang} destinations={destinations} />
    </SettingsSection>

    {!browser && <SettingsSection title="Edits in the robot code">
      <SettingsRow label="When both change" hint={WINS_HINT[settings.bothChange]}>
        <SegmentedControl ariaLabel="Who wins" value={settings.bothChange}
          onChange={(value) => settings.update({ bothChange: value === "code" ? "code" : "ask" })}
          options={[{ value: "ask", label: "Ask me" }, { value: "code", label: "My code wins" }]} />
      </SettingsRow>
      {desktop && <SettingsRow label="New code tracking" hint={TRACKING_HINT} inline
        note={settings.newCodeTracking ? "Kept with the workspace" : "Kept on this computer"}>
        {({ labelId }) => <Switch checked={settings.newCodeTracking} labelledBy={labelId} onChange={setNewCodeTracking} />}
      </SettingsRow>}
    </SettingsSection>}

    {desktop && <SettingsSection title="Commands and sensors">
      <SettingsRow label="Add new ones to Library automatically" note="Anything marked, or used in Tempo's code" inline>
        {({ labelId }) => <Switch checked={scan.autoAdd} labelledBy={labelId} onChange={(next) => scan.set({ autoAdd: next })} />}
      </SettingsRow>
      {lang === "java" && <SettingsRow label="Offer to mark commands in use" note="Adds @TempoCommand. Needs the annotation processor" inline>
        {({ labelId }) => <Switch checked={scan.offerMark} labelledBy={labelId} onChange={(next) => scan.set({ offerMark: next })} />}
      </SettingsRow>}
    </SettingsSection>}

    <SettingsSection title="Code style">
      <SettingsRow label="Constant names" note={<span className="app-settings-mono">{lang === "cpp" ? "kHubShot" : "HUB_SHOT"}</span>}>
        <span className="app-settings-value">{lang === "cpp" ? "kCamelCase" : "UPPER_SNAKE"}</span>
      </SettingsRow>
      <SettingsRow label="Indent" note={<span className="app-settings-mono">4 spaces</span>}>
        <span className="app-settings-value">Blocks match the file around them</span>
      </SettingsRow>
      <SettingsRow label="Decimal places" note={<span className="app-settings-mono">0.508</span>}>
        <span className="app-settings-value">Up to 3</span>
      </SettingsRow>
    </SettingsSection>
  </SettingsHold>;
}
