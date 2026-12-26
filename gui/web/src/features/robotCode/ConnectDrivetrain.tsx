// Connecting the drivetrain: the configure call robot code adds once, shown
// to copy, whether the project already has it, and the one migration of a
// setup block an older Tempo wrote into a team class.
import { useMemo, useState } from "react";
import { Button } from "../../components/Button";
import { Modal } from "../../components/layout/Modal";
import { useCopyText } from "../../components/code/useCopyText";
import type { Lang } from "../../planner/types";
import { useSettingsStore } from "../settings/settingsStore";
import { CodeAreaView } from "./CodeFileView";
import { openCodeFromSetup } from "./setupCodeNavigation";
import { allianceCheck, configureSnippet, setupReference } from "./configureCall";
import { useRobotStore } from "../robot/robotStore";
import { connection, type ConfigureFacts } from "./configureScan";
import { migrateOldSetup, UnreadSetupError } from "./setupMigration";
import type { OldSetup } from "./oldSetup";
import "./robotCode.css";

/** The configure call for the current language and the config's file, with Copy. */
export function ConfigureCall({ lang }: { lang: Lang }) {
  const year = useSettingsStore((state) => state.wpilibYear);
  const destinations = useSettingsStore((state) => state.robotCode[lang]);
  // the class a class file declares is read from the robot project, and the call follows it.
  const robot = useRobotStore((state) => state.config);
  const check = allianceCheck(robot, lang);
  const checkKey = JSON.stringify(check ?? null);
  // eslint-disable-next-line react-hooks/exhaustive-deps
  const snippet = useMemo(() => configureSnippet(lang, year, destinations, undefined, check), [lang, year, destinations, checkKey]);
  const copy = useCopyText(snippet.text);
  return <div className="rcode-guide__preview">
    <div className="rcode-guide__preview-head rcode-call__head">
      <span className="rcode-muted">Add this once to your robot code</span>
      <span className="rcode-code-actions">
        <Button size="sm" onClick={() => openCodeFromSetup("call")}>Open configure code</Button>
        <Button size="sm" data-tutorial="configure-call-copy" onClick={() => void copy.copy()}>{copy.copied ? "Copied" : "Copy"}</Button>
      </span>
    </div>
    <CodeAreaView area={{ text: snippet.text.trimEnd(), diff: { added: [], removed: [] } }} language={lang} label="The call that connects the drivetrain" />
    {copy.error && <p className="rcode-error" role="alert">{copy.error}</p>}
  </div>;
}

export interface ConnectionCheck {
  state: "connected" | "other" | "missing";
  /** the check in a few words: where the call is and, when it passes another config, which; or that it isn't there. */
  value: string;
  /** what to change when the call passes another config. */
  fix?: string;
}

/** The drivetrain connection as one check: found with Tempo's config, found with another, or not found. */
export function connectionCheck(facts: ConfigureFacts | null, lang: Lang): ConnectionCheck {
  const expression = setupReference(lang, useSettingsStore.getState().robotCode[lang]).expression;
  const found = connection(facts);
  if (found.state === "missing") return { state: "missing", value: "not found" };
  const where = `${found.call.file}, line ${found.call.line}`;
  if (found.state === "connected") return { state: "connected", value: where };
  return { state: "other", value: `${where} · passes ${found.passes}`, fix: `Change the fifth argument to ${expression}.` };
}

/**
 * The drivetrain step: the call to copy, and with a robot project open,
 * whether the project has it yet. The check never gates anything; a team may
 * paste the call later.
 */
export function ConnectDrivetrain({ lang, facts }: {
  lang: Lang;
  /** the project's configure calls; undefined with no robot project to read, as in the browser. */
  facts?: ConfigureFacts | null;
}) {
  const check = facts === undefined ? null : connectionCheck(facts, lang);
  return <>
    <ConfigureCall lang={lang} />
    {check && <div className="rcode-guide__row" role="status">
      <span className="rcode-row__label"><span>In your project</span>
        <span className="rcode-row__hint" data-tone={check.state === "connected" ? "success" : undefined}>
          {check.state === "connected" ? `✓ ${check.value}` : check.state === "other" ? `${check.value}. ${check.fix}` : "Not found"}</span></span>
    </div>}
  </>;
}

/** Confirms the one migration of an old setup block, then runs it. */
export function MigrateSetupDialog({ old, onClose }: { old: OldSetup; onClose: (done: boolean) => void }) {
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const run = async () => {
    setBusy(true); setError(null);
    try { await migrateOldSetup(old); onClose(true); }
    catch (cause) {
      // a block the migration could not read is finished from the setup file's card, which names the line.
      if (cause instanceof UnreadSetupError) onClose(false);
      else setError(cause instanceof Error ? cause.message : String(cause));
    }
    finally { setBusy(false); }
  };
  return <Modal title="Split the old setup block?" onClose={busy ? undefined : () => onClose(false)}
    footer={<><Button disabled={busy} onClick={() => onClose(false)}>Cancel</Button>
      <Button variant="primary" disabled={busy} onClick={() => void run()}>Split it</Button></>}>
    <p>{old.name} keeps the configure call as your code. The config becomes one marked block in {old.name.replace(/\.(?:cpp|cc|cxx)$/, ".h")}, and Tempo keeps writing it.</p>
    <p className="rcode-muted">A backup of each file is kept.</p>
    {error && <p className="rcode-error" role="alert">{error}</p>}
  </Modal>;
}
