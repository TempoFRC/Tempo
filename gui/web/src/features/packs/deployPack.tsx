// Copy field to robot project: the active game pack written to the robot
// project's deploy folder, where a robot that loads no pack from code finds it
// at startup. Desktop only.
import { useEffect, useState } from "react";
import { createPortal } from "react-dom";
import type { Lang } from "../../planner/types";
import { Button } from "../../components/Button";
import { Modal } from "../../components/layout/Modal";
import { desktopHost, invoke, isTauri } from "../../platform/tauriBridge";
import { useSettingsStore } from "../settings/settingsStore";
import { selectActivePackDoc, usePackStore, type PackDoc } from "./packStore";
import { withSourceLock } from "../sync/codeSync";
import { robotProjectRoot } from "../bindings/codeImport";
import { usePracticeView } from "../../tutorial/controlState";
import "../sync/codeSync.css";

/** GradleRIO deploys src/main/deploy (Java and C++); RobotPy deploys deploy beside robot.py. */
export const deployPackPath = (lang: Lang) => lang === "python" ? "deploy/tempo/game.toml" : "src/main/deploy/tempo/game.toml";
interface Preview { root: string; python: boolean; id: string; toml: string; contents: string; expectedContents: string | null; }
/** how the robot project's copy compares with the active pack. */
export type DeployMatchState = "checking" | "same" | "different" | "missing" | "unreadable";

export const MATCH_TEXT: Record<DeployMatchState, string> = {
  checking: "Checking the robot project…",
  same: "Matches the robot project",
  different: "Differs from the robot project's copy",
  missing: "Not in the robot project",
  unreadable: "Cannot read the robot project's copy",
};

/** The shell's deploy layout argument; Java and C++ send none. */
const layout = (python: boolean) => python ? { python: true } : {};

/** the robot project's field copy, or null when it has none. */
export function readDeployPack(root: string, python: boolean): Promise<string | null> {
  return invoke<string | null>("read_deploy_pack", { root, ...layout(python) });
}

export interface DeployWrite { changed: boolean; backupPath: string | null; backupId?: string | null }

/**
 * Writes `contents` as the robot project's field copy while the copy still
 * reads `expectedContents` (null: none yet). The shell keeps a backup of a
 * copy it replaces.
 */
export function writeDeployPack(root: string, python: boolean, expectedContents: string | null, contents: string): Promise<DeployWrite> {
  return invoke<DeployWrite>("write_deploy_pack", { root, expectedContents, contents, ...layout(python) });
}

export interface DeployPackMatch {
  desktop: boolean;
  /** the robot project folder, or "" with none chosen. */
  root: string;
  python: boolean;
  packPath: string;
  pack: PackDoc | null;
  match: DeployMatchState;
  reason?: string;
  /** the comparison as text, or null when there is nothing to compare: the browser, no project or no pack. */
  text: string | null;
  recheck: () => void;
}

/** how the robot project's deploy copy compares with the active pack, read again whenever either changes. */
export function useDeployPackMatch(): DeployPackMatch {
  const folder = useSettingsStore((state) => state.codebaseDir);
  const lang = useSettingsStore((state) => state.defaultLang);
  const python = lang === "python";
  // the code folder of a Java or C++ project is its source folder; the deploy folder sits in the project.
  const root = (folder && robotProjectRoot(folder)) || "";
  const pack = usePackStore(selectActivePackDoc);
  const [state, setState] = useState<{ match: DeployMatchState; reason?: string }>({ match: "checking" });
  const [checked, setChecked] = useState(0);
  const desktop = isTauri();

  useEffect(() => {
    if (!desktop || !root || !pack) return;
    let current = true;
    setState({ match: "checking" });
    invoke<string | null>("read_deploy_pack", { root, ...layout(python) }).then((copy) => {
      if (!current) return;
      const contents = usePackStore.getState().getActivePackToml();
      setState({ match: copy === null ? "missing" : copy === contents ? "same" : "different" });
    }, (reason: unknown) => {
      if (current) setState({ match: "unreadable", reason: String(reason instanceof Error ? reason.message : reason) });
    });
    return () => { current = false; };
  }, [desktop, root, python, pack, checked]);

  const text = !desktop || !root || !pack ? null
    : state.reason ? `${MATCH_TEXT[state.match]}. ${state.reason}` : MATCH_TEXT[state.match];
  return { desktop, root, python, packPath: deployPackPath(lang), pack, match: state.match, reason: state.reason, text,
    recheck: () => setChecked((value) => value + 1) };
}

/** the comparison as a short status, in the accent color unless the copies match. */
export function DeployMatchText({ deploy }: { deploy: DeployPackMatch }) {
  if (!deploy.text) return null;
  return <span className="deploy-pack__match" data-match={deploy.match}>{deploy.text}</span>;
}

/**
 * The header's Copy to robot button and its dialog. It copies the active pack;
 * `blocked` names why it cannot, such as another pack being open. The browser
 * build has no robot project to copy to and shows no button.
 */
export function CopyToRobot({ deploy, blocked }: { deploy: DeployPackMatch; blocked?: string | null }) {
  return desktopHost() ? <CopyToRobotButton deploy={deploy} blocked={blocked} /> : null;
}

function CopyToRobotButton({ deploy, blocked }: { deploy: DeployPackMatch; blocked?: string | null }) {
  const { desktop, root, python, pack } = deploy;
  const [preview, setPreview] = useState<Preview | null>(null);
  const [busy, setBusy] = useState(false);
  const [notice, setNotice] = useState<{ text: string; error: boolean } | null>(null);
  const [error, setError] = useState("");
  usePracticeView("deployPreview", !!preview);

  const review = async () => {
    if (!root || !pack) return;
    const folder = useSettingsStore.getState().codebaseDir;
    setBusy(true); setError(""); setNotice(null);
    try {
      const contents = usePackStore.getState().getActivePackToml();
      if (!contents) throw new Error("Select a game pack first.");
      const expectedContents = await invoke<string | null>("read_deploy_pack", { root, ...layout(python) });
      const current = useSettingsStore.getState();
      if (current.codebaseDir !== folder || (current.defaultLang === "python") !== python || selectActivePackDoc(usePackStore.getState()) !== pack) {
        throw new Error("Project or pack changed. Preview the pack again.");
      }
      setPreview({ root, python, id: pack.id, toml: pack.toml, contents, expectedContents });
    } catch (reason) { setNotice({ text: String(reason instanceof Error ? reason.message : reason), error: true }); }
    finally { setBusy(false); }
  };
  const write = async () => {
    if (!preview) return;
    setBusy(true); setError("");
    try {
      await withSourceLock(async () => {
        const selected = selectActivePackDoc(usePackStore.getState());
        const current = useSettingsStore.getState();
        if (robotProjectRoot(current.codebaseDir) !== preview.root || (current.defaultLang === "python") !== preview.python || selected?.id !== preview.id || selected.toml !== preview.toml) {
          throw new Error("Project or pack changed. Preview the pack again.");
        }
        const result = await invoke<{ changed: boolean; backupPath: string | null }>("write_deploy_pack", {
          root: preview.root, expectedContents: preview.expectedContents, contents: preview.contents, ...layout(preview.python),
        });
        setNotice({ text: result.backupPath ? `Field copied. Backup: ${result.backupPath}` : result.changed ? "Field copied." : "The robot project already has this field.", error: false });
        setPreview(null);
      });
    } catch (reason) { setError(String(reason instanceof Error ? reason.message : reason)); }
    finally { setBusy(false); deploy.recheck(); }
  };
  const reason = !desktop ? "Copying to a robot project needs the desktop app"
    : !root ? "Choose the robot project on the Code screen"
    : !pack ? "No game pack selected"
    : blocked ?? null;
  return <>
    <Button variant="primary" data-tutorial="copy-field" disabled={busy || reason != null} title={reason ?? "Copy the active field to the robot project"}
      onClick={() => void review()}>Copy to robot</Button>
    {notice && createPortal(<div className="tempo-toasts deploy-pack__toasts">
      <div className="tempo-toast" role={notice.error ? "alert" : "status"}>
        <p className="tempo-toast__title">{notice.error ? "Could not copy the field" : notice.text}</p>
        {notice.error && <p className="tempo-toast__text">{notice.text}</p>}
        <div className="tempo-toast__actions"><Button size="sm" variant="ghost" onClick={() => setNotice(null)}>Dismiss</Button></div>
      </div>
    </div>, document.body)}
    {preview && <Modal title="Copy field to robot project" width={620} onClose={busy ? undefined : () => setPreview(null)}
      footer={<><Button disabled={busy} onClick={() => setPreview(null)}>Cancel</Button>
        <Button variant="primary" data-tutorial="copy-field-confirm" disabled={busy} onClick={() => void write()}>{busy ? "Copying…" : "Copy field"}</Button></>}>
      <div className="deploy-pack__rows">
        <div className="deploy-pack__row"><span>Destination</span>
          <code title={`${preview.root}/${deployPackPath(preview.python ? "python" : "java")}`}>{deployPackPath(preview.python ? "python" : "java")}</code></div>
        <div className="deploy-pack__row"><span>Robot project</span><DeployMatchText deploy={deploy} /></div>
        <p className="deploy-pack__note">{preview.expectedContents === null ? "Creates this file, which the robot reads at startup."
          : "Replaces this file and keeps a backup. The robot reads it at startup, so planning on the robot matches the editor."}</p>
      </div>
      <textarea className="code-sync-preview deploy-pack__preview" aria-label="Deploy pack preview" value={preview.contents} readOnly spellCheck={false} />
      {error && <p role="alert" className="deploy-pack__error">{error}</p>}
    </Modal>}
  </>;
}
