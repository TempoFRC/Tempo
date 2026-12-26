// Copy field to robot project: the active game pack written to the robot
// project's deploy folder, where a robot that loads no pack from code finds it
// at startup. Desktop only.
import { useContext, useEffect, useState } from "react";
import { createPortal } from "react-dom";
import type { Lang, PlannerService } from "../../planner/types";
import { PlannerContext } from "../../planner/plannerContext";
import { Button } from "../../components/Button";
import { Modal } from "../../components/layout/Modal";
import { desktopHost, invoke, isTauri } from "../../platform/tauriBridge";
import { useSettingsStore } from "../settings/settingsStore";
import { packDocView, selectActivePackDoc, usePackStore, type PackDoc } from "./packStore";
import { packView } from "./packDoc";
import { packChanges } from "./packDiff";
import { BUNDLED_PACKS, type BundledPack } from "./bundledRegistry";
import { useRobotStore } from "../robot/robotStore";
import { refreshProjectFacts, useProjectFactsStore } from "../robotCode/projectFacts";
import { wpilibPoseOrigin } from "../../code/wpilibNames";
import type { FieldOrigin } from "../../canvas/view/transform";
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

/**
 * the robot's copy reads as `contents`: a checkout with CRLF line endings or a
 * byte-order mark holds the same pack, which the robot loads the same way.
 */
export function sameDeployText(copy: string, contents: string): boolean {
  const plain = (text: string) => text.replace(/^\uFEFF/, "").replace(/\r\n?/g, "\n");
  return plain(copy) === plain(contents);
}

/**
 * why the robot would refuse `contents` as its field copy, or null when it
 * loads. A copy the core refuses replaces the robot's working field and stops
 * robot code at startup, so every copy runs this first. The core's reading
 * decides; without a planner, the editor's own reading stands in for it.
 */
export async function deployPackProblem(contents: string, planner: Pick<PlannerService, "parsePack"> | null): Promise<string | null> {
  if (!planner) return packView(contents) ? null : "The game pack's TOML doesn't parse. Fix it in Field to copy it.";
  try { await planner.parsePack(contents); } catch (cause) {
    return `The game pack's TOML doesn't load: ${cause instanceof Error ? cause.message : String(cause)} Fix it in Field to copy it.`;
  }
  return null;
}

/**
 * the bundled pack the Robot screen's Game pack setting names when it is not
 * the field the editor plans on: another game, or an edited copy. The config's
 * game pack wins over the robot project's field copy, so the robot plans on
 * this pack and ignores the copy. Null for Default, or a setting that names
 * the active pack's field.
 */
export function robotPackOverride(gamePack: string | undefined, active: PackDoc | null): BundledPack | null {
  const named = gamePack ? BUNDLED_PACKS.find((pack) => pack.id === gamePack) : undefined;
  if (!named || !active) return null;
  const editor = packDocView(active);
  // the robot's WPILib picks which of the two origins it loads, so either one is
  // that pack. The name is not part of the field.
  const names = (toml: string) => {
    const bundled = packView(toml);
    return !!bundled && !!editor && !packChanges(bundled, { ...editor, name: bundled.name }).length;
  };
  return names(named.toml) || names(named.centerToml) ? null : named;
}

/** a bundled pack as the Robot screen's Game pack setting names it. */
export const bundledPackLabel = (pack: BundledPack) => `${pack.gameName} ${pack.year}`;

/** the Robot screen's Game pack when the robot plans on it instead of the active field; see `robotPackOverride`. */
export function useRobotPackOverride(): BundledPack | null {
  const gamePack = useRobotStore((state) => state.config.tuning?.gamePack);
  const active = usePackStore(selectActivePackDoc);
  return robotPackOverride(gamePack, active);
}

/** the robot's own copy of the active field, which it plans on when the config names that field's bundled pack. */
export interface ConfigCopy {
  pack: BundledPack;
  /** where that copy measures from when it isn't where the active pack does; null when they agree or the project's WPILib isn't known. */
  otherOrigin: FieldOrigin | null;
}

/** the bundled pack the robot config names when it is the active field, and the origin the robot's WPILib loads it from. */
function useConfigCopy(override: BundledPack | null, active: PackDoc | null): ConfigCopy | null {
  const gamePack = useRobotStore((state) => state.config.tuning?.gamePack);
  const root = useSettingsStore((state) => state.codebaseDir);
  const lang = useSettingsStore((state) => state.defaultLang);
  const destinations = useSettingsStore((state) => state.robotCode[state.defaultLang]);
  const factsKey = JSON.stringify([root, lang, destinations]);
  const release = useProjectFactsStore((state) => state.key === factsKey ? state.facts?.gradleRio ?? state.facts?.robotpy : null);
  const named = gamePack && active && !override ? BUNDLED_PACKS.find((pack) => pack.id === gamePack) ?? null : null;
  const reads = !!named;
  useEffect(() => {
    if (!reads) return;
    const read = () => void refreshProjectFacts(true);
    read();
    window.addEventListener("focus", read);
    return () => window.removeEventListener("focus", read);
  }, [reads, factsKey]);
  if (!named || !active) return null;
  const loads = wpilibPoseOrigin(release), has = packDocView(active)?.origin ?? "alwaysBlue";
  return { pack: named, otherOrigin: loads && loads !== has ? loads : null };
}

const ORIGIN_NAME: Record<FieldOrigin, string> = { alwaysBlue: "the blue corner", fieldCenter: "the field center" };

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
  /** the bundled pack the robot config loads instead of the robot project's copy, or null. */
  override: BundledPack | null;
  /** the robot's own copy of this same field, which its config loads instead of the project's copy, or null. */
  configCopy: ConfigCopy | null;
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
      setState({ match: copy === null ? "missing" : contents !== null && sameDeployText(copy, contents) ? "same" : "different" });
    }, (reason: unknown) => {
      if (current) setState({ match: "unreadable", reason: String(reason instanceof Error ? reason.message : reason) });
    });
    return () => { current = false; };
  }, [desktop, root, python, pack, checked]);

  const override = useRobotPackOverride();
  const configCopy = useConfigCopy(override, pack);
  const text = !desktop || !root || !pack ? null
    : override ? overrideText(override)
    : configCopy?.otherOrigin ? otherOriginText(configCopy.pack, configCopy.otherOrigin)
    : state.reason ? `${MATCH_TEXT[state.match]}. ${state.reason}` : MATCH_TEXT[state.match];
  return { desktop, root, python, packPath: deployPackPath(lang), pack, match: state.match, reason: state.reason, override, configCopy, text,
    recheck: () => setChecked((value) => value + 1) };
}

/** the deploy status while the robot config's game pack wins over the robot project's copy. */
export const overrideText = (pack: BundledPack) => `The robot loads ${bundledPackLabel(pack)} from its config, not this copy`;

/** the deploy status while the robot plans on this field measured from the other origin. */
export const otherOriginText = (pack: BundledPack, origin: FieldOrigin) =>
  `The robot loads ${bundledPackLabel(pack)} from its config, measured from ${ORIGIN_NAME[origin]}`;

/** the comparison as a short status, in the accent color unless the copies match. */
export function DeployMatchText({ deploy }: { deploy: DeployPackMatch }) {
  if (!deploy.text) return null;
  return <span className="deploy-pack__match" data-match={deploy.override || deploy.configCopy?.otherOrigin ? "override" : deploy.match}>{deploy.text}</span>;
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
  const { desktop, root, python, pack, configCopy } = deploy;
  const [preview, setPreview] = useState<Preview | null>(null);
  const [busy, setBusy] = useState(false);
  const [notice, setNotice] = useState<{ text: string; error: boolean } | null>(null);
  const [error, setError] = useState("");
  const planner = useContext(PlannerContext);
  usePracticeView("deployPreview", !!preview);

  const review = async () => {
    if (!root || !pack) return;
    const folder = useSettingsStore.getState().codebaseDir;
    setBusy(true); setError(""); setNotice(null);
    try {
      const contents = usePackStore.getState().getActivePackToml();
      if (!contents) throw new Error("Select a game pack first.");
      const problem = await deployPackProblem(contents, planner);
      if (problem) throw new Error(problem);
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
        <p className="deploy-pack__note">{deploy.override
          ? `${preview.expectedContents === null ? "Creates this file" : "Replaces this file and keeps a backup"}, but the robot config sets Game pack to ${bundledPackLabel(deploy.override)}, so the robot plans on that pack and ignores this file. Set Game pack to Default on the Robot screen to use it.`
          : configCopy
          ? `${preview.expectedContents === null ? "Creates this file" : "Replaces this file and keeps a backup"}, but the robot config sets Game pack to ${bundledPackLabel(configCopy.pack)}, so the robot plans on its own copy of that pack${configCopy.otherOrigin ? `, measured from ${ORIGIN_NAME[configCopy.otherOrigin]},` : ""} and ignores this file.`
          : preview.expectedContents === null ? "Creates this file, which the robot reads at startup."
          : "Replaces this file and keeps a backup. The robot reads it at startup, so planning on the robot matches the editor."}</p>
      </div>
      <textarea className="code-sync-preview deploy-pack__preview" aria-label="Deploy pack preview" value={preview.contents} readOnly spellCheck={false} />
      {error && <p role="alert" className="deploy-pack__error">{error}</p>}
    </Modal>}
  </>;
}
