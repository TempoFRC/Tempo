// The robot project as the Code screen shows it: each destination file read
// now beside what the next write would leave, the field copy and the
// constants file, kept fresh while the screen is open, and the writes and
// restores its buttons run.
import { useCallback, useEffect, useRef, useState } from "react";
import { errorText } from "../../units/measurements";
import { invoke, isTauri } from "../../platform/tauriBridge";
import { useWorkspaceActivity, workspaceGeneration } from "../../workspace/activity";
import { useProjectStore } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { usePackStore } from "../packs/packStore";
import { useConstantStore } from "../robot/constantStore";
import { useRobotStore } from "../robot/robotStore";
import { robotProjectRoot } from "../bindings/codeImport";
import { deployPackPath, deployPackProblem } from "../packs/deployPack";
import type { PlannerService } from "../../planner/types";
import { listCodeBackups, readCodeBackup, readCodeFile, restoreCodeBackup, type CodeBackup, type CodeBackupEntry } from "../sync/sourceFiles";
import { withSourceLock } from "../sync/codeSync";
import { readBackOf, useCodeSyncStore } from "../sync/syncStore";
import { noteWritten } from "../sync/liveUpdate";
import { checkReadBack, readBackRuns, useReadBackStore } from "./readBack";
import { ExternalEditsError, previewRobotProject, writeRobotProject, type FilePreview } from "./projectSync";
import { PIECE_NAME } from "./destinations";
import { refreshHolders } from "./blockHolders";
import { StaleImportError } from "../sync/staleImport";
import { workspaceRobotFiles } from "./workspaceFiles";
import type { RobotCodeFile } from "./projectFiles";
import { fileLocation } from "./where";
import type { ConstantsState, DeployState } from "./codeFiles";
import { logActivity, useCodeActivity, type BackupRef } from "./codeActivity";
import { constantsStates, readConstantSources, type ConstantSource } from "./constantsFiles";
import { useWorkspaceTracking } from "./writtenFiles";

/** how often an open Code screen reads the robot project again. */
const REFRESH_MS = 2000;

export interface CodeProject {
  previews: ReadonlyMap<RobotCodeFile["id"], FilePreview> | null;
  deploy: DeployState | null;
  /** each connected constants file, in the order connected. */
  constants: readonly ConstantsState[];
  /** the active game pack's TOML, which the browser build exports. */
  pack: string | null;
  refresh: () => void;
}

const layout = (python: boolean) => python ? { python: true } : {};

/** Reads the project now and again whenever the workspace, a sync status or the window's focus changes. */
export function useCodeProject(files: readonly RobotCodeFile[]): CodeProject {
  // the workspace or practice realm changing changes what isTauri reports.
  useWorkspaceActivity();
  const revision = useProjectStore((state) => state.generation);
  const desktop = isTauri();
  const root = useSettingsStore((state) => state.codebaseDir);
  const lang = useSettingsStore((state) => state.defaultLang);
  const pack = usePackStore((state) => state.getActivePackToml());
  // a connection made in another robot project stays saved for it and is not read here.
  const connection = useConstantStore((state) => state.connection?.root === root ? state.connection : null);
  const constantError = useConstantStore((state) => state.error);
  const constantCatalog = useConstantStore((state) => state.catalog);
  const bindings = useRobotStore((state) => state.config.constantBindings);
  const status = useCodeSyncStore((state) => state.status);
  const readBack = useReadBackStore((state) => state.status);
  // each write or restore the screen makes is logged; the log changing reads the project again.
  const logged = useCodeActivity((state) => state.entries[0]?.id);
  // with New code tracking on, a spot chosen in Place changes what the next write does.
  const tracked = useWorkspaceTracking((state) => state.files);
  // Each receipt is shown only for the workspace, project and inputs it was read for.
  const projectScope = JSON.stringify([workspaceGeneration(), revision, root, lang]);
  const scope = JSON.stringify([projectScope, files.map((file) => [file.id, file.destination.path, !!file.destination.beside])]);
  const constantsScope = JSON.stringify([projectScope, connection?.paths]);
  const [read, setPreviews] = useState<{ scope: string; previews: CodeProject["previews"] } | null>(null);
  const previews = read?.scope === scope ? read.previews : null;
  const [readDeploy, setDeployCopy] = useState<{ scope: string; copy?: string | null; error?: string } | null>(null);
  const [readConstants, setConstantSources] = useState<{ scope: string; sources: ConstantSource[] } | null>(null);
  const deployCopy = readDeploy?.scope === projectScope ? readDeploy : null;
  const constantSources = readConstants?.scope === constantsScope ? readConstants.sources : null;
  const [tick, setTick] = useState(0);
  const run = useRef(0);
  const refresh = useCallback(() => setTick((value) => value + 1), []);
  const projectRoot = root ? robotProjectRoot(root) : "";

  useEffect(() => {
    if (!desktop || !root) return;
    const current = ++run.current;
    const timer = setTimeout(() => {
      const ready = files.filter((file) => file.ready);
      void previewRobotProject(ready).then((entries) => {
        if (current === run.current) setPreviews({ scope, previews: new Map(entries.map((entry) => [entry.id, entry])) });
      }, (error: unknown) => {
        if (current === run.current) setPreviews({ scope, previews: new Map(ready.map((file) => [file.id, { id: file.id, location: fileLocation(root, lang, file.destination),
          source: null, error: errorText(error) as string }])) });
      });
      if (projectRoot && pack) {
        void invoke<string | null>("read_deploy_pack", { root: projectRoot, ...layout(lang === "python") }).then(
          (copy) => { if (current === run.current) setDeployCopy({ scope: projectScope, copy }); },
          (error: unknown) => { if (current === run.current) setDeployCopy({ scope: projectScope, error: error instanceof Error ? error.message : String(error) }); });
      }
      if (connection) {
        void readConstantSources(connection).then((sources) => { if (current === run.current) setConstantSources({ scope: constantsScope, sources }); });
      }
    }, 150);
    return () => { clearTimeout(timer); run.current++; };
  }, [desktop, root, projectRoot, lang, files, pack, connection, status, readBack, logged, tracked, tick, scope, projectScope, constantsScope]);

  useEffect(() => {
    if (!desktop) return;
    const interval = setInterval(refresh, REFRESH_MS);
    window.addEventListener("focus", refresh);
    return () => { clearInterval(interval); window.removeEventListener("focus", refresh); };
  }, [desktop, refresh]);

  const deploy: DeployState | null = desktop && projectRoot && pack ? {
    copy: deployCopy?.copy, error: deployCopy?.error, contents: pack, path: deployPackPath(lang), root: projectRoot,
  } : null;
  const constants = desktop && connection ? constantsStates(connection, constantSources ?? [], bindings, constantSources ? constantCatalog : null, constantSources ? constantError : null) : [];
  return { previews: desktop && root ? previews : null, deploy, constants, pack: pack ?? null, refresh };
}

const fileName = (file: RobotCodeFile) => file.destination.file;
/** what a write is logged as: the file, and for a block in a team file, the piece written there. */
const writtenName = (file: RobotCodeFile) => file.wholeFile ? fileName(file) : `the ${PIECE_NAME[file.id].toLowerCase()} in ${fileName(file)}`;

/**
 * Writes one file: read-back runs first, so an edit made in the file is
 * imported rather than overwritten, and a conflict or an edit read-back
 * cannot take stops the write. `overwrite` replaces a whole file's outside
 * edits and keeps a backup.
 */
export async function writeCodeFileNow(shown: RobotCodeFile, options: { overwrite?: string } = {}): Promise<void> {
  const kind = readBackOf(shown.id);
  const project = writeTarget();
  if (!options.overwrite && kind && readBackRuns(kind)) {
    if (!await checkReadBack([kind])) throw new StaleImportError("The workspace changed while reading back.");
    if (writeTarget() !== project) throw new StaleImportError("The robot project changed while reading back.");
    const readBack = useReadBackStore.getState().status[kind];
    if (readBack && readBack.state !== "imported") throw new Error(readBack.message);
  }
  // an import changes the workspace, so the file is generated again from it as it is now.
  const file = workspaceRobotFiles().files.find((entry) => entry.id === shown.id);
  if (!file || file.destination.path !== shown.destination.path) throw new StaleImportError("The file this code goes to changed before writing.");
  const result = await writeRobotProject([file], options.overwrite ? { overwrite: [options.overwrite] } : {});
  noteWritten(file);
  const now = useSettingsStore.getState();
  const location = fileLocation(now.codebaseDir, now.defaultLang, file.destination);
  const backup: BackupRef | undefined = result.lastBackupId ? { ...location, id: result.lastBackupId } : undefined;
  const replaced = options.overwrite || result.replaced.length;
  logActivity({ tone: "success", icon: "pencil", title: `Wrote ${writtenName(file)}`,
    detail: replaced ? "Tempo's version replaced the file's edits. Backup kept." : backup ? "Backup kept." : "",
    actions: backup ? ["restore-backup"] : [], backup });
}

/** What Write {n} changes did with each file it was given. */
export interface WriteReport {
  written: string[];
  /** files that need attention, left for later. */
  skipped: string[];
  failed: { id: RobotCodeFile["id"]; file: string; message: string }[];
}

/** One line for a batch of writes: what was written, what was skipped, and why each failure failed. */
export function writeReportText(report: WriteReport): string {
  const list = (names: readonly string[]) => names.join(", ");
  return [report.written.length ? `Wrote ${list(report.written)}.` : "",
    report.skipped.length ? `Skipped ${list(report.skipped)}, which ${report.skipped.length === 1 ? "needs" : "need"} you.` : "",
    ...report.failed.map((entry) => `${entry.file}: ${entry.message}`)].filter(Boolean).join(" ") || "Nothing to write.";
}

/** The selected targets survive a scan that fills in the class around a block. */
export function writeTarget(): string {
  return writeScope(true);
}

/** Within a batch every destination detail must stay put, including the class read from disk. */
function writeScope(allowHolderRefresh = false): string {
  const settings = useSettingsStore.getState();
  const lang = settings.defaultLang;
  const commands = lang === "java" && settings.wpilibYear === "2027" ? settings.commandsVersion : null;
  // Import replaces the workspace without changing its folder or leaving the editor.
  return JSON.stringify([settings.codebaseDir, lang, settings.wpilibYear, commands, settings.robotCode[lang],
    workspaceGeneration(), useProjectStore.getState().generation],
    (key, value) => allowHolderRefresh && key === "holder" ? undefined : value);
}

/**
 * Writes each file on its own, so one file that can't be written leaves the
 * others written, and leaves out files that need attention (`skip`). A change
 * of project, language, destinations or workspace during the batch stops it:
 * the files left were made for the old one. Each failure is logged.
 */
export async function writeCodeFiles(files: readonly RobotCodeFile[], skip: readonly RobotCodeFile["id"][] = []): Promise<WriteReport> {
  const report: WriteReport = { written: [], skipped: [], failed: [] };
  const target = writeTarget();
  await refreshHolders();
  const changed = writeTarget() !== target;
  const scope = writeScope();
  for (const file of files) {
    if (skip.includes(file.id)) {
      report.skipped.push(fileName(file));
      continue;
    }
    if (changed || writeScope() !== scope) {
      report.failed.push({ id: file.id, file: fileName(file), message: "The robot project or the files Tempo writes changed. Review them and write again." });
      continue;
    }
    try {
      await writeCodeFileNow(file);
      report.written.push(fileName(file));
    } catch (error) {
      const message = error instanceof ExternalEditsError ? `${fileName(file)} changed outside Tempo.` : String(errorText(error));
      report.failed.push({ id: file.id, file: fileName(file), message });
      logActivity({ tone: "danger", icon: "error", title: `Couldn't write ${fileName(file)}`, detail: `${message} The other files were written on their own.`,
        actions: ["resolve"], file: file.id });
    }
  }
  return report;
}

/** The backups the shell keeps of a file, newest first; none for a file that does not exist. */
export const listBackups = (location: { root: string; path: string }): Promise<CodeBackupEntry[]> =>
  listCodeBackups(location.root, location.path);

export const readBackup = (location: { root: string; path: string }, id?: string): Promise<CodeBackup | null> =>
  readCodeBackup(location.root, location.path, id);

/**
 * Writes a kept backup back over its file; the shell backs up the text it
 * replaces, so a restore can itself be undone. With `reviewed`, the restore
 * goes ahead only while the file and the backup are still what was shown.
 */
export async function restoreBackup(backup: BackupRef, name: string, reviewed?: { current: string; backup: string }): Promise<void> {
  const result = await withSourceLock(async () => {
    const kept = await readCodeBackup(backup.root, backup.path, backup.id);
    if (!kept) throw new Error(`That backup of ${name} is no longer kept.`);
    const current = await readCodeFile(backup.root, backup.path);
    if (reviewed && (reviewed.current !== current || reviewed.backup !== kept.contents)) {
      throw new Error(`${name} or its backup changed since it was shown. Review it again.`);
    }
    return restoreCodeBackup(backup.root, backup.path, backup.id, current);
  });
  const replaced = result.backupId ? { root: backup.root, path: backup.path, id: result.backupId } : undefined;
  logActivity({ tone: "success", icon: "undo", title: `Restored ${name}`, detail: "The backup replaced the file. The replaced text is a backup of its own.",
    actions: replaced ? ["restore-backup"] : [], backup: replaced });
}

/**
 * Copies the active field to the robot project's deploy folder, keeping a
 * backup of the copy it replaces. A pack `planner` refuses is not copied.
 */
export async function copyField(deploy: DeployState, planner: Pick<PlannerService, "parsePack"> | null,
  checkSetupTarget?: () => void): Promise<void> {
  const target = writeTarget();
  const python = useSettingsStore.getState().defaultLang === "python";
  const contents = usePackStore.getState().getActivePackToml();
  const checkTarget = () => {
    checkSetupTarget?.();
    if (writeTarget() !== target || usePackStore.getState().getActivePackToml() !== contents) {
      throw new StaleImportError("The project or field changed. Copy the field again.");
    }
  };
  await withSourceLock(async () => {
    checkTarget();
    if (!contents) throw new Error("Select a game pack first.");
    const problem = await deployPackProblem(contents, planner);
    if (problem) throw new Error(problem);
    checkTarget();
    const expectedContents = await invoke<string | null>("read_deploy_pack", { root: deploy.root, ...layout(python) });
    checkTarget();
    const result = await invoke<{ changed: boolean; backupPath: string | null; backupId?: string | null }>("write_deploy_pack", {
      root: deploy.root, expectedContents, contents, ...layout(python),
    });
    const backup = result.backupId ? { root: deploy.root, path: deploy.path, id: result.backupId } : undefined;
    logActivity({ tone: "success", icon: "duplicate", title: "Copied field to the robot",
      detail: result.backupPath ? `${deploy.path.split("/").at(-1)} replaced. Backup kept.` : `${deploy.path} created.`,
      actions: backup ? ["restore-backup"] : [], backup });
  });
}
