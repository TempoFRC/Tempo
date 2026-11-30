import { currentPracticeFolder, practiceRealm } from "../workspace/activity";

type Invoke = <T>(cmd: string, args?: Record<string, unknown>) => Promise<T>;
type TauriGlobal = { core?: { invoke?: Invoke } };
const tauriOf = (target: Window): TauriGlobal | undefined => (target as unknown as { __TAURI__?: TauriGlobal }).__TAURI__;
const tauri = (): TauriGlobal | undefined => typeof window !== "undefined" ? tauriOf(window) : undefined;

/**
 * The desktop shell's invoke as the practice frame's host page holds it. The
 * shell injects its bridge into the top frame only; the practice editor is a
 * same-origin frame of it.
 */
function hostInvoke(): Invoke | undefined {
  if (typeof window === "undefined") return undefined;
  try {
    const host = window.parent !== window ? window.parent : window;
    const invoke = tauriOf(host)?.core?.invoke;
    const core = tauriOf(host)?.core;
    return invoke && (<T>(cmd: string, args?: Record<string, unknown>) => invoke.call(core, cmd, args) as Promise<T>);
  } catch { return undefined; }
}

/** Whether the editor runs in the desktop app, including a practice frame inside it. */
export const desktopHost = (): boolean => practiceRealm() ? !!hostInvoke() : !!tauri()?.core?.invoke;

/** Desktop file features are on in the workspace, and in practice only while a lesson holds a practice project. */
export const isTauri = (): boolean => practiceRealm() ? currentPracticeFolder() !== null && !!hostInvoke() : !!tauri()?.core?.invoke;

/** Commands a practice lesson may send, each confined to the practice folder here and again in the shell. */
const PRACTICE_COMMANDS = new Set(["read_code_file", "list_code_backups", "read_code_backup", "restore_code_backup", "write_code_file", "create_code_file", "list_code_files",
  "read_deploy_pack", "write_deploy_pack", "pick_practice_folder", "open_practice_file"]);
/** Commands that create or remove the practice folder itself. */
const PRACTICE_SETUP = new Set(["create_practice_project", "remove_practice_project"]);

/** Whether `path` names the practice folder or something inside it, spelled the way the shell returned it. */
export function insidePracticeFolder(path: string, folder = currentPracticeFolder()): boolean {
  if (!folder) return false;
  const parts = path.split(/[\\/]+/);
  if (parts.some((part) => part === "..")) return false;
  const base = folder.replace(/[\\/]+$/, "");
  return path === base || path.startsWith(`${base}/`) || path.startsWith(`${base}\\`);
}

export async function invoke<T>(cmd: string, args?: Record<string, unknown>): Promise<T> {
  if (practiceRealm()) {
    const host = hostInvoke();
    const allowed = PRACTICE_SETUP.has(cmd) || PRACTICE_COMMANDS.has(cmd) && currentPracticeFolder() !== null
      && (args?.root === undefined || typeof args.root === "string" && insidePracticeFolder(args.root));
    if (!host || !allowed) throw new Error("Desktop file access is unavailable during practice.");
    return host<T>(cmd, args);
  }
  const fn = tauri()?.core?.invoke;
  if (!fn) throw new Error("not in Tauri");
  return fn<T>(cmd, args);
}

export const writeFile = (path: string, contents: string) => invoke<void>("write_file", { path, contents });
export const readFile = (path: string) => invoke<string>("read_file", { path });
export const openExternalUrl = (url: string) => invoke<void>("open_external_url", { url });
