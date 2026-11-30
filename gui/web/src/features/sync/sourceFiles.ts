import { invoke } from "../../platform/tauriBridge";

/** What a write did: whether the file changed, and the backup it kept of the text it replaced. */
export interface CodeWriteResult { changed: boolean; backupPath: string | null; backupId?: string | null }

export const readCodeFile = (root: string, path: string) =>
  invoke<string>("read_code_file", { root, path });

export const writeCodeFile = (root: string, path: string, expectedContents: string, contents: string) =>
  invoke<CodeWriteResult>("write_code_file", { root, path, expectedContents, contents });

/** One backup the shell keeps of a file: its id, when it was saved (ms since the epoch) and its size in bytes. */
export interface CodeBackupEntry { id: string; savedAt: number; size: number }

/** A kept backup's text. */
export interface CodeBackup { id: string; contents: string; savedAt: number }

/** The backups the shell keeps of a file, newest first. */
export const listCodeBackups = (root: string, path: string) =>
  invoke<CodeBackupEntry[]>("list_code_backups", { root, path });

/** The backup `id` of a file, or its newest backup. */
export const readCodeBackup = (root: string, path: string, id?: string) =>
  invoke<CodeBackup | null>("read_code_backup", { root, path, ...(id ? { id } : {}) });

/** Writes the backup `id` over the file while it still holds `expectedContents`; the replaced text becomes a backup. */
export const restoreCodeBackup = (root: string, path: string, id: string, expectedContents: string) =>
  invoke<CodeWriteResult>("restore_code_backup", { root, path, id, expectedContents });

export const createCodeFile = (root: string, path: string, contents: string) =>
  invoke<CodeWriteResult>("create_code_file", { root, path, contents });
