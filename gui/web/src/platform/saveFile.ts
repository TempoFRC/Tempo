// shared text-file output for the export panels and robot-file export.
import { isTauri, readFile, writeFile } from "./tauriBridge";

export function safeFilename(filename: string, fallback = "tempo-source.txt"): string {
  const basename = filename.split(/[\\/]/).at(-1)?.trim() ?? "";
  return basename.replace(/[^A-Za-z0-9._-]/g, "-") || fallback;
}

export function downloadTextFile(filename: string, contents: string): void {
  const blob = new Blob([contents], { type: "text/plain;charset=utf-8" });
  const url = URL.createObjectURL(blob);
  try {
    const anchor = document.createElement("a");
    anchor.href = url;
    anchor.download = filename;
    anchor.click();
  } finally {
    URL.revokeObjectURL(url);
  }
}

/** read `dir/filename` in the Tauri workspace; null in the browser or when the file is missing. */
export async function readTextFile(dir: string, filename: string): Promise<string | null> {
  if (!isTauri() || !filename.trim()) return null;
  try { return await readFile(`${dir}/${filename}`); } catch { return null; }
}

/** write under `dir/` in the Tauri workspace, or download in the browser.
 *  Rejects with the shell's message when the write fails, so a caller can
 *  show that generated code did not reach the project. */
export async function saveTextFile(dir: string, filename: string, contents: string): Promise<void> {
  if (isTauri()) {
    await writeFile(`${dir}/${filename}`, contents);
    return;
  }
  downloadTextFile(filename, contents);
}
