// The page side of file exports in the desktop app. The page saves a file
// through an `<a download>` click (workspace/workspaceIo.ts, saveFile.ts), the
// shell places it in the Downloads folder (desktop/src/downloads.rs), and its
// event names the file and the folder for the shell notice.
import { showShellNotice, type ShellNotice } from "./shellNoticeStore";

/** the shell's event for a download that ended. */
export const DOWNLOAD_EVENT = "tempo://download";

/** A download that ended, as the shell reports it. */
export interface FinishedDownload {
  name: string;
  /** the folder the file was saved in; empty when the shell found no folder to use. */
  folder: string;
  saved: boolean;
}

type TauriGlobal = {
  event?: { listen?: <T>(event: string, handler: (e: { payload: T }) => void) => Promise<() => void> };
};

/** the line the notice shows for `download`. */
export function downloadNotice(download: FinishedDownload): ShellNotice {
  if (download.saved) return { text: `Saved ${download.name} in ${download.folder}`, error: false };
  return { text: download.folder ? `Could not save ${download.name} in ${download.folder}` : `Could not save ${download.name}`, error: true };
}

/** Show every download the shell reports. Does nothing outside the desktop app. Returns a teardown. */
export async function watchDownloads(): Promise<() => void> {
  const listen = (window as unknown as { __TAURI__?: TauriGlobal }).__TAURI__?.event?.listen;
  if (!listen) return () => {};
  return listen<FinishedDownload>(DOWNLOAD_EVENT, (event) => showShellNotice(downloadNotice(event.payload)));
}
