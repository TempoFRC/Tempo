// The page shown in place of the editor when the workspace cannot be loaded.
import React from "react";
import { isTauri } from "../platform/tauriBridge";
import { RecordAccessError, setAsideRecord, StoredRecordError } from "../workspace/persist";
import { WORKSPACE_JOURNAL_FILE } from "../workspace/workspace";

/** the folder the desktop shell keeps its record files in: each system's app data folder for org.tempofrc.patheditor. */
function appDataFolder(): string {
  const agent = navigator.userAgent;
  if (/Windows/.test(agent)) return "%APPDATA%\\org.tempofrc.patheditor";
  if (/Macintosh|Mac OS X/.test(agent)) return "~/Library/Application Support/org.tempofrc.patheditor";
  return "~/.local/share/org.tempofrc.patheditor";
}

/**
 * A record that stops the workspace from loading is named with its folder. One
 * that cannot be read as a record can be set aside: a copy stays beside it, the
 * workspace starts without it, and every other record, paths and autos among
 * them, stays as saved. A file a save could not get through is only retried:
 * the record behind it may be sound, and an import stopped there is finished
 * by its journal on the next try.
 */
export function LoadError({ error }: { error: unknown }) {
  const [failure, setFailure] = React.useState<string | null>(null);
  const record = error instanceof StoredRecordError ? error : null;
  const named = record ?? (error instanceof RecordAccessError ? error : null);
  const message = error instanceof Error ? error.message : String(error);
  const setAside = record && (() => {
    setAsideRecord(record.key, record.file).then(() => window.location.reload(),
      (reason: unknown) => setFailure(`It could not be set aside: ${reason instanceof Error ? reason.message : String(reason)}`));
  });
  return (
    <main role="alert" style={{ padding: "2rem" }}>
      <h1>Workspace could not be loaded</h1>
      <p>{message}</p>
      {named && (isTauri()
        ? <p>File: <code>{named.file}</code> in <code>{appDataFolder()}</code></p>
        : <p>Browser storage: <code>{named.key}</code></p>)}
      {record && <p>{record.file === WORKSPACE_JOURNAL_FILE
        ? "Discarding the unfinished import keeps a copy of it. Paths and autos stay as they are saved now."
        : "Setting the record aside keeps a copy of it and starts without it. Paths and autos are not changed."}</p>}
      {named && !record && <p>Nothing was discarded. Retry loading once this record can be read and written.</p>}
      <button onClick={() => window.location.reload()}>Retry loading</button>
      {setAside && <button onClick={setAside}>{record.file === WORKSPACE_JOURNAL_FILE ? "Discard the unfinished import" : "Set it aside and start"}</button>}
      {failure && <p>{failure}</p>}
    </main>
  );
}
