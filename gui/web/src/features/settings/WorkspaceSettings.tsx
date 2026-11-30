import { useEffect, useRef, useState } from "react";
import { Button } from "../../components/Button";
import { downloadWorkspace, pickWorkspaceFile } from "../../workspace/workspaceIo";
import { SettingsHold, SettingsRow, SettingsSection } from "./SettingsLayout";
import { readPreference, writePreference } from "../../workspace/preferences";

const LAST_EXPORT = "tempo-last-workspace-export";

/** when the workspace was last exported, as epoch milliseconds, or null before the first export. */
function readLastExport(): number | null {
  const value = Number(readPreference(LAST_EXPORT));
  return Number.isFinite(value) && value > 0 ? value : null;
}

/** "Last 20 Oct". */
export function lastExportText(at: number): string {
  return `Last ${new Date(at).toLocaleDateString("en-GB", { day: "numeric", month: "short" })}`;
}

/** the workspace backup: one file out, or one file in that replaces everything. */
export function WorkspaceSettings() {
  const [status, setStatus] = useState<string | null>(null);
  const [confirmImport, setConfirmImport] = useState(false);
  const [lastExport, setLastExport] = useState(readLastExport);
  const importButton = useRef<HTMLButtonElement>(null);
  const importConfirm = useRef<HTMLDivElement>(null);
  const wasConfirming = useRef(false);
  // the confirmation replaces the Import button and back again; focus follows,
  // so keys, Escape included, stay in the dialog.
  useEffect(() => {
    if (confirmImport) importConfirm.current?.querySelector<HTMLButtonElement>("button")?.focus();
    else if (wasConfirming.current) importButton.current?.focus();
    wasConfirming.current = confirmImport;
  }, [confirmImport]);

  const onExport = () => {
    downloadWorkspace();
    setStatus("Workspace file downloaded.");
    const now = Date.now();
    setLastExport(now);
    try { writePreference(LAST_EXPORT, String(now)); } catch { /* shown for this session. */ }
  };
  const onImport = async () => {
    setConfirmImport(false);
    const res = await pickWorkspaceFile();
    if (!res) return;
    setStatus(res.ok
      ? `Imported ${res.counts.paths} path(s), ${res.counts.autos} auto(s), ${res.counts.packs} pack(s).`
      : res.error);
  };

  return (
    <SettingsHold>
      <SettingsSection title="Backup">
        <SettingsRow label="Export workspace" inline
          hint="One file with every path, auto, waypoint, command, sensor, robot configuration and game pack.">
          {({ labelId }) => <>
            {lastExport != null && <span className="app-settings-value">{lastExportText(lastExport)}</span>}
            <Button size="sm" data-tutorial="workspace-export" aria-describedby={labelId} onClick={onExport}>Export</Button>
          </>}
        </SettingsRow>
        <SettingsRow label="Replace workspace" inline note="Asks before replacing the current workspace"
          hint="Replaces everything in this workspace with the file's contents.">
          {({ labelId }) => !confirmImport && <Button size="sm" ref={importButton} aria-describedby={labelId}
            onClick={() => { setStatus(null); setConfirmImport(true); }}>Import</Button>}
        </SettingsRow>
        {confirmImport && <div ref={importConfirm} className="app-settings-confirm" role="group" aria-label="Replace workspace"
          onKeyDown={(event) => { if (event.key === "Escape") { event.preventDefault(); setConfirmImport(false); } }}>
          <p className="app-settings-confirm__title">Replace the current workspace?</p>
          <p className="app-settings-confirm__body">Importing replaces all current paths, autos, waypoints, commands, sensors, robot configuration, and game packs.</p>
          <div className="app-settings-actions">
            <Button size="sm" onClick={() => setConfirmImport(false)}>Cancel</Button>
            <Button size="sm" variant="danger" onClick={onImport}>Choose replacement file…</Button>
          </div>
        </div>}
        {status && <p className="app-settings-status" role="status">{status}</p>}
      </SettingsSection>
    </SettingsHold>
  );
}
