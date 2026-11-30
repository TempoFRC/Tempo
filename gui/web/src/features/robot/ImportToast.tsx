// The Robot screen's notice of robot setup edits read back from the robot
// code: each setting the import changed, with Undo import and the way to the
// file on the Code screen. The Code screen's Activity logs the same import.
import { useState } from "react";
import { Button } from "../../components/Button";
import { Icon } from "../../components/Icon";
import { IconButton } from "../../components/IconButton";
import { navigate } from "../../app/router";
import { useMeasurements } from "../../units/useMeasurements";
import { reportToast, undoableImport, useImportStore } from "../robotCode/importEvents";
import { undoImport } from "../robotCode/codeImports";
import "../../components/layout/toast.css";

export function ImportToast() {
  const measure = useMeasurements();
  const id = useImportStore((state) => state.toast);
  const event = useImportStore((state) => id === null ? undefined : state.events[id]);
  const result = useImportStore((state) => state.toastResult);
  const dismiss = useImportStore((state) => state.dismissToast);
  const [busy, setBusy] = useState(false);
  if (!event || !result && !undoableImport(event.id)) return null;
  const count = event.changes.length;
  const undo = async () => {
    setBusy(true);
    try { reportToast({ text: await undoImport(event.id), error: false }); }
    catch (cause) { reportToast({ text: cause instanceof Error ? cause.message : String(cause), error: true }); }
    finally { setBusy(false); }
  };
  return <div className="tempo-toast robot-import-toast" role="status" aria-label="Robot setup imported">
    <div className="robot-import-toast__head">
      <Icon name="import" size={16} className="robot-import-toast__icon" />
      <p className="tempo-toast__title">Imported {count} {count === 1 ? "edit" : "edits"} from {event.file}</p>
      <IconButton size="xs" variant="ghost" title="Dismiss" aria-label="Dismiss" onClick={dismiss}><Icon name="close" size={14} /></IconButton>
    </div>
    {event.changes.map((change, index) => <p key={index} className="tempo-toast__text">{change.before === ""
      ? `${change.label} changed in the file. Robot › ${change.card} shows it now.`
      : `${change.label} changed in the file: ${measure.text(change.before)} → ${measure.text(change.after)}. Robot › ${change.card} now shows the new value.`}</p>)}
    {result ? <p className="tempo-toast__text" role={result.error ? "alert" : undefined} data-tone={result.error ? "danger" : undefined}>{result.text}</p>
      : <div className="tempo-toast__actions">
        <Button size="sm" disabled={busy} title={event.resolved ? "Puts the Tempo edit back and shows the conflict" : "Puts the old values back and rewrites the file"}
          onClick={() => void undo()}>Undo import</Button>
        <Button size="sm" variant="ghost" onClick={() => navigate({ view: "code", id: "setup" })}>Show in Code</Button>
      </div>}
  </div>;
}
