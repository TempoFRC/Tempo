import { useEffect, useState } from "react";
import { Button } from "../../components/Button";
import { openLink } from "../../platform/externalLink";
import { checkForUpdate, installUpdate, RELEASES_URL, STILL_SAVING, updateCheckWanted, type AvailableUpdate } from "./updateCheck";
import "../../components/layout/toast.css";

/** A toast when a newer release exists, from the one check at startup. An install that fails stays in it with the reason and the download. */
export function UpdateNotice() {
  const [update, setUpdate] = useState<AvailableUpdate | null>(null);
  const [installing, setInstalling] = useState(false);
  const [failure, setFailure] = useState<string | null>(null);
  useEffect(() => {
    if (!updateCheckWanted()) return;
    let live = true;
    void checkForUpdate().then((found) => { if (live) setUpdate(found); });
    return () => { live = false; };
  }, []);
  if (!update) return null;
  const install = () => {
    setInstalling(true);
    setFailure(null);
    void installUpdate().then((reason) => {
      if (reason === null) return;
      setInstalling(false);
      setFailure(reason);
    });
  };
  const download = () => {
    openLink(RELEASES_URL);
    setUpdate(null);
  };
  // a save that is still running leaves the restart for another try.
  const canRestart = failure === null || failure === STILL_SAVING;
  return <div role="status" className="tempo-toast update-notice" aria-label="Update available">
    <p className="tempo-toast__title">{canRestart ? "A new version of Tempo is available" : "Tempo could not install the update"}</p>
    {failure !== null && <p className="tempo-toast__text" role="alert">{failure}</p>}
    <div className="tempo-toast__actions">
      {update.installs && canRestart
        ? <Button size="sm" variant="primary" disabled={installing} onClick={install}>{installing ? "Updating…" : "Restart to update"}</Button>
        : <Button size="sm" variant="primary" onClick={download}>Download</Button>}
      {!installing && <Button size="sm" variant="ghost" onClick={() => setUpdate(null)}>Dismiss</Button>}
    </div>
  </div>;
}
