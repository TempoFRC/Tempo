import { useEffect, useState } from "react";
import { Button } from "../../components/Button";
import { openExternalUrl } from "../../platform/tauriBridge";
import { checkForUpdate, installUpdate, RELEASES_URL, updateCheckWanted, type AvailableUpdate } from "./updateCheck";
import "../../components/layout/toast.css";

/** A toast when a newer release exists, from the one check at startup. */
export function UpdateNotice() {
  const [update, setUpdate] = useState<AvailableUpdate | null>(null);
  const [installing, setInstalling] = useState(false);
  useEffect(() => {
    if (!updateCheckWanted()) return;
    let live = true;
    void checkForUpdate().then((found) => { if (live) setUpdate(found); });
    return () => { live = false; };
  }, []);
  if (!update) return null;
  const install = () => {
    setInstalling(true);
    void installUpdate().then((ok) => { if (!ok) setUpdate(null); });
  };
  const download = () => {
    void openExternalUrl(RELEASES_URL).catch((error) => console.warn("Could not open the releases page:", error));
    setUpdate(null);
  };
  return <div role="status" className="tempo-toast update-notice" aria-label="Update available">
    <p className="tempo-toast__title">A new version of Tempo is available</p>
    <div className="tempo-toast__actions">
      {update.installs
        ? <Button size="sm" variant="primary" disabled={installing} onClick={install}>{installing ? "Updating…" : "Restart to update"}</Button>
        : <Button size="sm" variant="primary" onClick={download}>Download</Button>}
      {!installing && <Button size="sm" variant="ghost" onClick={() => setUpdate(null)}>Dismiss</Button>}
    </div>
  </div>;
}
