import { useCodeSyncStore } from "./syncStore";
import { Button } from "../../components/Button";
import "../../components/layout/toast.css";

/**
 * A toast with the notices about files Live update no longer writes, shown
 * until dismissed. A blocked or paused Live update shows in the footer's sync
 * link instead.
 */
export function CodeSyncNotice() {
  const notices = useCodeSyncStore((state) => state.notices);
  if (notices.length === 0) return null;
  return <div role="status" className="tempo-toast tempo-toast--wide code-sync-notice" aria-label="Robot code sync">
    {notices.map((notice) => <p key={notice} className="tempo-toast__text">{notice}</p>)}
    <div className="tempo-toast__actions">
      <Button size="sm" variant="ghost" onClick={() => useCodeSyncStore.getState().dismissNotices()}>Dismiss</Button>
    </div>
  </div>;
}
