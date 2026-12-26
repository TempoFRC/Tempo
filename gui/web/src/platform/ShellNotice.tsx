import { useEffect } from "react";
import { Button } from "../components/Button";
import { watchDownloads } from "./downloads";
import { dismissShellNotices, useShellNoticeStore } from "./shellNoticeStore";
import "../components/layout/toast.css";

/** A toast with what the desktop shell reported about files and links, shown until dismissed. */
export function ShellNotice() {
  const notices = useShellNoticeStore((state) => state.notices);
  useEffect(() => {
    let mounted = true;
    let stop = () => {};
    void watchDownloads().then((unlisten) => { if (mounted) stop = unlisten; else unlisten(); });
    return () => { mounted = false; stop(); };
  }, []);
  if (notices.length === 0) return null;
  return <div role="status" className="tempo-toast tempo-toast--wide shell-notice" aria-label="Files and links">
    {notices.map((notice) => <p key={notice.text} className="tempo-toast__text" role={notice.error ? "alert" : undefined}>{notice.text}</p>)}
    <div className="tempo-toast__actions">
      <Button size="sm" variant="ghost" onClick={dismissShellNotices}>Dismiss</Button>
    </div>
  </div>;
}
