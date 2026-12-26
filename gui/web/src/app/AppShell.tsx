import { useState, type ReactNode } from "react";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { SettingsModal } from "../features/settings/SettingsModal";
import { useCodeSyncStore } from "../features/sync/syncStore";
import { selectSyncSummary, syncSummaryText } from "../features/sync/syncSummary";
import { CodeSyncNotice } from "../features/sync/CodeSyncNotice";
import { UpdateNotice } from "../features/updates/UpdateNotice";
import { useWorkspaceActivity } from "../workspace/activity";
import { desktopHost, isTauri, openExternalUrl } from "../platform/tauriBridge";
import { ShellNotice } from "../platform/ShellNotice";
import { Modal } from "../components/layout/Modal";
import { Icon } from "../components/Icon";
import { Menu } from "../components/navigation/Menu";
import { openLink } from "../platform/externalLink";
import { Button } from "../components/Button";
import { useProjectStore, type FolderSection } from "../workspace/projectStore";
import { IconButton } from "../components/IconButton";
import { ClosestRemovalNotice } from "./ClosestRemovalNotice";
import { useAppUiStore } from "./appUiStore";
import { navigate } from "./router";
import { activeTab, focusTabFallback, SCREEN_TABS, tabScreen } from "./screenTabs";
import { PracticeStageContext, ShellMainContext } from "./shellMain";
import { useShallow } from "zustand/react/shallow";
import "./appShell.css";

const DOCS_URL = "https://docs.tempofrc.com/";

export const DONATE_URL = "https://checkout.square.site/merchant/ML0R1476JKAT8/checkout/EMRU53TKKUEYTV6NPYSRLAIT?src=webqr";

/** what Learn puts around the practice editor: its own header, the lesson panel, and the footer's note. */
export interface LearnChrome {
  header: ReactNode;
  aside: ReactNode;
}

/**
 * Every screen sits in the same frame: the screen's own 48px header and body
 * fill the middle row, and the footer under it holds the screen tabs, the
 * robot code sync link and Settings. The Settings modal and the toasts live
 * here, so they open over any screen.
 */
export function AppShell({ children, learn, onLearn }: { children: ReactNode; learn?: LearnChrome; onLearn?: () => void }) {
  const [main, setMain] = useState<HTMLElement | null>(null);
  const settingsOpen = useAppUiStore((state) => state.settingsOpen);
  const settingsTab = useAppUiStore((state) => state.settingsTab);
  return (
    <div className={learn ? "app-shell app-shell--learn" : "app-shell"}>
      {learn && <header className="app-shell__header tempo-page-header">{learn.header}</header>}
      <div className="app-shell__middle">
        <div ref={setMain} className="app-shell__main" data-testid="app-main">
          <ShellMainContext.Provider value={main}>
            <PracticeStageContext.Provider value={!!learn}>{children}</PracticeStageContext.Provider>
          </ShellMainContext.Provider>
        </div>
        {learn?.aside}
      </div>
      <AppFooter learn={!!learn} onLearn={onLearn} />
      <div className="tempo-toasts">
        <ClosestRemovalNotice />
        {!learn && <WorkspaceSaveNotice />}
        <ShellNotice />
        {!learn && desktopHost() && <CodeSyncNotice />}
        {!learn && <UpdateNotice />}
      </div>
      {settingsOpen && <SettingsModal initialTab={settingsTab} onClose={() => useAppUiStore.getState().closeSettings()} />}
    </div>
  );
}

function WorkspaceSaveNotice() {
  const saving = useProjectStore((s) => s.saving);
  const retry = useProjectStore((s) => s.retrySave);
  return (["paths", "autos"] as const).map((section: FolderSection) => {
    const state = saving[section];
    if (!state || state.pending) return null;
    return <div role="alert" key={section} className="tempo-toast tempo-toast--wide">
      <p className="tempo-toast__title">{section === "paths" ? "Paths" : "Autos"} could not be saved</p>
      <p className="tempo-toast__text">{state.error} Keep this window open until the save succeeds.</p>
      <div className="tempo-toast__actions"><Button size="sm" onClick={() => retry(section)}>Retry save</Button></div>
    </div>;
  });
}

function AppFooter({ learn, onLearn }: { learn: boolean; onLearn?: () => void }) {
  const screen = useEditorStore((state) => state.screen);
  const active = learn ? null : activeTab(screen);
  return (
    <footer className="app-footer">
      <div className="app-footer__left">{!learn && screen.view === "home" && <DonateLink />}</div>
      <nav className="app-footer__nav" aria-label="Screens">
        {SCREEN_TABS.map((tab) => (
          <a key={tab.value} href={`#${tab.value}`} className="app-footer__tab" data-nav={tab.value}
            aria-current={tab.value === active ? "page" : "false"}
            onClick={(event) => { event.preventDefault(); const next = tabScreen(tab.value); navigate(next); focusTabFallback(tab.value, next); }}>
            <Icon name={tab.icon} />
            <span>{tab.label}</span>
          </a>
        ))}
      </nav>
      <div className="app-footer__right">
        {learn ? <span className="app-footer__note">Practice workspace</span> : <SyncStatusLink />}
        {!learn && screen.view !== "home" && onLearn && <Menu label="Help" side="above"
          trigger={(open, toggle) => <IconButton variant={open ? "default" : "ghost"} aria-label="Help" title="Help"
            aria-haspopup="menu" aria-expanded={open} onClick={toggle}><Icon name="info" /></IconButton>}
          items={[
            { label: "Interactive lessons", onClick: onLearn },
            { label: "Docs", onClick: () => isTauri() ? openLink(DOCS_URL) : window.open(DOCS_URL, "_blank", "noopener,noreferrer") },
            { label: "Keyboard shortcuts", onClick: () => useAppUiStore.getState().openSettings("shortcuts") },
          ]} />}
        <IconButton aria-label="Settings" title="Settings" data-nav="settings"
          onClick={() => useAppUiStore.getState().openSettings()}><Icon name="settings" /></IconButton>
      </div>
    </footer>
  );
}

/** the robot code sync state, linking to the Code screen; hidden while nothing needs attention or waits, and in the browser build. */
function SyncStatusLink() {
  const summary = useCodeSyncStore(useShallow(selectSyncSummary));
  const text = syncSummaryText(summary);
  if (!text || !desktopHost()) return null;
  return (
    <a href="#code" className="app-footer__sync" title="Robot code sync" data-state={summary.needs > 0 ? "needs" : "waiting"}
      onClick={(event) => { event.preventDefault(); navigate({ view: "code" }); }}>
      <span className="app-footer__dot" aria-hidden="true" />
      {text}
    </a>
  );
}

/** the donation link Home shows while the workspace is open and Settings > Donate button is on. */
function DonateLink() {
  const showDonate = useSettingsStore((state) => state.showDonate);
  const activity = useWorkspaceActivity();
  const [error, setError] = useState(false);
  if (!showDonate || activity !== "workspace") return null;
  const open = (event: React.MouseEvent<HTMLAnchorElement>) => {
    if (!isTauri()) return;
    event.preventDefault();
    setError(false);
    void openExternalUrl(event.currentTarget.href).catch(() => setError(true));
  };
  return <>
    <a className="app-footer__donate" target="_blank" rel="noopener noreferrer" href={DONATE_URL}
      onClick={open} onAuxClick={(event) => { if (event.button === 1) open(event); }}>
      Donate to Team 10219
    </a>
    {error && <Modal title="Could not open donation page"
      message="The system browser could not open the donation link. Try again."
      onClose={() => setError(false)} />}
  </>;
}
