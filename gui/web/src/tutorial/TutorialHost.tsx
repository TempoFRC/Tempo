import { useEffect, useRef, useState } from "react";
import { Button } from "../components/Button";
import { withSourceLock } from "../features/sync/codeSync";
import { invoke, isTauri } from "../platform/tauriBridge";
import { enqueueBindingsPersistence } from "../features/bindings/bindingsStore";
import { setWorkspaceActivity } from "../workspace/activity";
import { settleWorkspaceWrites } from "../workspace/persist";
import { practicePreferencesQuery } from "./practicePreferences";
import { persistDisplayPreferences, useSettingsStore } from "../features/settings/settingsStore";
import "./tutorial.css";

function waitForEntry<T>(pending: Promise<T>, signal: AbortSignal): Promise<T> {
  let cancel!: () => void;
  const cancelled = new Promise<never>((_resolve, reject) => {
    cancel = () => reject(signal.reason);
    if (signal.aborted) cancel();
    else signal.addEventListener("abort", cancel, { once: true });
  });
  return Promise.race([pending, cancelled]).finally(() => signal.removeEventListener("abort", cancel));
}

/** The normal editor stays mounted, including its local code buffers and view. */
export function TutorialHost({ onClose }: { onClose: () => void }) {
  const [ready, setReady] = useState(false);
  const [booted, setBooted] = useState(false);
  const [attempt, retry] = useState(0);
  const [error, setError] = useState<string | null>(null);
  const exit = useRef<HTMLButtonElement>(null);
  const frame = useRef<HTMLIFrameElement>(null);
  const host = useRef<HTMLElement>(null);
  const settings = useRef(useSettingsStore.getState());
  const [lesson] = useState(() => new URLSearchParams(location.search).get("lesson"));
  // The address stays fixed so preference changes cannot reload the lesson.
  const [preferences] = useState(() => practicePreferencesQuery(useSettingsStore.getState()));
  useEffect(() => {
    const sendPreferences = () => frame.current?.contentWindow?.postMessage({
      type: "tempo-practice-preferences", version: 1,
      preferences: practicePreferencesQuery(useSettingsStore.getState()),
    }, location.origin);
    const unsubscribe = useSettingsStore.subscribe((next, previous) => {
      if (practicePreferencesQuery(next) !== practicePreferencesQuery(previous)) {
        persistDisplayPreferences(settings.current);
        sendPreferences();
      }
    });
    const receive = (event: MessageEvent) => {
      if (event.origin !== location.origin || event.source !== frame.current?.contentWindow || event.data?.version !== 1) return;
      if (event.data.type === "tempo-practice-exit") onClose();
      if (event.data.type === "tempo-practice-preferences-request") sendPreferences();
      if (event.data.type === "tempo-practice-ready") setBooted(true);
      if (event.data.type === "tempo-practice-failed") {
        setBooted(false);
        setError("The practice editor could not load.");
      }
      if (event.data.type === "tempo-practice-location") {
        const url = new URL(location.href);
        if (typeof event.data.lesson === "string") url.searchParams.set("lesson", event.data.lesson);
        else url.searchParams.delete("lesson");
        history.replaceState(history.state, "", url);
      }
    };
    window.addEventListener("message", receive);
    return () => { unsubscribe(); window.removeEventListener("message", receive); };
  }, [onClose]);
  useEffect(() => {
    if (!ready || booted || error) return;
    const timer = window.setTimeout(() => setError("The practice editor could not load."), 10_000);
    return () => window.clearTimeout(timer);
  }, [ready, booted, error, attempt]);
  useEffect(() => {
    let closed = false, suspended = false;
    const entry = new AbortController();
    const { signal } = entry;
    const timeout = window.setTimeout(() => entry.abort(new Error(
      "The lesson cannot start until saving finishes. Exit and try again after workspace saving completes.",
    )), 10_000);
    const url = new URL(window.location.href);
    url.searchParams.set("learn", "1");
    history.replaceState(history.state, "", url);
    // Cancellation releases each acquired queue without cancelling accepted native saves.
    void waitForEntry(withSourceLock(async () => {
      signal.throwIfAborted();
      await waitForEntry(enqueueBindingsPersistence(async () => {
        signal.throwIfAborted();
        await waitForEntry(settleWorkspaceWrites(), signal);
        signal.throwIfAborted();
        // Imports and their rollback finish before persistence changes activity.
        settings.current = useSettingsStore.getState();
        setWorkspaceActivity("suspended");
        suspended = true;
        setReady(true);
      }), signal);
    }), signal).catch((reason) => {
      if (!closed) setError(reason instanceof Error ? reason.message : String(reason));
    }).finally(() => window.clearTimeout(timeout));
    // the shell creates a practice robot project only while a lesson is open.
    if (isTauri()) void invoke("set_practice_lesson", { open: true }).catch(() => {});
    exit.current?.focus();
    return () => {
      closed = true;
      entry.abort();
      window.clearTimeout(timeout);
      if (suspended) setWorkspaceActivity("workspace");
      // the shell drops any practice project with the lesson, including one still being created.
      if (isTauri()) {
        void invoke("set_practice_lesson", { open: false }).catch(() => {});
        void invoke("remove_practice_project").catch(() => {});
      }
      queueMicrotask(() => {
        if (host.current?.isConnected) return;
        const current = new URL(location.href);
        current.searchParams.delete("learn");
        current.searchParams.delete("lesson");
        history.replaceState(history.state, "", current);
      });
    };
  }, []);
  return <section ref={host} className="tutorial-host" aria-label="Learn Tempo">
    {!booted && <div className="tutorial-host__loading"><header className="tutorial-host__bar tempo-page-header">
      <h1 className="learn-header__title">Learn Tempo</h1>
      <span className="learn-header__count">Practice session · Workspace kept in memory</span>
      <span className="learn-header__spacer" />
      <Button ref={exit} onClick={onClose}>Exit lesson</Button>
    </header>
      {error ? <><p role="alert">{error}</p>
        {ready && <Button className="tutorial-host__retry" onClick={() => { setError(null); retry((value) => value + 1); }}>Retry</Button>}
      </> : <p role="status">{ready ? "Loading the practice editor…" : "Waiting for workspace saving to finish…"}</p>}
    </div>}
    {ready ? <iframe key={attempt} ref={frame} tabIndex={booted ? 0 : -1} title="Tempo practice lessons" src={`./?practice=1&${preferences}${lesson ? `&lesson=${encodeURIComponent(lesson)}` : ""}`} />
      : null}
  </section>;
}
