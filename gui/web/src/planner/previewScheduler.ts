import { nextTask } from "./nextTask";

/** a preview's work; `pass` is aborted when the scheduler abandons it. */
type PreviewTask = (pass: AbortSignal) => void | Promise<void>;

export interface PreviewSchedulerOptions {
  /** how a request waits for its turn; the next task by default. */
  defer?: (run: () => void) => () => void;
  /**
   * how long one preview may hold the slot. A preview still running then is
   * abandoned: its signal aborts, `onAbandon` runs and the waiting request
   * starts. The abandoned preview runs on; whether what it finishes later
   * still counts is the caller's to decide.
   */
  abandonAfterMs?: number;
  onAbandon?: () => void;
  /**
   * whether a request made while a preview runs aborts that preview's signal:
   * its result is obsolete once a newer request waits. The preview keeps the
   * slot until its task settles, which a task that passes the signal to the
   * planner does at the planner's next step.
   */
  supersede?: boolean;
  /**
   * how long a preview runs before a newer request may supersede it. A request
   * made sooner waits and aborts the preview at this age if it is still
   * running. Requests arriving faster than a preview takes would otherwise
   * abort every preview before it lands: WebKit delivers pointer moves at the
   * device rate (about 1 kHz) where Chromium delivers one per frame.
   */
  supersedeAfterMs?: number;
}

/**
 * one running preview and one replaceable request. The request is sent on the
 * next task (`defer`), so edits made in one task share one plan and its result
 * can be back before the next frame; a request made while one runs waits for it.
 */
export function createPreviewScheduler(onError: (error: unknown) => void, options: PreviewSchedulerOptions = {}) {
  const { defer = nextTask, abandonAfterMs = Infinity, onAbandon, supersede = false, supersedeAfterMs = 0 } = options;
  let pending: PreviewTask | null = null;
  let cancelDispatch: (() => void) | null = null;
  // the preview holding the slot.
  let running: AbortController | null = null;
  let runningSince = 0;
  // the timer that supersedes the running preview once it is old enough.
  let supersedeTimer: ReturnType<typeof setTimeout> | undefined;

  const release = (pass: AbortController) => {
    if (running !== pass) return;
    running = null;
    clearTimeout(supersedeTimer);
    supersedeTimer = undefined;
    dispatch();
  };

  const supersedeRunning = () => {
    const pass = running;
    if (pass === null || pending === null || supersedeTimer !== undefined) return;
    const wait = runningSince + supersedeAfterMs - Date.now();
    if (wait <= 0) { pass.abort(); return; }
    supersedeTimer = setTimeout(() => {
      supersedeTimer = undefined;
      if (running === pass && pending !== null) pass.abort();
    }, wait);
  };

  const dispatch = () => {
    if (running !== null || cancelDispatch !== null || pending === null) return;
    cancelDispatch = defer(async () => {
      cancelDispatch = null;
      const task = pending;
      pending = null;
      if (!task) return;
      const pass = new AbortController();
      running = pass;
      runningSince = Date.now();
      const watchdog = Number.isFinite(abandonAfterMs) ? setTimeout(() => {
        if (running !== pass) return;
        pass.abort();
        onAbandon?.();
        release(pass);
      }, abandonAfterMs) : undefined;
      try {
        await task(pass.signal);
      } catch (error) {
        if (!pass.signal.aborted) onError(error);
      } finally {
        clearTimeout(watchdog);
        release(pass);
      }
    });
  };

  return {
    schedule(task: PreviewTask): void {
      pending = task;
      if (supersede) supersedeRunning();
      dispatch();
    },
    /** running work retains its slot; the caller invalidates its result separately. */
    cancel(): void {
      pending = null;
      clearTimeout(supersedeTimer);
      supersedeTimer = undefined;
      cancelDispatch?.();
      cancelDispatch = null;
    },
  };
}
