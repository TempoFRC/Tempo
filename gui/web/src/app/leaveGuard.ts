import { useEffect, useRef } from "react";

/**
 * Work a screen does before another screen replaces it, such as flushing a
 * pending autosave. A guard returns false to keep the screen open, as an
 * invalid code draft does; it then says why on the screen itself.
 */
export type LeaveGuard = () => boolean;

const guards = new Set<{ run: LeaveGuard }>();

/** registers a guard and returns its removal. */
export function registerLeaveGuard(guard: LeaveGuard): () => void {
  const entry = { run: guard };
  guards.add(entry);
  return () => { guards.delete(entry); };
}

/** runs every registered guard; false when any of them keeps its screen open. */
export function runLeaveGuards(): boolean {
  let allowed = true;
  for (const entry of [...guards]) if (!entry.run()) allowed = false;
  return allowed;
}

/** registers `guard` for as long as the calling screen is mounted, always calling its latest version. */
export function useLeaveGuard(guard: LeaveGuard): void {
  const latest = useRef(guard);
  latest.current = guard;
  useEffect(() => registerLeaveGuard(() => latest.current()), []);
}
