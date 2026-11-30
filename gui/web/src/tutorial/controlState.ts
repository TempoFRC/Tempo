import { useEffect, useRef, type RefObject } from "react";
import type { TextQuantity } from "../units/measurements";
import { createStore } from "zustand/vanilla";
import { practiceRealm } from "../workspace/activity";

export interface ControlState {
  value?: string | number;
  quantity?: TextQuantity | null;
  active?: boolean;
  open?: boolean;
  draft?: string | null;
  matches?: (text: string) => boolean;
  commit?: () => void;
}
interface Entry { element: HTMLElement | null; state: ControlState }
export const practiceControls = createStore<{ entries: ReadonlyMap<object, Entry> }>(() => ({ entries: new Map() }));

/** React owns control values; element references only locate the highlighted control. */
export function usePracticeControl<T extends HTMLElement>(state: ControlState, supplied?: RefObject<T>): RefObject<T> {
  const own = useRef<T>(null), owner = useRef({});
  const ref = supplied ?? own;
  useEffect(() => {
    if (!practiceRealm()) return;
    const previous = practiceControls.getState().entries.get(owner.current);
    if (previous?.element === ref.current && previous.state.value === state.value && previous.state.active === state.active
      && previous.state.open === state.open && previous.state.draft === state.draft
      && previous.state.quantity?.value === state.quantity?.value && previous.state.quantity?.unit === state.quantity?.unit) {
      previous.state = state;
      return;
    }
    const entries = new Map(practiceControls.getState().entries);
    entries.set(owner.current, { element: ref.current, state });
    practiceControls.setState({ entries });
  });
  useEffect(() => () => {
    const entries = new Map(practiceControls.getState().entries);
    if (entries.delete(owner.current)) practiceControls.setState({ entries });
  }, []);
  return ref;
}

export function controlState(selector: string, entries = practiceControls.getState().entries, connected = true): ControlState | undefined {
  let match: ControlState | undefined;
  for (const { element, state } of entries.values()) {
    if (!element || connected && !element.isConnected || !element.matches(selector)) continue;
    if (match) return undefined;
    match = state;
  }
  return match;
}

export const practiceViews = createStore<Record<string, unknown>>(() => ({}));

/** Local view state stays observable while its React owner is mounted. */
export function usePracticeView(key: string, value: unknown): void {
  const serialized = JSON.stringify(value);
  useEffect(() => {
    if (practiceRealm()) practiceViews.setState({ [key]: value });
  }, [key, serialized]);
  useEffect(() => () => { if (practiceRealm()) practiceViews.setState({ [key]: undefined }); }, [key]);
}
