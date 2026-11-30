import { createContext, useContext } from "react";

/** the shell's middle row, where popovers over the open screen, such as the quick switch, render. */
export const ShellMainContext = createContext<HTMLElement | null>(null);

export function useShellMain(): HTMLElement | null {
  return useContext(ShellMainContext);
}

/** true inside Learn's stage, where each screen's header is the practice bar: "Practice" and what is open. */
export const PracticeStageContext = createContext(false);

export function usePracticeStage(): boolean {
  return useContext(PracticeStageContext);
}
