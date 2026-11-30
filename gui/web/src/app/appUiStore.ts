import { create } from "zustand";
import type { SettingsTab } from "../features/settings/SettingsModal";

/** app-level UI that outlives any one screen: the Settings modal and the quick switch. */
interface AppUiState {
  settingsOpen: boolean;
  settingsTab: SettingsTab | undefined;
  quickSwitchOpen: boolean;
  openSettings: (tab?: SettingsTab) => void;
  closeSettings: () => void;
  setQuickSwitch: (open: boolean) => void;
  toggleQuickSwitch: () => void;
}

export const useAppUiStore = create<AppUiState>((set) => ({
  settingsOpen: false,
  settingsTab: undefined,
  quickSwitchOpen: false,
  openSettings: (settingsTab) => set({ settingsOpen: true, settingsTab, quickSwitchOpen: false }),
  closeSettings: () => set({ settingsOpen: false, settingsTab: undefined }),
  setQuickSwitch: (quickSwitchOpen) => set((state) => state.quickSwitchOpen === quickSwitchOpen ? state : { quickSwitchOpen }),
  toggleQuickSwitch: () => set((state) => ({ quickSwitchOpen: !state.quickSwitchOpen })),
}));
