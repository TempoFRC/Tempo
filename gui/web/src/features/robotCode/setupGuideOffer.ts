// The setup guide opens by itself the first time the desktop app's Code
// screen shows with no robot project; after that only its button opens it.
import { readPreference, writePreference } from "../../workspace/preferences";
import { useCodeScreenStore } from "./codeScreenStore";

const KEY = "tempo.setupGuideOffered.v1";

export function offerSetupGuideOnce(): void {
  try {
    if (readPreference(KEY)) return;
    writePreference(KEY, "1");
  } catch { return; }
  const screen = useCodeScreenStore.getState();
  if (!screen.setupOpen) screen.toggleSetup();
}
