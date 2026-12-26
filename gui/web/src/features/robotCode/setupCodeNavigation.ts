import { navigate } from "../../app/router";
import { routeOfFile, useCodeScreenStore, type CodeFileId } from "./codeScreenStore";

export function openCodeFromSetup(id: CodeFileId): void {
  if (!navigate({ view: "code", id: routeOfFile(id) })) return;
  const screen = useCodeScreenStore.getState();
  screen.setTab("files");
  screen.setView("whole");
  screen.closeSetup();
}
