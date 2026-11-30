// what loading a saved auto left out, by auto: run commands and check tests
// that could not be read. Saving writes the auto without them, so the notes
// hold only until the app loads its data again.
import type { SetlistTreeLoadNote } from "./tree";
import type { AutoError } from "./validate";
import { useSettingsStore } from "../settings/settingsStore";
import { withNames } from "../../vocabulary/names";

const notes = new Map<string, readonly SetlistTreeLoadNote[]>();

export function setLoadNotes(autoId: string, list: readonly SetlistTreeLoadNote[]): void {
  if (list.length > 0) notes.set(autoId, list);
  else notes.delete(autoId);
}

/** the notes of auto `autoId`, as issues on the steps they concern, in the names Simple names
 *  picks now. They do not stop export. */
export function loadNoteIssues(autoId: string): AutoError[] {
  const simple = useSettingsStore.getState().simpleNames;
  return (notes.get(autoId) ?? []).map((note) => ({ nodeId: note.nodeId, code: "unread_saved_data",
    message: withNames(note.message, simple), notice: true }));
}
