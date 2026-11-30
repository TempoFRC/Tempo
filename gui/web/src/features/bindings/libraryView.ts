import { readPreference, writePreference } from "../../workspace/preferences";

export type LibraryView = "commands" | "sensors" | "extensions";
const KEY = "tempo-library-view";

/** the Library tab the Library nav item opens: the one last shown. */
export function libraryView(): LibraryView {
  try {
    const view = readPreference(KEY);
    return view === "sensors" || view === "extensions" ? view : "commands";
  } catch { return "commands"; }
}

export function rememberLibraryView(view: LibraryView): void {
  try { writePreference(KEY, view); } catch { /* kept for this session. */ }
}
