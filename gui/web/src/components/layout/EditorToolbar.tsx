import type { ReactNode } from "react";
import "./editorToolbar.css";

/** Whole-document actions in the editor header. */
export function EditorToolbar({ edit }: { edit?: ReactNode }) {
  return <div className="editor-toolbar" role="toolbar" aria-label="Editor">
    {edit != null && <div className="editor-toolbar__edit" role="group" aria-label="Document">{edit}</div>}
  </div>;
}
