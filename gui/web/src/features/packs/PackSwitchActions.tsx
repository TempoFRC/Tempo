import { useState, type ReactNode } from "react";
import { navigate } from "../../app/router";
import { tabScreen } from "../../app/screenTabs";
import type { MenuItem } from "../../components/navigation/Menu";
import { Modal } from "../../components/layout/Modal";
import { Field } from "../../components/form/Field";
import { Button } from "../../components/Button";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePackStore, packDocName, type PackDoc } from "./packStore";
import { usePackEditorStore } from "./packEditorStore";
import { duplicatePackDoc } from "./defaultPacks";
import { renameToml } from "./packDoc";

type Pending = { kind: "rename" | "delete"; id: string; name: string } | null;

/** the open pack's id, when the Field screen shows one. */
const openPackId = () => {
  const screen = useEditorStore.getState().screen;
  return screen.view === "packs" ? screen.id ?? null : null;
};

/** a pack as it stands, the open one with its unsaved edits. */
function currentDoc(id: string): PackDoc | null {
  const doc = usePackStore.getState().packs[id] ?? null;
  const editor = usePackEditorStore.getState();
  if (!doc || editor.id !== id) return doc;
  return { ...doc, toml: editor.toml, fieldImage: editor.fieldImage, tags: editor.tags };
}

/**
 * The quick switch's row menu for game packs: Use this pack, Duplicate,
 * Rename and Delete, with the Rename and Delete dialogs.
 */
export function usePackRowActions(): { actions: (id: string) => MenuItem[]; dialogs: ReactNode; busy: boolean } {
  const activePackId = usePackStore((s) => s.activePackId);
  const [pending, setPending] = useState<Pending>(null);
  const [draft, setDraft] = useState("");

  const rename = (id: string, name: string) => {
    const editor = usePackEditorStore.getState();
    // the open pack renames through its editor, so the edit is undoable and the autosave keeps it.
    if (editor.id === id && openPackId() === id) {
      const gesture = editor.beginGesture();
      try { usePackEditorStore.getState().setToml(renameToml(usePackEditorStore.getState().toml, name)); }
      finally { usePackEditorStore.getState().endGesture(gesture); }
    } else usePackStore.getState().renamePack(id, name);
  };
  const remove = (id: string) => {
    const open = openPackId() === id;
    usePackStore.getState().deletePack(id);
    setPending(null);
    if (open) navigate(tabScreen("packs"), { leave: false });
  };
  const actions = (id: string): MenuItem[] => {
    const doc = usePackStore.getState().packs[id];
    const name = doc ? packDocName(doc) : "";
    const items: MenuItem[] = [];
    if (id !== activePackId) items.push({ label: "Use this pack", onClick: () => usePackStore.getState().setActivePack(id) });
    items.push({ label: "Duplicate", onClick: () => {
      const source = currentDoc(id);
      if (source) navigate({ view: "packs", id: duplicatePackDoc(source).id });
    } });
    items.push({ label: "Rename", onClick: () => { setDraft(name); setPending({ kind: "rename", id, name }); } });
    items.push({ label: "Delete", danger: true, onClick: () => setPending({ kind: "delete", id, name }) });
    return items;
  };
  const save = () => {
    if (pending?.kind !== "rename") return;
    const next = draft.trim();
    if (next && next !== pending.name) rename(pending.id, next);
    setPending(null);
  };
  const dialogs = <>
    {pending?.kind === "rename" && (
      <Modal title="Rename" onClose={() => setPending(null)}
        footer={<>
          <Button onClick={() => setPending(null)}>Cancel</Button>
          <Button variant="primary" onClick={save}>Save</Button>
        </>}>
        <Field layout="stack" label="Name" value={draft} onChange={setDraft} placeholder="Name…"
          inputProps={{ autoFocus: true, onKeyDown: (event) => {
            // the dialog closes and focus returns to the button that opened it, which the Enter would press again.
            if (event.key === "Enter") { event.preventDefault(); save(); }
          } }} />
      </Modal>
    )}
    {pending?.kind === "delete" && (
      <Modal title="Delete game pack?" message={`"${pending.name}" will be removed. This cannot be undone.`} onClose={() => setPending(null)}
        footer={<>
          <Button onClick={() => setPending(null)}>Cancel</Button>
          <Button variant="danger" onClick={() => remove(pending.id)}>Delete pack</Button>
        </>} />
    )}
  </>;
  return { actions, dialogs, busy: pending != null };
}
