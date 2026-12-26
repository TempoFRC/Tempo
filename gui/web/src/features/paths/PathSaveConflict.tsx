import { useState } from "react";
import { Button } from "../../components/Button";
import { Modal } from "../../components/layout/Modal";
import { useProjectStore } from "../../workspace/projectStore";
import { useEditorStore } from "./pathEditorStore";

export function PathSaveConflict() {
  const conflict = useEditorStore((s) => s.saveConflict);
  const [reviewing, setReviewing] = useState(false);
  if (!conflict) return null;
  return <>
    <Button onClick={() => setReviewing(true)}>Path changed in another tab</Button>
    {reviewing && <Modal title="Path changed in another tab"
      message="This draft was not saved. Loading the newer path discards the edits in this tab."
      onClose={() => setReviewing(false)}
      footer={<>
        <Button onClick={() => setReviewing(false)}>Keep editing</Button>
        <Button variant="danger" onClick={() => {
          const editor = useEditorStore.getState();
          const saved = editor.pathId ? useProjectStore.getState().paths[editor.pathId] : undefined;
          if (saved) editor.loadProject(saved);
          setReviewing(false);
        }}>Load saved path</Button>
      </>} />}
  </>;
}
