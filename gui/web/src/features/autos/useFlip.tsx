// mirrors drive steps left/right through the editor store. A path that cannot
// be mirrored (a terrain crossing with no left/right counterpart, a pack that
// is not loaded) leaves the auto unchanged and shows the mirror's own message.
// Mirroring back from a mirrored copy that no longer mirrors its original
// waits for a confirm, since the steps then drive the original without what
// the copy changed; the copy stays in the workspace.
import { useCallback, useState, type ReactNode } from "react";
import { createPortal } from "react-dom";
import { useAutoEditorStore, type ChangedCopy } from "./autoEditorStore";
import { Modal } from "../../components/layout/Modal";
import { Button } from "../../components/Button";
import { innerNodes, type SetlistNode } from "./tree";
import { namesOf } from "../../workspace/names";

/** what the confirm of a mirror back from changed copies says about them. */
function changedCopiesMessage(copies: readonly ChangedCopy[]): string {
  if (copies.length === 1) {
    const [{ copy, original }] = copies;
    return `"${copy}" no longer mirrors "${original}". Mirroring back drives "${original}" in its place and leaves "${copy}" in Paths as it is.`;
  }
  return `${namesOf(copies.map(({ copy }) => copy))} no longer mirror their original paths. Mirroring back drives the originals in their place and leaves the copies in Paths as they are.`;
}

export function useFlip(): { flip: (nodeId: string | null) => void; modal: ReactNode } {
  const [error, setError] = useState<string | null>(null);
  const [changed, setChanged] = useState<{ nodeId: string | null; copies: readonly ChangedCopy[] } | null>(null);
  const flip = useCallback((nodeId: string | null) => {
    const result = useAutoEditorStore.getState().flip(nodeId);
    if ("error" in result) setError(result.error);
    else if ("changedCopies" in result) setChanged({ nodeId, copies: result.changedCopies });
  }, []);
  const close = () => { setError(null); setChanged(null); };
  const flipBack = () => {
    const result = changed ? useAutoEditorStore.getState().flip(changed.nodeId, { leaveChangedCopies: true }) : null;
    setChanged(null);
    if (result && "error" in result) setError(result.error);
  };
  // the modal is fixed to the viewport; a portal keeps a contained side panel
  // from becoming its positioning box.
  const modal = error != null ? createPortal(
    <Modal title="Cannot mirror" message={error} onClose={close} footer={<Button onClick={close}>Close</Button>} />,
    document.body,
  ) : changed != null ? createPortal(
    <Modal title={changed.copies.length === 1 ? "Mirror back to the original path?" : "Mirror back to the original paths?"}
      message={changedCopiesMessage(changed.copies)} onClose={close}
      footer={<><Button onClick={close}>Cancel</Button><Button variant="primary" onClick={flipBack}>Mirror back</Button></>} />,
    document.body,
  ) : null;
  return { flip, modal };
}

/** whether a mirror of this node could change a path: it holds at least one drive step. */
export function hasDriveStep(node: SetlistNode): boolean {
  return node.kind === "composer" || (node.kind === "to" && !node.code) || innerNodes(node).some(hasDriveStep);
}

/** whether a step's row offers Mirror step: a drive of a path that exists, or a group or Check that holds one. */
export function canMirror(node: SetlistNode, hasPath: (id: string) => boolean): boolean {
  return node.kind === "composer" ? hasPath(node.composerId)
    : node.kind === "to" ? !node.code
    : (node.kind === "group" || node.kind === "check") && hasDriveStep(node);
}
