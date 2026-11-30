import { useEffect } from "react";
import type { FieldViewSession } from "../../canvas/view/useFieldView";
import { useEditorStore } from "./pathEditorStore";

/** Escape exits path editing after any open menu or active field gesture closes. */
export function usePathExit(onDone: (() => void) | undefined, viewSession: FieldViewSession | undefined) {
  useEffect(() => {
    if (!onDone) return;
    const escape = (event: KeyboardEvent) => {
      if (event.key !== "Escape" || event.defaultPrevented || event.isComposing) return;
      const target = event.target instanceof Element ? event.target : null;
      if (target?.closest('[role="dialog"], [role="alertdialog"], [role="listbox"].tempo-select__menu, [role="menu"], [role="combobox"][aria-expanded="true"]')) return;
      const control = target?.closest('[aria-controls][aria-expanded="true"]');
      const panel = control && document.getElementById(control.getAttribute("aria-controls")!);
      if (panel?.matches('[role="dialog"], [role="menu"], [role="listbox"]')) return;
      if (useEditorStore.getState()._gesture || viewSession?.current?.state.pan) return;
      event.preventDefault();
      event.stopImmediatePropagation();
      onDone();
    };
    window.addEventListener("keydown", escape, true);
    return () => window.removeEventListener("keydown", escape, true);
  }, [onDone, viewSession]);
}
