import { act } from "@testing-library/react";
import { EditorView } from "@codemirror/view";
import { EditorSelection } from "@codemirror/state";

const viewOf = (element: Element | null) => {
  const view = element && EditorView.findFromDOM(element as HTMLElement);
  if (!view) throw new Error("Expected a source editor");
  return view;
};

export const codeValue = (element: Element | null) => viewOf(element).state.doc.toString();
export const codeSelection = (element: Element | null) => viewOf(element).state.selection.main;
export function changeCode(element: HTMLElement, text: string): void {
  const view = viewOf(element);
  act(() => view.dispatch({ changes: { from: 0, to: view.state.doc.length, insert: text }, userEvent: "input" }));
}
export function selectCode(element: HTMLElement, start: number, end: number, direction = "forward"): void {
  act(() => viewOf(element).dispatch({ selection: EditorSelection.single(direction === "backward" ? end : start, direction === "backward" ? start : end) }));
}
