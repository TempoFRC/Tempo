import { beforeEach, describe, expect, it, vi } from "vitest";
import { usePoseEditorStore } from "./poseEditorStore";

beforeEach(() => usePoseEditorStore.setState({ selectedId: null, hoverId: null }));

describe("pose view state", () => {
  it("notifies subscribers only when the hovered pose changes", () => {
    const listener = vi.fn();
    const unsubscribe = usePoseEditorStore.subscribe(listener);
    const store = usePoseEditorStore.getState();
    store.setHover("depot");
    const hovered = usePoseEditorStore.getState();
    expect(hovered.hoverId).toBe("depot");
    store.setHover("depot");
    expect(usePoseEditorStore.getState()).toBe(hovered);
    expect(listener).toHaveBeenCalledTimes(1);
    store.setHover(null);
    store.setHover(null);
    expect(usePoseEditorStore.getState().hoverId).toBeNull();
    expect(listener).toHaveBeenCalledTimes(2);
    unsubscribe();
  });
});
