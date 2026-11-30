// view state for the Waypoints screen: which entry is selected and which is
// hovered, the field tool, and whether the field draws the paths using the
// selection. The list, the field and the details all read it, so one pick
// lights up all three. Never saved.
import { create } from "zustand";

/** Select picks and drags entries; Waypoint and Landmark place one where the field is clicked. */
export type PoseTool = "select" | "waypoint" | "landmark";

interface PoseEditorState {
  selectedId: string | null;
  hoverId: string | null;
  tool: PoseTool;
  showUses: boolean;
  select: (id: string | null) => void;
  setHover: (id: string | null) => void;
  setTool: (tool: PoseTool) => void;
  setShowUses: (showUses: boolean) => void;
}

export const usePoseEditorStore = create<PoseEditorState>((set) => ({
  selectedId: null,
  hoverId: null,
  tool: "select",
  showUses: true,
  select: (selectedId) => set({ selectedId }),
  setHover: (hoverId) => set((s) => (s.hoverId === hoverId ? s : { hoverId })),
  setTool: (tool) => set({ tool }),
  setShowUses: (showUses) => set({ showUses }),
}));
