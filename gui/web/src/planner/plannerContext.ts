import { createContext, useContext } from "react";
import type { PlannerService } from "./types";

export const PlannerContext = createContext<PlannerService | null>(null);

export const usePlanner = (): PlannerService => {
  const p = useContext(PlannerContext);
  if (!p) throw new Error("planner not initialized");
  return p;
};
