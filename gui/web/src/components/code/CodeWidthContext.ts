import { createContext, type RefObject } from "react";
import type { SyntaxLanguage } from "./SyntaxCode";

export interface CodeWidthMeasurement { width: number; language: SyntaxLanguage; source: HTMLElement; editing: boolean }

/** The authored editor supplies its unwrapped width to the containing sidebar. */
export const CodeWidthContext = createContext<{
  panelRef: RefObject<HTMLElement>;
  measure: (measurement: CodeWidthMeasurement) => void;
} | null>(null);
