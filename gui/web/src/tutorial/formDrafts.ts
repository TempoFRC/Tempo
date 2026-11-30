import { useEffect } from "react";
import { createStore } from "zustand/vanilla";
import type { AvoidZoneSpec } from "../code/codegen";
import { migrateAvoidZones } from "../workspace/projectStore";
import { practiceRealm } from "../workspace/activity";

export interface PracticeForms {
  zone?: AvoidZoneSpec;
  folder?: { section: "paths" | "autos"; name: string };
  keybindQuery?: string;
}
export const practiceForms = createStore<PracticeForms>(() => ({}));
export const readPracticeForm = <K extends keyof PracticeForms>(key: K): PracticeForms[K] =>
  practiceRealm() ? practiceForms.getState()[key] : undefined;

/** Unsubmitted lesson fields survive leaving their screen and resuming practice. */
export function usePracticeForm<K extends keyof PracticeForms>(key: K, value: PracticeForms[K]): void {
  const serialized = JSON.stringify(value);
  useEffect(() => { if (practiceRealm()) practiceForms.setState({ [key]: value }); }, [key, serialized]);
}

export function decodeForms(value: PracticeForms | undefined): PracticeForms {
  if (!value || typeof value !== "object") return {};
  const result: PracticeForms = {};
  try { if (value.zone) result.zone = migrateAvoidZones([value.zone])[0]; } catch { /* Invalid draft regions are omitted. */ }
  if (value.folder && ["paths", "autos"].includes(value.folder.section) && typeof value.folder.name === "string"
    && value.folder.name.length <= 256) result.folder = { section: value.folder.section, name: value.folder.name };
  if (typeof value.keybindQuery === "string" && value.keybindQuery.length <= 256) result.keybindQuery = value.keybindQuery;
  return result;
}
