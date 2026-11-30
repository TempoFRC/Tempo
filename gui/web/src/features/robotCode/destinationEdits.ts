import { useSettingsStore } from "../settings/settingsStore";
import type { CodeHome, Piece } from "./destinations";

/** Gives one of the current language's pieces a file, or (null) takes its file away, which leaves the piece shown to copy. */
export function setHome(piece: Piece, home: CodeHome | null): void {
  const current = useSettingsStore.getState();
  const lang = current.defaultLang;
  const { [piece]: _old, ...rest } = current.robotCode[lang].homes;
  current.update({ robotCode: { ...current.robotCode, [lang]: { ...current.robotCode[lang], homes: home ? { ...rest, [piece]: home } : rest } } });
}

/** Adds the current language's autos to the auto chooser, or leaves them out. On stores nothing. */
export function setChooser(on: boolean): void {
  const current = useSettingsStore.getState();
  const lang = current.defaultLang;
  const { chooser: _chooser, ...rest } = current.robotCode[lang];
  current.update({ robotCode: { ...current.robotCode, [lang]: on ? rest : { ...rest, chooser: false } } });
}
