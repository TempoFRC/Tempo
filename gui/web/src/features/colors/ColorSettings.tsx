// the Colors and Themes groups on the Settings Appearance tab: the theme in
// use, the presets and saved custom themes to edit, export or delete, and the
// editor for a custom theme with its preview and look-alike warnings.
import { useEffect, useMemo, useRef, useState, type ReactNode } from "react";
import { Button } from "../../components/Button";
import { IconButton } from "../../components/IconButton";
import { Icon } from "../../components/Icon";
import { Select } from "../../components/form/Select";
import { downloadTextFile, safeFilename } from "../../platform/saveFile";
import { COLOR_GROUPS, COLOR_SPECS, PRESETS, PRESET_BY_ID, type ColorName, type PresetId, type ThemeColors } from "./palette";
import { readCustom, useColorStore, type CustomTheme } from "./colorStore";
import { ThemePreview } from "./ThemePreview";
import { likenessText, likenesses } from "./warnings";
import { hexColorOf } from "./vision";
import { SettingsRow, SettingsSection } from "../settings/SettingsLayout";
import "./colorSettings.css";


/** the colours a theme file holds, as Export writes it and Import reads it. */
export interface ThemeFile { tempoColorTheme: 1; name: string; base: PresetId; colors: ThemeColors }

export function themeFile(theme: CustomTheme): ThemeFile {
  return { tempoColorTheme: 1, name: theme.name, base: theme.base, colors: theme.colors };
}

/** a custom theme from a theme file's text, with a new id, or the reason it cannot be read. */
export function readThemeFile(text: string, id: string): CustomTheme | string {
  let value: unknown;
  try { value = JSON.parse(text); } catch { return "That file is not a color theme."; }
  const file = value as Partial<ThemeFile> | null;
  if (!file || typeof file !== "object" || file.tempoColorTheme !== 1) return "That file is not a color theme.";
  return readCustom({ ...file, id }) ?? "That file is not a color theme.";
}

const newId = () => `custom-${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 7)}`;

const exportTheme = (theme: CustomTheme) =>
  downloadTextFile(safeFilename(`${theme.name}.json`, "tempo-colors.json"), `${JSON.stringify(themeFile(theme), null, 2)}\n`);

/**
 * The theme picker and the theme list. `after` renders below the list, such
 * as the Interface group; the theme editor takes the whole tab while open.
 */
export function ColorSettings({ after }: { after?: ReactNode } = {}) {
  const active = useColorStore((state) => state.active);
  const customs = useColorStore((state) => state.customs);
  const newerFile = useColorStore((state) => state.newerFile);
  const [editing, setEditing] = useState<string | null>(null);
  const [status, setStatus] = useState<string | null>(null);
  const [confirmDelete, setConfirmDelete] = useState<string | null>(null);

  /** a new custom theme from `base`'s colors (the theme in use when none is given), opened in the editor. */
  const startNew = (from?: PresetId) => {
    const preset = PRESET_BY_ID.get(from ?? active);
    const custom = customs.find((theme) => theme.id === active);
    const base: PresetId = preset?.id ?? custom?.base ?? "default";
    const colors = preset?.colors ?? custom?.colors ?? PRESET_BY_ID.get(base)!.colors;
    const taken = new Set(customs.map((theme) => theme.name));
    let name = "Custom", n = 2;
    while (taken.has(name)) name = `Custom ${n++}`;
    const theme = { id: newId(), name, base, colors };
    useColorStore.getState().saveCustom(theme);
    useColorStore.getState().choose(theme.id);
    setStatus(null);
    setEditing(theme.id);
  };

  const onImport = () => {
    const input = document.createElement("input");
    input.type = "file";
    input.accept = "application/json,.json";
    input.onchange = async () => {
      const file = input.files?.[0];
      if (!file) return;
      const theme = readThemeFile(await file.text(), newId());
      if (typeof theme === "string") { setStatus(theme); return; }
      useColorStore.getState().saveCustom(theme);
      setStatus(`Imported "${theme.name}".`);
    };
    input.click();
  };

  // where focus goes once the list has rendered: a control the last action
  // removed hands focus on, so Escape and Tab keep working in the dialog.
  const root = useRef<HTMLDivElement>(null);
  const focusNext = useRef<((list: HTMLElement) => HTMLElement | null | undefined) | null>(null);
  useEffect(() => {
    const find = focusNext.current;
    if (!find || !root.current) return;
    focusNext.current = null;
    find(root.current)?.focus();
  });
  const rowOf = (list: HTMLElement, id: string) => [...list.querySelectorAll<HTMLElement>("[data-choice]")].find((row) => row.dataset.choice === id);
  const askDelete = (id: string) => {
    focusNext.current = (list) => rowOf(list, id)?.querySelector<HTMLElement>("[data-confirm] button");
    setConfirmDelete(id);
  };
  const keep = (id: string) => {
    focusNext.current = (list) => rowOf(list, id)?.querySelector<HTMLElement>("[data-delete]");
    setConfirmDelete(null);
  };
  const remove = (theme: CustomTheme) => {
    focusNext.current = (list) => list.querySelector<HTMLElement>('[aria-label="Theme"]');
    useColorStore.getState().removeCustom(theme.id);
    setConfirmDelete(null);
    setStatus(`Deleted "${theme.name}".`);
  };
  const edited = customs.find((theme) => theme.id === editing);
  const done = () => {
    const id = editing;
    focusNext.current = (list) => id ? rowOf(list, id)?.querySelector<HTMLElement>("[data-edit]") : null;
    setEditing(null);
  };
  if (edited) return <ThemeEditor theme={edited} onDone={done} />;

  const inUse = <span className="color-theme__in-use">In use</span>;
  return (
    <div className="color-settings app-settings-tab" ref={root}>
      <SettingsSection title="Colors">
        <SettingsRow label="Theme" inline>
          {({ labelId }) => <Select aria-labelledby={labelId} aria-label="Theme" className="app-settings-select" value={active}
            onChange={(value) => useColorStore.getState().choose(value)}
            options={[...PRESETS.map((preset) => ({ value: preset.id, label: preset.label })),
              ...customs.map((theme) => ({ value: theme.id, label: theme.name }))]} />}
        </SettingsRow>
      </SettingsSection>
      <SettingsSection title="Themes">
        {PRESETS.map((preset) => <div key={preset.id} data-choice={preset.id}>
          <SettingsRow label={preset.label} hint={preset.vision !== "normal" ? preset.hint : undefined} inline>
            <span className="color-theme__actions">
              {active === preset.id && inUse}
              <Button size="sm" data-edit aria-label={`Edit ${preset.label}`} title="Edit a copy of this theme" onClick={() => startNew(preset.id)}>Edit</Button>
              <Button size="sm" aria-label={`Export ${preset.label}`}
                onClick={() => exportTheme({ id: preset.id, name: preset.label, base: preset.id, colors: preset.colors })}>Export</Button>
            </span>
          </SettingsRow>
        </div>)}
        {customs.map((theme) => <div key={theme.id} data-choice={theme.id}>
          <SettingsRow label={theme.name} inline>
            {confirmDelete === theme.id ? <span className="color-theme__actions" role="group" aria-label={`Delete ${theme.name}`} data-confirm
              onKeyDown={(event) => { if (event.key === "Escape") { event.preventDefault(); keep(theme.id); } }}>
              <Button size="sm" onClick={() => keep(theme.id)}>Cancel</Button>
              <Button size="sm" variant="danger" onClick={() => remove(theme)}>Delete</Button>
            </span> : <span className="color-theme__actions">
              {active === theme.id && inUse}
              <Button size="sm" data-edit aria-label={`Edit ${theme.name}`}
                onClick={() => { setStatus(null); useColorStore.getState().choose(theme.id); setEditing(theme.id); }}>Edit</Button>
              <Button size="sm" aria-label={`Export ${theme.name}`} onClick={() => exportTheme(theme)}>Export</Button>
              <Button size="sm" variant="danger" aria-label={`Delete ${theme.name}`} data-delete onClick={() => askDelete(theme.id)}>Delete</Button>
            </span>}
          </SettingsRow>
        </div>)}
        <SettingsRow label="Custom theme" hint="A new theme starts from the theme in use and saves as it is edited." inline>
          <Button size="sm" onClick={() => startNew()}>New theme</Button>
        </SettingsRow>
        <SettingsRow label="Import theme" hint="Adds a theme from a file that Export saved." inline>
          <Button size="sm" onClick={onImport}>Import</Button>
        </SettingsRow>
      </SettingsSection>
      {newerFile && <p className="color-settings__note">A newer version of Tempo saved these colors. Changes made here are not saved.</p>}
      {status && <p className="color-settings__status" role="status">{status}</p>}
      {after}
    </div>
  );
}

/**
 * edits a saved custom theme in place: every change saves and shows at once.
 * Escape goes back to the list as Back to themes does, keeping a typed name or
 * colour the way leaving its field does.
 */
function ThemeEditor({ theme, onDone }: { theme: CustomTheme; onDone: () => void }) {
  const [name, setName] = useState(theme.name);
  const nameField = useRef<HTMLInputElement>(null);
  useEffect(() => { nameField.current?.focus(); }, []);
  const preset = PRESET_BY_ID.get(theme.base)!;
  const visions = preset.vision === "normal" ? ["normal" as const] : [preset.vision, "normal" as const];
  const warnings = useMemo(() => likenesses(theme.colors, visions), [theme.colors, theme.base]); // eslint-disable-line react-hooks/exhaustive-deps
  const update = (patch: Partial<CustomTheme>) => useColorStore.getState().saveCustom({ ...theme, ...patch });
  const set = (color: ColorName, value: string) => update({ colors: { ...theme.colors, [color]: value.toLowerCase() } });
  const commitName = () => { const trimmed = name.trim(); if (trimmed && trimmed !== theme.name) update({ name: trimmed }); else setName(theme.name); };
  return (
    <div className="theme-editor app-settings-tab" aria-label={`Edit ${theme.name}`} role="group" onKeyDown={(event) => {
      if (event.key !== "Escape" || event.defaultPrevented) return;
      event.preventDefault();
      if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
      onDone();
    }}>
      <div className="app-settings-topbar">
        <Button size="sm" iconLeft={<Icon name="chevron-left" size={14} />} onClick={onDone}>Back to themes</Button>
        <span className="app-settings-topbar__note">Changes apply as you edit</span>
      </div>
      <SettingsSection title="Theme">
        <SettingsRow label="Name" labelsInput inline>
          {({ controlId }) => <input ref={nameField} id={controlId} className="app-settings-input app-settings-select" aria-label="Theme name"
            maxLength={60} value={name} onChange={(event) => setName(event.target.value)} onBlur={commitName}
            onKeyDown={(event) => { if (event.key === "Enter") { event.preventDefault(); commitName(); } }} />}
        </SettingsRow>
        <SettingsRow label="Start from" hint="Replaces every color with the preset's. The look-alike check uses that preset's color vision." inline>
          <Select aria-label="Start from" className="app-settings-select" value={theme.base}
            onChange={(value) => update({ base: value as PresetId, colors: PRESET_BY_ID.get(value)!.colors })}
            options={PRESETS.map((entry) => ({ value: entry.id, label: entry.label }))} />
        </SettingsRow>
        <SettingsRow label="Preview" inline>
          <span className="theme-editor__preview"><ThemePreview colors={theme.colors} label={`Preview of ${theme.name}`} /></span>
        </SettingsRow>
      </SettingsSection>
      <SettingsSection title="Colors that look alike">
        <div aria-live="polite">
          {warnings.length === 0
            ? <SettingsRow label={`No colors look alike${visions.length > 1 ? ` in normal vision or with ${preset.vision}` : ""}.`}>{null}</SettingsRow>
            : <ul className="theme-editor__warnings" aria-label="Colors that look alike">{warnings.map((w) => <li key={`${w.a} ${w.b}`}>
              <Icon name="warning" size={14} />{likenessText(w)}</li>)}</ul>}
        </div>
      </SettingsSection>
      {COLOR_GROUPS.map((group) => <SettingsSection key={group.id} title={group.label}>
        {COLOR_SPECS.filter((spec) => spec.group === group.id).map((spec) => <ColorRow key={spec.name} label={spec.label} hint={spec.hint}
          value={theme.colors[spec.name]} original={preset.colors[spec.name]} onChange={(value) => set(spec.name, value)} />)}
      </SettingsSection>)}
    </div>
  );
}

/**
 * one color: a swatch that opens the system color picker, the hex value, and
 * a reset to the starting theme's color, disabled while it is unchanged.
 */
function ColorRow({ label, hint, value, original, onChange }: {
  label: string; hint?: string; value: string; original: string; onChange: (value: string) => void;
}) {
  const [text, setText] = useState(value);
  const hexField = useRef<HTMLInputElement>(null);
  useEffect(() => setText(value), [value]);
  const commit = (next: string) => {
    const hex = hexColorOf(next);
    if (hex) { onChange(hex); setText(hex); } else setText(value);
  };
  return (
    <div className="color-row" data-color-row={label}>
      <SettingsRow label={label} hint={hint} inline>
        <span className="color-row__controls">
          <input type="color" className="color-row__picker" aria-label={`${label} color`} value={value} onChange={(event) => onChange(event.target.value)} />
          <input ref={hexField} className="color-row__hex" aria-label={`${label} hex`} value={text} spellCheck={false} maxLength={7}
            onChange={(event) => setText(event.target.value)} onBlur={(event) => commit(event.target.value)}
            onKeyDown={(event) => { if (event.key === "Enter") { event.preventDefault(); commit(event.currentTarget.value); } }} />
          <IconButton size="xs" variant="ghost" aria-label={`Reset ${label}`} title="Reset to the starting theme" disabled={value === original}
            onClick={() => { onChange(original); hexField.current?.focus(); }}>
            <Icon name="reset" size={14} />
          </IconButton>
        </span>
      </SettingsRow>
    </div>
  );
}
