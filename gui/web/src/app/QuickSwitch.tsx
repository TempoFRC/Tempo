import { useEffect, useMemo, useRef, useState, type KeyboardEvent, type ReactNode } from "react";
import { createPortal } from "react-dom";
import { useProjectStore } from "../workspace/projectStore";
import { uniqueName } from "../workspace/names";
import { readPreference, writePreference } from "../workspace/preferences";
import { packDocName, packDocView, usePackStore } from "../features/packs/packStore";
import { PackThumb } from "../features/packs/PackThumb";
import { missingDefaultPacks, restoreDefaultPacks } from "../features/packs/defaultPacks";
import { usePackRowActions } from "../features/packs/PackSwitchActions";
import type { MenuItem } from "../components/navigation/Menu";
import { PackImportModal } from "../features/packs/PackImportModal";
import { Modal } from "../components/layout/Modal";
import { Field } from "../components/form/Field";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { MAX_SETLIST_STRING_LENGTH } from "../features/autos/tree";
import { collectHomePreview, type HomePreview } from "../features/home/homePreview";
import { useHomePreviewPlans } from "../features/home/useHomePreviewPlans";
import { FieldThumb } from "../features/home/FieldThumb";
import { autoDuration, formatDuration, pathDuration } from "../features/home/documentSummary";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useTheme } from "../features/colors/colorStore";
import { useMeasurements } from "../units/useMeasurements";
import { commandIn } from "../features/keybinds/keybindStore";
import { zoomShortcut } from "../platform/uiZoom";
import { isTyping } from "./typingTarget";
import { Button } from "../components/Button";
import { Icon } from "../components/Icon";
import { navigate } from "./router";
import { useAppUiStore } from "./appUiStore";
import { useRecentDocuments, type DocumentKind } from "./recentDocuments";
import { useShellMain } from "./shellMain";
import "./quickSwitch.css";

type View = "list" | "grid";

const COPY: Record<DocumentKind, { noun: string; plural: string; dialog: string; placeholder: string; search: string; create: string }> = {
  path: { noun: "path", plural: "paths", dialog: "Switch path", placeholder: "Switch to a path…", search: "Search paths", create: "New path" },
  auto: { noun: "auto", plural: "autos", dialog: "Switch auto", placeholder: "Switch to an auto…", search: "Search autos", create: "New auto" },
  pack: { noun: "game pack", plural: "game packs", dialog: "Switch game pack", placeholder: "Switch to a game pack…", search: "Search game packs", create: "New pack" },
};

/** the view each kind opens in until changed: paths as thumbnails, autos and packs as a list. */
const DEFAULT_VIEW: Record<DocumentKind, View> = { path: "grid", auto: "list", pack: "list" };
const viewKey = (kind: DocumentKind) => `tempo-quick-switch-view:${kind}`;

function readView(kind: DocumentKind): View {
  try {
    const stored = readPreference(viewKey(kind));
    return stored === "list" || stored === "grid" ? stored : DEFAULT_VIEW[kind];
  } catch { return DEFAULT_VIEW[kind]; }
}

interface Item {
  id: string;
  name: string;
  /** the second line of a list row. */
  meta: string;
  /** the time a thumbnail card shows. */
  time?: string;
  /** shown in the accent color, as the active field is. */
  tag?: boolean;
  thumb: (current: boolean) => ReactNode;
  /** the row menu's actions, in the list view. */
  actions?: MenuItem[];
}

interface Group { title?: string; items: Item[] }

const matches = (name: string, query: string) => name.toLowerCase().includes(query.trim().toLowerCase());

/**
 * The popover that switches the open path, auto or game pack. The header's
 * document name and Ctrl+B open it (DocSwitch); Esc, picking a document or
 * the document name again close it.
 */
export function QuickSwitch({ kind, currentId, onClose }: { kind: DocumentKind; currentId: string | null; onClose: () => void }) {
  const copy = COPY[kind];
  const host = useShellMain();
  const [query, setQuery] = useState("");
  const [view, setViewState] = useState<View>(() => readView(kind));
  const [highlight, setHighlight] = useState(0);
  const [importing, setImporting] = useState(false);
  const dialog = useRef<HTMLDivElement>(null);
  const input = useRef<HTMLInputElement>(null);
  const packActions = usePackRowActions();
  const documentActions = useDocumentRowActions(kind === "pack" ? null : kind);
  const items = useItems(kind, kind === "pack" ? packActions.actions : documentActions.actions);
  const recent = useRecentDocuments((state) => state.recent[kind]);
  const defaultsMissing = usePackStore((state) => kind === "pack" && missingDefaultPacks(state.packs).length > 0);
  const setView = (next: View) => {
    setViewState(next);
    try { writePreference(viewKey(kind), next); } catch { /* kept for this session. */ }
  };

  const groups = useMemo((): Group[] => {
    if (query.trim()) return [{ title: "Matches", items: items.filter((item) => matches(item.name, query)) }];
    if (kind === "pack") return [{ items }];
    const byId = new Map(items.map((item) => [item.id, item]));
    const recentItems = recent.map((id) => byId.get(id)).filter((item): item is Item => item != null);
    const recentIds = new Set(recentItems.map((item) => item.id));
    return [{ title: "Recent", items: recentItems }, { title: `All ${copy.plural}`, items: items.filter((item) => !recentIds.has(item.id)) }];
  }, [items, query, recent, kind, copy.plural]);
  const flat = useMemo(() => groups.flatMap((group) => group.items), [groups]);
  useEffect(() => setHighlight(0), [query, view]);
  useEffect(() => { input.current?.focus(); }, []);

  // a press outside the popover and the switch button closes it.
  useEffect(() => {
    const dismiss = (event: PointerEvent) => {
      const target = event.target instanceof Element ? event.target : null;
      if (!target || dialog.current?.contains(target) || target.closest("[data-doc-switch]") || target.closest(".tempo-modal__backdrop")) return;
      onClose();
    };
    document.addEventListener("pointerdown", dismiss);
    return () => document.removeEventListener("pointerdown", dismiss);
  }, [onClose]);

  const open = (id: string) => {
    if (id === currentId) { onClose(); return; }
    navigate(kind === "pack" ? { view: "packs", id } : { view: kind, id });
  };
  const create = () => {
    if (kind === "pack") {
      const packs = usePackStore.getState();
      const name = uniqueName("New Pack", Object.values(packs.packs).map(packDocName));
      navigate({ view: "packs", id: packs.newPack(name).id });
      return;
    }
    const projects = useProjectStore.getState();
    const section = kind === "path" ? projects.paths : projects.autos;
    const name = uniqueName(kind === "path" ? "New Path" : "New Auto", Object.values(section).map((item) => item.name));
    const created = kind === "path" ? projects.newPath(name) : projects.newAuto(name);
    navigate({ view: kind, id: created.id });
  };

  const onKeyDown = (event: KeyboardEvent<HTMLDivElement>) => {
    // a key pressed in the switch is the switch's: the document behind it, with its selection, never sees
    // it. The toggle binding, which closes the switch, and the app's zoom keys still reach the window.
    if (commandIn(event.nativeEvent, kind === "auto" ? "autos" : "paths") !== "global.toggleList" && !zoomShortcut(event.nativeEvent)) {
      event.stopPropagation();
    }
    if (importing || packActions.busy || documentActions.busy) return;
    // an open row menu closes on its own Escape.
    if (event.target instanceof Element && event.target.closest('[role="menu"]')) return;
    if (event.key === "Escape") { event.preventDefault(); event.stopPropagation(); onClose(); return; }
    if (event.key === "ArrowDown" || event.key === "ArrowUp") {
      event.preventDefault();
      if (flat.length === 0) return;
      setHighlight((at) => (at + (event.key === "ArrowDown" ? 1 : flat.length - 1)) % flat.length);
    } else if (event.key === "Enter" && event.target === input.current) {
      event.preventDefault();
      const item = flat[highlight];
      if (item) open(item.id);
    }
  };

  useEffect(() => {
    dialog.current?.querySelector(`[data-highlight="true"]`)?.scrollIntoView?.({ block: "nearest" });
  }, [highlight]);

  let index = -1;
  const body = (
    <div ref={dialog} className="quick-switch" role="dialog" aria-label={copy.dialog} onKeyDown={onKeyDown}>
      <div className="quick-switch__search">
        <Icon name="search" />
        <input ref={input} type="text" value={query} placeholder={copy.placeholder} aria-label={copy.search}
          spellCheck={false} autoComplete="off" onChange={(event) => setQuery(event.target.value)} />
        <kbd className="tempo-kbd">Ctrl+B</kbd>
      </div>
      <div className="quick-switch__bar">
        <div className="quick-switch__views" role="group" aria-label="View">
          <button type="button" aria-label="List view" title="List view" aria-pressed={view === "list"} onClick={() => setView("list")}><Icon name="legend" /></button>
          <button type="button" aria-label="Thumbnail view" title="Thumbnail view" aria-pressed={view === "grid"} onClick={() => setView("grid")}><Icon name="grid" /></button>
        </div>
        <span className="quick-switch__spacer" />
        {kind === "pack" && <Button size="sm" onClick={() => setImporting(true)}>Import</Button>}
        <Button size="sm" iconLeft={<Icon name="plus" size={14} />} onClick={create}>{copy.create}</Button>
      </div>
      <div className="quick-switch__list">
        {flat.length === 0 && <p className="quick-switch__empty">{query.trim() ? `No ${copy.plural} match "${query.trim()}".` : `No ${copy.plural}`}</p>}
        {groups.map((group, groupIndex) => group.items.length > 0 && <section key={group.title ?? groupIndex} aria-label={group.title}>
          {group.title && <h3 className="quick-switch__group">{group.title}</h3>}
          <div className={view === "grid" ? "quick-switch__grid" : "quick-switch__rows"}>
            {group.items.map((item) => {
              index++;
              const current = item.id === currentId;
              const lit = index === highlight;
              return view === "grid"
                ? <button key={item.id} type="button" className="quick-switch__card" data-switch-item={item.id} data-current={current || undefined} data-highlight={lit || undefined}
                  aria-current={current ? "page" : undefined} onClick={() => open(item.id)}>
                  <span className="quick-switch__thumb quick-switch__thumb--wide">{item.thumb(current)}</span>
                  <span className="quick-switch__card-line"><span className="quick-switch__name">{item.name}</span>
                    {item.time && <span className="quick-switch__time">{item.time}</span>}</span>
                </button>
                : <div key={item.id} className="quick-switch__row-wrap" data-actions={item.actions ? true : undefined}>
                  <button type="button" className="quick-switch__row" data-switch-item={item.id} data-current={current || undefined} data-highlight={lit || undefined}
                    aria-current={current ? "page" : undefined} onClick={() => open(item.id)}>
                    {kind === "pack" && <span className="quick-switch__thumb">{item.thumb(current)}</span>}
                    <span className="quick-switch__text"><span className="quick-switch__name">{item.name}</span>
                      {item.meta && <span className="quick-switch__meta" data-tag={item.tag || undefined}>{item.meta}</span>}</span>
                    {current && <Icon name="check" className="quick-switch__check" label="Open now" />}
                  </button>
                  {item.actions && <RowMenu name={item.name} items={item.actions} />}
                </div>;
            })}
          </div>
        </section>)}
      </div>
      {defaultsMissing && <div className="quick-switch__footer">
        <Button size="sm" variant="ghost" onClick={() => { restoreDefaultPacks(); input.current?.focus(); }}>Restore default packs</Button>
      </div>}
      {packActions.dialogs}
      {documentActions.dialogs}
      {importing && <PackImportModal onClose={() => setImporting(false)} onImported={(id) => { setImporting(false); navigate({ view: "packs", id }); }} />}
    </div>
  );
  return host ? createPortal(body, host) : body;
}

/**
 * A row's "…" menu. It is fixed to the window under its button, so the
 * scrolling list does not clip it. Arrow keys walk it; Escape, Tab or a press
 * outside close it and hand focus back to the button.
 */
function RowMenu({ name, items }: { name: string; items: MenuItem[] }) {
  const [at, setAt] = useState<{ top: number; right: number } | null>(null);
  const button = useRef<HTMLButtonElement>(null);
  const menu = useRef<HTMLDivElement>(null);
  const close = (focus: boolean) => { setAt(null); if (focus) button.current?.focus(); };
  useEffect(() => {
    if (!at) return;
    menu.current?.querySelector<HTMLElement>('[role="menuitem"]')?.focus();
    const outside = (event: PointerEvent) => {
      const target = event.target instanceof Node ? event.target : null;
      if (target && (menu.current?.contains(target) || button.current?.contains(target))) return;
      setAt(null);
    };
    document.addEventListener("pointerdown", outside, true);
    return () => document.removeEventListener("pointerdown", outside, true);
  }, [at]);
  const toggle = () => {
    if (at) { setAt(null); return; }
    const rect = button.current!.getBoundingClientRect();
    setAt({ top: rect.bottom + 4, right: window.innerWidth - rect.right });
  };
  const onKeyDown = (event: KeyboardEvent<HTMLDivElement>) => {
    const rows = [...menu.current?.querySelectorAll<HTMLElement>('[role="menuitem"]') ?? []];
    const index = rows.indexOf(document.activeElement as HTMLElement);
    if (event.key === "Escape" || event.key === "Tab") { event.preventDefault(); event.stopPropagation(); close(true); return; }
    if (event.key !== "ArrowDown" && event.key !== "ArrowUp" && event.key !== "Home" && event.key !== "End") return;
    event.preventDefault();
    event.stopPropagation();
    const next = event.key === "Home" ? 0 : event.key === "End" ? rows.length - 1
      : (index + (event.key === "ArrowDown" ? 1 : rows.length - 1)) % rows.length;
    rows[next]?.focus();
  };
  return <span className="quick-switch__actions">
    <button ref={button} type="button" className="quick-switch__more" aria-label={`Actions for ${name}`} title="Actions"
      aria-haspopup="menu" aria-expanded={at != null} onClick={toggle}><Icon name="more" size={14} /></button>
    {at && <div ref={menu} role="menu" aria-label={`Actions for ${name}`} className="quick-switch__menu"
      style={{ top: at.top, right: at.right }} onKeyDown={onKeyDown}>
      {items.map((item) => <button key={item.label} type="button" role="menuitem" className="quick-switch__menu-item"
        data-danger={item.danger || undefined} disabled={item.disabled}
        onClick={() => { close(true); item.onClick(); }}>{item.label}</button>)}
    </div>}
  </span>;
}

/** the documents of a kind, with what each row and card shows. */
function useItems(kind: DocumentKind, rowActions?: (id: string) => MenuItem[]): Item[] {
  const paths = useProjectStore((state) => state.paths);
  const autos = useProjectStore((state) => state.autos);
  const packs = usePackStore((state) => state.packs);
  const activePackId = usePackStore((state) => state.activePackId);
  const theme = useTheme();
  const measure = useMeasurements();
  const fieldLen = useSettingsStore((state) => state.fieldLen);
  const fieldWid = useSettingsStore((state) => state.fieldWid);
  const previews = useMemo(() => {
    const sources = { paths, autos };
    if (kind === "path") return new Map<string, HomePreview>(Object.values(paths).map((path) => [path.id, { routes: [{ path }] }]));
    if (kind === "auto") return new Map<string, HomePreview>(Object.values(autos).map((auto) => [auto.id, collectHomePreview(auto, sources)]));
    return new Map<string, HomePreview>();
  }, [kind, paths, autos]);
  const routes = useHomePreviewPlans(previews);
  return useMemo((): Item[] => {
    const thumb = (id: string, label: string) => (current: boolean) => {
      const preview = previews.get(id);
      const field = preview?.routes[0]?.path;
      return <FieldThumb routes={routes.get(id) ?? []} label={label} shade={current ? theme.colors.selection : "#efefef"}
        fieldLen={field?.fieldLen ?? fieldLen} fieldWid={field?.fieldWid ?? fieldWid} />;
    };
    if (kind === "path") return Object.values(paths).sort((a, b) => a.name.localeCompare(b.name)).map((path) => {
      const duration = pathDuration(routes.get(path.id));
      const time = duration == null ? undefined : formatDuration(duration);
      return { id: path.id, name: path.name, time, meta: time ?? "",
        thumb: thumb(path.id, `Path preview for ${path.name}`), actions: rowActions?.(path.id) };
    });
    if (kind === "auto") return Object.values(autos).sort((a, b) => a.name.localeCompare(b.name)).map((auto) => {
      const duration = autoDuration(auto, routes.get(auto.id), autos);
      const time = duration == null ? undefined : formatDuration(duration);
      return { id: auto.id, name: auto.name, time, meta: time ?? "",
        thumb: thumb(auto.id, `Paths in ${auto.name}`), actions: rowActions?.(auto.id) };
    });
    return Object.values(packs).sort((a, b) => packDocName(a).localeCompare(packDocName(b))).map((pack) => {
      const geometry = packDocView(pack);
      const active = pack.id === activePackId;
      const size = geometry ? `${measure.value(geometry.fieldLen, "m", 2)} × ${measure.format(geometry.fieldWid, "m", 2)}` : "Invalid TOML";
      return { id: pack.id, name: packDocName(pack), tag: active,
        meta: [active ? "Active field" : null, size].filter(Boolean).join(" · "),
        thumb: () => geometry ? <PackThumb pack={geometry} /> : null, actions: rowActions?.(pack.id) };
    });
  }, [kind, paths, autos, packs, activePackId, previews, routes, theme, measure, fieldLen, fieldWid, rowActions]);
}

/**
 * The quick switch's row menu for paths and autos: Rename, with its dialog.
 * The open document renames through its editor, as a double click on its name
 * does, so the autosave keeps the name; while its code draft does not parse it
 * cannot be renamed.
 */
function useDocumentRowActions(kind: "path" | "auto" | null): { actions?: (id: string) => MenuItem[]; dialogs: ReactNode; busy: boolean } {
  const [pending, setPending] = useState<{ id: string; name: string } | null>(null);
  const [draft, setDraft] = useState("");
  const pathOpen = useEditorStore((state) => kind === "path" ? state.pathId : null);
  const pathInvalid = useEditorStore((state) => kind === "path" && state.codeInvalid);
  const autoOpen = useAutoEditorStore((state) => kind === "auto" ? state.auto?.id ?? null : null);
  const autoInvalid = useAutoEditorStore((state) => kind === "auto" && state.codeInvalid);
  const openId = kind === "path" ? pathOpen : autoOpen;
  const openInvalid = kind === "path" ? pathInvalid : autoInvalid;
  const actions = useMemo(() => kind === null ? undefined : (id: string): MenuItem[] => {
    const projects = useProjectStore.getState();
    const name = (kind === "path" ? projects.paths[id]?.name : projects.autos[id]?.name) ?? "";
    return [{ label: "Rename", disabled: id === openId && openInvalid,
      onClick: () => { setDraft(name); setPending({ id, name }); } }];
  }, [kind, openId, openInvalid]);
  const save = () => {
    if (!pending || kind === null) return;
    const next = draft.trim();
    setPending(null);
    if (!next || next === pending.name) return;
    if (kind === "path") {
      if (useEditorStore.getState().pathId === pending.id) useEditorStore.getState().setPathName(next);
      else useProjectStore.getState().renamePath(pending.id, next);
    } else if (useAutoEditorStore.getState().auto?.id === pending.id) useAutoEditorStore.getState().setAutoField({ name: next });
    else useProjectStore.getState().renameAuto(pending.id, next);
  };
  const dialogs = pending && <Modal title="Rename" onClose={() => setPending(null)}
    footer={<>
      <Button onClick={() => setPending(null)}>Cancel</Button>
      <Button variant="primary" onClick={save}>Save</Button>
    </>}>
    <Field layout="stack" label="Name" value={draft} onChange={setDraft} placeholder="Name…"
      inputProps={{ autoFocus: true, maxLength: MAX_SETLIST_STRING_LENGTH, onKeyDown: (event) => {
        // the dialog closes and focus returns to the button that opened it, which the Enter would press again.
        if (event.key === "Enter") { event.preventDefault(); save(); }
      } }} />
  </Modal>;
  return { actions, dialogs, busy: pending != null };
}

/**
 * The header's document name, which opens the quick switch; a double click
 * renames the document instead. Ctrl+B also toggles the switch while the
 * document's screen is open.
 */
export function DocSwitch({ kind, id, name, onRename, renameDisabled, maxLength }: {
  kind: DocumentKind; id: string | null; name: string;
  onRename?: (name: string) => void; renameDisabled?: boolean; maxLength?: number;
}) {
  const open = useAppUiStore((state) => state.quickSwitchOpen);
  const [renaming, setRenaming] = useState(false);
  const [draft, setDraft] = useState(name);
  const finished = useRef(false);
  const input = useRef<HTMLInputElement>(null);
  const button = useRef<HTMLButtonElement>(null);
  useEffect(() => { if (renaming) { input.current?.focus(); input.current?.select(); } }, [renaming]);
  // a switch left open by another screen does not carry over.
  useEffect(() => () => useAppUiStore.getState().setQuickSwitch(false), []);
  // Ctrl+B (global.toggleList) toggles the switch; Field shares the path editor's binding.
  useEffect(() => {
    const onKey = (event: globalThis.KeyboardEvent) => {
      if (event.defaultPrevented || commandIn(event, kind === "auto" ? "autos" : "paths") !== "global.toggleList") return;
      // a binding without Ctrl or Cmd types into a text field; Ctrl+B still toggles from one.
      if (isTyping(event.target as HTMLElement | null) && !event.ctrlKey && !event.metaKey) return;
      event.preventDefault();
      const ui = useAppUiStore.getState();
      // closing hands focus back to the document name, as Escape does; the focused search field is gone with the switch.
      if (ui.quickSwitchOpen) { ui.setQuickSwitch(false); button.current?.focus(); }
      else ui.toggleQuickSwitch();
    };
    window.addEventListener("keydown", onKey);
    return () => window.removeEventListener("keydown", onKey);
  }, [kind]);
  const title = COPY[kind].dialog;
  const finish = (save: boolean) => {
    if (finished.current) return;
    finished.current = true;
    setRenaming(false);
    const next = draft.trim();
    if (save && !renameDisabled && next && next !== name) onRename?.(next);
    requestAnimationFrame(() => button.current?.focus());
  };
  const close = () => {
    useAppUiStore.getState().setQuickSwitch(false);
    button.current?.focus();
  };
  return <>
    {renaming
      ? <input ref={input} className="doc-switch__input" aria-label={`${kind === "pack" ? "Game pack" : kind === "path" ? "Path" : "Auto"} name`}
        maxLength={maxLength} value={draft} size={Math.max(10, Math.min(40, draft.length + 1))}
        onChange={(event) => setDraft(event.target.value)} onBlur={() => finish(true)}
        onKeyDown={(event) => {
          if (event.key === "Enter" || event.key === "Escape") { event.preventDefault(); event.stopPropagation(); finish(event.key === "Enter"); }
        }} />
      : <button ref={button} type="button" className="doc-switch" data-doc-switch data-open={open || undefined}
        aria-haspopup="dialog" aria-expanded={open} title={`${title} (Ctrl+B)`}
        onClick={() => useAppUiStore.getState().toggleQuickSwitch()}
        onDoubleClick={() => {
          if (!onRename || renameDisabled) return;
          useAppUiStore.getState().setQuickSwitch(false);
          finished.current = false; setDraft(name); setRenaming(true);
        }}>
        <span className="doc-switch__name">{name}</span>
        <Icon name="chevron-down" />
      </button>}
    {open && !renaming && <QuickSwitch kind={kind} currentId={id} onClose={close} />}
  </>;
}
