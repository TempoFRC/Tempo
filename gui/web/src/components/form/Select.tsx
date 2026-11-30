import { usePracticeControl } from "../../tutorial/controlState";
import { useEffect, useId, useLayoutEffect, useRef, useState, type ButtonHTMLAttributes, type KeyboardEvent, type ReactNode } from "react";
import { createPortal } from "react-dom";
import type { Option } from "./SegmentedControl";
import "./select.css";
import { Icon } from "../Icon";

interface SelectProps extends Omit<ButtonHTMLAttributes<HTMLButtonElement>, "onChange" | "value" | "children"> {
  value: string;
  onChange?: (value: string) => void;
  options?: (string | Option)[];
  renderOption?: (option: Option) => ReactNode;
  renderValue?: (option: Option) => ReactNode;
  menuMinWidth?: number;
  /** the option under the pointer or the arrow keys while the menu is open, and null once it closes. */
  onActiveChange?: (value: string | null) => void;
}

export function Select({ value, onChange, options = [], renderOption, renderValue, menuMinWidth = 160, onActiveChange, disabled, id, className = "", onClick, onKeyDown, onBlur, ...rest }: SelectProps) {
  const generatedId = useId();
  const triggerId = id ?? `select-${generatedId}`;
  const listId = `${triggerId}-options`;
  const trigger = useRef<HTMLButtonElement>(null);
  const menu = useRef<HTMLDivElement>(null);
  const [open, setOpen] = useState(false);
  const [activeValue, setActiveValue] = useState<string | null>(null);
  const search = useRef({ text: "", time: 0 });
  const items = options.map((option) => typeof option === "string" ? { value: option, label: option } : option);
  const selected = items.find((option) => option.value === value);
  const renderSelected = renderValue ?? renderOption;
  const enabled = items.filter((option) => !option.disabled);
  const active = enabled.find((option) => option.value === activeValue) ?? enabled.find((option) => option.value === value) ?? enabled[0];
  const activeIndex = items.indexOf(active);
  const unavailable = disabled || items.length === 0;
  const expanded = open && !unavailable;
  usePracticeControl({ value, open: expanded }, trigger);
  const optionId = (index: number) => `${listId}-${index}`;
  const reportActive = useRef(onActiveChange);
  reportActive.current = onActiveChange;
  const shown = expanded ? active?.value ?? null : null;
  useEffect(() => { reportActive.current?.(shown); }, [shown]);
  useEffect(() => () => { if (reportActive.current) reportActive.current(null); }, []);

  const close = () => { setOpen(false); search.current.text = ""; };
  const show = (last = false) => {
    if (unavailable) return;
    setActiveValue((selected && !selected.disabled ? selected : last ? enabled.at(-1) : enabled[0])?.value ?? null);
    search.current.text = "";
    setOpen(true);
  };
  const choose = (option: Option) => {
    if (option.disabled) return;
    close();
    trigger.current?.focus({ preventScroll: true });
    if (option.value !== value) onChange?.(option.value);
  };

  useLayoutEffect(() => {
    if (!expanded) { setOpen(false); return; }
    const anchor = trigger.current!, popup = menu.current!;
    const viewport = window.visualViewport;
    const place = () => {
      const rect = anchor.getBoundingClientRect();
      const left = (viewport?.offsetLeft ?? 0) + 8, top = (viewport?.offsetTop ?? 0) + 8;
      const right = left + (viewport?.width ?? window.innerWidth) - 16;
      const bottom = top + (viewport?.height ?? window.innerHeight) - 16;
      const width = Math.max(0, Math.min(Math.max(rect.width, menuMinWidth), right - left));
      // width determines wrapping and must be applied before measuring the menu height.
      popup.style.width = `${width}px`;
      const height = Math.min(320, popup.scrollHeight + 2);
      const below = Math.max(0, bottom - rect.bottom - 4), above = Math.max(0, rect.top - top - 4);
      const opensAbove = below < height && above > below;
      const maxHeight = Math.min(320, opensAbove ? above : below);
      popup.style.left = `${Math.max(left, Math.min(rect.left, right - width))}px`;
      popup.style.top = `${Math.max(top, opensAbove ? rect.top - 4 - Math.min(height, maxHeight) : rect.bottom + 4)}px`;
      popup.style.maxHeight = `${maxHeight}px`;
      popup.style.visibility = "visible";
    };
    const outside = (event: Event) => {
      if (!anchor.contains(event.target as Node) && !popup.contains(event.target as Node)) close();
    };
    const scroll = (event: Event) => { if (!(event.target instanceof Node) || !popup.contains(event.target)) close(); };
    place();
    const observer = new ResizeObserver(place);
    observer.observe(anchor);
    observer.observe(popup);
    document.addEventListener("pointerdown", outside, true);
    document.addEventListener("focusin", outside);
    window.addEventListener("scroll", scroll, true);
    window.addEventListener("resize", place);
    window.addEventListener("blur", close);
    viewport?.addEventListener("resize", place);
    viewport?.addEventListener("scroll", place);
    return () => {
      observer.disconnect();
      document.removeEventListener("pointerdown", outside, true);
      document.removeEventListener("focusin", outside);
      window.removeEventListener("scroll", scroll, true);
      window.removeEventListener("resize", place);
      window.removeEventListener("blur", close);
      viewport?.removeEventListener("resize", place);
      viewport?.removeEventListener("scroll", place);
    };
  }, [expanded, menuMinWidth]);

  useLayoutEffect(() => {
    if (!expanded || activeIndex < 0 || !menu.current) return;
    const popup = menu.current, option = document.getElementById(optionId(activeIndex));
    if (!option) return;
    if (option.offsetTop < popup.scrollTop) popup.scrollTop = option.offsetTop;
    else if (option.offsetTop + option.offsetHeight > popup.scrollTop + popup.clientHeight) {
      popup.scrollTop = option.offsetTop + option.offsetHeight - popup.clientHeight;
    }
  }, [expanded, activeIndex, listId]);

  const keyDown = (event: KeyboardEvent<HTMLButtonElement>) => {
    onKeyDown?.(event);
    if (event.defaultPrevented || unavailable) return;
    if (event.key === "Tab") { close(); return; }
    if (event.key === "Escape") {
      if (!expanded) return;
      event.preventDefault(); event.stopPropagation(); close(); return;
    }
    if (event.ctrlKey || event.metaKey) return;
    if (event.key === "ArrowDown" || event.key === "ArrowUp") {
      event.preventDefault(); event.stopPropagation();
      if (!expanded) show(event.key === "ArrowUp");
      else if (event.altKey && event.key === "ArrowUp") { if (active) choose(active); else close(); }
      else {
        const index = enabled.indexOf(active) + (event.key === "ArrowDown" ? 1 : -1);
        setActiveValue(enabled[Math.max(0, Math.min(enabled.length - 1, index))]?.value ?? null);
      }
    } else if (event.altKey) return;
    else if (event.key === "Home" || event.key === "End") {
      event.preventDefault(); event.stopPropagation();
      const option = event.key === "Home" ? enabled[0] : enabled.at(-1);
      if (option) { if (expanded) setActiveValue(option.value); else choose(option); }
    } else if (event.key === "Enter" || (event.key === " " && (!search.current.text || Date.now() - search.current.time > 600))) {
      event.preventDefault(); event.stopPropagation();
      if (!expanded) show();
      else if (active) choose(active);
      else close();
    } else if (event.key.length === 1) {
      event.preventDefault(); event.stopPropagation();
      const now = Date.now();
      const query = (now - search.current.time > 600 ? "" : search.current.text) + event.key.toLocaleLowerCase();
      search.current = { text: query, time: now };
      const prefix = [...query].every((character) => character === query[0]) ? query[0] : query;
      const current = expanded ? active : selected;
      const start = enabled.indexOf(current!);
      const ordered = [...enabled.slice(start + 1), ...enabled.slice(0, start + 1)];
      const match = (prefix.length > 1 && current && !current.disabled && current.label.toLocaleLowerCase().startsWith(prefix) ? current : undefined)
        ?? ordered.find((option) => option.label.toLocaleLowerCase().startsWith(prefix));
      if (match) {
        if (expanded) setActiveValue(match.value);
        else if (match.value !== value) onChange?.(match.value);
      }
    }
  };

  return <>
    <button {...rest} ref={trigger} id={triggerId} type="button" role="combobox" value={value} disabled={unavailable}
      className={`tempo-select ${className}`} aria-haspopup="listbox" aria-expanded={expanded}
      aria-controls={expanded ? listId : undefined} aria-activedescendant={expanded && activeIndex >= 0 ? optionId(activeIndex) : undefined}
      onClick={(event) => {
        onClick?.(event);
        if (!event.defaultPrevented) { trigger.current?.focus({ preventScroll: true }); if (expanded) close(); else show(); }
      }} onKeyDown={keyDown} onBlur={onBlur}>
      <span className="tempo-select__value">{selected && renderSelected ? renderSelected(selected) : selected?.label ?? (value || (items.length ? "Select…" : "No options"))}</span>
      <Icon name="chevron-down" size={12} className="tempo-select__chevron" />
    </button>
    {expanded && createPortal(<div ref={menu} id={listId} role="listbox" className="tempo-select__menu"
      aria-label={rest["aria-label"]} aria-labelledby={rest["aria-label"] ? undefined : rest["aria-labelledby"] ?? triggerId}
      onMouseDown={(event) => { if (event.target !== event.currentTarget) event.preventDefault(); }}
      onMouseUp={() => trigger.current?.focus({ preventScroll: true })}
      onClick={(event) => event.stopPropagation()}>
      {items.map((option, index) => <div key={option.value} id={optionId(index)} role="option"
        className="tempo-select__option" data-value={option.value} data-tutorial-label={option.label} data-active={index === activeIndex || undefined}
        aria-selected={option.value === value} aria-disabled={option.disabled || undefined} title={option.hint}
        aria-describedby={option.hint ? `${optionId(index)}-hint` : undefined}
        onPointerMove={() => { if (!option.disabled) setActiveValue(option.value); }}
        onClick={() => choose(option)}>
        <span>{renderOption ? renderOption(option) : option.label}</span>
        {/* the hint is the option's description; it stays out of its name. */}
        {option.hint && <span id={`${optionId(index)}-hint`} className="tempo-select__hint" aria-hidden="true">{option.hint}</span>}
        {option.value === value && <Icon name="check" size={14} className="tempo-select__check" />}
      </div>)}
    </div>, document.body)}
  </>;
}
