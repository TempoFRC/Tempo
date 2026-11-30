import { useEffect, useId, useRef, type KeyboardEvent, type ReactNode } from "react";
import "./modal.css";
import { Icon } from "../Icon";
import { zoomShortcut } from "../../platform/uiZoom";

interface Props {
  open?: boolean;
  title?: ReactNode;
  message?: ReactNode;
  children?: ReactNode;
  footer?: ReactNode;
  /** a strip under the title that stays put while the body scrolls, such as a tab list. */
  toolbar?: ReactNode;
  onClose?: () => void;
  width?: number;
  /** a fixed height, so switching what the body shows does not move the footer. */
  height?: number;
}

const portalKeys = new WeakMap<HTMLElement, (event: KeyboardEvent<HTMLElement>) => void>();
/** Portaled controls share their containing dialog's keyboard boundary. */
export function onModalPortalKeyDown(event: KeyboardEvent<HTMLElement>): void {
  const dialog = event.currentTarget.closest<HTMLElement>('[role="dialog"]');
  if (dialog) portalKeys.get(dialog)?.(event);
}

function controls(dialog: HTMLElement): HTMLElement[] {
  return [...dialog.querySelectorAll<HTMLElement>('button:not(:disabled), input:not(:disabled), select:not(:disabled), textarea:not(:disabled), a[href], [tabindex]:not([tabindex="-1"])')]
    .filter((element) => {
      for (let current: HTMLElement | null = element; current && current !== dialog; current = current.parentElement) {
        const style = getComputedStyle(current);
        if (current.hidden || style.display === "none" || style.visibility === "hidden") return false;
      }
      return true;
    });
}

export function Modal({ open = true, title, message, children, footer, toolbar, onClose, width = 420, height }: Props) {
  const dialog = useRef<HTMLDivElement>(null);
  const trigger = useRef<HTMLElement | null>(document.activeElement as HTMLElement | null);
  const wasOpen = useRef(false);
  // capture before a newly mounted child's autoFocus moves focus into the dialog.
  if (open && !wasOpen.current) trigger.current = document.activeElement as HTMLElement | null;
  wasOpen.current = open;
  const titleId = useId(), messageId = useId();
  useEffect(() => {
    if (!open || !dialog.current) return;
    const surface = dialog.current;
    if (!surface.contains(document.activeElement)) {
      trigger.current = document.activeElement as HTMLElement | null;
      const initial = surface.querySelector<HTMLElement>("[autofocus], [data-initial-focus]");
      (initial ?? controls(surface)[0] ?? surface).focus();
    }
    return () => {
      // StrictMode's simulated unmount leaves the dialog in the document.
      // Restore focus only after the dialog has been removed.
      if (surface.isConnected) return;
      if (trigger.current?.isConnected) trigger.current.focus();
    };
  }, [open]);
  const onKey = (event: KeyboardEvent<HTMLElement>) => {
    const surface = dialog.current;
    if (!surface || [...document.querySelectorAll('[role="dialog"]')].at(-1) !== surface) return;
    // UI zoom is window-wide, as in a browser; every other dialog keystroke stays
    // away from the editor's document shortcuts.
    if (zoomShortcut(event)) return;
    event.stopPropagation();
    if (event.defaultPrevented) return;
    if (event.key === "Escape") {
      event.preventDefault();
      onClose?.();
    } else if (event.key === "Tab") {
      const focusable = controls(surface);
      const first = focusable[0], last = focusable.at(-1);
      if (!first) { event.preventDefault(); surface.focus(); }
      else if (event.shiftKey && (document.activeElement === first || document.activeElement === surface)) {
        event.preventDefault(); last?.focus();
      } else if (!event.shiftKey && (document.activeElement === last || document.activeElement === surface)) {
        event.preventDefault(); first.focus();
      }
    }
  };
  useEffect(() => {
    const surface = dialog.current;
    if (!open || !surface) return;
    portalKeys.set(surface, onKey);
    return () => { portalKeys.delete(surface); };
  }, [open, onClose]);
  if (!open) return null;
  return <div className="tempo-modal__backdrop" onClick={onClose}>
    <div ref={dialog} className="tempo-modal" role="dialog" aria-modal="true" tabIndex={-1}
      aria-labelledby={title ? titleId : undefined} aria-describedby={message ? messageId : undefined}
      style={{ width: `${width}px`, height: height ? `${height}px` : undefined }} onKeyDown={onKey} onClick={(event) => event.stopPropagation()}>
      {(title || onClose) && <header className="tempo-modal__header">
        {title && <h2 id={titleId}>{title}</h2>}
        {onClose && <button type="button" className="tempo-modal__close" aria-label="Close" title="Close" onClick={onClose}><Icon name="close" /></button>}
      </header>}
      {toolbar && <div className="tempo-modal__toolbar">{toolbar}</div>}
      {(message || children) && <div className="tempo-modal__body">
        {message && <p id={messageId} className="tempo-modal__message">{message}</p>}
        {children}
      </div>}
      {footer && <footer className="tempo-modal__footer">{footer}</footer>}
    </div>
  </div>;
}
