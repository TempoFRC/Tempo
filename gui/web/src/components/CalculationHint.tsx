import { useEffect, useId, useLayoutEffect, useRef, useState, type ReactNode } from "react";
import { createPortal } from "react-dom";
import { Equation } from "./math/Equation";
import type { EquationStep } from "./math/expression";
import "./calculationHint.css";
import { useMeasurements } from "../units/useMeasurements";
import type { QuantityText } from "../units/measurements";
import { equationInUnits } from "../units/calculationUnits";

export interface CalculationExplanation {
  title: string;
  lines: QuantityText[];
  steps?: EquationStep[];
  note?: QuantityText;
}

interface Props {
  label: string;
  children?: ReactNode;
  calculation: CalculationExplanation;
  className?: string;
  focusable?: boolean;
}

const HOVER_GRACE_MS = 180;
const VIEWPORT_MARGIN = 8;
const TRIGGER_GAP = 6;
const OPEN_EVENT = "tempo:calculation-hint-open";

export function CalculationHint({ label, children, calculation, className, focusable = true }: Props) {
  const tooltipId = useId();
  const trigger = useRef<HTMLSpanElement>(null);
  const tooltip = useRef<HTMLDivElement>(null);
  const closeTimer = useRef<ReturnType<typeof setTimeout>>();
  const triggerHovered = useRef(false);
  const tooltipHovered = useRef(false);
  const triggerFocused = useRef(false);
  const [open, setOpen] = useState(false);

  const cancelClose = () => {
    if (closeTimer.current !== undefined) clearTimeout(closeTimer.current);
    closeTimer.current = undefined;
  };
  const show = () => {
    cancelClose();
    document.dispatchEvent(new CustomEvent(OPEN_EVENT, { detail: tooltipId }));
    setOpen(true);
  };
  const closeIfInactive = () => {
    if (!triggerHovered.current && !tooltipHovered.current && !triggerFocused.current) setOpen(false);
  };
  const closeAfterGap = () => {
    cancelClose();
    closeTimer.current = setTimeout(() => {
      closeTimer.current = undefined;
      closeIfInactive();
    }, HOVER_GRACE_MS);
  };

  useEffect(() => {
    const dismissForOtherHint = (event: Event) => {
      if ((event as CustomEvent<string>).detail === tooltipId) return;
      cancelClose();
      setOpen(false);
      tooltipHovered.current = false;
    };
    document.addEventListener(OPEN_EVENT, dismissForOtherHint);
    return () => {
      cancelClose();
      document.removeEventListener(OPEN_EVENT, dismissForOtherHint);
    };
  }, [tooltipId]);

  useEffect(() => {
    if (!open) return;
    const dismiss = (event: KeyboardEvent) => {
      if (event.key !== "Escape") return;
      cancelClose();
      setOpen(false);
      tooltipHovered.current = false;
      // Editable controls still receive Escape to cancel an uncommitted value.
      if (!(event.target instanceof HTMLElement)
        || !event.target.closest('input, textarea, select, [contenteditable="true"]')) {
        event.preventDefault();
        event.stopPropagation();
      }
    };
    const dismissOutside = (event: PointerEvent) => {
      if (event.target instanceof Node && !trigger.current?.contains(event.target)
        && !tooltip.current?.contains(event.target)) {
        cancelClose();
        setOpen(false);
        tooltipHovered.current = false;
      }
    };
    document.addEventListener("keydown", dismiss, true);
    document.addEventListener("pointerdown", dismissOutside, true);
    return () => {
      document.removeEventListener("keydown", dismiss, true);
      document.removeEventListener("pointerdown", dismissOutside, true);
    };
  }, [open]);

  useLayoutEffect(() => {
    if (!open || focusable || !trigger.current) return;
    const controls = [...trigger.current.querySelectorAll<HTMLElement>(
      'input, textarea, select, button, [tabindex], [contenteditable="true"]',
    )];
    for (const control of controls) {
      const descriptions = (control.getAttribute("aria-describedby") ?? "").split(/\s+/).filter(Boolean);
      control.setAttribute("aria-describedby", [...new Set([...descriptions, tooltipId])].join(" "));
    }
    return () => {
      for (const control of controls) {
        const descriptions = (control.getAttribute("aria-describedby") ?? "").split(/\s+/)
          .filter((id) => id && id !== tooltipId);
        if (descriptions.length) control.setAttribute("aria-describedby", descriptions.join(" "));
        else control.removeAttribute("aria-describedby");
      }
    };
  }, [open, focusable, children, tooltipId]);

  useLayoutEffect(() => {
    if (!open) return;
    const position = () => {
      const anchor = trigger.current;
      const popup = tooltip.current;
      if (!anchor || !popup) return;
      const viewport = window.visualViewport;
      const viewportLeft = viewport?.offsetLeft ?? 0;
      const viewportTop = viewport?.offsetTop ?? 0;
      const viewportWidth = viewport?.width ?? window.innerWidth;
      const viewportHeight = viewport?.height ?? window.innerHeight;
      const bounds = anchor.getBoundingClientRect();
      if (bounds.right < viewportLeft || bounds.left > viewportLeft + viewportWidth
        || bounds.bottom < viewportTop || bounds.top > viewportTop + viewportHeight) {
        setOpen(false);
        return;
      }
      const maxWidth = Math.max(1, viewportWidth - 2 * VIEWPORT_MARGIN);
      const maxHeight = Math.max(1, viewportHeight - 2 * VIEWPORT_MARGIN);
      const scrollTop = popup.scrollTop;
      popup.style.maxWidth = `${maxWidth}px`;
      popup.style.maxHeight = `${maxHeight}px`;
      const naturalSize = popup.getBoundingClientRect();
      const roomBelow = Math.max(0, viewportTop + viewportHeight - VIEWPORT_MARGIN - bounds.bottom - TRIGGER_GAP);
      const roomAbove = Math.max(0, bounds.top - TRIGGER_GAP - viewportTop - VIEWPORT_MARGIN);
      const above = naturalSize.height > roomBelow && roomAbove > roomBelow;
      const room = above ? roomAbove : roomBelow;
      popup.style.maxHeight = `${Math.min(maxHeight, room || maxHeight)}px`;
      const size = popup.getBoundingClientRect();
      const left = Math.max(viewportLeft + VIEWPORT_MARGIN,
        Math.min(bounds.left, viewportLeft + viewportWidth - size.width - VIEWPORT_MARGIN));
      const top = Math.max(viewportTop + VIEWPORT_MARGIN,
        Math.min(above ? bounds.top - TRIGGER_GAP - size.height : bounds.bottom + TRIGGER_GAP,
          viewportTop + viewportHeight - size.height - VIEWPORT_MARGIN));
      popup.style.left = `${left}px`;
      popup.style.top = `${top}px`;
      popup.style.visibility = "visible";
      // Measuring the unconstrained height can clamp the existing scroll offset.
      popup.scrollTop = scrollTop;
    };
    const positionOnScroll = (event: Event) => {
      if (event.target instanceof Node && tooltip.current?.contains(event.target)) return;
      position();
    };
    position();
    window.addEventListener("resize", position);
    window.addEventListener("scroll", positionOnScroll, true);
    window.visualViewport?.addEventListener("resize", position);
    window.visualViewport?.addEventListener("scroll", position);
    const observer = typeof ResizeObserver === "undefined" ? undefined : new ResizeObserver(position);
    if (trigger.current) observer?.observe(trigger.current);
    if (tooltip.current) observer?.observe(tooltip.current);
    return () => {
      window.removeEventListener("resize", position);
      window.removeEventListener("scroll", positionOnScroll, true);
      window.visualViewport?.removeEventListener("resize", position);
      window.visualViewport?.removeEventListener("scroll", position);
      observer?.disconnect();
    };
  }, [open, calculation]);

  return <>
    <span ref={trigger} className={["calculation-hint", className].filter(Boolean).join(" ")}
      role={focusable ? "button" : undefined} tabIndex={focusable ? 0 : undefined}
      aria-label={focusable ? label : undefined} aria-describedby={open ? tooltipId : undefined}
      onMouseEnter={() => { triggerHovered.current = true; show(); }}
      onMouseLeave={() => { triggerHovered.current = false; closeAfterGap(); }}
      onFocusCapture={() => { triggerFocused.current = true; show(); }}
      onBlurCapture={(event) => {
        if (event.relatedTarget instanceof Node && event.currentTarget.contains(event.relatedTarget)) return;
        triggerFocused.current = false;
        closeIfInactive();
      }}
      onClick={(event) => {
        if (focusable) {
          event.preventDefault();
          event.currentTarget.focus();
        }
        show();
      }}
      onKeyDown={(event) => {
        if (!focusable || event.target !== event.currentTarget) return;
        if (event.key === "Enter" || event.key === " ") {
          event.preventDefault();
          event.stopPropagation();
          show();
        } else if (open && tooltip.current) {
          const popup = tooltip.current;
          if (event.key === "ArrowLeft" || event.key === "ArrowRight") {
            const equations = [...popup.querySelectorAll<HTMLElement>(".equation__scroll")]
              .filter((equation) => equation.scrollWidth > equation.clientWidth);
            if (equations.length) {
              event.preventDefault();
              event.stopPropagation();
              for (const equation of equations) equation.scrollLeft += event.key === "ArrowRight" ? 40 : -40;
            }
            return;
          }
          const step = Math.max(40, popup.clientHeight * 0.8);
          const scrollSteps: Record<string, number> = { ArrowDown: 40, ArrowUp: -40,
            PageDown: step, PageUp: -step, Home: -popup.scrollHeight, End: popup.scrollHeight };
          const scroll = scrollSteps[event.key];
          if (scroll !== undefined) {
            event.preventDefault();
            event.stopPropagation();
            popup.scrollTop += scroll;
          }
        }
      }}>
      {children ?? "?"}
    </span>
    {open && createPortal(<div ref={tooltip} id={tooltipId} role="tooltip" className="calculation-hint__popup"
      onMouseEnter={() => { tooltipHovered.current = true; cancelClose(); }}
      onMouseLeave={() => { tooltipHovered.current = false; closeAfterGap(); }}>
      <CalculationContent calculation={calculation} />
    </div>, document.body)}
  </>;
}

/** a calculation's title, its steps or lines, and its note, as the hint's popup and an inline box show it. */
export function CalculationContent({ calculation }: { calculation: CalculationExplanation }) {
  const measure = useMeasurements();
  return <>
    <div className="calculation-hint__title">{calculation.title}</div>
    {calculation.steps?.length ? <div className="calculation-hint__steps">
      {calculation.steps.map((step, index) => <Equation key={index} step={equationInUnits(step, measure.preferences)} />)}
    </div> : <div className="calculation-hint__lines">
      {calculation.lines.map((line, index) => <div key={index}>{measure.text(line)}</div>)}
    </div>}
    {calculation.note && <div className="calculation-hint__note">{measure.text(calculation.note)}</div>}
  </>;
}
