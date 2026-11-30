import type { ReactNode } from "react";
import { InfoHint } from "../InfoHint";
import "./inspector.css";

export function InspectorSection({ title, right, hint, error, children, testid }: {
  title?: ReactNode; right?: ReactNode; hint?: ReactNode; error?: ReactNode; children: ReactNode; testid?: string;
}) {
  return (
    <section className="isec" data-testid={testid} aria-label={typeof title === "string" ? title : undefined}>
      {(title || right) && (
        <div className="isec__head">
          {/* a hint sits on the title's line but outside the heading, so the
              heading's accessible name is the title alone. */}
          {title && (typeof hint === "string"
            ? <div className="isec__title"><h3 className="isec__title-text">{title}</h3><InfoHint text={hint} /></div>
            : <h3 className="isec__title">{title}</h3>)}
          {right && <span className="isec__right">{right}</span>}
        </div>
      )}
      <div className="isec__body">{children}</div>
      {/* explanations live behind the "?" next to the title; only a hint with no
          title to hang on stays as text. */}
      {hint && (!title || typeof hint !== "string") && <p className="isec__hint" style={{ marginTop: 8 }}>{hint}</p>}
      {error && <p className="isec__error" role="alert" style={{ marginTop: 6 }}>{error}</p>}
    </section>
  );
}

/** label left, control right. Rendered as a div so each control keeps its own
 *  accessible name; a wrapping label would assign the row text to the first
 *  radio of a segmented control. */
export function InspectorRow({ label, hint, stack = false, children }: { label: ReactNode; hint?: ReactNode; stack?: boolean; children: ReactNode }) {
  return (
    <div className={`irow${stack ? " irow--stack" : ""}`}>
      <span className="irow__label">{label}{hint}</span>
      {children}
    </div>
  );
}

export interface Choice<T extends string> { value: T; title: string; desc: string; disabled?: boolean }

/** A small set of exclusive modes, each with its meaning spelled out. */
export function ChoiceCards<T extends string>({ value, onChange, choices, ariaLabel }: {
  value: T; onChange: (v: T) => void; choices: Choice<T>[]; ariaLabel: string;
}) {
  return (
    <div className="ichoice" role="radiogroup" aria-label={ariaLabel}>
      {choices.map((c) => (
        <button key={c.value} type="button" role="radio" aria-checked={value === c.value ? "true" : "false"}
          className="ichoice__card" disabled={c.disabled} onClick={() => onChange(c.value)}>
          <span className="ichoice__dot" aria-hidden="true" />
          <span>
            <span className="ichoice__title">{c.title}</span>
            <div className="ichoice__desc">{c.desc}</div>
          </span>
        </button>
      ))}
    </div>
  );
}
