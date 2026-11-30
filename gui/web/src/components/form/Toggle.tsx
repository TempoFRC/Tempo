import { usePracticeControl } from "../../tutorial/controlState";
import { useEffect, useRef, type ReactNode } from "react";
import { InfoHint } from "../InfoHint";
import "./toggle.css";
import { Icon } from "../Icon";

/** A labelled checkbox. The input is real (role, keyboard, tests); the box is drawn. */
export function Toggle({ label, checked, onChange, ariaLabel, description, hint, disabled = false, indeterminate = false }: {
  label: ReactNode; checked: boolean; onChange: (b: boolean) => void; ariaLabel?: string; description?: ReactNode;
  /** an explanation behind the "?" after the label. */
  hint?: string; disabled?: boolean; indeterminate?: boolean;
}) {
  const input = useRef<HTMLInputElement>(null);
  useEffect(() => { if (input.current) input.current.indeterminate = indeterminate; }, [indeterminate, checked]);
  const practice = usePracticeControl<HTMLLabelElement>({ active: checked });
  return (
    <label ref={practice} className="tgl" data-disabled={disabled ? "true" : undefined}>
      <input ref={input} type="checkbox" checked={checked} aria-checked={indeterminate ? "mixed" : checked}
        aria-label={ariaLabel} disabled={disabled} onChange={(e) => onChange(e.target.checked)} />
      <span className="tgl__box" aria-hidden="true">
        <Icon name={indeterminate ? "minus" : "check"} size={11} />
      </span>
      <span className="tgl__text">{label}{hint && <InfoHint text={hint} />}{description && <span className="tgl__desc">{description}</span>}</span>
    </label>
  );
}
