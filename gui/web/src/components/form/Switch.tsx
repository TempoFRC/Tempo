import "./switch.css";

/** An on/off switch for a setting that applies as soon as it changes. The row
 *  around it carries the visible label, named through `labelledBy`. */
export function Switch({ checked, onChange, labelledBy, describedBy, ariaLabel, id, disabled = false }: {
  checked: boolean; onChange: (checked: boolean) => void;
  labelledBy?: string; describedBy?: string; ariaLabel?: string; id?: string; disabled?: boolean;
}) {
  return (
    <button type="button" role="switch" id={id} className="tempo-switch" aria-checked={checked} disabled={disabled}
      aria-labelledby={labelledBy} aria-describedby={describedBy} aria-label={ariaLabel}
      onClick={() => onChange(!checked)}>
      <span className="tempo-switch__thumb" aria-hidden="true" />
    </button>
  );
}
