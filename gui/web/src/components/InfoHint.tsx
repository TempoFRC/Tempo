import type { QuantityText } from "../units/measurements";
import { useMeasurements } from "../units/useMeasurements";
/** A small "?" affordance that reveals an explanation on hover/focus, through the
 *  native title tooltip. It sits next to a term the surrounding label cannot define. */
export function InfoHint({ text }: { text: QuantityText }) {
  const measure = useMeasurements();
  const shown = measure.text(text);
  return (
    <span tabIndex={0} role="note" aria-label={shown} title={shown}
      style={{
        display: "inline-flex", alignItems: "center", justifyContent: "center",
        width: 13, height: 13, borderRadius: "50%", marginLeft: 5, cursor: "help",
        border: "1px solid var(--tempo-line-hi)", color: "var(--tempo-muted)",
        fontSize: "9px", fontWeight: 700, lineHeight: 1, flex: "0 0 auto", verticalAlign: "middle",
      }}>?</span>
  );
}
