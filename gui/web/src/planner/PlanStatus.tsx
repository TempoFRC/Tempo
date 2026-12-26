import { quantityText, type QuantityText } from "../units/measurements";
import { Button } from "../components/Button";
import { InfoHint } from "../components/InfoHint";
import { useMeasurements } from "../units/useMeasurements";
import { waypointWarningText, withoutNoRouteLabel } from "../features/paths/planWarnings";
import { isBiasWarning } from "../features/paths/bias";
import "./planStatus.css";

/** the pill's button: 22px, shorter than a small button, so it sits inside the 30px pill. */
const ACTION = { minHeight: 22, height: 22, padding: "0 8px" } as const;

/**
 * the preview's status as a pill: a dot (the danger color when no route could
 * be planned, the accent otherwise), what is going on, its detail behind the
 * "?", and the one action that helps, if any. A plan that failed prints its
 * reason under the label instead, since the reason is what to fix. Nothing
 * shows while the preview is current and clean.
 */
export function PlanStatus({
  stale, planning = false, unrouted, hasPack, unroutedReason, blockedReason, warnings, onReplan, onChoosePack,
}: {
  stale: boolean;
  planning?: boolean;
  unrouted: boolean;
  hasPack: boolean;
  /** diagnostic from the failed routed preview. */
  unroutedReason?: QuantityText;
  /** planning failed without a usable replacement preview. */
  blockedReason?: QuantityText;
  warnings?: readonly QuantityText[];
  onReplan: () => void;
  onChoosePack: () => void;
}) {
  const measure = useMeasurements();
  // a bias the plan used less of shows on its handles and in its waypoint's inspector.
  warnings = warnings?.filter((warning) => typeof warning !== "string" || !isBiasWarning(warning));
  let state: string;
  let label: string;
  let detail: QuantityText | undefined;
  let reason: QuantityText | undefined;
  let action: string | undefined;
  let onAction = onReplan;
  if (planning) {
    state = "planning";
    label = "Updating preview";
    detail = "Calculating the route from the latest path, robot and game pack settings. The previous route stays visible until the update finishes.";
  } else if (blockedReason) {
    state = "blocked";
    label = "Unable to plan route";
    // the label says no route was planned, so the reason drops the core's own "no route:".
    reason = withoutNoRouteLabel(waypointWarningText(blockedReason));
    action = hasPack ? "Try again" : "Choose game pack";
    if (!hasPack) onAction = onChoosePack;
  } else if (stale) {
    state = "stale";
    label = "Preview needs updating";
    detail = "The path changed after this preview was calculated. Update the preview to show the current path.";
    action = "Update";
  } else if (unrouted) {
    state = "unrouted";
    label = hasPack ? "Preview ignores obstacles" : "No game pack selected";
    detail = hasPack
      ? quantityText`${unroutedReason ? quantityText`${waypointWarningText(unroutedReason)}\n\n` : ""}The line connects the waypoints without avoiding field obstacles. Check the waypoints and game pack before using this route.`
      : "Select a game pack to plan around field obstacles. The current preview connects the waypoints without checking obstacles.";
    action = hasPack ? "Try again" : "Choose game pack";
    if (!hasPack) onAction = onChoosePack;
  } else if (warnings?.length) {
    state = "warning";
    label = warnings.map((warning) => measure.text(waypointWarningText(warning))).join(" ");
    detail = "The preview and robot use the same certified plan. Required headings and angular limits still apply.";
  } else {
    return null;
  }
  return (
    <div role="status" data-testid="plan-status" data-state={state} aria-busy={planning}
      className={reason !== undefined ? "plan-status plan-status--reason" : "plan-status"}>
      <span className="plan-status__dot" aria-hidden="true" />
      <span className="plan-status__label">{label}</span>
      {reason !== undefined && <span className="plan-status__reason">{measure.text(reason)}</span>}
      {detail !== undefined && <InfoHint text={detail} />}
      {action && <Button size="sm" style={ACTION} onClick={onAction}>{action}</Button>}
    </div>
  );
}
