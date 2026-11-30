import type { ButtonHTMLAttributes, ReactNode } from "react";
import { InfoHint } from "../InfoHint";
import "./outline.css";
import { Icon } from "../Icon";

/** the list's one add affordance: full-width at the bottom, or inline inside a group. */
export function AddButton({ children, inline = false, ...rest }: { children: ReactNode; inline?: boolean } & ButtonHTMLAttributes<HTMLButtonElement>) {
  return (
    <button type="button" className={`oadd${inline ? " oadd--inline" : ""}`} {...rest}>
      <Icon name="plus" size={12} />{children}
    </button>
  );
}

export function EmptyState({ title, hint, action }: { title: ReactNode; hint?: string; action?: ReactNode }) {
  return (
    <div className="oempty" role="status">
      <p className="oempty__title">{title}{hint && <InfoHint text={hint} />}</p>
      {action && <div className="oempty__action">{action}</div>}
    </div>
  );
}
