import type { ButtonHTMLAttributes } from "react";
import { Button } from "../Button";
import { Icon } from "../Icon";

/** the one add button inside inspectors and settings: a plus and the word Add.
 *  the visible label stays "Add" everywhere; `aria-label` names what is added. */
export function AddInline({ disabled, title, onClick, ...rest }: {
  "aria-label": string; disabled?: boolean; title?: string; onClick: () => void;
} & Omit<ButtonHTMLAttributes<HTMLButtonElement>, "onClick" | "children">) {
  return <Button size="sm" disabled={disabled} title={title} onClick={onClick} iconLeft={<Icon name="plus" />} {...rest}>Add</Button>;
}
