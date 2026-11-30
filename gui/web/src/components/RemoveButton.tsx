import type { MouseEvent } from "react";
import { IconButton } from "./IconButton";
import { Icon } from "./Icon";

/** the small trash button at the end of a row that removes what the row shows. */
export function RemoveButton({ label, onClick, disabled, title, tabIndex }: {
  /** the accessible name, such as "Remove rotation target". */
  label: string;
  onClick: (event: MouseEvent<HTMLButtonElement>) => void;
  disabled?: boolean;
  title?: string;
  tabIndex?: number;
}) {
  return <IconButton size="sm" variant="ghost" aria-label={label} title={title ?? label} disabled={disabled} tabIndex={tabIndex}
    onClick={(event) => { event.stopPropagation(); onClick(event); }}><Icon name="trash" size={14} /></IconButton>;
}
