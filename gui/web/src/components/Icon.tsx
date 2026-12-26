import type { CSSProperties } from "react";
import { ICONS, type IconName } from "../icons";
import "./icon.css";

/** one icon from src/icons as an SVG element, for use inside another SVG. */
export function SvgIcon({ name, size = 16 }: { name: IconName; size?: number }) {
  const body = ICONS[name].replace(/^<svg\b[^>]*>|<\/svg>$/g, "");
  return <svg width={size} height={size} viewBox="0 0 16 16" fill="none" stroke="currentColor" strokeWidth={1.5}
    strokeLinecap="round" strokeLinejoin="round" aria-hidden="true" dangerouslySetInnerHTML={{ __html: body }} />;
}

/**
 * one icon from src/icons, inline so it takes the text color. Hidden from
 * screen readers unless `label` names it; a labeled button around it names
 * it instead. An icon that stands alone as a mark takes a `title`, which
 * shows on hover as a button's does.
 */
export function Icon({ name, size = 16, label, title, className, style }: {
  name: IconName; size?: number; label?: string; title?: string; className?: string; style?: CSSProperties;
}) {
  return <span className={className ? `icon ${className}` : "icon"} data-icon={name}
    role={label ? "img" : undefined} aria-label={label} aria-hidden={label ? undefined : true} title={title}
    style={{ width: size, height: size, ...style }} dangerouslySetInnerHTML={{ __html: ICONS[name] }} />;
}
