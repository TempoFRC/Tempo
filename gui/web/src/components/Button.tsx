import React from "react";

type Variant = "default" | "primary" | "ghost" | "danger";
type Size = "sm" | "md" | "lg";

interface ButtonProps extends Omit<React.ButtonHTMLAttributes<HTMLButtonElement>, "type"> {
  variant?: Variant;
  size?: Size;
  active?: boolean;
  iconLeft?: React.ReactNode;
}

// a button is 32px (small 28px) with a 4px radius. Default is a hairline
// outline on no fill, primary an accent fill, ghost text only, and danger the
// default outline with the danger color as its text.
const SIZES: Record<Size, React.CSSProperties> = {
  sm: { minHeight: "var(--control-h-compact)", padding: "0 10px", fontSize: "var(--fs-small)" },
  md: { minHeight: "var(--control-h)", padding: "0 12px", fontSize: "var(--fs-base)" },
  lg: { minHeight: "calc(36px * var(--ui-scale))", padding: "0 14px", fontSize: "var(--fs-base)" },
};

const VARIANTS: Record<Variant, React.CSSProperties> = {
  default: {},
  primary: { background: "var(--tempo-accent)", color: "var(--tempo-on-accent)", border: "1px solid var(--tempo-accent)" },
  ghost: { background: "transparent", border: "1px solid transparent", color: "var(--tempo-muted)" },
  danger: { color: "var(--tempo-red)" },
};

export const Button = React.forwardRef<HTMLButtonElement, ButtonProps>(function Button({ children, variant = "default", size = "md", disabled = false, active = false, iconLeft = null, onClick, title, style = {}, ...rest }, ref) {
  const [hover, setHover] = React.useState(false);
  const base: React.CSSProperties = {
    display: "inline-flex", alignItems: "center", justifyContent: "center", gap: "6px",
    boxSizing: "border-box", lineHeight: 1.2, fontWeight: 500,
    borderRadius: "var(--radius-md)", border: "1px solid var(--tempo-line)",
    background: "transparent", color: "var(--tempo-white)",
    cursor: disabled ? "default" : "pointer", opacity: disabled ? 0.45 : 1,
    maxWidth: "100%", whiteSpace: "normal", overflowWrap: "anywhere", textAlign: "center",
    transition: "var(--transition-control)", ...SIZES[size],
  };
  const activeStyle: React.CSSProperties = active
    ? { background: "var(--tempo-accent)", color: "var(--tempo-on-accent)", border: "1px solid var(--tempo-accent)" }
    : {};
  const hoverStyle: React.CSSProperties = hover && !disabled
    ? variant === "primary" || active ? { background: "var(--tempo-accent-hi)", borderColor: "var(--tempo-accent-hi)" }
      : variant === "ghost" ? { background: "var(--tempo-panel-3)", color: "var(--tempo-white)" }
      : { background: "var(--tempo-panel-3)" }
    : {};
  return (
    <button ref={ref} type="button" title={title} disabled={disabled} onClick={onClick}
      onMouseEnter={() => setHover(true)} onMouseLeave={() => setHover(false)}
      style={{ ...base, ...VARIANTS[variant], ...activeStyle, ...hoverStyle, ...style }} {...rest}>
      {iconLeft && <span aria-hidden="true" style={{ display: "inline-flex" }}>{iconLeft}</span>}
      {children}
    </button>
  );
});
