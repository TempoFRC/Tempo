import React from "react";

type Shape = "square" | "round";
type Variant = "default" | "accent" | "ghost";
type Size = "xs" | "sm" | "md" | "lg";

interface IconButtonProps extends Omit<React.ButtonHTMLAttributes<HTMLButtonElement>, "type"> {
  shape?: Shape;
  variant?: Variant;
  size?: Size;
}

// an icon button is 32px square with no border (small 28px, extra small 26px);
// hover fills it with the hover surface.
const DIMS: Record<Size, number> = { xs: 26, sm: 28, md: 32, lg: 34 };
const VARIANTS: Record<Variant, React.CSSProperties> = {
  default: { background: "transparent", color: "var(--tempo-white)", border: "0" },
  accent: { background: "var(--tempo-accent)", color: "var(--tempo-on-accent)", border: "0", fontWeight: 700 },
  ghost: { background: "transparent", color: "var(--tempo-muted)", border: "0" },
};

export function IconButton({ children, shape = "square", variant = "default", size = "md", title, disabled = false, onClick, style = {}, ...rest }: IconButtonProps) {
  const [hover, setHover] = React.useState(false);
  const d = DIMS[size];
  const hoverStyle: React.CSSProperties = hover && !disabled
    ? variant === "accent" ? { background: "var(--tempo-accent-hi)" } : { background: "var(--tempo-panel-3)", color: "var(--tempo-white)" }
    : {};
  return (
    <button type="button" title={title} disabled={disabled} onClick={onClick}
      onMouseEnter={() => setHover(true)} onMouseLeave={() => setHover(false)}
      style={{
        width: d, height: d, flex: "0 0 auto", display: "inline-flex", alignItems: "center", justifyContent: "center",
        padding: 0, fontSize: size === "lg" ? "var(--fs-lg)" : "var(--fs-md)", lineHeight: 1,
        borderRadius: shape === "round" ? "50%" : "var(--radius-md)",
        cursor: disabled ? "default" : "pointer", opacity: disabled ? 0.45 : 1,
        transition: "var(--transition-control)", ...VARIANTS[variant], ...hoverStyle, ...style,
      }} {...rest}>
      {children}
    </button>
  );
}
