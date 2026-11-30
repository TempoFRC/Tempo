import React from "react";
import { TempoIcon } from "./TempoIcon";

interface Props {
  /** text size in CSS pixels. */
  size?: number;
  style?: React.CSSProperties;
}

/** the shared Tempo icon with native-font branding. */
export function Wordmark({ size = 17, style = {} }: Props) {
  return (
    <span style={{ display: "inline-flex", alignItems: "center", gap: `${Math.round(size * 0.36)}px`, lineHeight: 1, ...style }}>
      <span aria-label="Tempo" style={{ fontSize: size, fontWeight: 800, color: "var(--accent)" }}>Tempo</span>
      <TempoIcon size={Math.round(size * 1.88)} />
    </span>
  );
}
