import type { CSSProperties } from "react";
import icon from "@assets/brand/tempoIcon.svg?raw";
import "./tempoIcon.css";

/** the bundled brand SVG stays inline so its color variables inherit from the page. */
export function TempoIcon({ size = 32, style }: { size?: number; style?: CSSProperties }) {
  return <span className="tempo-brand-icon" aria-hidden="true" style={{ width: size, height: size, ...style }}
    dangerouslySetInnerHTML={{ __html: icon }} />;
}
