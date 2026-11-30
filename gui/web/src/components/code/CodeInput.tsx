import { usePracticeControl } from "../../tutorial/controlState";
import { useLayoutEffect, useRef, type InputHTMLAttributes } from "react";
import { SyntaxCode, type SyntaxLanguage } from "./SyntaxCode";

export interface CodeInputProps extends Omit<InputHTMLAttributes<HTMLInputElement>, "value" | "defaultValue" | "type"> {
  value: string;
  language: SyntaxLanguage;
}

/** A single-line code field. The native input owns editing, selection and focus. */
export function CodeInput({ value, language, style, className = "", onScroll, onSelect, onKeyUp, ...props }: CodeInputProps) {
  // text inputs strip CR/LF from their visible value, including imported values.
  // paint that same view without rewriting the controlled source or firing a change.
  const visibleValue = value.replace(/[\r\n]/g, "");
  const input = useRef<HTMLInputElement>(null);
  usePracticeControl({ value }, input);
  const paint = useRef<HTMLSpanElement>(null);
  const text = useRef<HTMLSpanElement>(null);
  const syncScroll = () => {
    if (input.current && text.current) text.current.style.transform = `translateX(${-input.current.scrollLeft}px)`;
  };
  const syncMetrics = () => {
    if (!input.current || !paint.current) return;
    const metrics = getComputedStyle(input.current);
    Object.assign(paint.current.style, {
      inset: `${metrics.borderTopWidth} ${metrics.borderRightWidth} ${metrics.borderBottomWidth} ${metrics.borderLeftWidth}`,
      padding: metrics.padding,
      fontFamily: metrics.fontFamily, fontSize: metrics.fontSize, fontWeight: metrics.fontWeight,
      fontStyle: metrics.fontStyle, lineHeight: metrics.lineHeight, letterSpacing: metrics.letterSpacing,
      fontVariant: metrics.fontVariant, fontFeatureSettings: metrics.fontFeatureSettings,
      opacity: metrics.opacity,
    });
    syncScroll();
  };
  useLayoutEffect(syncMetrics);
  useLayoutEffect(() => {
    if (!input.current) return;
    const observer = new ResizeObserver(syncMetrics);
    observer.observe(input.current);
    return () => observer.disconnect();
  }, []);
  return <span className="code-input" data-language={language}>
    <input {...props} ref={input} type="text" value={value}
      spellCheck={props.spellCheck ?? false} autoComplete={props.autoComplete ?? "off"}
      autoCapitalize={props.autoCapitalize ?? "none"} autoCorrect={props.autoCorrect ?? "off"}
      className={`code-input__native ${className}`.trim()}
      onScroll={(event) => { syncScroll(); onScroll?.(event); }}
      onSelect={(event) => { syncScroll(); onSelect?.(event); }}
      onKeyUp={(event) => { syncScroll(); onKeyUp?.(event); }}
      style={{ width: "100%", minWidth: 0, boxSizing: "border-box", ...style, fontFamily: "var(--font-mono)", color: "transparent", caretColor: "var(--tempo-accent)" }} />
    <span ref={paint} className="code-input__paint" aria-hidden="true">
      <span className="code-input__clip"><span ref={text} className="code-input__text"><SyntaxCode code={visibleValue} language={language} /></span></span>
    </span>
  </span>;
}
