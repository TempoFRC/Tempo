import { useCallback, useEffect, useRef, useState } from "react";

/**
 * Copy for a code block: "Copied" shows for 1.5 s after the clipboard accepts
 * the text, and a refusal names why. A copy that finishes after the text
 * changed reports nothing, since it no longer matches what is shown.
 */
export function useCopyText(text: string | null) {
  const [copied, setCopied] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const version = useRef(0);
  const timer = useRef<ReturnType<typeof setTimeout> | null>(null);
  useEffect(() => {
    setCopied(false); setError(null);
    version.current++;
  }, [text]);
  useEffect(() => () => { if (timer.current) clearTimeout(timer.current); }, []);
  const copy = useCallback(async () => {
    if (text == null) return;
    const current = ++version.current;
    try {
      if (!navigator.clipboard?.writeText) throw new Error("Clipboard unavailable");
      await navigator.clipboard.writeText(text);
      if (current !== version.current) return;
      setCopied(true); setError(null);
      if (timer.current) clearTimeout(timer.current);
      timer.current = setTimeout(() => setCopied(false), 1500);
    } catch {
      if (current === version.current) { setCopied(false); setError("Copy failed. Select the code and copy it."); }
    }
  }, [text]);
  return { copy, copied, error };
}
