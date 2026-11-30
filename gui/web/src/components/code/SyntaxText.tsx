import { SyntaxCode, type SyntaxLanguage } from "./SyntaxCode";

interface SyntaxTextProps {
  text: string;
  language: SyntaxLanguage;
}

/** only explicitly delimited code is highlighted; surrounding prose stays text. */
export function SyntaxText({ text, language }: SyntaxTextProps) {
  return <>{text.split(/`([^`\r\n]+)`/g).map((part, index) => index % 2 === 1
    ? <SyntaxCode key={index} code={part} language={language} />
    : part)}</>;
}
