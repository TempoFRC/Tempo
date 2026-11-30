// the code round-trip engine: emit a document as regions, parse the authored
// region back into the document.
export type { CodeLang, CodeRegion, LineRange, ParseOutcome } from "./types";
export { emitDocumentCode, authoredRegion, type EmitLookups, type EmitOutcome, type DocumentKind } from "./emit";
export { parsePathCode, type PathParseContext } from "./lowerComposer";
export { parseAutoCode, autoSymbols, type AutoParseContext, type AutoSymbols } from "./lowerSetlist";
export { parseChain, splitDotted, type ChainAst, type ChainParseResult, type Call, type Expr, type Statement, type Span } from "./chain";
export { tokenize, type Token, type TokenKind, type TokenizeResult } from "./tokenize";
export { canonicalMethod, canonicalType } from "./dialect";
export { CodeError } from "./errors";
export { definedSymbols, definitionSources, definitionState, definitionStatements, stripDefined, type DefinedSymbols, type DefinitionState, type StripResult } from "./existing";
