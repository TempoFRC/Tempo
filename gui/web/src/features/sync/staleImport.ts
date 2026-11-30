/**
 * a source import stopped before it applied anything, because the workspace
 * changed under it. A failed rollback of a partial save is a plain Error, so it
 * is never mistaken for this.
 */
export class StaleImportError extends Error {}
