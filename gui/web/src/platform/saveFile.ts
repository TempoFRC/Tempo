// shared text-file output for the export panels and robot-file export.

export function safeFilename(filename: string, fallback = "tempo-source.txt"): string {
  const basename = filename.split(/[\\/]/).at(-1)?.trim() ?? "";
  return basename.replace(/[^A-Za-z0-9._-]/g, "-") || fallback;
}

export function downloadTextFile(filename: string, contents: string): void {
  const blob = new Blob([contents], { type: "text/plain;charset=utf-8" });
  const url = URL.createObjectURL(blob);
  try {
    const anchor = document.createElement("a");
    anchor.href = url;
    anchor.download = filename;
    anchor.click();
  } finally {
    URL.revokeObjectURL(url);
  }
}
