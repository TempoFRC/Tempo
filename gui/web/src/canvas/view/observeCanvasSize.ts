/** refresh a canvas for element-size and display-density changes. */
export function observeCanvasSize(element: Element, refresh: () => void): () => void {
  let disposed = false;
  let media: MediaQueryList | undefined;
  const redraw = () => { if (!disposed) refresh(); };
  const watchDensity = () => {
    media?.removeEventListener("change", densityChanged);
    media = window.matchMedia?.(`(resolution: ${window.devicePixelRatio || 1}dppx)`);
    media?.addEventListener("change", densityChanged);
  };
  const densityChanged = () => {
    if (disposed) return;
    watchDensity();
    redraw();
  };
  const observer = new ResizeObserver(redraw);
  observer.observe(element);
  document.fonts?.addEventListener("loadingdone", redraw);
  watchDensity();
  redraw();
  return () => {
    disposed = true;
    observer.disconnect();
    document.fonts?.removeEventListener("loadingdone", redraw);
    media?.removeEventListener("change", densityChanged);
  };
}
