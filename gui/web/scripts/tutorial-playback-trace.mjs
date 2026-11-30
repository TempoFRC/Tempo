/** Trace costs belong to the sampled editor's renderer thread. */
export function playbackTraceCosts(trace, practice) {
  const frames = trace.traceEvents.find((event) => event.name === "TracingStartedInBrowser")?.args.data.frames;
  const frame = frames?.find((frame) => frame.url.includes("practice=1") === practice);
  if (!frame) throw new Error("The trace does not identify the sampled editor frame");
  const main = trace.traceEvents.find((event) => event.name === "thread_name" && event.pid === frame.processId && event.args.name === "CrRendererMain");
  if (!main) throw new Error("The trace does not identify the renderer's main thread");
  const events = trace.traceEvents.filter((event) => event.pid === frame.processId && event.tid === main.tid && event.ph === "X");
  const groups = new Map();
  for (const event of events) {
    if (event.name !== "FunctionCall" || event.args.data.frame !== frame.frame) continue;
    const { functionName, url } = event.args.data;
    const source = url ? new URL(url).pathname : "probe";
    const key = `${functionName || "(anonymous)"} ${source}`;
    if (!groups.has(key)) groups.set(key, []);
    groups.get(key).push(event.dur / 1000);
  }
  const callbacks = [...groups].map(([name, times]) => {
    times.sort((a, b) => a - b);
    const totalMs = times.reduce((a, b) => a + b, 0);
    return { name, count: times.length, totalMs, meanMs: totalMs / times.length, p95Ms: times[Math.floor((times.length - 1) * 0.95)] };
  }).sort((a, b) => b.totalMs - a.totalMs);
  const stages = ["RunTask", "FireAnimationFrame", "RunMicrotasks", "UpdateLayoutTree", "Layout", "Paint", "MinorGC"]
    .map((name) => ({ name, count: events.filter((event) => event.name === name).length,
      totalMs: events.filter((event) => event.name === name).reduce((sum, event) => sum + event.dur / 1000, 0) }));
  return { callbacks, stages };
}
