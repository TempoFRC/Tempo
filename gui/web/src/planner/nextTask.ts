// a callback on a task of its own, after the current task and its microtasks.
// A MessageChannel message runs as soon as the tasks before it end, ahead of a
// frame that is not due yet; a zero-delay timer is held to 4 ms once timers
// nest. A plan sent from it can be back before the next frame.

type Callback = () => void;

const queue: { callback: Callback; live: boolean }[] = [];
let channel: MessageChannel | null = null;

function run(): void {
  const entry = queue.shift();
  if (queue.length === 0 && channel) {
    // a port with a listener keeps a Node process alive; an idle one is closed.
    channel.port1.close();
    channel = null;
  }
  if (entry?.live) entry.callback();
}

/** run `callback` on the next task; the returned function cancels it if it has not run. */
export function nextTask(callback: Callback): () => void {
  const entry = { callback, live: true };
  if (typeof MessageChannel !== "function") {
    const handle = setTimeout(() => { if (entry.live) callback(); }, 0);
    return () => { entry.live = false; clearTimeout(handle); };
  }
  if (!channel) {
    channel = new MessageChannel();
    channel.port1.onmessage = run;
  }
  queue.push(entry);
  channel.port2.postMessage(null);
  return () => { entry.live = false; };
}
