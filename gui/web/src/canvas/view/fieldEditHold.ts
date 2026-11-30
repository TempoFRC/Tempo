// whether a field holds a pressed editing pointer. The Code view keeps its
// width while one is held, so the field never resizes under a drag; the width
// settles to the code once the pointer is let go.
let held = false;
const listeners = new Set<() => void>();

export function fieldEditHeld(): boolean {
  return held;
}

export function setFieldEditHeld(next: boolean): void {
  if (held === next) return;
  held = next;
  for (const listener of [...listeners]) listener();
}

export function onFieldEditHold(listener: () => void): () => void {
  listeners.add(listener);
  return () => { listeners.delete(listener); };
}
