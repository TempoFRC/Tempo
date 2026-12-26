import { create } from "zustand";

/** One line the desktop shell's toast shows: what happened to a file or a link the page handed it. */
export interface ShellNotice {
  text: string;
  error: boolean;
}

/** The lines shown until the user dismisses them. */
export const useShellNoticeStore = create<{ notices: ShellNotice[] }>(() => ({ notices: [] }));

/** Add a line; one already showing with the same text moves to the end. */
export function showShellNotice(notice: ShellNotice): void {
  useShellNoticeStore.setState((state) => ({ notices: [...state.notices.filter((shown) => shown.text !== notice.text), notice] }));
}

export function dismissShellNotices(): void {
  useShellNoticeStore.setState({ notices: [] });
}
