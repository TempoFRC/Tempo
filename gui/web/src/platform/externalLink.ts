import { showShellNotice } from "./shellNoticeStore";
import { openExternalUrl } from "./tauriBridge";

/**
 * Open `url` in the system browser through the desktop shell. When the shell
 * refuses the address or the browser does not start, a notice shows the
 * address, so it can be opened by hand.
 */
export function openLink(url: string): void {
  void openExternalUrl(url).catch((error) => {
    console.warn("Could not open the link:", error);
    showShellNotice({ text: `Could not open ${url} in the browser.`, error: true });
  });
}
