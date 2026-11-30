import { useId, useState } from "react";
import { Modal } from "../../components/layout/Modal";
import { Button } from "../../components/Button";
import { Tabs, tabId, tabPanelId } from "../../components/navigation/Tabs";
import { GeneralSettings } from "./GeneralSettings";
import { UnitSettings } from "./UnitSettings";
import { AppearanceSettings } from "./AppearanceSettings";
import { WorkspaceSettings } from "./WorkspaceSettings";
import { SettingsHold } from "./SettingsLayout";
import { KeybindSettings } from "../keybinds/KeybindSettings";
import { RobotCodeSettings } from "../robotCode/RobotCodeSettings";
import "./settingsModal.css";

export type SettingsTab = "general" | "units" | "robot-code" | "appearance" | "shortcuts" | "workspace";

export const SETTINGS_TABS: readonly { value: SettingsTab; label: string }[] = [
  { value: "general", label: "General" },
  { value: "units", label: "Units" },
  { value: "robot-code", label: "Robot code" },
  { value: "appearance", label: "Appearance" },
  { value: "shortcuts", label: "Shortcuts" },
  { value: "workspace", label: "Workspace" },
];

/** `initialTab` opens on a tab other than General; a tab that does not exist opens General. */
export function SettingsModal({ onClose, initialTab = "general" }: { onClose: () => void; initialTab?: SettingsTab }) {
  const [tab, setTab] = useState<SettingsTab>(() => SETTINGS_TABS.some((entry) => entry.value === initialTab) ? initialTab : "general");
  const ids = useId();
  return (
    <Modal width={680} height={640} title="Settings" onClose={onClose}
      toolbar={<Tabs tabs={SETTINGS_TABS.map(({ value, label }) => ({ value, label }))} value={tab} fill={false} ariaLabel="Settings sections" idBase={ids}
        onChange={(value) => setTab(SETTINGS_TABS.find((entry) => entry.value === value)?.value ?? "general")}
        style={{ flexWrap: "wrap", marginBottom: -1, borderBottom: 0 }} />}
      footer={<Button variant="primary" onClick={onClose}>Done</Button>}>
      <div role="tabpanel" id={tabPanelId(ids, tab)} aria-labelledby={tabId(ids, tab)} className="app-settings-panel">
        {tab === "general" && <GeneralSettings />}
        {tab === "units" && <SettingsHold><UnitSettings /></SettingsHold>}
        {tab === "robot-code" && <RobotCodeSettings />}
        {tab === "appearance" && <AppearanceSettings />}
        {tab === "shortcuts" && <KeybindSettings />}
        {tab === "workspace" && <WorkspaceSettings />}
      </div>
    </Modal>
  );
}
