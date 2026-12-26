import { expect, test, vi } from "vitest";
import { fireEvent, render, screen, within } from "@testing-library/react";
import { useState } from "react";
import { PanelNote, PanelRow, PanelSection, PanelTabs, RightPanel } from "./RightPanel";

function Tabs() {
  const [tab, setTab] = useState<"props" | "code">("props");
  return <RightPanel label="Path">
    <PanelTabs tabs={[{ value: "props", label: "Properties" }, { value: "code", label: "Code", badge: 2 }]} value={tab} onChange={setTab} />
  </RightPanel>;
}

test("the panel tabs are equal halves that select by click and arrow keys, and the panel keeps one width", () => {
  render(<Tabs />);
  const panel = screen.getByRole("complementary", { name: "Path" });
  const list = within(panel).getByRole("tablist", { name: "Panel" });
  const [props, code] = within(list).getAllByRole("tab");
  expect(props).toHaveAttribute("aria-selected", "true");
  expect(code).toHaveTextContent("Code2");
  expect(within(code).getByLabelText("2 to fix")).toBeInTheDocument();
  fireEvent.keyDown(props, { key: "ArrowRight" });
  expect(code).toHaveAttribute("aria-selected", "true");
  expect(code).toHaveFocus();
  expect(panel).not.toHaveAttribute("data-wide");
  fireEvent.click(props);
  expect(props).toHaveAttribute("aria-selected", "true");
});

test("a section collapses from its header and shows its count", () => {
  const onToggle = vi.fn();
  render(<PanelSection title="Waypoints" count={4} onToggle={onToggle}><p>Body</p></PanelSection>);
  const head = screen.getByRole("button", { name: /Waypoints/ });
  expect(head).toHaveAttribute("aria-expanded", "true");
  expect(head).toHaveTextContent("4");
  expect(screen.getByText("Body")).toBeInTheDocument();
  fireEvent.click(head);
  expect(head).toHaveAttribute("aria-expanded", "false");
  expect(screen.queryByText("Body")).toBeNull();
  expect(onToggle).toHaveBeenCalledWith(false);
});

test("a section with an id stays as it was left when it mounts again, and ends in its add button", () => {
  const add = vi.fn();
  const view = render(<PanelSection title="Rotation" sectionId="rotation-memory" defaultOpen={false} count={2}
    add={{ label: "Rotation", ariaLabel: "Add rotation", onClick: add }}><p>Target</p></PanelSection>);
  const head = screen.getByRole("button", { name: /Rotation/ });
  expect(head).toHaveAttribute("aria-expanded", "false");
  expect(head).toHaveTextContent("2");
  fireEvent.click(head);
  fireEvent.click(screen.getByRole("button", { name: "Add rotation" }));
  expect(add).toHaveBeenCalled();
  view.unmount();
  render(<PanelSection title="Rotation" sectionId="rotation-memory" defaultOpen={false}><p>Target</p></PanelSection>);
  expect(screen.getByText("Target")).toBeInTheDocument();
});

test("a row puts its label left of its control and can mark that it carries to later legs", () => {
  render(<><PanelRow label="Speed" carries row="speed"><select aria-label="speed" /></PanelRow><PanelNote warning>Shortened.</PanelNote></>);
  expect(document.querySelector('[data-row="speed"]')).toHaveTextContent("Speed");
  // the mark's name also shows on hover.
  expect(screen.getByRole("img", { name: "Carries to later legs" })).toHaveAttribute("title", "Carries to later legs");
  expect(screen.getByText("Shortened.")).toHaveClass("right-panel__note--warning");
});
