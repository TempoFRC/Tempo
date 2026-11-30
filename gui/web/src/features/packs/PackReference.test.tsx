import { useSettingsStore } from "../settings/settingsStore";
import { formatQuantityText } from "../../units/measurements";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { vi } from "vitest";
import { REFERENCE, REFERENCE_GROUPS, type RefSection } from "./toml/packReference";
import { PackReference } from "./PackReference";

const TOPIC_GROUPS = [
  { group: "Pack setup", topics: [["shape", "Pack structure"], ["meta", "Pack details"], ["field", "Field settings"]] },
  { group: "Field elements", topics: [["obstacles", "Obstacles"], ["terrain", "Terrain"], ["regions", "Regions"]] },
  { group: "Shapes", topics: [["rectangle", "Rectangle"], ["circle", "Circle"], ["polygon", "Polygon"], ["c-rectangle", "Centered rectangle"], ["rotation", "Shape rotation"], ["regular-polygon", "Regular polygon"]] },
  { group: "Field rules", topics: [["bounds", "Field bounds"], ["ids", "IDs & duplicates"], ["limits", "Pack limits"], ["horizontal-mirror", "Same-alliance copies"], ["symmetry", "Alliance symmetry"]] },
] as const;

function topics() { return within(screen.getByRole("navigation", { name: "Reference topics" })); }

function selectTopic(section: RefSection) {
  fireEvent.click(topics().getByRole("button", { name: section.label }));
  expect(screen.getAllByRole("article")).toHaveLength(1);
  expect(topics().getAllByRole("button", { current: true })).toHaveLength(1);
  expect(topics().getByRole("button", { name: section.label })).toHaveAttribute("aria-current", "true");
  return screen.getByRole("article", { name: section.label });
}

function expectProse(element: Element, text: string) {
  const fragments = [...text.matchAll(/`([^`\r\n]+)`/g)].map((match) => match[1]);
  expect(element.textContent).toBe(text.replace(/`([^`\r\n]+)`/g, "$1"));
  const code = [...element.querySelectorAll("code")];
  expect(code.map((fragment) => fragment.textContent)).toEqual(fragments);
  for (const fragment of code) expect(fragment).toHaveAttribute("data-language", "toml");
  if (fragments.length === 0) {
    expect(element.childNodes).toHaveLength(1);
    expect(element.firstChild?.nodeType).toBe(Node.TEXT_NODE);
  }
}

test("all 17 topics have distinct names and IDs in their four navigation groups", () => {
  render(<PackReference onInsert={() => {}} />);
  expect(REFERENCE_GROUPS).toEqual(TOPIC_GROUPS.map(({ group }) => group));
  expect(REFERENCE.map(({ id, label, group }) => ({ id, label, group }))).toEqual(
    TOPIC_GROUPS.flatMap(({ group, topics: entries }) => entries.map(([id, label]) => ({ id, label, group }))),
  );
  expect(REFERENCE).toHaveLength(17);
  expect(new Set(REFERENCE.map(({ id }) => id)).size).toBe(17);
  expect(new Set(REFERENCE.map(({ label }) => label)).size).toBe(17);
  expect(topics().getAllByRole("button")).toHaveLength(17);
  for (const { group, topics: entries } of TOPIC_GROUPS) {
    const heading = topics().getByRole("heading", { name: group });
    expect(within(heading.parentElement!).getAllByRole("button").map((button) => button.textContent))
      .toEqual(entries.map(([, label]) => label));
  }
  expect(screen.getByRole("status").textContent).toBe("17 topics");
  expect(screen.getAllByRole("article")).toHaveLength(1);
  expect(screen.getByRole("article", { name: "Pack structure" })).toBeInTheDocument();
  expect(topics().getByRole("button", { name: "Pack structure" })).toHaveAttribute("aria-current", "true");
});

test.each(REFERENCE)("$label example is selectable highlighted source and inserts only through its action", (section) => {
  const insert = vi.fn();
  const original = section.snippet!;
  render(<PackReference onInsert={insert} />);
  const article = selectTopic(section);
  const example = within(article).getByRole("region", { name: `${section.label} example` });
  const pre = within(example).getByLabelText(`${section.label} TOML example`);
  expect(pre.tagName).toBe("PRE");
  expect(pre).toHaveAttribute("tabindex", "0");
  expect(pre.querySelector("button")).toBeNull();
  expect(pre.textContent).toBe(original);
  expect(pre.querySelector("code")).toHaveClass("syntax-code");
  expect(pre.querySelector("code")).toHaveAttribute("data-language", "toml");
  expect(pre.querySelector("code")?.textContent).toBe(original);
  expect(pre.querySelectorAll("[data-token-kind]").length).toBeGreaterThan(0);
  expect(original.endsWith("\n")).toBe(true);
  pre.focus();
  expect(pre).toHaveFocus();
  fireEvent.click(pre.querySelector("[data-token-kind]")!);
  fireEvent.keyDown(pre, { key: "Enter" });
  fireEvent.keyDown(pre, { key: " " });
  expect(insert).not.toHaveBeenCalled();
  const selection = window.getSelection()!;
  const range = document.createRange();
  range.selectNodeContents(pre);
  selection.removeAllRanges();
  selection.addRange(range);
  expect(selection.toString()).toBe(original);
  selection.removeAllRanges();
  const action = within(example).getByRole("button", { name: `Insert ${section.label.toLowerCase()} example` });
  expect(action).toBeEnabled();
  fireEvent.click(action);
  expect(insert).toHaveBeenCalledTimes(1);
  expect(insert).toHaveBeenCalledWith(original);
  expect(section.snippet).toBe(original);
  expect(pre.textContent).toBe(original);
});

test.each(REFERENCE)("$label preserves its wording, table syntax, fields, and explicitly marked inline code", (section) => {
  render(<PackReference onInsert={() => {}} />);
  const article = selectTopic(section);
  expect(within(article).getByRole("heading", { name: section.label })).toBeInTheDocument();
  expect(within(article).getByText(section.group)).toBeInTheDocument();
  expectProse(article.querySelector("header > p")!, formatQuantityText(section.blurb, useSettingsStore.getState()));
  const table = article.querySelector("header > code");
  if (section.title.startsWith("[")) {
    expect(table?.textContent).toBe(section.title);
    expect(table).toHaveAttribute("data-language", "toml");
    expect(table?.querySelector('[data-token-kind="table"]')).not.toBeNull();
  } else expect(table).toBeNull();
  if (section.keys) {
    const fields = within(article).getByRole("region", { name: `${section.label} fields` });
    const terms = fields.querySelectorAll("dt");
    expect(terms).toHaveLength(section.keys.length);
    section.keys.forEach((key, index) => {
      const term = terms[index];
      expect(term.querySelector("code")?.textContent).toBe(key.key);
      expect(term.querySelector("code")).toHaveAttribute("data-language", "toml");
      expect(within(term).getByText(key.required ? "Required" : "Optional")).toBeInTheDocument();
      const definitions = term.parentElement!.querySelectorAll("dd");
      expect(definitions).toHaveLength(2);
      expect(definitions[0].textContent).toBe(key.type);
      expect(definitions[0].querySelector("code")).toBeNull();
      expectProse(definitions[1], key.what);
    });
  } else expect(within(article).queryByRole("region", { name: `${section.label} fields` })).toBeNull();
  if (section.notes) {
    const rules = within(article).getByRole("region", { name: `${section.label} rules` });
    const notes = within(rules).getAllByRole("listitem");
    expect(notes).toHaveLength(section.notes.length);
    section.notes.forEach((note, index) => expectProse(notes[index], note));
  } else expect(within(article).queryByRole("region", { name: `${section.label} rules` })).toBeNull();
});

test.each([
  { area: "label", query: "Centered rectangle", ids: ["c-rectangle"] },
  { area: "key", query: "fieldImageCorners", ids: ["meta"] },
  { area: "type", query: "number[]", ids: ["meta"] },
  { area: "notes", query: "mixing dimensions", ids: ["c-rectangle"] },
  { area: "key explanation", query: "image pixels", ids: ["meta"] },
  { area: "example source", query: "ramp", ids: ["terrain"] },
  { area: "source title", query: "turning a shape", ids: ["rotation"] },
  { area: "group", query: "field rules", ids: ["bounds", "ids", "limits", "horizontal-mirror", "symmetry"] },
  { area: "case and separate terms", query: "  PoLyGoN\n DIAMETERM  ", ids: ["regular-polygon"] },
  { area: "terms across key and type", query: "mIrRoR BoOlEaN", ids: ["obstacles", "terrain", "regions"] },
])("search finds $area matches without inserting or showing unrelated topics", ({ query, ids }) => {
  const insert = vi.fn();
  render(<PackReference onInsert={insert} />);
  fireEvent.change(screen.getByRole("textbox", { name: "Search reference" }), { target: { value: query } });
  expect(topics().getAllByRole("button").map((button) => button.getAttribute("data-topic-id"))).toEqual(ids);
  expect(screen.getByRole("status").textContent).toBe(`${ids.length} ${ids.length === 1 ? "topic" : "topics"}`);
  const expectedGroups = REFERENCE_GROUPS.filter((group) => REFERENCE.some((section) => section.group === group && ids.includes(section.id)));
  expect(topics().getAllByRole("heading").map((heading) => heading.textContent)).toEqual(expectedGroups);
  expect(screen.getAllByRole("article")).toHaveLength(1);
  expect(screen.getByRole("article", { name: REFERENCE.find((section) => section.id === ids[0])!.label })).toBeInTheDocument();
  expect(insert).not.toHaveBeenCalled();
});

test("search preserves a matching selection and recovers the selected topic after no results or fallback", () => {
  const insert = vi.fn();
  render(<PackReference onInsert={insert} />);
  selectTopic(REFERENCE.find((section) => section.id === "circle")!);
  const search = screen.getByRole("textbox", { name: "Search reference" });
  fireEvent.change(search, { target: { value: "shape" } });
  expect(screen.getByRole("article", { name: "Circle" })).toBeInTheDocument();
  fireEvent.change(search, { target: { value: "diameterM" } });
  expect(screen.getByRole("article", { name: "Regular polygon" })).toBeInTheDocument();
  expect(topics().getByRole("button", { name: "Regular polygon" })).toHaveAttribute("aria-current", "true");
  fireEvent.change(search, { target: { value: "not-a-reference-topic" } });
  expect(screen.queryByRole("article")).toBeNull();
  expect(topics().queryByRole("button")).toBeNull();
  expect(topics().getByText("No matching topics")).toBeInTheDocument();
  expect(screen.getByRole("status").textContent).toBe("0 topics");
  expect(screen.queryByRole("button", { name: /^Insert / })).toBeNull();
  fireEvent.click(screen.getByRole("button", { name: "Clear search" }));
  expect(search).toHaveValue("");
  expect(screen.queryByRole("button", { name: "Clear search" })).toBeNull();
  expect(topics().getAllByRole("button")).toHaveLength(17);
  expect(screen.getByRole("article", { name: "Circle" })).toBeInTheDocument();
  expect(topics().getByRole("button", { name: "Circle" })).toHaveAttribute("aria-current", "true");
  expect(insert).not.toHaveBeenCalled();
});

test("compact browsing selection returns to the topic and focuses its heading, including reselection", () => {
  const { container } = render(<PackReference onInsert={() => {}} />);
  const browse = container.querySelector<HTMLButtonElement>(".pack-reference__browse")!;
  const index = container.querySelector(".pack-reference__index")!;
  expect(browse).toHaveAttribute("aria-controls", index.id);
  expect(browse).toHaveAttribute("aria-expanded", "false");
  const circle = REFERENCE.find((section) => section.id === "circle")!;
  for (let selection = 0; selection < 2; selection++) {
    fireEvent.click(browse);
    expect(browse).toHaveAttribute("aria-expanded", "true");
    expect(browse).toHaveTextContent("Back to topic");
    expect(container.querySelector(".pack-reference__workspace")).toHaveClass("pack-reference__workspace--browsing");
    topics().getByRole("button", { name: circle.label }).focus();
    const article = selectTopic(circle);
    expect(browse).toHaveAttribute("aria-expanded", "false");
    expect(browse).toHaveTextContent("Browse topics");
    expect(container.querySelector(".pack-reference__bar")).toHaveTextContent(circle.title.startsWith("[") ? circle.title : circle.label);
    expect(container.querySelector(".pack-reference__workspace")).not.toHaveClass("pack-reference__workspace--browsing");
    expect(within(article).getByRole("heading", { name: circle.label })).toHaveFocus();
  }
});

test("Escape closes compact browsing, restores its button focus, and is handled only while browsing", () => {
  const outerKeyDown = vi.fn();
  const { container } = render(<div onKeyDown={outerKeyDown}><PackReference onInsert={() => {}} /></div>);
  const browse = container.querySelector<HTMLButtonElement>(".pack-reference__browse")!;
  fireEvent.click(browse);
  const search = screen.getByRole("textbox", { name: "Search reference" });
  fireEvent.change(search, { target: { value: "circle" } });
  act(() => search.focus());
  fireEvent.keyDown(search, { key: "Escape" });
  expect(browse).toHaveAttribute("aria-expanded", "false");
  expect(browse).toHaveFocus();
  expect(search).toHaveValue("circle");
  expect(outerKeyDown).not.toHaveBeenCalled();
  fireEvent.keyDown(browse, { key: "Escape" });
  expect(outerKeyDown).toHaveBeenCalledTimes(1);
});

test("ordinary topic navigation retains focus on the selected navigation button", () => {
  render(<PackReference onInsert={() => {}} />);
  const topic = topics().getByRole("button", { name: "Terrain" });
  topic.focus();
  fireEvent.click(topic);
  expect(topic).toHaveFocus();
  expect(screen.getByRole("article", { name: "Terrain" })).toBeInTheDocument();
});

test("the topic resize edge stays outside the scrolling navigation", () => {
  const { container } = render(<PackReference onInsert={() => {}} />);
  const divider = screen.getByRole("separator", { name: "Reference topics width" });
  expect(divider.parentElement).toBe(container.querySelector(".pack-reference__index"));
  expect(screen.getByRole("navigation", { name: "Reference topics" })).not.toContainElement(divider);
  expect(divider).toBeEmptyDOMElement();
  expect(divider).toHaveAttribute("aria-orientation", "vertical");
  selectTopic(REFERENCE.find((section) => section.id === "circle")!);
  expect(screen.getByRole("separator", { name: "Reference topics width" })).toBe(divider);
});

test("topic width changes preserve search and selection and persist across visits", () => {
  localStorage.clear();
  const first = render(<PackReference onInsert={() => {}} />);
  const index = first.container.querySelector<HTMLElement>(".pack-reference__index")!;
  const workspace = index.parentElement!;
  vi.spyOn(index, "getBoundingClientRect").mockReturnValue({ width: 190 } as DOMRect);
  vi.spyOn(workspace, "getBoundingClientRect").mockReturnValue({ width: 1000 } as DOMRect);
  selectTopic(REFERENCE.find((section) => section.id === "circle")!);
  fireEvent.change(screen.getByRole("textbox", { name: "Search reference" }), { target: { value: "circle" } });
  fireEvent.keyDown(screen.getByRole("separator", { name: "Reference topics width" }), { key: "ArrowRight" });
  expect(workspace.style.getPropertyValue("--saved-topic-width")).toBe("200px");
  expect(screen.getByRole("textbox", { name: "Search reference" })).toHaveValue("circle");
  expect(screen.getByRole("article", { name: "Circle" })).toBeInTheDocument();

  first.unmount();
  const second = render(<PackReference onInsert={() => {}} />);
  const restoredWorkspace = second.container.querySelector<HTMLElement>(".pack-reference__workspace")!;
  expect(restoredWorkspace.style.getPropertyValue("--saved-topic-width")).toBe("200px");
  fireEvent.doubleClick(screen.getByRole("separator", { name: "Reference topics width" }));
  expect(restoredWorkspace.style.getPropertyValue("--saved-topic-width")).toBe("");
});
