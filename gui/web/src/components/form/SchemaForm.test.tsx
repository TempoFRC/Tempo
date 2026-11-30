import { describe, it, expect, beforeEach } from "vitest";
import { act, render, screen, fireEvent } from "@testing-library/react";
import { defaultSchema, registerDefaultSchema } from "./layoutStore";
import { unplacedKeys, placedKeys, type PageSchema } from "./Schema";
import { allowedControls, buildRegistry, controlsFor, type Binding } from "./registry";
import { SchemaForm } from "./SchemaForm";
import { DRIVETRAIN_DEFAULT, DRIVETRAIN_PAGE, drivetrainRegistry, CHASSIS_BINDINGS, DRIVE_MODEL_PAGE, DRIVE_MODEL_BINDINGS, PATH_LIMITS_PAGE, PATH_LIMITS_BINDINGS } from "../../features/robot/form/drivetrain";
import { BUMPER_PAGE } from "../../features/robot/form/bumpers";
import { MECANUM_PAGE, SWERVE_PAGE, TANK_PAGE, MECANUM_BINDINGS, SWERVE_BINDINGS, TANK_BINDINGS } from "../../features/robot/form/powertrain";
import { CODE_PAGE } from "../../features/robot/form/code";
import { MANAGER_PAGE } from "../../features/settings/managerPage";
import { RobotConfig } from "../../features/robot/RobotConfig";
import { DEFAULT_ROBOT, useRobotStore } from "../../features/robot/robotStore";
import { useSettingsStore } from "../../features/settings/settingsStore";
import { SettingsModal } from "../../features/settings/SettingsModal";
import { HomeScreen } from "../../features/home/HomeScreen";

beforeEach(() => {
  globalThis.localStorage?.clear();
  sessionStorage.clear();
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useSettingsStore.setState({ autoPathLimits: true, massUnit: "kg" });
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
});

describe("unplaced fields", () => {
  it("reports a registry key the schema does not place", () => {
    const keys = CHASSIS_BINDINGS.map((b) => b.key);
    expect(unplacedKeys(DRIVETRAIN_DEFAULT, keys)).toEqual([]);
    expect(unplacedKeys(DRIVETRAIN_DEFAULT, [...keys, "newSetting"])).toEqual(["newSetting"]);
  });

  it("renders a bound field omitted from the code-authored schema", () => {
    interface Ctx { v: Record<string, string> }
    const registry = buildRegistry<Ctx>([
      { key: "placed", label: "Placed", type: "text", read: (c) => c.v.placed, write: (c, x) => { c.v.placed = x; } },
      { key: "brandNew", label: "Brand new", type: "text", read: (c) => c.v.brandNew, write: (c, x) => { c.v.brandNew = x; } },
    ]);
    const stale: PageSchema = {
      version: 1, page: "test.page", columns: 12,
      sections: [{ id: "s", title: "S", collapsed: false, items: [
        { kind: "field", id: "i", key: "placed", span: 12, visible: true },
      ] }],
    };
    registerDefaultSchema(stale);
    render(<SchemaForm page="test.page" ctx={{ v: { placed: "a", brandNew: "b" } }} registry={registry} unit="in" />);
    expect(screen.getByRole("region", { name: "Additional settings" })).toBeTruthy();
    expect(screen.getByLabelText("Brand new")).toBeTruthy();
  });
});

describe("section visibility", () => {
  it("can keep all sections open without changing the default collapse behavior", () => {
    const registry = buildRegistry([
      { key: "first", label: "First value", type: "text" as const, read: () => "one", write: () => {} },
      { key: "second", label: "Second value", type: "text" as const, read: () => "two", write: () => {} },
    ]);
    registerDefaultSchema({ version: 1, page: "test.section-visibility", columns: 12, sections: [
      { id: "first", title: "First section", collapsed: true, items: [{ kind: "field", id: "first", key: "first", span: 12, visible: true }] },
      { id: "second", title: "Second section", collapsed: false, items: [{ kind: "field", id: "second", key: "second", span: 12, visible: true }] },
    ] });
    const { rerender } = render(<SchemaForm page="test.section-visibility" ctx={{}} registry={registry} unit="m" collapsible={false} />);
    expect(screen.getByLabelText("First value")).toBeVisible();
    expect(screen.getByLabelText("Second value")).toBeVisible();
    expect(screen.queryByRole("button", { name: /Expand|Collapse/ })).toBeNull();
    rerender(<SchemaForm page="test.section-visibility" ctx={{}} registry={registry} unit="m" />);
    expect(screen.queryByLabelText("First value")).toBeNull();
    expect(screen.getByLabelText("Second value")).toBeVisible();
    fireEvent.click(screen.getByRole("button", { name: "Expand First section" }));
    expect(screen.getByLabelText("First value")).toBeVisible();
  });
});

describe("control types", () => {
  it("only offers controls the value can actually be", () => {
    expect(allowedControls("bool")).toEqual(["toggle", "segmented"]);
    expect(allowedControls("length")).toEqual(["length"]);
    expect(allowedControls("number")).toEqual(["number"]);
    expect(allowedControls("enum")).toEqual(["select", "segmented"]);
    // A length is never offerable as a toggle or a select.
    expect(allowedControls("length")).not.toContain("toggle");
    expect(allowedControls("enum")).not.toContain("number");
  });

  it("reports no controls for a key the registry does not know", () => {
    expect(controlsFor(drivetrainRegistry, "nope")).toEqual([]);
  });

  it("ignores a control the value cannot hold", () => {
    interface Ctx { v: string }
    const registry = buildRegistry<Ctx>([
      { key: "len", label: "Len", type: "length", read: (c) => c.v, write: () => {} } as Binding<Ctx>,
    ]);
    registerDefaultSchema({
      version: 1, page: "test.control-fallback", columns: 12,
      sections: [{ id: "s", title: "S", collapsed: false, items: [
        // "toggle" is not legitimate for a length; the renderer must not obey it.
        { kind: "field", id: "i", key: "len", control: "toggle", span: 12, visible: true },
      ] }],
    });
    render(<SchemaForm page="test.control-fallback" ctx={{ v: "26 in" }} registry={registry} unit="in" />);
    expect((screen.getByLabelText("Len") as HTMLInputElement).type).toBe("text");
  });
});

describe("the default drivetrain schema", () => {
  it("places every bound field exactly once", () => {
    const placed = placedKeys(DRIVETRAIN_DEFAULT);
    expect([...placed].sort()).toEqual(CHASSIS_BINDINGS.map((b) => b.key).sort());
    expect(new Set(placed).size).toBe(placed.length);
  });

  it("groups chassis, drive calibration and path defaults without stranded fields", () => {
    render(<RobotConfig />);
    for (const heading of ["Drivetrain type", "Frame & mass"])
      expect(screen.getByText(heading)).toBeTruthy();
    for (const label of ["Length", "Width", "Mass"]) expect(screen.getByLabelText(label)).toBeInTheDocument();
    expect(screen.queryByRole("region", { name: "Additional settings" })).toBeNull();
    expect(screen.getByRole("heading", { name: "Tread & COF" })).toBeInTheDocument();
    expect(screen.getByRole("heading", { name: "Current & speed" })).toBeInTheDocument();
    for (const label of ["Measured speed at 12 V", "Wheel tread", "Wheel COF", "Stator limit"]) expect(screen.getByLabelText(label)).toBeInTheDocument();
    expect(screen.queryByRole("region", { name: "Additional settings" })).toBeNull();
    for (const label of ["default max velocity", "default max acceleration", "default max centripetal"])
      expect(screen.getByLabelText(label)).toBeInTheDocument();
    expect(screen.queryByLabelText("Maximum velocity")).toBeNull();
    expect(screen.getByTitle(/Select Custom to enter a value/)).toBeTruthy();
    // nothing is stranded: the default layout places everything the page binds.
    expect(screen.queryByRole("region", { name: "Additional settings" })).toBeNull();
  });

  it("hides track width on swerve", () => {
    render(<RobotConfig />);
    const type = screen.getByLabelText("Drivetrain type");
    fireEvent.click(screen.getByText("Swerve"));
    expect(type).toBeTruthy();
    expect(screen.queryByLabelText("Track width")).toBeNull();
    fireEvent.click(screen.getByText("Differential"));
    expect(screen.getByLabelText("Track width")).toBeTruthy();
  });
});

describe("static item presentation", () => {
  it("shows conversion hints on request while retaining unit captions and accessible fields", () => {
    const page = "test.conversion-hints";
    registerDefaultSchema({
      version: 1, page, columns: 12,
      sections: [{ id: "s", title: "Physical values", collapsed: false, items: [
        { kind: "field", id: "length", key: "length", span: 12, visible: true },
        { kind: "field", id: "current", key: "current", span: 12, visible: true },
      ] }],
    });
    const ctx = { length: "26 in", current: "80", mass: "54 kg" };
    const registry = buildRegistry<typeof ctx>([
      { key: "length", label: "Length", type: "length", hint: "Frame length before bumpers.", read: (value) => value.length, write: () => {}, si: () => "= 0.66 m" },
      { key: "current", label: "Current", type: "text", hint: "Current per drive motor.", read: (value) => value.current, write: () => {}, si: () => "A per motor" },
      { key: "mass", label: "Mass", type: "text", unit: "kg", read: (value) => value.mass, write: () => {}, si: () => "= 54.000 kg" },
    ]);
    const { rerender } = render(<SchemaForm page={page} ctx={ctx} registry={registry} unit="in" />);
    expect(screen.getByText("= 0.66 m")).toBeVisible();
    expect(screen.getByText("kg · = 54.000 kg")).toBeVisible();
    expect(screen.queryByRole("button", { name: "Length units" })).toBeNull();
    rerender(<SchemaForm page={page} ctx={ctx} registry={registry} unit="in" conversionHints />);
    expect(screen.queryByText("= 0.66 m")).toBeNull();
    expect(screen.queryByText("= 54.000 kg")).toBeNull();
    const lengthHint = screen.getByRole("button", { name: "Length units" });
    expect(lengthHint).toHaveAttribute("tabindex", "0");
    expect(lengthHint).not.toHaveAttribute("title");
    act(() => lengthHint.focus());
    expect(lengthHint).toHaveFocus();
    const lengthTooltip = screen.getByRole("tooltip");
    expect(lengthTooltip).toBeVisible();
    expect(lengthTooltip).toHaveTextContent("Frame length before bumpers.");
    const lengthMathName = "Length conversion: l_m = 0.66\u00a0m×(0.025\u00a0m) / (0.025\u00a0m) = 0.66\u00a0m";
    const lengthMath = lengthTooltip.querySelector("math")!;
    expect(lengthMath.getAttribute("role")).toBe("math");
    expect(lengthMath.getAttribute("aria-label")).toBe(lengthMathName);
    expect(lengthMath.querySelector("mfrac")).not.toBeNull();
    expect(lengthMath.querySelector("msub")).not.toBeNull();
    expect(lengthMath.querySelectorAll("mtr")).toHaveLength(2);
    expect(lengthTooltip).not.toHaveTextContent("= 0.66 m");
    expect(lengthHint).toHaveAttribute("aria-describedby", lengthTooltip.id);
    fireEvent.keyDown(lengthHint, { key: "Escape" });
    expect(screen.queryByRole("tooltip")).toBeNull();
    expect(lengthHint).toHaveFocus();
    fireEvent.keyDown(lengthHint, { key: "Enter" });
    expect(screen.getByRole("tooltip").querySelector("math")?.getAttribute("aria-label")).toBe(lengthMathName);
    fireEvent.keyDown(lengthHint, { key: "Escape" });
    fireEvent.keyDown(lengthHint, { key: " " });
    expect(screen.getByRole("tooltip").querySelector("math")?.getAttribute("aria-label")).toBe(lengthMathName);
    fireEvent.keyDown(lengthHint, { key: "Escape" });
    fireEvent.click(lengthHint);
    expect(screen.getByRole("tooltip").querySelector("math")?.getAttribute("aria-label")).toBe(lengthMathName);
    act(() => screen.getByLabelText("Length").focus());
    expect(screen.queryByRole("tooltip")).toBeNull();
    const massHint = screen.getByRole("button", { name: "Mass units" });
    act(() => massHint.focus());
    fireEvent.click(massHint);
    const massMath = screen.getByRole("tooltip").querySelector("math")!;
    expect(massMath.getAttribute("role")).toBe("math");
    expect(massMath.getAttribute("aria-label")).toBe("Mass conversion: m_kg = 54\u00a0kg×(1\u00a0kg) / (1\u00a0kg) = 54\u00a0kg");
    expect(massMath.querySelector("mfrac")).not.toBeNull();
    expect(screen.getByRole("tooltip")).not.toHaveTextContent("= 54.000 kg");
    expect(massHint).toHaveAttribute("aria-describedby", screen.getByRole("tooltip").id);
    fireEvent.keyDown(massHint, { key: "Escape" });
    expect(screen.queryByRole("tooltip")).toBeNull();
    fireEvent.mouseEnter(lengthHint);
    expect(screen.getByRole("tooltip").querySelector("math")?.getAttribute("aria-label")).toBe(lengthMathName);
    expect(screen.getByLabelText("Length")).toHaveValue("26");
    expect(screen.getByLabelText("Mass")).toHaveValue("54");
    expect(screen.getByText("A per motor")).toBeVisible();
    expect(screen.getByRole("note", { name: "Current per drive motor." })).toBeVisible();
    rerender(<SchemaForm page={page} ctx={{ ...ctx, length: "invalid" }} registry={registry} unit="in" conversionHints />);
    expect(screen.getByRole("tooltip")).toHaveTextContent("No conversion is available for this input.");
    expect(screen.getByRole("tooltip")).not.toHaveTextContent("= 0.66 m");
    expect(screen.getByRole("tooltip").querySelector("math")).toBeNull();
  });

  it("scales the size tokens off whatever the theme currently says they are", () => {
    document.documentElement.style.setProperty("--fs-base", "20px");
    const schema: PageSchema = {
      version: 1, page: "styled", columns: 12,
      sections: [{ id: "s", title: "S", collapsed: false, items: [
        { kind: "note", id: "n", tone: "body", text: "Sized", span: 6, visible: true, style: { scale: 2 } },
      ] }],
    };
    registerDefaultSchema(schema);
    const { container } = render(
      <SchemaForm page="styled" ctx={{}} registry={buildRegistry([])} unit="m" />,
    );
    const wrapper = container.querySelector('[style*="--fs-base"]') as HTMLElement;
    // the theme sets 20px, so a 2x scale must resolve to 40px.
    expect(wrapper.style.getPropertyValue("--fs-base")).toBe("40.00px");
    document.documentElement.style.removeProperty("--fs-base");
  });
});

describe("Robot Configuration default schemas", () => {
  // powertrain has separate swerve and tank schemas.
  const PAGES = [DRIVETRAIN_PAGE, DRIVE_MODEL_PAGE, PATH_LIMITS_PAGE, SWERVE_PAGE, TANK_PAGE, BUMPER_PAGE, CODE_PAGE];

  it("registers a default schema for each one", () => {
    for (const page of PAGES) {
      expect(defaultSchema(page), `${page} has no default schema`).not.toBeNull();
    }
  });

  it("gives every page at least one section with something in it", () => {
    for (const page of PAGES) {
      const schema = defaultSchema(page)!;
      expect(schema.sections.length, `${page} has no sections`).toBeGreaterThan(0);
      const items = schema.sections.flatMap((s) => s.items);
      expect(items.length, `${page} has no items`).toBeGreaterThan(0);
      // item IDs identify React children within each section.
      expect(new Set(items.map((i) => i.id)).size).toBe(items.length);
    }
  });

  it("places every field key its registry knows, so nothing lands in 'not placed' by default", () => {
    for (const [page, bindings] of [
      [DRIVETRAIN_PAGE, CHASSIS_BINDINGS],
      [DRIVE_MODEL_PAGE, DRIVE_MODEL_BINDINGS],
      [PATH_LIMITS_PAGE, PATH_LIMITS_BINDINGS],
      [SWERVE_PAGE, SWERVE_BINDINGS],
      [MECANUM_PAGE, MECANUM_BINDINGS],
      [TANK_PAGE, TANK_BINDINGS],
    ] as const) {
      const schema = defaultSchema(page)!;
      expect(unplacedKeys(schema, bindings.map((b) => b.key)), `${page} leaves a field unplaced`).toEqual([]);
    }
  });

  it("names a field key that actually exists in its registry", () => {
    const known = new Set(CHASSIS_BINDINGS.map((b) => b.key));
    const fields = defaultSchema(DRIVETRAIN_PAGE)!.sections
      .flatMap((s) => s.items).filter((i) => i.kind === "field");
    for (const f of fields) expect(known.has(f.key), `unknown key ${f.key}`).toBe(true);
  });
});

describe("the app's own screens default schemas", () => {
  const PAGES = [MANAGER_PAGE];

  it("registers a default schema for each one", () => {
    for (const page of PAGES) {
      expect(defaultSchema(page), `${page} has no default schema`).not.toBeNull();
    }
  });

  it("gives every page at least one section with something in it", () => {
    for (const page of PAGES) {
      const schema = defaultSchema(page)!;
      expect(schema.sections.length, `${page} has no sections`).toBeGreaterThan(0);
      const items = schema.sections.flatMap((s) => s.items);
      expect(items.length, `${page} has no items`).toBeGreaterThan(0);
      // item IDs identify React children within each section.
      expect(new Set(items.map((i) => i.id)).size).toBe(items.length);
    }
  });

  it("carries no field bindings for the manager sheet's custom panes", () => {
    for (const page of [MANAGER_PAGE]) {
      const items = defaultSchema(page)!.sections.flatMap((s) => s.items);
      expect(items.every((i) => i.kind !== "field"), `${page} binds a field`).toBe(true);
      expect(items.some((i) => i.kind === "custom"), `${page} places no pane`).toBe(true);
    }
  });

});

describe("section visibility", () => {
  it("keeps a single-section page visible even with a collapsed flag", () => {
    const page = "single-probe";
    const schema: PageSchema = {
      version: 1, page, columns: 12,
      sections: [{ id: "only", title: "Home", collapsed: true, items: [
        { kind: "note", id: "n", tone: "body", text: "the whole page", span: 12, visible: true },
      ] }],
    };
    registerDefaultSchema(schema);
    render(<SchemaForm page={page} ctx={{}} registry={buildRegistry([])} unit="m" />);
    expect(screen.getByText("the whole page")).toBeInTheDocument();
    expect(screen.queryByLabelText("Expand Home")).toBeNull();
    expect(screen.queryByLabelText("Collapse Home")).toBeNull();
  });
});

describe("form interactions", () => {
  const page = "collapse-probe";
  const schema: PageSchema = {
    version: 1, page, columns: 12,
    sections: [
      { id: "s", title: "Motion", collapsed: false, items: [
        { kind: "note", id: "n", tone: "body", text: "inside the section", span: 12, visible: true },
      ] },
      // A second section, so folding the first leaves something on the page.
      { id: "t", title: "Transition", collapsed: false, items: [
        { kind: "note", id: "m", tone: "body", text: "the other section", span: 12, visible: true },
      ] },
    ],
  };

  it("collapses sections without mutating the registered schema or persisted layouts", () => {
    registerDefaultSchema(schema);
    render(<SchemaForm page={page} ctx={{}} registry={buildRegistry([])} unit="m" />);
    expect(screen.getByText("inside the section")).toBeInTheDocument();
    fireEvent.click(screen.getByLabelText("Collapse Motion"));
    expect(screen.queryByText("inside the section")).toBeNull();
    expect(defaultSchema(page)?.sections[0].collapsed).toBe(false);
    expect(localStorage.getItem("tempo.layout.v1")).toBeNull();
    fireEvent.click(screen.getByLabelText("Expand Motion"));
    expect(screen.getByText("inside the section")).toBeInTheDocument();
  });

  it("marks invalid field values and clears the marker when valid", () => {
    const bindings = [{
      key: "name", label: "State name", type: "text" as const,
      read: (c: { name: string }) => c.name,
      write: () => {},
      invalid: (c: { name: string }) => c.name.trim() === "",
    }];
    const named: PageSchema = {
      version: 1, page: "invalid-probe", columns: 12,
      sections: [{ id: "s", title: "S", collapsed: false, items: [
        { kind: "field", id: "f", key: "name", span: 12, visible: true },
      ] }],
    };
    registerDefaultSchema(named);

    const { rerender } = render(
      <SchemaForm page="invalid-probe" ctx={{ name: "" }} registry={buildRegistry(bindings)} unit="m" />,
    );
    expect(screen.getByLabelText("State name")).toHaveAttribute("aria-invalid", "true");

    rerender(<SchemaForm page="invalid-probe" ctx={{ name: "Collect" }} registry={buildRegistry(bindings)} unit="m" />);
    expect(screen.getByLabelText("State name")).not.toHaveAttribute("aria-invalid");
  });
});

describe("fixed page structure", () => {
  it("ignores saved layout overrides without deleting them", () => {
    const saved = JSON.stringify({
      version: 1,
      overrides: {
        [DRIVETRAIN_PAGE]: {
          ...DRIVETRAIN_DEFAULT,
          sections: [{ id: "hidden", title: "Saved override", collapsed: false, items: [] }],
        },
      },
    });
    localStorage.setItem("tempo.layout.v1", saved);
    render(<RobotConfig />);
    expect(screen.getByLabelText("Mass")).toBeInTheDocument();
    expect(screen.queryByText("Saved override")).toBeNull();
    expect(defaultSchema(DRIVETRAIN_PAGE)).toBe(DRIVETRAIN_DEFAULT);
    expect(localStorage.getItem("tempo.layout.v1")).toBe(saved);
  });

  it("provides no layout editing controls on home or settings", () => {
    const home = render(<HomeScreen />);
    expect(screen.queryByText("Edit layout")).toBeNull();
    expect(home.container.querySelector("[draggable='true']")).toBeNull();
    home.unmount();

    const settings = render(<SettingsModal onClose={() => {}} />);
    expect(screen.getByLabelText("Team number")).toBeInTheDocument();
    expect(screen.queryByText("Edit layout")).toBeNull();
    expect(screen.queryByRole("button", { name: "Hide Team number" })).toBeNull();
    expect(settings.container.querySelector(".layout-edit-wrap")).toBeNull();
  });

  it("keeps normal value editing connected to its binding", () => {
    const page = "test.value-write";
    registerDefaultSchema({
      version: 1, page, columns: 12,
      sections: [{ id: "s", title: "Values", collapsed: false, items: [
        { kind: "field", id: "f", key: "name", span: 12, visible: true },
      ] }],
    });
    const ctx = { name: "Collect" };
    const registry = buildRegistry<typeof ctx>([{
      key: "name", label: "State name", type: "text",
      read: (value) => value.name,
      write: (value, name) => { value.name = name; },
    }]);
    render(<SchemaForm page={page} ctx={ctx} registry={registry} unit="m" />);
    fireEvent.change(screen.getByLabelText("State name"), { target: { value: "Deliver" } });
    expect(ctx.name).toBe("Deliver");
  });

  it("returns no schema for an unknown page", () => {
    expect(defaultSchema("test.unknown")).toBeNull();
  });
});
