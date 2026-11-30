import { useSettingsStore } from "../features/settings/settingsStore";
import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, describe, expect, it, vi } from "vitest";
import { CalculationHint } from "./CalculationHint";
import { fraction, quantity, symbol } from "./math/expression";

const calculation = {
  title: "Wheel speed",
  lines: ["v = wheel circumference × motor speed / ratio", "v = 0.319 m × 100 rev/s / 6 = 5.32 m/s"],
  note: "No-load speed at nominal voltage.",
};

function renderHint() {
  return render(<CalculationHint label="Wheel speed calculation" calculation={calculation}>5.32 m/s</CalculationHint>);
}

afterEach(() => {
  cleanup();
  vi.useRealTimers();
  vi.restoreAllMocks();
  vi.unstubAllGlobals();
});

describe("CalculationHint", () => {
  it("renders labeled mathematical steps instead of plain-text lines when available", () => {
    render(<CalculationHint label="Acceleration calculation" calculation={{
      title: "Acceleration",
      lines: ["Plain-text fallback"],
      steps: [{ label: "Newton's second law", left: symbol("a"),
        right: [fraction(symbol("F"), symbol("m")), quantity(10, "m/s²")] }],
      note: "Force divided by robot mass.",
    }}>10 m/s²</CalculationHint>);
    fireEvent.mouseEnter(screen.getByRole("button"));
    const popup = screen.getByRole("tooltip");
    expect(popup).toHaveTextContent("Newton's second law");
    expect(popup).toHaveTextContent("Force divided by robot mass.");
    expect(popup).not.toHaveTextContent("Plain-text fallback");
    expect(popup.querySelector("math")?.getAttribute("aria-label"))
      .toBe("Newton's second law: a = (F) / (m) = 10\u00a0(m) / (s^2)");
    expect(popup.querySelector("mfrac")).not.toBeNull();
  });

  it("uses plain-text lines when mathematical steps are empty", () => {
    render(<CalculationHint label="Wheel speed calculation" calculation={{ ...calculation, steps: [] }} />);
    fireEvent.mouseEnter(screen.getByRole("button"));
    for (const line of calculation.lines) expect(screen.getByRole("tooltip")).toHaveTextContent(line);
    expect(screen.queryByRole("math")).not.toBeInTheDocument();
  });

  it("shows the formula, substituted values, and note when hovering a number", () => {
    const { container } = renderHint();
    const trigger = screen.getByRole("button", { name: "Wheel speed calculation" });
    expect(trigger.tagName).toBe("SPAN");
    expect(screen.queryByRole("tooltip")).not.toBeInTheDocument();
    fireEvent.mouseEnter(trigger);
    const popup = screen.getByRole("tooltip");
    expect(popup).toHaveTextContent(calculation.title);
    for (const line of calculation.lines) expect(popup).toHaveTextContent(line);
    expect(popup).toHaveTextContent(calculation.note);
    expect(trigger).toHaveAttribute("aria-describedby", popup.id);
    expect(container.contains(popup)).toBe(false);
  });

  it("keeps the popup open across the hover gap and while its content is hovered", () => {
    vi.useFakeTimers();
    renderHint();
    const trigger = screen.getByRole("button");
    fireEvent.mouseEnter(trigger);
    fireEvent.mouseLeave(trigger);
    act(() => vi.advanceTimersByTime(100));
    const popup = screen.getByRole("tooltip");
    fireEvent.mouseEnter(popup);
    act(() => vi.advanceTimersByTime(500));
    expect(popup).toBeInTheDocument();
    fireEvent.mouseLeave(popup);
    act(() => vi.advanceTimersByTime(200));
    expect(screen.queryByRole("tooltip")).not.toBeInTheDocument();
  });

  it("opens on focus and closes on blur, without closing when a focused trigger loses hover", () => {
    vi.useFakeTimers();
    renderHint();
    const trigger = screen.getByRole("button");
    act(() => trigger.focus());
    expect(screen.getByRole("tooltip")).toBeInTheDocument();
    fireEvent.mouseEnter(trigger);
    fireEvent.mouseLeave(trigger);
    act(() => vi.advanceTimersByTime(200));
    expect(screen.getByRole("tooltip")).toBeInTheDocument();
    act(() => trigger.blur());
    expect(screen.queryByRole("tooltip")).not.toBeInTheDocument();
  });

  it("focuses the trigger on click and reopens a dismissed popup with keyboard activation", () => {
    renderHint();
    const trigger = screen.getByRole("button");
    fireEvent.click(trigger);
    expect(trigger).toHaveFocus();
    expect(screen.getByRole("tooltip")).toBeInTheDocument();
    fireEvent.keyDown(trigger, { key: "Escape" });
    expect(screen.queryByRole("tooltip")).not.toBeInTheDocument();
    expect(trigger).toHaveFocus();
    fireEvent.keyDown(trigger, { key: " " });
    expect(screen.getByRole("tooltip")).toBeInTheDocument();
    fireEvent.keyDown(trigger, { key: "Escape" });
    fireEvent.keyDown(trigger, { key: "Enter" });
    expect(screen.getByRole("tooltip")).toBeInTheDocument();
  });

  it("dismisses hover-only popups with Escape while focus stays on the body", () => {
    renderHint();
    fireEvent.mouseEnter(screen.getByRole("button"));
    expect(document.body).toHaveFocus();
    fireEvent.keyDown(document.body, { key: "Escape" });
    expect(screen.queryByRole("tooltip")).not.toBeInTheDocument();
  });

  it("keeps focus on a calculation inside a label without activating its associated input", () => {
    const inputClick = vi.fn();
    render(<>
      <label htmlFor="speed-input">Speed
        <CalculationHint label="Speed calculation" calculation={calculation}>5.32 m/s</CalculationHint>
      </label>
      <input id="speed-input" defaultValue="5.32" onClick={inputClick} />
    </>);
    const trigger = screen.getByRole("button", { name: "Speed calculation" });
    fireEvent.click(trigger);
    expect(trigger).toHaveFocus();
    expect(inputClick).not.toHaveBeenCalled();
    expect(screen.getByRole("tooltip")).toBeInTheDocument();
  });

  it("preserves nested input editing and existing accessible descriptions", () => {
    const onChange = vi.fn();
    const onKeyDown = vi.fn();
    render(<>
      <div id="units">Meters per second</div>
      <CalculationHint label="Speed calculation" calculation={calculation} focusable={false}>
        <input aria-label="Speed" aria-describedby="units" defaultValue="5.32" onChange={onChange} onKeyDown={onKeyDown} />
      </CalculationHint>
    </>);
    const input = screen.getByRole("textbox", { name: "Speed" });
    expect(screen.queryByRole("button")).not.toBeInTheDocument();
    expect(input.parentElement).not.toHaveAttribute("tabindex");
    act(() => input.focus());
    const popup = screen.getByRole("tooltip");
    expect(input).toHaveAttribute("aria-describedby", `units ${popup.id}`);
    fireEvent.click(input);
    expect(input).toHaveFocus();
    fireEvent.change(input, { target: { value: "4.5" } });
    expect(onChange).toHaveBeenCalledOnce();
    fireEvent.keyDown(input, { key: "Escape" });
    expect(onKeyDown).toHaveBeenCalledOnce();
    expect(onKeyDown.mock.calls[0][0].defaultPrevented).toBe(false);
    expect(screen.queryByRole("tooltip")).not.toBeInTheDocument();
    expect(input).toHaveAttribute("aria-describedby", "units");
    expect(input).toHaveFocus();
  });

  it("scrolls long explanations from the numeric trigger without moving focus", () => {
    renderHint();
    const trigger = screen.getByRole("button");
    act(() => trigger.focus());
    const popup = screen.getByRole("tooltip");
    Object.defineProperty(popup, "clientHeight", { value: 200 });
    Object.defineProperty(popup, "scrollHeight", { value: 1000 });
    fireEvent.keyDown(trigger, { key: "ArrowDown" });
    expect(popup.scrollTop).toBe(40);
    fireEvent.keyDown(trigger, { key: "PageDown" });
    expect(popup.scrollTop).toBe(200);
    fireEvent.keyDown(trigger, { key: "PageUp" });
    expect(popup.scrollTop).toBe(40);
    expect(trigger).toHaveFocus();
  });

  it("scrolls wide equations horizontally from the numeric trigger without moving focus", () => {
    render(<CalculationHint label="Acceleration calculation" calculation={{
      title: "Acceleration", lines: [],
      steps: [{ label: "Drive acceleration", left: symbol("a"), right: [fraction(symbol("F"), symbol("m"))] }],
    }} />);
    const trigger = screen.getByRole("button");
    act(() => trigger.focus());
    const equation = screen.getByRole("tooltip").querySelector<HTMLElement>(".equation__scroll")!;
    Object.defineProperty(equation, "clientWidth", { value: 200 });
    Object.defineProperty(equation, "scrollWidth", { value: 600 });
    fireEvent.keyDown(trigger, { key: "ArrowRight" });
    expect(equation.scrollLeft).toBe(40);
    fireEvent.keyDown(trigger, { key: "ArrowLeft" });
    expect(equation.scrollLeft).toBe(0);
    expect(trigger).toHaveFocus();
    expect(screen.getByRole("tooltip")).toBeInTheDocument();
  });

  it("clamps every viewport edge and repositions on resize and scrolling", () => {
    let anchor = { left: 290, top: 170, width: 20, height: 20 };
    vi.stubGlobal("innerWidth", 320);
    vi.stubGlobal("innerHeight", 240);
    vi.spyOn(HTMLElement.prototype, "getBoundingClientRect").mockImplementation(function (this: HTMLElement) {
      const rect = this.getAttribute("role") === "tooltip"
        ? { left: 0, top: 0, width: 200, height: 120 } : anchor;
      return { ...rect, x: rect.left, y: rect.top, right: rect.left + rect.width,
        bottom: rect.top + rect.height, toJSON: () => rect };
    });
    renderHint();
    fireEvent.mouseEnter(screen.getByRole("button"));
    const popup = screen.getByRole("tooltip");
    expect(popup.style.left).toBe("112px");
    expect(popup.style.top).toBe("44px");
    anchor = { left: -4, top: -10, width: 30, height: 20 };
    fireEvent.scroll(window);
    expect(popup.style.left).toBe("8px");
    expect(popup.style.top).toBe("16px");
    vi.stubGlobal("innerWidth", 180);
    vi.stubGlobal("innerHeight", 100);
    fireEvent.resize(window);
    expect(popup.style.maxWidth).toBe("164px");
    expect(popup.style.maxHeight).toBe("76px");
    expect(popup.style.left).toBe("8px");
    expect(popup.style.top).toBe("8px");
    anchor = { left: 10, top: 250, width: 20, height: 20 };
    fireEvent.scroll(window);
    expect(screen.queryByRole("tooltip")).not.toBeInTheDocument();
  });

  it("dismisses clicks outside the trigger and popup", () => {
    renderHint();
    fireEvent.click(screen.getByRole("button"));
    fireEvent.pointerDown(screen.getByRole("tooltip"));
    expect(screen.getByRole("tooltip")).toBeInTheDocument();
    fireEvent.pointerDown(document.body);
    expect(screen.queryByRole("tooltip")).not.toBeInTheDocument();
  });

  it("shows only the most recently opened calculation while keeping keyboard focus", () => {
    render(<>
      <CalculationHint label="First calculation" calculation={calculation}>5.32 m/s</CalculationHint>
      <CalculationHint label="Second calculation" calculation={{ title: "Acceleration", lines: ["a = F / m"] }}>10 m/s²</CalculationHint>
    </>);
    const first = screen.getByRole("button", { name: "First calculation" });
    const second = screen.getByRole("button", { name: "Second calculation" });
    fireEvent.click(first);
    expect(screen.getByRole("tooltip")).toHaveTextContent("Wheel speed");
    fireEvent.mouseEnter(second);
    expect(screen.getAllByRole("tooltip")).toHaveLength(1);
    expect(screen.getByRole("tooltip")).toHaveTextContent("Acceleration");
    expect(first).toHaveFocus();
    expect(first).not.toHaveAttribute("aria-describedby");
    fireEvent.keyDown(first, { key: "Enter" });
    expect(screen.getAllByRole("tooltip")).toHaveLength(1);
    expect(screen.getByRole("tooltip")).toHaveTextContent("Wheel speed");
  });

  it("preserves input focus and editing when another calculation replaces its popup", () => {
    const onChange = vi.fn();
    render(<>
      <CalculationHint label="Input calculation" calculation={calculation} focusable={false}>
        <input aria-label="Speed" defaultValue="5.32" onChange={onChange} />
      </CalculationHint>
      <CalculationHint label="Other calculation" calculation={{ title: "Acceleration", lines: ["a = F / m"] }}>10 m/s²</CalculationHint>
    </>);
    const input = screen.getByRole("textbox", { name: "Speed" });
    act(() => input.focus());
    fireEvent.mouseEnter(screen.getByRole("button", { name: "Other calculation" }));
    expect(screen.getAllByRole("tooltip")).toHaveLength(1);
    expect(screen.getByRole("tooltip")).toHaveTextContent("Acceleration");
    expect(input).toHaveFocus();
    expect(input).not.toHaveAttribute("aria-describedby");
    fireEvent.change(input, { target: { value: "4.5" } });
    expect(onChange).toHaveBeenCalledOnce();
  });

  it("preserves the scroll offset through viewport and observer measurements", () => {
    let observeSize: (() => void) | undefined;
    vi.stubGlobal("ResizeObserver", class {
      constructor(callback: () => void) { observeSize = callback; }
      observe() {}
      disconnect() {}
    });
    vi.stubGlobal("innerHeight", 300);
    const measure = vi.spyOn(HTMLElement.prototype, "getBoundingClientRect")
      .mockImplementation(function (this: HTMLElement) {
        const isPopup = this.getAttribute("role") === "tooltip";
        if (isPopup && this.style.maxHeight === "284px") this.scrollTop = 0;
        const rect = isPopup
          ? { left: 0, top: 0, width: 200, height: Math.min(500, parseFloat(this.style.maxHeight)) }
          : { left: 10, top: 100, width: 20, height: 20 };
        return { ...rect, x: rect.left, y: rect.top, right: rect.left + rect.width,
          bottom: rect.top + rect.height, toJSON: () => rect };
      });
    renderHint();
    fireEvent.click(screen.getByRole("button"));
    const popup = screen.getByRole("tooltip");
    popup.scrollTop = 200;
    const measurementCount = measure.mock.calls.length;
    fireEvent.scroll(popup);
    fireEvent.scroll(popup.firstElementChild!);
    expect(measure).toHaveBeenCalledTimes(measurementCount);
    expect(popup.scrollTop).toBe(200);
    fireEvent.resize(window);
    expect(popup.scrollTop).toBe(200);
    fireEvent.scroll(window);
    expect(popup.scrollTop).toBe(200);
    act(() => observeSize?.());
    expect(popup.scrollTop).toBe(200);
  });

  it("cleans up pending timers, global listeners, and size observers on unmount", () => {
    vi.useFakeTimers();
    const disconnect = vi.fn();
    const observe = vi.fn();
    vi.stubGlobal("ResizeObserver", class { observe = observe; disconnect = disconnect; });
    const documentAdd = vi.spyOn(document, "addEventListener");
    const documentRemove = vi.spyOn(document, "removeEventListener");
    const windowAdd = vi.spyOn(window, "addEventListener");
    const windowRemove = vi.spyOn(window, "removeEventListener");
    const { unmount } = renderHint();
    const trigger = screen.getByRole("button");
    fireEvent.mouseEnter(trigger);
    fireEvent.mouseLeave(trigger);
    expect(vi.getTimerCount()).toBe(1);
    expect(observe).toHaveBeenCalledTimes(2);
    unmount();
    expect(vi.getTimerCount()).toBe(0);
    expect(disconnect).toHaveBeenCalledOnce();
    for (const event of ["keydown", "pointerdown", "tempo:calculation-hint-open"]) {
      const registration = documentAdd.mock.calls.find(([name]) => name === event)!;
      expect(documentRemove).toHaveBeenCalledWith(...registration);
    }
    for (const event of ["resize", "scroll"]) {
      const registration = windowAdd.mock.calls.find(([name]) => name === event)!;
      expect(windowRemove).toHaveBeenCalledWith(...registration);
    }
    expect(screen.queryByRole("tooltip")).not.toBeInTheDocument();
  });
});

beforeEach(() => useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" }));
