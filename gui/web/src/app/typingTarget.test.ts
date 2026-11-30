import { afterEach, expect, test } from "vitest";
import { isTyping } from "./typingTarget";

afterEach(() => { document.body.innerHTML = ""; });

const make = (html: string, selector: string) => {
  document.body.innerHTML = html;
  return document.querySelector<HTMLElement>(selector);
};

test("text fields, text areas, native selects and editable text take the keys", () => {
  expect(isTyping(make('<input type="text">', "input"))).toBe(true);
  expect(isTyping(make('<input type="number">', "input"))).toBe(true);
  expect(isTyping(make("<textarea></textarea>", "textarea"))).toBe(true);
  expect(isTyping(make("<select><option>a</option></select>", "select"))).toBe(true);
  const editable = make("<div></div>", "div")!;
  Object.defineProperty(editable, "isContentEditable", { value: true });
  expect(isTyping(editable)).toBe(true);
});

test("inputs that take no typed text leave the keys to the page", () => {
  for (const type of ["button", "checkbox", "radio", "range", "submit"]) {
    expect(isTyping(make(`<input type="${type}">`, "input"))).toBe(false);
  }
});

test("a combobox takes the keys only while its menu is open", () => {
  const closed = make('<button role="combobox" aria-expanded="false"><span>Stop</span></button>', "span");
  expect(isTyping(closed)).toBe(false);
  const open = make('<button role="combobox" aria-expanded="true"><span>Stop</span></button>', "span");
  expect(isTyping(open)).toBe(true);
});

test("a button, the page and a target that is not an element are not typing", () => {
  expect(isTyping(make("<button>Add</button>", "button"))).toBe(false);
  expect(isTyping(document.body)).toBe(false);
  expect(isTyping(null)).toBe(false);
  expect(isTyping(window as unknown as HTMLElement)).toBe(false);
});
