import { readdirSync, readFileSync } from "node:fs";
import { join } from "node:path";
import { describe, expect, it } from "vitest";
import { ICONS, inlineIcon, type IconName } from ".";

const dir = __dirname;
const files = readdirSync(dir).filter((file) => file.endsWith(".svg"));
const ELEMENTS = new Set(["svg", "path", "circle", "rect", "line", "polyline", "polygon", "ellipse", "g"]);
const ATTRIBUTES = new Set(["xmlns", "viewBox", "fill", "stroke", "stroke-width", "stroke-linecap", "stroke-linejoin",
  "stroke-dasharray", "d", "cx", "cy", "r", "rx", "ry", "x", "y", "width", "height", "x1", "y1", "x2", "y2", "points"]);

describe("icon files", () => {
  it("are each listed once in the index, under their own name and contents", () => {
    expect(Object.keys(ICONS).sort()).toEqual(files.map((file) => file.slice(0, -4)).sort());
    for (const file of files) {
      expect(ICONS[file.slice(0, -4) as IconName]).toBe(inlineIcon(readFileSync(join(dir, file), "utf8")));
    }
  });

  it.each(files)("%s draws on the shared 16px line grid in the text color", (file) => {
    const svg = inlineIcon(readFileSync(join(dir, file), "utf8"));
    expect(svg.startsWith("<svg ")).toBe(true);
    const root = /^<svg\b[^>]*>/.exec(svg)![0];
    expect(root).toContain('viewBox="0 0 16 16"');
    expect(root).toContain('fill="none"');
    expect(root).toContain('stroke="currentColor"');
    expect(root).toContain('stroke-width="1.5"');
    expect(root).toContain('stroke-linecap="round"');
    expect(root).toContain('stroke-linejoin="round"');
    // the Icon wrapper sets the size; a fixed size here would override it.
    expect(root).not.toMatch(/\s(width|height)=/);
    // only plain shapes, with double-quoted attributes from a short list: no
    // styles, links, images, text or scripts, and color only from the text.
    for (const [, name, attributes] of svg.matchAll(/<(\w+)((?:\s[^>]*?)?)\/?>/g)) {
      expect(ELEMENTS.has(name), `<${name}>`).toBe(true);
      const rest = attributes.replace(/\s([\w-:]+)="([^"]*)"/g, (_, key: string, value: string) => {
        expect(ATTRIBUTES.has(key), key).toBe(true);
        if (key === "fill" || key === "stroke") expect(["none", "currentColor"]).toContain(value);
        return "";
      });
      expect(rest.trim(), `leftover in <${name}>`).toBe("");
    }
  });
});
