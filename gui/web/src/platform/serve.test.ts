import { expect, test } from "vitest";
import { join, sep } from "node:path";
// @ts-expect-error the dev server is a plain module without a declaration file.
import { localPath } from "../../../scripts/serve.mjs";

const dist = join(sep, "srv", "editor", "dist");

test("request paths resolve to files inside dist", () => {
  expect(localPath(dist, "/")).toBe(join(dist, "index.html"));
  expect(localPath(dist, "/assets/app.js")).toBe(join(dist, "assets", "app.js"));
  expect(localPath(dist, "/a/../b.css")).toBe(join(dist, "b.css"));
});

test("paths that leave dist or name a sibling directory are refused", () => {
  expect(localPath(dist, "/../dist-old/index.html")).toBeNull();
  expect(localPath(dist, "/../../etc/passwd")).toBeNull();
  expect(localPath(dist, "/..")).toBeNull();
  expect(localPath(dist, "/../dist")).toBe(dist);
});
