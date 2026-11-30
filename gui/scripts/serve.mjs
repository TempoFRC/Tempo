// serve ./dist over plain HTTP, so the web build can be run without a bundler.
//
//   npm run build && npm run serve      # http://localhost:8080
//   PORT=3000 npm run serve
//
// the planner's wasm is started with WebAssembly.instantiateStreaming, which
// refuses any response not typed application/wasm. A server that defaults to
// octet-stream drops it onto a slower fallback path and logs a console
// warning; the type table below serves the right Content-Type.
import { createServer } from "node:http";
import { createReadStream } from "node:fs";
import { stat } from "node:fs/promises";
import { fileURLToPath, pathToFileURL } from "node:url";
import { dirname, join, normalize, extname, sep } from "node:path";

const dist = join(dirname(dirname(fileURLToPath(import.meta.url))), "dist");
const port = Number(process.env.PORT ?? 8080);

const TYPES = {
  ".html": "text/html; charset=utf-8",
  ".js": "text/javascript; charset=utf-8",
  ".mjs": "text/javascript; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".json": "application/json; charset=utf-8",
  ".wasm": "application/wasm",
  ".svg": "image/svg+xml",
  ".png": "image/png",
  ".jpg": "image/jpeg",
  ".jpeg": "image/jpeg",
  ".webp": "image/webp",
  ".ico": "image/x-icon",
  ".woff2": "font/woff2",
  ".toml": "text/plain; charset=utf-8",
};

/** the file under `root` a request path names, or null when the path would
 *  leave `root`. The URL parser resolves dot segments and normalize() collapses
 *  any that survive decoding; the prefix check then requires a separator after
 *  `root`, so a sibling such as `dist-old` is not inside `dist`. */
export function localPath(root, urlPath) {
  const file = normalize(join(root, urlPath === "/" ? "/index.html" : urlPath));
  return file === root || file.startsWith(root + sep) ? file : null;
}

const serve = async (req, res) => {
  const file = localPath(dist, decodeURIComponent(new URL(req.url, "http://localhost").pathname));
  if (file === null) {
    res.writeHead(403).end("forbidden");
    return;
  }
  try {
    const info = await stat(file);
    if (info.isDirectory()) throw new Error("directory");
    res.writeHead(200, {
      "content-type": TYPES[extname(file).toLowerCase()] ?? "application/octet-stream",
      "content-length": info.size,
    });
    createReadStream(file).pipe(res);
  } catch {
    res.writeHead(404, { "content-type": "text/plain; charset=utf-8" }).end("not found");
  }
};

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  createServer(serve)
    .on("error", (err) => {
      if (err.code !== "EADDRINUSE") throw err;
      console.error(`port ${port} is taken; rerun with PORT=<other> npm run serve`);
      process.exit(1);
    })
    .listen(port, () => console.log(`serving dist/ at http://localhost:${port}`));
}
