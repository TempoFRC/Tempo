# Tempo documentation

Edit the robot guides in [`src/content/docs/`](src/content/docs/) and the
[contributor guides](../docs/contributing/README.md) in `docs/contributing/`
at the repository root. Astro and Starlight publish both at
[docs.tempofrc.com](https://docs.tempofrc.com). The contributor guides appear
under `/contributing/`.

## Run locally

Use Node 24 (`.node-version`). From the repository root:

```bash
cd website
SHARP_IGNORE_GLOBAL_LIBVIPS=1 npm ci
npm run dev
```

The dev server reloads when a page or style changes.

## Edit the docs

In [`src/nav.ts`](src/nav.ts), add each robot guide to the sidebar once.
For a contributor guide, list the file in `contributingPages` and place it in
`contributingSections`. Keep existing URLs and heading anchors.

Use `CodeTabs` for parallel Java, Python and C++ examples. For a walkthrough,
set `pageLayout: guide`, `tableOfContents: false` and explicit `prev` and
`next` links. Use `GuideStep` to pair a step with code or a screenshot.

See the [docs style guide](../docs/contributing/docs-style.md) for writing
and layout, the [example canon](../docs/contributing/docs-canon.md) for
REEFSCAPE poses and the [docs site guide](../docs/contributing/docs-site.md)
for routing and components.

## Check changes

From `website/`:

```bash
npm run check
npx playwright install chromium
npm run test:ui
```

The browser tests run against `dist/`. To use an existing Chromium, set
`TEMPO_DOCS_CHROMIUM_PATH` to the executable and skip the install step.
To try the production site and its search locally, run `npm run preview`
after `npm run check`.

`npm run check` runs the source checks while Astro builds, then checks
`dist/`. Run an individual check with `npm run <script>`.

| Script | Checks |
| --- | --- |
| `check:api` | Names in Java, Python and C++ code fences exist in the binding sources |
| `check:glyphs` | Page prose uses ASCII punctuation |
| `check:cpp-snippets` | C++ examples match the test snippets or listed exceptions in `DocsSnippetsTest.cpp` |
| `test:content` | Navigation and teaching-content rules |
| `check:links` | Internal links and fragments in `dist/` |
| `test:budget` | CSS, script and HTML size per page, fonts and screenshot formats |
| `test:text` | Robot guides in `/llms.txt` and `/llms-full.txt`, with no MDX left |

[Frontend checks](../docs/contributing/testing.md#frontend-checks) covers the
limits of the API name check.

## Deploy

`npm run build` writes the static site to `dist/` for Cloudflare Pages.
The build also generates `/llms.txt` (the index) and `/llms-full.txt`
(the robot guides in one Markdown file). Neither includes the contributor
guides.

## License

[MIT](../LICENSE-MIT) or [Apache 2.0](../LICENSE-APACHE).
Inter's license is in [assets/fonts/inter/OFL.txt](../assets/fonts/inter/OFL.txt).
