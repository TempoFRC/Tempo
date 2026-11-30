# Tempo documentation

This is the source of the Tempo docs site at docs.tempofrc.com, built with Astro
and Starlight. The robot-team guides are in `src/content/docs/`. The site also
publishes the contributor guides in [docs/contributing/](../docs/contributing/README.md)
as a second book under `/contributing/`. How the site is put together is in the
[docs site guide](../docs/contributing/docs-site.md).

## Run locally

Use Node 24 (`.node-version`). From the repository root:

```bash
cd website
SHARP_IGNORE_GLOBAL_LIBVIPS=1 npm ci
npm run dev
```

The dev server reloads on content and style changes. To try the production
build and its search, build the site into `dist/` and serve it:

```bash
npm run check
npm run preview
```

## Check changes

From `website/`:

```bash
npm run check
npx playwright install chromium
npm run test:ui
```

`npm run check` runs the source checks while Astro builds and the `dist/` checks
after the build. Each one also runs on its own:

| Script | Checks |
| --- | --- |
| `check:api` | Names in Java, Python and C++ code fences exist in the binding sources |
| `check:glyphs` | Page prose uses ASCII punctuation |
| `check:cpp-snippets` | C++ fences match the snippets that `tests/robot/cpp_docs` compiles and runs |
| `test:content` | Navigation and teaching-content rules |
| `check:links` | Internal links and fragments in `dist/` |
| `test:budget` | CSS, script and HTML size per page, fonts and screenshot formats |
| `test:text` | Every sidebar page in `/llms.txt` and `/llms-full.txt`, with no MDX left |

`test:ui` runs the browser tests in Chromium against `dist/`, and
`TEMPO_DOCS_CHROMIUM_PATH` picks an installed Chromium instead.
[Frontend checks](../docs/contributing/testing.md#frontend-checks) has the rest,
including what the API name check can't catch.

## Edit the docs

Read the [docs style guide](../docs/contributing/docs-style.md) and the
[example canon](../docs/contributing/docs-canon.md) first.

| Path | Contains |
| --- | --- |
| `src/content/docs/` | Guides and reference pages, one MDX file per route |
| `src/nav.ts` | Both books: sections, groups and page order |
| `src/components/` | Starlight overrides and the components pages use |
| `src/styles/custom.css` | Layout, typography and colors |
| `src/assets/` | Screenshots, listed in `src/assets/guides/README.md` |
| `src/pages/` | The Contributing book routes, the search indexes, 404 and the favicon |
| `plugins/` | Rehype transforms and the code-highlighting theme |
| `scripts/` | The checks above |
| `public/` | Files served as is, including the teaching-field download |
| `astro.config.mjs` | Site, Markdown and Starlight configuration |
| `../assets/brand/`, `../assets/fonts/` | The Tempo icon and the Inter fonts |

Add each page to `src/nav.ts` once, and keep existing URLs and heading anchors.
Use `CodeTabs` for the Java, Python and C++ versions of an example.

Walkthrough pages set `pageLayout: guide`, `tableOfContents: false` and explicit
`prev` and `next` links, and use `GuideStep` to pair a step with its code or
screenshot. Reference pages use the default layout.

## Deploy

`npm run build` writes the static site to `dist/`. `src/flatDocs.ts` also
builds `/llms.txt` (each user page and its description) and `/llms-full.txt`
(every user page as one Markdown file) from the same MDX. The site is hosted
on Cloudflare Pages, and the hosting setup isn't in this repository.

## License

[MIT](../LICENSE-MIT) or [Apache 2.0](../LICENSE-APACHE).
Inter's license is in [assets/fonts/inter/OFL.txt](../assets/fonts/inter/OFL.txt).
