# The docs site

One Astro build in `website/` publishes both books at `docs.tempofrc.com`.
Edit [user pages](#adding-a-user-page) in `website/src/content/docs/` and
[contributor guides](#adding-a-contributor-guide) in `docs/contributing/`.
See the [style guide](docs-style.md) for writing and layout.

## Stack and layout

Astro 5 and Starlight 0.30 handle routing, the content schema and the page
shell. See `website/package.json` for dependencies and the `components`
map in `website/astro.config.mjs` for Starlight overrides. The site uses
[its own search index](#search) and Shiki at build time. Pagefind and
Expressive Code are off (`pagefind: false`, `expressiveCode: false`).

Use Node 24 (`website/.node-version`). From `website/`:

```sh
SHARP_IGNORE_GLOBAL_LIBVIPS=1 npm ci
npm run dev        # development server with reload
npm run check      # the full source and build gate
npm run test:ui    # browser tests against dist/
```

| Path | Contains |
| --- | --- |
| `website/src/content/docs/` | User pages, MDX, one file per route |
| `docs/contributing/` | Contributor guides, plain Markdown, read in place |
| `website/src/nav.ts` | Both books: chapters, groups, page order, numbering |
| `website/src/components/` | Starlight overrides and the MDX components pages use |
| `website/src/pages/` | Routes outside the docs collection: the Contributing book, the two search indexes, 404, favicon |
| `website/src/scripts/docs.ts` | The one deferred script every page loads |
| `website/src/scripts/search.ts` | The search palette, loaded on first open |
| `website/src/styles/custom.css` | All layout, typography and color |
| `website/plugins/` | Rehype transforms and the Shiki theme |
| `website/scripts/` | Gates: API names, glyphs, C++ snippets, links, content, budgets, browser tests |
| `website/public/` | Files served as is: `_headers`, `robots.txt`, teaching-field downloads |

## Content collections

`website/src/content.config.ts` defines two collections. `docs` is
Starlight's loader over `website/src/content/docs/`, with three extra
frontmatter fields: `pageLayout` (`article`, `guide` or `overview`),
`compatibility` (badges under the title, split on sentence ends by
`PageTitle.astro`) and `langFilter` (`false` shows every language's
single-language blocks on that page). `contributing` is a glob loader over
`../docs/contributing/*.md`, with the file name as the entry id and an empty
schema, so the guides carry no frontmatter.

The Contributing route, `website/src/pages/contributing/[...slug].astro`,
publishes only the files `contributingPages` lists in `nav.ts`. It takes the page
title from the file's first `# ` line and passes the H2 and H3 headings to the
right rail. A file listed in `nav.ts` but missing from disk fails the build
with a message naming the file. `website/scripts/content.test.mjs` fails when a
tracked `docs/contributing/*.md` file has no entry, or an entry names an
untracked file.

## The two books

`website/src/nav.ts` defines both books. Edit `sections` for user pages
and `contributingSections` for contributor guides. Each `DocSection`
chapter holds pages and groups of pages. `numberBook` numbers pages within
a chapter (`2.3`). Group labels don't restart the count. A chapter marked
`single` gets one numbered row.

`frontPages` lists unnumbered pages after Introduction and before the
first user chapter. This order also sets the previous and next links and
the text exports. `bookFor(path)` returns the chapters, numbered pages and
home page for a path.

| | User docs | Contributing book |
| --- | --- | --- |
| Routes | `/` and the slugs in `nav.ts` | `/contributing/` and `/contributing/<slug>/` |
| Source | MDX in `website/src/content/docs/` | Markdown in `docs/contributing/` |
| Chapters | `sections` | `contributingSections` |
| Home row | Introduction (`/`) | Contributing home (`docs/contributing/README.md`) |
| Header wordmark | "Tempo", gold mark, "Docs" | "Tempo", red mark, "Contributing" |
| Header right | Language, WPILib year, GitHub | User docs link, GitHub |
| Last sidebar row | Tempo Contributing | Back to the user docs |
| Search index | `/search-index.json` | `/contributing/search-index.json` |
| Accent | `--accent` gold | `--contrib` red, set by `.shell-contrib` |

`inContributing(path)` selects the book. On contributor pages
`PageFrame.astro` adds `shell-contrib`, which overrides `--accent`,
`--accent-hi` and `--tempo-icon-accent` in `custom.css`. `TempoIcon.astro`
uses the three bars from `assets/brand/tempoIcon.svg` without the background
tile. Its fill, `var(--tempo-icon-accent, #ffc544)`, lets the sidebar
show a red mark on the link to the Contributing book.

A contributor guide's slug is its file name in lowercase kebab case
(`contributingSlug`), so `simValidation.md` -> `/contributing/sim-validation/` and
`README.md` -> `/contributing/`. Renaming a file moves its URL, so add a
redirect in `astro.config.mjs` when that happens. Every guide also answers at
its `/internals/<slug>/` address through redirects generated from
`contributingPages` in the same file.

### Adding a contributor guide

1. Create `docs/contributing/<name>.md` starting with a `# Title` line.
2. Add `{ file: '<name>', label: '<sidebar label>' }` to `contributingPages` in
   `website/src/nav.ts`.
3. Add `'<name>'` to a chapter in `contributingSections`, at the place it should
   be read. A `['Group label', [...]]` entry makes a labeled group.
4. `git add` the file, because the content test only sees tracked files.
5. Run `npm run check`.

Link to a guide by file name, for example
`[FFI contract](ffi-contract.md#known-hazards)`. For a user page, link to
its `.mdx` file rather than a directory. `website/plugins/rehypeInternals.mjs`
maps listed guides and user pages to site routes and keeps their fragments.
Other relative links become plain text. The plugin also drops the H1 because
`PageTitle.astro` renders it with its book number.

### Adding a user page

1. Create the MDX file in `website/src/content/docs/`. Its path sets its URL.
2. Add one entry to `sections` or `frontPages` in `website/src/nav.ts`.
   Changing the label or the order doesn't require moving the file.
3. If a URL must change, add the old path to `redirects` in
   `website/astro.config.mjs`. Point straight to the final page and
   preserve heading anchors. The build writes `dist/_redirects` for
   Cloudflare Pages (301s that keep the fragment) and fallback HTML for Astro.
4. Run `npm run check` from `website/`. The content test checks for missing
   pages and duplicate or missing navigation entries.

## Rendering pipeline

Markdown and MDX pass through two rehype plugins and a Shiki transformer, all
configured in `astro.config.mjs`:

| Step | File | Effect |
| --- | --- | --- |
| `rehypeDocs` | `website/plugins/rehypeDocs.mjs` | Splits a step number out of `## 1. Title` and `## 2b. Title` headings, ends every H2, H3 and H4 with a section link (`.h-anchor`), wraps tables in a scrolling frame, marks `Language` table rows with `data-lang-only`, and records headings inside `langs` components as `langHeadings` |
| `rehypeInternals` | `website/plugins/rehypeInternals.mjs` | Contributor guides only: drops the H1 and rewrites relative links |
| Shiki | `website/plugins/codeBlocks.mjs` | `tempoTheme` colors tokens at build time and `codeFrame` wraps each block in the frame with its language label and Copy button |

Pages ship no highlighter and no web font, and text uses the system UI and
monospace stacks declared at the top of `custom.css`.

## Page shell and scripts

`PageFrame.astro` renders a fixed 46px header, the fixed sidebar and the
article column, and the page body scrolls. `TwoColumnContent.astro` adds the zoom
control and the right rail, which `PageSidebar.astro` fills with "On this
page" and, on pages in an ordered group, the group's steps.

The site has one deferred module script, `website/src/scripts/docs.ts`, plus
an inline script in `Head.astro`. Before first paint, the inline script reads
language, year, app and zoom from `localStorage` (`tempo-docs-lang`,
`tempo-docs-year`, `tempo-docs-app`, `tempo-docs-zoom`). CSS selects the
visible panes and language-only blocks from the resulting `data-*`
attributes on `<html>`.

`docs.ts` updates those attributes and handles filtering, copying, section
highlighting, the phone menu and keyboard shortcuts (Ctrl K or Cmd K for
search, `/` for the filter, left and right arrows for the adjacent pages).
It restores sidebar scroll from `sessionStorage` (`tempo-docs-sidebar`),
tracks recent pages and prefetches on hover in browsers without
speculation rules.

A section link puts its heading's address in the address bar with
`history.replaceState` and copies it to the clipboard, then shows "Link
copied" beside the icon for a moment. The link has no text, and `custom.css`
draws its icon with a mask, so a heading's text in "On this page" and the
search index is unchanged and each link adds under 100 bytes of HTML. The icon
shows on hover and keyboard focus, and always under `(hover: none)`. When the
page opens on a fragment whose heading sits in a hidden tab pane or
language-only block, `docs.ts` selects the tabs and language that show it.

While Python is the selected language, the year tabs and the header's year
select read "RobotPy 2026" and "RobotPy 2027". The tabs carry both names and
CSS shows one, and the select's option text is set by its inline script before
first paint and by `docs.ts` on a change. `Head.astro` also emits
speculation rules that prerender sidebar and previous/next links on hover.

The site has one palette. `ThemeProvider.astro` sets `data-theme="dark"`
before first paint and `custom.css` declares the same tokens for both theme
attributes, so a light system preference renders the same page.

### MDX components

User pages import these from `website/src/components/`, and contributor guides
are plain Markdown and use none of them.

| Component | Use |
| --- | --- |
| `CodeTabs` | Equivalent Java, Python and C++ blocks or prose, following the site-wide language |
| `YearTabs` | Content that differs between WPILib 2026 and 2027 |
| `AppTabs` | Content that differs between the desktop app and the browser editor |
| `LangOnly` | Content for some languages only; its headings leave "On this page" with it |
| `IfItFails`, `Fail` | The "If it fails..." list: symptom, console message, fix |
| `SymptomIndex` | The Troubleshooting page's index built from its own headings, each with its section's first console line. A section whose symptom prints nothing carries `{/* index: no console line */}` |
| `Callout` | An aside with a semantic kind label |
| `GuideStep`, `GuideFigure` | Walkthrough steps and sized screenshots |
| `ReleaseLink` | A release address from `website/src/installLinks.ts`, or pending text while it is empty |
| `HomeHero`, `FindTopic` | The Introduction page |

## Search

On first opening `SearchPalette.astro` or hovering over the search button,
`docs.ts` loads `search.ts`. Searches stay in the current book:
`/contributing/` pages use `/contributing/search-index.json`; all others
use `/search-index.json`. Both indexes contain
`[kind, title, trail, href, detail, extra]` tuples.

- `website/src/pages/search-index.json.ts` reads the MDX sources and emits
  `page`, `heading`, `api` and `error` entries. API entries come from the first
  column of tables under `reference/` whose header is `Method`, `Factory`,
  `Java` or `Factories`, with a snake_case alias in the extra text. Console
  messages come from `Message` table columns, `message="..."` attributes,
  `text` or `console` fences, and inline code shaped like a sentence or a
  `[Tempo]` line.
- `website/src/pages/contributing/search-index.json.ts` emits a `page` entry per
  guide and a `heading` entry per H2 and H3. Each heading's extra text holds
  the inline code under it (file paths, function names, commands), capped at
  600 characters, so a search for `plan_rejoin` or `TEMPO_REGEN_TRACES` finds
  the section that cites it.

`search.ts` scores titles first (exact, prefix, substring), then the extra
text, then multi-word overlap, and groups results by kind. The sample queries
and starting pages shown with an empty query differ per book (`TRIES` and
`START`).

`/llms.txt` lists each user page under its chapter with its description, in
the llmstxt.org format, and `/llms-full.txt` holds every user page as one
Markdown file. `website/src/flatDocs.ts` builds both from the MDX sources and
`nav.ts`, and leaves the Contributing book out.

## Gates

`npm run check` (`website/scripts/check.mjs`) runs source checks alongside
`astro build`, then checks `dist/`. Each check can also run separately.

| Check | Script | Fails on |
| --- | --- | --- |
| `check:api` | `scripts/check-api.mjs` | A member call, type, import, include or `tempo::` name in a `java`, `python` or `cpp` fence that the binding sources do not define. Names only, not signatures |
| `check:glyphs` | `scripts/check-glyphs.mjs` | En or em dashes, ellipses, curly quotes or box-drawing characters in user-page prose |
| `check:cpp-snippets` | `scripts/check-cpp-snippets.mjs` | A C++ fence with no matching marked snippet or `kExcused` entry in `tests/robot/cpp_docs/src/test/cpp/sim/DocsSnippetsTest.cpp`, or a marked snippet missing from its page |
| `test:content` | `scripts/content.test.mjs`, `scripts/checks.test.mjs` | Navigation contracts (one entry per page, one row per guide), teaching-example contracts, and the checkers' own tests |
| `check:links` | `scripts/check-links.mjs` | A built link to a missing page, asset or fragment, or a relative `href` |
| `test:budget` | `scripts/budget.test.mjs` | Page weight over budget (below) |
| `test:text` | `scripts/docs-text.test.mjs` | A sidebar page missing from `/llms.txt` or `/llms-full.txt`, MDX left in the text, a lost code fence, or a link to a missing page or fragment |

The C++ check compares normalized text. The [C++ robot simulation](testing.md#the-c-robot-simulation)
builds and runs the enabled tests. The [Python gate](testing.md#per-language-suites)
runs the RobotPy 2026 examples in simulation. See
`python/robot_sim/test_docs_snippets.py` for skipped blocks and their reasons.

`npm run test:ui` (`scripts/ui.test.mjs`) serves `dist/` on a temporary port
and drives Chromium through Playwright. It covers the header and both
wordmarks, the numbered books, the crossing links between them, the
`/internals/` redirects, search in each book, language and year tabs, keyboard
navigation, the phone menu, and a layout check that every built page fits at
390, 800, 1024, 1280 and 1920px with unique ids and exactly one current book
row. `TEMPO_DOCS_CHROMIUM_PATH` selects an installed Chromium instead of
Playwright's download.

### Page-weight budget

`scripts/budget.test.mjs` holds these limits on every built page (bytes before
compression):

| Budget | Limit |
| --- | --- |
| Linked CSS per page | 48 KB |
| Module script per page | 14 KB |
| HTML per page | 220 KB |
| `search-index.json` | 220 KB |

It also fails when a page inlines a module script, references the search chunk
or a search index before the palette opens, loads or preloads a font file,
or shows a PNG screenshot without a WebP `<picture>` source, width, height and
lazy loading (the Introduction's hero alone loads eagerly at high priority).
The largest contributor guides are the pages closest to the HTML limit, because
the Contributing sidebar and a long guide add up on one page. Split a guide
that grows past it instead of raising the limit.

## Deployment

Cloudflare Pages serves `website/dist/`. `website/public/_headers` caches
content-hashed `/_astro/*` files for a year. Pages and search indexes use
the default revalidation policy.
