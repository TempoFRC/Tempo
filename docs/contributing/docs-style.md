# Docs style guide

Use these rules for `website/` and the [writing rules](#writing-rules) for
maintained Markdown throughout the repository. For routes and build checks,
see [The docs site](docs-site.md).

## Page anatomy

For a user page:

1. Name the task or API in the frontmatter `title`. The site supplies the
   breadcrumb and page number. Reserve `Tempo` for the home page.
2. Write a one-sentence `description` for search and page metadata. It
   doesn't appear above the article. Use `compatibility` for a visible
   badge under the title when an example depends on a version or field.
3. Lead with the answer or the first step. State prerequisites before a
   runnable example. Skip introductions that repeat the title.
4. Use H2 for tasks and H3 for distinct cases. Both appear in the right
   rail on wide screens. Name the check or result that finishes a guide.
5. Link to the next task where it helps. The footer follows book order.
   Set `prev` or `next` to a link to override a neighbor, or to `false`
   to hide it.

Use `pageLayout: guide` for walkthroughs, `pageLayout: overview` for
indexes and the default article layout for reference and concepts.

Keep the first auto in execution order: install Tempo, configure the
robot, wire the drivetrain, then write and test the auto. Use the
language tabs on the installation page. Link from GUI guides to shared
runtime behavior in Robot code or Reference. When moving content, keep
the old heading anchors with a link to the new section.

## Writing rules

State behavior, constraints, and evidence directly. Documents must be understandable
without access to a conversation, review, or implementation plan.

- Use periods, commas, or colons instead of em dashes, including list-item
  and table separators.
- Use plain sentence openings, and reserve bold for labels that need emphasis and
  not for the opening phrase of every paragraph or bullet.
- Remove replies to unstated objections, emphatic qualifications, and unsupported
  quality claims. A technical contrast must explain an observable difference.
- Prefer direct verbs such as `is` and `has`. Remove introductions that merely
  announce a fact's importance.
- Address teams directly on user pages. In contributor guides, describe
  the responsible component or give the instruction as a command.
- Replace review labels, plan numbers and requirement IDs with the behavior or
  invariant they name.
- Keep implementation history in dated records. Maintained guides describe current
  behavior and commit messages describe changes.
- Keep build and test instructions in `docs/contributing/`. User guides
  cover installation, robot safety, runtime limits and tests teams need
  for their own autos.
- Adoption claims are recommendations until teams use Tempo: "most teams
  should use the bundled pack", never "most teams use".
- Describe coverage in maintained guides. Exact counts, timings, and field results
  belong in dated records with their workload and verification limits.
- A copied example defines its values or explicitly identifies itself as a
  fragment with a link to the complete setup. No unexplained helper functions,
  ellipsis method bodies, or sample variables masquerading as library APIs.
- Guides state the result to check after the main task. Command examples explain
  scheduling, cancellation, ownership, and stop behavior where those affect use.
- Distinguish teaching field data from the shipped game pack, generated source
  from runtime robot behavior, and name checks from compiled or executed tests.
- Per-language spelling in prose matches the tab the reader is in, and neutral
  prose uses the Java spelling with the Python/C++ twin in parentheses on first use.
- Code comments state what the line does or the constraint it satisfies. Explain
  comparisons in the surrounding prose when they affect correct use.
- Name files when placement matters, as in the drivetrain wiring guide.
  Otherwise state the ordering constraint: call `Tempo.configure(...)`
  before building a route.

### Project-specific rules

These rules take precedence over the general guidance above.

- Use task or API names as headings. Delete sentences that add no technical
  information, instruction, or necessary context.
- State comparison limits. Tempo is newer and less tested than PathPlanner
  and Choreo. Drift triggers replanning. Background planning is on by
  default; `PlanningConfigs.inBackground(false)` turns it off.
- The teaching game is REEFSCAPE 2025 per [docs-canon.md](docs-canon.md). Sides are left and
  right from the blue driver's view, and "processor side" may gloss the right
  half. Never "barge side" or "cage side", because both structures span the
  full width at midfield. The reef face toward the barge is the back face.
- Use subsystem commands such as `superstructure.scoreL4()` and the WPILib
  geometry and speed types for the example's year. Check imports against
  [the bindings for that year](wpilib-years.md).
- For an existing chooser of commands use `TempoAutos.populate(chooser)`.
  In Java, `populate(addOption, selected)` also accepts callbacks from an
  AdvantageKit `LoggedDashboardChooser`. For a chooser of autos, use
  `TempoAutos.chooser()`.
- Install the vendordep for Java and C++, or `robotpy-tempo` for Python.
- Java starts boot warm-up on hardware after configuration and drivetrain
  setup by default. Show an explicit `Tempo.warmup()` for Java simulation
  or Python startup. Keep boot warm-up separate from pre-planning the
  selected auto while disabled.
- Put a working example before its explanation where setup permits.

## Components

- Code samples that teams will copy use `CodeTabs` with all three languages
  (java, python, cpp) kept semantically identical. Single-language fences are for
  single-language content (Gradle, TOML, shell).
- In a `GuideStep`, put the `instructions` slot before the example or
  `GuideFigure`. Keep headings and list items outside indented MDX closing tags.
- Screenshots of Tempo's GUI go only on the GUI pages and the Introduction.
  Code pages don't show the GUI.
- `GuideFigure` uses a current screenshot, descriptive alternative text, an
  optional caption that adds something the alternative text doesn't, and a
  full-size image link. Capture examples in an isolated browser workspace.
  Screenshots must not contain private project paths or suggest that teaching
  coordinates describe the bundled field.
- Use a numbered workflow for ordered steps.
- Use `YearTabs` with `y2026` and `y2027` slots only where the years differ.
  The site saves year (`tempo-docs-year`) and language (`tempo-docs-lang`)
  separately. Label examples that apply to one year or alpha only.
- A page has no screenshot placeholder. A shot goes in as a `GuideFigure` once
  it is captured, and `scripts/content.test.mjs` fails on `ScreenshotPlaceholder`.
- Tables hold enumerable facts like methods, tokens, targets and defaults.
  Explanations go in prose around the table and not inside cells, and the header
  row stays short.
- Callouts: `callout-info` for context, `callout-warn` for likely errors,
  `callout-tip` for shortcuts, `callout-danger` for data-loss/safety,
  `callout-math` for derivations. Each prints its kind as a word, so the kind
  survives without color, and a `title` adds a headline under it. Use at most
  one callout per screen of content.
- Reference pages use a minimum usage example followed by method/default tables
  and behavior details. Signature-only listings do not replace a usage example.
- Use `details/summary` only for optional detail (long outputs, edge-case
  walkthroughs) and never to hide the main path.
- Code-language tabs share one saved preference, associate tabs with their
  panels, and support arrow, Home, End, Enter, and Space keys. A group without
  the saved language falls back to its first available language. Code and wide
  tables scroll within the article on narrow screens.
- The language selector and `CodeTabs` share one preference. Changing either
  updates every example, even when browser storage is unavailable.
- Search stays in the current book. With an empty query it shows recent
  pages and starting points. Keep keyboard navigation working. The 404 page
  links to the docs home and Troubleshooting and offers search.

## Visual system

Use the tokens in `website/src/styles/custom.css`. The site uses one dark
palette regardless of the system theme.

| Element | Tokens |
| --- | --- |
| Page and code backgrounds | `--bg`, `--bg-deep` |
| Header, sidebar and controls | `--panel`, `--panel-2`, `--panel-3`, `--surface` |
| Dividers and borders | `--line`, `--line-hi` |
| Headings, body text, secondary labels and hints | `--white`, `--ink`, `--muted`, `--faint` |
| Links, current page, selected language and focus | `--accent`, `--accent-hi` |
| Callout labels and left rules | `--blue` (info), `--green` (tip), `--orange` (warning), `--red` (danger), `--purple` (math) |

The user docs use gold. The Contributing book overrides the accent with
`--contrib` and `--contrib-hi` (red). Keep table headers and inactive
navigation neutral. Syntax highlighting uses the code theme's own colors.

Use the system fonts in `--font-ui` and `--font-mono`. Write headings in
sentence case. Use small uppercase labels for sidebar groups, table
headers and code captions. Give callouts a 2px left rule and a label;
reserve a full border for controls such as `details/summary`.

At default zoom the header is 46px high, the sidebar 282px wide and the
article at most 1040px wide. The 250px right rail marks the current
section with a 2px line. Keep code and table overflow inside the article.
Respect `prefers-reduced-motion` for transitions.

Edit `website/src/nav.ts` to change the [order of either book](docs-site.md#the-two-books).
Keep one entry per page and keep URLs independent of labels. Group labels
don't restart chapter numbering. The sidebar shows all chapters; `/`
focuses the page filter. Below 800px, the sidebar and the user book's
language and year controls move into the menu. The last sidebar row
switches books.

## Gates

Review owned Markdown and MDX across the site, contributor guides, and examples
against these rules. Include source comments, Python docstrings, generated
comment templates, and comments in fenced code examples. Use plain section
labels and ASCII markers such as `->` and `<-`. Preserve runtime UI glyphs,
test fixture strings, upstream source, licenses, and frozen data.

Run `npm run check` from `website/`. See [the site checks](docs-site.md#gates)
for build, link, text, content and size checks. Two checks compare source
without running the examples:

- `check:api` checks recognized names in Java, Python and C++ fences.
  Verify argument order, types, overloads and behavior against the bindings.
  Confirm external names before adding them to `EXTERNAL` or `EXTERNAL_TYPES`
  in `website/scripts/check-api.mjs`.
- `check:cpp-snippets` compares C++ fences with marked snippets or
  documented exceptions in `kExcused`. The [C++ robot simulation](testing.md#the-c-robot-simulation)
  compiles and runs the enabled tests.

Install Chromium with `npx playwright install chromium`. After the build,
run `npm run test:ui` against `website/dist/` to check navigation, search,
language selection, keyboard controls, copy output and layout.
