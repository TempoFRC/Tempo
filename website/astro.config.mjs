import { defineConfig } from 'astro/config';
import starlight from '@astrojs/starlight';
import { sidebar, contributingPages, contributingHref, contributingSlug } from './src/nav.ts';
import rehypeInternals from './plugins/rehypeInternals.mjs';
import rehypeDocs from './plugins/rehypeDocs.mjs';
import { tempoTheme, codeFrame } from './plugins/codeBlocks.mjs';
import { fileURLToPath } from 'node:url';
import { writeFile } from 'node:fs/promises';

// /learn/ and /build/ addresses, each mapped to the page in its chapter's folder.
const movedPages = {
  '/learn/install/': '/getting-started/installation/',
  '/learn/robot-setup/': '/getting-started/robot-setup/',
  '/build/wpilib-wiring/': '/getting-started/wpilib-wiring/',
  '/learn/first-auto/': '/getting-started/first-auto/',
  '/learn/wpilib-years/': '/getting-started/wpilib-years/',
  '/learn/commands-v3/': '/getting-started/commands-v3/',
  '/learn/alliance-flip/': '/concepts/alliance-flip/',
  '/learn/game-packs/': '/concepts/game-packs/',
  '/learn/replanning/': '/concepts/replanning/',
  '/learn/troubleshooting/': '/troubleshooting/',
  '/learn/error-messages/': '/error-messages/',
  '/build/advantagescope/': '/robot-code/advantagescope/',
  '/build/arrive-with/': '/robot-code/arrive-with/',
  '/build/auto-chooser/': '/robot-code/auto-chooser/',
  '/build/calibration/': '/robot-code/calibration/',
  '/build/conditions/': '/robot-code/conditions/',
  '/build/differential-drive/': '/robot-code/differential-drive/',
  '/build/extensions/': '/robot-code/extensions/',
  '/build/fail-cases/': '/robot-code/fail-cases/',
  '/build/followers/': '/robot-code/followers/',
  '/build/game-pack/': '/robot-code/game-pack/',
  '/build/headings/': '/robot-code/headings/',
  '/build/hooks-and-triggers/': '/robot-code/hooks-and-triggers/',
  '/build/inspecting-a-running-auto/': '/robot-code/inspecting-a-running-auto/',
  '/build/junctions-and-presets/': '/robot-code/junctions-and-presets/',
  '/build/live-tuning/': '/robot-code/live-tuning/',
  '/build/logging-sink/': '/robot-code/logging-sink/',
  '/build/mecanum-drive/': '/robot-code/mecanum-drive/',
  '/build/point-to-point/': '/robot-code/point-to-point/',
  '/build/scheduling/': '/robot-code/scheduling/',
  '/build/setlists/': '/robot-code/setlists/',
  '/build/stay-within/': '/robot-code/stay-within/',
  '/build/swerve-drive/': '/robot-code/swerve-drive/',
  '/build/terrain/': '/robot-code/terrain/',
  '/build/testing-autos/': '/robot-code/testing-autos/',
  '/build/writing-routines/': '/robot-code/writing-routines/',
};

// Every target is a current page, so no redirect leads to another redirect.
const redirects = {
  ...movedPages,
  '/learn/how-do-i/': '/',
  '/learn/why-tempo/': '/why-tempo/',
  '/learn/cheat-sheet/': '/reference/',
  '/learn/understand/': '/contributing/architecture/',
  '/reference/overview/': '/reference/',
  '/build/overview/': '/robot-code/writing-routines/',
  '/gui/first-auto/': '/gui/export/',
  '/learn/install/java/': '/getting-started/installation/',
  '/learn/install/python/': '/getting-started/installation/',
  '/learn/install/cpp/': '/getting-started/installation/',
  '/learn/check-first-auto/': '/getting-started/first-auto/',
  '/learn/languages/': '/reference/',
  '/learn/pipeline/': '/contributing/architecture/',
  '/tools/path-editor/': '/gui/export/',
  '/gui/lessons/': '/gui/export/',
  '/gui/paths/': '/gui/export/',
  '/gui/autos/': '/gui/export/',
  '/gui/poses/': '/gui/export/',
  '/gui/robot-configuration/': '/gui/export/',
  '/gui/robot-code/': '/gui/export/',
  '/gui/settings/': '/gui/export/',
  '/gui/shortcuts/': '/gui/export/',
  '/gui/commands/': '/gui/export/#commands-and-sensors-from-your-code',
  '/gui/rotation/': '/robot-code/headings/',
  '/gui/zones/': '/robot-code/stay-within/',
  '/gui/local-development/': '/contributing/testing/#frontend-checks',
  // Contributor guides also answer at their /internals/ addresses.
  '/internals/': '/contributing/',
  ...Object.fromEntries(contributingPages.filter(({ file }) => contributingSlug(file))
    .map(({ file }) => [`/internals/${contributingSlug(file)}/`, contributingHref(file)])),
};

// Astro writes each redirect as a page with a meta refresh, which drops the
// URL fragment. Cloudflare Pages also reads dist/_redirects and answers those
// addresses with a 301 that keeps the fragment.
const redirectsFile = {
  name: 'tempo-redirects-file',
  hooks: {
    'astro:build:done': async ({ dir }) => {
      const lines = Object.entries(redirects).flatMap(([from, to]) =>
        [from, from.replace(/\/$/, '')].map((path) => `${path} ${to} 301`));
      await writeFile(new URL('_redirects', dir), lines.join('\n') + '\n');
    },
  },
};

export default defineConfig({
  site: 'https://docs.tempofrc.com',
  devToolbar: { enabled: false },
  // Speculation rules (Head.astro) and a hover prefetch in scripts/docs.ts
  // replace Astro's prefetch script, which Starlight would otherwise enable.
  prefetch: false,
  // Pages folded into their neighbors keep their old addresses, and pages that
  // moved with a sidebar chapter answer at their old folders.
  redirects,
  markdown: {
    // Highlighting happens at build time; pages ship no highlighter.
    shikiConfig: { theme: tempoTheme, transformers: [codeFrame] },
    rehypePlugins: [rehypeDocs, [rehypeInternals, {
      // A link to a contributor guide that the Contributing book does not list stays plain text.
      hrefFor: (file) => (contributingPages.some((page) => page.file === file) ? contributingHref(file) : undefined),
    }]],
  },
  vite: {
    build: {
      // Component scripts stay external files, cached across pages; Vite's
      // default inlines anything under 4 KB into every page.
      assetsInlineLimit: (file) => (file.endsWith('.js') ? false : undefined),
    },
    server: {
      fs: { allow: [fileURLToPath(new URL('.', import.meta.url)), fileURLToPath(new URL('../assets', import.meta.url)),
        fileURLToPath(new URL('../docs/contributing', import.meta.url))] },
    },
  },
  integrations: [
    redirectsFile,
    starlight({
      title: 'Tempo',
      description: 'Configure the robot, author autonomous routines, and test paths with Tempo.',
      disable404Route: true,
      pagination: false,
      // Search reads the site's own index (src/pages/search-index.json.ts),
      // and fences highlight through markdown.shikiConfig above.
      pagefind: false,
      expressiveCode: false,
      components: {
        Head: './src/components/Head.astro',
        PageFrame: './src/components/PageFrame.astro',
        Header: './src/components/Header.astro',
        Sidebar: './src/components/Sidebar.astro',
        TwoColumnContent: './src/components/TwoColumnContent.astro',
        PageSidebar: './src/components/PageSidebar.astro',
        PageTitle: './src/components/PageTitle.astro',
        MarkdownContent: './src/components/MarkdownContent.astro',
        ContentPanel: './src/components/ContentPanel.astro',
        Footer: './src/components/Footer.astro',
        ThemeSelect: './src/components/ThemeSelect.astro',
        ThemeProvider: './src/components/ThemeProvider.astro',
        MobileMenuToggle: './src/components/MobileMenuToggle.astro',
      },
      customCss: ['./src/styles/custom.css'],
      sidebar,
    }),
  ],
});
