export interface DocLink { label: string; slug?: string; link?: string; items?: DocLink[] }
export interface DocGroup { label: string; collapsed?: boolean; ordered?: boolean; items: DocLink[] }
// A section lists groups of pages and pages that stand alone at the top level.
export type DocEntry = DocGroup | DocLink;
export interface DocSection {
  id: string;
  label: string;
  href: string;
  // A single-page chapter: its row is the page, with no sub-number.
  single?: boolean;
  items: DocEntry[];
}

export const isGroup = (entry: DocEntry): entry is DocGroup => !('slug' in entry) && !('link' in entry);
export const normalizePath = (path: string) => path.replace(/\/+$/, '') || '/';
export const linkFor = (entry: DocLink) => entry.link ?? `/${entry.slug}/`;

// Contributor guides from docs/contributing/, served as their own book under
// /contributing/. Each entry names one tracked file; the Contributing route
// renders only the files listed here.
export const contributingPages: { file: string; label: string }[] = [
  { file: 'README', label: 'Contributing home' },
  { file: 'workingOnTempo', label: 'Working on Tempo' },
  { file: 'repositoryLayout', label: 'Repository layout' },
  { file: 'data-flow', label: 'How a route runs' },
  { file: 'architecture', label: 'Core modules' },
  { file: 'architecture-planning', label: 'Path planning' },
  { file: 'architecture-motion', label: 'Trajectory and heading' },
  { file: 'architecture-following', label: 'Following, limits and calibration' },
  { file: 'architecture-runtime', label: 'Replanner and auto runtime' },
  { file: 'replanning', label: 'Replanning and rejoin' },
  { file: 'sequencing', label: 'Setlists and route joins' },
  { file: 'game-packs', label: 'Game packs' },
  { file: 'angularConstraints', label: 'Angular constraints' },
  { file: 'ffi-contract', label: 'FFI contract' },
  { file: 'wrappers', label: 'Wrapper policy' },
  { file: 'wpilib-years', label: 'Two WPILib seasons' },
  { file: 'fixtures', label: 'Fixtures and embeds' },
  { file: 'pins-and-surfaces', label: 'Pins and surfaces' },
  { file: 'testing', label: 'Building and testing' },
  { file: 'simValidation', label: 'Simulation validation' },
  { file: 'windows', label: 'Testing on Windows' },
  { file: 'editor-app', label: 'Web and desktop builds' },
  { file: 'gui-app', label: 'GUI design guide' },
  { file: 'editor-design-system', label: 'Editor design system' },
  { file: 'gui-parity', label: 'GUI authoring coverage' },
  { file: 'auto-behavior', label: 'Ending early and robot actions' },
  { file: 'tutorial', label: 'Guided editor course' },
  { file: 'tutorial-curriculum', label: 'Course curriculum' },
  { file: 'docs-site', label: 'Docs site' },
  { file: 'docs-style', label: 'Docs style guide' },
  { file: 'docs-canon', label: 'Docs example canon' },
  { file: 'stability', label: 'Stability and versioning' },
  { file: 'licensing', label: 'Licenses and notices' },
];

// URL segment for a contributor guide: README is the section index, other names
// become lowercase kebab case.
export const contributingSlug = (file: string) =>
  file === 'README' ? '' : file.replace(/([a-z0-9])([A-Z])/g, '$1-$2').toLowerCase();
export const contributingHref = (file: string) => normalizePath(`/contributing/${contributingSlug(file)}`) + '/';
export const CONTRIBUTING = '/contributing/';
export const inContributing = (path: string) => {
  const current = normalizePath(path);
  return current === '/contributing' || current.startsWith('/contributing/');
};

const page = (file: string): DocLink => ({
  label: contributingPages.find((entry) => entry.file === file)?.label ?? file, link: contributingHref(file),
});
const chapter = (id: string, label: string, entries: (string | [string, string[]])[]): DocSection => {
  const items = entries.map((entry) => typeof entry === 'string' ? page(entry) : { label: entry[0], items: entry[1].map(page) });
  const first = items[0];
  return { id, label, href: linkFor(isGroup(first) ? first.items[0] : first), items };
};

// The Contributing book. Its home (README) is the section's Introduction row.
export const contributingSections: DocSection[] = [
  chapter('m-start', 'Start here', ['workingOnTempo', 'repositoryLayout', 'data-flow']),
  chapter('m-core', 'Rust core', ['architecture', 'architecture-planning', 'architecture-motion',
    'architecture-following', 'architecture-runtime', 'replanning', 'sequencing', 'game-packs',
    'angularConstraints']),
  chapter('m-bindings', 'FFI and bindings', ['ffi-contract', 'wrappers', 'wpilib-years', 'fixtures', 'pins-and-surfaces']),
  chapter('m-test', 'Build and test', ['testing', 'simValidation', 'windows']),
  chapter('m-editor', 'Editor', ['editor-app', 'gui-app', 'editor-design-system', 'gui-parity', 'auto-behavior',
    ['Guided course', ['tutorial', 'tutorial-curriculum']]]),
  chapter('m-web', 'Docs and websites', ['docs-site', 'docs-style', 'docs-canon']),
  chapter('m-release', 'Versions and licenses', ['stability', 'licensing']),
];

// Pages of the user book that follow the Introduction and come before the
// numbered chapters. A front page has no chapter and no number.
export const frontPages: DocLink[] = [
  { label: 'Why Tempo?', slug: 'why-tempo' },
];

export const sections: DocSection[] = [
  {
    id: 'start', label: 'Getting started', href: '/getting-started/installation/',
    items: [
      { label: 'Write an auto in code', ordered: true, items: [
        { label: 'Installation', slug: 'getting-started/installation' },
        { label: 'Configure the robot', slug: 'getting-started/robot-setup' },
        { label: 'Connect the drivetrain', slug: 'getting-started/wpilib-wiring' },
        { label: 'Write the first auto', slug: 'getting-started/first-auto' },
      ] },
    ],
  },
  {
    id: 'code', label: 'Robot code', href: '/robot-code/writing-routines/',
    items: [
      { label: 'Plan a route', items: [
        { label: 'Routes & waypoints', slug: 'robot-code/writing-routines' },
        { label: 'Rotation', slug: 'robot-code/headings' },
        { label: 'Speed & arrivals', slug: 'robot-code/junctions-and-presets' },
        { label: 'Point to point', slug: 'robot-code/point-to-point' },
        { label: 'Zones & regions', slug: 'robot-code/stay-within' },
        { label: 'Terrain crossings', slug: 'robot-code/terrain' },
        { label: 'Replanning on a route', slug: 'concepts/replanning' },
      ] },
      { label: 'Commands', items: [
        { label: 'Run commands on a route', slug: 'robot-code/hooks-and-triggers' },
        { label: 'Conditions', slug: 'robot-code/conditions' },
        { label: 'Finish with a command', slug: 'robot-code/arrive-with' },
      ] },
      { label: 'Run autos', items: [
        { label: 'Build an auto from routes', slug: 'robot-code/setlists' },
        { label: 'Auto chooser', slug: 'robot-code/auto-chooser' },
        { label: 'Schedule and cancel', slug: 'robot-code/scheduling' },
        { label: 'Failure handling', slug: 'robot-code/fail-cases' },
      ] },
    ],
  },
  {
    id: 'gui', label: "Tempo's GUI", href: '/gui/build-an-auto/',
    items: [
      { label: 'Build an auto', slug: 'gui/build-an-auto' },
      { label: 'Export robot code', slug: 'gui/export' },
      { label: 'Game packs in the GUI', slug: 'gui/game-packs' },
    ],
  },
  {
    id: 'concepts', label: 'Robot and field', href: '/robot-code/swerve-drive/',
    items: [
      { label: 'Drivetrains', items: [
        { label: 'Swerve drive', slug: 'robot-code/swerve-drive' },
        { label: 'Mecanum drive', slug: 'robot-code/mecanum-drive' },
        { label: 'Differential drive', slug: 'robot-code/differential-drive' },
        { label: 'Robot extensions', slug: 'robot-code/extensions' },
      ] },
      { label: 'Field', items: [
        { label: 'Game packs on the robot', slug: 'concepts/game-packs' },
        { label: 'Create a game pack', slug: 'robot-code/game-pack' },
        { label: 'Alliance flipping', slug: 'concepts/alliance-flip' },
      ] },
      { label: 'WPILib versions', items: [
        { label: '2026 vs 2027', slug: 'getting-started/wpilib-years' },
        { label: 'Commands v3 for Java', slug: 'getting-started/commands-v3' },
      ] },
    ],
  },
  {
    id: 'testing', label: 'Test and tune', href: '/robot-code/testing-autos/',
    items: [
      { label: 'Test an auto', slug: 'robot-code/testing-autos' },
      { label: 'Log Tempo state', slug: 'robot-code/logging-sink' },
      { label: 'AdvantageScope', slug: 'robot-code/advantagescope' },
      { label: 'Inspect a running auto', slug: 'robot-code/inspecting-a-running-auto' },
      { label: 'Calibrate the drivetrain', slug: 'robot-code/calibration' },
      { label: 'Tune path following', slug: 'robot-code/followers' },
      { label: 'Live tuning', slug: 'robot-code/live-tuning' },
    ],
  },
  {
    id: 'reference', label: 'Reference', href: '/reference/',
    items: [
      { label: 'API overview', slug: 'reference' },
      { label: 'Configuration', items: [
        { label: 'All configs', slug: 'reference/api/configuration' },
        { label: 'TempoConfig', slug: 'reference/api/tempo-config' },
        { label: 'Drivetrain', slug: 'reference/api/drivetrain' },
        { label: 'Footprint and bumpers', slug: 'reference/api/footprint' },
        { label: 'Trajectory limits', slug: 'reference/api/limits' },
        { label: 'Measured limits', slug: 'reference/api/measured-limits' },
        { label: 'Replanning settings', slug: 'reference/api/replanning' },
        { label: 'Gains', slug: 'reference/api/gains' },
        { label: 'Terrain', slug: 'reference/api/terrain' },
        { label: 'Planning', slug: 'reference/api/planning' },
      ] },
      { label: 'Routes', items: [
        { label: 'Composer', slug: 'reference/api/composer' },
        { label: 'Setlist', slug: 'reference/api/setlist' },
        { label: 'Speed', slug: 'reference/api/segment' },
        { label: 'Arrival', slug: 'reference/api/junction' },
        { label: 'Rotation targeting', slug: 'reference/api/rotation-targeting' },
        { label: 'Bias', slug: 'reference/api/bias' },
        { label: 'Condition', slug: 'reference/api/condition' },
        { label: 'Regions, zones and terrain', slug: 'reference/api/regions' },
        { label: 'Control', slug: 'reference/api/follow-mode' },
      ] },
      { label: 'Field', items: [
        { label: 'GamePack', slug: 'reference/api/game-pack' },
        { label: 'Game pack TOML', slug: 'reference/formats/game-pack-toml' },
        { label: 'Alliance', slug: 'reference/api/alliance' },
        { label: 'Mirroring', slug: 'reference/api/mirroring' },
      ] },
      { label: 'Runtime and testing', items: [
        { label: 'Tempo API', slug: 'reference/api/tempo' },
        { label: 'TempoAutos', slug: 'reference/api/tempo-autos' },
        { label: 'TempoLogging', slug: 'reference/api/tempo-logging' },
        { label: 'Simulation', slug: 'reference/api/simulation' },
        { label: 'PathFollower', slug: 'reference/api/path-follower' },
        { label: 'Replanner', slug: 'reference/api/replanner' },
        { label: 'TempoAuto', slug: 'reference/api/tempo-auto' },
      ] },
    ],
  },
  {
    id: 'help', label: 'Troubleshooting', href: '/troubleshooting/', single: true,
    items: [{ label: 'Troubleshooting', slug: 'troubleshooting' }],
  },
  {
    id: 'errors', label: 'Common error messages', href: '/error-messages/', single: true,
    items: [{ label: 'Common error messages', slug: 'error-messages' }],
  },
];

// The numbered chapters of the book, in sidebar order.
export const visibleSections = sections;

type SidebarEntry = { label: string; link?: string; slug?: string; collapsed?: boolean; items?: SidebarEntry[] };
const sidebarEntry = ({ label, slug, link, items }: DocLink): SidebarEntry =>
  items ? { label, items: items.map(sidebarEntry) } : link ? { label, link } : { label, slug };

export const sidebar: SidebarEntry[] = [
  ...sections.map(({ label, items }) => ({ label,
    items: items.map((entry) => isGroup(entry)
      ? { label: entry.label, collapsed: entry.collapsed, items: entry.items.map(sidebarEntry) }
      : sidebarEntry(entry)),
  })),
];

// Every page link under an entry, the entry itself first when it is a page.
export const pageLinks = (entry: DocEntry): DocLink[] =>
  entry.items ? entry.items.flatMap(pageLinks) : [entry as DocLink];

export interface BookPage {
  label: string;
  href: string;
  // "1.2" for a page, "6" for a single-page chapter.
  num: string;
  section: DocSection;
  group?: DocGroup;
}

// Every numbered page of a book in reading order. Pages are numbered through
// their whole chapter; group labels do not restart the count.
const numberBook = (book: DocSection[]): BookPage[] => book.flatMap((section, chapter) => {
  let page = 0;
  return section.items.flatMap((entry) => (isGroup(entry) ? entry.items : [entry]).map((link) => {
    page++;
    return { label: link.label, href: linkFor(link), num: section.single ? `${chapter + 1}` : `${chapter + 1}.${page}`,
      section, group: isGroup(entry) ? entry : undefined };
  }));
});
export const bookPages = numberBook(visibleSections);
export const contributingBookPages = numberBook(contributingSections);
// The book a path belongs to: its chapters, numbered pages and home page.
export const bookFor = (path: string) => inContributing(path)
  ? { sections: contributingSections, pages: contributingBookPages, home: CONTRIBUTING }
  : { sections: visibleSections, pages: bookPages, home: '/' };
export const chapterNumber = (section: DocSection) =>
  (contributingSections.includes(section) ? contributingSections : visibleSections).indexOf(section) + 1;
export const bookPageFor = (path: string) => bookFor(path).pages.find((page) => normalizePath(page.href) === normalizePath(path));

export interface TutorialPosition { group: string; index: number; count: number; next?: DocLink }
// The position of a page inside an ordered group, for the title block's step marker.
// Pages nested under one step share that step's position.
export function tutorialPosition(path: string): TutorialPosition | undefined {
  const current = normalizePath(path);
  for (const section of sections) {
    for (const group of section.items) {
      if (!isGroup(group) || !group.ordered) continue;
      const index = group.items.findIndex((entry) =>
        pageLinks(entry).some((page) => normalizePath(linkFor(page)) === current));
      if (index >= 0) return { group: group.label, index, count: group.items.length, next: group.items[index + 1] };
    }
  }
  return undefined;
}
export function sectionForPath(path: string): DocSection | undefined {
  const current = normalizePath(path);
  return [...sections, ...contributingSections].find((section) =>
    section.items.flatMap(pageLinks).some((entry) => normalizePath(linkFor(entry)) === current));
}
