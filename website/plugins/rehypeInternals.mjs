// Adapts docs/contributing/*.md for the Contributing book. The page title already
// renders the file's H1, so the H1 is dropped. Relative links are rewritten for
// the site: a listed contributor guide -> its /contributing/ page, a docs page ->
// its route, and any other repository file -> plain text, since the site does
// not serve the source tree.
import { dirname, join, relative, sep } from 'node:path';
import { fileURLToPath } from 'node:url';

const repository = fileURLToPath(new URL('../../', import.meta.url));
const contributing = join(repository, 'docs', 'contributing') + sep;
const docsContent = 'website/src/content/docs/';
const EXTERNAL = /^(?:[a-z][a-z0-9+.-]*:|\/\/|#|\/)/i;

function* elements(node) {
  for (const child of node.children ?? []) {
    if (child.type === 'element') yield child;
    yield* elements(child);
  }
}

export default function rehypeInternals({ hrefFor }) {
  return (tree, file) => {
    const path = file.path ?? file.history?.[0];
    if (!path || !path.startsWith(contributing)) return;

    const h1 = tree.children.findIndex((node) => node.type === 'element' && node.tagName === 'h1');
    if (h1 >= 0) tree.children.splice(h1, 1);

    for (const node of elements(tree)) {
      if (node.tagName !== 'a' || typeof node.properties?.href !== 'string') continue;
      const href = node.properties.href;
      if (EXTERNAL.test(href)) continue;
      const [target, fragment] = href.split('#');
      const repoPath = relative(repository, join(dirname(path), decodeURIComponent(target))).split(sep).join('/');
      const hash = fragment ? `#${fragment}` : '';
      let mapped;
      const guide = repoPath.match(/^docs\/contributing\/([^/]+)\.md$/);
      if (guide) mapped = hrefFor(guide[1]);
      else if (repoPath.startsWith(docsContent) && /\.mdx?$/.test(repoPath)) {
        const route = repoPath.slice(docsContent.length).replace(/\.mdx?$/, '').replace(/(^|\/)index$/, '');
        mapped = `/${route}/`.replace(/\/+/g, '/');
      }
      if (mapped) node.properties.href = mapped + hash;
      else {
        node.tagName = 'span';
        delete node.properties.href;
      }
    }
  };
}
