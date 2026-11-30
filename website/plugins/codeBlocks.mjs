// Build-time syntax highlighting for fenced code. Shiki renders the tokens with
// the palette below; the transformer wraps each block in the frame the docs
// style: a 30px header with the language label and a Copy button, then the
// code well. Nothing highlights in the browser.

const ink = '#d4d4d4';
const muted = '#8f8f8f';
const green = '#4caf7d';
const orange = '#e8834a';
const purple = '#9b72cf';
const blue = '#4a90d9';
const white = '#efefef';

export const tempoTheme = {
  name: 'tempo-docs',
  type: 'dark',
  colors: { 'editor.background': '#0b0b0b', 'editor.foreground': ink },
  settings: [
    { settings: { foreground: ink, background: '#0b0b0b' } },
    { scope: ['comment', 'punctuation.definition.comment'], settings: { foreground: muted } },
    { scope: ['string', 'string.quoted', 'string.template', 'punctuation.definition.string', 'string.unquoted.plain'], settings: { foreground: green } },
    { scope: ['constant.numeric', 'constant.language', 'keyword.other.unit'], settings: { foreground: orange } },
    { scope: ['keyword', 'storage', 'storage.type', 'storage.modifier', 'keyword.control', 'keyword.operator.new',
      'keyword.other.import', 'meta.preprocessor', 'punctuation.definition.directive', 'keyword.control.directive',
      'variable.language', 'storage.type.annotation', 'punctuation.definition.annotation', 'meta.decorator'], settings: { foreground: purple } },
    { scope: ['entity.name.type', 'entity.name.class', 'support.class', 'support.type', 'entity.name.namespace',
      'storage.type.java', 'storage.type.object', 'entity.other.inherited-class', 'entity.name.scope-resolution'], settings: { foreground: blue } },
    { scope: ['entity.name.function', 'support.function', 'meta.function-call entity.name.function', 'entity.name.function.member'], settings: { foreground: white } },
    { scope: ['entity.name.tag', 'support.type.property-name', 'entity.name.tag.toml', 'variable.other.key'], settings: { foreground: blue } },
    { scope: ['keyword.operator', 'punctuation'], settings: { foreground: ink } },
  ],
};

// The label a single-language block shows in place of tabs.
export const languageLabels = {
  java: 'Java', python: 'Python', py: 'Python', cpp: 'C++', 'c++': 'C++', toml: 'TOML', groovy: 'Gradle',
  gradle: 'Gradle', bash: 'Shell', sh: 'Shell', shell: 'Shell', json: 'JSON', yaml: 'YAML', ts: 'TypeScript',
  js: 'JavaScript', text: '', txt: '', console: '', plaintext: '',
};
// Fences in a robot language show only while that language is selected, unless
// they sit in a language tab group or on a page that turns filtering off.
const robotLanguage = { java: 'java', python: 'python', py: 'python', cpp: 'cpp', 'c++': 'cpp' };

const h = (tagName, properties, children = []) => ({ type: 'element', tagName, properties, children });
const text = (value) => ({ type: 'text', value });

export const codeFrame = {
  name: 'tempo-code-frame',
  pre(node) {
    node.properties.tabindex = '0';
    node.properties.class = 'cb-pre';
    delete node.properties.style;
  },
  root(root) {
    const lang = (this.options.lang ?? 'text').toLowerCase();
    const label = languageLabels[lang] ?? lang.toUpperCase();
    const pre = root.children.find((child) => child.type === 'element' && child.tagName === 'pre');
    if (!pre) return;
    const properties = { class: 'cb', 'data-code-lang': lang };
    if (robotLanguage[lang]) properties['data-lang-only'] = robotLanguage[lang];
    root.children = [h('div', properties, [
      h('div', { class: 'cb-head' }, [
        h('span', { class: 'cb-label' }, label ? [text(label)] : []),
        h('button', { type: 'button', class: 'cb-copy', 'data-copy': '' }, [text('Copy')]),
      ]),
      pre,
    ])];
  },
};
