// The page's SOTA / POTA boxes, the page's own script run against a few stub elements (no browser: it shows the words and the classes, not the look). By hand:
//   node apps/portable/tests/browser/award.js
const fs = require('fs'), path = require('path'), assert = require('assert');
const html = fs.readFileSync(path.join(__dirname, '../../assets/index.html'), 'utf8');
const js = html.match(/<script>([\s\S]*?)<\/script>/)[1];
const el = () => ({
  kids: [], className: '', style: {}, dataset: {}, _t: '',
  classList: { toggle() {}, add() {}, remove() {}, contains: () => false },
  appendChild(k) { this.kids.push(k); },
  set textContent(t) { this._t = String(t); this.kids = []; },
  get textContent() { return this._t + this.kids.map(k => ' | ' + k.textContent).join(''); },
  set innerHTML(t) { this.kids = []; },
});
const byId = {};
const document = { getElementById: i => (byId[i] ??= el()), createElement: el, querySelectorAll: () => [], body: el() };
// (no EventSource, and a fetch that never answers: the test calls onStatus itself)
const show = new Function('document', 'window', 'fetch', 'setInterval', 'localStorage', js + '\nreturn onStatus;')(
  document, {}, () => new Promise(() => {}), () => 0, { getItem: () => null });
const q = { role: 'cq', phase: 'cq', partner: '', logged: 10, target: 10, armed_left: 5, ap: 'idle', next: '' };
const state = award => ({ utc: 0, dial: 7074000, source: 'ic705', proto: 'ft8', armed: true, qso: q, award });
const a = { sota: 3, sota_need: 4, pota: 9, pota_need: 10 };
const boxes = () => ['sota', 'pota'].map(i => byId[i].className.trim() + ': ' + byId[i].textContent);

show(state({ ...a, kind: 'POTA', ref: 'JP-0001' }));
assert.deepStrictEqual(boxes(), [': SOTA (no ref) | 3 / 4 | different stations', 'set: POTA JP-0001 | 9 / 10 | QSOs today (UTC)']);
show(state({ ...a, sota: 4, kind: 'SOTA', ref: 'JA/TK-001' }));
assert.deepStrictEqual(boxes(), ['set full: SOTA JA/TK-001 | 4 / 4 ✓ | different stations', ': POTA (no ref) | 9 / 10 | QSOs today (UTC)']);
show(state({ ...a, kind: '', ref: '' }));
assert.deepStrictEqual(boxes(), [': SOTA (no ref) | 3 / 4 | different stations', ': POTA (no ref) | 9 / 10 | QSOs today (UTC)']);
// a server without the counts (the Pico): the boxes are not drawn, nothing breaks
show(state(undefined));
console.log('ok');
