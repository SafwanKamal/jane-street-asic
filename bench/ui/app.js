'use strict';
/* AGG14 bench front end. Everything shown comes from /api/state; values the
   runner leaves out are labelled "not reported", never filled in. */

const POLL_MS = 1000, TIMEOUT_MS = 8000, SAMPLE_ROWS = 1000;
const MODES = { rtl: 'RTL simulation', replay: 'Replay', board: 'Board' };
const $ = id => document.getElementById(id);

let state = null;          // last good /api/state
let link = 'wait';         // wait | ok | lost
let linkError = '';
let lastGood = null;
let selected = null;       // case id under the run control
let pinned = null;         // run id picked from history; null follows the case
let posting = false;
let epoch = 0;             // bumped around POST so older polls are discarded
let lostRun = null;        // a run that stopped being active without a result
let watched = null;        // last active run seen
let runError = '';
let timer = 0;

/* ---------- helpers ---------- */
function h(tag, props, ...kids) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(props || {})) {
    if (v == null || v === false) continue;
    if (k === 'class') el.className = v;
    else if (k.startsWith('on')) el.addEventListener(k.slice(2), v);
    else el.setAttribute(k, v === true ? '' : v);
  }
  el.append(...kids.flat().filter(k => k != null && k !== false));
  return el;
}
function s(tag, props, text) {
  const el = document.createElementNS('http://www.w3.org/2000/svg', tag);
  for (const [k, v] of Object.entries(props || {})) el.setAttribute(k, v);
  if (text != null) el.textContent = text;
  return el;
}
function icon(ok) {
  const el = s('svg', { viewBox: '0 0 16 16', class: 'icon ' + (ok ? 'good' : 'bad'), 'aria-hidden': 'true' });
  el.append(s('path', { d: ok ? 'M3 8.5l3.4 3.4L13 4.6' : 'M4 4l8 8M12 4l-8 8' }));
  return el;
}
const list = v => Array.isArray(v) ? v : [];
const isNum = v => typeof v === 'number' && Number.isFinite(v);
const fmt = (v, digits = 0) => v.toLocaleString('en-US', { maximumFractionDigits: digits });
const plural = (n, word) => `${fmt(n)} ${word}${n === 1 ? '' : 's'}`;
const modeName = m => MODES[m] || String(m);
const passed = run => run.status === 'passed';
function clock(iso) {
  const d = new Date(iso);
  return isNaN(d) ? 'time unknown' : d.toLocaleTimeString([], { hour12: false });
}
function when(iso) {
  const d = new Date(iso);
  if (isNaN(d)) return 'time unknown';
  return d.toDateString() === new Date().toDateString() ? clock(iso)
    : d.toLocaleDateString([], { month: 'short', day: 'numeric' }) + ' ' + clock(iso);
}
function cycleTime(cycles) {
  const hz = state && state.clock_hz;
  if (!isNum(hz) || hz <= 0) return null;
  const us = cycles / hz * 1e6;
  return us >= 1e6 ? fmt(us / 1e6, 3) + ' s' : us >= 1e3 ? fmt(us / 1e3, 3) + ' ms' : fmt(us, 2) + ' µs';
}
function duration(ms) {
  if (!(ms >= 0)) return null;
  const sec = ms / 1000;
  return sec < 60 ? fmt(sec, 1) + ' s' : `${Math.floor(sec / 60)} min ${Math.floor(sec % 60)} s`;
}
/* Rebuild a region only when its inputs change; keep keyboard focus. */
const keys = new Map();
function region(el, key, build) {
  key = JSON.stringify(key);
  if (keys.get(el) === key) return;
  keys.set(el, key);
  const held = el.contains(document.activeElement) ? document.activeElement.dataset.key : null;
  el.replaceChildren(...[build()].flat().filter(Boolean));
  if (held) {
    const next = [...el.querySelectorAll('[data-key]')].find(n => n.dataset.key === held);
    if (next) next.focus({ preventScroll: true });
  }
}
function setText(el, text) { if (el.textContent !== text) el.textContent = text; }
function say(text) { $('say').textContent = text; }

/* ---------- runner ---------- */
async function request(url, options = {}) {
  const abort = new AbortController();
  const t = setTimeout(() => abort.abort(), TIMEOUT_MS);
  try {
    const res = await fetch(url, { cache: 'no-store', ...options, signal: abort.signal });
    return { res, text: await res.text() };
  } catch (e) {
    throw new Error(abort.signal.aborted ? `no answer within ${TIMEOUT_MS / 1000} s` : 'connection failed');
  } finally { clearTimeout(t); }
}

async function poll() {
  clearTimeout(timer);
  const mine = ++epoch;
  let next = null, error = '';
  try {
    const { res, text } = await request('/api/state');
    if (!res.ok) throw new Error('HTTP ' + res.status);
    try { next = JSON.parse(text); } catch { throw new Error('the reply is not valid JSON'); }
    if (!next || next.version !== 1) throw new Error(`state version ${next && next.version} is not supported`);
  } catch (e) { error = e.message; }
  if (mine !== epoch) return;            // superseded by a newer poll or a POST
  if (error) { link = 'lost'; linkError = error; }
  else { link = 'ok'; lastGood = new Date(); accept(next); }
  render();
  timer = setTimeout(poll, POLL_MS);
}

function accept(next) {
  state = next;
  const runs = list(state.runs), active = state.active;
  if (watched && (!active || active.id !== watched.id)) {
    const done = runs.find(r => r.id === watched.id);
    if (done) say(`${done.name} ${done.status}. ${done.summary || ''}`);
    else { lostRun = watched; say('The run ended without a result.'); }
  }
  if (active && (!watched || watched.id !== active.id)) say(`Running ${caseName(active.case_id)}`);
  watched = active || null;
  if (lostRun && runs.some(r => r.id === lostRun.id)) lostRun = null;
  if (pinned && !runs.some(r => r.id === pinned)) pinned = null;
  if (selected == null) {
    const cases = list(state.cases);
    const first = active ? active.case_id : runs.length ? runs[0].case_id
      : (cases.find(c => c.available) || cases[0] || {}).id;
    selected = first == null ? null : first;
  }
}

const caseOf = id => state ? list(state.cases).find(c => c.id === id) : undefined;
const caseName = id => (caseOf(id) || { name: id }).name;

/* Why the selected case cannot run now; '' when it can. */
function blocked() {
  if (posting) return 'Starting…';
  if (link !== 'ok') return link === 'wait' ? 'Waiting for the runner.' : 'Runner not reachable.';
  const c = caseOf(selected);
  if (!c) return selected == null ? 'Select a case.' : 'The runner no longer offers this case.';
  if (state.active) return state.active.case_id === selected ? 'Runs cannot be cancelled.' : `Waiting for ${caseName(state.active.case_id)} to finish.`;
  if (!c.available) return c.reason || 'Unavailable. The runner gave no reason.';
  if (c.mode === 'board' && (!state.hardware || state.hardware === 'disconnected')) return 'No board is connected.';
  return '';
}

async function start() {
  if (blocked()) return;
  const id = selected;
  posting = true; runError = ''; lostRun = null;
  epoch++; clearTimeout(timer);
  render();
  try {
    const { res, text } = await request('/api/run', {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ case_id: id }),
    });
    let body = null;
    try { body = JSON.parse(text); } catch { /* reported below when it matters */ }
    if (!res.ok) runError = `Run not started: ${(body && body.error) || 'HTTP ' + res.status}`;
    else {
      if (selected === id) pinned = null;
      if (body && body.id) watched = body;   // lets a run that ends before the next poll be announced
    }
  } catch (e) {
    runError = `Run request got no reply (${e.message}). It may still have started; check the run list.`;
  }
  posting = false;
  poll();
}

async function save(run, button, note) {
  if (button.getAttribute('aria-disabled') === 'true') return;
  button.setAttribute('aria-disabled', 'true'); note.hidden = true;
  try {
    const { res, text } = await request('/api/runs/' + encodeURIComponent(run.id));
    let body = null;
    try { body = JSON.parse(text); } catch { /* checked below */ }
    if (!res.ok) throw new Error((body && body.error) || 'HTTP ' + res.status);
    if (!body || body.id !== run.id) throw new Error('the reply is not this run’s record');
    const url = URL.createObjectURL(new Blob([text], { type: 'application/json' }));
    const a = h('a', { href: url, download: `agg14-${run.case_id}-${run.id}.json`.replace(/[^\w.-]+/g, '_') });
    document.body.append(a); a.click(); a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 10000);
    say('Run JSON exported.');
  } catch (e) {
    note.textContent = `Export failed: ${e.message}.`; note.hidden = false;
    say(note.textContent);
  }
  button.removeAttribute('aria-disabled');
}

/* ---------- rendering ---------- */
function render() {
  renderHeader(); renderCases(); renderControl(); renderResult(); renderRuns(); renderLog();
  document.title = state && state.active && link === 'ok' ? 'Running · AGG14 · Bench' : 'AGG14 · Bench';
}

function renderHeader() {
  const el = $('link');
  el.dataset.state = link;
  setText(el, link === 'ok' ? (state.active ? 'Running' : 'Idle') : link === 'wait' ? 'Connecting' : 'Runner offline');
  const banner = $('banner');
  banner.hidden = link !== 'lost';
  setText(banner, link !== 'lost' ? '' : `Cannot read the runner: ${linkError}. Retrying every second. `
    + (view === 'sensors' ? '' : lastGood ? `Everything below is from ${lastGood.toLocaleTimeString([], { hour12: false })}.` : 'Nothing has been received yet.'));
  if (!state) return;
  const id = [state.revision, state.source_hash, state.clock_hz, state.hardware];
  region($('ident'), id, () => [
    ['Revision', state.revision], ['Source', state.source_hash ? String(state.source_hash).slice(0, 12) : null, true],
    ['Clock', isNum(state.clock_hz) ? fmt(state.clock_hz / 1e6, 3) + ' MHz' : null], ['Board', state.hardware],
  ].map(([k, v, mono]) => h('div', { title: mono ? state.source_hash : null }, h('dt', null, k),
    h('dd', { class: mono && v ? 'mono' : null }, v || 'not reported'))));
}

function renderCases() {
  if (!state) return region($('cases'), link, () => h('p', { class: 'empty' }, link === 'lost' ? 'No case list received.' : 'Loading cases…'));
  const cases = list(state.cases), last = {};
  for (const r of list(state.runs)) if (!(r.case_id in last)) last[r.case_id] = r.status;
  const activeCase = state.active && state.active.case_id;
  region($('cases'), [cases, last, activeCase, selected], () => {
    if (!cases.length) return h('p', { class: 'empty' }, 'The runner reports no test cases.');
    const groups = new Map();
    for (const c of cases) {
      const g = c.group || 'Ungrouped';
      if (!groups.has(g)) groups.set(g, []);
      groups.get(g).push(c);
    }
    return [...groups].map(([name, items]) => h('div', { class: 'group' }, h('h3', null, name), items.map(c => {
      const input = h('input', { type: 'radio', name: 'case', value: c.id, 'data-key': 'case:' + c.id, onchange: () => choose(c.id) });
      input.checked = c.id === selected;
      const mark = c.id === activeCase ? h('span', { class: 'pulse' }) : last[c.id] ? icon(last[c.id] === 'passed') : h('span', { class: 'dot' });
      const status = c.id === activeCase ? 'running' : last[c.id] ? 'last run ' + last[c.id] : 'not run';
      return h('label', { class: 'case' + (c.available ? '' : ' off') }, input, mark,
        h('span', { class: 'case-name' }, c.name, h('span', { class: 'sr' }, `, ${status}`)),
        h('span', { class: 'case-mode' }, c.mode === 'rtl' ? 'RTL' : modeName(c.mode)),
        !c.available && h('span', { class: 'case-why' }, 'Unavailable: ' + (c.reason || 'no reason given')));
    })));
  });
}
function choose(id) { selected = id; pinned = null; runError = ''; render(); $('bench').scrollTop = 0; }

function renderControl() {
  const c = caseOf(selected);
  setText($('case-name'), c ? c.name : selected != null ? String(selected) : state ? 'No case selected' : 'Waiting for the runner');
  setText($('case-desc'), c ? c.description || '' : '');
  region($('case-facts'), c ? [c.id, c.mode, c.expected_bytes] : null, () => c ? [
    h('span', null, modeName(c.mode)), h('span', { class: 'mono' }, c.id),
    h('span', null, isNum(c.expected_bytes) ? plural(c.expected_bytes, 'byte') + ' expected' : 'No expected byte count'),
  ] : []);
  const why = blocked(), mine = state && state.active && state.active.case_id === selected;
  const b = $('run');
  b.setAttribute('aria-disabled', String(!!why));
  setText(b, posting ? 'Starting…' : mine && link === 'ok' ? 'Running…' : 'Run case');
  setText($('run-note'), posting ? '' : why);
  $('run-error').hidden = !runError;
  setText($('run-error'), runError);
}

function viewed() {
  const runs = state ? list(state.runs) : [];
  if (pinned) return { run: runs.find(r => r.id === pinned) };
  if (state && state.active && state.active.case_id === selected) return { active: state.active };
  return { run: runs.find(r => r.case_id === selected) };
}

function renderResult() {
  const box = $('result');
  const { run, active } = viewed();
  const lost = lostRun && lostRun.case_id === selected && !pinned && !active ? lostRun : null;
  if (active) {
    region(box, ['active', active.id], () => h('div', null, h('div', { class: 'sweep' }), h('div', { class: 'blank' },
      h('h3', null, 'Running'), h('p', { class: 'elapsed', id: 'elapsed' }),
      h('p', null, 'The runner publishes counters, traces and checks when the case finishes.'),
      h('p', { class: 'mono' }, `Run ${active.id}, started ${active.started_at}`))));
    return tick();
  }
  if (run) {
    const c = caseOf(run.case_id);
    // Finished runs are immutable, so the id is enough; context fields can change.
    return region(box, ['run', run.id, run.status, c && c.expected_bytes, state.source_hash, state.clock_hz, lost && lost.id],
      () => [lost && lostNote(lost), ...result(run, c)]);
  }
  region(box, ['none', selected, !!state, link, lost && lost.id], () => [lost && lostNote(lost), h('div', { class: 'blank' },
    !state ? [h('h3', null, link === 'lost' ? 'No data from the runner' : 'Connecting to the runner'), h('p', null, 'Results appear here once the runner answers.')]
      : selected == null ? [h('h3', null, 'Nothing to show'), h('p', null, 'The runner has not offered a case.')]
        : [h('h3', null, 'No result for this case'), h('p', null, `None of the ${plural(list(state.runs).length, 'run')} held by the runner used this case.`)])]);
}
const lostNote = r => h('p', { class: 'note' }, `Run ${r.id} is no longer active, and the runner returned no result for it. See the event log.`);

function tick() {
  const el = $('elapsed'), a = state && state.active;
  if (!el || !a) return;
  if (link !== 'ok') return setText(el, 'Status unknown');
  const ms = Date.now() - Date.parse(a.started_at);
  if (isNaN(ms)) return setText(el, 'Start time unknown');
  const t = Math.max(0, Math.floor(ms / 1000));
  setText(el, `${Math.floor(t / 60)}:${String(t % 60).padStart(2, '0')}`);
}

function figure(label, v, { unit, digits = 0, zero } = {}) {
  if (!isNum(v)) return h('div', null, h('dt', null, label), h('dd', { class: 'none' }, 'not reported'));
  return h('div', null, h('dt', null, label), h('dd', { class: zero && v > 0 ? 'bad' : null }, fmt(v, digits), unit && h('small', null, ' ' + unit)));
}
function hero(v, unit, digits) {
  return isNum(v) ? h('p', { class: 'hero' }, fmt(v, digits), h('small', null, unit)) : h('p', { class: 'hero none' }, 'Not reported');
}

function result(run, c) {
  const m = run.metrics || {}, flows = list(run.flows), checks = list(run.checks), ok = passed(run);
  const failing = checks.filter(k => !k.ok);
  const note = h('p', { class: 'export-note', hidden: true });
  const button = h('button', { type: 'button', class: 'export', 'data-key': 'export' }, 'Export JSON');
  button.addEventListener('click', () => save(run, button, note));

  const verdict = h('section', { class: 'verdict', 'aria-label': 'Verdict' },
    h('div', { class: 'seal ' + (ok ? 'good' : 'bad') }, icon(ok)),
    h('div', null, h('h3', { class: ok ? 'good' : 'bad' }, ok ? 'Passed' : run.status === 'failed' ? 'Failed' : `Status: ${run.status}`),
      h('p', null, run.summary || 'The runner gave no summary.')), button, note);

  const notes = [];
  if (ok && failing.length) notes.push(`Reported as passed, but ${plural(failing.length, 'check')} did not pass.`);
  if (run.source_hash !== state.source_hash) notes.push('This run used different source from what the runner holds now.');

  const checkBlock = h('section', { class: 'block' },
    h('div', { class: 'block-head' }, h('h3', null, 'Checks'),
      checks.length > 0 && h('p', { class: failing.length ? 'bad' : 'soft' }, `${checks.length - failing.length} of ${checks.length} passed`)),
    checks.length ? h('ul', { class: 'checks' }, [...failing, ...checks.filter(k => k.ok)].map(k => h('li', null, icon(k.ok),
      h('b', null, k.name, h('span', { class: 'sr' }, k.ok ? ', passed' : ', failed')), k.detail && h('p', null, k.detail))))
      : h('p', { class: 'soft' }, 'This run reported no checks.'));

  const numbers = h('div', { class: 'pair' }, integrity(m, c), performance_(m));
  return [verdict, ...notes.map(n => h('p', { class: 'note' }, n)), !ok && checkBlock, numbers,
    trace(run, flows), h('div', { class: ok ? 'pair' : '' }, ok && checkBlock, flowTable(flows, m)), record(run)];
}

function integrity(m, c) {
  const want = c && isNum(c.expected_bytes) ? c.expected_bytes : null, got = isNum(m.bytes) ? m.bytes : null;
  let text = 'No expected byte count to compare', tone = '';
  if (want != null && got != null) {
    const d = got - want;
    text = d === 0 ? `Matches the ${fmt(want)} bytes expected` : `${fmt(Math.abs(d))} ${d < 0 ? 'short of' : 'over'} the ${fmt(want)} bytes expected`;
    tone = d === 0 ? 'good' : 'bad';
  } else if (want != null) text = `${fmt(want)} bytes expected`;
  const bar = h('i'), ratio = want > 0 && got != null ? Math.min(1, got / want) : null;
  if (ratio != null) bar.style.width = ratio * 100 + '%';
  return h('section', { class: 'block' }, h('h3', null, 'Payload integrity'), hero(got, 'bytes'),
    h('div', { class: 'meter' + (ratio == null ? ' nil' : ''), 'aria-hidden': 'true' }, bar), h('p', { class: 'sub ' + tone }, text),
    h('dl', { class: 'figures' }, figure('Frames', m.frames), figure('Drops', m.drops, { zero: true }), figure('Errors', m.errors, { zero: true })));
}
function performance_(m) {
  const t = isNum(m.cycles) ? cycleTime(m.cycles) : null;
  return h('section', { class: 'block' }, h('h3', null, 'Performance'), hero(m.goodput_mbps, 'Mb/s goodput', 3),
    h('div', { class: 'meter nil' }), h('p', { class: 'sub' }, isNum(m.cycles) ? `${plural(m.cycles, 'cycle')}${t ? ', ' + t : ''}` : 'Cycle count not reported'),
    h('dl', { class: 'figures' }, figure('p99 latency', m.p99_us, { unit: 'µs', digits: 2 }), figure('Max latency', m.max_us, { unit: 'µs', digits: 2 }), figure('Polls', m.polls)));
}

const COLS = ['bytes', 'frames', 'drops', 'errors'];
function flowTable(flows, m) {
  const cell = (v, k) => h('td', { class: isNum(v) ? (k === 'drops' || k === 'errors') && v > 0 ? 'bad' : null : 'soft' }, isNum(v) ? fmt(v) : 'n/r');
  // Sum only complete columns: a partial sum would look like a total.
  const sums = Object.fromEntries(COLS.map(k => [k, flows.every(f => isNum(f[k])) ? flows.reduce((a, f) => a + f[k], 0) : null]));
  const off = COLS.filter(k => isNum(sums[k]) && isNum(m[k]) && sums[k] !== m[k]);
  return h('section', { class: 'block' }, h('h3', null, 'Flow counters'), flows.length ? [
    h('table', null, h('thead', null, h('tr', null, ['Flow', 'Bytes', 'Frames', 'Drops', 'Errors'].map(t => h('th', { scope: 'col' }, t)))),
      h('tbody', null, flows.map(f => h('tr', null, h('th', { scope: 'row' }, String(f.id)), COLS.map(k => cell(f[k], k))))),
      flows.length > 1 && h('tfoot', null, h('tr', null, h('th', { scope: 'row' }, 'Sum'), COLS.map(k => cell(sums[k], k))))),
    flows.some(f => COLS.some(k => !isNum(f[k]))) && h('p', { class: 'soft' }, 'n/r: not reported'),
    off.length > 0 && h('p', { class: 'warn' }, `Flow sums differ from the run totals for ${off.map(k => `${k} (${fmt(sums[k])} against ${fmt(m[k])})`).join(', ')}.`),
  ] : h('p', { class: 'soft' }, 'This run reported no per-flow counters.'));
}

function record(run) {
  const wall = duration(Date.parse(run.finished_at) - Date.parse(run.started_at));
  const same = run.source_hash && run.source_hash === state.source_hash;
  const rows = [['Run', run.id, 1], ['Case', run.case_id, 1], ['Mode', modeName(run.mode)], ['Started', run.started_at, 1], ['Finished', run.finished_at, 1],
    ['Wall time', wall], ['Source hash', run.source_hash, 1], ['Current source', same ? 'same' : state.source_hash, !same]];
  return h('section', { class: 'block' }, h('h3', null, 'Run record'), h('dl', { class: 'record' },
    rows.flatMap(([k, v, mono]) => [h('dt', null, k), h('dd', { class: mono && v ? 'mono' : null }, v == null || v === '' ? 'not reported' : String(v))])));
}

/* ---------- trace: one lane per flow, shared axes ---------- */
function trace(run, flows) {
  const all = list(run.samples);
  const good = all.filter(p => p && isNum(p.cycle) && isNum(p.bytes) && p.flow != null).sort((a, b) => a.cycle - b.cycle);
  const head = h('div', { class: 'block-head' }, h('h3', null, 'Cumulative bytes by flow'));
  const block = h('section', { class: 'block' }, head);
  if (!good.length) {
    block.append(h('p', { class: 'soft' }, all.length ? 'The samples in this run could not be read.' : 'This run reported no trace samples.'));
    return block;
  }
  const lanes = new Map(flows.map(f => [f.id, { id: f.id, flow: f, pts: [] }]));
  for (const p of good) {
    if (!lanes.has(p.flow)) lanes.set(p.flow, { id: p.flow, pts: [] });
    lanes.get(p.flow).pts.push(p);
  }
  const readout = h('p', { class: 'soft readout' });
  const plot = h('div', { class: 'plot', tabindex: 0, role: 'slider', 'aria-label': 'Trace cursor, cycle', 'data-key': 'plot' });
  head.append(readout);
  block.append(plot);
  if (good.length < all.length) block.append(h('p', { class: 'warn' }, `${plural(all.length - good.length, 'malformed sample')} left out of the trace.`));
  const table = h('div', { class: 'scroll', tabindex: 0, role: 'region', 'aria-label': 'Trace samples' });
  const more = h('details', null, h('summary', { 'data-key': 'samples' }, `Sample table (${fmt(good.length)})`), table);
  more.addEventListener('toggle', () => {
    if (!more.open || table.firstChild) return;
    table.append(h('table', null, h('thead', null, h('tr', null, ['Cycle', 'Flow', 'Bytes'].map(t => h('th', { scope: 'col' }, t)))),
      h('tbody', null, good.slice(0, SAMPLE_ROWS).map(p => h('tr', null, h('td', null, fmt(p.cycle)), h('td', null, String(p.flow)), h('td', null, fmt(p.bytes)))))));
    if (good.length > SAMPLE_ROWS) table.append(h('p', { class: 'soft' }, `First ${fmt(SAMPLE_ROWS)} samples. Export JSON has all of them.`));
  });
  block.append(more);
  mountPlot(plot, readout, [...lanes.values()], good);
  return block;
}

/* Index of the last sample at or before a cycle, or -1. */
function at(pts, cycle) {
  let lo = 0, hi = pts.length;
  while (lo < hi) { const mid = (lo + hi) >> 1; if (pts[mid].cycle <= cycle) lo = mid + 1; else hi = mid; }
  return lo - 1;
}
function ticks(a, b, n) {
  const raw = (b - a) / n, mag = 10 ** Math.floor(Math.log10(raw)), step = Math.max(1, [1, 2, 5, 10].find(k => k * mag >= raw) * mag);
  const out = [];
  for (let v = Math.ceil(a / step) * step; v <= b; v += step) out.push(v);
  return out;
}

function mountPlot(plot, readout, lanes, pts) {
  const first = pts[0].cycle, last = pts[pts.length - 1].cycle;
  const x0 = first > last / 2 ? first : Math.min(0, first), x1 = last > x0 ? last : x0 + 1;
  const top = pts.reduce((m, p) => Math.max(m, p.bytes), 0) || 1;
  const stops = [...new Set(pts.map(p => p.cycle))];
  const L = 62, R = 74, T = 6, B = 24, GAP = 10;
  const laneH = Math.max(38, Math.min(170, 300 / lanes.length - GAP)), H = T + lanes.length * (laneH + GAP) + B;
  let cursor = null, width = 0, X = null, line = null, values = [], dots = [];

  function draw() {
    width = plot.clientWidth;
    if (!width) return;
    const inner = Math.max(40, width - L - R);
    X = c => L + (c - x0) / (x1 - x0) * inner;
    const svg = s('svg', { viewBox: `0 0 ${width} ${H}`, height: H, 'aria-hidden': 'true' });
    for (const t of ticks(x0, x1, Math.max(2, Math.floor(inner / 110)))) {
      svg.append(s('line', { class: 'grid', x1: X(t), x2: X(t), y1: T, y2: H - B }));
      svg.append(s('text', { x: X(t), y: H - 6, 'text-anchor': 'middle' }, fmt(t)));
    }
    svg.append(s('text', { x: 0, y: H - 6 }, 'Cycle'));
    values = []; dots = [];
    lanes.forEach((lane, i) => {
      const y0 = T + i * (laneH + GAP) + laneH, Y = b => y0 - b / top * (laneH - 4);
      const hurt = lane.flow && (lane.flow.drops > 0 || lane.flow.errors > 0);
      svg.append(s('line', { class: 'base', x1: L, x2: width - R, y1: y0, y2: y0 }));
      svg.append(s('text', { class: 'lane', x: 0, y: y0 - laneH / 2 + 4 }, `Flow ${lane.id}`));
      if (hurt) svg.append(s('text', { class: 'flag', x: 0, y: y0 - laneH / 2 + 19 }, lane.flow.errors > 0 ? 'errors' : 'drops'));
      const val = s('text', { class: 'val', x: width, y: y0 - laneH / 2 + 4, 'text-anchor': 'end' });
      svg.append(val); values.push(val);
      if (!lane.pts.length) { dots.push(null); svg.append(s('text', { x: L + 10, y: y0 - 8 }, 'No samples')); return; }
      // Steps, because a count holds until the next sample. Points sharing a
      // pixel column collapse to the last one; the column's rise is kept.
      let d = '', col = null, px = 0;
      lane.pts.forEach((p, j) => {
        const x = X(p.cycle), next = lane.pts[j + 1];
        if (!d) { d = `M${x.toFixed(1)} ${Y(p.bytes).toFixed(1)}`; col = Math.round(x); px = x; return; }
        if (next && Math.round(X(next.cycle)) === Math.round(x) && Math.round(x) === col) return;
        d += `H${x.toFixed(1)}V${Y(p.bytes).toFixed(1)}`; col = Math.round(x); px = x;
      });
      const start = X(lane.pts[0].cycle).toFixed(1), end = lane.pts[lane.pts.length - 1];
      svg.append(s('path', { class: 'fill', d: `${d}V${y0}H${start}Z` }), s('path', { class: 'trace', d }));
      const dot = s('circle', { class: 'end', r: 4.5, cx: px, cy: Y(end.bytes) });
      svg.append(dot); dots.push({ dot, Y });
    });
    line = s('line', { class: 'cursor', y1: T, y2: H - B });
    svg.append(line);
    plot.replaceChildren(svg);
    point(cursor);
  }
  function point(i) {
    cursor = i;
    if (!X) return;
    const cycle = i == null ? last : stops[i];
    line.style.display = i == null ? 'none' : '';
    line.setAttribute('x1', X(cycle)); line.setAttribute('x2', X(cycle));
    const spoken = [];
    lanes.forEach((lane, k) => {
      const n = at(lane.pts, cycle), p = lane.pts[n];
      values[k].textContent = p ? fmt(p.bytes) + ' B' : lane.pts.length ? 'not yet' : '';
      if (dots[k]) {
        dots[k].dot.style.display = p ? '' : 'none';
        if (p) { dots[k].dot.setAttribute('cx', X(i == null ? p.cycle : cycle)); dots[k].dot.setAttribute('cy', dots[k].Y(p.bytes)); }
      }
      if (p) spoken.push(`flow ${lane.id} ${fmt(p.bytes)} bytes`);
    });
    const t = cycleTime(cycle);
    readout.textContent = i == null ? `Each lane spans 0 to ${fmt(top)} bytes` : `Cycle ${fmt(cycle)}${t ? ', ' + t : ''}`;
    plot.setAttribute('aria-valuemin', stops[0]); plot.setAttribute('aria-valuemax', last);
    plot.setAttribute('aria-valuenow', cycle);
    plot.setAttribute('aria-valuetext', `Cycle ${fmt(cycle)}: ${spoken.join(', ') || 'no samples'}`);
  }
  const hover = e => {
    if (!X) return;
    const px = e.clientX - plot.getBoundingClientRect().left;
    const c = x0 + (px - L) / Math.max(40, width - L - R) * (x1 - x0);
    const n = at(stops.map(v => ({ cycle: v })), c), j = Math.max(0, n);
    point(j + 1 < stops.length && stops[j + 1] - c < c - stops[j] ? j + 1 : j);
  };
  plot.addEventListener('pointermove', hover);
  plot.addEventListener('pointerdown', hover);
  plot.addEventListener('pointerleave', () => point(null));
  plot.addEventListener('blur', () => point(null));
  plot.addEventListener('keydown', e => {
    const end = stops.length - 1, now = cursor == null ? end : cursor, page = Math.max(1, Math.round(end / 10));
    const to = { ArrowLeft: now - 1, ArrowDown: now - 1, ArrowRight: now + 1, ArrowUp: now + 1, PageDown: now - page, PageUp: now + page, Home: 0, End: end }[e.key];
    if (e.key === 'Escape') return point(null);
    if (to == null) return;
    e.preventDefault(); point(Math.max(0, Math.min(end, to)));
  });
  const seen = new ResizeObserver(() => {
    if (!plot.isConnected) return seen.disconnect();
    if (plot.clientWidth !== width) draw();
  });
  seen.observe(plot);
}

/* ---------- history and log ---------- */
function renderRuns() {
  if (!state) return region($('runs'), link, () => h('p', { class: 'empty' }, link === 'lost' ? 'No run list received.' : 'Loading runs…'));
  const runs = list(state.runs), a = state.active, v = viewed(), current = v.run ? v.run.id : v.active ? v.active.id : null;
  setText($('runs-n'), runs.length ? fmt(runs.length) : '');
  region($('runs'), [runs.map(r => [r.id, r.status]), a && a.id, current, new Date().toDateString()], () => {
    if (!runs.length && !a) return h('p', { class: 'empty' }, 'No runs yet.');
    const row = (r, mark, status, time, detail, pick) => h('li', null, h('button', { type: 'button', class: 'run-row', 'data-key': 'run:' + r.id, 'aria-current': r.id === current ? 'true' : null, onclick: pick },
      mark, h('b', null, r.name || caseName(r.case_id), h('span', { class: 'sr' }, ', ' + status)), h('time', { datetime: r.started_at }, time), h('small', null, detail)));
    return h('ol', null,
      a && row(a, h('span', { class: 'pulse' }), 'running', when(a.started_at), `Running, ${a.id}`, () => choose(a.case_id)),
      runs.map(r => {
        const g = (r.metrics || {}).goodput_mbps;
        return row(r, icon(passed(r)), r.status, when(r.started_at), [passed(r) ? 'Passed' : r.status === 'failed' ? 'Failed' : r.status, isNum(g) ? fmt(g, 3) + ' Mb/s' : null, r.id].filter(Boolean).join(', '),
          () => { selected = r.case_id; pinned = r.id; runError = ''; render(); $('bench').scrollTop = 0; });
      }));
  });
}

let shown = null;
function renderLog() {
  const el = $('log');
  if (!state) { if (!el.firstChild) el.append(h('li', { class: 'empty' }, 'No events received.')); return; }
  const next = list(state.logs).map(String);
  if (shown && shown.length === next.length && shown.every((t, i) => t === next[i])) return;
  const follow = !shown || el.scrollHeight - el.scrollTop - el.clientHeight < 24;
  // The log is a rolling window: drop what scrolled off, append what is new.
  let k = 0;
  const old = shown || [];
  while (k < old.length && !(old.length - k <= next.length && old.slice(k).every((t, i) => t === next[i]))) k++;
  if (!old.length) el.replaceChildren();
  for (let i = 0; i < k; i++) el.firstChild.remove();
  for (const t of next.slice(old.length - k)) el.append(h('li', null, t));
  if (!next.length) el.append(h('li', { class: 'empty' }, 'No events yet.'));
  shown = next;
  setText($('log-n'), next.length ? fmt(next.length) : '');
  if (follow) el.scrollTop = el.scrollHeight;
}

/* ---------- sensors: read-only view of /api/sensors ----------
   Polls only while the view is on screen; never starts or stops a recording. */
const SENSOR_MS = 500, AXES = ['x', 'y', 'z'];
const SENSOR_STATUS = { idle: 'No recording', recording: 'Recording', stopped: 'Recording stopped', failed: 'Recording failed', stale: 'Recording has gone quiet' };
let view = 'bench', sensor = null, sensorError = '', sensorTimer = 0, sensorEpoch = 0, sensorSaid = '';
let sensorCursor = null;   // elapsed seconds under the pointer
let sensorPoints = [], sensorX = null;

const sensorShown = () => view === 'sensors' && !document.hidden;
const sensorLive = () => !!sensor && !sensorError && sensor.status === 'recording';
const readable = p => p && isNum(p.t) && AXES.every(a => isNum(p[a]));

function show(next) {
  view = next;
  const on = view === 'sensors';
  document.querySelector('.frame').hidden = on;
  $('sensors').hidden = !on;
  $('view-bench').setAttribute('aria-pressed', !on);
  $('view-sensors').setAttribute('aria-pressed', on);
  $('skip').setAttribute('href', on ? '#sensors' : '#bench');
  sensorSaid = '';
  renderHeader();
  if (on) renderSensors();
  pollSensors();
}

async function pollSensors() {
  clearTimeout(sensorTimer);
  const mine = ++sensorEpoch;            // also discards a reply that lands after leaving
  if (!sensorShown()) return;
  const began = performance.now();
  let next = null, error = '';
  try {
    const { res, text } = await request('/api/sensors');
    if (res.status === 404) throw new Error('this runner does not offer sensor data');
    if (!res.ok) throw new Error('HTTP ' + res.status);
    try { next = JSON.parse(text); } catch { throw new Error('the reply is not valid JSON'); }
    if (!next || !Object.hasOwn(SENSOR_STATUS, next.status) || !Array.isArray(next.samples)) throw new Error('the reply is not a sensor record');
  } catch (e) { error = e.message; }
  if (mine !== sensorEpoch) return;
  sensorError = error;
  if (!error) sensor = next;
  renderSensors();
  sensorTimer = setTimeout(pollSensors, Math.max(50, SENSOR_MS - (performance.now() - began)));
}

function sensorFacts() {
  if (!sensor) return setText($('sensor-facts'), '');
  const from = Date.parse(sensor.started_at), to = Date.parse(sensor.updated_at), age = duration(Math.max(0, Date.now() - to));
  const facts = [
    ['Source', sensor.source || 'not reported'],
    ['Started', sensor.started_at ? when(sensor.started_at) : null],
    ['Elapsed', to >= from ? duration(to - from) : null],
    ['Updated', sensor.updated_at ? when(sensor.updated_at) + (age && Date.now() - to < 3600e3 ? ` (${age} ago)` : '') : null],
  ].filter(f => f[1]);
  region($('sensor-facts'), facts, () => facts.map(([k, v]) => h('span', null, `${k}: ${v}`)));
}

function renderSensors() {
  const live = sensorLive(), title = sensor ? SENSOR_STATUS[sensor.status] : sensorError ? 'Sensor data unavailable' : 'Reading sensor data';
  setText($('sensor-title'), title);
  setText($('sensor-detail'), sensor && sensor.detail ? String(sensor.detail) : '');
  $('sensor-detail').className = sensor && sensor.status === 'failed' ? 'bad' : '';
  setText($('sensor-badge'), live ? 'Live' : sensorError ? 'Not updating' : sensor ? 'Not live' : 'Connecting');
  $('sensor-badge').className = 'sensor-badge ' + (live ? 'live' : sensorError || (sensor && sensor.status === 'failed') ? 'bad' : 'soft');
  sensorFacts();

  const all = sensor ? sensor.samples : [], has = all.length > 0 || (sensor && (sensor.count > 0 || sensor.errors > 0));
  sensorPoints = all.filter(readable).sort((a, b) => a.t - b.t);
  const bad = all.length - sensorPoints.length, notes = [];
  if (sensor && sensorError) notes.push(`Cannot read sensor data: ${sensorError}. Retrying.`);
  if (has && !live) notes.push(`Old readings${sensor.updated_at ? `, last updated ${when(sensor.updated_at)}` : ''}. These are not current values.`);
  if (bad) notes.push(`${plural(bad, 'sample')} could not be read and ${bad === 1 ? 'is' : 'are'} not shown.`);
  $('sensor-note').hidden = !notes.length;
  setText($('sensor-note'), notes.join(' '));

  $('sensor-empty').hidden = !!has;
  $('sensor-data').hidden = !has;
  $('sensor-data').classList.toggle('old', !live);
  if (!has) region($('sensor-empty'), [live, !!sensor, sensorError], () => [
    h('h3', null, live ? 'Waiting for the first sample' : sensor ? 'No readings to show' : sensorError ? 'No sensor data received' : 'Waiting for a reply'),
    h('p', null, !sensor && sensorError ? `Reason: ${sensorError}. Retrying while this view is open.`
      : live ? 'Samples appear here as they are recorded.' : 'Recordings are started from the command line. This page only displays them.')]);
  else { sensorNumbers(live); drawSensors(); sensorTable(); }

  const spoken = title + (sensorError ? ', not updating' : '');
  if (sensorShown() && (sensor || sensorError) && spoken !== sensorSaid) { sensorSaid = spoken; say(spoken); }
}

function sensorNumbers(live) {
  const last = sensorPoints[sensorPoints.length - 1], temp = [...sensorPoints].reverse().find(p => isNum(p.temp_c));
  const c = sensor, start = Date.parse(c.started_at);
  region($('sensor-numbers'), [live, temp, last, c.count, c.temperature_count, c.errors, c.started_at], () => {
    let sub = c.temperature_count > 0 ? 'No temperature reading in the samples shown' : 'No temperature reading yet';
    if (!live && !(c.temperature_count > 0)) sub = 'No temperature was recorded';
    if (temp) sub = `Read at ${fmt(temp.t, 1)} s elapsed` + (isNaN(start) ? '' : `, ${when(new Date(start + temp.t * 1000).toISOString())}`);
    return [
      h('section', { class: 'block' }, h('h3', null, live ? 'Latest temperature' : 'Last recorded temperature'),
        temp ? h('p', { class: 'hero' }, fmt(temp.temp_c, 2), h('small', null, '°C')) : h('p', { class: 'hero none' }, 'No reading'),
        h('p', { class: 'sub' }, sub)),
      h('section', { class: 'block' }, h('h3', null, 'Recording totals'), h('dl', { class: 'figures' },
        figure('XYZ samples', c.count), figure('Temperature reads', c.temperature_count), figure('Errors', c.errors, { zero: true }))),
    ];
  });
}

function sensorTable() {
  if (!$('sensor-table').open) return;
  region($('sensor-rows'), sensorPoints, () => [...sensorPoints].reverse().map(p => h('tr', null, h('th', { scope: 'row' }, p.t.toFixed(2)),
    AXES.map(a => h('td', null, fmt(p[a]))), h('td', { class: isNum(p.temp_c) ? null : 'soft' }, isNum(p.temp_c) ? fmt(p.temp_c, 2) : 'no new read'))));
}

/* One lane per axis. Lanes share a counts-per-pixel scale but not an offset,
   so motion compares across axes even when one carries a large constant. */
function drawSensors() {
  const plot = $('sensor-plot'), pts = sensorPoints, width = plot.clientWidth;
  if (!width) return;
  plot.hidden = !pts.length;
  if (!pts.length) { sensorX = null; return setText($('sensor-readout'), 'No samples in the current window'); }
  const L = 62, R = 74, T = 8, LANE = 92, GAP = 14, H = T + 3 * (LANE + GAP) + 20;
  const t0 = pts[0].t, t1 = pts[pts.length - 1].t, W = Math.max(40, width - L - R);
  const X = t => t1 > t0 ? L + (t - t0) / (t1 - t0) * W : L + W;
  sensorX = { t0, t1, L, W };
  if (sensorCursor != null && (sensorCursor < t0 || sensorCursor > t1)) sensorCursor = null;
  const at = sensorCursor == null ? pts[pts.length - 1] : nearest(sensorCursor);
  const range = AXES.map(a => pts.reduce(([lo, hi], p) => [Math.min(lo, p[a]), Math.max(hi, p[a])], [Infinity, -Infinity]));
  const span = Math.max(10, ...range.map(([lo, hi]) => hi - lo));
  const steps = pts.slice(1).map((p, i) => p.t - pts[i].t).sort((a, b) => a - b), gap = 5 * (steps[steps.length >> 1] || Infinity);
  const svg = s('svg', { viewBox: `0 0 ${width} ${H}`, height: H, 'aria-hidden': 'true' });
  AXES.forEach((a, k) => {
    const top = T + k * (LANE + GAP), base = top + LANE, low = Math.floor((range[k][0] + range[k][1] - span) / 2);
    const Y = v => base - (v - low) / (span + 1) * LANE;
    svg.append(s('line', { class: 'grid', x1: L, x2: L + W, y1: top, y2: top }), s('line', { class: 'base', x1: L, x2: L + W, y1: base, y2: base }),
      s('text', { class: 'lane', x: 0, y: top + LANE / 2 + 4 }, a.toUpperCase()),
      s('text', { x: L - 8, y: top + 9, 'text-anchor': 'end' }, fmt(low + span + 1)), s('text', { x: L - 8, y: base, 'text-anchor': 'end' }, fmt(low)));
    // Break the line across missing time instead of drawing through it.
    const d = pts.map((p, i) => `${i && p.t - pts[i - 1].t <= gap ? 'L' : 'M'}${X(p.t).toFixed(1)} ${Y(p[a]).toFixed(1)}` + (i && p.t - pts[i - 1].t <= gap ? '' : 'h0')).join('');
    svg.append(s('path', { class: 'trace', d }), s('circle', { class: 'end', r: 4.5, cx: X(at.t), cy: Y(at[a]) }),
      s('text', { class: 'val', x: width, y: top + LANE / 2 + 4, 'text-anchor': 'end' }, fmt(at[a])));
  });
  svg.append(s('text', { x: L, y: H - 4 }, t0.toFixed(1) + ' s'));
  if (t1 > t0) svg.append(s('text', { x: L + W, y: H - 4, 'text-anchor': 'end' }, t1.toFixed(1) + ' s elapsed'));
  if (sensorCursor != null) svg.append(s('line', { class: 'cursor', x1: X(at.t), x2: X(at.t), y1: T, y2: H - 20 }));
  plot.replaceChildren(svg);
  const temp = isNum(at.temp_c) ? `, ${fmt(at.temp_c, 2)} °C` : '';
  setText($('sensor-readout'), sensorCursor == null ? `Last ${plural(pts.length, 'sample')}, each lane spans ${fmt(span + 1)} counts` : `${at.t.toFixed(2)} s elapsed${temp}`);
  plot.setAttribute('aria-valuemin', t0); plot.setAttribute('aria-valuemax', t1); plot.setAttribute('aria-valuenow', at.t);
  plot.setAttribute('aria-valuetext', `${at.t.toFixed(2)} seconds: X ${at.x}, Y ${at.y}, Z ${at.z}${temp}`);
}
const nearest = t => sensorPoints.reduce((a, b) => Math.abs(b.t - t) < Math.abs(a.t - t) ? b : a);
function sensorPoint(t) { sensorCursor = t; drawSensors(); }
function sensorHover(e) {
  if (!sensorX) return;
  const { t0, t1, L, W } = sensorX, f = (e.clientX - $('sensor-plot').getBoundingClientRect().left - L) / W;
  sensorPoint(nearest(t0 + Math.max(0, Math.min(1, f)) * (t1 - t0)).t);
}
$('sensor-plot').addEventListener('pointermove', sensorHover);
$('sensor-plot').addEventListener('pointerdown', sensorHover);
$('sensor-plot').addEventListener('pointerleave', () => sensorPoint(null));
$('sensor-plot').addEventListener('blur', () => sensorPoint(null));
$('sensor-plot').addEventListener('keydown', e => {
  if (e.key === 'Escape') return sensorPoint(null);
  const end = sensorPoints.length - 1, now = sensorCursor == null ? end : sensorPoints.indexOf(nearest(sensorCursor));
  const to = { ArrowLeft: now - 1, ArrowDown: now - 1, ArrowRight: now + 1, ArrowUp: now + 1, PageDown: now - 30, PageUp: now + 30, Home: 0, End: end }[e.key];
  if (to == null || end < 0) return;
  e.preventDefault(); sensorPoint(sensorPoints[Math.max(0, Math.min(end, to))].t);
});
$('sensor-table').addEventListener('toggle', sensorTable);
new ResizeObserver(() => { if (sensorShown() && !$('sensor-data').hidden) drawSensors(); }).observe($('sensors'));
document.addEventListener('visibilitychange', pollSensors);
setInterval(() => { if (sensorShown()) sensorFacts(); }, SENSOR_MS);
$('view-bench').addEventListener('click', () => show('bench'));
$('view-sensors').addEventListener('click', () => show('sensors'));

$('run').addEventListener('click', start);
setInterval(tick, 500);
render();
poll();
