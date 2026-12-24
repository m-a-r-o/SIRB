/* The list of ArduPilot commands on a plan or a route point: simple buttons for the common ones, a search
   for the rest, and a raw one. Numbers, names and limits come from the server (swarmctl/commands.py). */
'use strict';
function createCommandList({S, esc, box, get, changed, pick, whens = null, extra = () => ''}) {
  const RAW = ['p1', 'p2', 'p3', 'p4', 'x', 'y', 'z'];
  const info = id => (S.commands?.commands || []).find(c => c.id === id);
  let when = whens ? whens[0][0] : null, searching = false, query = '';

  const defaults = c => Object.fromEntries(c.fields.filter(f => f.default).map(f => [f.key, f.default]));
  function add(raws) {
    for (const r of raws) {
      const c = r.raw ? null : info(r.command);
      get().push({...(c ? defaults(c) : {}), ...r, ...(whens ? {when} : {})});
    }
    const last = get().at(-1), c = last.raw ? null : info(last.command);
    changed();
    if (c?.located) place(get().length - 1);
  }
  function place(i) {
    const c = info(get()[i].command);
    pick(`${c.label}: click the place on the map`, ll => {
      const it = get()[i];
      if (!it) return;
      it.x = +ll.lat.toFixed(7); it.y = +ll.lng.toFixed(7);
      changed();
    });
  }
  const val = (it, k) => it[k] ?? 0;
  function field(it, i, f) {
    const tip = f.help ? ` data-tip="${esc(f.label)}|${esc(f.help)}"` : '';
    const name = esc(f.label) + (f.unit ? ` (${esc(f.unit)})` : '');
    if (f.options) return `<label${tip}>${name}<select data-ci="${i}" data-k="${f.key}">${f.options.map(([v, t]) =>
      `<option value="${v}" ${+v === +val(it, f.key) ? 'selected' : ''}>${esc(t)}</option>`).join('')}</select></label>`;
    return `<label${tip}>${name}<input type="number" data-ci="${i}" data-k="${f.key}" step="${f.whole ? 1 : 'any'}"
      ${f.min != null ? `min="${f.min}"` : ''} ${f.max != null ? `max="${f.max}"` : ''} value="${val(it, f.key)}"></label>`;
  }
  function row(it, i) {
    const c = it.raw ? null : info(it.command);
    const ask = c && S.commands.quick.find(q => q.add[0].command === it.command)?.ask;
    // the usual fields first; the rest fold away
    const main = !c ? [] : ask ? c.fields.filter(f => ask.includes(f.key)) : c.fields;
    const rest = !c ? [] : c.fields.filter(f => !main.includes(f));
    let body = main.map(f => field(it, i, f)).join('');
    if (!c) body = `<label>Number<input type="number" min="1" max="65535" step="1" data-ci="${i}" data-k="command" value="${it.command}"></label>
      <label data-tip="Frame|How ArduPilot reads x, y and z. 2 = plain values, 3 = height above home, 0 = height above sea level, 10 = above the ground.">Frame<input type="number" min="0" max="11" step="1" data-ci="${i}" data-k="frame" value="${it.frame ?? 2}"></label>`
      + RAW.map(k => `<label>${k}<input type="number" step="any" data-ci="${i}" data-k="${k}" value="${val(it, k)}"></label>`).join('');
    if (c?.located) body += `<button class="sm" data-place="${i}">${it.x || it.y ? 'Move on map' : 'Pick on map'}</button>
      <label>Height (m)<input type="number" step="any" data-ci="${i}" data-k="z" value="${val(it, 'z')}"></label>`;
    return `<li class="cmd"><div class="cmdhead"><b ${c?.help ? `data-tip="${esc(c.label)}|${esc(c.help)}"` : ''}>${esc(c ? c.label : 'Custom command')}</b>
        ${whens ? `<select class="sm" data-ci="${i}" data-k="when" aria-label="When">${whens.map(([k, t]) => `<option value="${k}" ${it.when === k ? 'selected' : ''}>${t}</option>`).join('')}</select>` : ''}
        <span class="spacer"></span><button class="ghost sm" data-up="${i}" aria-label="Earlier" ${i ? '' : 'disabled'}>↑</button><button class="ghost sm" data-del="${i}" aria-label="Remove">✕</button></div>
      ${body ? `<div class="pgrid">${body}</div>` : ''}
      ${rest.length ? `<details><summary>More</summary><div class="pgrid">${rest.map(f => field(it, i, f)).join('')}</div></details>` : ''}</li>`;
  }
  function results() {
    const q = query.trim().toLowerCase();
    const hits = (S.commands?.commands || []).filter(c => !q || `${c.label} ${c.name} ${c.id} ${c.group}`.toLowerCase().includes(q));
    let group = '';
    return hits.map(c => (c.group !== group ? `<h5>${esc(group = c.group)}</h5>` : '') +
      `<button class="cmdhit" data-cmd="${c.id}" ${c.help ? `data-tip="${esc(c.label)}|${esc(c.help)}"` : ''}>${esc(c.label)}<small>${c.id}</small></button>`).join('')
      + '<h5>Raw</h5><button class="cmdhit" data-cmd="raw" data-tip="Custom command|Any MAVLink mission command by number, with your own values. The drone itself accepts or refuses it when the mission is written.">Custom command</button>';
  }
  function render() {
    if (!S.commands) return;
    box.innerHTML = `${whens ? `<div class="seg cmdwhen">${whens.map(([k, t, tip]) => `<button data-when="${k}" class="${when === k ? 'on' : ''}" data-tip="${esc(t)}|${esc(tip)}">${t}</button>`).join('')}</div>` : ''}
      <div class="cmdquick">${S.commands.quick.map(q => `<button class="sm" data-quick="${q.key}" data-tip="${esc(q.label)}|${esc(q.tip)}">${esc(q.label)}</button>`).join('')}
        <button class="sm ${searching ? 'on' : ''}" data-search aria-expanded="${searching}">More…</button></div>
      <div class="cmdsearch" ${searching ? '' : 'hidden'}><input type="search" placeholder="Search commands" aria-label="Search commands" value="${esc(query)}"><div class="cmdhits">${results()}</div></div>
      <ol class="cmds">${get().map(row).join('')}</ol>${extra()}`;
  }
  box.addEventListener('click', e => {
    const b = e.target.closest('button');
    if (!b) return;
    const d = b.dataset;
    if (d.when) { when = d.when; render(); }
    else if (d.quick) add(S.commands.quick.find(q => q.key === d.quick).add);
    else if ('search' in d) { searching = !searching; render(); if (searching) box.querySelector('[type=search]').focus(); }
    else if (d.cmd) { searching = false; add([d.cmd === 'raw' ? {command: 203, frame: 2, raw: 1, x: 1} : {command: +d.cmd}]); }
    else if (d.place) place(+d.place);
    else if (d.del) { get().splice(+d.del, 1); changed(); }
    else if (d.up) { const a = get(), i = +d.up; [a[i - 1], a[i]] = [a[i], a[i - 1]]; changed(); }
  });
  box.addEventListener('input', e => {
    const t = e.target;
    if (t.type === 'search') { query = t.value; box.querySelector('.cmdhits').innerHTML = results(); return; }
    if (t.dataset.ci == null) return;
    const it = get()[+t.dataset.ci], k = t.dataset.k;
    it[k] = k === 'when' ? t.value : t.value === '' ? 0 : +t.value;
    changed(false);                             // keep the field being typed in
  });
  return {render, label: it => !it.raw && info(it.command)?.label || 'Command ' + it.command};
}
