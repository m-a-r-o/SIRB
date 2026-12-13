/* swarmctl operator UI. Talks to the core over one WebSocket (see server.py). */
'use strict';
{
const $ = (id) => document.getElementById(id);
const esc = (s) => String(s ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const PAL = ['#ff5d8f','#4aa3ff','#3ccf7a','#ffb02e','#b388ff','#2ee6d6','#ff7a45','#c3e86b','#f06bd6','#8fb3ff'];
const color = (id) => PAL[(id - 1) % PAL.length];
const cssv = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const fmtT = (s) => s >= 3600 ? `${Math.floor(s / 3600)}h ${String(Math.floor(s % 3600 / 60)).padStart(2, '0')}m` : s >= 60 ? `${Math.floor(s / 60)}m ${String(Math.round(s % 60)).padStart(2, '0')}s` : `${Math.round(s)}s`;

const S = { vehicles: [], byId: {}, groups: {}, links: [], layers: [], progress: {}, missions: [],
            selected: new Set(), focus: null, kind: 'split', draft: { area: [], nofly: [] }, draw: null,
            fitted: false, layersVersion: -1 };

/* ------------------------------------------------------------------ socket */
let ws, rid = 0;
const pending = {};
function connect() {
  ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.onmessage = (e) => {
    const m = JSON.parse(e.data);
    if (m.type === 'snapshot') onSnapshot(m);
    else if (m.type === 'layers') { S.layers = m.layers; renderLayers(); drawLayers(); }
    else if (m.type === 'trails') drawTrails(m.trails);
    else if (m.type === 'hello') { S.missions = m.missions; S.behaviorTypes = m.behaviors || []; S.modes = m.modes || [];
      renderMissionTypes(); renderBehaviorTypes(); renderModes(); }
    else if (m.type === 'reply' && pending[m.id]) { pending[m.id](m); delete pending[m.id]; }
  };
  ws.onclose = () => { addEvent({ level: 'error', text: 'Lost connection to swarmctl core, retrying…', t: Date.now() / 1000 }); setTimeout(connect, 1500); };
}
function rpc(op, args = {}) {
  return new Promise((res) => {
    const id = ++rid;
    pending[id] = res;
    ws.send(JSON.stringify({ id, op, ...args }));
  });
}
async function call(op, args) {
  const r = await rpc(op, args);
  if (!r.ok && !r.conflict) addEvent({ level: 'error', text: `${op} failed: ${r.error}`, t: Date.now() / 1000 });
  return r;
}

/* ------------------------------------------------------------------ map */
const map = L.map('map', { zoomControl: true, attributionControl: true }).setView([-35.3632, 149.1652], 17);
const bases = {
  sat: L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
    { maxZoom: 21, maxNativeZoom: 19, attribution: 'Imagery © Esri' }),
  osm: L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png',
    { maxZoom: 21, maxNativeZoom: 19, attribution: '© OpenStreetMap contributors' }),
  light: L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/Canvas/World_Light_Gray_Base/MapServer/tile/{z}/{y}/{x}',
    { maxZoom: 21, maxNativeZoom: 16, attribution: 'Basemap © Esri' }),
  dark: L.tileLayer('https://server.arcgisonline.com/ArcGIS/rest/services/Canvas/World_Dark_Gray_Base/MapServer/tile/{z}/{y}/{x}',
    { maxZoom: 21, maxNativeZoom: 16, attribution: 'Basemap © Esri' }),
  none: L.layerGroup(),
};
let base = bases.sat.addTo(map);
$('basemap').onchange = (e) => { map.removeLayer(base); base = bases[e.target.value].addTo(map); };

const gLayers = L.layerGroup().addTo(map), gDraft = L.layerGroup().addTo(map), gTrails = L.layerGroup().addTo(map),
      gHomes = L.layerGroup().addTo(map), gDrones = L.layerGroup().addTo(map);
const markers = {}, homes = {};
$('showFences').onchange = drawLayers;
$('showTrails').onchange = (e) => e.target.checked ? map.addLayer(gTrails) : map.removeLayer(gTrails);

function droneIcon(v) {
  const ring = v.excluded ? cssv('--danger') : v.paused ? cssv('--paused') : '#000';
  return L.divIcon({ className: 'drone-icon', iconSize: [34, 44], iconAnchor: [17, 17], html:
    `<svg width="34" height="34" viewBox="-17 -17 34 34"><g transform="rotate(${v.heading})">
      <path d="M0,-13 L9,10 L0,5 L-9,10 Z" fill="${color(v.sysid)}" stroke="${ring}" stroke-width="${ring === '#000' ? 1.5 : 3}"/></g></svg>
     <div class="drone-label" style="margin-top:-6px;text-align:center">${v.sysid}</div>` });
}
function updateMarkers() {
  for (const v of S.vehicles) {
    if (v.lat == null) continue;
    const key = `${v.heading}|${v.paused}|${!!v.excluded}`;
    let m = markers[v.sysid];
    if (!m) {
      m = markers[v.sysid] = L.marker([v.lat, v.lon], { icon: droneIcon(v), zIndexOffset: 1000 }).addTo(gDrones);
      m.on('click', () => focusDrone(v.sysid, false));
      m._key = key;
    } else {
      m.setLatLng([v.lat, v.lon]);
      if (m._key !== key) { m.setIcon(droneIcon(v)); m._key = key; }
    }
    m.bindTooltip(`${esc(v.name)} · ${v.mode} · ${v.alt} m`, { direction: 'top', offset: [0, -14] });
    if (v.home && !homes[v.sysid]) {
      homes[v.sysid] = L.circleMarker(v.home, { radius: 4, color: color(v.sysid), weight: 2, fillOpacity: .2 }).addTo(gHomes);
    }
  }
  for (const id of Object.keys(markers)) if (!S.byId[id]) { gDrones.removeLayer(markers[id]); delete markers[id]; }
  for (const id of Object.keys(homes)) if (!S.byId[id]) { gHomes.removeLayer(homes[id]); delete homes[id]; }
  if (!S.fitted) {
    const pts = S.vehicles.filter(v => v.lat != null && (Math.abs(v.lat) > 1e-6 || Math.abs(v.lon) > 1e-6)).map(v => [v.lat, v.lon]);
    if (pts.length) { map.fitBounds(L.latLngBounds(pts).pad(2), { maxZoom: 18 }); S.fitted = true; }
  }
}
function drawTrails(trails) {
  gTrails.clearLayers();
  for (const [id, pts] of Object.entries(trails)) {
    if (pts.length > 1) L.polyline(pts, { color: color(+id), weight: 1.5, opacity: .6 }).addTo(gTrails);
  }
}

/* ------------------------------------------------------------------ fleet list */
const rows = {};
function rank(v) {
  if (!v.connected || v.excluded) return 0;
  if (v.battery != null && v.battery < 30) return 1;
  if (v.paused) return 2;
  return 3;
}
function linkChips(v) {
  return Object.entries(v.links).map(([n, l]) =>
    `<span class="lk ${l.age > 5 ? 'dead' : l.age > 2 ? 'stale' : ''}" title="${esc(n)}: last heard ${l.age}s ago, ${l.loss}% lost">${esc(n)}</span>`).join('');
}
function rowHtml(v) {
  const bat = v.battery == null ? '?' : v.battery;
  const problems = [];
  if (!v.connected) problems.push('no link');
  if (v.excluded) problems.push(v.excluded);
  if (v.prearm_ok === false && !v.armed) problems.push('pre-arm failing');
  if (v.gps_fix < 3) problems.push('no GPS fix');
  return `<input type="checkbox" data-sel="${v.sysid}" ${S.selected.has(v.sysid) ? 'checked' : ''} aria-label="Select ${esc(v.name)}">
    <span class="dot" style="background:${color(v.sysid)}"></span>
    <span class="name">${esc(v.name)}${v.group ? ` <span class="muted">· ${esc(v.group)}</span>` : ''}</span>
    <span class="row"><span class="badge ${esc(v.mode)}">${esc(v.mode)}</span>${v.armed ? '<span class="badge armed">ARMED</span>' : ''}</span>
    <div class="sub">
      <span><span class="batt"><i class="${bat < 30 ? 'low' : ''}" style="width:${Math.max(0, Math.min(100, +bat || 0))}%"></i></span> <b>${bat}%</b></span>
      <span>alt <b>${v.alt}</b> m</span><span>sats <b>${v.sats}</b></span>
      ${linkChips(v)}
      ${v.task_state ? `<span>task <b>${esc(v.task_state.replace('_', ' '))}</b></span>` : ''}
      ${v.paused ? '<span class="pausedtxt">PAUSED</span>' : ''}
      ${problems.length ? `<span class="warn">${esc(problems.join(' · '))}</span>` : ''}
    </div>`;
}
function renderFleet() {
  const list = $('vlist');
  const sorted = [...S.vehicles].sort((a, b) => rank(a) - rank(b) || a.sysid - b.sysid);
  for (const v of sorted) {
    let r = rows[v.sysid];
    if (!r) {
      r = rows[v.sysid] = document.createElement('div');
      r.className = 'v';
      r.dataset.id = v.sysid;
      list.appendChild(r);
    }
    const html = rowHtml(v);
    if (r._html !== html) { r.innerHTML = html; r._html = html; }
    r.classList.toggle('bad', !v.connected || !!v.excluded);
    r.classList.toggle('paused', v.paused);
    r.classList.toggle('focus', S.focus === v.sysid);
  }
  for (const id of Object.keys(rows)) if (!S.byId[id]) { rows[id].remove(); delete rows[id]; list._order = ''; }
  const order = sorted.map(v => v.sysid).join(',');
  if (list._order !== order) { for (const v of sorted) list.appendChild(rows[v.sysid]); list._order = order; }
  $('fleetCount').textContent = `${S.vehicles.filter(v => v.connected).length}/${S.vehicles.length} connected`;
}
$('vlist').addEventListener('click', (e) => {
  const cb = e.target.closest('[data-sel]');
  if (cb) { const id = +cb.dataset.sel; cb.checked ? S.selected.add(id) : S.selected.delete(id); renderScope(); renderDronePick(true, true); return; }
  const row = e.target.closest('.v');
  if (row) focusDrone(+row.dataset.id, true);
});
$('selAll').onclick = () => { S.vehicles.forEach(v => S.selected.add(v.sysid)); for (const r of Object.values(rows)) r._html = ''; renderFleet(); renderScope(); renderDronePick(true, true); };
$('selNone').onclick = () => { S.selected.clear(); for (const r of Object.values(rows)) r._html = ''; renderFleet(); renderScope(); renderDronePick(true, true); };
$('setGroup').onclick = () => {
  const g = $('groupName').value.trim();
  if (!g || !S.selected.size) return addEvent({ level: 'warn', text: 'Select drones and type a group name first', t: Date.now() / 1000 });
  call('set_group', { ids: [...S.selected], group: g });
};
$('ungroup').onclick = () => S.selected.size && call('set_group', { ids: [...S.selected], group: '' });

function focusDrone(id, pan) {
  S.focus = S.focus === id && pan ? null : id;
  const v = S.byId[id];
  if (pan && v && v.lat != null && S.focus) map.panTo([v.lat, v.lon]);
  renderDetail(true);
  renderFleet();
}
function renderDetail(full) {
  const d = $('detail');
  const v = S.byId[S.focus];
  if (!v) { d.hidden = true; return; }
  d.hidden = false;
  const info = `<div class="grid" id="dgrid">
      <span>System ID</span><span>${v.sysid}</span><span>Mode</span><span>${esc(v.mode)}${v.paused_from ? ` (paused from ${esc(v.paused_from)})` : ''}</span>
      <span>Battery</span><span>${v.battery ?? '?'}% · ${v.voltage ?? '?'} V</span><span>GPS</span><span>fix ${v.gps_fix}, ${v.sats} sats</span>
      <span>Speed</span><span>${v.groundspeed} m/s</span><span>Mission item</span><span>${v.mission_seq}${v.mission_total ? ' / ' + v.mission_total : ''}</span>
      <span>Last message</span><span>${esc(v.text)}</span></div>`;
  if (!full && $('dgrid')) { $('dgrid').outerHTML = info; return; }
  d.innerHTML = `<div class="row" style="justify-content:space-between"><h2><span class="dot" style="display:inline-block;width:10px;height:10px;border-radius:50%;background:${color(v.sysid)}"></span> ${esc(v.name)}</h2>
      <button class="sm" id="dClose">Close</button></div>${info}
    <div class="row">
      <button class="sm" data-act="pause">${v.paused ? 'Resume…' : 'Pause'}</button>
      <button class="sm" data-act="rtl">RTL</button><button class="sm" data-act="land">Land</button>
      <select id="dMode" class="sm" aria-label="Set mode"><option value="">Set mode…</option>${['LOITER','GUIDED','AUTO','RTL','LAND','BRAKE','STABILIZE','ALT_HOLD'].map(m => `<option>${m}</option>`).join('')}</select>
    </div>
    <div class="row" style="margin-top:8px">
      <input id="dName" value="${esc(v.name)}" aria-label="Name" style="flex:1">
      <input id="dEnd" type="number" min="1" step="1" value="${esc(v.profile.endurance_min ?? '')}" placeholder="Flight time (min)" title="Flight time in minutes: drones with more get bigger cells" style="width:130px">
      <button class="sm" id="dSave">Save</button>
    </div>`;
  $('dClose').onclick = () => { S.focus = null; renderDetail(true); renderFleet(); };
  $('dSave').onclick = () => {
    call('rename', { sysid: v.sysid, name: $('dName').value.trim() });
    const e = parseFloat($('dEnd').value);
    call('set_profile', { sysid: v.sysid, profile: { endurance_min: isFinite(e) ? e : null } });
  };
  $('dMode').onchange = (e) => e.target.value && call('mode', { sysid: v.sysid, mode: e.target.value });
  d.querySelectorAll('[data-act]').forEach(b => b.onclick = () => {
    const scope = { type: 'drones', ids: [v.sysid] };
    const a = b.dataset.act;
    if (a === 'pause') S.byId[v.sysid].paused ? openResume(scope) : call('pause', { scope });
    else call(a, { scope });
  });
}

/* ------------------------------------------------------------------ scope + emergency */
function renderScope() {
  const sel = $('scope'), cur = sel.value || 'fleet';
  const opts = [['fleet', `Whole fleet (${S.vehicles.length})`],
    ...Object.entries(S.groups).map(([g, ids]) => [`g:${g}`, `Group ${g} (${ids.length})`])];
  if (S.selected.size) opts.push(['sel', `Selected drones (${S.selected.size})`]);
  const html = opts.map(([v, t]) => `<option value="${esc(v)}">${esc(t)}</option>`).join('');
  if (sel._html !== html) { sel.innerHTML = html; sel._html = html; sel.value = opts.some(o => o[0] === cur) ? cur : 'fleet'; }
}
function scope() {
  const v = $('scope').value || 'fleet';
  if (v === 'sel') return { type: 'drones', ids: [...S.selected] };
  if (v.startsWith('g:')) return { type: 'group', name: v.slice(2) };
  return { type: 'fleet' };
}
function scopeIds(sc) {
  if (sc.type === 'drones') return sc.ids;
  if (sc.type === 'group') return S.groups[sc.name] || [];
  return S.vehicles.map(v => v.sysid);
}
function pauseScope() { call('pause', { scope: scope() }); }
$('btnPause').onclick = pauseScope;
$('btnResume').onclick = () => openResume(scope());
$('btnRtl').onclick = () => confirmBox('Return to launch: every drone in scope flies home at its own RTL altitude and lands.', () => call('rtl', { scope: scope() }));
$('btnLand').onclick = () => confirmBox('Land every drone in scope where it is now?', () => call('land', { scope: scope() }));
document.addEventListener('keydown', (e) => {
  if (e.code === 'Space' && !e.target.closest('input,select,textarea,button,dialog')) { e.preventDefault(); pauseScope(); }
  if (e.key === 'Escape' && S.draw) cancelDraw();
});

let resumeScope = null;
async function openResume(sc) {
  resumeScope = sc;
  const r = await call('resume_report', { scope: sc });
  const rowsHtml = (r.result || []).map(x => `<tr><td>${esc(x.name)}</td><td>${x.ready ? '✔ ready' : '<span class="warn">✖ no</span>'}</td>
     <td>${esc(x.resume_to)}</td><td>${esc(x.problems.join(', '))}</td></tr>`).join('');
  $('resumeRows').innerHTML = rowsHtml || '<tr><td colspan="4" class="muted">Nothing is paused in this scope.</td></tr>';
  const n = (r.result || []).filter(x => x.ready).length;
  $('resumeGo').textContent = `Resume ${n} ready drone${n === 1 ? '' : 's'}`;
  $('resumeGo').disabled = !n;
  $('resumeDlg').showModal();
}
$('resumeCancel').onclick = () => $('resumeDlg').close();
$('resumeGo').onclick = () => { $('resumeDlg').close(); call('resume', { scope: resumeScope, only_ready: true }); };

$('btnKill').onclick = () => {
  $('killDrone').innerHTML = S.vehicles.map(v => `<option value="${v.sysid}">${esc(v.name)}${v.armed ? ' (armed)' : ''}</option>`).join('');
  if (S.focus) $('killDrone').value = S.focus;
  $('killConfirm').value = '';
  $('killDlg').showModal();
};
$('killCancel').onclick = () => $('killDlg').close();
$('killGo').onclick = () => {
  if ($('killConfirm').value !== 'KILL') { $('killConfirm').focus(); return; }
  $('killDlg').close();
  call('kill', { sysid: +$('killDrone').value, confirm: 'KILL' });
};

let confirmCb = null;
function confirmBox(msg, cb, okText = 'OK') { $('confirmMsg').textContent = msg; $('confirmYes').textContent = okText; confirmCb = cb; $('confirmDlg').showModal(); }
$('confirmNo').onclick = () => $('confirmDlg').close();
$('confirmYes').onclick = () => { $('confirmDlg').close(); confirmCb && confirmCb(); };

/* ------------------------------------------------------------------ snapshot */
let tick = 0;
function onSnapshot(m) {
  tick++;
  S.vehicles = m.vehicles;
  S.byId = Object.fromEntries(m.vehicles.map(v => [v.sysid, v]));
  S.groups = m.groups;
  S.progress = m.progress;
  $('links').innerHTML = m.links.map(l => `<span class="chip ${l.error ? 'bad' : l.age != null && l.age < 3 ? 'ok' : ''}" title="${esc(l.error || `${l.rx} packets in`)}">${esc(l.name)}${l.error ? ' ✖' : ''}</span>`).join('');
  renderFleet();
  renderScope();
  updateMarkers();
  if (tick % 3 === 0) { renderDetail(false); updateProgress(); }
  if (tick % 5 === 0) renderDronePick();
  const ids = new Set(scopeIds(scope()));
  const anyPaused = S.vehicles.some(v => ids.has(v.sysid) && (v.paused || (v.excluded && v.task)));
  $('btnResume').hidden = !anyPaused;
  for (const e of m.events || []) addEvent(e);
  if (m.sim) renderSim(m.sim);
  S.runs = m.behaviors || [];
  drawRunTargets();
  if (tick % 3 === 0 && !$('tab-swarm').hidden) renderSwarmTab(false);
}

/* ------------------------------------------------------------------ events */
function addEvent(e) {
  const box = $('events');
  const d = document.createElement('div');
  d.className = `ev ${e.level}`;
  const t = new Date(e.t * 1000).toLocaleTimeString();
  d.textContent = `${t}  ${e.sysid ? `[${S.byId[e.sysid]?.name || 'Drone ' + e.sysid}] ` : ''}${e.text}`;
  box.appendChild(d);
  while (box.children.length > 300) box.firstChild.remove();
  $('log').scrollTop = $('log').scrollHeight;
}

/* ------------------------------------------------------------------ plan form */
document.querySelectorAll('.tab').forEach(b => b.onclick = () => {
  document.querySelectorAll('.tab').forEach(x => x.classList.toggle('on', x === b));
  $('tab-layers').hidden = b.dataset.tab !== 'layers';
  $('tab-sim').hidden = b.dataset.tab !== 'sim';
  $('tab-new').hidden = b.dataset.tab !== 'new';
  $('tab-swarm').hidden = b.dataset.tab !== 'swarm';
  if (b.dataset.tab === 'swarm') renderSwarmTab(true);
});
const hints = {
  split: 'Draw one area. swarmctl splits it into one cell per drone, sized by each drone\'s flight time, and plans every drone\'s lanes.',
  individual: 'Plan one drone on its own, with its own area, mission type and settings. It stays on the map as a separate plan, so each drone can do something different.',
};
document.querySelectorAll('#kindSeg button').forEach(b => b.onclick = () => {
  S.kind = b.dataset.kind;
  document.querySelectorAll('#kindSeg button').forEach(x => x.classList.toggle('on', x === b));
  $('kindHint').textContent = hints[S.kind];
  renderDronePick(true);
});
$('kindHint').textContent = hints.split;

function renderMissionTypes() {
  $('missionType').innerHTML = S.missions.map(m => `<option>${esc(m.name)}</option>`).join('');
  renderParams();
}
$('missionType').onchange = renderParams;
function renderParams() {
  const m = S.missions.find(x => x.name === $('missionType').value);
  if (!m) return;
  $('params').innerHTML = `<p class="hint">${esc(m.description)}</p><div class="pgrid">` + m.params.map(p =>
    `<label title="${esc(p.help)}">${esc(p.label)}${p.unit ? ` (${esc(p.unit)})` : ''}
      <input data-p="${esc(p.name)}" type="${p.type === 'float' || p.type === 'int' ? 'number' : 'text'}" step="any"
        value="${p.default ?? ''}" placeholder="${p.default == null ? 'auto' : ''}"></label>`).join('') + '</div>';
}
function renderDronePick(force, fromSelection) {
  const box = $('dronePick');
  const type = S.kind === 'split' ? 'checkbox' : 'radio';
  const cur = new Set([...box.querySelectorAll('input:checked')].map(i => +i.value));
  const key = type + S.vehicles.map(v => v.sysid + v.name).join();
  if (!force && box._key === key) return;
  const pick = fromSelection || !cur.size ? S.selected : cur;
  let first = true;
  box.innerHTML = S.vehicles.map(v => {
    let on = pick.has(v.sysid);
    if (type === 'radio') { on = on && first; if (on) first = false; }
    return `<label><input type="${type}" name="dp" value="${v.sysid}" ${on ? 'checked' : ''}>
      <span class="dot" style="display:inline-block;width:9px;height:9px;border-radius:50%;background:${color(v.sysid)}"></span>${esc(v.name)}</label>`;
  }).join('') || '<span class="muted">No drones connected.</span>';
  box._key = key;
}

/* drawing */
function startDraw(kind) {
  S.draw = { kind, pts: [] };
  $('drawbar').hidden = false;
  $('drawMsg').textContent = kind === 'area' ? 'Click the map to outline the area' : 'Click the map to outline the no-fly zone';
  map.getContainer().style.cursor = 'crosshair';
  renderDraft();
}
function cancelDraw() { S.draw = null; $('drawbar').hidden = true; map.getContainer().style.cursor = ''; renderDraft(); }
map.on('click', (e) => {
  if (S.flyHere) { flyHereClick(e.latlng); return; }
  if (S.draw) { S.draw.pts.push([e.latlng.lat, e.latlng.lng]); renderDraft(); }
});
$('drawUndo').onclick = () => { if (S.draw) { S.draw.pts.pop(); renderDraft(); } };
$('drawCancel').onclick = cancelDraw;
$('drawDone').onclick = () => {
  if (!S.draw || S.draw.pts.length < 3) { $('drawMsg').textContent = 'Need at least 3 points'; return; }
  if (S.draw.kind === 'area') S.draft.area = S.draw.pts; else S.draft.nofly.push(S.draw.pts);
  cancelDraw();
};
$('drawArea').onclick = () => startDraw('area');
$('drawNofly').onclick = () => startDraw('nofly');
$('clearDraw').onclick = () => { S.draft = { area: [], nofly: [] }; renderDraft(); };
function renderDraft() {
  gDraft.clearLayers();
  if (S.draft.area.length) L.polygon(S.draft.area, { color: cssv('--map-area'), weight: 2, dashArray: '6 5', fillOpacity: .05 }).addTo(gDraft);
  for (const nf of S.draft.nofly) L.polygon(nf, { color: cssv('--map-nofly'), weight: 2, fillOpacity: .25 }).addTo(gDraft);
  if (S.draw) {
    const c = S.draw.kind === 'area' ? cssv('--map-area') : cssv('--map-nofly');
    if (S.draw.pts.length > 1) L.polyline(S.draw.pts, { color: c, weight: 2 }).addTo(gDraft);
    for (const p of S.draw.pts) L.circleMarker(p, { radius: 4, color: c, fillOpacity: 1 }).addTo(gDraft);
  }
  $('drawInfo').textContent = S.draft.area.length
    ? `Area: ${S.draft.area.length} points` + (S.draft.nofly.length ? `, ${S.draft.nofly.length} no-fly zone(s)` : '')
    : (S.draft.nofly.length ? `${S.draft.nofly.length} no-fly zone(s), no area yet` : 'Nothing drawn.');
}

$('makePlan').onclick = () => makePlan(false);
async function makePlan(replace) {
  const drones = [...$('dronePick').querySelectorAll('input:checked')].map(i => +i.value);
  const params = {};
  $('params').querySelectorAll('[data-p]').forEach(i => { params[i.dataset.p] = i.value === '' ? null : i.value; });
  if (S.draft.area.length < 3) return ($('planMsg').textContent = 'Draw an area first.');
  if (!drones.length) return ($('planMsg').textContent = 'Pick at least one drone.');
  $('planMsg').textContent = 'Planning…';
  const r = await rpc('plan', { kind: S.kind, mission_type: $('missionType').value, params, area: S.draft.area,
                                nofly: S.draft.nofly, drones, name: $('planName').value.trim(), replace });
  if (r.conflict) {
    $('planMsg').textContent = '';
    const names = S.layers.filter(l => r.conflict.includes(l.id)).map(l => `'${l.name}'`).join(', ');
    return confirmBox(`Some of these drones are already in ${names}. Move them into this new plan? (The old plan keeps its other drones.)`,
      () => makePlan(true), 'Move them');
  }
  if (!r.ok) return ($('planMsg').textContent = r.error);
  $('planMsg').textContent = r.result.warnings.length ? `Planned, with warnings: ${r.result.warnings.join('; ')}` : 'Planned. Review it under Plans, then upload.';
  S.draft = { area: [], nofly: [] };
  renderDraft();
  $('planName').value = '';
  document.querySelector('.tab[data-tab="layers"]').click();
}

/* ------------------------------------------------------------------ layers */
function drawLayers() {
  gLayers.clearLayers();
  const fences = $('showFences').checked;
  for (const L_ of S.layers) {
    if (!L_.visible || L_.status === 'done') continue;
    L.polygon(L_.area, { color: cssv('--map-area'), weight: 1.5, dashArray: '5 6', fill: false, interactive: false }).addTo(gLayers);
    for (const nf of L_.nofly) L.polygon(nf, { color: cssv('--map-nofly'), weight: 2, fillOpacity: .25, interactive: false }).addTo(gLayers);
    for (const [id, rings] of Object.entries(L_.cells)) {
      for (const r of rings) L.polygon(r, { color: color(+id), weight: 1, fillOpacity: .14, interactive: false }).addTo(gLayers);
    }
    for (const [id, items] of Object.entries(L_.missions)) {
      const c = color(+id);
      const v = S.byId[+id];
      let prev = v && v.home ? v.home : null;
      for (const it of items) {
        if (it.command !== 16 && it.command !== 21) continue;
        const p = [it.lat, it.lon];
        if (prev) L.polyline([prev, p], it.kind === 'lane'
          ? { color: c, weight: 2.5, opacity: .95, interactive: false }
          : { color: c, weight: 1.5, opacity: .8, dashArray: '4 6', interactive: false }).addTo(gLayers);
        prev = p;
      }
    }
    if (fences) for (const f of Object.values(L_.fences)) {
      L.polygon(f.inclusion, { color: cssv('--map-fence'), weight: 1, dashArray: '2 4', fill: false, interactive: false }).addTo(gLayers);
    }
  }
}
function renderLayers() {
  const box = $('layers');
  if (!S.layers.length) { box.innerHTML = '<p class="muted">No plans yet. Open <b>New plan</b> to draw one.</p>'; return; }
  box.innerHTML = S.layers.map(L_ => {
    const total = Object.values(L_.stats).reduce((a, s) => Math.max(a, s.est_time_s), 0);
    const p = L_.params;
    const drones = L_.drones.map(id => {
      const st = L_.stats[id] || {};
      return `<div class="d"><span class="dot" style="width:10px;height:10px;border-radius:50%;background:${color(id)}"></span>
        <span>${esc(S.byId[id]?.name || 'Drone ' + id)}</span>
        <span class="bar"><i id="pb-${L_.id}-${id}" style="width:0%"></i></span>
        <span class="muted" id="pt-${L_.id}-${id}">${st.lanes ?? 0} lane${st.lanes === 1 ? '' : 's'} · ${fmtT(st.est_time_s || 0)}</span></div>`;
    }).join('');
    const btn = (act, label, cls = '', dis = false) => `<button class="sm ${cls}" data-l="${L_.id}" data-a="${act}" ${dis ? 'disabled' : ''}>${label}</button>`;
    return `<div class="layer ${L_.visible ? '' : 'hidden'}">
      <div class="top"><div><div class="nm">${esc(L_.name)}</div>
        <div class="muted" style="font-size:12px">${L_.kind === 'split' ? 'Area split' : 'One drone'} · ${esc(L_.mission_type)} · ${esc(p.altitude)} m · ${esc(p.speed)} m/s · lanes ${esc(p.lane_spacing)} m</div></div>
        <span class="status ${L_.status}">${esc(L_.status)}</span></div>
      <div class="dl">${drones}</div>
      <div class="muted" style="font-size:12px">Longest flight about ${fmtT(total)}</div>
      ${L_.warnings.length ? `<div class="warnbox">⚠ ${L_.warnings.map(esc).join('<br>⚠ ')}</div>` : ''}
      <div class="row" style="margin-top:8px">
        ${btn('zoom', 'Zoom')}${btn('vis', L_.visible ? 'Hide' : 'Show')}
        ${L_.status === 'running' ? btn('abort', 'Stop: RTL', 'danger') : ''}
        ${['preview', 'uploaded'].includes(L_.status) ? btn('upload', L_.status === 'uploaded' ? 'Re-upload' : 'Upload') : ''}
        ${L_.status === 'uploaded' ? btn('launch', 'Launch', 'primary') : ''}
        ${L_.status !== 'running' ? btn('delete', 'Delete') : ''}
      </div></div>`;
  }).join('');
  updateProgress();
}
function updateProgress() {
  for (const L_ of S.layers) {
    const pr = S.progress[L_.id] || {};
    for (const id of L_.drones) {
      const p = pr[id];
      const b = $(`pb-${L_.id}-${id}`), t = $(`pt-${L_.id}-${id}`);
      if (!b || !p || !['running', 'done'].includes(L_.status)) continue;
      b.style.width = `${p.lanes ? 100 * p.lanes_done / p.lanes : 0}%`;
      const v = S.byId[id];
      t.textContent = `${p.lanes_done}/${p.lanes} lanes · ${v?.excluded ? 'excluded' : (v?.paused ? 'paused' : (v?.task_state || '').replace('_', ' '))}`;
    }
  }
}
$('layers').addEventListener('click', async (e) => {
  const b = e.target.closest('[data-a]');
  if (!b) return;
  const L_ = S.layers.find(x => x.id === b.dataset.l);
  if (!L_) return;
  const a = b.dataset.a;
  if (a === 'zoom') map.fitBounds(L.latLngBounds(L_.area).pad(.15));
  else if (a === 'vis') call('set_visible', { layer_id: L_.id, visible: !L_.visible });
  else if (a === 'delete') confirmBox(`Delete plan '${L_.name}'?`, () => call('delete_layer', { layer_id: L_.id }), 'Delete');
  else if (a === 'upload') { b.disabled = true; b.textContent = 'Uploading…'; await call('upload', { layer_id: L_.id, fences: true }); }
  else if (a === 'launch') confirmBox(`Launch '${L_.name}': ${L_.drones.length} drone(s) take off 4 s apart and fly their missions. The area must be clear.`,
    () => call('launch', { layer_id: L_.id, stagger: 4 }), 'Launch');
  else if (a === 'abort') confirmBox(`Stop '${L_.name}' and send its drones home (RTL)?`, () => call('abort', { layer_id: L_.id }), 'Stop and RTL');
});

/* ------------------------------------------------------------------ theme */
function setTheme(t) {
  document.documentElement.dataset.theme = t;
  try { localStorage.setItem('swarmctl-theme', t); } catch (e) {}
  $('btnTheme').textContent = t === 'light' ? 'Dark' : 'Light';
  for (const m of Object.values(markers)) m._key = '';   // redraw markers, overlays in theme colours
  drawLayers(); renderDraft(); updateMarkers();
}
$('btnTheme').onclick = () => setTheme(document.documentElement.dataset.theme === 'light' ? 'dark' : 'light');
$('btnTheme').textContent = document.documentElement.dataset.theme === 'light' ? 'Dark' : 'Light';
$('btnQuit').onclick = () => confirmBox('Quit swarmctl? Running simulations are stopped. Real drones keep doing what they are doing.', async () => {
  await rpc('quit');
  document.body.innerHTML = '<p style="padding:40px;font-size:16px">swarmctl has closed. You can close this window.</p>';
}, 'Quit');

/* ------------------------------------------------------------------ simulate */
S.engine = 'fast';
const engHints = {
  fast: 'Built-in simulated drones. Starts instantly, runs 100+ drones, good for planning and practising. Simplified flight: no wind or GPS noise.',
  sitl: 'Real ArduCopter firmware, one copy per drone. Realistic pre-arm checks, flight and failsafes. Takes about a minute to be ready; best with up to about 10 drones.',
};
function setEngine(e) {
  S.engine = e;
  document.querySelectorAll('#engSeg button').forEach(x => x.classList.toggle('on', x.dataset.eng === e));
  $('engHint').textContent = engHints[e];
  $('sitlBox').hidden = e !== 'sitl';
  $('dualWrap').hidden = e !== 'fast';
  $('simCount').max = e === 'fast' ? 250 : 30;
}
document.querySelectorAll('#engSeg button').forEach(b => b.onclick = () => setEngine(b.dataset.eng));
setEngine('fast');
$('simHere').onclick = () => { const c = map.getCenter(); $('simLat').value = c.lat.toFixed(6); $('simLon').value = c.lng.toFixed(6); };
$('simStart').onclick = async () => {
  $('simStart').disabled = true;
  const r = await call('sim_start', { engine: S.engine, count: +$('simCount').value, groups: +$('simGroups').value,
    speedup: +$('simSpeed').value, lat: +$('simLat').value, lon: +$('simLon').value, dual: $('simDual').checked });
  $('simStart').disabled = false;
  if (r.ok) { S.fitted = false; }
};
$('simStop').onclick = () => confirmBox('Stop the simulation? Simulated drones disappear from the fleet.', () => call('sim_stop'), 'Stop');
$('simSpeed').onchange = () => { if (S.sim && S.sim.running) call('sim_speed', { speedup: +$('simSpeed').value }); };
$('sitlSave').onclick = () => call('sitl_path', { path: $('sitlPath').value });
$('sitlDl').onclick = () => call('sitl_download', { url: $('sitlUrl').value });
let simInit = false;
function renderSim(sim) {
  S.sim = sim;
  const st = $('simState');
  if (sim.running) {
    st.classList.add('on');
    st.textContent = `Running: ${sim.count} ${sim.engine === 'sitl' ? 'ArduPilot SITL' : 'fast'} drone(s)` +
      (sim.groups > 1 ? ` in ${sim.groups} swarms` : '') + ` at ${sim.speedup}× speed` +
      (sim.engine === 'sitl' ? ` · ${sim.alive}/${sim.count} autopilots running` : '');
  } else { st.classList.remove('on'); st.textContent = 'No simulation running.'; }
  $('simStart').disabled = sim.running;
  $('simStop').disabled = !sim.running;
  const t = sim.sitl;
  $('sitlFound').innerHTML = t.binary ? `✔ Using ArduCopter SITL at <b>${esc(t.binary)}</b>`
    : '<span class="warn">No ArduCopter SITL build found yet.</span> Point to one below (for example the one Mission Planner downloads for its simulator), or download one.';
  const d = t.download;
  $('sitlDlState').textContent = d.active ? `Downloading… ${(d.done / 1e6).toFixed(1)}${d.total ? ' / ' + (d.total / 1e6).toFixed(1) : ''} MB`
    : (d.error ? `Failed: ${d.error}` : '');
  $('sitlDl').disabled = d.active;
  if (!simInit) {
    simInit = true;
    $('sitlPath').value = t.path || '';
    $('sitlUrl').value = t.download_url || '';
    if (sim.running) { $('simSpeed').value = String(sim.speedup); setEngine(sim.engine); }
  }
}

connect();

/* ------------------------------------------------------------------ swarm: hands-on flight */
const SAFE_MODES = ['LOITER', 'GUIDED', 'BRAKE', 'ALT_HOLD', 'POSHOLD', 'AUTO', 'RTL', 'LAND', 'SMART_RTL', 'STABILIZE'];
function renderModes() {
  const ms = SAFE_MODES.filter(m => !S.modes || S.modes.includes(m));
  $('flyMode').innerHTML = ms.map(m => `<option>${m}</option>`).join('');
}
function scopeLabel() { return $('scope').selectedOptions[0]?.textContent || 'Whole fleet'; }
function report(r, what) {
  if (!r.ok) return;
  const sk = Object.entries(r.result.skipped || {});
  if (sk.length) addEvent({ level: 'warn', t: Date.now() / 1000,
    text: `${what}: skipped ${sk.map(([s, why]) => `${S.byId[s]?.name || 'Drone ' + s} (${why})`).join(', ')}` });
}
$('btnTakeoff').onclick = () => {
  const alt = +$('toAlt').value;
  confirmBox(`Take off ${scopeLabel()} to ${alt} m? Each drone is switched to GUIDED, armed and climbs. Clear the props.`,
    async () => report(await call('takeoff', { scope: scope(), alt }), 'Take off'), 'Take off');
};
$('btnMode').onclick = async () => report(await call('scope_mode', { scope: scope(), mode: $('flyMode').value }), 'Set mode');
$('btnDisarm').onclick = async () => report(await call('disarm', { scope: scope() }), 'Disarm');
$('btnFlyHere').onclick = () => {
  S.flyHere = !S.flyHere;
  $('btnFlyHere').classList.toggle('primary', S.flyHere);
  $('btnFlyHere').textContent = S.flyHere ? 'Click the map… (Esc to cancel)' : 'Fly here…';
  map.getContainer().classList.toggle('fly-cursor', S.flyHere);
};
document.addEventListener('keydown', (e) => { if (e.key === 'Escape' && S.flyHere) $('btnFlyHere').click(); });
let flyMark = null;
async function flyHereClick(ll) {
  $('btnFlyHere').click();
  const alt = $('flyAlt').value;
  if (flyMark) map.removeLayer(flyMark);
  flyMark = L.circleMarker(ll, { radius: 7, color: cssv('--accent'), weight: 2, fillOpacity: .15 }).addTo(map);
  setTimeout(() => { if (flyMark) { map.removeLayer(flyMark); flyMark = null; } }, 15000);
  report(await call('fly_to', { scope: scope(), lat: ll.lat, lon: ll.lng, alt: alt === '' ? null : +alt }), 'Fly here');
}

/* ------------------------------------------------------------------ swarm: formation editor */
const FM = { offsets: {}, followers: new Set(), leader: null, touched: false };
function renderBehaviorTypes() {
  $('behKind').innerHTML = (S.behaviorTypes || []).map(b => `<option>${esc(b.name)}</option>`).join('');
  renderBehParams();
}
function behType() { return (S.behaviorTypes || []).find(b => b.name === $('behKind').value); }
$('behKind').onchange = renderBehParams;
function renderBehParams() {
  const b = behType();
  if (!b) return;
  $('behDesc').textContent = b.description;
  $('behParams').innerHTML = '<div class="pgrid">' + b.params.map(p => {
    const lab = `${esc(p.label)}${p.unit ? ` (${esc(p.unit)})` : ''}`;
    if (p.type === 'bool') return `<label class="chk" title="${esc(p.help)}"><input type="checkbox" data-bp="${esc(p.name)}" ${p.default ? 'checked' : ''}> ${lab}</label>`;
    if (p.type === 'str' && (p.help || '').includes(' | '))
      return `<label>${lab}<select data-bp="${esc(p.name)}">${p.help.split(' | ').map(o => `<option ${o === p.default ? 'selected' : ''}>${esc(o)}</option>`).join('')}</select></label>`;
    return `<label title="${esc(p.help)}">${lab}<input data-bp="${esc(p.name)}" type="${p.type === 'float' || p.type === 'int' ? 'number' : 'text'}" step="any" value="${p.default ?? ''}"></label>`;
  }).join('') + '</div>';
}
function behParams() {
  const out = {};
  document.querySelectorAll('[data-bp]').forEach(el => { out[el.dataset.bp] = el.type === 'checkbox' ? el.checked : el.value; });
  return out;
}
function renderSwarmTab(force) {
  $('flyScope').textContent = `· ${scopeLabel()}`;
  // leader choices: every drone; default the first selected / first in scope
  const ids = S.vehicles.map(v => v.sysid);
  const lsel = $('behLeader');
  const lhtml = ids.map(s => `<option value="${s}">${esc(S.byId[s].name)}</option>`).join('');
  if (lsel._html !== lhtml) { const cur = lsel.value; lsel.innerHTML = lhtml; lsel._html = lhtml; if (ids.includes(+cur)) lsel.value = cur; }
  if (FM.leader == null || !ids.includes(FM.leader)) { FM.leader = ids[0] ?? null; if (FM.leader != null) lsel.value = FM.leader; }
  if (!FM.touched) {   // until the operator edits it: every other connected drone follows
    FM.followers = new Set(ids.filter(s => s !== FM.leader));
  }
  const fhtml = ids.filter(s => s !== FM.leader).map(s =>
    `<label><input type="checkbox" data-fol="${s}" ${FM.followers.has(s) ? 'checked' : ''}><span class="dot" style="background:${color(s)}"></span>${esc(S.byId[s].name)}</label>`).join('') ||
    '<span class="muted">No other drones connected.</span>';
  if ($('behFollowers')._html !== fhtml || force) { $('behFollowers').innerHTML = fhtml; $('behFollowers')._html = fhtml; }
  const fol = [...FM.followers].sort((a, b) => a - b);
  if (fol.some(s => !FM.offsets[s])) applyShape(false);
  if (force || $('fmTable')._n !== fol.join(',')) { renderFmTable(); drawFm(); }
  renderRuns();
}
$('behLeader').onchange = (e) => { FM.leader = +e.target.value; FM.followers.delete(FM.leader); FM.touched = true; renderSwarmTab(true); };
$('behFollowers').addEventListener('change', (e) => {
  const c = e.target.closest('[data-fol]'); if (!c) return;
  FM.touched = true; c.checked ? FM.followers.add(+c.dataset.fol) : FM.followers.delete(+c.dataset.fol); renderSwarmTab(true);
});
$('scope').addEventListener('change', () => { $('flyScope').textContent = `· ${scopeLabel()}`; });

function shapeOffsets(kind, n, sp, step) {
  const out = [];
  const cols = Math.ceil(Math.sqrt(n + 1));
  const r = Math.max(sp, sp * n / (2 * Math.PI));
  for (let i = 0; i < n; i++) {
    const k = Math.floor(i / 2) + 1, side = i % 2 ? -1 : 1;
    let right = 0, fwd = 0;
    if (kind === 'line') right = side * k * sp;
    else if (kind === 'column') fwd = -(i + 1) * sp;
    else if (kind === 'v') { right = side * k * sp; fwd = -k * sp; }
    else if (kind === 'echelon') { right = (i + 1) * sp; fwd = -(i + 1) * sp; }
    else if (kind === 'grid') { const j = i + 1; right = (j % cols) * sp; fwd = -Math.floor(j / cols) * sp; }
    else if (kind === 'circle') { const a = 2 * Math.PI * i / n; right = r * Math.sin(a); fwd = r * Math.cos(a); }
    out.push([+right.toFixed(1), +fwd.toFixed(1), +((i + 1) * step).toFixed(1)]);
  }
  return out;
}
function applyShape(all = true) {
  const fol = [...FM.followers].sort((a, b) => a - b);
  const offs = shapeOffsets($('fmShape').value, fol.length, Math.max(3, +$('fmSpacing').value || 8), +$('fmStep').value || 0);
  fol.forEach((s, i) => { if (all || !FM.offsets[s]) FM.offsets[s] = offs[i]; });
  renderFmTable(); drawFm();
}
$('fmApply').onclick = () => applyShape(true);
$('fmCapture').onclick = async () => {
  const north = (behParams().turn_with || '').startsWith('north');
  const r = await call('capture_offsets', { leader: FM.leader, followers: [...FM.followers], north });
  if (r.ok) { Object.assign(FM.offsets, Object.fromEntries(Object.entries(r.result.offsets).map(([k, v]) => [+k, v]))); renderFmTable(); drawFm(); }
};
function renderFmTable() {
  const fol = [...FM.followers].sort((a, b) => a - b);
  $('fmTable')._n = fol.join(',');
  $('fmTable').innerHTML = '<tr><th>Drone</th><th>Right</th><th>Forward</th><th>Up</th></tr>' + fol.map(s => {
    const o = FM.offsets[s] || [0, 0, 0];
    return `<tr><td><span class="dot" style="background:${color(s)}"></span> ${esc(S.byId[s]?.name || 'Drone ' + s)}</td>` +
      [0, 1, 2].map(i => `<td><input type="number" step="0.5" data-off="${s}:${i}" value="${o[i]}"></td>`).join('') + '</tr>';
  }).join('');
}
$('fmTable').addEventListener('input', (e) => {
  const t = e.target.closest('[data-off]'); if (!t) return;
  const [s, i] = t.dataset.off.split(':').map(Number);
  FM.offsets[s] = FM.offsets[s] || [0, 0, 0]; FM.offsets[s][i] = +t.value || 0; drawFm();
});
let fmScale = 40;
function drawFm() {
  const svg = $('fmSvg');
  const fol = [...FM.followers].sort((a, b) => a - b);
  const ext = Math.max(10, ...fol.map(s => Math.max(Math.abs((FM.offsets[s] || [0, 0])[0]), Math.abs((FM.offsets[s] || [0, 0])[1]))));
  fmScale = Math.ceil(ext * 1.25 / 5) * 5;
  const k = 45 / fmScale;              // svg units per metre
  let g = '';
  const stepM = fmScale > 60 ? 20 : fmScale > 25 ? 10 : 5;
  for (let m = -Math.floor(fmScale / stepM) * stepM; m <= fmScale; m += stepM) {
    g += `<line class="grid" x1="${m * k}" y1="-50" x2="${m * k}" y2="50"/><line class="grid" x1="-50" y1="${m * k}" x2="50" y2="${m * k}"/>`;
  }
  g += `<line class="ax" x1="0" y1="-50" x2="0" y2="50"/><line class="ax" x1="-50" y1="0" x2="50" y2="0"/>`;
  g += `<text x="0" y="-46">forward · grid ${stepM} m</text>`;
  if (FM.leader != null) g += `<path d="M0,-4 L3,3 L0,1.6 L-3,3 Z" fill="${color(FM.leader)}" stroke="currentColor" stroke-width=".4"/><text x="0" y="7.5">${FM.leader} lead</text>`;
  for (const s of fol) {
    const o = FM.offsets[s] || [0, 0, 0];
    g += `<g><circle class="slot" data-slot="${s}" cx="${o[0] * k}" cy="${-o[1] * k}" r="3.2" fill="${color(s)}"/>` +
         `<text x="${o[0] * k}" y="${-o[1] * k + 1.1}">${s}</text>` +
         (o[2] ? `<text x="${o[0] * k}" y="${-o[1] * k + 6.5}" style="font-size:2.6px">${o[2] > 0 ? '+' : ''}${o[2]} m</text>` : '') + '</g>';
  }
  svg.innerHTML = g;
}
{ // dragging slots
  const svg = $('fmSvg');
  let drag = null;
  const toM = (e) => { const p = svg.createSVGPoint(); p.x = e.clientX; p.y = e.clientY;
    const q = p.matrixTransform(svg.getScreenCTM().inverse()); const k = 45 / fmScale;
    return [Math.round(q.x / k * 2) / 2, Math.round(-q.y / k * 2) / 2]; };
  svg.addEventListener('pointerdown', (e) => { const c = e.target.closest('[data-slot]'); if (!c) return;
    drag = +c.dataset.slot; c.classList.add('drag'); svg.setPointerCapture(e.pointerId); });
  svg.addEventListener('pointermove', (e) => { if (drag == null) return; const [r, f] = toM(e);
    const o = FM.offsets[drag] || [0, 0, 0]; o[0] = r; o[1] = f; FM.offsets[drag] = o;
    const k = 45 / fmScale; const c = svg.querySelector(`[data-slot="${drag}"]`);
    c.setAttribute('cx', r * k); c.setAttribute('cy', -f * k); c.nextSibling.setAttribute('x', r * k); c.nextSibling.setAttribute('y', -f * k + 1.1); });
  svg.addEventListener('pointerup', () => { if (drag == null) return; drag = null; renderFmTable(); drawFm(); });
}
function behRequest() {
  const fol = [...FM.followers].sort((a, b) => a - b);
  return { kind: $('behKind').value, leader: FM.leader, followers: fol, params: behParams(),
           offsets: Object.fromEntries(fol.map(s => [s, FM.offsets[s] || [0, 0, 0]])) };
}
function showProblems(p) {
  $('behMsg').innerHTML = p.length ? `<ul class="problems">${p.map(x => `<li>${esc(x)}</li>`).join('')}</ul>` : 'Ready to start.';
}
$('behCheck').onclick = async () => { const r = await call('beh_check', behRequest()); if (r.ok) showProblems(r.result.problems); };
$('behStart').onclick = () => {
  const q = behRequest();
  confirmBox(`Start ${q.kind} with ${S.byId[q.leader]?.name || 'Drone ' + q.leader} leading ${q.followers.length} follower(s)? ` +
    'Followers switch mode and fly to their slots. Keep every RC transmitter in hand.', async () => {
    $('behMsg').textContent = 'Starting…';
    const r = await call('beh_start', q);
    if (r.ok) r.result.started ? ($('behMsg').textContent = 'Running.') : showProblems(r.result.problems);
  }, 'Start');
};
function renderRuns() {
  const act = (S.runs || []).filter(r => ['starting', 'running', 'holding'].includes(r.state));
  const done = (S.runs || []).filter(r => !act.includes(r)).slice(-2);
  const html = [...act, ...done].map(r => {
    const live = act.includes(r);
    return `<div class="run"><div class="top"><b>${esc(r.kind)}</b>
      ${live ? `<button class="danger sm" data-stop="${r.id}">Stop</button>` : `<span class="status done">${esc(r.state)}</span>`}</div>
      <div class="muted">Leader ${esc(S.byId[r.leader]?.name || r.leader)} · ${esc(r.state)}${r.reason ? ' · ' + esc(r.reason) : ''} · ${fmtT(r.running_s)}</div>
      ${r.followers.map(f => `<div><span class="dot" style="background:${color(f.sysid)}"></span> ${esc(S.byId[f.sysid]?.name || f.sysid)}:
        ${esc(f.state)}${f.reason ? ` (${esc(f.reason)})` : ''}${f.error_m != null && live ? ` · <span class="err">${f.error_m} m</span> from slot` : ''}</div>`).join('')}
    </div>`;
  }).join('');
  if ($('behRuns')._html !== html) { $('behRuns').innerHTML = html; $('behRuns')._html = html; }
}
$('behRuns').addEventListener('click', (e) => {
  const b = e.target.closest('[data-stop]'); if (!b) return;
  call('beh_stop', { id: b.dataset.stop });
});
const gRun = L.layerGroup().addTo(map);
function drawRunTargets() {
  gRun.clearLayers();
  for (const r of S.runs || []) {
    if (!['running', 'holding'].includes(r.state)) continue;
    for (const f of r.followers) {
      if (!f.target || f.state === 'dropped') continue;
      L.circleMarker([f.target[0], f.target[1]], { radius: 6, color: color(f.sysid), weight: 2, fill: false, dashArray: '3 3' })
        .bindTooltip(`Slot of ${S.byId[f.sysid]?.name || f.sysid}`).addTo(gRun);
    }
  }
}

/* ------------------------------------------------------------------ connections */
let connKind = 'serial', connTimer = null;
$('btnConn').onclick = () => { $('connDlg').showModal(); refreshConn(); connTimer = setInterval(refreshConn, 2000); };
$('connClose').onclick = () => $('connDlg').close();
$('connDlg').addEventListener('close', () => clearInterval(connTimer));
$('connRefresh').onclick = refreshConn;
const connHints = {
  serial: 'Plug in the ground radio of each SiK pair. ArduPilot\'s SiK port default is 57600 baud (SERIALx_BAUD = 57).',
  udp: 'For ESP32 DroneBridge in client mode (joined to your router): it sends to this computer on UDP 14550. Every drone can share one port.',
  tcp: 'For a DroneBridge or other bridge that runs a TCP server (DroneBridge uses port 5760). One connection per bridge.',
};
document.querySelectorAll('#connSeg button').forEach(b => b.onclick = () => {
  connKind = b.dataset.k;
  document.querySelectorAll('#connSeg button').forEach(x => x.classList.toggle('on', x === b));
  $('connSerial').hidden = connKind !== 'serial'; $('connUdp').hidden = connKind !== 'udp'; $('connTcp').hidden = connKind !== 'tcp';
  $('connHint').textContent = connHints[connKind];
});
$('connHint').textContent = connHints.serial;
async function refreshConn() {
  const r = await rpc('connections');
  if (!r.ok) return;
  const st = r.result;
  $('connRows').innerHTML = st.links.map(l => {
    const status = l.error ? `<span class="warn">${esc(l.error)}</span>` : l.age == null ? '<span class="muted">waiting for data</span>'
      : l.age < 3 ? `receiving · ${l.rx} packets` : `<span class="warn">quiet for ${l.age}s</span>`;
    return `<tr><td><b>${esc(l.name)}</b><div class="det">${esc(l.detail || l.kind)}${l.saved ? '' : ' · this session only'}</div></td>
      <td>${status}</td><td>${l.drones.length ? l.drones.map(s => `<span class="dot" style="background:${color(s)}"></span> ${s}`).join(' ') : '<span class="muted">none</span>'}</td>
      <td><button class="sm" data-rm="${esc(l.name)}">Disconnect</button></td></tr>`;
  }).join('') || '<tr><td colspan="4" class="muted">No connections.</td></tr>';
  const cur = $('connPort').value;
  $('connPort').innerHTML = st.ports.map(p => `<option value="${esc(p.device)}">${esc(p.device)} · ${esc(p.description)}${p.radio ? ' (radio?)' : p.autopilot ? ' (autopilot USB)' : ''}</option>`).join('')
    || '<option value="">No serial ports found</option>';
  if (st.ports.some(p => p.device === cur)) $('connPort').value = cur;
  if (!$('connBaud').options.length) $('connBaud').innerHTML = st.bauds.map(b => `<option ${b === 57600 ? 'selected' : ''}>${b}</option>`).join('');
}
$('connRows').addEventListener('click', (e) => {
  const b = e.target.closest('[data-rm]'); if (!b) return;
  confirmBox(`Disconnect ${b.dataset.rm}? Drones only on this link will drop out (they keep flying on their own failsafes).`,
    async () => { await call('conn_remove', { name: b.dataset.rm }); refreshConn(); }, 'Disconnect');
});
$('connAdd').onclick = async () => {
  const spec = connKind === 'serial' ? { kind: 'serial', device: $('connPort').value, baud: +$('connBaud').value }
    : connKind === 'udp' ? { kind: 'udp', port: +$('connUdpPort').value, target: $('connUdpTarget').value.trim() }
    : { kind: 'tcp', host: $('connHost').value.trim(), port: +$('connTcpPort').value };
  const r = await call('conn_add', { spec });
  if (r.ok) refreshConn();
};
}