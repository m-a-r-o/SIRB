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
    else if (m.type === 'layers') { S.layers = m.layers; renderLayers(); drawLayers(); renderDronePick(true); renderFleet(true); }
    else if (m.type === 'trails') { drawTrails(m.trails); drawPhotos(m.photos || {}); }
    else if (m.type === 'hello') { if (m.version) $('ver').textContent = 'v' + m.version; S.launchDefaults = m.launch_defaults || {}; S.missions = m.missions; S.cameras = m.cameras; S.commands = m.commands; S.behaviorTypes = m.behaviors || []; S.modes = m.modes || [];
      renderMissionTypes(); swarm.renderBehaviorTypes(); renderModes(); }
    else if (m.type === 'reply' && pending[m.id]) { pending[m.id](m); delete pending[m.id]; }
  };
  ws.onclose = () => {
    S.online=false;
    S.vehicles.forEach(v=>{v.connected=false; v.armed_known=false; v.flight_state='Disconnected'; v.takeoff_problem='Disconnected'; v.accuracy_m=null; v.heading_valid=false; v.raw_position=null; v.gps_track=null; v.position_problem='Disconnected';});
    renderFleet(true);
    updateMarkers();
    for (const res of Object.values(pending)) res({ok:false,error:'Connection lost.'});
    for (const key in pending) delete pending[key];
    swarm.disconnect(); renderStation(); altitude.update();
    addEvent({ level: 'error', text: 'Lost connection to swarmctl core, retrying…', t: Date.now() / 1000 }); setTimeout(connect, 1500); };
}
function rpc(op, args = {}) {
  if (ws.readyState !== WebSocket.OPEN) return Promise.resolve({ok:false,error:'Disconnected.'});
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
      gHomes = L.layerGroup().addTo(map), gDrones = L.layerGroup().addTo(map), gClusters = L.layerGroup().addTo(map);
const markers = {}, homes = {};
$('showTrails').onchange = (e) => e.target.checked ? [gTrails, gPhotos].forEach(l => map.addLayer(l)) : [gTrails, gPhotos].forEach(l => map.removeLayer(l));

function droneIcon(v) {
  const ring = v.excluded ? cssv('--danger') : v.paused ? cssv('--paused') : '#000';
  // Both vectors originate at the rotated nose. A wider track stays visible under aligned heading.
  const line=(angle,stroke,width)=>`<line transform="translate(0 -13) rotate(${angle-v.heading})"
    x1="0" y1="0" x2="0" y2="-23" stroke="${stroke}" stroke-width="${width}" stroke-linecap="round"/>`;
  const track=v.gps_track==null?'':line(v.gps_track,'#000',4);
  const heading=v.heading_valid?line(v.heading,'#ff8700',2.2):'';
  return L.divIcon({ className: 'drone-icon' , iconSize: [34, 44], iconAnchor: [17, 17], html:
    `<svg width="34" height="34" viewBox="-17 -17 34 34"><g transform="rotate(${v.heading})">
      ${track}${heading}
      <path d="M0,-13 L9,10 L0,5 L-9,10 Z" fill="${color(v.sysid)}" stroke="${ring}" stroke-width="${ring === '#000' ? 1.5 : 3}"/></g></svg>
     <div class="drone-label" style="margin-top:-6px;text-align:center">${v.sysid}</div>` });
}
function mapPoint(v) {
  if (!v) return null;
  if (v.lat!=null && v.lon!=null && v.position_age!=null && v.position_age<=3 && v.connected) return [v.lat,v.lon];
  return v.raw_position || (v.lat!=null && v.lon!=null ? [v.lat,v.lon] : null);
}
function positionLabel(v) {
  if (!mapPoint(v)) return 'No map position';
  if (!v.connected || v.position_age==null || v.position_age>3) return v.raw_position?'Raw GPS only':'Last known';
  return v.position_problem?'Estimate only':'On map';
}
function fitVehicles(vs) {
  const pts=vs.map(mapPoint).filter(Boolean);
  if(pts.length) {
    const overlay=$('altProfile')?.offsetHeight || 0;
    map.fitBounds(L.latLngBounds(pts),{paddingTopLeft:[45,85],
      paddingBottomRight:[45,overlay?Math.min(overlay+78,map.getSize().y-145):45],maxZoom:20});
  }
}
const accuracyRings=new Map();
let locatedIds=new Set();
function updateMarkers() {
  for (const v of S.vehicles) {
    if (homes[v.sysid] && v.home) homes[v.sysid].setLatLng(v.home);
    const pos=mapPoint(v);
    if (pos && v.accuracy_m && positionLabel(v)!=='Last known') {
      if (!accuracyRings.has(v.sysid)) accuracyRings.set(v.sysid,
        L.circle(pos,{radius:v.accuracy_m,color:color(v.sysid),weight:1,dashArray:'4 4',fillOpacity:.07,interactive:false}).addTo(map));
      accuracyRings.get(v.sysid).setLatLng(pos).setRadius(v.accuracy_m);
    }
    if (!pos) {
      if(markers[v.sysid]) {gDrones.removeLayer(markers[v.sysid]); delete markers[v.sysid];}
      continue;
    }
    const key = `${v.heading}|${v.heading_valid}|${v.gps_track}|${v.paused}|${!!v.excluded}`;
    let m = markers[v.sysid];
    if (!m) {
      m = markers[v.sysid] = L.marker(pos, { icon: droneIcon(v), zIndexOffset: 1000 }).addTo(gDrones);
      m.on('click', () => { if (!m._drag) focusDrone(v.sysid, false); });
      m.on('dragstart', () => { m._drag = true; map.closePopup(); });
      m.on('drag', (e) => dragLine(v.sysid, e.latlng));
      m.on('dragend', (e) => askMove(v.sysid, e.target.getLatLng(), m));
      m._key = key;
    } else {
      if (!m._drag) m.setLatLng(pos);
      if (m._key !== key) { m.setIcon(droneIcon(v)); m._key = key; }
    }
    m.getElement()?.classList.toggle('estimate',!!v.position_problem);
    const vectors=(v.heading_valid?' / Heading '+v.heading+' deg':'')+
      (v.gps_track==null?'':' / GPS track '+Math.round(v.gps_track)+' deg');
    m.bindTooltip(`${esc(v.name)} · ${positionLabel(v)} · ${v.mode} · ${v.alt} m${vectors}`, { direction: 'top', offset: [0, -14] });
    if (v.home && !homes[v.sysid]) {
      homes[v.sysid] = L.circleMarker(v.home, { radius: 4, color: color(v.sysid), weight: 2, fillOpacity: .2 }).addTo(gHomes);
    }
  }
  for (const [id, m] of Object.entries(markers)) {     // only the selected, flying drone can be dragged
    const on = +id === S.focus && canMove(S.byId[id]) === '';
    const z = +id === S.focus ? 3000 : 1000;              // the selected drone is always on top
    if (m.options.zIndexOffset !== z) m.setZIndexOffset(z);
    if (m.dragging && on !== m.dragging.enabled()) on ? m.dragging.enable() : m.dragging.disable();
    if (m._icon) m._icon.classList.toggle('movable', on);
    const label=m.getElement()?.querySelector('.drone-label');
    const role=swarm.draftRole(+id);
    if(label && label.dataset.role!==role) label.dataset.role=role;
  }
  for (const [id,ring] of accuracyRings) if (!S.byId[id]?.accuracy_m || !mapPoint(S.byId[id])) {
    ring.remove(); accuracyRings.delete(id);
  }
  for (const id of Object.keys(markers)) if (!S.byId[id]) { gDrones.removeLayer(markers[id]); delete markers[id]; }
  for (const id of Object.keys(homes)) if (!S.byId[id]?.home) { gHomes.removeLayer(homes[id]); delete homes[id]; }
  clusterMarkers();
  const visible=S.vehicles.filter(v=>v.connected && mapPoint(v) && positionLabel(v)!=='Last known');
  const ids=new Set(visible.map(v=>v.sysid));
  if (!S.tool && visible.length && (!S.fitted || visible.some(v=>!locatedIds.has(v.sysid)))) {
    fitVehicles(visible);
    S.fitted=true;
  }
  if(!S.tool) locatedIds=ids;
}
/* Big fleets zoomed out: drones closer than ~34 px on screen merge into one numbered bubble, ringed by the
   worst state inside it. Small fleets (12 or fewer), the selected drone and anything being dragged never merge. */
const CLUSTER_PX = 30, CLUSTER_MIN = 13, CLUSTER_MAX_ZOOM = 17;   // zoomed in closer than this, never merge
function clusterMarkers() {
  gClusters.clearLayers();
  const vs = S.vehicles.filter(v => markers[v.sysid]);
  const all = vs.length >= CLUSTER_MIN && map.getZoom() <= CLUSTER_MAX_ZOOM;
  const groups = [];
  for (const v of [...vs].sort((a, b) => rank(a) - rank(b) || a.sysid - b.sysid)) {
    const m = markers[v.sysid];
    if (!all || v.sysid === S.focus || m._drag) { groups.push({ pt: null, ids: [v.sysid] }); continue; }
    const pt = map.latLngToLayerPoint(m.getLatLng());
    const g = groups.find(c => c.pt && c.pt.distanceTo(pt) < CLUSTER_PX);
    if (g) g.ids.push(v.sysid); else groups.push({ pt, ids: [v.sysid] });
  }
  for (const g of groups) {
    const single = g.ids.length === 1;
    for (const id of g.ids) {
      const m = markers[id], want = single;
      if (want && !gDrones.hasLayer(m)) gDrones.addLayer(m);
      if (!want && gDrones.hasLayer(m)) gDrones.removeLayer(m);
    }
    if (single) continue;
    const members = g.ids.map(id => S.byId[id]);
    const bad = members.filter(v => problemsOf(v).length).length, paused = members.filter(v => v.paused).length;
    const cls = bad ? 'bad' : paused ? 'paused' : 'ok';
    const ll = L.latLngBounds(members.map(mapPoint));
    const c = L.marker(ll.getCenter(), { icon: L.divIcon({ className: 'cluster ' + cls, html: `<span>${g.ids.length}</span>`, iconSize: [34, 34], iconAnchor: [17, 17] }),
                                         keyboard: false, zIndexOffset: 2000 }).addTo(gClusters);
    c.bindTooltip(`${g.ids.length} drones: ${members.slice(0, 8).map(v => esc(v.name)).join(', ')}${g.ids.length > 8 ? '…' : ''}`
      + (bad ? `<br>${bad} with a problem` : '') + (paused ? `<br>${paused} paused` : ''), { direction: 'top', offset: [0, -16] });
    c.on('click', () => map.fitBounds(ll.pad(0.5), { maxZoom: Math.max(map.getZoom() + 2, CLUSTER_MAX_ZOOM + 1) }));
  }
}
map.on('zoomend', clusterMarkers);
const gPhotos = L.layerGroup().addTo(map), photoDots = L.canvas({ padding: .3 });
let photoKey = '';
function drawPhotos(photos) {
  const key = Object.entries(photos).map(([id, p]) => id + ':' + p.length + ':' + p.at(-1)).join();
  if (key === photoKey) return;
  photoKey = key;
  gPhotos.clearLayers();
  for (const [id, pts] of Object.entries(photos))
    for (const p of pts) L.circleMarker(p, { renderer: photoDots, radius: 2.5, color: '#000', weight: .7, fillColor: color(+id), fillOpacity: 1, interactive: false }).addTo(gPhotos);
}
function drawTrails(trails) {
  gTrails.clearLayers();
  for (const [id, pts] of Object.entries(trails)) {
    if (pts.length > 1) L.polyline(pts, { color: color(+id), weight: 1.5, opacity: .6 }).addTo(gTrails);
  }
}

/* drag-to-move (DJI-style "tap to fly", with a confirm step) */
const HOLDABLE = ['LOITER', 'GUIDED', 'BRAKE', 'POSHOLD', 'RTL'];
function canMove(v) {
  if (!v) return 'no drone';
  if (!v.connected) return 'no link';
  if (v.position_problem) return v.position_problem;
  if (v.flight_state!=='Flying') return 'Flight not confirmed';
  if (v.mode === 'AUTO') return 'flying a mission: Pause it first';
  if (!HOLDABLE.includes(v.mode)) return `in ${v.mode}`;
  const run = (S.runs || []).find(r => r.state !== 'stopped' && r.leader !== v.sysid && (r.followers || []).some(f => f.sysid === v.sysid && f.state !== 'dropped'));
  if (run) return 'following a leader: move the leader instead';
  return '';
}
let gDrag = null;
function dragLine(id, ll) {
  const v = S.byId[id];
  if (!v) return;
  if (!gDrag) gDrag = L.polyline([], { color: color(id), weight: 2, dashArray: '6 6', interactive: false }).addTo(map);
  gDrag.setLatLngs([[v.lat, v.lon], ll]);
}
function distM(a, b) {
  const R = 6371000, f1 = a[0] * Math.PI / 180, f2 = b[0] * Math.PI / 180;
  const df = f2 - f1, dl = (b[1] - a[1]) * Math.PI / 180;
  return 2 * R * Math.asin(Math.sqrt(Math.sin(df / 2) ** 2 + Math.cos(f1) * Math.cos(f2) * Math.sin(dl / 2) ** 2));
}
function askMove(id, ll, marker) {
  const v = S.byId[id];
  const done = () => {
    if (gDrag) { map.removeLayer(gDrag); gDrag = null; }
    if (marker) { marker._drag = false; const w = S.byId[id]; if (w && w.lat != null) marker.setLatLng([w.lat, w.lon]); }
  };
  const why = canMove(v);
  if (why) { done(); return addEvent({ level: 'warn', text: `Can't move ${v ? v.name : 'drone'}: ${why}`, t: Date.now() / 1000 }); }
  dragLine(id, ll);
  const d = distM([v.lat, v.lon], [ll.lat, ll.lng]);
  const back = v.mode === 'GUIDED' ? 'stays in GUIDED' : `holds in ${v.mode === 'RTL' ? 'LOITER' : v.mode} on arrival`;
  const html = `<div class="mvpop"><b>Move ${esc(v.name)} here?</b>
     <div class="muted">${d < 1000 ? Math.round(d) + ' m' : (d / 1000).toFixed(2) + ' km'} away · ${back}</div>
     <label class="inl">Altitude <input id="mvAlt" type="number" min="2" max="120" step="1" value="${Math.max(2, Math.round(v.alt))}" style="width:70px"> m</label>
     <div class="row" style="margin-top:8px"><button class="primary sm" id="mvGo">Move</button><button class="sm" id="mvCancel">Cancel</button></div></div>`;
  const pop = L.popup({ closeButton: false, autoPan: true, className: 'mvwrap' }).setLatLng(ll).setContent(html).openOn(map);
  map.once('popupclose', done);
  $('mvCancel').onclick = () => map.closePopup(pop);
  $('mvGo').onclick = async () => {
    $('mvGo').disabled = true;
    const r = await call('relocate', { sysid: id, lat: ll.lat, lon: ll.lng, alt: parseFloat($('mvAlt').value) });
    map.closePopup(pop);
    if (r.ok) addEvent({ level: 'info', text: `${v.name}: moving ${r.result.distance_m} m`, t: Date.now() / 1000 });
  };
  $('mvAlt').onkeydown = (e) => { if (e.key === 'Enter') $('mvGo').click(); };
  setTimeout(() => $('mvGo') && $('mvGo').focus(), 0);
}
function startMove(id) {
  const why = canMove(S.byId[id]);
  if (why) return addEvent({ level: 'warn', text: `Can't move ${S.byId[id]?.name}: ${why}`, t: Date.now() / 1000 });
  setTool({ k: 'move', id });
}

/* ------------------------------------------------------------------ fleet list */
const rows = {};
function problemsOf(v) {
  const p = [];
  if (!v.connected) p.push('no link');
  if (v.excluded) p.push(v.excluded);
  if (v.flight_state==='State unknown') p.push('State unknown');
  if (v.connected && v.prearm_ok === false && !v.armed) p.push('pre-arm failing');
  if (v.connected && v.position_problem) p.push(v.position_problem);
  if (battLow(v)) p.push('battery low');
  if (v.failsafes && v.failsafes.bad) p.push('unsafe failsafe settings');
  return p;
}
// Battery is shown per cell (LiPo). Under 3.5 V a cell is low. Falls back to % with no voltage.
const CELL_LOW = 3.5;
const battLow = v => v.cell_v != null ? v.cell_v < CELL_LOW : v.battery != null && v.battery < 30;
const cellTxt = v => v.cell_v != null ? v.cell_v.toFixed(2) + ' V/cell' : v.battery != null ? v.battery + '%' : '?';
const cellPct = v => v.cell_v != null ? Math.max(0, Math.min(100, (v.cell_v - 3.3) / 0.9 * 100)) : Math.max(0, Math.min(100, +v.battery || 0));
const isFlying = v => ['Flying','Taking off','Landing'].includes(v.flight_state);
const onGround = v => ['Grounded','Armed'].includes(v.flight_state);
S.fleetFilter = 'all'; S.fleetQuery = ''; S.fleetGroup = '';
function fleetMatch(v) {
  const q = S.fleetQuery.trim().toLowerCase();
  if (q && !(v.name.toLowerCase().includes(q) || String(v.sysid) === q || (v.group || '').toLowerCase().includes(q))) return false;
  if (S.fleetGroup && v.group !== S.fleetGroup) return false;
  const f = S.fleetFilter;
  return f === 'all' || (f === 'problems' && problemsOf(v).length > 0) || (f === 'flying' && isFlying(v))
    || (f === 'paused' && v.paused) || (f === 'ground' && onGround(v));
}
function renderFleetSummary() {
  const vs = S.vehicles, n = vs.length;
  const linked = vs.filter(v => v.connected).length, fly = vs.filter(isFlying).length;
  const prob = vs.filter(v => problemsOf(v).length).length, paused = vs.filter(v => v.paused).length;
  const bats = vs.map(v => v.cell_v).filter(b => b != null);
  const avg = bats.length ? (bats.reduce((a, b) => a + b, 0) / bats.length).toFixed(2) : null;
  const low = bats.length ? Math.min(...bats) : null;
  const html = !n ? '' : `<b>${n}</b> drone${n === 1 ? '' : 's'} · <b>${linked}</b> linked · <b>${fly}</b> flying`
    + (paused ? ` · <b>${paused}</b> paused` : '')
    + ` · <span class="${prob ? 'bad' : ''}"><b>${prob}</b> problem${prob === 1 ? '' : 's'}</span>`
    + (avg != null ? ` · cells avg <b>${avg} V</b>, lowest <b class="${low < CELL_LOW ? 'bad' : ''}">${low.toFixed(2)} V</b>` : '');
  if ($('fleetSum')._html !== html) { $('fleetSum').innerHTML = html; $('fleetSum')._html = html; }
  const counts = { all: n, problems: prob, flying: fly, paused, ground: vs.filter(onGround).length };
  document.querySelectorAll('#fleetFilter button').forEach(b => {
    const t = `${b.textContent.replace(/ \(\d+\)$/, '')}${b.dataset.f === 'all' ? '' : ` (${counts[b.dataset.f]})`}`;
    if (b.textContent !== t) b.textContent = t;
    b.classList.toggle('alert', b.dataset.f === 'problems' && prob > 0);
  });
  const gs = Object.keys(S.groups).sort();
  const gh = '<option value="">All groups</option>' + gs.map(g => `<option ${g === S.fleetGroup ? 'selected' : ''}>${esc(g)}</option>`).join('');
  if ($('fleetGroup')._html !== gh) { $('fleetGroup').innerHTML = gh; $('fleetGroup')._html = gh; }
  $('fleetGroup').hidden = !gs.length;
  // the search box and filters only matter once the list is longer than the screen
  document.querySelector('.fleettools').classList.toggle('small', n <= 6);
}
$('fleetSearch').addEventListener('input', () => { S.fleetQuery = $('fleetSearch').value; renderFleet(); });
$('fleetSearch').addEventListener('keydown', (e) => {
  if (e.key !== 'Enter') return;
  const v = S.vehicles.find(fleetMatch);
  if (v) focusDrone(v.sysid, true);
});
document.querySelectorAll('#fleetFilter button').forEach(b => b.onclick = () => {
  S.fleetFilter = b.dataset.f;
  document.querySelectorAll('#fleetFilter button').forEach(x => x.classList.toggle('on', x === b));
  renderFleet();
});
$('fleetGroup').onchange = () => { S.fleetGroup = $('fleetGroup').value; renderFleet(); };
function rank(v) {
  if (!v.connected || v.excluded) return 0;
  if (battLow(v)) return 1;
  if (v.paused) return 2;
  return 3;
}
function linkChips(v) {
  return Object.entries(v.links).map(([n, l]) => {
    const r = l.radio;
    const sig = r ? (r.src === 'sik' ? `, signal ${Math.round(Math.min(r.rssi, r.remrssi))} dBm, fade margin ${Math.round(Math.min(r.margin, r.remmargin))} dB`
                                     : r.rssi != null ? `, signal ${Math.round(r.rssi)} dBm` : '') : '';
    const weak = r && (r.src === 'sik' ? Math.min(r.margin, r.remmargin) < 10 : r.rssi != null && r.rssi < -75);
    const cls = l.age > 5 ? 'dead' : l.age > 2 || l.loss >= 5 || weak ? 'stale' : '';
    return `<span class="lk ${cls}" data-tip="${esc(n)}|Last heard ${l.age} s ago, ${l.loss}% lost in the last 10 s${sig}.">${esc(n)}</span>`;
  }).join('');
}
function rowHtml(v) {
  const problems = problemsOf(v).filter(p => !['battery low','pre-arm failing','State unknown','unsafe failsafe settings'].includes(p));
  return `<input type="checkbox" data-sel="${v.sysid}" ${S.selected.has(v.sysid) ? 'checked' : ''} aria-label="Select ${esc(v.name)}">
    <span class="dot" style="background:${color(v.sysid)}"></span>
    <span class="name">${esc(v.name)}${v.group ? ` <span class="muted">· ${esc(v.group)}</span>` : ''}</span>
    <span class="row"><span class="badge ${esc(v.mode)}">${esc(v.mode)}</span>${v.armed_known && v.armed ? '<span class="badge armed">ARMED</span>' : ''}</span>
    <div class="sub">
      <span data-tip="Battery|Per-cell voltage${v.cells ? ' (' + v.cells + 'S pack, ' + v.voltage + ' V)' : ''}. Under ${CELL_LOW} V is low."><span class="batt"><i class="${battLow(v) ? 'low' : ''}" style="width:${cellPct(v)}%"></i></span> <b>${cellTxt(v)}</b></span>
      <span>alt <b>${v.alt}</b> m</span><span>sats <b>${v.sats===255?'–':v.sats}</b></span><span>${positionLabel(v)}</span>
      <b>${esc(v.flight_state)}</b>
      ${v.armed_known && !v.armed ? '<span>Disarmed</span>' : ''}
      ${v.accuracy_m ? '<span>GPS accuracy '+v.accuracy_m.toFixed(1)+' m</span>' : ''}
      ${linkChips(v)}
      ${(fs => fs ? `<span class="fsChip fs-${fs.cls}" data-tip="Failsafes|Open the drone (click its name) to see each setting.">${esc(fs.txt)}</span>` : '')(failsafeState(v))}
      <button type="button" data-messages="${v.sysid}" class="messageLink ${v.prearm_ok===false&&!v.armed?'warn':''}">${v.connected && v.prearm_ok===false && !v.armed?'Pre-arm failing':'Messages'}</button>
      ${v.task_state ? `<span>task <b>${v.excluded ? 'left plan' : esc(v.task_state.replace('_', ' '))}</b></span>` : ''}
      ${v.paused ? '<span class="pausedtxt">PAUSED</span>' : ''}
      ${problems.length ? `<span class="warn">${esc(problems.join(' · '))}</span>` : ''}
    </div>`;
}
let messageId, messageVersion, messageRequest=0;
function openMessages(id) {
  messageId=id;
  messageVersion=null;
  $('messageList').textContent=S.online?'Loading messages…':'Ground station disconnected';
  $('vehicleMessages').showModal();
  updateMessages();
}
async function updateMessages() {
  if (!$('vehicleMessages').open) return;
  const v=S.byId[messageId];
  $('messageTitle').textContent=(v?.name || 'Drone '+messageId)+' · Messages';
  $('messageStatus').textContent=(v?.connected ? v.takeoff_problem || v.flight_state : 'Disconnected')+' · Latest 50, newest first';
  if (!v || !S.online || messageVersion===v.message_version) return;
  const request=++messageRequest;
  messageVersion=v.message_version;
  const reply=await rpc('vehicle_messages',{sysid:messageId});
  if (request!==messageRequest || !$('vehicleMessages').open) return;
  const box=$('messageList'), top=box.scrollTop, height=box.scrollHeight;
  if (!reply.ok) {box.textContent=reply.error; return;}
  const levels=['Emergency','Alert','Critical','Error','Warning','Notice','Info','Debug'];
  box.innerHTML=reply.result.map(m=>{
    const stamp=new Date(m.time*1000).toLocaleTimeString();
    return `<article class="${m.severity<=4?'issue':''}"><small>${esc(stamp)} · ${levels[m.severity]||'Message'}</small>${esc(m.text)}</article>`;
  }).join('') || '<article>No messages received yet. Waiting for the flight controller.</article>';
  box.scrollTop=top ? top+box.scrollHeight-height : 0;
}
function renderFleet(force) {
  updateMessages();
  if (force) for (const r of Object.values(rows)) r._html = '';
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
    r.hidden = !fleetMatch(v) && S.focus !== v.sysid;
  }
  const shown = sorted.filter(v => fleetMatch(v)).length;
  $('fleetNone').hidden = !S.vehicles.length || shown > 0;
  $('fleetNone').textContent = 'No drone matches. Clear the search or pick All.';
  renderFleetSummary();
  for (const id of Object.keys(rows)) if (!S.byId[id]) { rows[id].remove(); delete rows[id]; list._order = ''; }
  const order = sorted.map(v => v.sysid).join(',');
  if (list._order !== order) { for (const v of sorted) list.appendChild(rows[v.sysid]); list._order = order; }
  $('fleetCount').textContent = `${S.vehicles.filter(v => v.connected).length}/${S.vehicles.length} connected`;
}
$('vlist').addEventListener('click', (e) => {
  const messages=e.target.closest('[data-messages]');
  if (messages) return openMessages(+messages.dataset.messages);
  const cb = e.target.closest('[data-sel]');
  if (cb) { const id = +cb.dataset.sel; cb.checked ? S.selected.add(id) : S.selected.delete(id); renderScope(); chooseScope("sel"); renderDronePick(true, true); return; }
  const row = e.target.closest('.v');
  if (row) focusDrone(+row.dataset.id, true);
});
$('selAll').onclick = () => { S.vehicles.filter(fleetMatch).forEach(v => S.selected.add(v.sysid)); for (const r of Object.values(rows)) r._html = ''; renderFleet(); renderScope(); chooseScope("sel"); renderDronePick(true, true); };
$('selNone').onclick = () => { S.selected.clear(); for (const r of Object.values(rows)) r._html = ''; renderFleet(); renderScope(); chooseScope("sel"); renderDronePick(true, true); };
$('setGroup').onclick = () => {
  const g = $('groupName').value.trim();
  if (!g || !S.selected.size) return addEvent({ level: 'warn', text: 'Select drones and type a group name first', t: Date.now() / 1000 });
  call('set_group', { ids: [...S.selected], group: g });
};
$('ungroup').onclick = () => S.selected.size && call('set_group', { ids: [...S.selected], group: '' });

function focusDrone(id, pan) {
  S.focus = S.focus === id && pan ? null : id;
  const v = S.byId[id];
  if (S.focus && v) {
    chooseScope('d:'+id);
    if(pan && mapPoint(v)) map.setView(mapPoint(v),Math.max(19,map.getZoom()));
  }
  renderDetail(true);
  renderFleet();
}
// Failsafe settings check (swarmctl/failsafes.py): read from the drone, never changed by swarmctl.
function failsafeState(v) {
  const f = v.failsafes;
  if (!f || !f.items) return f && f.reading ? { cls: '', txt: 'Failsafes: reading…' } : null;
  if (f.bad) return { cls: 'bad', txt: 'Failsafes: ' + f.bad + ' unsafe' };
  if (f.check) return { cls: 'check', txt: 'Failsafes: ' + f.check + ' to check' };
  return { cls: 'ok', txt: 'Failsafes OK' };
}
function failsafeHtml(v) {
  const f = v.failsafes;
  const rows = f && f.items ? f.items.map(i => `<li class="fs-${i.level}"><b>${i.level === 'ok' ? '✓' : i.level === 'bad' ? '✗' : '!'}</b>
      <span>${esc(i.text)}</span><code>${esc(i.param)} = ${i.value == null ? '?' : esc(String(+i.value.toFixed(2)))}</code></li>`).join('')
    : `<li class="muted">${f && f.reading ? 'Reading from the drone…' : 'Not read yet.'}</li>`;
  const when = f && f.time ? ' · read ' + new Date(f.time * 1000).toLocaleTimeString() : '';
  return `<div class="failsafes"><div class="row"><strong>Failsafe settings</strong><span class="muted">${when}</span>
      <button class="sm" data-failsafes="${v.sysid}" ${f && f.reading ? 'disabled' : ''} data-tip="Recheck|Reads the failsafe parameters from the drone again. swarmctl never changes them: set them in Mission Planner.">Recheck</button></div>
    <ul>${rows}</ul></div>`;
}
document.addEventListener('click', async e => {
  const b = e.target.closest('[data-failsafes]');
  if (!b) return;
  b.disabled = true; b.textContent = 'Reading…';
  try { await call('check_failsafes', { sysid: +b.dataset.failsafes }); } finally { renderDetail(false); }
});
function renderDetail(full) {
  const d = $('detail');
  const v = S.byId[S.focus];
  if (!v) { d.hidden = true; return; }
  d.hidden = false;
  const dHome = v.home && v.lat != null ? distM(v.home, [v.lat, v.lon]) : null;
  const why = canMove(v);
  const info = `<div id="dgrid"><div class="hud">
      <div><b>${v.alt}</b><span>alt m</span></div><div><b>${v.groundspeed}</b><span>speed m/s</span></div>
      <div class="${battLow(v) ? 'low' : ''}"><b>${v.cell_v != null ? v.cell_v.toFixed(2) : '–'}</b><span>V / cell</span></div>
      <div><b>${dHome == null ? '–' : Math.round(dHome)}</b><span>from home m</span></div>
      <div class="${v.gps_fix < 3 ? 'low' : ''}"><b>${v.sats}</b><span>${v.gps_fix >= 3 ? 'GPS sats' : 'no GPS fix'}</span></div></div>
    <p class="hint movehint">${why ? `Drag to move: not now (${esc(why)})` : '<b>Drag the drone on the map</b> to move it, or use Move…'}</p>
    <div class="grid">
      <span>System ID</span><span>${v.sysid}</span><span>Mode</span><span>${esc(v.mode)}${v.paused_from ? ` (paused from ${esc(v.paused_from)})` : ''}</span>
      <span>Battery</span><span>${v.cell_v != null ? v.cell_v.toFixed(2) + ' V/cell · ' : ''}${v.voltage ?? '?'} V${v.cells ? ' (' + v.cells + 'S, estimated)' : ''}</span><span>GPS</span><span>fix ${v.gps_fix}, ${v.sats} sats</span>
      <span>Speed</span><span>${v.groundspeed} m/s</span><span>Mission item</span><span>${v.mission_seq}${v.mission_total ? ' / ' + v.mission_total : ''}</span>
      <span>Last message</span><span>${esc(v.text)}</span></div>${failsafeHtml(v)}</div>`;
  if (!full && $('dgrid')) { $('dgrid').outerHTML = info; return; }
  d.innerHTML = `<div class="row" style="justify-content:space-between"><h2><span class="dot" style="display:inline-block;width:10px;height:10px;border-radius:50%;background:${color(v.sysid)}"></span> ${esc(v.name)}</h2>
      <button class="sm" id="dClose">Close</button></div>${info}
    <div class="row" style="margin-top:8px">
      <input id="dName" value="${esc(v.name)}" aria-label="Name" style="flex:1">
      <input id="dEnd" type="number" min="1" step="1" value="${esc(v.profile.endurance_min ?? '')}" placeholder="Flight time (min)" data-tip="Flight time|Minutes this drone can fly. In a split survey, drones with more get bigger cells." style="width:130px">
      <button class="sm" id="dSave">Save</button>
    </div>`;

  $('dClose').onclick = () => { S.focus = null; renderDetail(true); renderFleet(); };
  $('dSave').onclick = () => {
    call('rename', { sysid: v.sysid, name: $('dName').value.trim() });
    const e = parseFloat($('dEnd').value);
    call('set_profile', { sysid: v.sysid, profile: { endurance_min: isFinite(e) ? e : null } });
  };

}

/* ------------------------------------------------------------------ scope + emergency */
function chooseScope(key) {
  const sel=$('scope');
  if (![...sel.options].some(o=>o.value===key)) return;
  sel.value=key;
  sel.dispatchEvent(new Event('change'));
}
$('stationScope').onchange=()=>chooseScope($('stationScope').value);
$('scope').addEventListener('change',()=>{
  S.focus=$('scope').value.startsWith('d:') ? +$('scope').value.slice(2) : null;
  $('commandResult').textContent='';
  renderScope();
  renderDetail(true);
  renderFleet();
});
$('goStation').onclick=()=>{
  if ($('fleet').hidden) $('toggleFleet').click();
  $('stationScope').focus();
  $('station').scrollIntoView({block:'nearest'});
};
$('locate').onclick=()=>fitVehicles(target().ids.map(id=>S.byId[id]));
$('quickMove').onclick=()=>{
  const {ids}=target();
  if (ids.length===1) startMove(ids[0]);
  else $('btnFlyHere').click();
};
for (const action of ['Pause','Rtl','Land','Resume']) {
  $('quick'+action).onclick=()=>$('btn'+action).click();
}
function simulated(id) { return !!S.sim?.sysids.includes(id); }
function takeoffBlock(ids, wanted=scopeIds(scope())) {
  if (!S.online) return 'Waiting for the ground station';
  if (!ids.length) return S.vehicles.length?'Select recipients':'Connect a drone or start a simulation';
  if (ids.length!==wanted.length) return 'A recipient is missing. Review the selection.';
  if (ids.some(simulated) && !ids.every(simulated)) return 'Select live or simulated drones separately';
  if (!$('toAlt').value || !$('toAlt').checkValidity()) return 'Enter a height from 2 to 120 m';
  const blocked=ids.filter(id=>S.byId[id].takeoff_problem);
  if (!blocked.length) return '';
  if (ids.every(id=>S.byId[id].task_state==='uploaded')) return 'Mission written. Use Launch in Plans.';
  if (blocked.length===ids.length && ids.every(id=>S.byId[id].takeoff_problem==='already flying')) return ids.length===1?'Airborne':'All selected drones airborne';
  const id=blocked[0];
  const v=S.byId[id];
  return '#'+id+' '+v.takeoff_problem+(v.prearm_reason?' · '+v.prearm_reason:'')+(blocked.length>1?' (+'+(blocked.length-1)+' more)':'');
}
function renderStation() {
  const {ids}=target(), block=takeoffBlock(ids);
  if (S.lastRecipients!==ids.join()) {
    S.lastRecipients=ids.join();
    $('commandResult').textContent='';
  }
  $('readiness').textContent=S.launchPending?'Takeoff in progress':block ||
    (ids.every(simulated)?'Simulation':'Live')+' / '+ids.length+' selected. Confirm to arm and climb.';
  const problemId=ids.find(id=>S.byId[id]?.takeoff_problem);
  $('stationMessages').hidden=!problemId;
  if (problemId) $('stationMessages').onclick=()=>openMessages(problemId);
  $('btnTakeoff').disabled=!!block || !!S.launchPending;
  $('locate').disabled=!ids.some(id=>mapPoint(S.byId[id]));
  for (const key of ['quickPause','quickRtl','quickLand','btnMode','btnDisarm']) {
    $(key).disabled=!S.online || !ids.length;
  }
  $('quickResume').disabled=!S.online || !ids.some(id=>S.byId[id].paused || S.byId[id].excluded);
  $('quickMove').disabled=$('btnFlyHere').disabled=!S.online || !ids.length ||
    ids.some(id=>!!canMove(S.byId[id]));
}
// The Swarm tab's take-off step shows the same height: one value, two places to type it.
$('toAlt').oninput=()=>{ $('swAlt').value=$('toAlt').value; renderStation(); };

function renderScope() {
  const sel = $('scope'), cur = sel.value || 'fleet';
  const opts = [['fleet', `Whole fleet (${S.vehicles.length})`],
    ...Object.entries(S.groups).map(([g, ids]) => [`g:${g}`, `Group ${g} (${ids.length})`]),
    ['sel', `Checked drones (${S.selected.size})`],
    ...S.vehicles.map(v=>['d:'+v.sysid,`${v.name} (#${v.sysid})`])];
  if(cur.startsWith('d:') && !S.byId[cur.slice(2)]) opts.push([cur,'Drone #'+cur.slice(2)+' (gone)']);
  // a group that vanished stays selected and visibly gone: never silently widen to the fleet
  if (cur.startsWith('g:') && !S.groups[cur.slice(2)]) opts.push([cur, `Group ${cur.slice(2)} (gone)`]);
  const html = opts.map(([v, t]) => `<option value="${esc(v)}">${esc(t)}</option>`).join('');
  if (sel._html !== html) { sel.innerHTML = html; sel._html = html; sel.value = cur; if (sel.value !== cur) sel.value = 'fleet'; $('stationScope').innerHTML=html; }
  $('stationScope').value=sel.value;
  renderStation();
}
function scope() {
  const v = $('scope').value || 'fleet';
  if (v.startsWith('d:')) return {type:'drones',ids:[+v.slice(2)]};
  if (v === 'sel') return { type: 'drones', ids: [...S.selected] };
  if (v.startsWith('g:')) return { type: 'drones', ids: [...(S.groups[v.slice(2)] || [])] };
  return { type: 'fleet' };
}
function scopeIds(sc) {
  if (sc.type === 'drones') return sc.ids;
  if (sc.type === 'group') return S.groups[sc.name] || [];
  return S.vehicles.map(v => v.sysid);
}
/* the target frozen into explicit ids, so a confirm dialog acts on exactly the drones it named */
function target() {
  const ids = scopeIds(scope()).filter(id => S.byId[id]).sort((a, b) => a - b);
  const names = ids.map(id => S.byId[id].name+' (#'+id+')');
  const list = names.join(', ');
  return { scope: { type: 'drones', ids }, ids, label: $('scope').value.startsWith('d:') ? list : `${scopeLabel()}: ${list}` };
}
function needTarget(t, what) {
  if (t.ids.length) return true;
  addEvent({ level: 'warn', t: Date.now() / 1000, text: `${what}: the command target has no drones. Check some drones or pick another target.` });
  return false;
}
function targetLabel() { return target().label; }
function pauseScope() {
  const sc = target().scope;
  if (sc.type === 'drones' && !sc.ids.length) return needTarget({ ids: [] }, 'Pause');
  call('pause', { scope: sc });
}
$('btnPause').onclick = pauseScope;
$('btnResume').onclick = () => openResume(target().scope);
const returnHome = t => { if (needTarget(t, 'RTL')) confirmBox(`Return to launch (${t.label}): each flies home at its own RTL altitude and lands.`, () => call('rtl', { scope: t.scope })); };
const landHere = t => { if (needTarget(t, 'Land')) confirmBox(`Land where they are now: ${t.label}?`, () => call('land', { scope: t.scope })); };
$('btnRtl').onclick = () => returnHome(target());
$('btnLand').onclick = () => landHere(target());
document.addEventListener('keydown', (e) => {
  if (e.code === 'Space' && !e.target.closest('input,select,textarea,button,dialog')) { e.preventDefault(); pauseScope(); }
  if (e.key === 'Escape' && S.tool && !e.target.closest('dialog')) setTool(null);
  if (e.key === 'Enter' && S.tool?.k === 'draw' && !e.target.closest('input,select,textarea,button,dialog')) finishDraw();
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
let confirmNo = null;
function confirmBox(msg, cb, okText = 'OK', onNo = null) {
  $('confirmMsg').textContent = msg; $('confirmYes').textContent = okText; confirmCb = cb; confirmNo = onNo; $('confirmDlg').showModal();
}
$('confirmNo').onclick = () => $('confirmDlg').close();
$('confirmYes').onclick = () => { const cb = confirmCb; confirmCb = null; confirmNo = null; $('confirmDlg').close(); cb && cb(); };
$('confirmDlg').addEventListener('close', () => { const n = confirmNo; confirmNo = null; confirmCb = null; n && n(); });

/* ------------------------------------------------------------------ snapshot */
let tick = 0;
function onSnapshot(m) {
  S.online=true;
  S.sim=m.sim;
  tick++;
  S.vehicles = m.vehicles;
  S.byId = Object.fromEntries(m.vehicles.map(v => [v.sysid, v]));
  S.groups = m.groups;
  S.progress = m.progress;
  S.uploads = m.uploads || {};
  S.routes = m.routes || {};
  S.links = m.links;
  renderHealth(m.links);
  renderFleet();
  renderScope();
  updateMarkers();
  refreshPlanningPositions();
  if (tick % 3 === 0) { renderDetail(false); updateProgress(); } else updateUploads();
  if (tick % 5 === 0) renderDronePick();
  const ids = new Set(scopeIds(scope()));
  const anyPaused = S.vehicles.some(v => ids.has(v.sysid) && (v.paused || (v.excluded && v.task)));
  $('btnResume').hidden = !anyPaused;
  for (const e of m.events || []) addEvent(e);
  if (m.sim) renderSim(m.sim);
  S.runs = m.behaviors || [];
  S.moves = m.moves || {};
  drawRunTargets();
  drawTargets();
  swarm.update();
  altitude.update();
}

/* ------------------------------------------------------------------ events */
for (const [button, region, text] of [['toggleFleet','fleet','fleet'],['togglePanel','plan','panel'],['toggleLog','log','events']]) {
  $(button).onclick=()=>{
    const hide=!$(region).hidden;
    $(region).hidden=hide;
    document.body.classList.toggle('hide-'+region,hide);
    $(button).textContent=(hide?'Show ':'Hide ')+text;
    $(button).setAttribute('aria-expanded',String(!hide));
    if(region==='log') $('log').scrollTop=$('log').scrollHeight;
    map.invalidateSize();
  };
}
document.body.classList.add('hide-log');
function addEvent(e) {
  const box = $('events');
  const d = document.createElement('div');
  d.className = `ev ${e.level}`;
  const t = new Date(e.t * 1000).toLocaleTimeString();
  d.textContent = `${t}  ${e.sysid ? `[${S.byId[e.sysid]?.name || 'Drone ' + e.sysid}] ` : ''}${e.text}`;
  box.appendChild(d);
  if(['warn','error'].includes(e.level)) {
    $('eventNotice').textContent=d.textContent;
    $('eventNotice').title=d.textContent;
  }
  $('toggleLog').textContent='Events ('+Math.min(300,box.children.length)+')';
  while (box.children.length > 300) box.firstChild.remove();
  $('log').scrollTop = $('log').scrollHeight;
}

/* ------------------------------------------------------------------ plan form */
const scrollForTab = {};
document.querySelectorAll('.tab').forEach(b => b.onclick = () => {
  const was = document.querySelector('.tab.on').dataset.tab;
  scrollForTab[was] = $('plan').scrollTop;
  document.querySelectorAll('.tab').forEach(x => x.classList.toggle('on', x === b));
  $('tab-layers').hidden = b.dataset.tab !== 'layers';
  $('tab-sim').hidden = b.dataset.tab !== 'sim';
  $('tab-new').hidden = b.dataset.tab !== 'new';
  $('tab-swarm').hidden = b.dataset.tab !== 'swarm';
  // leaving a tab cancels any map targeting; a half-drawn shape is kept and can be continued
  if (S.tool && !(S.tool.k === 'draw' && b.dataset.tab === 'new')) setTool(null);
  renderDraft();
  drawSimSpots();
  if (b.dataset.tab === 'swarm') swarm.visit();
  if (b.dataset.tab !== 'swarm') $('plan').scrollTop = scrollForTab[b.dataset.tab] || 0;   // swarm.visit() shows its open step
});
/* ================================================================== planner
   One draft at a time, kept in the browser until it is saved. Every edit bumps the draft's
   revision; previews are read-only server calls tagged with that revision, and a reply for an
   older revision is ignored. Save re-plans on the server from exactly what is on screen. */
const DRAFT_KEY = 'swarmctl.draft.v3';
/* type: null shows the picker. Area, drones and take-off are shared by every type; the rest is kept for each,
   so going back and picking another type loses nothing. */
function newDraft(keep) {
  return { v: 3, id: Math.random().toString(36).slice(2, 10), rev: 0, name: '', type: null, step: {}, drones: [], area: [], nofly: [], pending: null,
           grid: { ...(keep?.grid || {}) }, commands: [], plugin: { name: '', params: {} },
           route: JSON.parse(JSON.stringify(ROUTE_DEFAULTS)), launch: { ...(S.launchDefaults || {}) } };
}
S.draft = newDraft();
S.preview = null;            // { rev, grid } | { rev, layer } | { rev, error }
S.previewPending = 0;
function saveDraft() { try { localStorage.setItem(DRAFT_KEY, JSON.stringify(S.draft)); } catch (e) {} }
function draftHasWork(d = S.draft) { return d.route.points.length || d.area.length || d.nofly.length || d.pending || d.drones.length || d.name; }
(function loadDraft() {
  try {
    const d = JSON.parse(localStorage.getItem(DRAFT_KEY) || 'null');
    if (d && d.v === 3) { S.draft = Object.assign(newDraft(), d); return; }
    const o = JSON.parse(localStorage.getItem('swarmctl.draft.v2') || localStorage.getItem('swarmctl.draft') || 'null');
    if (o && Array.isArray(o.area)) S.draft = upgradeDraft(o, newDraft());
    ['swarmctl.draft.v2', 'swarmctl.draft'].forEach(k => localStorage.removeItem(k));
  } catch (e) {}
})();
/* put the draft into the form; called once the mission schema (hello) has arrived */
function applyDraftToForm() {
  const d = S.draft;
  if (!S.missions.length) return;
  if (d.type === 'plugin' && !S.missions.some(m => m.name === d.plugin.name)) d.type = null;     // its file is gone
  $('planName').value = d.name;
  renderParams();
  wizard.show();
  touch(true);
}
function touch(recompute = true) {
  $('draftStatus').hidden = true;
  if (recompute) S.draft.rev++;               // a name or an open step doesn't change the preview
  saveDraft();
  if (recompute) schedulePreview();
  renderPreviewBox();
}

/* -- form: name and plugin parameters ------------------------------------------------ */
$('planName').addEventListener('input', () => { S.draft.name = $('planName').value; touch(false); });
function renderMissionTypes() { applyDraftToForm(); }
function missionSchema() { return S.missions.find(x => x.name === S.draft.plugin.name); }
function paramField(p) {
  const v = S.draft.plugin.params[p.name];
  const off = p.name === 'trigger_distance';
  return `<label data-tip="${esc(p.label)}|${esc(p.help || '')}${p.min != null ? ` Minimum ${p.min}${p.unit ? ' ' + p.unit : ''}.` : ''}${p.max != null ? ` Maximum ${p.max}.` : ''}">${esc(p.label)}${p.unit ? ` (${esc(p.unit)})` : ''}
    <input data-p="${esc(p.name)}" type="${p.type === 'float' || p.type === 'int' ? 'number' : 'text'}" step="any"
      ${p.min != null ? `min="${p.min}"` : ''} ${p.max != null ? `max="${p.max}"` : ''}
      value="${esc(v ?? (p.default ?? ''))}" placeholder="${p.default == null ? 'auto' : off ? 'Off' : ''}"></label>`;
}
function renderParams() {
  const m = missionSchema();
  if (!m) return;
  const all = m.params.every(p => p.advanced);            // nothing marked as main: show the lot
  const main = m.params.filter(p => all || !p.advanced), more = all ? [] : m.params.filter(p => p.advanced);
  $('mtDesc').textContent = m.description;
  $('params').innerHTML = '<div class="pgrid">' + main.map(paramField).join('') + '</div>';
  $('paramsMore').innerHTML = '<div class="pgrid">' + more.map(paramField).join('') + '</div>';
  $('moreSet').hidden = !more.length;
  moreSummary();
}
function moreSummary() {
  const m = missionSchema();
  if (!m) return;
  const changed = m.params.filter(p => p.advanced && S.draft.plugin.params[p.name] != null && S.draft.plugin.params[p.name] !== '' && String(S.draft.plugin.params[p.name]) !== String(p.default ?? ''));
  $('moreSum').textContent = changed.length ? '· ' + changed.map(p => `${p.label} ${S.draft.plugin.params[p.name]}${p.unit ? ' ' + p.unit : ''}`).join(' · ') : '';
}
function onParamInput(e) {
  const i = e.target.closest('[data-p]');
  if (!i) return;
  S.draft.plugin.params[i.dataset.p] = i.value;
  moreSummary();
  touch();
}
$('params').addEventListener('input', onParamInput);
$('paramsMore').addEventListener('input', onParamInput);

/* -- take-off and landing ------------------------------------------------------------- */
const LO_FIELDS = { loGap: 'gap_s', loWave: 'wave_size', loWaveGap: 'wave_gap_s', loClear: 'clear_m' };
function renderLaunchUI() {
  const o = S.draft.launch = { ...(S.launchDefaults || {}), ...S.draft.launch }, route = S.draft.type === 'waypoints';
  // a formation climbs straight up and lands one at a time, so those two choices are made already
  $('loDist').hidden = $('loLandingW').hidden = route; $('rtLandNote').hidden = !route;
  const takeoff = route && o.takeoff === 'distance' ? 'gap' : o.takeoff;      // shown only: the grids keep their own choice
  $('loTakeoff').value = takeoff; $('loLanding').value = o.landing;
  for (const [id, k] of Object.entries(LO_FIELDS)) $(id).value = o[k] ?? '';
  $('loGapW').hidden = takeoff !== 'gap';
  $('loWaveW').hidden = $('loWaveGapW').hidden = takeoff !== 'waves';
  $('loClearW').hidden = takeoff !== 'distance';
}
['loTakeoff', 'loLanding', ...Object.keys(LO_FIELDS)].forEach(id => $(id).addEventListener('input', () => {
  const o = S.draft.launch;
  if (id === 'loTakeoff') o.takeoff = $('loTakeoff').value;
  o.landing = $('loLanding').value;
  for (const [i, k] of Object.entries(LO_FIELDS)) o[k] = $(i).value === '' ? S.launchDefaults?.[k] : +$(i).value;
  renderLaunchUI(); touch();
}));
function launchText(o, n) {
  if (n <= 1) return '';
  const t = { gap: `one every ${o.gap_s} s`, waves: `in waves of ${o.wave_size}, ${o.wave_gap_s} s apart`,
              distance: `each once the previous one is ${o.clear_m} m clear` }[o.takeoff];
  const l = { finish: 'each lands when done', queue: 'land one at a time', battery: 'land one at a time, lowest battery first' }[o.landing];
  return `Take off ${t}; ${l}.`;
}

/* -- drones for this plan (independent of the fleet checkboxes and the command target) -- */
function planOf(id) { return S.layers.find(l => ['saved', 'uploaded', 'running'].includes(l.status) && l.drones.includes(id)); }
function renderDronePick(force) {
  const box = $('dronePick');
  const one = S.draft.type === 'single', type = one ? 'radio' : 'checkbox';
  const key = type + S.vehicles.map(v => v.sysid + v.name + v.group + (planOf(v.sysid)?.id || '') + v.connected + !!planningPosition(v)).join() + S.draft.drones.join();
  if (!force && box._key === key) return;
  box._key = key;
  const pick = new Set(wizard.drones());
  box.innerHTML = S.vehicles.map(v => {
    const pl = planOf(v.sysid), busy = pl && pl.status !== 'saved';
    const note = !v.connected ? 'no link' : !planningPosition(v) ? 'waiting for home or position' : busy ? `${pl.status} in ${pl.name}` : pl ? `in ${pl.name}` : v.group || '';
    return `<label class="${busy || !v.connected ? 'na' : ''}"><input type="${type}" name="dp" value="${v.sysid}" ${pick.has(v.sysid) ? 'checked' : ''}>
      <span class="dot" style="background:${color(v.sysid)}"></span>${esc(v.name)}${note ? `<small>${esc(note)}</small>` : ''}</label>`;
  }).join('') || '<span class="muted">No drones yet. Connect drones or start a simulation. You can draw the area already.</span>';
  const missing = wizard.drones().filter(id => !S.byId[id]);
  $('pickMissing').textContent = missing.length && S.vehicles.length ? `Not connected: ${missing.map(id => 'Drone ' + id).join(', ')}` : '';
  $('pickSel').textContent = `Use checked (${S.selected.size})`;
  $('pickSel').disabled = !S.selected.size;
  const gs = Object.entries(S.groups);
  $('pickGroup').innerHTML = '<option value="">Add group…</option>' + gs.map(([g, ids]) => `<option value="${esc(g)}">${esc(g)} (${ids.length})</option>`).join('');
  $('pickGroup').hidden = !gs.length || one;
  wizard.dronesChanged();
}
$('dronePick').addEventListener('change', () => {
  S.draft.drones = [...$('dronePick').querySelectorAll('input:checked')].map(i => +i.value);
  renderDronePick(true); touch();
});
$('pickSel').onclick = () => {
  let ids = [...S.selected];
  if (S.draft.type === 'single') ids = ids.slice(0, 1);
  S.draft.drones = ids; renderDronePick(true); touch();
};
$('pickGroup').onchange = () => {
  const ids = S.groups[$('pickGroup').value] || [];
  S.draft.drones = [...new Set([...S.draft.drones, ...ids])];
  $('pickGroup').value = ''; renderDronePick(true); touch();
};
$('pickNone').onclick = () => { S.draft.drones = []; renderDronePick(true); touch(); };

/* -- map tools: exactly one at a time ------------------------------------------------- */
S.tool = null;                 // null | {k:'draw', shape} | {k:'flyhere'} | {k:'move', id}
function setTool(t) {
  exitTool();
  S.tool = t;
  if (!t) return;
  map.getContainer().style.cursor = 'crosshair';
  if (t.k === 'draw') {
    if (!S.draft.pending || S.draft.pending.kind !== t.shape) S.draft.pending = { kind: t.shape, pts: [] };
    $('drawbar').hidden = false; drawPrompt(); renderDraft();
  } else {
    $('toolbar').hidden = false;
    $('toolMsg').textContent = t.msg ? t.msg : t.k === 'route' ? 'Click to add points · Drag to adjust'
      : t.k === 'flyhere' ? `Fly here: click the map for ${t.label || targetLabel()}`
      : t.k === 'simspot' ? (S.simLay.layout === 'custom' ? `Click spot ${S.simLay.spots.length + 1} of ${+$('simCount').value || 1}` : 'Click where the first drone stands')
      : `Move ${S.byId[t.id]?.name || ''}: click the map`;
  }
  if (t.k === 'flyhere') { $('btnFlyHere').classList.add('primary'); $('btnFlyHere').textContent = 'Click the map… (Esc)'; }
  if (t.k === 'route') $('toolCancel').textContent = 'Done (Esc)';
}
function exitTool() {
  const t = S.tool;
  S.tool = null;
  map.getContainer().style.cursor = '';
  $('drawbar').hidden = true; $('toolbar').hidden = true;
  if(t?.k==='route') { $('toolCancel').textContent='Cancel (Esc)'; t.finish(); }
  $('btnFlyHere').classList.remove('primary'); $('btnFlyHere').textContent = 'Fly here…';
  if (S.rubber) { gDraft.removeLayer(S.rubber); S.rubber = null; }
  if (t && t.k === 'draw') { saveDraft(); renderDraft(); }
}
$('toolCancel').onclick = () => setTool(null);
map.on('click', (e) => {
  const t = S.tool;
  if (!t) return;
  if (t.k === 'flyhere') { setTool(null); flyHereClick(e.latlng,t); }
  else if (t.k === 'route') t.add(e.latlng);
  else if (t.k === 'pick') { setTool(null); t.pick(e.latlng); }
  else if (t.k === 'simspot') simSpotClick(e.latlng);
  else if (t.k === 'move') { setTool(null); askMove(t.id, e.latlng, null); }
  else if (t.k === 'draw') { S.draft.pending.pts.push([e.latlng.lat, e.latlng.lng]); saveDraft(); drawPrompt(); renderDraft(); }
});
map.on('mousemove', (e) => {
  const p = S.tool?.k === 'draw' && S.draft.pending;
  if (!p || !p.pts.length) return;
  const ll = [p.pts[p.pts.length - 1], [e.latlng.lat, e.latlng.lng]];
  if (p.pts.length >= 2) ll.push(p.pts[0]);
  if (!S.rubber) S.rubber = L.polyline(ll, { color: cssv(p.kind === 'area' ? '--map-area' : '--map-nofly'), weight: 1.5, dashArray: '4 4', interactive: false }).addTo(gDraft);
  else S.rubber.setLatLngs(ll);
});

/* -- drawing ----------------------------------------------------------------------- */
function areaM2(pts) {
  if (pts.length < 3) return 0;
  const lat0 = pts[0][0] * Math.PI / 180, R = 6378137;
  const xy = pts.map(p => [(p[1] - pts[0][1]) * Math.PI / 180 * R * Math.cos(lat0), (p[0] - pts[0][0]) * Math.PI / 180 * R]);
  let a = 0;
  for (let i = 0; i < xy.length; i++) { const [x1, y1] = xy[i], [x2, y2] = xy[(i + 1) % xy.length]; a += x1 * y2 - x2 * y1; }
  return Math.abs(a) / 2;
}
const fmtHa = (m2) => m2 >= 10000 ? `${(m2 / 10000).toFixed(m2 >= 1e5 ? 1 : 2)} ha` : `${Math.round(m2)} m²`;
function startDraw(shape) {
  const p = S.draft.pending;
  if (p && p.kind !== shape) {                    // another shape is half drawn: keep it if it can be a shape
    if (p.pts.length >= 3) commitPending();
    else if (p.pts.length) addEvent({ level: 'warn', text: `Unfinished ${p.kind === 'area' ? 'area' : 'no-fly zone'} dropped: it had fewer than 3 corners`, t: Date.now() / 1000 });
    S.draft.pending = null;
  }
  setTool({ k: 'draw', shape });
}
function drawPrompt() {
  const p = S.draft.pending, n = p.pts.length, what = p.kind === 'area' ? 'survey area' : 'no-fly zone';
  $('drawMsg').textContent = n < 3 ? `Click the map to place the corners of the ${what} · ${n} placed, 3 needed`
    : `${what[0].toUpperCase() + what.slice(1)} · ${n} corners · ${fmtHa(areaM2(p.pts))}. Click the first corner, press Enter or Finish.`;
  $('drawDone').disabled = n < 3;
  $('drawUndo').disabled = !n;
}
function commitPending() {
  const p = S.draft.pending;
  if (!p || p.pts.length < 3) return false;
  if (p.kind === 'area') S.draft.area = p.pts; else S.draft.nofly.push(p.pts);
  S.draft.pending = null;
  return true;
}
function finishDraw() {
  if (commitPending()) { setTool(null); renderDraft(); touch(); }
}
$('drawUndo').onclick = () => { const p = S.draft.pending; if (p) { p.pts.pop(); saveDraft(); drawPrompt(); renderDraft(); } };
$('drawCancel').onclick = () => { S.draft.pending = null; setTool(null); renderDraft(); };
$('drawDone').onclick = finishDraw;
$('drawArea').onclick = () => startDraw('area');
$('drawNofly').onclick = () => startDraw('nofly');
$('clearDraw').onclick = () => {
  if (!S.draft.area.length && !S.draft.nofly.length && !S.draft.pending) return;
  confirmBox('Remove the area and all no-fly zones from this draft?', () => {
    S.draft.area = []; S.draft.nofly = []; S.draft.pending = null; setTool(null); renderDraft(); touch();
  }, 'Clear');
};
$('shapeList').addEventListener('click', (e) => {
  const b = e.target.closest('[data-shape]');
  if (!b) return;
  const [act, i] = b.dataset.shape.split(':');
  if (act === 'cont') { startDraw(S.draft.pending.kind); return; }
  if (act === 'drop') { S.draft.pending = null; saveDraft(); renderDraft(); return; }
  if (act === 'zoom') { const pts = i === 'a' ? S.draft.area : S.draft.nofly[+i]; map.fitBounds(L.latLngBounds(pts).pad(.3)); return; }
  if (act === 'del') { if (i === 'a') S.draft.area = []; else S.draft.nofly.splice(+i, 1); renderDraft(); touch(); }
});
function editable() { return !S.tool && !$('tab-new').hidden && !!S.draft.type; }
function vtxIcon(cls) { return L.divIcon({ className: 'vtx ' + cls, iconSize: [12, 12], iconAnchor: [6, 6] }); }
/* corner handles: drag to move, double-click / right-click to delete; mid-edge handles add a corner */
function addHandles(pts, col, commit) {
  const poly = L.polygon(pts, { color: col, weight: 2, fillOpacity: .06, interactive: false }).addTo(gDraft);
  const live = pts.map(p => p.slice());
  pts.forEach((p, i) => {
    const m = L.marker(p, { icon: vtxIcon(''), draggable: true, keyboard: false, zIndexOffset: 2000 }).addTo(gDraft);
    m.on('drag', (e) => { live[i] = [e.latlng.lat, e.latlng.lng]; poly.setLatLngs(live); });
    m.on('dragend', () => commit(live.map(q => q.slice())));
    const del = (e) => {
      if (e.originalEvent) L.DomEvent.stop(e.originalEvent);
      if (live.length <= 3) return addEvent({ level: 'warn', text: 'A shape needs at least 3 corners', t: Date.now() / 1000 });
      commit(live.filter((_, j) => j !== i));
    };
    m.on('dblclick', del); m.on('contextmenu', del);
  });
  pts.forEach((p, i) => {
    const q = pts[(i + 1) % pts.length];
    const mid = [(p[0] + q[0]) / 2, (p[1] + q[1]) / 2];
    const m = L.marker(mid, { icon: vtxIcon('mid'), draggable: true, keyboard: false, zIndexOffset: 1900 }).addTo(gDraft);
    const withNew = (ll) => [...live.slice(0, i + 1), ll, ...live.slice(i + 1)];
    m.on('drag', (e) => poly.setLatLngs(withNew([e.latlng.lat, e.latlng.lng])));
    m.on('dragend', (e) => { const ll = e.target.getLatLng(); commit(withNew([ll.lat, ll.lng])); });
    m.on('click', () => commit(withNew(mid)));
  });
}
function renderDraft() {
  gDraft.clearLayers();
  S.rubber = null;
  const d = S.draft, ca = cssv('--map-area'), cn = cssv('--map-nofly');
  const edit = editable();
  const route = d.type === 'waypoints';
  wizard.drawRoute(gDraft, wizard.editingRoute());
  if (d.area.length && !route) {
    if (edit) addHandles(d.area, ca, (pts) => { d.area = pts; renderDraft(); touch(); });
    else L.polygon(d.area, { color: ca, weight: 2, dashArray: '6 5', fillOpacity: .05, interactive: false }).addTo(gDraft);
  }
  d.nofly.forEach((nf, k) => {
    if (edit) addHandles(nf, cn, (pts) => { d.nofly[k] = pts; renderDraft(); touch(); });
    else L.polygon(nf, { color: cn, weight: 2, fillOpacity: .25, interactive: false }).addTo(gDraft);
  });
  const p = d.pending;
  if (p && p.pts.length) {
    const c = p.kind === 'area' ? ca : cn, drawing = S.tool?.k === 'draw';
    if (p.pts.length > 1) L.polyline(p.pts, { color: c, weight: 2, dashArray: drawing ? null : '3 5', interactive: false }).addTo(gDraft);
    p.pts.forEach((q, i) => {
      const m = L.circleMarker(q, { radius: i === 0 ? 7 : 4, color: c, fillOpacity: 1, bubblingMouseEvents: false, interactive: drawing }).addTo(gDraft);
      if (i === 0 && drawing) m.on('click', () => { if (p.pts.length >= 3) finishDraw(); });
    });
  }
  const rows = [];
  if (p && p.pts.length && S.tool?.k !== 'draw') rows.push(`<div class="shape pend"><span class="sw ${p.kind === 'area' ? 'area' : 'nofly'}"></span>
     <span>Unfinished ${p.kind === 'area' ? 'area' : 'no-fly zone'} <span class="muted">· ${p.pts.length} corner${p.pts.length === 1 ? '' : 's'}</span></span>
     <span class="spacer"></span><button class="sm primary" data-shape="cont">Continue drawing</button><button class="ghost sm" data-shape="drop">Discard</button></div>`);
  if (d.area.length) rows.push(`<div class="shape"><span class="sw area"></span><span>Survey area <span class="muted">· ${fmtHa(areaM2(d.area))} · ${d.area.length} corners</span></span>
     <span class="spacer"></span><button class="ghost sm" data-shape="zoom:a">Zoom</button><button class="ghost sm" data-shape="del:a">Delete</button></div>`);
  d.nofly.forEach((nf, k) => rows.push(`<div class="shape"><span class="sw nofly"></span><span>No-fly zone ${k + 1} <span class="muted">· ${fmtHa(areaM2(nf))}</span></span>
     <span class="spacer"></span><button class="ghost sm" data-shape="zoom:${k}">Zoom</button><button class="ghost sm" data-shape="del:${k}">Delete</button></div>`));
  $('shapeList').innerHTML = rows.join('');
  $('drawArea').textContent = d.area.length ? 'Redraw area' : 'Draw area';
  $('drawInfo').textContent = !d.area.length
    ? (d.nofly.length ? 'Now draw the survey area.' : '') : '';
  wizard.render();
}

/* -- preview (read-only) --------------------------------------------------------------- */
const gPreview = L.layerGroup().addTo(map);
let previewTimer = null;
function schedulePreview() { clearTimeout(previewTimer); previewTimer = setTimeout(refreshPreview, 250); }
const planReq = () => wizard.request();
async function refreshPreview() {
  const d = S.draft, rev = d.rev;
  if (!d.type || !wizard.ready()) { S.previewPending = 0; S.preview = null; drawPreview(); renderPreviewBox(); return; }
  S.previewPending = rev;
  renderPreviewBox(); dimPreview(true);
  let r;
  const ids = wizard.drones(), gridOnly = !ids.length || ids.some(id => !planningPosition(S.byId[id]));
  if (gridOnly) {
    if (!isGrid(d.type)) { S.previewPending = 0; S.preview = { rev, none: true }; drawPreview(); renderPreviewBox(); return; }
    r = await rpc('grid_preview', { area: d.area, nofly: d.nofly, params: wizard.gridParams(), rev });
  } else r = await rpc('plan_preview', { ...planReq(), rev });
  if (d !== S.draft || rev !== S.draft.rev) return;                         // a newer edit is on its way
  S.previewPending = 0;
  if (!r.ok) S.preview = { ...(S.preview || {}), rev, error: r.error };
  else S.preview = gridOnly ? { rev, grid: r.result } : { rev, layer: r.result.layer };
  drawPreview(); renderPreviewBox();
}
function dimPreview(on) { $('map').classList.toggle('preview-stale', on); }
function drawPreview() {
  gPreview.clearLayers();
  dimPreview(false);
  const p = S.preview;
  if (!p || p.error && !p.grid && !p.layer) return;
  if (p.grid) {
    const ink = cssv('--map-area');
    for (const [a, b] of p.grid.lanes) {
      L.polyline([a, b], { color: '#000', weight: 4, opacity: .35, interactive: false }).addTo(gPreview);
      L.polyline([a, b], { color: ink, weight: 2, opacity: .95, interactive: false }).addTo(gPreview);
    }
  } else if (p.layer) drawPlanPaths(p.layer, gPreview, true);
  if (p.error) dimPreview(true);
}
function stateLine() {
  const d = S.draft, p = S.preview;
  if (!d.type) return ['', ''];
  if (!wizard.ready()) return [d.type === 'waypoints' ? 'Click at least two points on the map.' : 'Draw the area on the map.', ''];
  if (S.previewPending) return ['Updating…', 'busy'];
  if (!p) return ['', ''];
  if (p.error) return [`Can't plan this yet: ${p.error}`, 'bad'];
  if (p.none || p.grid) return ['Choose drones to see the routes.', ''];
  return ['', 'ok'];
}
function planningPosition(v) {
  return !!v && (v.home || !v.position_problem);
}
let planningKey='';
function refreshPlanningPositions() {
  const next=JSON.stringify(wizard.drones().map(id=>[id,planningPosition(S.byId[id])]));
  if (next===planningKey) return;
  planningKey=next;
  if (S.draft.type && wizard.ready() && !S.saving) touch();
}

const savedKey='sirb.savedDrafts.v1';
function localDrafts() {
  try { return JSON.parse(localStorage.getItem(savedKey)||'[]'); }
  catch { return []; }
}
function storeDrafts(items) {
  try { localStorage.setItem(savedKey,JSON.stringify(items)); }
  catch { return false; }
  renderSavedDrafts();
  return true;
}
$('saveLocal').onclick=()=>{
  const d=S.draft;
  $('draftStatus').hidden = false;
  if (!d.area.length && !d.pending && !d.route.points.length) {
    $('draftStatus').textContent='Nothing drawn yet.';
    return;
  }
  const copy={...d,name:d.name.trim() || PLAN_TYPES[d.type]+' '+new Date().toLocaleString()};
  const saved=storeDrafts([copy,...localDrafts().filter(x=>x.id!==d.id)]);
  $('draftStatus').textContent=saved?'Draft saved in Plans.':'Storage unavailable. Draft unsaved.';
};
function renderSavedDrafts() {
  const box=$('savedDrafts');
  box.replaceChildren();
  for (const d of localDrafts()) {
    const row=document.createElement('div');
    row.className='layer';
    row.innerHTML=`<strong>${esc(d.name)}</strong><div class="hint">${esc(PLAN_TYPES[d.type] || 'Survey')} draft</div>
      <button class="sm">Open draft</button> <button class="sm">Remove</button>`;
    const [open,remove]=row.querySelectorAll('button');
    open.onclick=()=>{
      const restore=()=>{
        setTool(null);
        S.draft={...(d.v===3?{...newDraft(),...JSON.parse(JSON.stringify(d))}:upgradeDraft(d,newDraft())),rev:S.draft.rev+1};
        S.preview=null;
        S.previewPending=0;
        saveDraft();
        applyDraftToForm();
        document.querySelector('[data-tab="new"]').click();
        drawPreview();
        schedulePreview();
        const spots=S.draft.type==='waypoints' ? S.draft.route.points.map(q=>[q.lat,q.lon]) : d.area;
        if (spots.length) map.fitBounds(L.latLngBounds(spots).pad(.2),{maxZoom:18});
      };
      if (draftHasWork()) confirmBox('Replace the current working copy with '+d.name+'?',restore,'Open draft');
      else restore();
    };
    remove.onclick=()=>confirmBox('Remove the local copy of '+d.name+'?',()=>{
      if (!storeDrafts(localDrafts().filter(x=>x.id!==d.id))) remove.textContent='Removal failed';
    },'Remove');
    box.append(row);
  }
}
function saveBlocker() {
  const d = S.draft, p = S.preview;
  if (!wizard.ready()) return d.type === 'waypoints' ? 'Add at least two points first' : 'Draw the area first';
  if (!wizard.drones().length) return 'Choose at least one drone';
  const waiting=wizard.drones().filter(id=>!planningPosition(S.byId[id]));
  if(waiting.length) return 'Waiting for home or position from '+waiting.map(id=>'#'+id).join(', ')+'. Save draft to keep editing later.';
  if (S.previewPending || !p || p.rev !== d.rev) return 'Waiting for the preview';
  if (p.error) return p.error;
  if (!p.layer) return 'Waiting for the preview';
  const busy = (p.layer.clash || []).find(c => c.status !== 'saved');
  if (busy) return `${busy.drones.map(id => 'Drone ' + id).join(', ')} ${busy.drones.length > 1 ? 'are' : 'is'} ${busy.status} in '${busy.name}'`;
  return '';
}
function renderPreviewBox() {
  const [txt, cls] = stateLine();
  $('planState').textContent = txt;
  $('planState').className = 'hint state ' + cls;
  const block = saveBlocker();
  if(block && block.startsWith('Waiting for home')) {
    $('planState').textContent=block;
  }
  $('savePlan').disabled = !!block || S.saving;
  $('savePlan').dataset.tip = block ? `Save plan|${block}.` : 'Save plan|Adds this plan to Plans exactly as shown. Nothing is sent to the drones until you choose Write mission there.';
  $('discardDraft').hidden = !draftHasWork();
  wizard.render();
  const box = $('previewBox'), p = S.preview;
  const L_ = p && p.layer;
  if (!L_) { box.hidden = true; return; }
  box.hidden = false;
  box.classList.toggle('stale', !!(S.previewPending || p.error || p.rev !== S.draft.rev));
  const st = Object.values(L_.stats);
  const word = S.draft.type === 'waypoints' ? 'points' : 'lines';
  const lanes = st.reduce((a, s) => a + (s.lanes || 0), 0);
  const per = L_.drones.map(id => {
    const s = L_.stats[id] || {};
    return `<tr><td><span class="dot" style="background:${color(id)}"></span> ${esc(S.byId[id]?.name || 'Drone ' + id)}</td>
      <td>${s.lanes ?? 0}</td><td>${((s.length_m || 0) / 1000).toFixed(2)} km</td><td>${fmtT(s.est_time_s || 0)}</td></tr>`;
  }).join('');
  const clash = (L_.clash || []).filter(c => c.status === 'saved')
    .map(c => `${c.drones.map(id => 'Drone ' + id).join(', ')} ${c.drones.length > 1 ? 'are' : 'is'} in '${esc(c.name)}': saving moves ${c.drones.length > 1 ? 'them' : 'it'} here.`);
  box.innerHTML = `<table class="fmtable"><tr><th>Drone</th><th>${word === 'points' ? 'Points' : 'Lines'}</th><th>Path</th><th>Time</th></tr>${per}</table>
    <p class="hint">${word === 'points' ? '' : `Lines at ${Math.round(L_.heading)}° · ${lanes} in all. `}${esc(word === 'points' ? '' : launchText(L_.launch || {}, L_.drones.length))}</p>
    ${clash.length ? `<div class="warnbox">${clash.join('<br>')}</div>` : ''}
    ${L_.warnings.some(w => !w.startsWith('Too fast')) ? `<div class="warnbox">⚠ ${L_.warnings.filter(w => !w.startsWith('Too fast')).map(esc).join('<br>⚠ ')}</div>` : ''}`;
}
$('savePlan').onclick = () => savePlan(false);
async function savePlan(replace) {
  if (saveBlocker() || S.saving) return;
  const rev = S.draft.rev, req = planReq();
  S.saving = true; renderPreviewBox();
  const r = await rpc('plan_save', { ...req, rev, replace });
  S.saving = false;
  if (r.conflict) {
    renderPreviewBox();
    const names = S.layers.filter(l => r.conflict.includes(l.id)).map(l => `'${l.name}'`).join(', ');
    return confirmBox(`Some of these drones are in ${names}. Move them into this plan? ${names} keeps its other drones and needs re-splitting before upload.`,
      () => { if (S.draft.rev === rev) savePlan(true); }, 'Move them');
  }
  if (!r.ok) { $('planMsg').textContent = `Not saved: ${r.error}`; renderPreviewBox(); return; }
  const name = req.name || 'plan';
  S.draft = newDraft(S.draft); S.preview = null; saveDraft();
  applyDraftToForm(); drawPreview();
  $('planMsg').textContent = '';
  S.focusPlan = r.result.layer_id;
  document.querySelector('.tab[data-tab="layers"]').click();
}
$('discardDraft').onclick = () => confirmBox('Clear this plan? The area, route, commands and drone choice are removed.', () => {
  const type = S.draft.type, plugin = S.draft.plugin.name;
  setTool(null);
  S.draft = newDraft(S.draft); S.draft.type = type; S.draft.plugin.name = plugin; S.preview = null; saveDraft(); applyDraftToForm(); drawPreview();
  $('planMsg').textContent = '';
}, 'Clear');


/* ------------------------------------------------------------------ layers */
function bearingDeg(a, b) {
  const f1 = a[0] * Math.PI / 180, f2 = b[0] * Math.PI / 180, dl = (b[1] - a[1]) * Math.PI / 180;
  return (Math.atan2(Math.sin(dl) * Math.cos(f2), Math.cos(f1) * Math.sin(f2) - Math.sin(f1) * Math.cos(f2) * Math.cos(dl)) * 180 / Math.PI + 360) % 360;
}
function arrowIcon(deg, c) {
  return L.divIcon({ className: 'lane-arrow', iconSize: [14, 14], iconAnchor: [7, 7],
    html: `<svg width="14" height="14" viewBox="-7 -7 14 14"><path transform="rotate(${deg})" d="M0,-6 L5,4 L0,1.5 L-5,4 Z" fill="${c}" stroke="#000" stroke-opacity=".55" stroke-width=".8"/></svg>` });
}
function pinIcon(txt, c) {
  return L.divIcon({ className: 'wp-pin', iconSize: [18, 18], iconAnchor: [9, 9], html: `<span style="background:${c}">${txt}</span>` });
}
/* one plan's cells and routes. Solid = a survey lane (both ends on the same lane), dashed = to/from
   the area, dotted = turns and connectors between lanes. */
function drawPlanPaths(L_, grp, isPreview) {
  const nLanes = Object.values(L_.stats).reduce((x, s) => x + (s.lanes || 0), 0);
  const arrows = nLanes <= 600;
  for (const [id, rings] of Object.entries(L_.cells)) {
    for (const r of rings) L.polygon(r, { color: color(+id), weight: 1, fillOpacity: isPreview ? .18 : .14, interactive: false }).addTo(grp);
  }
  if (L_.info?.paths) return drawFormationPaths(L_, grp);
  for (const [id, items] of Object.entries(L_.missions)) {
    const c = color(+id);
    const v = S.byId[+id];
    let prev = v && v.home ? v.home : null, prevIt = null, first = true;
    for (const it of items) {
      if (![16, 17, 18, 19, 21, 31, 82, 94].includes(it.command) || !(it.lat || it.lon)) continue;
      const p = [it.lat, it.lon];
      if (prev && (prev[0] !== p[0] || prev[1] !== p[1])) {
        const lane = it.kind === 'lane' && prevIt && prevIt.kind === 'lane' && prevIt.lane === it.lane;
        const turn = !lane && (it.kind === 'connector' || (it.kind === 'lane' && prevIt && ['lane', 'connector'].includes(prevIt.kind)));
        if (lane) {
          L.polyline([prev, p], { color: '#000', weight: 5, opacity: .35, interactive: false }).addTo(grp);
          L.polyline([prev, p], { color: c, weight: 3, opacity: 1, interactive: false }).addTo(grp);
          if (arrows) L.marker([(prev[0] + p[0]) / 2, (prev[1] + p[1]) / 2], { icon: arrowIcon(bearingDeg(prev, p), c), interactive: false, keyboard: false }).addTo(grp);
        } else {
          L.polyline([prev, p], turn ? { color: c, weight: 1.5, opacity: .9, dashArray: '1 4', interactive: false }
                                     : { color: c, weight: 1.5, opacity: .8, dashArray: '4 6', interactive: false }).addTo(grp);
        }
        if (lane && first) {
          L.marker(prev, { icon: pinIcon('S', c), interactive: false, keyboard: false }).addTo(grp);
          first = false;
        }
      }
      prev = p; prevIt = it;
    }
  }
}
/* a waypoint flight: the leader's route with its points, and the followers' beside it */
function drawFormationPaths(L_, grp) {
  for (const [id, path] of Object.entries(L_.info.paths)) {
    const lead = +id === L_.info.leader, ll = path.map(p => [p[0], p[1]]);
    if (lead) L.polyline(ll, { color: '#000', weight: 5, opacity: .3, interactive: false }).addTo(grp);
    L.polyline(ll, { color: color(+id), weight: lead ? 3 : 1.5, opacity: lead ? 1 : .75, dashArray: lead ? null : '4 5', interactive: false }).addTo(grp);
  }
  L_.params.points.forEach((p, i) => L.marker([p.lat, p.lon], { icon: pinIcon(i + 1, color(L_.info.leader)), interactive: false, keyboard: false }).addTo(grp));
}
function planBounds(L_) {
  return L.latLngBounds(L_.area.length ? L_.area : Object.values(L_.info.paths).flat().map(p => [p[0], p[1]]));
}
function drawLayers() {
  gLayers.clearLayers();
  for (const L_ of S.layers) {
    if (!L_.visible || L_.status === 'done') continue;
    if (L_.area.length) L.polygon(L_.area, { color: cssv('--map-area'), weight: 1.5, dashArray: '5 6', fill: false, interactive: false }).addTo(gLayers);
    for (const nf of L_.nofly) L.polygon(nf, { color: cssv('--map-nofly'), weight: 2, fillOpacity: .25, interactive: false }).addTo(gLayers);
    drawPlanPaths(L_, gLayers, false);
  }
  drawTargets();
}
/* where each drone is heading right now: its current mission item, or the point it was dragged to */
const gTargets = L.layerGroup().addTo(map);
function drawTargets() {
  gTargets.clearLayers();
  for (const v of S.vehicles) {
    if (v.lat == null) continue;
    let t = null, tip = '';
    const mv = (S.moves || {})[v.sysid];
    if (mv) { t = [mv.lat, mv.lon]; tip = `Moving here at ${mv.alt} m`; }
    else if (v.task && v.mode === 'AUTO' && v.armed) {
      const L_ = S.layers.find(l => l.id === v.task), items = L_ && L_.missions[v.sysid];
      const it = items && items[v.mission_seq - 1];
      if (it && (it.command === 16 || it.command === 21) && it.lat) { t = [it.lat, it.lon]; tip = `Next: waypoint ${v.mission_seq} (${it.kind})`; }
    }
    if (!t) continue;
    L.polyline([[v.lat, v.lon], t], { color: color(v.sysid), weight: 1.5, dashArray: '2 5', opacity: .9, interactive: false }).addTo(gTargets);
    L.circleMarker(t, { radius: 6, color: color(v.sysid), weight: 2, fill: false }).bindTooltip(tip).addTo(gTargets);
  }
}
const unitOf = L_ => L_.kind === 'route' ? 'point' : 'line';
function planText(L_) {
  const p = L_.params, i = L_.info || {};
  if (L_.kind === 'route') return `Waypoints · ${S.byId[i.leader]?.name || 'Drone ' + i.leader} leads · photos by ${p.photos_by === 'swarm' ? 'the whole swarm' : 'the leader'}`;
  const what = L_.mission_type === 'Photo grid' ? p.cross ? i.timing ? 'Cross grid, timed' : 'Cross grid' : L_.kind === 'individual' ? 'Single drone' : 'Divided grid' : L_.mission_type;
  const space = i.line_spacing_m || p.lane_spacing;
  return [what, `${p.altitude} m`, `${p.speed} m/s`, space && `lines ${(+space).toFixed(1)} m`, i.photo_step && `photo every ${(+i.photo_step).toFixed(1)} m`].filter(x => x && !String(x).startsWith('undefined')).join(' · ');
}
function renderLayers() {
  const box = $('layers');
  if (!S.layers.length) { box.innerHTML = '<p class="muted">No assigned missions yet. Open <b>New plan</b> to draw one.</p>'; return; }
  const card = (L_) => {
    const total = Object.values(L_.stats).reduce((a, s) => Math.max(a, s.est_time_s), 0);
    const p = L_.params;
    const drones = L_.drones.map(id => {
      const st = L_.stats[id] || {};
      return `<div class="d"><span class="dot" style="width:10px;height:10px;border-radius:50%;background:${color(id)}"></span>
        <span>${esc(S.byId[id]?.name || 'Drone ' + id)}</span>
        <span class="bar"><i id="pb-${L_.id}-${id}" style="width:0%"></i></span>
        <span class="muted" id="pt-${L_.id}-${id}">${st.lanes ?? 0} ${unitOf(L_)}${st.lanes === 1 ? '' : 's'} · ${st.photos ? st.photos + ' photos · ' : ''}${fmtT(st.est_time_s || 0)}</span>
        <span class="up" id="pu-${L_.id}-${id}"></span></div>`;
    }).join('');
    const btn = (act, label, cls = '', dis = false) => `<button class="sm ${cls}" data-l="${L_.id}" data-a="${act}" ${dis ? 'disabled' : ''}>${label}</button>`;
    return `<div class="layer ${L_.visible ? '' : 'hidden'}">
      <div class="top"><div><div class="nm">${esc(L_.name)}</div>
        <div class="muted" style="font-size:12px">${esc(planText(L_))}</div><div class="hint" id="rp-${L_.id}" style="margin:2px 0 0"></div></div>
        <span class="status ${L_.status}">${esc({saved:'Saved',uploaded:'Written',running:'Running',done:'Completed'}[L_.status] || L_.status)}</span></div>
      <div class="dl">${drones}</div>
      <div class="muted" style="font-size:12px">Longest flight about ${fmtT(total)}</div>
      ${L_.warnings.length ? `<div class="warnbox">⚠ ${L_.warnings.map(esc).join('<br>⚠ ')}</div>` : ''}
      <div class="row" style="margin-top:8px">
        ${btn('zoom', 'Zoom')}${btn('vis', L_.visible ? 'Hide' : 'Show')}
        ${L_.status === 'running' ? btn('abort', 'Stop: RTL', 'danger') : ''}
        ${['saved', 'uploaded'].includes(L_.status) ? btn('upload', L_.status === 'uploaded' ? 'Rewrite mission' : 'Write mission') : ''}
        ${L_.status === 'uploaded' ? btn('launch', 'Launch', 'primary') : ''}
        <span id="lf-${L_.id}"></span>
        ${L_.status !== 'running' ? btn('delete', 'Delete') : ''}
      </div></div>`;
  };
  const SECTIONS = [['running', 'Running', true], ['uploaded', 'Ready to launch', true], ['saved', 'Saved', true], ['done', 'Completed', false]];
  const openDone = box.querySelector('details[data-sec="done"]')?.open;
  box.innerHTML = SECTIONS.map(([st, title, open]) => {
    const ls = S.layers.filter(l => l.status === st);
    if (!ls.length) return '';
    return `<details class="psec" data-sec="${st}" ${open || (st === 'done' && openDone) ? 'open' : ''}>
      <summary>${title} <span class="muted">(${ls.length})</span></summary>${ls.map(card).join('')}</details>`;
  }).join('');
  updateProgress();
}
function launchConfirmText(L_) {
  const n = L_.drones.length, lo = L_.launch || {};
  if (L_.kind === 'route') return `Launch '${L_.name}': ${n === 1 ? `${S.byId[L_.info.leader]?.name || 'the leader'} takes off and flies the route` : `${n} drones take off, form up, and follow ${S.byId[L_.info.leader]?.name || 'the leader'} along the route`}. At the end ${n === 1 ? 'it flies home and lands' : 'they land one at a time at their launch spots'}. The area must be clear.`;
  const who = n === 1 ? `Drone ${L_.drones[0]} takes off` : `${n} drones take off`;
  let how = '';
  if (n > 1) how = lo.takeoff === 'waves' ? ` in waves of ${lo.wave_size}, ${lo.wave_gap_s} s apart`
    : lo.takeoff === 'distance' ? `, each once the previous one is ${lo.clear_m} m clear` : `, ${lo.gap_s} s apart`;
  const land = lo.landing === 'queue' ? ' They land one at a time, in arrival order.'
    : lo.landing === 'battery' ? ' They land one at a time, lowest battery first.' : ' Each lands as soon as it finishes.';
  const air = L_.drones.filter(id => S.byId[id] && S.byId[id].flight_state === 'Flying');
  const inAir = air.length ? ` ${air.map(id=>'#'+id).join(', ')} ${air.length===1?'is':'are'} already flying: ${air.length===1?'it switches':'they switch'} to AUTO and start${air.length===1?'s':''} from item 1 where ${air.length===1?'it is':'they are'}.` : '';
  return `Launch '${L_.name}': ${who}${how} and fly ${n === 1 ? 'its mission' : 'their missions'}.${L_.info?.timing ? ' They wait for each other above their first lines, then fly both directions together.' : ''}${n > 1 ? land : ''}${inAir} The area must be clear.`;
}
const UP_TXT = { queued: 'waiting', mission: 'sending mission', readback: 'checking',
                 params: 'setting parameters', verified: '✓ verified', failed: '✗ failed' };
function uploadInfo(L_) {
  const st = (S.uploads || {})[L_.id] || {};
  const per = L_.drones.map(id => st[id]);
  return { st, busy: per.some(x => x && !['verified', 'failed'].includes(x.step)),
           failed: L_.drones.filter(id => st[id]?.step === 'failed'),
           ok: L_.drones.filter(id => st[id]?.step === 'verified') };
}
function updateUploads() {
  for (const L_ of S.layers) {
    const u = uploadInfo(L_);
    const show = ['saved', 'uploaded'].includes(L_.status);
    for (const id of L_.drones) {
      const el = $(`pu-${L_.id}-${id}`);
      if (!el) continue;
      const x = u.st[id];
      let html = '';
      if (show && x) {
        const n = x.of && ['mission', 'readback'].includes(x.step) ? ` ${x.n}/${x.of}` : '';
        html = `<span class="upst ${x.step}" ${x.error ? `data-tip="Write failed|${esc(x.error)}"` : ''}>${UP_TXT[x.step] || x.step}${n}${x.error ? ': ' + esc(x.error) : ''}</span>`;
        if (x.step === 'failed' && !u.busy) html += ` <button class="sm" data-l="${L_.id}" data-a="retry" data-id="${id}">Retry</button>`;
      }
      if (el._html !== html) { el.innerHTML = html; el._html = html; }
    }
    const b = document.querySelector(`[data-l="${L_.id}"][data-a="upload"]`);
    if (b) { b.disabled = u.busy; b.textContent = u.busy ? 'Writing…' : (L_.status === 'uploaded' ? 'Rewrite mission' : 'Write mission'); }
    const lf = $(`lf-${L_.id}`);
    if (lf) {
      const html = L_.status === 'saved' && !u.busy && u.failed.length && u.ok.length
        ? `<button class="sm" data-l="${L_.id}" data-a="dropfail" data-tip="Launch without them|Takes the ${u.failed.length} failed drone(s) out of this plan so the ${u.ok.length} verified drone(s) can launch. Their cells are not flown.">Leave out failed (${u.failed.length})</button>` : '';
      if (lf._html !== html) { lf.innerHTML = html; lf._html = html; }
    }
  }
}
function updateProgress() {
  updateUploads();
  for (const L_ of S.layers) {
    const rp = $('rp-' + L_.id), r = S.routes?.[L_.id];
    if (rp) {
      const html = !r ? '' : `<b>${esc(r.phase[0].toUpperCase() + r.phase.slice(1))}</b>${r.note ? ': ' + esc(r.note) : ''}` + (r.can_land ? ` <button class="sm primary" data-l="${L_.id}" data-a="landswarm"
        data-tip="Land the swarm|One at a time, each at its own launch spot. A drone the pilot has taken is left alone.">Land the swarm</button>` : '') + (r.can_continue ? ` <button class="sm primary" data-l="${L_.id}" data-a="formup"
        data-tip="Continue|The followers carry on into formation from where they are holding.">Continue</button>` : '');
      if (rp._html !== html) rp.innerHTML = rp._html = html;
    }
    const pr = S.progress[L_.id] || {};
    for (const id of L_.drones) {
      const p = pr[id];
      const b = $(`pb-${L_.id}-${id}`), t = $(`pt-${L_.id}-${id}`);
      if (!b || !p || !['running', 'done'].includes(L_.status)) continue;
      b.style.width = `${p.lanes ? 100 * p.lanes_done / p.lanes : 0}%`;
      const v = S.byId[id];
      t.textContent = `${p.lanes ? `${p.lanes_done}/${p.lanes} ${unitOf(L_)}s · ` : ''}${v?.photos ? v.photos + ' photos · ' : ''}${v?.excluded ? 'excluded' : (v?.paused ? 'paused' : (v?.task_state || '').replace('_', ' '))}`;
    }
  }
}
/* reads each drone's camera settings first, and says what is missing before anything takes off */
async function askLaunch(L_, b) {
  b.disabled = true; b.textContent = 'Checking cameras…';
  const r = await rpc('camera_check', { layer_id: L_.id });
  b.disabled = false; b.textContent = 'Launch';
  if (!r.ok) return addEvent({ level: 'error', text: `Launch: ${r.error}`, t: Date.now() / 1000 });
  const bad = Object.entries(r.result);
  if (!bad.length) return confirmBox(launchConfirmText(L_), () => call('launch', { layer_id: L_.id }), 'Launch');
  confirmBox(`Some camera commands will not work:\n\n${bad.map(([id, why]) => `${S.byId[id]?.name || 'Drone ' + id}\n${why.map(w => '• ' + w).join('\n')}`).join('\n\n')}\n\n${launchConfirmText(L_)}`,
    () => call('launch', { layer_id: L_.id, skip_camera: true }), 'Launch without them');
}
$('layers').addEventListener('click', async (e) => {
  const b = e.target.closest('[data-a]');
  if (!b) return;
  const L_ = S.layers.find(x => x.id === b.dataset.l);
  if (!L_) return;
  const a = b.dataset.a;
  if (a === 'zoom') map.fitBounds(planBounds(L_).pad(.15));
  else if (a === 'vis') call('set_visible', { layer_id: L_.id, visible: !L_.visible });
  else if (a === 'delete') confirmBox(`Delete plan '${L_.name}'?`, () => call('delete_layer', { layer_id: L_.id }), 'Delete');
  else if (a === 'upload') confirmBox('Write '+L_.name+' to '+L_.drones.map(id=>'#'+id).join(', ')+'? This replaces the mission on each drone. Launch is separate. Drones in the air can be written to unless they are flying a mission in AUTO. No geofence is written: each drone keeps its own fence settings.', async () => { b.disabled = true; b.textContent = 'Writing…'; await call('upload', { layer_id: L_.id }); b.disabled=false; updateUploads(); },'Write mission');
  else if (a === 'retry') { b.disabled = true; await call('upload', { layer_id: L_.id, only: [+b.dataset.id] }); }
  else if (a === 'dropfail') {
    const u = uploadInfo(L_);
    confirmBox(`Leave ${u.failed.map(id => S.byId[id]?.name || 'Drone ' + id).join(', ')} out of '${L_.name}'? `
      + `${u.ok.length} verified drone(s) stay and can launch. The cells of the drones left out are not flown.`,
      () => call('drop_failed', { layer_id: L_.id }), 'Leave out');
  }
  else if (a === 'launch') askLaunch(L_, b);
  else if (a === 'formup') confirmBox('Continue into formation? The followers move from where they are holding.', () => call('route_continue', { layer_id: L_.id }), 'Continue');
  else if (a === 'landswarm') confirmBox('Land the swarm one at a time, each at its own launch spot?', () => call('route_land', { layer_id: L_.id }), 'Land the swarm');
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
  fast: 'Start here to practise commands, surveys and formations with many drones. Uses simplified flight physics. No ArduPilot installation required.',
  sitl: 'Test missions, mode changes and pre-arm checks against ArduCopter software. Each drone runs a separate process. Start with one and allow time for GPS.',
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
/* -- launch spots: where simulated drones stand, shown on the map before they exist -- */
const SIMLAY_KEY = 'swarmctl.simlayout';
S.simLay = { layout: 'row', spacing: 6, heading: 90, spots: [] };
try { Object.assign(S.simLay, JSON.parse(localStorage.getItem(SIMLAY_KEY) || '{}')); } catch (e) {}
const gSimPrev = L.layerGroup().addTo(map);
function moveLL(p, north, east) {
  const R = 6378137;
  return [p[0] + north / R * 180 / Math.PI, p[1] + east / (R * Math.cos(p[0] * Math.PI / 180)) * 180 / Math.PI];
}
function simSpots() {
  const n = Math.max(1, +$('simCount').value || 1), lay = S.simLay;
  if (lay.layout === 'custom') return lay.spots.slice(0, n);
  const site = [+$('simLat').value, +$('simLon').value], sp = Math.max(2, +lay.spacing || 6);
  const h = (+lay.heading || 0) * Math.PI / 180, ux = [Math.cos(h), Math.sin(h)], vx = [Math.cos(h + Math.PI / 2), Math.sin(h + Math.PI / 2)];
  const cols = lay.layout === 'grid' ? Math.ceil(Math.sqrt(n)) : n;
  return Array.from({ length: n }, (_, i) => {
    const a = (i % cols) * sp, b = Math.floor(i / cols) * sp;   // along the row, then rows behind it
    return moveLL(site, a * ux[0] + b * vx[0], a * ux[1] + b * vx[1]);
  });
}
function saveSimLay() { try { localStorage.setItem(SIMLAY_KEY, JSON.stringify(S.simLay)); } catch (e) {} }
function spotIcon(n) { return L.divIcon({ className: 'spot', html: `<span>${n}</span>`, iconSize: [20, 20], iconAnchor: [10, 10] }); }
function drawSimSpots() {
  gSimPrev.clearLayers();
  const lay = S.simLay, custom = lay.layout === 'custom', n = +$('simCount').value || 0;
  $('simSpW').hidden = custom; $('simHdW').hidden = custom; $('simClearSpots').hidden = !custom;
  $('simLat').parentElement.hidden = custom;
  const spots = simSpots();
  $('simSpotInfo').textContent = custom ? `· ${spots.length} of ${n} placed` : '';
  if ($('tab-sim').hidden || (S.sim && S.sim.running)) return;
  spots.forEach((p, i) => {
    const m = L.marker(p, { icon: spotIcon(S.sim ? (S.sim.next_sysid || 1) + i : i + 1), draggable: true, keyboard: false, zIndexOffset: 1500 }).addTo(gSimPrev);
    m.on('dragend', () => {
      const ll = m.getLatLng();
      if (custom) lay.spots[i] = [ll.lat, ll.lng];
      else {                     // dragging any spot moves the whole layout
        const d = [ll.lat - p[0], ll.lng - p[1]];
        $('simLat').value = (+$('simLat').value + d[0]).toFixed(7); $('simLon').value = (+$('simLon').value + d[1]).toFixed(7);
      }
      saveSimLay(); drawSimSpots();
    });
  });
}
function applySimLayUI() {
  $('simLayout').value = S.simLay.layout; $('simSpacing').value = S.simLay.spacing; $('simHeading').value = S.simLay.heading;
  drawSimSpots();
}
$('simLayout').onchange = () => { S.simLay.layout = $('simLayout').value; saveSimLay(); drawSimSpots(); };
$('simSpacing').oninput = () => { S.simLay.spacing = +$('simSpacing').value; saveSimLay(); drawSimSpots(); };
$('simHeading').oninput = () => { S.simLay.heading = +$('simHeading').value; saveSimLay(); drawSimSpots(); };
['simLat', 'simLon', 'simCount'].forEach(id => $(id).addEventListener('input', drawSimSpots));
$('simClearSpots').onclick = () => { S.simLay.spots = []; saveSimLay(); drawSimSpots(); };
$('simPick').onclick = () => {
  if (S.tool?.k === 'simspot') return setTool(null);
  if (S.simLay.layout === 'custom' && S.simLay.spots.length >= (+$('simCount').value || 1)) S.simLay.spots = [];
  setTool({ k: 'simspot' });
};
function simSpotClick(ll) {
  if (S.simLay.layout === 'custom') {
    S.simLay.spots.push([ll.lat, ll.lng]);
    const n = +$('simCount').value || 1;
    if (S.simLay.spots.length >= n) setTool(null);
    else $('toolMsg').textContent = `Click spot ${S.simLay.spots.length + 1} of ${n}`;
  } else {
    $('simLat').value = ll.lat.toFixed(7); $('simLon').value = ll.lng.toFixed(7);
    setTool(null);
  }
  saveSimLay(); drawSimSpots();
}
$('simHere').onclick = () => { const c = map.getCenter(); $('simLat').value = c.lat.toFixed(7); $('simLon').value = c.lng.toFixed(7); drawSimSpots(); };
$('simStart').onclick = async () => {
  const n = +$('simCount').value, spots = simSpots();
  if (S.simLay.layout === 'custom' && spots.length < n)
    return addEvent({ level: 'warn', t: Date.now() / 1000, text: `Place all ${n} launch spots first (${spots.length} placed), or pick Row or Grid.` });
  $('simStart').disabled = true;
  const r = await call('sim_start', { engine: S.engine, count: n, groups: +$('simGroups').value,
    speedup: +$('simSpeed').value, lat: spots[0][0], lon: spots[0][1], dual: $('simDual').checked, homes: spots });
  $('simStart').disabled = false;
  if (r.ok) { S.fitted = false; gSimPrev.clearLayers(); }
};
$('simStop').onclick = () => confirmBox('Stop the simulation? Simulated drones disappear from the fleet.', () => call('sim_stop'), 'Stop');
$('simReset').onclick = () => confirmBox('Reset the simulation? Simulated drones are removed, with their plans, groups and formations. Real drones and their plans stay.', async () => {
  $('simReset').disabled = true;
  const r = await call('sim_reset');
  $('simReset').disabled = false;
  if (r.ok) forgetDrones(new Set(r.result.removed));
}, 'Reset');
/* drop removed drones from what only this window remembers: checked drones, the open one, both drafts */
function forgetDrones(gone) {
  S.vehicles = S.vehicles.filter(v => !gone.has(v.sysid));
  for (const id of gone) { delete S.byId[id]; S.selected.delete(id); }
  if (gone.has(S.focus)) S.focus = null;
  S.draft.drones = S.draft.drones.filter(id => !gone.has(id));
  saveDraft(); S.preview = null; drawPreview();
  S.fitted = false;
  renderFleet(); renderScope(); renderDetail(true); renderDronePick(true); updateMarkers();
  swarm.forget(gone);
}
$('simSpeed').onchange = () => { if (S.sim && S.sim.running) call('sim_speed', { speedup: +$('simSpeed').value }); };
$('sitlSave').onclick = () => call('sitl_path', { path: $('sitlPath').value });
$('sitlDl').onclick = () => call('sitl_download', { url: $('sitlUrl').value });
let simInit = false;
function renderSim(sim) {
  S.sim = sim;
  $('simBadge').hidden=!sim.running;
  if(sim.running) {
    const mixed=S.vehicles.some(v=>!sim.sysids.includes(v.sysid));
    $('simBadge').textContent=(mixed?'Mixed fleet · ':'Simulation · ')+(sim.engine==='fast'?'Fast':'SITL')+' · '+sim.count;
    $('simCount').value=sim.count; $('simGroups').value=sim.groups;
    if(S.engine!==sim.engine) setEngine(sim.engine);
  }
  for(const el of document.querySelectorAll('#engSeg button,#simCount,#simGroups,#simDual,#simLayout,#simSpacing,#simHeading,#simPick,#simHere,#simLat,#simLon,#simClearSpots')) el.disabled=sim.running;
  const st = $('simState');
  if (sim.running) {
    st.classList.add('on');
    st.textContent = `Running: ${sim.count} ${sim.engine === 'sitl' ? 'ArduPilot SITL' : 'fast'} drone(s)` +
      (sim.groups > 1 ? ` in ${sim.groups} swarms` : '') + ` at ${sim.speedup}× speed` +
      (sim.engine === 'sitl' ? ` · ${sim.alive}/${sim.count} autopilots running` : '');
  } else { st.classList.remove('on'); st.textContent = 'No simulation running.'; }
  $('simStart').disabled = sim.running;
  $('simStop').disabled = !sim.running;
  if (S._simRunning !== sim.running) { S._simRunning = sim.running; drawSimSpots(); }
  const t = sim.sitl;
  $('sitlFound').innerHTML = t.binary ? `✔ Using ArduCopter SITL at <b>${esc(t.binary)}</b>`
    : '<span class="warn">No ArduCopter SITL build found yet.</span> Point to one below (for example the one Mission Planner downloads for its simulator), or download one.';
  const d = t.download;
  $('sitlDlState').textContent = d.active ? `Downloading… ${(d.done / 1e6).toFixed(1)}${d.total ? ' / ' + (d.total / 1e6).toFixed(1) : ''} MB`
    : (d.error ? `Failed: ${d.error}` : '');
  $('sitlDl').disabled = d.active;
  if (!simInit) {
    simInit = true;
    applySimLayUI();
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
// recipients() is read again after the confirmation, so a changed group cancels the take-off.
function takeOff(recipients, result, blocked=takeoffBlock) {
  const alt=+$('toAlt').value, t=recipients(), simulation=t.ids.every(simulated);
  if (S.launchPending || blocked(t.ids)) return;
  confirmBox(`${simulation?'Simulation':'LIVE'} - ${t.label}. Switch to GUIDED, arm and climb to ${alt} m. Check clearance for each drone.`,
    async () => {
      if (S.launchPending || recipients().ids.join()!==t.ids.join() || blocked(t.ids) ||
          simulation!==t.ids.every(simulated)) {
        result.textContent='Takeoff cancelled. Review recipients and readiness.';
        return;
      }
      S.launchPending=true;
      result.textContent='';
      renderStation();
      try {
        const r=await call('takeoff',{scope:t.scope,alt,simulation});
        report(r,'Take off');
        result.textContent=r.ok ? t.ids.map(id=>{
          const status=r.result.skipped[id] || r.result.result[id];
          return '#'+id+' '+(status==='ok'?'climbing confirmed':status || 'unconfirmed');
        }).join(', ') : 'Check aircraft status. '+r.error;
      } finally {
        S.launchPending=false;
        renderStation();
      }
    }, 'Take off');
}
$('btnTakeoff').onclick = () => takeOff(target,$('commandResult'));
for (const [key,op] of [['btnMode','scope_mode'],['btnDisarm','disarm']]) {
  $(key).onclick=()=>{
    const t=target(), mode=$('flyMode').value;
    const action=op==='disarm'?'Disarm on ground':'Set mode to '+mode;
    if (needTarget(t,action)) confirmBox(action+' for '+t.label+'?',async()=>{
      const r=await call(op,{scope:t.scope,mode});
      report(r,action);
      $('commandResult').textContent=r.ok?t.ids.map(id=>'#'+id+' '+(r.result.skipped?.[id] ||
        (r.result.result[id]?action+' confirmed':'unconfirmed'))).join(', '):r.error;
    },action);
  };
}
$('btnFlyHere').onclick = () => {
  if (S.tool?.k === 'flyhere') return setTool(null);
  if (!needTarget(target(), 'Fly here')) return;
  setTool({ k: 'flyhere', target:target(), label:targetLabel() });
};
let flyMark = null;
function flyHereClick(ll, tool) {
  const active = () => !tool.run || S.runs.some(r => r.id === tool.run && r.state === 'running' &&
    r.leader === tool.leader && S.byId[r.leader]?.connected);
  if(!active()) return;
  const alt = tool.run ? '' : $('flyAlt').value;
  const t = tool.run ? {ids:[tool.leader], scope:{type:'drones',ids:[tool.leader]}, label:tool.label+' only. The formation will follow'} : tool.target || target();
  if (!needTarget(t, 'Fly here')) return;
  if (flyMark) map.removeLayer(flyMark);
  flyMark = L.circleMarker(ll, { radius: 7, color: cssv('--accent'), weight: 2, fillOpacity: .15 }).addTo(map);
  const clear = () => { if (flyMark) { map.removeLayer(flyMark); flyMark = null; } };
  confirmBox(`Fly here${alt === '' ? '' : ` at ${alt} m`}: ${t.label}?`, async () => {
    if(!active()) { clear(); addEvent({level:'warn',text:'Formation changed. Destination cancelled.',t:Date.now()/1000}); return; }
    setTimeout(clear, 15000);
    report(await call('fly_to', { scope: t.scope, run:tool.run, lat: ll.lat, lon: ll.lng, alt: alt === '' ? null : +alt }), 'Fly here');
  }, 'Fly here', clear);
}

/* ------------------------------------------------------------------ swarm: formation editor */
const altitude = createAltitude({S, $, esc, color, map, target, call, confirmBox, simulated});
const swarm = createSwarmPlanner({S, $, esc, color, call, confirmBox, scopeLabel, scopeIds, scope, setTool, fmtT, planOf, map, moveLL,
  flight:{takeOff,takeoffBlock,returnHome,landHere}});
const wizard = createPlanWizard({S, $, esc, color, rpc, map, setTool, touch, renderDraft, shapeOffsets: swarm.shapeOffsets, fmtT, fmtHa, areaM2, renderDronePick, renderLaunchUI});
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

/* ------------------------------------------------------------------ link health strip */
const LVL = { bad: 0, warn: 1, idle: 2, ok: 3 };
function linkText(l) {
  const r = l.radio;
  const sig = r ? (r.src === 'sik' ? ` · ${Math.round(Math.min(r.rssi, r.remrssi))} dBm, ${Math.round(Math.min(r.margin, r.remmargin))} dB margin`
                                   : r.rssi != null ? ` · ${Math.round(r.rssi)} dBm` : '') : '';
  return { short: `${l.drones.length} drone${l.drones.length === 1 ? '' : 's'} · ${Math.round(l.pps)}/s · ${l.loss}% lost${sig}`, sig };
}
function renderHealth(links) {
  const box = $('healthChips'), sorted = [...links].sort((a, b) => LVL[a.level] - LVL[b.level] || a.name.localeCompare(b.name));
  const html = sorted.map(l => `<span class="hl ${l.level}"><i></i><b>${esc(l.name)}</b><span class="m">${esc(l.level === 'idle' ? 'nothing heard yet' : linkText(l).short)}</span>${l.why && l.level !== 'idle' ? ` <span>${esc(l.why)}</span>` : ''}</span>`).join('');
  if (box._html !== html) { box.innerHTML = html; box._html = html; }
  const nb = links.filter(l => l.level === 'bad').length, nw = links.filter(l => l.level === 'warn').length;
  const worst = nb ? 'bad' : nw ? 'warn' : 'ok';
  $('health').className = worst;
  $('healthSum').textContent = !links.length ? 'No links: open Connections'
    : nb ? `${nb} link${nb > 1 ? 's' : ''} failing` + (nw ? `, ${nw} weak` : '')
    : nw ? `${nw} link${nw > 1 ? 's' : ''} weak` : `Links OK (${links.length})`;
}
$('health').onclick = () => $('btnConn').click();

/* ------------------------------------------------------------------ connections page */
let connKind = 'serial', connTimer = null, connBusy = false;
const connPick = new Set();
$('btnConn').onclick = () => { $('connDlg').showModal(); refreshConn(); connTimer = setInterval(refreshConn, 1500); };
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
const droneTag = (s) => `<span class="dot" style="background:${color(s)}"></span> ${esc(S.byId[s]?.name || 'Drone ' + s)}`;
function portRow(p) {
  let found, status, cls = '';
  if (p.link) { found = p.drones.length ? p.drones.map(droneTag).join(', ') : '<span class="muted">none yet</span>'; status = `<span class="lvl ok">connected</span> <span class="muted">${esc(p.link)}</span>`; cls = 'on'; }
  else if (p.probing) { found = '<span class="muted">listening…</span>'; status = ''; }
  else if (p.found != null) { found = `${droneTag(p.found)} <span class="muted">@ ${p.baud}</span>`; status = '<span class="muted">found, not connected</span>'; }
  else if (p.error) { found = '—'; status = `<span class="bad">${esc(p.error)}</span>`; }
  else if (p.scanned) { found = '<span class="muted">no drone heard</span>'; status = `<span class="muted">${p.radio ? 'radio not paired, or drone off?' : 'not MAVLink'}</span>`; }
  else { found = '<span class="muted">not scanned</span>'; status = ''; }
  const kind = p.radio ? 'telemetry radio' : p.autopilot ? 'flight controller (USB)' : '';
  const box = p.link ? '' : `<input type="checkbox" data-pp="${esc(p.device)}" ${connPick.has(p.device) || (p.found != null && !connPick.size) ? 'checked' : ''} aria-label="Pick ${esc(p.device)}">`;
  return `<tr class="${cls}"><td>${box}</td><td><b>${esc(p.device)}</b></td><td>${esc(p.description)}${kind ? `<div class="det">${kind}</div>` : ''}</td>
    <td class="found">${found}</td><td>${status}</td>
    <td>${p.link ? `<button class="sm" data-rm="${esc(p.link)}">Disconnect</button>` : ''}</td></tr>`;
}
async function refreshConn() {
  const r = await rpc('connections');
  if (!r.ok) return;
  const st = r.result;
  S.conn = st;
  $('setAutoRadios').checked = st.settings.auto_radios;
  $('setWifiDisc').checked = st.settings.wifi_discovery;
  const ph = st.ports.map(portRow).join('') || '<tr><td colspan="6" class="muted">No USB serial ports. Plug in the SiK ground radios (one per drone).</td></tr>';
  if ($('portRows')._html !== ph) { $('portRows').innerHTML = ph; $('portRows')._html = ph; }
  const ago = st.announced ? Math.max(0, Math.round(Date.now() / 1000 - st.announced)) : null;
  $('wifiInfo').textContent = st.settings.wifi_discovery
    ? `Listening on UDP 14550. Announcing to ${st.broadcast.join(', ')}${ago != null ? ` (last ${ago} s ago)` : ''}. Bridges in Wi-Fi client mode on the same network join by themselves.`
    : 'Automatic discovery is off. Bridges still connect if their UDP target is set to this computer, or with Add by IP.';
  const bh = st.bridges.map(b => `<tr><td><b>${esc(b.addr)}</b><div class="det">${esc(b.link)}</div></td>
      <td>${b.drones.length ? b.drones.map(droneTag).join(', ') : '<span class="muted">no drone yet</span>'}</td>
      <td>${b.rssi != null ? `${Math.round(b.rssi)} dBm` : '<span class="muted">—</span>'}</td>
      <td>${b.age < 3 ? '<span class="lvl ok">now</span>' : `<span class="lvl warn">${b.age} s ago</span>`}</td></tr>`).join('')
    || '<tr><td colspan="4" class="muted">No bridges heard yet.</td></tr>';
  if ($('bridgeRows')._html !== bh) { $('bridgeRows').innerHTML = bh; $('bridgeRows')._html = bh; }
  const health = Object.fromEntries((S.links || []).map(l => [l.name, l]));
  $('connRows').innerHTML = st.links.map(l => {
    const h = health[l.name];
    const hs = l.error ? `<span class="bad">${esc(l.error)}</span>` : h ? `<span class="lvl ${h.level}">${h.level === 'idle' ? 'waiting for data' : h.level === 'ok' ? 'good' : h.level === 'warn' ? 'weak' : 'failing'}</span>
      <div class="det">${h.level === 'idle' ? '' : esc(linkText(h).short)}${h.why ? ' · ' + esc(h.why) : ''}</div>` : '';
    return `<tr><td><b>${esc(l.name)}</b><div class="det">${esc(l.detail || l.kind)}${l.saved ? '' : ' · this session only'}</div></td>
      <td>${hs}</td><td>${l.drones.length ? l.drones.map(droneTag).join(' ') : '<span class="muted">none</span>'}</td>
      <td><button class="sm" data-rm="${esc(l.name)}">Disconnect</button></td></tr>`;
  }).join('') || '<tr><td colspan="4" class="muted">No connections.</td></tr>';
  if (!connBusy && st.scanning) $('connState').textContent = 'Listening on the ports…';
  $('connAll').disabled = $('connScan').disabled = connBusy || st.scanning;
  const cur = $('connPort').value;
  $('connPort').innerHTML = st.ports.map(p => `<option value="${esc(p.device)}">${esc(p.device)} · ${esc(p.description)}${p.radio ? ' (radio?)' : p.autopilot ? ' (autopilot USB)' : ''}</option>`).join('')
    || '<option value="">No serial ports found</option>';
  if (st.ports.some(p => p.device === cur)) $('connPort').value = cur;
  if (!$('connBaud').options.length) $('connBaud').innerHTML = st.bauds.map(b => `<option ${b === 57600 ? 'selected' : ''}>${b}</option>`).join('');
}
async function connRun(label, op, args = {}) {
  connBusy = true; $('connAll').disabled = $('connScan').disabled = true;
  $('connState').textContent = label;
  setTimeout(refreshConn, 300);
  const r = await call(op, args);
  connBusy = false;
  if (r.ok && op === 'conn_connect_all') {
    const c = r.result.connected, f = Object.entries(r.result.failed || {});
    $('connState').textContent = c.length ? `Connected ${c.length}: ${c.map(x => 'drone ' + x.sysid).join(', ')}` + (f.length ? ` · ${f.length} failed` : '')
      : 'No new drones found on the USB ports.' + (f.length ? ` ${f.length} failed.` : '');
  } else if (r.ok) $('connState').textContent = 'Scan finished.';
  connPick.clear();
  refreshConn();
}
$('connAll').onclick = () => connRun('Listening on every port for a few seconds…', 'conn_connect_all');
$('connScan').onclick = () => connRun('Listening on every port for a few seconds…', 'conn_scan');
$('connSel').onclick = () => {
  const devs = [...document.querySelectorAll('[data-pp]:checked')].map(i => i.dataset.pp);
  if (!devs.length) return ($('connState').textContent = 'Tick the ports to connect.');
  connRun(`Connecting ${devs.length} port(s)…`, 'conn_connect_all', { devices: devs });
};
$('portRows').addEventListener('change', (e) => {
  const c = e.target.closest('[data-pp]'); if (!c) return;
  if (!connPick.size) document.querySelectorAll('[data-pp]:checked').forEach(i => connPick.add(i.dataset.pp));
  c.checked ? connPick.add(c.dataset.pp) : connPick.delete(c.dataset.pp);
  $('portRows')._html = '';
});
$('setAutoRadios').onchange = async (e) => { await call('conn_settings', { auto_radios: e.target.checked }); refreshConn(); };
$('setWifiDisc').onchange = async (e) => { await call('conn_settings', { wifi_discovery: e.target.checked }); refreshConn(); };
$('wifiNow').onclick = async () => { await call('conn_announce'); refreshConn(); };
$('bridgeAdd').onclick = async () => { const r = await call('conn_add_bridge', { ip: $('bridgeIp').value }); if (r.ok) { $('bridgeIp').value = ''; refreshConn(); } };
for (const id of ['connRows', 'portRows']) $(id).addEventListener('click', (e) => {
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
renderSavedDrafts();
window.swarmctl = { S, map, wizard, markers, $, updateUploads };   // for automated UI tests and the browser console

/* ------------------------------------------------------------------ hover tips
   Any element with data-tip="Title|Body" explains itself after a short hover. Off with the
   Tips box in the footer (remembered). Tips never cover the control and never take clicks. */
(() => {
  const tip = $('tip'), box = $('tipsOn');
  let on = true, timer = null, cur = null;
  try { on = localStorage.getItem('swarmctl.tips') !== '0'; } catch (e) {}
  box.checked = on;
  box.onchange = () => { on = box.checked; try { localStorage.setItem('swarmctl.tips', on ? '1' : '0'); } catch (e) {} hide(); };
  function hide() { clearTimeout(timer); timer = null; cur = null; tip.hidden = true; }
  function show(el) {
    const [t, ...rest] = el.dataset.tip.split('|');
    const body = rest.join('|');
    tip.querySelector('b').textContent = body ? t : '';
    tip.querySelector('span').textContent = body || t;
    tip.hidden = false;
    const r = el.getBoundingClientRect(), w = tip.offsetWidth, h = tip.offsetHeight;
    let x = Math.min(Math.max(8, r.left + r.width / 2 - w / 2), innerWidth - w - 8);
    let y = r.bottom + 8;
    if (y + h > innerHeight - 8) y = r.top - h - 8;
    tip.style.left = x + 'px'; tip.style.top = Math.max(8, y) + 'px';
  }
  document.addEventListener('mouseover', (e) => {
    const el = e.target.closest && e.target.closest('[data-tip]');
    if (el === cur) return;
    hide();
    if (!el || (!on && el.id !== 'tipsOn' && !el.querySelector('#tipsOn'))) return;
    cur = el;
    timer = setTimeout(() => { if (cur === el && document.contains(el)) show(el); }, 450);
  });
  document.addEventListener('mousedown', hide, true);
  document.addEventListener('keydown', hide, true);
  document.addEventListener('scroll', hide, true);
})();
}
