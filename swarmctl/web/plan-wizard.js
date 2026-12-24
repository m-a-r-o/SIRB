/* New plan: pick one of four types, then follow its steps. The draft itself (area, drones, autosave,
   preview, saving) lives in app.js; this file owns what differs between the types. */
'use strict';
const PLAN_TYPES = {divided: 'Divided grid', cross: 'Cross grid', waypoints: 'Waypoints', single: 'Single drone', plugin: 'Plugin'};
const GRID_DEFAULTS = {altitude: 60, front_overlap: 80, side_overlap: 70, speed: 5, heading: '', trigger: 'distance',
  margin: '', gimbal: '', line_spacing: '', battery_min: 20, passes: 'together'};
const ROUTE_DEFAULTS = {points: [], leader: null, shape: 'v', spacing: 8, sep: 0, offsets: {}, photos_by: 'leader', altitude: 30, speed: 4};
const isGrid = t => ['divided', 'cross', 'single'].includes(t);

function createPlanWizard({S, $, esc, color, rpc, map, setTool, touch, renderDraft, shapeOffsets, fmtT, fmtHa, areaM2, renderDronePick, renderLaunchUI}) {
  const d = () => S.draft, type = () => d().type;
  const steps = [...document.querySelectorAll('#planSteps .pstep')];
  let selected = null, undo = [];                       // route editing: the chosen point, earlier versions
  const num = v => v === '' || v == null ? null : +v;
  const name = id => S.byId[id]?.name || 'Drone ' + id;
  const drones = () => type() === 'single' ? d().drones.slice(0, 1) : d().drones;

  /* ------------------------------------------------ picker and Back */
  document.querySelectorAll('.ptype').forEach(b => b.onclick = () => open(b.dataset.type));
  $('planBack').onclick = back;
  function open(t, plugin) {
    if (plugin && d().plugin.name !== plugin) d().plugin = {name: plugin, params: {}};
    d().type = t;
    (d().step ||= {})[t] ||= mine()[0].dataset.pstep;
    selected = null;
    S.preview = null;
    show();
    touch();
    if (t === 'waypoints' && !d().route.points.length) startRoute();
  }
  function back() {
    setTool(null);
    d().type = null;
    S.preview = null;
    show();
    touch();
  }
  function pluginButtons() {
    const more = S.missions.filter(m => !m.hidden);
    $('ptMore').hidden = !more.length;
    $('ptPlugins').innerHTML = more.map(m => `<button data-plugin="${esc(m.name)}" data-tip="${esc(m.name)}|${esc(m.description)}">${esc(m.name)}</button>`).join('');
    $('ptPlugins').querySelectorAll('button').forEach(b => b.onclick = () => open('plugin', b.dataset.plugin));
  }

  /* ------------------------------------------------ steps: one open at a time, any can be opened */
  const mine = () => steps.filter(li => li.dataset.for.split(' ').includes(isGrid(type()) ? 'grid' : type()));
  const current = () => { const k = (d().step ||= {})[type()], l = mine(); return l.find(x => x.dataset.pstep === k) || l[0]; };
  function setStep(key, scroll = true) {
    if (S.tool && ['draw', 'route', 'pick'].includes(S.tool.k)) setTool(null);
    (d().step ||= {})[type()] = key;
    render(); renderDraft();
    if (scroll) current()?.scrollIntoView({block: 'nearest'});
  }
  steps.forEach(li => {
    li.querySelector('.swhead').onclick = () => { setStep(li.dataset.pstep); touch(false); };
    if (li.dataset.pstep !== 'review') {
      const b = document.createElement('button');
      b.className = 'pnext';
      li.querySelector('.swbody').append(b);
      b.onclick = () => { const l = mine(); setStep(l[l.indexOf(li) + 1].dataset.pstep); touch(false); };
    }
  });
  const g = () => ({...GRID_DEFAULTS, ...d().grid});
  function summary(key) {
    const x = g(), r = d().route, n = drones().length;
    switch (key) {
      case 'area': return d().area.length ? fmtHa(areaM2(d().area)) + (d().nofly.length ? ` · ${d().nofly.length} no-fly` : '') : '';
      case 'route': return r.points.length ? `${r.points.length} point${r.points.length === 1 ? '' : 's'} · ${Math.round(routeLength())} m` : '';
      case 'drones': return n ? type() === 'waypoints' ? `${name(leader())} leads${n > 1 ? `, ${n - 1} follow${n === 2 ? 's' : ''}` : ''}` : n === 1 ? name(drones()[0]) : n + ' drones' : '';
      case 'camera': return `${x.altitude} m · ${x.front_overlap}% front · ${x.side_overlap}% side`;
      case 'flight': return `${x.speed} m/s · photos by ${x.trigger === 'off' ? 'hand' : x.trigger}`.replace('photos by hand', 'no photos');
      case 'commands': return d().commands.length ? d().commands.length + ' added' : 'None';
      case 'settings': return '';
      case 'formation': return n > 1 ? `${$('rtShape').selectedOptions[0]?.textContent || ''} · ${r.spacing} m` : n ? 'Leader only' : '';
      case 'photos': return r.photos_by === 'swarm' ? 'Whole swarm' : 'Leader only';
      case 'launch': return n > 1 ? $('loTakeoff').selectedOptions[0]?.textContent : '';
      default: return '';
    }
  }
  const done = key => key === 'area' ? d().area.length > 2 : key === 'route' ? d().route.points.length > 1 : key === 'drones' ? drones().length > 0
    : key === 'review' ? false : true;
  function render() {
    const picked = !!type();
    $('planPick').hidden = picked; $('planEdit').hidden = !picked;
    if (!picked) {
      document.querySelectorAll('.ptype').forEach(b => b.classList.toggle('started', !!d().step?.[b.dataset.type] && (b.dataset.type === 'waypoints' ? d().route.points : d().area).length > 0));
      return;
    }
    $('planType').textContent = type() === 'plugin' ? d().plugin.name : PLAN_TYPES[type()];
    $('gridPasses').hidden = type() !== 'cross';
    const list = mine(), cur = current();
    steps.forEach(li => {
      const i = list.indexOf(li);
      li.hidden = i < 0;
      if (i < 0) return;
      const on = li === cur, head = li.querySelector('.swhead');
      li.classList.toggle('open', on);
      li.classList.toggle('done', done(li.dataset.pstep));
      li.querySelector('.n').textContent = i + 1;
      head.setAttribute('aria-expanded', String(on));
      li.querySelector('.swbody').hidden = !on;
      li.querySelector('small').textContent = on ? '' : summary(li.dataset.pstep);
      const nx = li.querySelector('.pnext');
      if (nx && on) {
        nx.textContent = 'Next: ' + list[i + 1].querySelector('.t b').textContent.toLowerCase();
        nx.classList.toggle('primary', done(li.dataset.pstep));
      }
    });
    live();
  }

  /* ------------------------------------------------ grid: camera, height, overlaps */
  function camera() {
    const c = d().grid.camera;
    return c || {...presets()[0]};
  }
  const presets = () => S.cameras || [];
  function cameraForm() {
    const c = camera(), custom = !presets().some(p => p.name === c.name);
    $('cam').innerHTML = presets().map(p => `<option>${esc(p.name)}</option>`).join('') + '<option value="custom">Custom…</option>';
    $('cam').value = custom ? 'custom' : c.name;
    $('camCustom').hidden = !custom;
    document.querySelectorAll('[data-cam]').forEach(i => { if (i !== document.activeElement) i.value = c[i.dataset.cam] || ''; });
    $('camPortrait').value = c.portrait ? '1' : '';
  }
  $('cam').onchange = () => {
    const old = camera(), p = presets().find(x => x.name === $('cam').value);
    d().grid.camera = p ? {...p, portrait: old.portrait} : {...old, name: 'Custom'};
    cameraForm(); detail(); touch();
  };
  document.querySelectorAll('[data-cam]').forEach(i => i.oninput = () => {
    d().grid.camera = {...camera(), [i.dataset.cam]: +i.value || 0};
    detail(); touch();
  });
  $('camPortrait').onchange = () => { d().grid.camera = {...camera(), portrait: !!$('camPortrait').value}; detail(); touch(); };
  document.querySelectorAll('[data-g]').forEach(i => i.addEventListener('input', () => {
    d().grid[i.dataset.g] = i.tagName === 'SELECT' ? i.value : i.value === '' ? '' : +i.value;
    if (['altitude', 'front_overlap', 'side_overlap', 'speed', 'line_spacing'].includes(i.dataset.g)) detail();
    touch();
  }));
  // Height and ground detail are two views of the same thing. The server does the sum.
  let mathN = 0, maths = null;
  async function detail(from) {
    const x = g(), n = ++mathN;
    if (!from && !(x.altitude > 0)) return;
    const r = await rpc('camera_math', {camera: camera(), ...(from ? {detail: from} : {height: x.altitude}), front: x.front_overlap || 0,
      side: x.side_overlap || 0, speed: x.speed || 1, line_spacing: num(x.line_spacing)});
    if (n !== mathN) return;
    maths = r.ok ? r.result : null;
    if (!r.ok) return;
    if (from) {
      d().grid.altitude = +r.result.height.toFixed(1);
      document.querySelector('[data-g="altitude"]').value = d().grid.altitude;
      touch();
    } else if (document.activeElement !== $('gsd')) $('gsd').value = r.result.ground_detail_cm.toFixed(2);
    render();
  }
  $('gsd').oninput = () => { if (+$('gsd').value > 0) detail(+$('gsd').value); };
  $('gsd').onblur = () => detail();
  const gridList = createCommandList({S, esc, box: $('gridCommands'), get: () => d().commands, pick: pickPlace,
    whens: [['start', 'Start', 'Once, when the first line starts.'], ['line_start', 'Each line', 'Every time a survey line starts.'],
            ['line_end', 'Line ends', 'Every time a survey line ends.'], ['end', 'End', 'Once, after the last line, before flying home.']],
    changed: (redraw = true) => { if (redraw) gridList.render(); render(); touch(); }});
  function gridParams() {
    const x = g(), out = {cross: type() === 'cross', camera: camera(), commands: d().commands};
    for (const k of Object.keys(GRID_DEFAULTS)) if ((k !== 'passes' || out.cross) && x[k] !== '' && x[k] != null) out[k] = x[k];
    return out;
  }

  /* ------------------------------------------------ live numbers and warnings */
  const tile = (v, label, tip, bad) => `<div data-tip="${label}|${tip}"><b class="${bad ? 'bad' : ''}">${v}</b><span>${label}</span></div>`;
  function live() {
    const p = S.preview, L_ = p?.layer, box = $('planLive');
    const info = L_?.info || p?.grid?.info;
    box.hidden = type() === 'plugin';
    if (isGrid(type())) {
      const m = info?.line_spacing_m ? info : maths, off = g().trigger === 'off';
      const longest = L_ ? Math.max(...Object.values(L_.stats).map(s => s.est_time_s)) : 0;
      box.innerHTML = tile(m ? (+m.line_spacing_m).toFixed(1) + ' m' : '–', 'lines', 'Distance between survey lines.')
        + tile(m && !off ? (+m.photo_spacing_m).toFixed(1) + ' m' : '–', 'photos every', 'Distance between photos along a line.')
        + tile(info && !off ? info.photos : '–', 'photos', 'On the survey lines, all drones together.')
        + tile(info?.area_m2 ? fmtHa(info.area_m2) : '–', 'area', 'The area you drew.')
        + tile(L_ ? fmtT(longest) : '–', 'flight time', 'The longest flight, from take-off to landing. An estimate without wind.')
        + tile(L_ ? L_.info.batteries : '–', L_?.info.batteries === 1 ? 'battery' : 'batteries', 'For the whole plan. Each battery lands with a fifth left.', L_ && L_.info.batteries > L_.drones.length)
        + (info?.timing ? tile(Math.round(info.timing.gap_m) + ' m', 'closest pass', 'The nearest any two drones are planned to come at the same height. In flight SIRB slows one down to keep them apart.') : '');
      const fast = m && m.too_fast && !off;
      const v = fast ? Math.floor(m.max_speed * 10 + 1e-6) / 10 : 0;
      setWarn(fast ? `<div class="warnbox"><span>⚠ Too fast for this camera: a photo every ${(+m.photo_interval_s).toFixed(1)} s.</span><button class="sm" data-speed="${v}">Use ${v} m/s</button></div>` : '');
    } else if (type() === 'waypoints') {
      const longest = L_ ? Math.max(...Object.values(L_.stats).map(s => s.est_time_s)) : 0;
      box.innerHTML = tile(Math.round(routeLength()) + ' m', 'route', 'From the first point to the last.')
        + tile(L_ ? fmtT(longest) : '–', 'flight time', 'Until the last drone has landed. An estimate without wind.')
        + tile(L_ ? L_.info.photos : '–', 'photos', 'About how many, all drones together.');
      setWarn('');
    } else setWarn('');
  }
  function setWarn(html) { if ($('planWarn')._html !== html) $('planWarn').innerHTML = $('planWarn')._html = html; }
  $('planWarn').onclick = e => {
    const b = e.target.closest('[data-speed]');
    if (!b) return;
    d().grid.speed = +b.dataset.speed;
    document.querySelector('[data-g="speed"]').value = b.dataset.speed;
    detail(); touch();
  };

  /* ------------------------------------------------ route */
  const pts = () => d().route.points;
  const leader = () => d().drones.includes(d().route.leader) ? d().route.leader : d().drones[0] ?? null;
  const followers = () => d().drones.filter(s => s !== leader());
  const routeLength = () => pts().slice(1).reduce((m, p, i) => m + map.distance([pts()[i].lat, pts()[i].lon], [p.lat, p.lon]), 0);
  function edit(fn, keep = false) {                    // one undoable change
    undo.push(JSON.stringify(pts()));
    if (undo.length > 100) undo.shift();
    fn(pts());
    routeChanged(keep);
  }
  function routeChanged(keep) {
    if (selected != null && selected >= pts().length) selected = null;
    if (!keep) pointForm();
    pointList(); renderDraft(); render(); touch();
  }
  function startRoute() {
    if (S.tool?.k === 'route') return setTool(null);
    setTool({k: 'route', msg: 'Click to add points · Drag to adjust', done: true, finish: () => { $('rtDraw').textContent = 'Add points'; renderDraft(); },
      add: ll => { edit(a => a.push({lat: ll.lat, lon: ll.lng})); }});
    $('rtDraw').textContent = 'Done';
    renderDraft();
  }
  $('rtDraw').onclick = startRoute;
  const undoRoute = () => { if (undo.length) { d().route.points = JSON.parse(undo.pop()); routeChanged(); } };
  $('rtUndo').onclick = undoRoute;
  document.addEventListener('keydown', e => {
    if ((e.ctrlKey || e.metaKey) && e.key === 'z' && type() === 'waypoints' && !$('tab-new').hidden && !e.target.closest('input,select,textarea,dialog')) { e.preventDefault(); undoRoute(); }
  });
  $('rtClear').onclick = () => { if (pts().length) { setTool(null); edit(a => a.splice(0)); } };
  $('rtNofly').onclick = () => $('drawNofly').click();
  for (const [id, k] of [['rtAlt', 'altitude'], ['rtSpeed', 'speed']]) $(id).oninput = () => { d().route[k] = +$(id).value || ''; pointList(); touch(); };
  const acts = p => (p.actions || []).map(a => routeList.label(a)).join(', ');
  function pointList() {
    const r = d().route;
    $('rtPoints').innerHTML = pts().map((p, i) => `<li class="${i === selected ? 'on' : ''}"><button class="rtpick" data-pt="${i}"><span class="n">${i + 1}</span>
        <span>${p.alt || r.altitude} m · ${p.speed || r.speed} m/s${p.wait ? ` · wait ${p.wait} s` : ''}<br><span class="rtsum">${esc(acts(p))}</span></span></button>
      <button class="ghost sm" data-mv="${i}:-1" aria-label="Earlier" ${i ? '' : 'disabled'}>↑</button><button class="ghost sm" data-mv="${i}:1" aria-label="Later" ${i < pts().length - 1 ? '' : 'disabled'}>↓</button>
      <button class="ghost sm" data-rm="${i}" aria-label="Delete point ${i + 1}">✕</button></li>`).join('');
    $('rtUndo').disabled = !undo.length;
    $('rtClear').disabled = !pts().length;
    $('rtNoflyList').innerHTML = d().nofly.map((z, k) => `<div class="row"><span class="muted">No-fly zone ${k + 1} · ${fmtHa(areaM2(z))}</span><button class="ghost sm" data-nf="${k}">Delete</button></div>`).join('');
  }
  $('rtNoflyList').onclick = e => { const b = e.target.closest('[data-nf]'); if (b) { d().nofly.splice(+b.dataset.nf, 1); routeChanged(true); } };
  $('rtPoints').onclick = e => {
    const b = e.target.closest('button');
    if (!b) return;
    if (b.dataset.pt) select(+b.dataset.pt);
    else if (b.dataset.rm) edit(a => { a.splice(+b.dataset.rm, 1); if (selected === +b.dataset.rm) selected = null; });
    else if (b.dataset.mv) {
      const [i, dir] = b.dataset.mv.split(':').map(Number);
      edit(a => { [a[i], a[i + dir]] = [a[i + dir], a[i]]; if (selected === i) selected = i + dir; });
    }
  };
  function select(i) { selected = selected === i ? null : i; pointForm(); pointList(); renderDraft(); }
  function pointForm() {
    const box = $('rtPoint'), p = pts()[selected], r = d().route;
    box.hidden = !p;
    if (!p) return;
    box.innerHTML = `<h4>Point ${selected + 1}</h4><div class="pgrid">
        <label>Height (m)<input data-pf="alt" type="number" min="5" max="120" step="any" value="${p.alt ?? ''}" placeholder="${r.altitude}"></label>
        <label data-tip="Speed|On the way to this point.">Speed (m/s)<input data-pf="speed" type="number" min="0.5" max="15" step="any" value="${p.speed ?? ''}" placeholder="${r.speed}"></label>
        <label data-tip="Wait|Hover here after the actions.">Wait (s)<input data-pf="wait" type="number" min="0" max="3600" step="any" value="${p.wait ?? ''}" placeholder="0"></label></div>
      <h4 style="margin-top:10px" data-tip="Actions|Run when the leader reaches this point, in this order.">Actions</h4><div id="rtActions"></div>`;
    box.querySelectorAll('[data-pf]').forEach(i => i.oninput = () => edit(a => { if (i.value === '') delete a[selected][i.dataset.pf]; else a[selected][i.dataset.pf] = +i.value; }, true));
    $('rtActions').append(actionBox);
    routeList.render();
  }
  const actionBox = document.createElement('div');
  const routeList = createCommandList({S, esc, box: actionBox, pick: pickPlace, get: () => pts()[selected] ? (pts()[selected].actions ||= []) : [],
    changed: (redraw = true) => { if (redraw) routeList.render(); pointList(); render(); touch(); }});
  function pickPlace(msg, fn) {
    setTool({k: 'pick', msg, pick: ll => fn(ll)});
  }
  function drawRoute(group, editable) {
    if (type() !== 'waypoints' || !pts().length) return;
    const ll = pts().map(p => [p.lat, p.lon]);
    const lines = [['#11293f', 6], ['#53ead9', 3]].map(([c, w]) => L.polyline(ll, {color: c, weight: w, interactive: false}).addTo(group));
    ll.forEach((p, i) => {
      const pin = L.marker(p, {icon: L.divIcon({className: 'routePin' + (editable ? ' big' : '') + (selected === i ? ' sel' : ''), html: String(i + 1), iconSize: [24, 24]}),
        draggable: editable, interactive: editable, zIndexOffset: 2200, title: 'Point ' + (i + 1), keyboard: false}).addTo(group);
      if (!editable) return;
      pin.on('click', () => select(i));
      pin.on('drag', e => { const q = ll.slice(); q[i] = [e.latlng.lat, e.latlng.lng]; lines.forEach(l => l.setLatLngs(q)); });
      pin.on('dragend', () => { const q = pin.getLatLng(); edit(a => { a[i].lat = q.lat; a[i].lon = q.lng; }); });
      if (i + 1 < ll.length) {
        const n = ll[i + 1], mid = [(p[0] + n[0]) / 2, (p[1] + n[1]) / 2];
        const insert = q => edit(a => { a.splice(i + 1, 0, {lat: q.lat, lon: q.lng}); if (selected > i) selected++; });
        const m = L.marker(mid, {icon: L.divIcon({className: 'vtx mid', iconSize: [12, 12]}), draggable: true, keyboard: false, zIndexOffset: 1900}).addTo(group);
        m.on('drag', e => { const q = ll.slice(); q.splice(i + 1, 0, [e.latlng.lat, e.latlng.lng]); lines.forEach(l => l.setLatLngs(q)); });
        m.on('dragend', () => insert(m.getLatLng()));
        m.on('click', () => insert(m.getLatLng()));
      }
    });
    pts().forEach(p => (p.actions || []).filter(a => a.x && a.y && !a.raw).forEach(a =>
      L.circleMarker([a.x, a.y], {radius: 5, color: '#53ead9', weight: 2, fill: false}).bindTooltip(esc(routeList.label(a))).addTo(group)));
  }

  /* ------------------------------------------------ leader and formation */
  $('rtLeader').onchange = () => { d().route.leader = +$('rtLeader').value; preset(); formation(); touch(); };
  function preset() {
    const r = d().route, f = followers();
    if (r.shape === 'custom') {
      f.forEach(s => { r.offsets[s] ||= [0, 0, 0]; });
      return;
    }
    const v = shapeOffsets(r.shape, f.length, +r.spacing || 8, +r.sep || 0);
    r.offsets = Object.fromEntries(f.map((s, i) => [s, v[i]]));
  }
  for (const [id, k] of [['rtShape', 'shape'], ['rtSpacing', 'spacing'], ['rtSep', 'sep']]) $(id).oninput = () => {
    d().route[k] = k === 'shape' ? $(id).value : $(id).value === '' ? '' : +$(id).value;
    preset(); formation(id); touch();
  };
  function formation(typing) {
    const r = d().route, f = followers(), lead = leader();
    $('rtShape').innerHTML ||= [...document.querySelectorAll('#fmShape option')].map(o => o.outerHTML).join('');
    if (typing !== 'rtShape') $('rtShape').value = r.shape;
    if (typing !== 'rtSpacing') $('rtSpacing').value = r.spacing;
    if (typing !== 'rtSep') $('rtSep').value = r.sep;
    $('rtSpacing').disabled = $('rtSep').disabled = r.shape === 'custom';
    $('rtLeaderW').hidden = type() !== 'waypoints' || !d().drones.length;
    $('rtLeader').innerHTML = d().drones.map(s => `<option value="${s}">${esc(name(s))}</option>`).join('');
    $('rtLeader').value = String(lead);
    const ext = Math.max(8, ...f.flatMap(s => (r.offsets[s] || [0, 0]).slice(0, 2).map(Math.abs))), k = 40 / ext;
    const dot = (s, o) => `<circle cx="${o[0] * k}" cy="${-o[1] * k}" r="4" fill="${color(s)}"/><text x="${o[0] * k}" y="${-o[1] * k + 1.4}" style="fill:#000">${s}</text>` +
      (o[2] ? `<text x="${o[0] * k}" y="${-o[1] * k + 8.5}">${o[2] > 0 ? '+' : ''}${o[2]} m</text>` : '');
    $('rtSvg').innerHTML = `<line class="grid" x1="0" y1="-50" x2="0" y2="50"/><line class="grid" x1="-50" y1="0" x2="50" y2="0"/><text x="0" y="-45">↑ first leg</text>`
      + (lead != null ? `<circle r="5.6" fill="none" stroke="currentColor" stroke-width=".8"/>` + dot(lead, [0, 0, 0]) : '') + f.map(s => dot(s, r.offsets[s] || [0, 0, 0])).join('');
    if (!$('rtTable').contains(document.activeElement))
      $('rtTable').innerHTML = '<tr><th>Drone</th><th>Right</th><th>Forward</th><th>Up</th></tr>' + f.map(s => `<tr><td>${esc(name(s))}</td>` +
        [0, 1, 2].map(i => `<td><input type="number" step="0.5" data-ro="${s}:${i}" value="${(r.offsets[s] || [0, 0, 0])[i]}"></td>`).join('') + '</tr>').join('');
    document.querySelectorAll('#rtPhotos button').forEach(b => b.classList.toggle('on', b.dataset.by === r.photos_by));
    render();
  }
  $('rtTable').oninput = e => {
    const [s, i] = e.target.dataset.ro.split(':').map(Number), r = d().route;
    r.shape = 'custom';
    (r.offsets[s] ||= [0, 0, 0])[i] = +e.target.value || 0;
    formation(); touch();
  };
  document.querySelectorAll('#rtPhotos button').forEach(b => b.onclick = () => { d().route.photos_by = b.dataset.by; formation(); touch(); });
  function dronesChanged() { if (type() === 'waypoints') { preset(); formation(); } else { $('rtLeaderW').hidden = true; render(); } }

  /* ------------------------------------------------ to and from the draft */
  function show() {
    pluginButtons();
    const x = g(), r = d().route;
    document.querySelectorAll('[data-g]').forEach(i => { i.value = x[i.dataset.g] ?? ''; });
    if (S.cameras) cameraForm();
    $('rtAlt').value = r.altitude; $('rtSpeed').value = r.speed;
    undo = []; selected = null;
    pointForm(); pointList();
    if (S.commands) gridList.render();
    renderLaunchUI();
    renderDronePick(true);
    render(); renderDraft();
    if (isGrid(type())) detail();
  }
  function request() {
    const r = d().route, t = type();
    const launch = {...d().launch};
    if (t === 'waypoints' && launch.takeoff === 'distance') launch.takeoff = 'gap';
    const base = {nofly: d().nofly, name: d().name.trim(), launch, drones: drones(), area: d().area};
    if (isGrid(t)) return {...base, kind: t === 'single' ? 'individual' : 'split', mission_type: 'Photo grid', params: gridParams()};
    if (t === 'waypoints') return {...base, kind: 'route', mission_type: 'Waypoints', area: [], drones: d().drones.length ? [leader(), ...followers()] : [],
      params: {points: pts(), offsets: Object.fromEntries(followers().map(s => [s, r.offsets[s] || [0, 0, 0]])), photos_by: r.photos_by, altitude: num(r.altitude), speed: num(r.speed)}};
    return {...base, kind: 'split', mission_type: d().plugin.name, params: {...d().plugin.params}};
  }
  const ready = () => type() === 'waypoints' ? pts().length > 1 : d().area.length > 2;
  const editingRoute = () => type() === 'waypoints' && !$('tab-new').hidden && (!S.tool || S.tool.k === 'route');
  return {open, back, show, render, request, ready, drones, drawRoute, editingRoute, dronesChanged, setStep, gridParams, pointList, detail};
}

/* A draft from an older version: one mission type with free settings. */
function upgradeDraft(o, fresh) {
  const out = {...fresh, ...Object.fromEntries(['id', 'name', 'area', 'nofly', 'pending', 'drones', 'launch'].filter(k => o[k] != null).map(k => [k, o[k]]))};
  const p = o.params || {};
  if (!o.mission_type || o.mission_type === 'Grid survey') {
    out.type = o.kind === 'individual' ? 'single' : 'divided';
    Object.assign(out.grid, {altitude: 40, speed: 5, line_spacing: 20});        // what blank fields meant
    for (const [a, b] of [['altitude', 'altitude'], ['speed', 'speed'], ['heading', 'heading'], ['lane_spacing', 'line_spacing']])
      if (p[a] != null && p[a] !== '') out.grid[b] = +p[a];
    if (!(+p.trigger_distance > 0)) out.grid.trigger = 'off';
  } else { out.type = 'plugin'; out.plugin = {name: o.mission_type, params: p}; }
  return out;
}
