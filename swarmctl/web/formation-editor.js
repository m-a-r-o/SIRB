/* Formation drafts own an explicit member list. Manual commands use a different target. */
'use strict';
function createSwarmPlanner({S, $, esc, color, call, confirmBox, scopeLabel, scopeIds, scope, setTool, fmtT, planOf, map, moveLL, flight}) {
// The tab is one list of steps in the order they are flown. Steps 1-5 edit the draft, 6-7 follow a run.
const STEP = {ready:1, people:2, shape:3, launch:4, check:5, fly:6, land:7};
const BODY = {1:'swReady', 2:'swPeople', 3:'swLayout', 4:'swLaunch', 5:'swReview', 6:'swMonitor', 7:'swLand'};
const NEXT = {1:'choose who flies', 2:'choose the shape', 3:'take off', 4:'check and start', 6:'land'};
const guide = createSwarmGuide();
const FM = {leader:null, followers:new Set(), offsets:{}};
let ids = [], source = '', sourceIds = [], observed = '', conflict = false;
let step = STEP.ready, reached = STEP.ready, draftRun = null, ownRun = null, initialized = false, dirty = false, pending = false;
let revision = 0, pass = '', checking = false, report = [], join = null, lastStatus = '', notice = '';
let selectedRun = null, stopPending = new Set(), runningKey = '', previous, layoutKey = '';
let simulatedIds = [];
let priorRoles = null;
const list = a => [...new Set(a)].sort((x,y) => x-y);
const name = id => S.byId[id]?.name || 'Drone ' + id;
const label = id => name(id) + ' (#' + id + ')';
const flying = v => v?.flight_state === 'Flying';
const sim = id => (S.sim?.sysids || []).includes(id);
const route = createFormationRoute({S, $, map, moveLL, setTool, changed:()=>{ invalidate(); render(); }});
const shapes = createShapeButtons({S, $, esc, color, map, call});
const kind = id => sim(id) ? 'Simulator' : 'Connected fleet';
const runs = () => (S.runs || []).filter(r => ['running','starting','holding'].includes(r.state));
const participants = r => [r.leader, ...r.followers.map(f => f.sysid)].filter(s => s != null);
const top = () => JSON.stringify([$('scope').value,list(scopeIds(scope()))]);
const members = key => list(key === 'fleet' ? S.vehicles.map(v => v.sysid) : key === 'sel' ? [...S.selected] :
  key.startsWith('g:') ? S.groups[key.slice(2)] || [] : ids);
function setHtml(node, html) {
  if (node._html !== html) { node.innerHTML = html; node._html = html; }
}
const editing = () => step <= STEP.check;
function setStep(n) {
  if (['flyhere','route'].includes(S.tool?.k)) setTool(null);
  step = n; reached = Math.max(reached, n);
  render(); reveal();
}
// Keep the open step's controls in view, above all Stop formation, when the list is taller than the panel.
function reveal() {
  const panel=$('plan'), li=document.querySelector('#tab-swarm .swstep.open');
  panel.scrollTop=0;
  const box=panel.getBoundingClientRect(), at=li.getBoundingClientRect();
  if(step===STEP.fly || at.bottom>box.bottom) panel.scrollTop=at.top-box.top-panel.querySelector('.tabs').offsetHeight;
}
function invalidate(reason = '') {
  revision++; draftRun = null;
  lastStatus = '';
  checking = false; pass = ''; report = []; join = null; notice = reason;
  if ($('swConfirm').open) $('swConfirm').close();
}
function saveLayout() {
  return {shape:$('fmShape').value, spacing:$('fmSpacing').value, height:$('fmStep').value,
    offsets:JSON.parse(JSON.stringify(FM.offsets))};
}
function restore(l) {
  $('fmShape').value = l.shape;
  $('fmSpacing').value = l.spacing;
  $('fmStep').value = l.height;
  FM.offsets = l.offsets;
  layoutKey = ''; invalidate(); render();
}
function revisePeople(next, key, leader = FM.leader, custom = false) {
  priorRoles = null;
  ids = list(next);
  source = key; sourceIds = members(key);
  observed = top(); conflict = false;
  FM.leader = ids.includes(leader) ? leader : ids[0] ?? null;
  FM.followers = new Set(ids.filter(s => s !== FM.leader));
  dirty = custom;
  previous = null;
  if ($('fmShape').value === 'custom') $('fmShape').value = 'v';
  invalidate(); preset(); layoutKey = '';
}
function choose(next, key, leader) {
  const swap = leader != null && leader !== FM.leader && key === source && list(next).join() === ids.join();
  const saved = swap ? { leader: FM.leader, layout: saveLayout() } : null;
  const apply = () => {
    revisePeople(next,key,leader,true);
    priorRoles = saved;
    render();
  };
  if ($('fmShape').value === 'custom') {
    render();
    confirmBox('Changing participants or roles resets custom positions to a V. Continue?', apply, 'Reset positions',render);
  } else apply();
}
function syncTarget() {
  if (!initialized) {
    initialized = true;
    revisePeople(scopeIds(scope()), $('scope').value, null);
  }
  const missing = source.startsWith('g:') && !S.groups[source.slice(2)];
  if (observed !== top() || sourceIds.join() !== members(source).join() || missing) {
    if (!dirty && !ids.length && !missing && scopeIds(scope()).length) {
      revisePeople(scopeIds(scope()), $('scope').value, null);
    } else if (!conflict) {
      invalidate(); conflict = true;
    }
  }
}
function showPeople() {
  const options = [['fleet','Entire fleet'], ['sel','Checked drones'],
    ...Object.keys(S.groups).map(g => ['g:'+g,g]), ['custom','Custom selection']];
  if (!options.some(([k])=>k===source)) options.push([source,source.slice(2)+' (unavailable)']);
  setHtml($('swSource'),options.map(([k,t])=>`<option value="${esc(k)}">${esc(t)} (${members(k).length})</option>`).join(''));
  $('swSource').value = source;
  $('swChecked').textContent = 'Use checked (' + S.selected.size + ')';
  $('swChecked').disabled = !S.selected.size;
  $('swMembers').textContent = $('swPicker').hidden ? 'Edit members' : 'Done';
  if (!$('swPicker').hidden) showPicker();

  setHtml($('behLeader'),ids.map(s=>`<option value="${s}">${esc(label(s))}</option>`).join(''));
  $('behLeader').value = String(FM.leader);
  $('behLeader').disabled = !ids.length;
  $('swUndoLeader').hidden = !priorRoles || conflict;
  setHtml($('swRoles'),ids.map(s=>{
    const v=S.byId[s], plan=planOf(s);
    const issue = !v?.connected?'Disconnected':v.behavior?'In formation':plan?plan.name+' · '+plan.status:'';
    return `<div class="member"><span><i style="background:${color(s)}"></i>${esc(name(s))}${issue?`<small>${esc(issue)}</small>`:''}</span><span>${s===FM.leader?'Leader':'Follower'}</span></div>`;
  }).join(''));
}
function showPicker() {
  const visible = filtered();
  $('swAll').textContent = 'Select visible ('+visible.length+')';
  setHtml($('behFollowers'),visible.map(s => `<label><input type="checkbox" data-member="${s}" ${ids.includes(s)?'checked':''}> ${esc(label(s))} ${esc(S.byId[s]?.group || '')}</label>`).join('') || 'No matching drones.');
  $('behFollowers').querySelectorAll('input').forEach(c=>c.checked=ids.includes(+c.dataset.member));
}
function filtered() {
  const q=$('swFind').value.trim().toLowerCase();
  return list([...S.vehicles.map(v=>v.sysid),...ids]).filter(s=>(label(s)+' '+(S.byId[s]?.group||'')).toLowerCase().includes(q));
}
$('swSource').onchange = e => {
  const key=e.target.value;
  $('swPicker').hidden = key !== 'custom';
  choose(members(key),key,null);
};
$('swMembers').onclick = () => { $('swPicker').hidden = !$('swPicker').hidden; showPeople(); };
$('swFind').oninput = showPeople;
$('swAll').onclick = () => choose([...ids,...filtered()],'custom');
$('swNone').onclick = () => { const visible=filtered(); choose(ids.filter(s=>!visible.includes(s)),'custom'); };
$('swChecked').onclick = () => choose([...S.selected],'sel',null);
$('behFollowers').onchange = e => {
  const s=+e.target.dataset.member;
  choose(e.target.checked ? [...ids,s] : ids.filter(id=>id!==s),'custom');
};
$('behLeader').onchange = e => choose(ids,source,+e.target.value);
$('swUndoLeader').onclick = () => {
  if (!priorRoles || conflict) return;
  const {leader,layout}=priorRoles;
  revisePeople(ids,source,leader,true);
  restore(layout);
};
$('swUseTarget').onclick = () => { step=STEP.people; choose(scopeIds(scope()),$('scope').value,null); };
$('swKeep').onclick = () => {
  source='custom'; sourceIds=[...ids]; observed=top(); conflict=false; dirty=true; invalidate(); render();
};
$('scope').addEventListener('change',()=>{ if (!$('tab-swarm').hidden) render(); });
function preset() {
  const vals=shapeOffsets($('fmShape').value,FM.followers.size,+$('fmSpacing').value,+$('fmStep').value);
  FM.offsets=Object.fromEntries([...FM.followers].map((id,i)=>[id,vals[i]]));
}
function changePreset(k) {
  const old = saveLayout();
  const update=()=>{
    previous=old; $('fmShape').value=k; preset();
    for(const id of FM.followers) if(old.offsets[id]) FM.offsets[id][2]=old.offsets[id][2];
    invalidate(); render();
  };
  if (old.shape==='custom') confirmBox('Replace custom positions with this preset?',update,'Replace positions');
  else update();
}
let displayed = 'v';
$('fmShape').onchange=e=>{ const k=e.target.value; e.target.value=displayed; changePreset(k); };
$('swResetShape').onclick=()=>changePreset('v');
$('swUndo').onclick=()=>{ if(previous){ const l=previous; previous=null; restore(l); } };
for(const id of ['fmSpacing','fmStep']) {
  $(id).onfocus=()=>{ previous=saveLayout(); };
  $(id).oninput=()=>{ invalidate();
    if (validLayout()) {
      if (id==='fmStep') [...FM.followers].forEach((s,i)=>{ FM.offsets[s][2]=+((i+1)*+$('fmStep').value).toFixed(2); });
      else {
        const old=FM.offsets;
        preset();
        for (const s of FM.followers) FM.offsets[s][2]=old[s][2];
      }
    }
    render(); };
}
function validLayout() {
  return $('fmSpacing').value!=='' && $('fmSpacing').validity.valid && $('fmStep').validity.valid;
}
$('swExpand').onclick=()=>{
  $('swCanvas').append($('fmSvg')); $('swLarge').showModal();
};
$('swShrink').onclick=()=>$('swLarge').close();
$('swLarge').onclose=()=>$('swDiagram').prepend($('fmSvg'));
$('fmCapture').onclick = async () => {
  const rev=revision;
  const north = (behParams().turn_with || '').startsWith('north');
  const r = await call('capture_offsets', { leader:FM.leader, followers:[...FM.followers], north });
  if(rev!==revision) return;
  if(!r.ok || [...FM.followers].some(s=>!r.result.offsets[s])) notice='Current positions unavailable.';
  else {
    previous=saveLayout(); FM.offsets=r.result.offsets; $('fmShape').value='custom'; invalidate();
  }
  render();
};
const drawHeights=heightDiagram($('setupHeights'),color,()=>{ previous=saveLayout(); },(id,z)=>{
  if (!FM.offsets[id]) return;
  FM.offsets[id][2]=z;
  const fol=[...FM.followers], first=FM.offsets[fol[0]][2];
  $('fmStep').value=fol.every((id,i)=>Math.abs(FM.offsets[id][2]-(i+1)*first)<.001) && first ? first : '';
  invalidate(); render();
});
$('levelSlots').onclick=()=>{
  previous=saveLayout();
  for(const id of FM.followers) FM.offsets[id][2]=0;
  $('fmStep').value='';invalidate();render();
};
function layout() {
  displayed=$('fmShape').value;
  $('fmSpacing').disabled=displayed==='custom';
  $('fmStep').placeholder=[...FM.followers].some(s=>FM.offsets[s]?.[2])?'Custom':'Level';
  drawHeights([{id:FM.leader,z:0,fixed:true},...[...FM.followers].map(id=>({id,z:FM.offsets[id]?.[2]||0}))]);
  $('swUndo').disabled=!previous;
  const key=JSON.stringify([FM.leader,ids,FM.offsets,ids.map(name)]);
  if (key!==layoutKey) {
    layoutKey=key; renderFmTable(); drawFm();
    $('fmSvg').setAttribute('aria-label',shapeLabel()+', leader '+name(FM.leader)+', '+FM.followers.size+' followers');
  }
  const changes=Object.entries(behParams()).filter(([key,x])=>String(x)!==String(behType()?.params.find(p=>p.name===key)?.default)).length;
  $('swChanges').textContent=changes || +$('fmStep').value ? '· modified' : '';
}
function shapeLabel() { return $('fmShape').selectedOptions[0]?.textContent || 'Formation'; }
$('swDefaults').onclick=()=>{ renderBehParams(); if(displayed!=='custom'){ $('fmStep').value=''; preset(); } invalidate(); render(); };
$('behParams').oninput=()=>{ invalidate(); render(); };
$('behKind').onchange=()=>{ renderBehParams(); invalidate(); render(); };

function renderBehaviorTypes() {
  if ($('behKind').value && behType()) return;
  $('behKind').innerHTML = (S.behaviorTypes || []).map(b => `<option>${esc(b.name)}</option>`).join('');
  renderBehParams();
}
function behType() { return (S.behaviorTypes || []).find(b => b.name === $('behKind').value); }

function renderBehParams() {
  const b = behType();
  if (!b) return;
  $('behDesc').textContent = b.description;
  $('behParams').innerHTML = '<div class="pgrid">' + b.params.map(p => {
    const lab = `${esc(p.label)}${p.unit ? ` (${esc(p.unit)})` : ''}`;
    if (p.type === 'bool') return `<label class="chk" data-tip="${esc(p.label)}|${esc(p.help)}"><input type="checkbox" data-bp="${esc(p.name)}" ${p.default ? 'checked' : ''}> ${lab}</label>`;
    if (p.type === 'str' && (p.help || '').includes(' | '))
      return `<label>${lab}<select data-bp="${esc(p.name)}">${p.help.split(' | ').map(o => `<option ${o === p.default ? 'selected' : ''}>${esc(o)}</option>`).join('')}</select></label>`;
    return `<label data-tip="${esc(p.label)}|${esc(p.help)}">${lab}<input data-bp="${esc(p.name)}" type="${p.type === 'float' || p.type === 'int' ? 'number' : 'text'}" step="any" value="${p.default ?? ''}"></label>`;
  }).join('') + '</div>';
}
function behParams() {
  const out = {};
  document.querySelectorAll('[data-bp]').forEach(el => { out[el.dataset.bp] = el.type === 'checkbox' ? el.checked : el.value; });
  return out;
}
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
function renderFmTable() {
  const fol = [...FM.followers].sort((a, b) => a - b);
  $('fmTable')._n = fol.join(',');
  $('fmTable').innerHTML = '<tr><th>Drone</th><th>Right</th><th>Forward</th><th>Up</th></tr>' + fol.map(s => {
    const o = FM.offsets[s] || [0, 0, 0];
    return `<tr><td><span class="dot" style="background:${color(s)}"></span> ${esc(S.byId[s]?.name || 'Drone ' + s)}</td>` +
      [0, 1, 2].map(i => `<td><input type="number" step="0.5" aria-label="Drone ${s} ${['Right','Forward','Up'][i]}" data-off="${s}:${i}" value="${o[i]}"></td>`).join('') + '</tr>';
  }).join('');
}
$('fmTable').addEventListener('focusin', () => { previous = saveLayout(); });
$('fmTable').addEventListener('input', (e) => {
  const t = e.target.closest('[data-off]'); if (!t) return;
  const [s, i] = t.dataset.off.split(':').map(Number);
  FM.offsets[s] = FM.offsets[s] || [0, 0, 0]; FM.offsets[s][i] = +t.value || 0;
  $('fmShape').value='custom'; invalidate(); drawFm();
  layoutKey=JSON.stringify([FM.leader,ids,FM.offsets,ids.map(name)]);
  render();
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
  g += `<text x="0" y="-45">↑ forward · ${stepM} m grid</text>`;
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
    previous=saveLayout(); drag = +c.dataset.slot; c.classList.add('drag'); svg.setPointerCapture(e.pointerId); });
  svg.addEventListener('pointermove', (e) => { if (drag == null) return; const [r, f] = toM(e);
    const o = FM.offsets[drag] || [0, 0, 0]; o[0] = r; o[1] = f; $('fmShape').value='custom'; invalidate(); FM.offsets[drag] = o;
    const k = 45 / fmScale; const c = svg.querySelector(`[data-slot="${drag}"]`);
    c.setAttribute('cx', r * k); c.setAttribute('cy', -f * k); c.nextSibling.setAttribute('x', r * k); c.nextSibling.setAttribute('y', -f * k + 1.1); });
  const finishDrag=()=>{ if (drag == null) return; drag=null; renderFmTable(); drawFm(); render(); };
  svg.addEventListener('pointerup',finishDrag);
  svg.addEventListener('pointercancel',finishDrag);
}
function behRequest() {
  const fol = [...FM.followers].sort((a, b) => a - b);
  return { members:[...ids], simulated:ids.filter(sim), route:route.value(), kind: $('behKind').value, leader: FM.leader, followers: fol, params: behParams(),
           shape: $('fmShape').value, spacing: +$('fmSpacing').value,
           offsets: Object.fromEntries(fol.map(s => [s, FM.offsets[s] || [0, 0, 0]])) };
}
function summary(q) {
  const row = (id,role)=>`<div class="member"><span>${esc(label(id))}</span><b>${role}</b></div>`;
  return `<b>${esc(shapeLabel())} · ${ids.length} drones</b>
    ${q.route ? '<p>'+route.summary(q.route)+' · North fixed<br>Starts after forming up. Holds at the end.</p>' : ''}
    <p class="hint">${esc(kind(q.leader))} · ${esc(q.kind)}${displayed==='custom'?'':' · '+esc($('fmSpacing').value)+' m spacing'}</p>
    ${row(q.leader,'Leader')}${q.followers.map(s=>row(s,'Follower '+(q.offsets[s][2]===0?' / level':(q.offsets[s][2]>0?'+':'')+q.offsets[s][2]+' m'))).join('')}`;
}
function fingerprint() {
  return JSON.stringify([revision,behRequest(),ids.map(id=>{
    const v=S.byId[id];
    return [id,v?.name,v?.group,sim(id),v?.connected,v?.gps_fix>=3,v?.lat!=null,v?.flight_state,v?.paused,
      v?.mode,v?.task,v?.task_state,v?.behavior,runs().find(r=>participants(r).includes(id))?.id];
  })]);
}
function memberError() {
  if (conflict) return 'Review the selection change above.';
  if (ids.length<2) return 'Choose a leader and at least one follower.';
  if (ids.some(id=>sim(id)!==sim(ids[0]))) return 'Choose either simulated or connected drones.';
  if (ids.some(id=>!S.byId[id]?.connected)) return 'Reconnect or remove disconnected members.';
  return '';
}
function needsReview() {
  if(route.error()) return route.error();
  const leader=S.byId[FM.leader], min=+behParams().min_alt || 2;
  if(leader && flying(leader)) {
    for(const id of FM.followers) {
      const z=leader.alt+(FM.offsets[id]?.[2]||0);
      if(z<min || z>120) return 'Adjust #'+id+' to stay between '+min+' and 120 m above home.';
    }
  }
  if(!validLayout()) return 'Enter spacing of at least 3 m and a valid vertical separation.';
  if ([...$('behParams').querySelectorAll('input[type=number]')].some(i=>!i.validity.valid || i.value===''))
    return 'Review the numbers under Advanced settings.';
  if ([...$('fmTable').querySelectorAll('input')].some(i=>i.value==='' || !i.validity.valid))
    return 'Review the follower positions in the preview.';
  return '';
}
const linked = () => S.vehicles.filter(v=>v.connected);
const plural = (n, one) => n+' '+one+(n===1?'':'s');
function blockedAt(n) {
  if(n===STEP.ready) return linked().length>1 ? '' : 'Connect at least two drones.';
  return memberError() || (n>=STEP.shape ? needsReview() : '');
}
// A planned route also needs the leader in the air. Otherwise a pilot may bring it up later.
const mustFly = () => route.value() ? ids : [...FM.followers];
const toLaunch = () => ids.filter(id=>!flying(S.byId[id]));
const currentRun = () => (S.runs||[]).find(r=>r.id===draftRun);
const landing = () => { const r=currentRun(); return r ? participants(r) : ids; };
const toLand = () => landing().filter(id=>['Flying','Taking off','Landing'].includes(S.byId[id]?.flight_state));
const recipients = list => ({ids:list, scope:{type:'drones',ids:list}, label:list.map(label).join(', ')});
const launchBlock = list => flight.takeoffBlock(list,list);
function airState(v) {
  if(!v?.connected) return 'Disconnected';
  if(['Grounded','Armed'].includes(v.flight_state)) return 'On the ground';
  if(v.flight_state==='State unknown') return 'Flight not confirmed';
  return (v.flight_state!=='Flying'?v.flight_state:v.mode==='RTL'?'Returning':v.mode==='LAND'?'Landing':'Airborne')+' · '+v.alt+' m';
}
function roster(list, role) {
  return list.map(id=>`<div class="member"><span><i style="background:${color(id)}"></i>${esc(name(id))}${role?`<small>${esc(role(id))}</small>`:''}</span><span>${esc(airState(S.byId[id]))}</span></div>`).join('');
}
function showReady() {
  const on=linked();
  setHtml($('swReadyList'),on.length ? on.map(v=>`<div class="member"><span><i style="background:${color(v.sysid)}"></i>${esc(v.name)}</span><span>${esc(kind(v.sysid))}</span></div>`).join('') : '');
  $('swConnect').classList.toggle('primary',on.length<2);
}
function showLaunch() {
  const wait=toLaunch(), block=wait.length ? launchBlock(wait) : '';
  setHtml($('swAir'),roster(ids,id=>id===FM.leader?'Leader':'Follower'));
  $('swTakeoff').textContent=wait.length ? 'Take off '+plural(wait.length,'drone') : 'All airborne';
  $('swTakeoff').disabled=!wait.length || !!block || !!memberError() || !!S.launchPending || pending;
  $('swTakeoff').classList.toggle('primary',!!wait.length);
  // the result of the last take-off stays readable until something new blocks the next one
  const text=S.launchPending ? 'Take-off in progress…' : block;
  if(text) $('swLaunchState').textContent=text;
  else if(!wait.length || $('swLaunchState')._block) $('swLaunchState').textContent='';
  $('swLaunchState')._block=!!block && !S.launchPending;
}
function showLand() {
  const list=landing(), up=toLand(), run=runs().find(r=>participants(r).some(id=>up.includes(id)));
  setHtml($('swDown'),roster(list) || '<p class="hint">No formation members.</p>');
  $('swHome').disabled=$('swLandHere').disabled=!up.length || !!run || !S.online;
  $('swDownState').textContent=run ? 'Stop the formation in step 6 first. In an emergency, use the top bar.' :
    up.length ? '' : list.length ? 'Nobody is in the air.' : '';
  $('swEndSim').hidden=!S.sim?.running;
}
function stepState(n) {
  const run=currentRun(), active=runs(), flown=run && !active.includes(run);
  const team=run?participants(run):ids, up=team.filter(id=>flying(S.byId[id])).length;
  const past=reached>n && !blockedAt(n), on=linked();
  switch(n) {
    case STEP.ready: return {done:on.length>1, note:on.length ? on.length+' connected' : 'Connect drones'};
    case STEP.people: return run ? {done:true, note:plural(participants(run).length,'drone')+(run.leader!=null?' · '+name(run.leader)+' leads':'')} :
      {done:past, lock:on.length||ids.length?'':'Finish step 1 first', note:reached>1&&ids.length ? plural(ids.length,'drone')+' · '+name(FM.leader)+' leads' : ''};
    case STEP.shape: return {done:past||!!run, lock:!run&&blockedAt(STEP.people)&&'Finish step 2 first',
      note:run&&draftRun!==ownRun ? 'Set for this run' : reached>2 ? shapeLabel()+($('fmShape').value==='custom'?'':' · '+$('fmSpacing').value+' m apart')+(route.value()?' · route':'') : ''};
    case STEP.launch: return {done:!!run || past&&mustFly().every(id=>flying(S.byId[id])), lock:!run&&blockedAt(STEP.shape)&&'Finish step 3 first',
      note:up ? up+' of '+team.length+' airborne' : ''};
    case STEP.check: return {done:!!run, lock:!run&&blockedAt(STEP.shape)&&'Finish step 3 first', note:run ? 'Started' : pass ? 'Checks passed' : ''};
    case STEP.fly: return {done:!!flown, lock:(S.runs||[]).length?'':'Finish step 5 first',
      note:active.length ? plural(active.length,'formation')+' running' : flown ? 'Formation '+run.state : ''};
    default: { const n=toLand().length;
      const down=!!flown && landing().every(id=>S.byId[id]?.flight_state==='Grounded');
      return {done:down, lock:(S.runs||[]).length||n?'':'Finish step 6 first',
        note:down ? 'All on the ground' : run&&n ? plural(n,'drone')+' in the air' : ''}; }
  }
}
function showSteps() {
  document.querySelectorAll('#tab-swarm .swstep').forEach(li=>{
    const n=+li.dataset.step, open=n===step, {done,lock,note}=stepState(n), head=li.querySelector('.swhead');
    li.classList.toggle('open',open); li.classList.toggle('done',!!done);
    setHtml(head.querySelector('.n'),done?'✓':String(n));
    // Closed steps show their result. What a locked step waits for is in its tip, to keep the list quiet.
    setHtml(head.querySelector('small'),esc(open || lock ? '' : note));
    if(lock && !open) li.dataset.tip=lock; else delete li.dataset.tip;
    head.setAttribute('aria-expanded',String(open));
    head.setAttribute('aria-label',`Step ${n}: ${head.querySelector('b')?.textContent || 'Connect drones'}. ${done?'Done. ':''}${lock && !open?lock:note}`);
    if(open) head.setAttribute('aria-current','step'); else head.removeAttribute('aria-current');
    head.disabled=pending || (!open && !!lock);
    $(BODY[n]).hidden=!open;
    if(open && $('swFoot').parentNode!==li) li.append($('swFoot'));
  });
  $('swNextStep').textContent='Next: '+NEXT[step];
}
function showFlightFoot(active) {
  $('swConflict').hidden=true;
  $('swFoot').hidden=step===STEP.land;
  $('behMsg').textContent='';
  $('swBack').hidden=$('behCheck').hidden=$('behStart').hidden=true;
  $('swNextStep').hidden=false;
  $('swNextStep').disabled=false;
  $('swNextStep').classList.toggle('primary',!active.length);
}
function showEditor() {
  $('swFoot').hidden=false;
  const err=blockedAt(step);
  $('swConflict').hidden=!conflict;
  $('swConflictText').textContent='The target or group changed. The draft still has '+ids.length+' members. Current target · '+scopeLabel();
  $('swKeep').disabled=ids.some(s=>!S.byId[s]) || !ids.length;
  $('swUseTarget').textContent='Use '+scopeLabel();
  if(step===STEP.ready) showReady();
  if(step===STEP.people) showPeople();
  if(step===STEP.shape) layout();
  if(step===STEP.launch) showLaunch();
  if(step===STEP.check) {
    setHtml($('swReviewList'),summary(behRequest()));
    const grounded=mustFly().filter(s=>!flying(S.byId[s]));
    const checkList=report.length?report:grounded.length?['Flight not confirmed · '+grounded.map(name).join(', ')]:[];
    setHtml($('swIssues'),checkList.map(s=>`<div>${esc(s)}</div>`).join(''));
    showJoin();
    $('swPrepare').hidden=!grounded.length && !(route.value() && S.byId[FM.leader]?.mode!=='GUIDED');
    $('swPrepare').textContent=grounded.length?'Go to take off':'Open Fleet commands';
  }
  $('behMsg').textContent=pending?'Starting formation…':err || (checking?'Checking…':notice || (pass?'Checks passed for '+ids.length+' drones.':''));
  $('swBack').hidden=step===STEP.ready;
  $('swBack').disabled=pending;
  $('swNextStep').hidden=step===STEP.check;
  $('swNextStep').disabled=!!err;
  // one highlighted button at a time: taking off comes before moving on
  $('swNextStep').classList.toggle('primary',step!==STEP.launch || !toLaunch().length);
  $('behCheck').hidden=step!==STEP.check || !!pass;
  $('behCheck').disabled=checking||pending||!!err||!S.online;
  $('behStart').hidden=step!==STEP.check||!pass;
  $('behStart').disabled=pending||!!err||!S.online;
}
function showJoin() {
  setHtml($('swJoin'),!pass ? '' : !join ? '<p class="warn">Paths into position are not checked for this behavior.</p>' :
    `<div class="member"><span>Closest pass</span><b>${join.gap} m</b></div>
     <div class="member"><span>Crossing</span><b>${join.by_height?'At different heights':'Not needed'}</b></div>
     <div class="member"><span>Time to form up</span><b>about ${Math.max(1,join.seconds)} s</b></div>`);
}
function navigate(n) {
  if(pending) return;
  if(n!==STEP.people) priorRoles=null;
  if(editing() && n>STEP.ready) dirty=true;
  setStep(n);
}
function advance(n) {
  navigate(n);
  document.querySelector(`[data-fstep="${step}"]`).focus({preventScroll:true});
}
document.querySelectorAll('[data-fstep]').forEach(b=>b.onclick=()=>navigate(+b.dataset.fstep));
$('swNextStep').onclick=()=>advance(step+1);
$('swBack').onclick=()=>advance(step-1);
$('behCheck').onclick=async()=>{
  if(checking||pending||memberError()||needsReview()) return;
  invalidate(); checking=true;
  const check=fingerprint(); lastStatus=check; render();
  const r=await call('beh_check',behRequest());
  if(!checking||check!==fingerprint()) return;
  checking=false;
  report=r.ok?r.result.problems:[r.error || 'No response. Try again.'];
  if(report.length) notice=report.length+' issue'+(report.length===1?'':'s')+' · review above and check again.';
  else { pass=check; join=r.result.join; }
  render();
  if(report.length) $('swIssues').scrollIntoView({block:'nearest'});
};
$('behStart').onclick=()=>{
  if(pending||!pass||pass!==fingerprint()||conflict) return;
  const q=behRequest(), validated=pass;
  $('swConfirmInfo').innerHTML=summary(q);
  $('swGo').onclick=async()=>{
    $('swConfirm').close();
    if(pending||validated!==pass||validated!==fingerprint()||conflict||!S.online) return;
    pending=true; invalidate(); render();
    const r=await call('beh_start',q);
    pending=false;
    if(r.ok && r.result.started) {
      selectedRun=draftRun=ownRun=r.result.id;
      $('runStatus').textContent='Waiting for run status…';
      setStep(STEP.fly);
    } else {
      report=r.ok?r.result.problems:[r.error || 'Start not acknowledged. Check step 6 before retrying.'];
      notice='Review run status and check again.'; render();
    }
  };
  $('swConfirm').showModal();
};
$('swCancel').onclick=()=>$('swConfirm').close();
function showRuns() {
  const active=runs(), stopped=(S.runs||[]).filter(r=>!active.includes(r)).reverse();
  const focus=active.find(r=>r.id===selectedRun)||active[0];
  if(focus) {
    selectedRun=focus.id;
    if(active[0]!==focus) active.unshift(...active.splice(active.indexOf(focus),1));
  }
  const title=r=>`${esc(r.id)} · ${esc(name(r.leader))} leads`;
  // Keep buttons and scroll containers mounted while positions and elapsed time change.
  const panel=$('behRuns');
  setHtml(panel,active.length ? active.map(r=>`
    <article class="run">
      <div class="top"><b></b><span class="status running"></span></div>
      <p class="hint"></p>
      <strong class="routeState"></strong>
      ${shapes.html(r)}
      <div class="row">
        <button class="danger sm" data-stop="${esc(r.id)}">Stop formation</button>
        <button class="sm" data-altitude="${esc(r.id)}">Altitude</button>
        <button class="sm" data-lead="${esc(r.id)}">Fly leader here…</button>
      </div>
      <div class="sw-stats"></div>
    </article>`).join('') : '<p>No active formations.</p>');
  active.forEach((r,i)=>{
    const card=panel.children[i], stats=card.querySelector('.sw-stats');
    const count=r.followers.filter(f=>f.state==='following').length;
    setHtml(card.querySelector('b'),title(r));
    setHtml(card.querySelector('.status'),esc(r.state));
    setHtml(card.querySelector('.hint'),`${esc(r.kind)} · ${fmtT(r.running_s)}<br>${count} of ${r.followers.length} following${r.reason?' · '+esc(r.reason):''}`);
    const stop=card.querySelector('[data-stop]');
    stop.disabled=stopPending.has(r.id);
    setHtml(stop,stop.disabled?'Stopping…':'Stop formation');
    shapes.update(card,r);
    card.querySelector('[data-altitude]').disabled=!!(r.live?.change || r.live?.join);
    const move=card.querySelector('[data-lead]');
    card.querySelector('.routeState').textContent=r.route?.state||'';
    move.hidden=r.leader==null || r.state!=='running' || !!(r.route && !r.route.finished);
    move.disabled=!S.byId[r.leader]?.connected;
    setHtml(stats,r.followers.map(f=>`<div class="member"><span>${esc(name(f.sysid))}</span><span>${esc(f.state)}${f.error_m!=null?' · '+f.error_m+' m from slot':''}${f.reason?' · '+esc(f.reason):''}</span></div>`).join(''));
  });
  const waiting=$('runStatus').textContent==='Waiting for run status…';
  if(active.length && !$('runStatus').textContent.startsWith('Could not')) $('runStatus').textContent='';
  const last=stopped[0];
  if(!active.length && last && (!waiting || last.id===selectedRun) && !$('runStatus').textContent.startsWith('Could not')) {
    const count=participants(last).filter(i=>S.byId[i]?.connected && flying(S.byId[i])).length;
    $('runStatus').textContent='Formation '+last.id+' '+last.state+'. '+count+' known airborne. They hover until you land them.';
  }
  $('swHistory').hidden=!last;
  setHtml($('swPast'),stopped.slice(0,8).map(r=>`<p>${title(r)} · ${esc(r.state)}<br>${esc(r.reason)} · ${fmtT(r.running_s)}</p>`).join(''));
}
$('behRuns').onclick=async e=>{
  const b=e.target.closest('button'); if(!b) return;
  if (b.dataset.altitude || b.dataset.shape || b.dataset.continue) return;
  const id=b.dataset.stop||b.dataset.lead, run=runs().find(r=>r.id===id);
  if(!run) return;
  if(b.dataset.lead) {
    if(run.state!=='running'||!S.byId[run.leader]?.connected) return;
    setTool({k:'flyhere', run:id, leader:run.leader, label:label(run.leader)});
    return;
  }
  if(stopPending.has(id))return;
  stopPending.add(id); $('runStatus').textContent=''; showRuns();
  const result=await call('beh_stop',{id});
  stopPending.delete(id);
  if(!result.ok) $('runStatus').textContent='Could not confirm stop for '+id+'. Check status before retrying.';
  render();
};
$('swEndSim').onclick=()=>$('simStop').click();
$('swReturn').onclick=()=>{ $('swControls').hidden=true; $('plan').scrollTop=0; };
function fleetCommands() { $('swControls').hidden=false; render(); $('goStation').click(); }
$('swManual').onclick=$('swStation').onclick=fleetCommands;
$('swPrepare').onclick=()=>mustFly().some(s=>!flying(S.byId[s])) ? advance(STEP.launch) : fleetCommands();
$('swAlt').oninput=()=>{ $('toAlt').value=$('swAlt').value; $('toAlt').dispatchEvent(new Event('input')); render(); };
$('swTakeoff').onclick=()=>flight.takeOff(()=>recipients(toLaunch()),$('swLaunchState'),launchBlock);
$('swHome').onclick=()=>flight.returnHome(recipients(toLand()));
$('swLandHere').onclick=()=>flight.landHere(recipients(toLand()));
function startOver(at) {
  route.reset();
  $('fmSpacing').value=8;
  $('fmStep').value='';
  $('fmShape').value='v';
  $('swPicker').hidden=true;
  $('swFind').value='';
  $('swAdvanced').open=$('swPositions').open=false;
  renderBehParams();
  revisePeople(scopeIds(scope()),$('scope').value,null);
  reached=at;
  setStep(at);
}
function forget(gone) { if(ids.some(id=>gone.has(id)) || draftRun) startOver(STEP.ready); }
$('swNew').onclick=$('swAgain').onclick=()=>{
  const fresh=()=>startOver(STEP.people);
  if(dirty) confirmBox('Replace your formation draft? Active formations will continue.',fresh,'New formation');
  else fresh();
};
$('swSurvey').onclick=()=>document.querySelector('[data-tab="new"]').click();
$('swConnect').onclick=()=>$('btnConn').click();
$('swSimulate').onclick=()=>document.querySelector('[data-tab="sim"]').click();
function render() {
  if($('tab-swarm').hidden || step!==STEP.fly) shapes.leave();
  if($('tab-swarm').hidden || step!==STEP.check) shapes.showStart(null);
  if($('tab-swarm').hidden) { route.hide(); return; }
  if(editing() && draftRun!==ownRun) { draftRun=null; reached=step; }   // back from a run set up elsewhere
  if(editing() && step>STEP.ready) syncTarget();
  const active=runs();
  const busy=active.length>0 || S.vehicles.some(v=>v.armed||flying(v));
  guide.monitor(busy);
  if(step>=STEP.fly && !draftRun) draftRun=(active.find(r=>r.id===selectedRun)||active[0]||(S.runs||[]).at(-1))?.id ?? null;
  $('swManual').disabled=$('swStation').disabled=!S.vehicles.length;
  showSteps();
  if(!$('swControls').hidden) {
    const targets=scopeIds(scope());
    $('flyScope').textContent='· '+scopeLabel();
    $('manualNames').textContent=targets.map(label).join(', ')||'No target selected.';
    $('swTargetWarning').hidden=!ids.length || list(targets).join()===ids.join();
  }
  if(step>=STEP.fly) showRuns();
  if(step===STEP.land) showLand();
  route.display(editing()?'edit':'monitor',step,active.find(r=>r.id===selectedRun)?.route,
    S.sim?.engine==='fast' && ids.every(sim), S.byId[FM.leader]);
  if(editing()) {
    if(lastStatus && (pass||checking||report.length) && lastStatus!==fingerprint()) invalidate('Status changed. Check again.');
    showEditor();
    if(step===STEP.check) shapes.showStart(join?.paths || null);
  } else showFlightFoot(active);
}
function visit() {
  if(runs().length) setStep(step===STEP.land?step:STEP.fly);
  else if(step===STEP.ready && linked().length>1) setStep(STEP.people);
  render(); reveal(); guide.visit();
}
function update() {
  if(lastStatus && $('swConfirm').open && lastStatus!==fingerprint()) invalidate('Status changed. Check again.');
  if (!S.sim?.running && simulatedIds.length && ids.every(s=>simulatedIds.includes(s))) {
    route.reset();
    initialized=false; dirty=false; conflict=false; ids=[]; step=reached=STEP.ready; invalidate();
  }
  simulatedIds=[...(S.sim?.sysids || [])];
  const key=runs().map(r=>r.id).join(',');
  if(key && !runningKey && !pending && !$('tab-swarm').hidden) setStep(STEP.fly);
  runningKey=key;
  if(S.tool?.run && !runs().some(r=>r.id===S.tool.run&&r.state==='running')) setTool(null);
  render();
}
function disconnect() { invalidate('Disconnected. Reconnect and check again.'); render(); }
function draftRole(id) {
  if ($('tab-swarm').hidden || !editing() || step===STEP.ready || !initialized) return '';
  return id===FM.leader ? 'leader' : FM.followers.has(id) ? 'follower' : '';
}
return {visit,update,disconnect,forget,renderBehaviorTypes,draftRole,shapeOffsets};
}
