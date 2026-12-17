/* Formation drafts own an explicit member list. Manual commands use a different target. */
'use strict';
function createSwarmPlanner({S, $, esc, color, call, confirmBox, scopeLabel, scopeIds, scope, setTool, fmtT, planOf, map, moveLL}) {
const guide = createSwarmGuide();
const FM = {leader:null, followers:new Set(), offsets:{}};
let ids = [], source = '', sourceIds = [], observed = '', conflict = false;
let view = 'edit', step = 1, initialized = false, dirty = false, pending = false;
let revision = 0, pass = '', checking = false, report = [], lastStatus = '', notice = '';
let selectedRun = null, stopPending = new Set(), runningKey = '', previous, layoutKey = '';
let simulatedIds = [];
let priorRoles = null;
const list = a => [...new Set(a)].sort((x,y) => x-y);
const name = id => S.byId[id]?.name || 'Drone ' + id;
const label = id => name(id) + ' (#' + id + ')';
const flying = v => v?.flight_state === 'Flying';
const sim = id => (S.sim?.sysids || []).includes(id);
const route = createFormationRoute({S, $, map, moveLL, setTool, changed:()=>{ invalidate(); render(); }});
const kind = id => sim(id) ? 'Simulator' : 'Connected fleet';
const runs = () => (S.runs || []).filter(r => ['running','starting','holding'].includes(r.state));
const participants = r => [r.leader, ...r.followers.map(f => f.sysid)].filter(s => s != null);
const top = () => JSON.stringify([$('scope').value,list(scopeIds(scope()))]);
const members = key => list(key === 'fleet' ? S.vehicles.map(v => v.sysid) : key === 'sel' ? [...S.selected] :
  key.startsWith('g:') ? S.groups[key.slice(2)] || [] : ids);
function setHtml(node, html) {
  if (node._html !== html) { node.innerHTML = html; node._html = html; }
}
function setView(v, n = step) {
  if (['flyhere','route'].includes(S.tool?.k)) setTool(null);
  view = v; step = n; $('plan').scrollTop = 0; render();
}
function invalidate(reason = '') {
  revision++;
  lastStatus = '';
  checking = false; pass = ''; report = []; notice = reason;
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
$('swUseTarget').onclick = () => { step=1; choose(scopeIds(scope()),$('scope').value,null); };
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
document.querySelectorAll('[data-form]').forEach(b=>b.onclick=()=>changePreset(b.dataset.form));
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
  $('stepExample').textContent='Drag a follower vertically or use arrow keys. Heights are offsets from the leader in metres.';
  $('swUndo').disabled=!previous;
  document.querySelectorAll('[data-form]').forEach(b=>{
    b.classList.toggle('on',b.dataset.form===displayed);
    b.setAttribute('aria-pressed',String(b.dataset.form===displayed));
  });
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
  if(!validLayout()) return 'Enter spacing of at least 3 m and a height step.';
  if ([...$('behParams').querySelectorAll('input[type=number]')].some(i=>!i.validity.valid || i.value===''))
    return 'Review the numbers under Advanced settings.';
  if ([...$('fmTable').querySelectorAll('input')].some(i=>i.value==='' || !i.validity.valid))
    return 'Review the follower positions in the preview.';
  return '';
}
function showEditor() {
  const err=memberError() || (step>1 ? needsReview() : '');
  $('swConflict').hidden=!conflict;
  $('swConflictText').textContent='The target or group changed. The draft still has '+ids.length+' members. Current target · '+scopeLabel();
  $('swKeep').disabled=ids.some(s=>!S.byId[s]) || !ids.length;
  $('swUseTarget').textContent='Use '+scopeLabel();
  ['swPeople','swLayout','swReview'].forEach((id,i)=>$(id).hidden=step!==i+1);
  document.querySelectorAll('[data-fstep]').forEach(b=>{
    b.setAttribute('aria-current',+b.dataset.fstep===step?'step':'false');
    b.disabled=pending || (+b.dataset.fstep>step && (Boolean(err)||+b.dataset.fstep>step+1));
  });
  if(step===1) showPeople();
  if(step===2) layout();
  $('swPrepare').hidden=true;
  if(step===3) {
    setHtml($('swReviewList'),summary(behRequest()));
    const grounded=(route.value()?ids:[...FM.followers]).filter(s=>!flying(S.byId[s]));
    const checkList=report.length?report:grounded.length?['Flight not confirmed · '+grounded.map(name).join(', ')]:[];
    setHtml($('swIssues'),checkList.map(s=>`<div>${esc(s)}</div>`).join(''));
    $('swPrepare').hidden=!grounded.length && !(route.value() && S.byId[FM.leader]?.mode!=='GUIDED');
  }
  $('swSummary').textContent=ids.length+' selected'+(ids.length?' · '+name(FM.leader)+' leads':'')+(step===2?' · '+shapeLabel():'');
  $('behMsg').textContent=pending?'Starting formation…':err || (checking?'Checking…':notice || (pass?'Checks passed for '+ids.length+' drones.':''));
  $('swBack').hidden=step===1;
  $('swBack').disabled=pending;
  $('swNextStep').hidden=step===3;
  $('swNextStep').textContent=step===1?'Choose shape':'Review formation';
  $('swNextStep').disabled=!!err;
  $('behCheck').hidden=step!==3 || !!pass;
  $('behCheck').disabled=checking||pending||!!err||!S.online;
  $('behStart').hidden=step!==3||!pass;
  $('behStart').disabled=pending||!!err||!S.online;
}
function navigate(n) {
  if(pending) return;
  if(n!==1) priorRoles=null;
  dirty=true;
  setView('edit',n);
}
document.querySelectorAll('[data-fstep]').forEach(b=>b.onclick=()=>navigate(+b.dataset.fstep));
$('swNextStep').onclick=()=>navigate(step+1);
$('swBack').onclick=()=>navigate(step-1);
$('behCheck').onclick=async()=>{
  if(checking||pending||memberError()||needsReview()) return;
  invalidate(); checking=true;
  const check=fingerprint(); lastStatus=check; render();
  const r=await call('beh_check',behRequest());
  if(!checking||check!==fingerprint()) return;
  checking=false;
  report=r.ok?r.result.problems:[r.error || 'No response. Try again.'];
  if(report.length) notice=report.length+' issue'+(report.length===1?'':'s')+' · review above and check again.';
  else pass=check;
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
      selectedRun=r.result.id;
      $('runStatus').textContent='Waiting for run status…';
      setView('monitor');
    } else {
      report=r.ok?r.result.problems:[r.error || 'Start not acknowledged. Check Runs before retrying.'];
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
    $('runStatus').textContent='Formation '+last.id+' '+last.state+'. '+count+' known airborne. Stopping a formation does not land drones.';
  }
  $('swHistory').hidden=!last;
  setHtml($('swPast'),stopped.slice(0,8).map(r=>`<p>${title(r)} · ${esc(r.state)}<br>${esc(r.reason)} · ${fmtT(r.running_s)}</p>`).join(''));
  $('swEndSim').hidden=!S.sim?.running;
}
$('behRuns').onclick=async e=>{
  const b=e.target.closest('button'); if(!b) return;
  if (b.dataset.altitude) return;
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
$('swEdit').onclick=$('swReturn').onclick=()=>setView('edit');
$('swPrepare').onclick=$('swManual').onclick=()=>{ setView('manual'); $('goStation').click(); };
$('swLive').onclick=()=>setView('monitor');
$('swNew').onclick=()=>{
  const fresh=()=>{
    route.reset();
    $('fmSpacing').value=8;
    $('fmStep').value='';
    $('fmShape').value='v';
    $('swPicker').hidden=true;
    $('swFind').value='';
    $('swAdvanced').open=$('swPositions').open=false;
    renderBehParams();
    revisePeople(scopeIds(scope()),$('scope').value,null);
    setView('edit',1);
  };
  if(dirty) confirmBox('Replace your formation draft? Active formations will continue.',fresh,'New formation');
  else fresh();
};
$('swSurvey').onclick=()=>document.querySelector('[data-tab="new"]').click();
$('swConnect').onclick=()=>$('btnConn').click();
$('swSimulate').onclick=()=>document.querySelector('[data-tab="sim"]').click();
function render() {
  if($('tab-swarm').hidden) { route.hide(); return; }
  const active=runs();
  const busy=active.length>0 || S.vehicles.some(v=>v.armed||flying(v));
  const empty=!S.vehicles.length && !active.length && !ids.length && view==='edit';
  guide.monitor(busy);
  $('swEmpty').hidden=!empty;
  $('swManual').disabled=!S.vehicles.length;
  $('swLive').textContent='Runs'+(active.length?' ('+active.length+')':'');
  $('swLive').disabled=!(S.runs||[]).length;
  for(const [id,v] of [['swEdit','edit'],['swManual','manual'],['swLive','monitor']]) $(id).classList.toggle('on',view===v);
  $('swMonitor').hidden=view!=='monitor';
  $('swEditor').hidden=empty||view!=='edit';
  $('swControls').hidden=view!=='manual';
  if(view==='manual') {
    const targets=scopeIds(scope());
    $('flyScope').textContent='· '+scopeLabel();
    $('manualNames').textContent=targets.map(label).join(', ')||'No target selected.';
    $('swTargetWarning').hidden=!ids.length || list(targets).join()===ids.join();
  }
  if(view==='monitor') showRuns();
  route.display(view,step,active.find(r=>r.id===selectedRun)?.route,
    S.sim?.engine==='fast' && ids.every(sim), S.byId[FM.leader]);
  if(view==='edit'&&!empty) {
    syncTarget();
    if(lastStatus && (pass||checking||report.length) && lastStatus!==fingerprint()) invalidate('Status changed. Check again.');
    showEditor();
  }
}
function visit() {
  view=runs().length?'monitor':view;
  render(); guide.visit();
}
function update() {
  if(lastStatus && $('swConfirm').open && lastStatus!==fingerprint()) invalidate('Status changed. Check again.');
  if (!S.sim?.running && simulatedIds.length && ids.every(s=>simulatedIds.includes(s))) {
    route.reset();
    initialized=false; dirty=false; conflict=false; ids=[]; step=1; view='edit'; invalidate();
  }
  simulatedIds=[...(S.sim?.sysids || [])];
  const key=runs().map(r=>r.id).join(',');
  if(key && !runningKey && !pending && !$('tab-swarm').hidden) setView('monitor');
  runningKey=key;
  if(S.tool?.run && !runs().some(r=>r.id===S.tool.run&&r.state==='running')) setTool(null);
  render();
}
function disconnect() { invalidate('Disconnected. Reconnect and check again.'); render(); }
function draftRole(id) {
  if ($('tab-swarm').hidden || view!=='edit' || !initialized) return '';
  return id===FM.leader ? 'leader' : FM.followers.has(id) ? 'follower' : '';
}
return {visit,update,disconnect,renderBehaviorTypes,draftRole};
}
