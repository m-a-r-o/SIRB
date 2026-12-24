/* Shape buttons on a running formation. Hover draws the paths on the map, one click starts the change.
   The server plans and checks both, so the preview is what would be flown. */
'use strict';
function createShapeButtons({S, $, esc, color, map, call}) {
  const layer=L.layerGroup().addTo(map), startLayer=L.layerGroup().addTo(map);
  let hover=null, timer=null, asked=0, sending=false, shown=null;
  const notes={};                 // run id -> why the last click was refused
  const kindOf=r=>(S.behaviorTypes||[]).find(b=>b.name===r.kind);
  function icon(slots) {
    // the leader is the arrow; each drawing is scaled to fill its button
    const all=[[0,0],...slots], xs=all.map(p=>p[0]), ys=all.map(p=>-p[1]);
    const mid=a=>(Math.min(...a)+Math.max(...a))/2, wide=a=>Math.max(...a)-Math.min(...a);
    const k=20/Math.max(wide(xs),wide(ys)), at=(x,y)=>[(x-mid(xs))*k,(-y-mid(ys))*k];
    const [lx,ly]=at(0,0);
    return `<svg viewBox="-15 -15 30 30" aria-hidden="true"><path d="M${lx} ${ly-4} l3.6 7 l-3.6 -1.8 l-3.6 1.8 Z"/>${
      slots.map(p=>{const [x,y]=at(...p); return `<circle cx="${x}" cy="${y}" r="2.4"/>`;}).join('')}</svg>`;
  }
  /* The part of a run's card that never changes, then the part that does. */
  function html(r) {
    const shapes=kindOf(r)?.shapes;
    if(!shapes || !r.live) return '';
    const join=`<div class="joining" role="status" hidden><b></b><progress max="1"></progress><p></p>
      <button class="sm primary" data-continue="${esc(r.id)}" data-tip="Continue|Plans new paths from where the drones are now">Continue</button></div>`;
    if(!('change' in r.live)) return join;
    return join+`<div class="shapes" role="group" aria-label="Change shape">${shapes.map(s=>
      `<button class="shape" data-shape="${esc(s.id)}" data-run="${esc(r.id)}" aria-label="${esc(s.label)}" data-tip="${esc(s.label)}">${icon(s.slots)}<i></i></button>`).join('')}</div>
      <div class="shapeNote" role="status"></div>`;
  }
  /* Flying from where everyone took off to their places. */
  function updateJoin(card,r) {
    const box=card.querySelector('.joining'), j=r.live?.join;
    if(!box) return;
    box.hidden=!j;
    if(!j) return;
    const frozen=j.state==='frozen', set=(node,text)=>{ if(node.textContent!==text) node.textContent=text; };
    box.classList.toggle('warn',frozen);
    set(box.querySelector('b'),frozen ? 'Stopped, drones are holding' : j.state==='settling' ? 'Steadying before moving' : 'Moving into position');
    box.querySelector('progress').hidden=frozen;
    box.querySelector('progress').value=j.progress;
    set(box.querySelector('p'),frozen ? notes[r.id] || j.reason : '');
    const go=box.querySelector('button');
    go.hidden=!frozen;
    go.disabled=sending || r.state!=='running' || !S.online;
    if(!frozen) delete notes[r.id];
  }
  function update(card,r) {
    updateJoin(card,r);
    const box=card.querySelector('.shapes');
    if(!box) return;
    const joining=r.live?.join && r.live.join.state!=='frozen';
    const c=r.live?.change, moving=c && c.state!=='frozen' && c.progress<1;
    if(c) delete notes[r.id];
    box.querySelectorAll('.shape').forEach(b=>{
      const target=!!c && c.to===b.dataset.shape;
      b.setAttribute('aria-pressed',String(c ? target && c.progress>=1 && c.state!=='frozen' : r.live?.shape===b.dataset.shape));
      b.classList.toggle('going',target && moving);
      b.classList.toggle('frozen',target && c.state==='frozen');
      b.querySelector('i').style.width=target ? 100*c.progress+'%' : '0';
      b.disabled=sending || moving || joining || r.state!=='running' || !S.online;
    });
    const blocked=hover?.id===r.id && hover.problem;
    const text=c?.state==='frozen' ? 'Frozen. '+c.reason+'. Pick a shape to continue.' : blocked || (!r.live?.join && notes[r.id]) || '';
    const note=card.querySelector('.shapeNote');
    if(note.textContent!==text) note.textContent=text;
    note.classList.toggle('warn',!!text);
    if(moving && hover?.id===r.id) leave();
  }
  /* The paths the check planned, until something changes or the formation starts. */
  function showStart(paths) {
    if(paths===shown) return;
    shown=paths;
    paint(paths || [],startLayer);
  }
  function paint(paths, layer) {
    layer.clearLayers();
    for(const {sysid,from,to} of paths) {
      L.polyline([from,to],{color:'#11293f',weight:6,opacity:.7,interactive:false}).addTo(layer);
      L.polyline([from,to],{color:color(sysid),weight:3,dashArray:'7 5',interactive:false}).addTo(layer);
      L.circleMarker(to,{radius:9,color:'#11293f',weight:2,fillColor:color(sysid),fillOpacity:.6,interactive:false}).addTo(layer);
    }
  }
  async function look() {
    const n=++asked, at=hover;
    if(!at || !S.online) return;
    const r=await call('beh_shape',{run:at.id,shape:at.shape,preview:true});
    if(n!==asked || at!==hover) return;
    at.problem=r.ok ? r.result.problems[0] || '' : r.error || '';
    paint(r.ok ? r.result.paths : [],layer);
  }
  function enter(b) {
    if(b.disabled || (hover && hover.shape===b.dataset.shape && hover.id===b.dataset.run)) return;
    hover={id:b.dataset.run,shape:b.dataset.shape,problem:''};
    clearInterval(timer);
    timer=setInterval(()=>b.isConnected ? look() : leave(),600);       // the drones keep moving
    look();
  }
  function leave() {
    hover=null; asked++;
    clearInterval(timer);
    layer.clearLayers();
  }
  const panel=$('behRuns'), of=e=>e.target.closest?.('.shape');
  panel.addEventListener('pointerover',e=>{ if(e.pointerType!=='touch') of(e) ? enter(of(e)) : leave(); });
  panel.addEventListener('pointerleave',leave);
  panel.addEventListener('focusin',e=>{ if(of(e)?.matches(':focus-visible')) enter(of(e)); });
  panel.addEventListener('focusout',leave);
  const refused=r=>r.ok ? r.result.problems[0] || '' : r.error || 'No answer. Check the formation before trying again.';
  panel.addEventListener('click',async e=>{
    const go=e.target.closest('[data-continue]');
    if(go && !go.disabled) {
      const run=go.dataset.continue;
      sending=go.disabled=true;
      const r=await call('beh_continue',{run});
      sending=false;
      notes[run]=refused(r);
      return;
    }
    const b=of(e);
    if(!b || b.disabled) return;
    const {run,shape}=b.dataset;
    leave();
    sending=b.disabled=true;
    const r=await call('beh_shape',{run,shape});
    sending=false;
    notes[run]=refused(r);
  });
  return {html,update,leave,showStart};
}
