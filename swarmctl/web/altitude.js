"use strict";

// Fixed columns keep coincident heights independently draggable.
function heightDiagram(host, color, before, change) {
  const svg=document.createElementNS('http://www.w3.org/2000/svg','svg');
  svg.setAttribute('aria-label','Vertical separation in metres');
  host.replaceChildren(svg);
  const MID=80, HALF=52;   // y of the leader's height, and how far the drawing reaches either side
  let rows=[], key='', drag=null, span=10;
  const fmt=z=>z?(z>0?'+':'')+Number(z.toFixed(1))+' m':'';
  function draw(next) {
    const k=JSON.stringify(next);
    if (key===k) return;
    rows=next; key=k;
    if(!drag) span=Math.max(10, ...rows.map(r=>Math.ceil(Math.abs(r.z)/5)*5+2));
    const width=Math.max(290,rows.length*66+52), y=z=>MID-z*HALF/span;
    svg.setAttribute('viewBox',`0 0 ${width} ${MID*2}`);
    svg.style.minWidth=width+'px';
    // A drone seen from the side, with an arrow and distance from the leader's height.
    svg.innerHTML=`<text x="2" y="14" class="soft">↑ Higher</text><text x="2" y="${MID*2-6}" class="soft">↓ Lower</text>
      <path d="M4 ${MID} H${width-4}" stroke="currentColor" opacity=".45" stroke-dasharray="4 4"/>`+
    rows.map(({id,z,fixed},i)=>{
      const x=44+(width-48)*(i+.5)/rows.length, cy=y(z), up=z>0, gap=Math.abs(cy-MID);
      const arrow=gap>11 ? `<path d="M0 ${MID-cy} V${up?13:-13}${gap>22?` m-4 ${up?5:-5} l4 ${up?-5:5} l4 ${up?5:-5}`:''}" fill="none" stroke="${color(id)}" stroke-width="2"/>` : '';
      return `<g transform="translate(${x} ${cy})" ${fixed?'':`role="slider" aria-label="Drone ${id} height offset" aria-orientation="vertical" aria-valuemin="-${span}" aria-valuemax="${span}" aria-valuenow="${z}" tabindex="0" data-lift="${id}"`}>
       ${arrow}<rect x="-28" y="-15" width="56" height="30" fill="transparent"/>
       <path d="M-19 -2H19M-19 -2V-7M19 -2V-7M-27 -7H-11M11 -7H27" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round"/>
       <circle r="10" stroke="currentColor" fill="${color(id)}"/><text text-anchor="middle" y="4" style="fill:#111;font-weight:bold">${id}</text>
       <text text-anchor="middle" y="${z<0?26:-15}" style="font-weight:600">${fixed?'Leader':fmt(z)}</text></g>`;
    }).join('');
  }
  svg.onpointerdown=e=>{
    const g=e.target.closest('[data-lift]');
    if(!g || e.button!==0) return;
    e.preventDefault();
    before(); drag={id:+g.dataset.lift,pointer:e.pointerId};
    svg.setPointerCapture(e.pointerId);
  };
  svg.onpointermove=e=>{
    if(drag?.pointer!==e.pointerId || !(e.buttons & 1)) return;
    const y=new DOMPoint(e.clientX,e.clientY).matrixTransform(svg.getScreenCTM().inverse()).y;
    change(drag.id,Math.round(2*span*Math.max(-1,Math.min(1,(MID-y)/HALF)))/2);
  };
  const release=e=>{ if(drag?.pointer===e.pointerId) drag=null; };
  for(const event of ['pointerup','pointercancel','lostpointercapture']) svg.addEventListener(event,release);
  window.addEventListener('pointerup',release,true);
  window.addEventListener('blur',()=>{drag=null;});
  svg.onkeydown=e=>{
    const id=+e.target.dataset.lift;
    if(!id || !['ArrowUp','ArrowDown'].includes(e.key)) return;
    e.preventDefault(); before();
    change(id,rows.find(r=>r.id===id).z+(e.key==='ArrowUp'?.5:-.5));
    svg.querySelector(`[data-lift="${id}"]`)?.focus();
  };
  return draw;
}

function createAltitude({S,$,esc,color,map,target,call,confirmBox,simulated}) {
  const panel=document.createElement('section');
  panel.id='altProfile'; panel.hidden=true;
  panel.innerHTML=`<div class="row"><strong>Altitude profile</strong>
    <select id="profileAxis" aria-label="Profile direction"><option value="auto">Auto axis</option><option value="east">West to east</option><option value="north">South to north</option></select>
    <button class="sm" id="closeProfile" aria-label="Close profile">×</button></div>
    <div class="hint" id="profileInfo"></div>
    <svg id="elevPlot" viewBox="0 0 440 175" role="img" aria-label="Drone elevations above sea level"></svg>
    <div id="elevLegend"></div><div id="elevGap"></div>
    <div class="row"><button id="demBtn" class="sm">Load DEM</button><input type="file" id="demFile" accept=".hgt" hidden>
    <span id="demStatus" class="hint">No terrain · SRTM .hgt</span></div>`;
  $('mapwrap').append(panel);
  const toggle=document.createElement('button');
  toggle.id='altToggle';toggle.title='Altitude profile';toggle.setAttribute('aria-label',toggle.title);
  toggle.innerHTML='<svg width="22" height="18" viewBox="0 0 22 18" fill="none" stroke="currentColor" stroke-width="1.8"><path d="M2 16l6-9 4 6 2-3 4 6H2ZM18 10V2m-3 3 3-3 3 3"/></svg>';
  map.attributionControl.getContainer().prepend(toggle);
  L.DomEvent.disableClickPropagation(toggle);
  function show(open) {
    panel.hidden=!open;toggle.setAttribute('aria-expanded',String(open));
    if(open) {
      plot();
      const pts=S.vehicles.filter(v=>v.connected&&!v.position_problem).map(v=>[v.lat,v.lon]);
      if(pts.length && !S.tool) {
        map.fitBounds(L.latLngBounds(pts),{paddingTopLeft:[40,85],
          paddingBottomRight:[40,Math.min(panel.offsetHeight+78,map.getSize().y-145)],maxZoom:20,animate:false});
      }
    }
  }
  toggle.onclick=()=>show(panel.hidden);
  $('closeProfile').onclick=()=>show(false);
  $('profileAxis').onchange=()=>plot();
  document.addEventListener('keydown',e=>{
    if(e.key==='Escape' && !document.querySelector('dialog[open]')) show(false);
  });
  let dem=null;
  $('demBtn').onclick=()=>$('demFile').click();
  $('demFile').onchange=async e=>{
    const file=e.target.files[0];if(!file) return;
    const m=/^([ns])(\d\d)([ew])(\d{3})\.hgt$/i.exec(file.name);
    const n=Math.sqrt(file.size/2);
    dem=null;
    if(!m || ![1201,3601].includes(n)) {
      $('demStatus').textContent='Choose an SRTM tile such as N45W076.hgt';
    } else {
      try {
        dem={name:file.name,n,lat:+m[2]*(/s/i.test(m[1])?-1:1),lon:+m[4]*(/w/i.test(m[3])?-1:1),data:new DataView(await file.arrayBuffer())};
      } catch { $('demStatus').textContent='Could not read DEM'; }
    }
    e.target.value='';plot();
  };
  function terrain(lat,lon) {
    if(!dem) return null;
    const {n,data}=dem,x=Math.round((lon-dem.lon)*(n-1)),y=Math.round((1+dem.lat-lat)*(n-1));
    if(x<0||x>=n||y<0||y>=n)return null;
    const h=data.getInt16(2*(y*n+x),false);
    return h===-32768?null:h;
  }
  function plot() {
    const vs=S.vehicles.filter(v=>v.connected && !v.position_problem && Number.isFinite(v.amsl));
    const plot=$('elevPlot'), gap=$('elevGap');
    gap.className='';gap.textContent='';$('elevLegend').replaceChildren();
    if(!S.online||!vs.length) {
      plot.innerHTML='';$('profileInfo').textContent='Waiting for a current GPS and autopilot position';return;
    }
    const avg=k=>vs.reduce((a,v)=>a+v[k],0)/vs.length;
    const lat=avg('lat'),lon=avg('lon'),scale=111320*Math.cos(lat*Math.PI/180);
    const points=vs.map(v=>({v,e:(v.lon-lon)*scale,n:(v.lat-lat)*111320}));
    const spread=k=>Math.max(...points.map(p=>p[k]))-Math.min(...points.map(p=>p[k]));
    const axis=$('profileAxis').value;
    const east=axis==='auto'?spread('e')>=spread('n'):axis==='east';
    const along=p=>east?p.e:p.n;
    const left=Math.min(-5,...points.map(along)),right=Math.max(5,...points.map(along));
    const samples=dem?Array.from({length:161},(_,i)=>{
      const d=left+(right-left)*i/160;
      return terrain(lat+(east?0:d/111320),lon+(east?d/scale:0));
    }):[];
    const heights=[...vs.map(v=>v.amsl),...samples.filter(h=>h!=null)];
    const bottom=Math.floor(Math.min(...heights))-2,top=Math.max(bottom+10,Math.ceil(Math.max(...heights))+2);
    const y=z=>145-128*(z-bottom)/(top-bottom);
    $('profileInfo').textContent=`Metres above sea level · ${east?'W → E':'S → N'} · ${vs.length}/${S.vehicles.length} current`;
    let g=[bottom,(bottom+top)/2,top].map(z=>`<path d="M53 ${y(z)}H424" stroke="currentColor" opacity=".18"/><text text-anchor="end" x="46" y="${y(z)+4}">${z||""}</text>`).join('');
    if(dem) {
      let path='';
      samples.forEach((h,i)=>{if(h!=null) path+=(samples[i-1]==null?'M':'L')+(54+i*368/160)+' '+y(h);});
      g+=`<path d="${path}" stroke="#9c855d" stroke-width="3" fill="none"/>`;
      $('demStatus').textContent=path?dem.name+' · centre transect':'No DEM coverage here';
    }
    g+=`<text x="424" y="168" text-anchor="end">${Math.round(right-left)} m</text>`;
    const groups=new Map();
    for(const p of points){
      const v=p.v,x=54+368*(along(p)-left)/(right-left),cy=y(v.amsl);
      const k=cy.toFixed(1), count=groups.get(k)||0; groups.set(k,count+1);
      g+=`<path d="M53 ${cy}H424" stroke="${color(v.sysid)}" stroke-width="2.5" stroke-linecap="round" stroke-dasharray=".1 8" stroke-dashoffset="${count*4}"/>`;
      p.x=x;p.y=cy;
    }
    let closest=Infinity, pair;
    points.forEach(({v,x,y:cy},i)=>{
      const id=v.sysid;
      g+=`<g><title>${esc(v.name)} · ${v.amsl} m</title><circle cx="${x}" cy="${cy}" r="12" fill="${color(id)}" opacity=".24"/>
      <circle cx="${x}" cy="${cy}" r="8" fill="${color(id)}" stroke="var(--ink)"/><text x="${x}" y="${cy+4}" text-anchor="middle" style="fill:#111;font-weight:700">${id}</text></g>`;
      for(let j=0;j<i;j++) {
        const u=vs[j],dz=Math.abs(u.amsl-v.amsl),dh=map.distance([u.lat,u.lon],[v.lat,v.lon]),d=Math.hypot(dz,dh);
        if(d<closest){closest=d;pair=`#${u.sysid} / #${id} · ${dz.toFixed(1)} m vertical · ${dh.toFixed(1)} m horizontal`;}
      }
    });
    plot.innerHTML=g;
    $('elevLegend').innerHTML=vs.map(v=>`<span><i class="dot" style="background:${color(v.sysid)}"></i> #${v.sysid} <b>${v.amsl.toFixed(1)} m</b></span>`).join('');
    if(pair){gap.className=closest<3?'warn':'';gap.textContent=(closest<3?'Under 3 m · ':'Closest · ')+pair;}
    else gap.textContent='Two current positions needed for separation';
  }

  const dialog=document.createElement('dialog');
  dialog.id='heightEditor';
  dialog.innerHTML=`<div class="row"><strong id="heightTitle"></strong><button class="sm" id="closeHeights">Close</button></div>
    <p id="heightHint"></p><div class="row"><label>Vertical separation (m) <input id="levelStep" type="number" step="0.5" value="3"></label>
    <button id="spreadLevels" class="sm">Space evenly</button></div>
    <div id="liveHeights" class="heightDiagram"></div>
    <div id="heightRows"></div><p id="heightError" role="status"></p>
    <button class="primary" id="sendHeights">Review changes</button>`;
  document.body.append(dialog);
  $('closeHeights').onclick=()=>dialog.close();
  let session;
  function fields(){return [...$('heightRows').querySelectorAll('input')];}
  const draw=heightDiagram($('liveHeights'),color,()=>{},(id,z)=>{
    $('height-'+id).value=z+(session.run?0:session.base);
    redraw();
  });
  function redraw(){
    const {run,base}=session;
    const rows=fields().map(i=>({id:+i.dataset.id,z:i.valueAsNumber-(run?0:base)}));
    if(run) rows.unshift({id:run.leader,z:0,fixed:true});
    const valid=rows.every(r=>Number.isFinite(r.z)) && fields().every(i=>i.validity.valid);
    $('sendHeights').disabled=!valid;
    $('heightError').textContent=valid?'':'Check the height limits for each drone.';
    if(valid) draw(rows);
  }
  $('heightRows').oninput=redraw;
  $('spreadLevels').onclick=()=>{
    const step=$('levelStep').valueAsNumber;
    if(!Number.isFinite(step))return;
    fields().forEach((input,i)=>input.value=+(session.run?(i+1)*step:session.base+i*step).toFixed(1));
    redraw();
  };
  function open(ids,run){
    const fail=text=>{ $('commandResult').textContent=text; $('runStatus').textContent=text; };
    if(!S.online||!ids.length||ids.some(id=>!S.byId[id])) return fail('Select connected drones first.');
    if(run && (run.kind!=='Formation (ground-driven)'||run.state!=='running'||run.followers.some(f=>f.state!=='following')))
      return fail('Live offsets require a running ground-driven formation with all followers active.');
    const selection=run?[run.leader,...ids]:ids;
    if(selection.some(simulated)&&!selection.every(simulated))return fail('Choose simulated or live drones separately.');
    const invalid=selection.find(id=>{
      const v=S.byId[id];return !v?.connected||v.position_problem||!v.armed||v.flight_state!=='Flying'||v.paused||(!run&&v.mode!=='GUIDED');
    });
    if(invalid!=null)return fail('Check #'+invalid+'. Use airborne drones with fresh positions'+(run?'.':' hovering in GUIDED.'));
    const base=S.byId[run?run.leader:ids[0]].alt;
    session={run,base,simulation:selection.every(simulated)};
    $('heightTitle').textContent=run?'Formation altitude':'Change altitude';
    $('heightHint').textContent=run?
      `Drag followers above or below leader #${run.leader} (${base} m above home). Offsets use each drone’s height above home. Check actual gaps in the profile.`:
      `Drag to change height. The chart shows offsets from ${base} m. Targets are metres above each drone’s own home. Drones hold their current map positions.`;
    $('heightRows').innerHTML=ids.map(id=>{
      const value=run?run.followers.find(f=>f.sysid===id).offset[2]:S.byId[id].alt;
      return `<label class="row"><span><i class="dot" style="background:${color(id)}"></i> ${esc(S.byId[id].name)} (#${id})</span>
        <span>${run?'Offset':'Height'} <input type="number" required step="any" min="${run?+(run.params.min_alt-base).toFixed(1):2}" max="${run?120-base:120}" id="height-${id}" data-id="${id}" value="${value}"> m</span></label>`;
    }).join('');
    redraw(); dialog.showModal();
  }
  $('changeAltitude').onclick=()=>{
    const ids=target().ids;
    const run=S.runs?.find(r=>['running','starting','holding'].includes(r.state)&&ids.some(id=>id===r.leader||r.followers.some(f=>f.sysid===id)));
    if(run){
      const members=[run.leader,...run.followers.map(f=>f.sysid)];
      if(ids.some(id=>!members.includes(id))) { $('commandResult').textContent='Select one formation at a time.';return; }
      const followers=run.followers.filter(f=>ids.includes(f.sysid)).map(f=>f.sysid);
      if(!followers.length) { $('commandResult').textContent='Select a follower or open step 6 in Swarm to adjust offsets.';return; }
      open(followers,run);
    } else open(ids);
  };
  $('behRuns').addEventListener('click',e=>{
    const id=e.target.closest('[data-altitude]')?.dataset.altitude;
    const run=id&&S.runs.find(r=>r.id===id);
    if(run)open(run.followers.map(f=>f.sysid),run);
  });
  $('sendHeights').onclick=()=>{
    const {run,simulation}=session;
    const targets=Object.fromEntries(fields().map(i=>[i.dataset.id,i.valueAsNumber]));
    const details=Object.entries(targets).map(([id,z])=>'#'+id+'  '+(run&&z>0?'+':'')+z+' m').join(' / ');
    confirmBox((simulation?'Simulation':'LIVE')+' / '+(run?'Offsets from leader #'+run.leader:'Height above each home')+'\n'+details+
      '\nCheck terrain and clearance along the climb or descent.',async()=>{
      $('sendHeights').disabled=true;
      const r=await call('altitudes',{simulation,run:run?.id,revision:run?.altitude_revision,targets});
      if(!r.ok){$('heightError').textContent=r.error;$('sendHeights').disabled=false;return;}
      dialog.close(); show(true);
      $('commandResult').textContent=r.result.message;
      if(run)$('runStatus').textContent=r.result.message;
    },'Apply heights');
  };
  let next=0;
  return {update(){
    $('changeAltitude').disabled=!S.online||!target().ids.length;
    if(!panel.hidden && (!S.online||performance.now()>next)){plot(); next=performance.now()+300;}
  }};
}
