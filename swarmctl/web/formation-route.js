/* Map-only draft. The Fast simulator owns playback once Start is confirmed. */
'use strict';
function createFormationRoute({S, $, map, moveLL, setTool, changed}) {
  const SHAPE=3;   // the route is drawn in the shape step and stays on the map after it
  const layer=L.layerGroup().addTo(map);
  let points=[], drawing=false, leader=null, allowed=false, last='';
  const loop=$('routeLoop');
  const value=()=>points.length ? {points:points.map(p=>p.slice()),loop:loop.checked} : null;
  function summary(r) {
    const path=r.loop ? [...r.points,r.points[0]] : r.points;
    const distance=path.slice(1).reduce((m,p,i)=>m+map.distance(path[i],p),0);
    return r.points.length+' points · '+Math.round(distance)+' m · '+(r.loop?'Loop':'Open route');
  }
  function error() {
    if(!points.length && !drawing) return '';
    if(!allowed) return 'Clear the route or select Fast simulator drones.';
    if($('behKind').value!=='Formation (ground-driven)') return 'Routes use Formation (ground-driven). Change Advanced settings or clear the route.';
    if(points.length<(loop.checked?3:2)) return loop.checked?'A loop needs three points.':'Click at least two points on the map.';
    if(points.some((p,i)=>(i || loop.checked) && map.distance(p,points.at(i-1))<1))
      return 'Separate points by at least 1 m. Close loop adds the return leg.';
    if(leader?.lat!=null && points.some(p=>map.distance(p,[leader.lat,leader.lon])>2000))
      return 'Keep points within 2 km of the leader.';
    return '';
  }
  function paint(r,editable=false) {
    const key=r?JSON.stringify([r.points,r.loop,r.current,editable]):'';
    if(last===key) return;
    last=key;
    layer.clearLayers();
    if(!r) return;
    const line=r.loop?[...r.points,r.points[0]]:r.points;
    for(const [color,weight] of [['#11293f',6],['#53ead9',3]]) {
      L.polyline(line,{color,weight,interactive:false}).addTo(layer);
    }
    r.points.forEach((p,i)=>{
      const icon=L.divIcon({className:'routePin'+(r.current===i?' current':''),html:String(i+1),iconSize:[24,24]});
      const pin=L.marker(p,{icon,draggable:editable,interactive:editable,zIndexOffset:editable?2200:0,
        title:'Point '+(i+1),keyboard:false}).addTo(layer);
      if(editable) pin.on('dragend',()=>{
        const ll=pin.getLatLng();
        points[i]=[ll.lat,ll.lng];
        changed();
      });
    });
  }
  function add(ll) {
    if(points.length>=100) return;
    points.push([ll.lat,ll.lng]);
    changed();
  }
  function finish() {
    drawing=false;
    changed();
  }
  function reset() {
    points=[];
    loop.checked=false;
    if(drawing) setTool(null);
    paint(null);
  }
  $('routeDraw').onclick=()=>{
    if(drawing) return setTool(null);
    setTool({k:'route',add,finish});
    drawing=true;
    changed();
  };
  $('routeUndo').onclick=()=>{points.pop(); changed();};
  $('routeClear').onclick=()=>{reset(); changed();};
  loop.onchange=changed;
  $('routeSquare').onclick=()=>{
    const base=[leader.lat,leader.lon];
    points=[[12,0],[42,0],[42,30],[12,30]].map(([n,e])=>moveLL(base,n,e));
    loop.checked=true;
    map.fitBounds([...points,base],{padding:[65,65],maxZoom:19});
    if(drawing) setTool(null);
    changed();
  };
  function display(view,step,active,fast,v) {
    leader=v;
    allowed=fast;
    const draft=view==='edit' && step>=SHAPE;
    const editing=draft && step===SHAPE;
    const r=value();
    $('routeTools').hidden=!editing || !(fast||r);
    $('swLayout').classList.toggle('hasRoute',!!r);
    if(editing) {
      $('routeDraw').textContent=drawing?'Done drawing':r?'Add points':'Draw route';
      $('routeDraw').classList.toggle('primary',drawing);
      $('routeSquare').hidden=!!r;
      $('routeSquare').disabled=v?.lat==null;
      $('routeEdit').hidden=!drawing&&!r;
      $('routeUndo').disabled=!r;
      $('routeInfo').textContent=(r?summary(r)+' · ':'')+(points.length>=100?'100 point limit':
        drawing?'Click map to add. Drag to adjust.':'Drag points to adjust. North fixed.');
    }
    const turn=$('behParams').querySelector('[data-bp="turn_with"]');
    if(turn && turn.disabled!==!!r) {
      if(r) {turn.dataset.original=turn.value; turn.value='north (fixed)';}
      else turn.value=turn.dataset.original;
      turn.disabled=!!r;
    }
    paint(draft?r:view==='monitor'?active:null,editing);
  }
  return {value,error,summary,reset,display,hide:()=>paint(null)};
}
