import {worldToScene,worldYawToScene} from './coordinates.mjs';
import {taskRegions,modelDimensions,groundDisplayOffset} from './data.mjs';
import {wideLine,regionFill,overlayStyle} from './overlays.mjs';
import {trackedUGV} from './tracked_ugv.mjs';

const card=document.querySelector('.map-card'), canvas=document.getElementById('scene');
const wrap=canvas?.closest('.canvas-wrap');
const controls=document.createElement('div');controls.className='scene3d-controls';
controls.innerHTML='<button class="button small" id="scene-2d">二维</button><button class="button small" id="scene-3d">三维</button><button class="button small" id="scene-3d-fit" hidden>三维全景</button><button class="button small" id="scene-3d-focus" hidden>聚焦所选对象</button><button class="button small" id="scene-3d-follow" aria-pressed="false" hidden>跟随所选设备</button><span class="scene3d-status" id="scene3d-status">三维与当前运行共用时间轴</span>';
const host=document.createElement('div');host.className='scene3d-host';host.hidden=true;
if(wrap){wrap.before(controls);wrap.after(host);}
const status=document.getElementById('scene3d-status');
const check=id=>Boolean(document.getElementById(id)?.checked);
const qa=window.workbench3DState={ready:false,enabled:false,errors:[],runId:null,time:0,positions:{}};
let THREE,GLTFLoader,OrbitControls,renderer,scene,camera,orbit,mapRoot,dynamicRoot,loader;
let contextLost=false,readyBeforeLoss=false;
const retiredTemplates=[];
let overlayViewport;
let following=null,followPosition=null;
let initialized=false,enabled=false,initializing=null,generation=0,currentRun=null,currentMap=null,manifest;
let signature=null,buildingIndex=[],buildingMesh=null,selectionBox=null;
const layers=new Map();
const minCameraDistance=.1,cameraNear=.02;
const sceneSignature=s=>JSON.stringify([s.run.id,s.run.scene_map,s.run.replay.jobs,s.workers.map(x=>[x.worker.pid,x.worker.kind]),s.run.scenario?.platforms?.map(p=>[p.robot_no,p._motion?.envelope])]);
let units=new Map(),templates=new Map(),jobMeshes=new Map(),trailRoot,extent=100,threatRoot,focusKey='';
const point=p=>new THREE.Vector3(...worldToScene(p));
function dispose(root){if(!root)return;scene.remove(root);root.traverse(o=>{if(!o.userData.shared)o.geometry?.dispose();if(o.material&&!o.userData.shared){for(const m of Array.isArray(o.material)?o.material:[o.material]){m.map?.dispose();m.dispose();}}});}
function line(points,color){return new THREE.Line(new THREE.BufferGeometry().setFromPoints(points.map(point)),new THREE.LineBasicMaterial({color}));}
function stroke(points,color,width,overlay=false){return wideLine(THREE,points.map(worldToScene),color,width,overlayViewport,camera.near,overlay);}
function fit(){setFollow(null);if(!mapRoot)return;const box=new THREE.Box3().setFromObject(mapRoot);if(box.isEmpty())return;const center=box.getCenter(new THREE.Vector3());extent=Math.max(...box.getSize(new THREE.Vector3()).toArray(),20);orbit.target.copy(center);camera.near=cameraNear;camera.far=Math.max(2000,extent*8);camera.updateProjectionMatrix();const radius=box.getSize(new THREE.Vector3()).length()/2;const distance=radius/Math.sin(Math.atan(Math.tan(camera.fov*Math.PI/360)*Math.min(1,camera.aspect)))*1.05;camera.position.copy(center).add(new THREE.Vector3(.55,.8,.75).normalize().multiplyScalar(distance));orbit.update();}
export function setFollow(id){
  following=id&&units.has(id)?id:null;followPosition=following?units.get(following).position.clone():null;
  qa.following=following;
  const button=document.getElementById('scene-3d-follow');
  const worker=window.Workbench3DSource?.snapshot()?.workers.find(row=>row.worker.pid===following)?.worker;
  button.textContent=following?'退出跟随 · '+window.WorkbenchPlatforms.label(worker||following):'跟随所选设备';button.setAttribute('aria-pressed',String(Boolean(following)));
}
function focusSelected(snapshot=window.Workbench3DSource?.snapshot()){
  const selected=snapshot?.focus;if(!selected)return;
  const object=selected.type==='worker'?units.get(selected.id):jobMeshes.get(selected.id);
  if(!object)return;
  const center=selected.type==='worker'?object.position.clone():new THREE.Box3().setFromObject(object).getCenter(new THREE.Vector3());
  const distance=selected.type==='worker'?Math.max(.6,...object.userData.dimensions)*3.5:Math.max(25,new THREE.Box3().setFromObject(object).getSize(new THREE.Vector3()).length()*1.4);
  orbit.enableRotate=true;orbit.target.copy(center);camera.position.copy(center).add(new THREE.Vector3(.7,.5,.8).normalize().multiplyScalar(distance));orbit.update();qa.focus={...selected};
}
function batch(rows,color,buildings=false){
  const vertices=[];
  for(const row of rows){const polygon=row.polygon;if(!Array.isArray(polygon)||polygon.length<3)continue;
    const shape=new THREE.Shape(polygon.map(p=>new THREE.Vector2(p[0],p[1])));
    const h=buildings?Math.max(.05,Number(row.height_m??row.top_z??2)):0;
    let g=buildings?new THREE.ExtrudeGeometry(shape,{depth:h,bevelEnabled:false,steps:1}):new THREE.ShapeGeometry(shape);
    if(g.index){const old=g;g=g.toNonIndexed();old.dispose();}
    const a=g.attributes.position;for(let i=0;i<a.count;i++)vertices.push(a.getX(i),a.getZ(i)+(buildings?0:.035),-a.getY(i));g.dispose();
  }
  const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(vertices,3));g.computeVertexNormals();
  return new THREE.Mesh(g,new THREE.MeshStandardMaterial({color,roughness:.9,side:THREE.DoubleSide}));
}
async function init(){
  ({THREE,OrbitControls,GLTFLoader}=await import('/assets3d/vendor/three-r187.mjs'));
  overlayViewport=new THREE.Vector2(1,1);qa.overlayStyle=overlayStyle;
  manifest=await fetch('/assets3d/manifest.json').then(r=>{if(!r.ok)throw Error('三维资产索引无法读取');return r.json();});
  renderer=new THREE.WebGLRenderer({antialias:false,logarithmicDepthBuffer:true});renderer.setPixelRatio(Math.min(devicePixelRatio,1.5));renderer.outputColorSpace=THREE.SRGBColorSpace;host.prepend(renderer.domElement);
  scene=new THREE.Scene();scene.background=new THREE.Color('#e5edf1');camera=new THREE.PerspectiveCamera(45,1,cameraNear,40000);
  orbit=new OrbitControls(camera,renderer.domElement);orbit.enableDamping=true;orbit.dampingFactor=.09;orbit.screenSpacePanning=true;orbit.zoomToCursor=true;orbit.minDistance=minCameraDistance;orbit.maxDistance=18000;orbit.maxPolarAngle=Math.PI/2-.015;setInteractionMode('pan');qa.logarithmicDepthBuffer=true;
  scene.add(new THREE.HemisphereLight(0xffffff,0x657c6a,2));const sun=new THREE.DirectionalLight(0xfff5df,2);sun.position.set(500,1500,700);scene.add(sun);loader=new GLTFLoader();
  new ResizeObserver(()=>{const r=host.getBoundingClientRect();if(r.width&&r.height){renderer.setSize(r.width,r.height,false);overlayViewport.set(r.width,r.height);camera.aspect=r.width/r.height;camera.updateProjectionMatrix();}}).observe(host);
  const contextRecovery=renderer.getContext().getExtension('WEBGL_lose_context');
  renderer.domElement.addEventListener('webglcontextlost',e=>{
    e.preventDefault();readyBeforeLoss=qa.ready;contextLost=true;qa.contextLost=true;qa.ready=false;
    qa.contextLosses=(qa.contextLosses||0)+1;status.textContent='三维图形正在恢复，当前运行与时刻已保留…';
    setTimeout(()=>{if(contextLost)try{contextRecovery?.restoreContext();}catch{}},1000);
  });
  renderer.domElement.addEventListener('webglcontextrestored',()=>{
    contextLost=false;qa.contextLost=false;qa.contextRestores=(qa.contextRestores||0)+1;
    qa.ready=readyBeforeLoss;status.textContent='三维图形已恢复 · 当前运行与时刻已保留';
  });
  let pointerStart=null;
  renderer.domElement.addEventListener('pointerdown',e=>pointerStart=[e.clientX,e.clientY]);
  renderer.domElement.addEventListener('click',e=>{
    if(pointerStart&&Math.hypot(e.clientX-pointerStart[0],e.clientY-pointerStart[1])>5)return;
    const rect=renderer.domElement.getBoundingClientRect(),ray=new THREE.Raycaster();ray.setFromCamera(new THREE.Vector2((e.clientX-rect.left)/rect.width*2-1,-(e.clientY-rect.top)/rect.height*2+1),camera);
    const hit=ray.intersectObjects(dynamicRoot?.children||[],true).find(h=>h.object.userData.selection&&h.object.parent.visible);
    if(hit){const s=hit.object.userData.selection;window.Workbench3DSource.select(s.type,s.id);if(s.type==='worker'){focusSelected();setFollow(s.id);}return;}
    if(buildingMesh?.visible){const buildingHit=ray.intersectObject(buildingMesh,false)[0];if(buildingHit)selectBuilding(buildingHit);}
  });
  const hint=document.createElement('div');hint.className='scene3d-hint';hint.textContent='左键拖动平移 · 旋转模式可环视 · 滚轮指向缩放 · 点击建筑或平台查看详情';host.append(hint);
  renderer.domElement.addEventListener('pointermove',groundCoordinates);
  renderer.domElement.addEventListener('pointerdown',event=>{if(event.button===2||(event.button===0&&qa.interactionMode==='pan'))setFollow(null);});
  renderer.domElement.addEventListener('wheel',e=>{if(e.deltaY<0)anchorZoom(e);},{capture:true,passive:true});
  renderer.domElement.addEventListener('dblclick',e=>{const ray=rayAt(e),target=new THREE.Vector3();if(ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0,1,0),0),target)){const delta=target.clone().sub(orbit.target);orbit.target.add(delta);camera.position.add(delta);orbit.update();}});
  await loadModels(manifest);
  initialized=true;
}
async function loadModels(next){
  const loaded=await Promise.all(Object.entries(next.models).map(async([kind,record])=>{
    if(templates.has(kind)&&JSON.stringify(manifest?.models[kind])===JSON.stringify(record))return [kind,templates.get(kind)];
    const source=(await loader.loadAsync('/assets3d/'+record.path)).scene;
    return [kind,kind==='UGV'&&record.shape==='wheeled'?trackedUGV(THREE,source,record.size_m):source];
  }));
  for(const [kind,template] of templates)if(!loaded.some(([key,value])=>key===kind&&value===template))retiredTemplates.push(template);
  templates=new Map(loaded);manifest=next;qa.assetKinds=[...templates.keys()];
  qa.ugvPresentation=templates.get('UGV')?.userData.presentationShape||next.models.UGV?.shape;
}
async function refreshModels(){
  const response=await fetch('/assets3d/manifest.json',{cache:'no-store'});
  if(!response.ok)throw Error('三维资产索引无法读取');
  const next=await response.json();
  if(JSON.stringify(next.models)!==JSON.stringify(manifest.models)){await loadModels(next);}
}
function fail(error){qa.errors.push(String(error));qa.ready=false;status.textContent='三维加载失败：'+error.message;console.error(error);}
async function openRun(snapshot){
  const token=++generation;setFollow(null);qa.ready=false;currentRun=snapshot.run;signature=sceneSignature(snapshot);status.textContent='正在准备本轮三维地图…';await refreshModels();if(token!==generation)return;
  const run=snapshot.run,geometry=run.scene_map||{};currentMap=geometry;
  dispose(mapRoot);dispose(dynamicRoot);dispose(trailRoot);dispose(routeRoot);lastRoutes='';routeRoot=null;mapRoot=new THREE.Group();dynamicRoot=new THREE.Group();scene.add(mapRoot,dynamicRoot);units=new Map();jobMeshes=new Map();trailRoot=null;focusKey='';lastTime=-1;
  for(const old of retiredTemplates.splice(0)){old.traverse(o=>{o.userData.shared=false;});dispose(old);}
  layers.clear();buildingMesh=null;buildingIndex=[];dispose(selectionBox);selectionBox=null;
  const buildings=geometry.buildings?.length?geometry.buildings:(geometry.obstacles||run.obstacles||[]);
  if(run.scene3d_asset){
    const asset=run.scene3d_asset;
    const [gltf,index]=await Promise.all([loader.loadAsync('/assets3d/'+asset.scene),fetch('/assets3d/'+asset.buildings).then(r=>{if(!r.ok)throw Error('建筑索引读取失败');return r.json();})]);
    if(token!==generation){dispose(gltf.scene);return;}
    buildingIndex=index;mapRoot.add(gltf.scene);
    gltf.scene.traverse(o=>{if(o.isMesh){layers.set(o.name,o);o.material.flatShading=true;o.material.roughness=.9;
      if(o.name!=='buildings'){const rank={ground:0,green:1,water:2,roads:3}[o.name]||0;o.material.polygonOffset=true;o.material.polygonOffsetFactor=-rank;o.material.polygonOffsetUnits=-rank;}
      if(o.name==='buildings')buildingMesh=o;
    }});
    qa.geometrySource='original-glb';
  }else{
    for(const [name,rows,color,solid] of [
      ['buildings',buildings,'#b4bebc',true],['roads',geometry.roads||run.roads||[],'#86979c',false],
      ['green',(geometry.surfaces||geometry.parks||[]).filter(r=>r.category!=='water'),'#9db995',false],
      ['water',(geometry.surfaces||[]).filter(r=>r.category==='water'),'#91b9c9',false]]){
      const mesh=batch(rows,color,solid);mesh.name=name;if(!solid){mesh.material.polygonOffset=true;mesh.material.polygonOffsetFactor=-({green:1,water:2,roads:3}[name]);mesh.material.polygonOffsetUnits=mesh.material.polygonOffsetFactor;}layers.set(name,mesh);mapRoot.add(mesh);
    }
    buildingMesh=layers.get('buildings');qa.geometrySource='frozen-polygons';
  }
  const box=new THREE.Box3().setFromObject(mapRoot);
  if(box.isEmpty()){box.setFromPoints(snapshot.workers.map(x=>point([x.pose.x,x.pose.y,0])));if(box.isEmpty())box.setFromCenterAndSize(new THREE.Vector3(),new THREE.Vector3(100,1,100));}
  const size=box.getSize(new THREE.Vector3()),center=box.getCenter(new THREE.Vector3());const ground=new THREE.Mesh(new THREE.PlaneGeometry(Math.max(size.x+50,100),Math.max(size.z+50,100)),new THREE.MeshStandardMaterial({color:'#d9e1da',side:THREE.DoubleSide}));ground.rotation.x=-Math.PI/2;ground.position.set(center.x,-.03,center.z);if(!layers.has('ground'))mapRoot.add(ground);else{ground.geometry.dispose();ground.material.dispose();}
  const grid=new THREE.GridHelper(Math.max(size.x,size.z,100),20,'#73909a','#b5c6cb');grid.position.set(center.x,.06,center.z);grid.name='coordinate_grid';mapRoot.add(grid);
  qa.taskRegions=0;
  for(const job of run.replay.jobs||run.report.jobs||[]){
    const obj=new THREE.Group();
    for(const region of taskRegions(job)){const color=job.color||'#d39b35';obj.add(regionFill(THREE,region,color),stroke([...region,region[0]].map(p=>[p[0],p[1],.3]),color,overlayStyle.boundaryPx,true));qa.taskRegions++;}
    if(job.pos){const dot=new THREE.Mesh(new THREE.SphereGeometry(Math.max(1,extent*.0015),12,8),new THREE.MeshBasicMaterial({color:job.color||'#d39b35',depthTest:false}));dot.position.copy(point([...job.pos.slice(0,2),.5]));dot.userData.selection={type:'job',id:job.job_id};obj.userData.marker=dot;obj.add(dot);}
    dynamicRoot.add(obj);jobMeshes.set(job.job_id,obj);
  }
  threatRoot=new THREE.Group();mapRoot.add(threatRoot);
  for(const threat of run.threats||[]){const region=threat.polygon;if(!region?.length)continue;
    const area=batch([{polygon:region}],'#d56a5b');area.material.transparent=true;area.material.opacity=.22;area.material.depthWrite=false;area.position.y=.1;threatRoot.add(area,line([...region,region[0]].map(p=>[...p.slice(0,2),.2]),'#c45b50'));
  }
  qa.threatCount=(run.threats||[]).length;
  for(const {worker:w} of snapshot.workers){
    const group=new THREE.Group(),model=templates.get(w.kind)?.clone(true);
    if(['UGV','TANK','PLANE','QUAV'].includes(w.kind)&&!model)throw Error('缺少 '+w.kind+' 三维模型，请重新打开三维页面加载最新资产');
    const authored=manifest.models[w.kind]?.size_m||[1,1,1],dimensions=modelDimensions(run,w,authored);group.userData.dimensions=dimensions;
    if(model){model.scale.set(dimensions[0]/authored[0],dimensions[2]/authored[2],dimensions[1]/authored[1]);model.updateMatrixWorld(true);group.userData.modelBottom=new THREE.Box3().setFromObject(model).min.y;model.traverse(o=>{o.userData.shared=true;o.userData.selection={type:'worker',id:w.pid};});group.add(model);}
    // A separate locator remains readable at city scale; actual models keep metres.
    const marker=new THREE.Mesh(new THREE.SphereGeometry(1,10,8),new THREE.MeshBasicMaterial({color:w.team_id?w.color:w.kind==='QUAV'?'#b65c98':'#257b8f',transparent:true,opacity:.65,depthTest:false}));marker.renderOrder=3;marker.userData.selection={type:'worker',id:w.pid};group.add(marker);group.userData.marker=marker;group.userData.model=model;dynamicRoot.add(group);units.set(w.pid,group);
  }
  fit();for(const {worker:w} of snapshot.workers){const obj=units.get(w.pid),tag=label(window.WorkbenchPlatforms.label(w));tag.position.y=Math.max(2,extent*.012);tag.scale.set(extent*.045,extent*.009,1);obj.add(tag);obj.userData.label=tag;}if(token!==generation)return;qa.runId=run.id;qa.ready=true;qa.buildings=buildingIndex.length||buildings.length;qa.sceneBuildCount=(qa.sceneBuildCount||0)+1;qa.buildingSample=buildingIndex.reduce((best,b)=>!best||b.height_m>best.height_m?b:best,null);status.textContent=qa.geometrySource==='original-glb'?'原场景网格 · 米制坐标':'本轮冻结地图 · 米制坐标';
}
let routeRoot=null,lastRoutes='',lastTime=-1,lastTrail=0;
function label(text){const c=document.createElement('canvas');c.width=256;c.height=48;const ctx=c.getContext('2d');ctx.fillStyle='#ffffffdf';ctx.fillRect(0,0,256,48);ctx.fillStyle='#20475b';ctx.font='25px sans-serif';ctx.textAlign='center';ctx.fillText(text,128,33);const material=new THREE.SpriteMaterial({map:new THREE.CanvasTexture(c),depthTest:false});const sprite=new THREE.Sprite(material);return sprite;}
function update(snapshot){
  qa.time=snapshot.time;qa.positions={};qa.transforms={};qa.dimensions={};qa.visualOffsets={};
  for(const {worker:w,pose:p} of snapshot.workers){const obj=units.get(w.pid);if(!obj)continue;obj.visible=!p.disappeared;if(!obj.visible)continue;obj.position.copy(point([p.x,p.y,p.z||0]));if(obj.userData.model)obj.userData.model.rotation.y=worldYawToScene(p.yaw||0);
    if(obj.userData.model){const offset=groundDisplayOffset(p.z||0,obj.userData.modelBottom);obj.userData.model.position.y=offset;qa.visualOffsets[w.pid]=offset;}
    const distance=camera.position.distanceTo(obj.position),size=Math.max(...obj.userData.dimensions);
    obj.userData.marker.scale.setScalar(Math.max(.15,distance*.002));obj.userData.marker.visible=Boolean(w.team_id)||!obj.userData.model||distance>size*20;obj.userData.marker.material.opacity=p.lost?.2:.65;
    obj.userData.label.visible=check('show-labels');obj.userData.label.position.y=Math.max(size,distance*.018);obj.userData.label.scale.set(distance*.07,distance*.014,1);qa.positions[w.pid]=[p.x,p.y,p.z||0];qa.transforms[w.pid]=obj.position.toArray();qa.dimensions[w.pid]=obj.userData.dimensions;}
  const nextFocus=JSON.stringify(snapshot.focus);if(nextFocus!==focusKey){focusKey=nextFocus;if(snapshot.focus)focusSelected(snapshot);setFollow(snapshot.focus?.type==='worker'?snapshot.focus.id:null);}
  if(following){const object=units.get(following);if(!object)setFollow(null);else{const delta=object.position.clone().sub(followPosition);camera.position.add(delta);orbit.target.add(delta);followPosition.copy(object.position);}}
  document.getElementById('scene-3d-follow').hidden=!enabled;
  document.getElementById('scene-3d-follow').disabled=!following&&snapshot.focus?.type!=='worker';
  // Trails are always clipped at the shared replay time, including backwards seeks.
  if(lastTime!==snapshot.time||qa.trailMode!==`${check('show-trails')}:${check('full-trails')}`){qa.trailMode=`${check('show-trails')}:${check('full-trails')}`;dispose(trailRoot);trailRoot=new THREE.Group();scene.add(trailRoot);let n=0;for(const row of snapshot.workers)for(const segment of row.trails){trailRoot.add(stroke(segment.map(p=>[p.x,p.y,(p.z||0)+.1]),'#2d8e9f',check('full-trails')?overlayStyle.fullTrailPx:overlayStyle.recentTrailPx));n++;}qa.trailSegments=n;lastTime=snapshot.time;lastTrail=performance.now();}
  for(const [name,id] of [['buildings','show-obstacles'],['roads','show-roads'],['green','show-green'],['water','show-water']]){const mesh=layers.get(name);if(mesh)mesh.visible=document.getElementById(id)?check(id):true;}
  mapRoot.getObjectByName('coordinate_grid').visible=check('show-grid');
  if(buildingMesh&&buildingMesh.material.vertexColors!==check('height-colors'))heightColors(check('height-colors'));
  qa.layers=Object.fromEntries([...layers].map(([n,m])=>[n,m.visible]));
  threatRoot.visible=check('show-threats');qa.threatsVisible=threatRoot.visible;qa.jobStatuses={};for(const [id,obj] of jobMeshes){const state=snapshot.jobs[id]?.status||'pending';qa.jobStatuses[id]=state;obj.visible=state==='running';
    const target=snapshot.taskMarkers?.[id];
    if(target&&obj.userData.marker)obj.userData.marker.position.copy(point([...target,.5]));}
  const routeKey=JSON.stringify(snapshot.routes);if(routeKey!==lastRoutes){lastRoutes=routeKey;dispose(routeRoot);routeRoot=new THREE.Group();scene.add(routeRoot);for(const route of snapshot.routes||[]){const row=snapshot.workers.find(x=>x.worker.pid===route.pid);const altitude=route.mode==='air_direct'?(row?.pose.z||0):.15;routeRoot.add(line(route.path.map(p=>[p[0],p[1],altitude]),'#bc832e'));}qa.plannedPaths=(snapshot.routes||[]).length;}
  qa.modelKinds=snapshot.workers.filter(x=>units.get(x.worker.pid)?.userData.model).map(x=>x.worker.kind);
}
async function toggle(value){for(const id of ['show-sensor-range','show-blocked-line','show-landmarks','show-key-points','show-behaviors','show-starts']){const input=document.getElementById(id);if(input){input.disabled=value;input.title=value?'此图层可在二维视图查看':'';}}enabled=value;qa.enabled=value;host.hidden=!value;if(wrap)wrap.hidden=value;document.getElementById('scene-3d-fit').hidden=!value;document.getElementById('scene-3d-focus').hidden=!value;document.getElementById('scene-3d').classList.toggle('active',value);document.getElementById('scene-2d').classList.toggle('active',!value);if(value){try{initializing??=init();await initializing;}catch(e){fail(e);}}}
document.getElementById('scene-3d').onclick=()=>toggle(true);document.getElementById('scene-2d').onclick=()=>toggle(false);document.getElementById('scene-3d-fit').onclick=fit;document.getElementById('scene-3d-focus').onclick=()=>focusSelected();
document.getElementById('scene-3d-follow').onclick=()=>{if(following)setFollow(null);else{const selected=window.Workbench3DSource?.snapshot()?.focus;if(selected?.type==='worker'){focusSelected();setFollow(selected.id);}}};
for(const [id,factor] of [['map-zoom-in',.8],['map-zoom-out',1.25]])document.getElementById(id)?.addEventListener('click',e=>{if(!enabled||!initialized)return;e.stopImmediatePropagation();zoom(factor);},true);
document.getElementById('fit-map')?.addEventListener('click',e=>{if(enabled&&initialized){e.stopImmediatePropagation();fit();}},true);
function tick(){requestAnimationFrame(tick);if(!enabled||!initialized||!renderer||contextLost||document.hidden)return;const snapshot=window.Workbench3DSource?.snapshot();if(!snapshot||!snapshot.visible)return;if(snapshot.run!==currentRun){if(sceneSignature(snapshot)!==signature){openRun(snapshot).catch(e=>{if(currentRun===snapshot.run)fail(e);});return;}currentRun=snapshot.run;}if(qa.ready)update(snapshot);orbit.update();qa.camera=camera.position.toArray();qa.target=orbit.target.toArray();qa.frames=(qa.frames||0)+1;if(qa.buildingSample){const b=qa.buildingSample.world_bounds,p=point([(b[0]+b[3])/2,(b[1]+b[4])/2,b[5]]).project(camera);const rect=renderer.domElement.getBoundingClientRect();qa.buildingScreen=[rect.left+(p.x+1)*rect.width/2,rect.top+(1-p.y)*rect.height/2];}renderer.render(scene,camera);}
tick();
export {toggle,fit,focusSelected};
export function topView(value=true){setFollow(null);orbit.enableRotate=!value;if(!value){fit();return;}const distance=camera.position.distanceTo(orbit.target);camera.position.copy(orbit.target).add(new THREE.Vector3(0,distance,.0001));orbit.update();}

export function setInteractionMode(mode){
  if(!orbit)return;
  orbit.mouseButtons.LEFT=mode==='rotate'?THREE.MOUSE.ROTATE:THREE.MOUSE.PAN;
  orbit.mouseButtons.RIGHT=THREE.MOUSE.PAN;orbit.touches.ONE=mode==='rotate'?THREE.TOUCH.ROTATE:THREE.TOUCH.PAN;orbit.enableRotate=true;
  renderer.domElement.style.cursor=mode==='rotate'?'grab':'move';qa.interactionMode=mode;
}
function rayAt(e){const r=renderer.domElement.getBoundingClientRect(),ray=new THREE.Raycaster();ray.setFromCamera(new THREE.Vector2((e.clientX-r.left)/r.width*2-1,-(e.clientY-r.top)/r.height*2+1),camera);return ray;}
function groundCoordinates(e){const p=new THREE.Vector3();if(rayAt(e).ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0,1,0),0),p)){const world=[p.x,-p.z,0];qa.hoverCoordinates=world;window.dispatchEvent(new CustomEvent('map-coordinate',{detail:world}));}}
function selectBuilding(hit){
  const row=buildingIndex.find(b=>hit.faceIndex>=b.first_triangle&&hit.faceIndex<b.first_triangle+b.triangle_count);
  if(!row)return;
  dispose(selectionBox);const b=row.world_bounds;
  const box=new THREE.Box3(new THREE.Vector3(b[0],b[2],-b[4]),new THREE.Vector3(b[3],b[5],-b[1]));
  selectionBox=new THREE.Box3Helper(box,0xe69c36);selectionBox.material.depthTest=false;selectionBox.renderOrder=10;scene.add(selectionBox);
  qa.selectedBuilding=row;window.dispatchEvent(new CustomEvent('map-building',{detail:row}));
}
function heightColors(enabled){
  const g=buildingMesh.geometry,m=buildingMesh.material;
  if(enabled&&!g.attributes.color){const colors=new Float32Array(g.attributes.position.count*3),c=new THREE.Color();
    if(buildingIndex.length){for(const row of buildingIndex){c.setHSL(.55-Math.min(row.height_m/180,1)*.5,.45,.58);for(let i=row.first_triangle*3;i<(row.first_triangle+row.triangle_count)*3;i++){const v=g.index?g.index.getX(i):i;c.toArray(colors,v*3);}}}
    else{for(let i=0;i<g.attributes.position.count;i++){c.setHSL(.55-Math.min(g.attributes.position.getY(i)/180,1)*.5,.45,.58);c.toArray(colors,i*3);}}
    g.setAttribute('color',new THREE.BufferAttribute(colors,3));
  }
  m.userData.baseColor??=m.color.clone();m.color.copy(enabled?new THREE.Color(0xffffff):m.userData.baseColor);m.vertexColors=enabled;m.needsUpdate=true;qa.heightColors=enabled;
}
function anchorZoom(event){
  if(!mapRoot)return;
  const rect=renderer.domElement.getBoundingClientRect();
  const ray=rayAt(event||{clientX:rect.left+rect.width/2,clientY:rect.top+rect.height/2});
  const hit=ray.intersectObject(mapRoot,true).find(hit=>hit.object.isMesh&&hit.object.visible);
  const surface=hit?.point||ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0,1,0),0),new THREE.Vector3());
  if(!surface)return;
  const forward=camera.getWorldDirection(new THREE.Vector3());
  const distance=surface.clone().sub(camera.position).dot(forward);
  if(distance<orbit.minDistance)return;
  orbit.target.copy(camera.position).addScaledVector(forward,distance);orbit.update();
}
export function zoom(factor){if(!initialized||!Number.isFinite(factor)||factor<=0)return;if(factor<1)anchorZoom();camera.position.sub(orbit.target).multiplyScalar(factor).add(orbit.target);orbit.update();}
