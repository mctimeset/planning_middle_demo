/* Current maps, planner objectives and immutable run inputs for the new UI. */
(() => {
  const map = document.createElement('select'); map.id = 'config-map';
  map.add(new Option('实景城市全图','overture_full'));map.disabled=true;
  const currentScenarios=new Set(['interop_containment','interop_hold','interop_patrol','interop_recon','interop_asl','interop_overture_navigation','interop_bench_multitask','interop_platform_attack']);
  const random = document.createElement('input'); random.type='checkbox'; random.checked=true;
  random.id='config-randomize-tasks';
  random.title='全图随机任务中心距初始阵地至少1000米，完整活动范围与阵地至少间隔800米。';
  const seed = document.createElement('input'); seed.type='number'; seed.min=0; seed.max=2147483647;
  seed.value=0; seed.id='config-task-seed';
  const field=(text,input)=>{const label=document.createElement('label');label.className='field';label.append(text,input);return label;};
  const anchor=document.getElementById('config-scenario').closest('label');
  anchor.after(field('规划与显示地图',map),field('随机任务区与威胁区',random),field('场景种子（0=新种子）',seed));
  const groundRoad=document.createElement('select');groundRoad.id='config-ground-road-mode';
  groundRoad.add(new Option('自由可通行区域','free'));groundRoad.add(new Option('严格沿路（暂缓使用）','strict'));
  groundRoad.options[1].disabled=true;
  groundRoad.title='严格沿路仅允许在道路面及平台安全净空内移动。新运行首次启用时将地面初始位置布置到合法道路；离路任务点不会自动移动，可能不可达。';
  const groundField=field('地面行驶范围',groundRoad),groundHint=document.createElement('small');
  groundHint.className='muted';groundHint.hidden=true;groundHint.textContent='新运行将为地面平台调整道路出发点；离路任务点可能不可达。';
  groundField.append(groundHint);map.closest('label').after(groundField);
  let supportsGroundRoad=false;
  const syncGroundHint=()=>{groundHint.hidden=groundRoad.value!=='strict';groundHint.textContent=supportsGroundRoad?'新运行将为地面平台调整道路出发点；离路任务点可能不可达。':'当前后端不支持严格沿路，请重新启动工作台并打开新服务地址。';};
  groundRoad.addEventListener('change',syncGroundHint);
  const objective=document.getElementById('config-objective') || document.querySelector('[name=objective]');
  if(objective){objective.id='config-objective';objective.replaceChildren(...Object.entries({makespan:'时效优先（按任务加权）',energy:'能耗优先（按任务加权）',exposure:'暴露度优先（按任务加权）'}).map(([value,label])=>new Option(label,value)));objective.value='makespan';}
  const isMesh=id=>id==='interop_overture_navigation';
  const request=data=>{
    if(data.scenario==='interop_platform_attack')return {...data,mode:'normal',map_id:'source',randomize_tasks:false,reseed_on_run:false};
    const roadMode='free';
    if(!supportsGroundRoad&&roadMode==='strict')throw new Error('当前后端不支持严格沿路，请重新启动工作台并打开新服务地址。');
    const result={...data,mode:'normal',map_id:'overture_full',
    randomize_tasks:isMesh(data.scenario)?false:random.checked,
    task_seed:Number(seed.value)||0,reseed_on_run:isMesh(data.scenario)?false:!Number(seed.value)};
    if(supportsGroundRoad)result.ground_road_mode=roadMode;
    else delete result.ground_road_mode;
    return result;
  };
  const syncMap=()=>{
    const scenario=document.getElementById('config-scenario').value;
    if(scenario==='interop_platform_attack'){
      map.replaceChildren(new Option('当前想定地图','source'));map.disabled=true;
      random.disabled=seed.disabled=true;random.checked=false;syncGroundHint();return;
    }
    map.replaceChildren(new Option('实景城市全图','overture_full'));
    const mesh=isMesh(scenario);
    map.value='overture_full';
    if(mesh){random.checked=false;}
    map.disabled=true;
    syncGroundHint();
    random.disabled=seed.disabled=mesh;
    const ticks=document.querySelector('#config-form [name=max_ticks]');
    if(random.checked&&!mesh&&ticks.dataset.userEdited!=='true'&&scenario!=='interop_bench_multitask')ticks.value=2400;
  };
  document.getElementById('config-scenario').addEventListener('change',syncMap);
  random.addEventListener('change',syncMap);
  window.BrowserIntegration={request,scenarioSupported:id=>currentScenarios.has(id),groundRoadMode(value){groundRoad.value='free';syncGroundHint();return groundRoad.value;},mapId:()=>'overture_full',catalog(data){
    supportsGroundRoad=data.features?.ground_road_mode===true;
    map.replaceChildren(new Option('实景城市全图','overture_full'));
    syncMap();
  }};
  const apiOriginal=api;
  api=async function(url,options){
    if(url==='/api/runs'&&options?.body){const data=JSON.parse(options.body);if(data.replay_edit)return apiOriginal(url,options);options={...options,body:JSON.stringify({...request(data),live:document.querySelector('[name=live]')?.checked||false,...(data.edit?{randomize_tasks:false,reseed_on_run:false}: {})})};}
    return apiOriginal(url,options);
  };
  const editSource=document.getElementById('editor-source');
  const liveOption=[...editSource.options].find(option=>option.value==='live');if(liveOption)liveOption.hidden=true;
  editSource.add(new Option('当前运行初始配置（另建运行）','initial'));
  const runOption=[...editSource.options].find(option=>option.value==='run');
  if(runOption)runOption.textContent='当前回放暂停时刻（修改并续算）';
})();


// Workbench controls share the existing runtime API and input contracts.
(() => {
  const selector=document.getElementById('task-select');
  const follow=document.createElement('input');follow.type='checkbox';follow.checked=true;follow.id='follow-current-task';
  const label=document.createElement('label');label.className='checkbox-field';label.append(follow,'跟随执行');selector.closest('label').after(label);
  selector.addEventListener('change',()=>{follow.checked=false;});
  document.addEventListener('click',event=>{if(event.target.closest('[data-job]'))follow.checked=false;},true);
  follow.onchange=()=>{renderTime();draw();};
  let followRun=null;
  window.followExecutionTask=()=>{
    if(!state.run)return;
    if(followRun!==state.run.id){followRun=state.run.id;follow.checked=true;}
    if(!follow.checked)return;
    const current=frame();if(!current)return;
    const jobs=state.run.report.jobs;
    const active=jobs.filter(job=>['running','assigned'].includes(current.jobs[job.job_id]?.status));
    const chosen=active.find(job=>job.job_id===state.selectedTaskId)||active[0]||
      jobs.find(job=>current.jobs[job.job_id]?.status==='pending');
    if(chosen){state.selectedTaskId=chosen.job_id;selector.value=chosen.job_id;}
  };
  let controlling=false;
  document.addEventListener('click',async event=>{
    if(!event.target.closest('#play')||!state.run?.live)return;
    event.preventDefault();event.stopImmediatePropagation();if(controlling)return;
    controlling=true;const button=document.getElementById('play');button.disabled=true;
    try{
      const paused=state.run.live.paused;
      const reply=await api('/api/live/'+encodeURIComponent(state.run.id),{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action:paused?'resume':'pause'})});
      state.run.live.paused=reply.paused;state.run.live.sim_s=reply.config.sim_s;state.t=reply.config.sim_s;
      button.textContent=reply.paused?'▶ 继续实时运行':'Ⅱ 暂停实时运行';
      document.getElementById('play-state').textContent=reply.paused?'实时计算已暂停，可查看或编辑':'实时运行';renderTime();draw();
    }catch(error){toast(error.message);}finally{controlling=false;button.disabled=false;}
  },true);

  const section=document.createElement('section');section.id='threat-editor';
  section.innerHTML='<h3>威胁区设置</h3><p id="threat-editor-note" class="form-note"></p><div style="display:flex;align-items:center;gap:8px;flex-wrap:wrap;margin-bottom:8px"><span id="threat-map-status" role="status" style="flex:1"></span><button type="button" class="button small" id="threat-map-fit">显示全图</button><button type="button" class="button small" id="threat-map-in" aria-label="放大威胁区地图">＋</button><button type="button" class="button small" id="threat-map-out" aria-label="缩小威胁区地图">−</button></div><canvas id="threat-preview" width="1200" height="520" aria-label="当前地图全景与威胁区，滚轮缩放、拖动平移" style="display:block;width:100%;height:480px;border:1px solid #d5e2de;border-radius:8px"></canvas><p class="editor-hint">滚轮缩放 · 拖动平移 · 点击“定位威胁区”查看局部 · 修改下方中心坐标和范围调整威胁区</p><div id="threat-rows"></div><button type="button" class="button" id="add-threat">＋ 新增威胁区</button>';
  const ticks=document.getElementById('editor-ticks');ticks.closest('label').before(section);
  const rows=section.querySelector('#threat-rows');let data=null,editable=false;
  const canvas=section.querySelector('#threat-preview'),mapStatus=section.querySelector('#threat-map-status');
  const fit=section.querySelector('#threat-map-fit'),zoomIn=section.querySelector('#threat-map-in'),zoomOut=section.querySelector('#threat-map-out');
  const mapCache=new Map();let geometry=null,backdrop=null,view=null,loadVersion=0;
  const camera={getBounds:()=>view,setBounds(bounds){view=bounds.slice();paint();}};
  const clone=value=>JSON.parse(JSON.stringify(value));
  async function loadGeometry(config){
    const meta=config.formation.meta||{};
    const id=config.run_id?(meta.map_id||config.request?.map_id):config.request?.map_id;
    // Saved runs use their own frozen geometry, independently of the installed map.
    if(config.run_id&&meta.map_geometry_snapshot)return meta.map_geometry_snapshot;
    if(config.run_id&&meta.map_geometry_snapshot_gzip){
      const bytes=Uint8Array.from(atob(meta.map_geometry_snapshot_gzip),ch=>ch.charCodeAt(0));
      return JSON.parse(await new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))).text());
    }
    if(['overture_full','overture_local'].includes(id)){
      if(!mapCache.has(id))mapCache.set(id,api('/api/maps/'+encodeURIComponent(id)).then(doc=>({
        id:doc.id,label:doc.label,bounds:doc.bounds,surfaces:doc.parks||[],roads:doc.roads||[],
        obstacles:[...(doc.buildings||[]),...(doc.obstacles||[])]
      })).catch(error=>{mapCache.delete(id);throw error;}));
      return mapCache.get(id);
    }
    return {id:id||'source',label:meta.map_label||'运行保存地图',
      bounds:meta.map_scene_bounds||meta.scene_bounds||[-300,-300,300,300],
      obstacles:(config.formation.constraints||[]).filter(zone=>zone.type==='no_go')
        .map(zone=>({polygon:zone.area?.polygon||zone.area})),roads:[],surfaces:[]};
  }
  function prepareBackdrop(map){
    const image=document.createElement('canvas'),[x0,y0,x1,y1]=map.bounds;
    const scale=4096/Math.max(x1-x0,y1-y0);
    image.width=Math.ceil((x1-x0)*scale);image.height=Math.ceil((y1-y0)*scale);
    const ctx=image.getContext('2d');
    for(const [key,color] of [['surfaces','#d9e6cd'],['roads','#d8ddda'],['obstacles','#aab8b6']])for(const item of map[key]||[]){
      if(!item.polygon?.length)continue;ctx.beginPath();
      item.polygon.forEach((p,i)=>{const x=(p[0]-x0)*scale,y=(y1-p[1])*scale;i?ctx.lineTo(x,y):ctx.moveTo(x,y);});
      ctx.closePath();ctx.fillStyle=color;ctx.fill();
    }
    return image;
  }
  function field(title,value,type='number'){
    const box=document.createElement('label');box.className='field';box.append(title);
    const input=document.createElement('input');input.type=type;input.value=value;input.disabled=!editable;
    if(type==='number'){input.step='any';input.required=true;}box.append(input);return {box,input};
  }
  function add(zone){
    const card=document.createElement('div');card.className='editor-row';
    const points=zone.area?.polygon||zone.area;const xs=points.map(p=>p[0]),ys=points.map(p=>p[1]);
    const x0=Math.min(...xs),x1=Math.max(...xs),y0=Math.min(...ys),y1=Math.max(...ys);
    const entries={id:field('编号',zone.constraint_id,'text'),intensity:field('强度',zone.intensity??1),x:field('中心 X',(x0+x1)/2),y:field('中心 Y',(y0+y1)/2),width:field('横向范围（米）',x1-x0),height:field('纵向范围（米）',y1-y0)};
    entries.intensity.input.min=0;entries.width.input.min=entries.height.input.min=.01;
    const scope=document.createElement('select');scope.disabled=!editable;
    for(const [value,text] of Object.entries({ground:'对地',air:'对空',all:'空地'}))scope.add(new Option(text,value));scope.value=zone.applies_to||'ground';
    const scopeLabel=document.createElement('label');scopeLabel.className='field';scopeLabel.append('作用对象',scope);
    const grid=document.createElement('div');grid.className='param-fields';
    Object.assign(grid.style,{display:'grid',gridTemplateColumns:'repeat(auto-fit,minmax(180px,1fr))',gap:'12px',marginBottom:'12px'});
    grid.append(...Object.values(entries).map(e=>e.box),scopeLabel);
    const remove=document.createElement('button');remove.type='button';remove.className='button';remove.textContent='删除威胁区';remove.disabled=!editable;remove.onclick=()=>{card.remove();changed();};
    const locate=document.createElement('button');locate.type='button';locate.className='button';locate.textContent='定位威胁区';
    locate.onclick=()=>{try{const zone=card.read(),points=zone.area?.polygon||zone.area;
      const xs=points.map(p=>p[0]),ys=points.map(p=>p[1]);
      const cx=(Math.min(...xs)+Math.max(...xs))/2,cy=(Math.min(...ys)+Math.max(...ys))/2;
      const span=Math.max(150,Math.max(...xs)-Math.min(...xs),Math.max(...ys)-Math.min(...ys))*1.8;
      view=[cx-span/2,cy-span/2,cx+span/2,cy+span/2];paint();canvas.scrollIntoView({block:'center'});
    }catch(error){toast(error.message);}};
    card.append(grid,locate,remove);card.read=()=>{
      const values={};for(const [key,item] of Object.entries(entries)){values[key]=key==='id'?item.input.value.trim():Number(item.input.value);if(key!=='id'&&(!item.input.value.trim()||!Number.isFinite(values[key])))throw Error('威胁区参数需要完整数字');}
      if(!values.id||values.width<=0||values.height<=0||values.intensity<0)throw Error('请填写威胁区编号、非负强度与正宽高');
      const unchanged=values.x===(x0+x1)/2&&values.y===(y0+y1)/2&&values.width===x1-x0&&values.height===y1-y0;
      const polygon=unchanged?clone(points):points.map(p=>[values.x+(p[0]-(x0+x1)/2)*values.width/(x1-x0),values.y+(p[1]-(y0+y1)/2)*values.height/(y1-y0)]);
      return {...clone(zone),constraint_id:values.id,type:'threat',intensity:values.intensity,applies_to:scope.value,area:zone.area?.polygon?{...clone(zone.area),polygon}:polygon};
    };card.addEventListener('input',changed);card.addEventListener('change',changed);rows.append(card);
  }
  function changed(){paint();window.dispatchEvent(new Event('workbench-editor-map'));}
  function paint(){
    if(!data||!canvas.clientWidth)return;const ctx=canvas.getContext('2d');
    const width=canvas.clientWidth,height=canvas.clientHeight,ratio=devicePixelRatio||1;
    canvas.width=Math.round(width*ratio);canvas.height=Math.round(height*ratio);ctx.setTransform(ratio,0,0,ratio,0,0);
    ctx.fillStyle='#f1f4ec';ctx.fillRect(0,0,width,height);
    if(!geometry||!view||!backdrop)return;
    const scale=Math.min((width-40)/(view[2]-view[0]),(height-40)/(view[3]-view[1]));
    const project=p=>[width/2+(p[0]-(view[0]+view[2])/2)*scale,height/2-(p[1]-(view[1]+view[3])/2)*scale];
    canvas.dataset.mapBounds=JSON.stringify(geometry.bounds);canvas.dataset.viewBounds=JSON.stringify(view);
    const [x0,y0,x1,y1]=geometry.bounds,start=project([x0,y1]),end=project([x1,y0]);
    ctx.drawImage(backdrop,start[0],start[1],end[0]-start[0],end[1]-start[1]);
    ctx.strokeStyle='#92a5a0';ctx.strokeRect(start[0],start[1],end[0]-start[0],end[1]-start[1]);
    const polygon=(points,color)=>{if(!points?.length)return;ctx.beginPath();points.forEach((p,i)=>{const q=project(p);if(i)ctx.lineTo(...q);else ctx.moveTo(...q);});ctx.closePath();ctx.fillStyle=color;ctx.fill();ctx.stroke();};
    for(const row of rows.children)try{
      const zone=row.read(),points=zone.area?.polygon||zone.area;
      const color={ground:'#bd7139',air:'#7c3aed',all:'#b43b50'}[zone.applies_to]||'#bd7139';
      ctx.strokeStyle=color;ctx.lineWidth=1.5;polygon(points,color+'55');
      const xs=points.map(p=>p[0]),ys=points.map(p=>p[1]);
      const [x,y]=project([(Math.min(...xs)+Math.max(...xs))/2,(Math.min(...ys)+Math.max(...ys))/2]);
      if((Math.max(...xs)-Math.min(...xs))*scale<8){ctx.beginPath();ctx.arc(x,y,4,0,Math.PI*2);ctx.stroke();}
      ctx.font='12px Microsoft YaHei';ctx.fillStyle=color;ctx.fillText(zone.constraint_id,x+7,y-7);
    }catch{}
    ctx.fillStyle='#315c50';ctx.font='12px Microsoft YaHei';ctx.fillText('北 ↑ · 米制坐标',12,20);
    const meters=10**Math.floor(Math.log10(100/scale));
    ctx.strokeStyle='#315c50';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(14,height-15);ctx.lineTo(14+meters*scale,height-15);ctx.stroke();ctx.fillText(meters+' m',14,height-22);
  }
  fit.onclick=()=>{if(geometry){view=geometry.bounds.slice();paint();}};
  zoomIn.onclick=()=>{if(view)window.SceneNavigation?.zoom(canvas,camera,1.5);};
  zoomOut.onclick=()=>{if(view)window.SceneNavigation?.zoom(canvas,camera,1/1.5);};
  new ResizeObserver(paint).observe(canvas);
  document.getElementById('add-threat').onclick=()=>{let n=1;const ids=[...rows.children].map(row=>{try{return row.read().constraint_id;}catch{return '';}});while(ids.includes('THREAT-'+n))n++;
    const cx=view?(view[0]+view[2])/2:0,cy=view?(view[1]+view[3])/2:0;
    add({constraint_id:'THREAT-'+n,type:'threat',applies_to:'ground',intensity:.7,area:{polygon:[[cx-20,cy-20],[cx+20,cy-20],[cx+20,cy+20],[cx-20,cy+20]]}});changed();};
  window.ThreatEditor={load(config,allowed){
    const version=++loadVersion;data=config;editable=allowed;geometry=backdrop=view=null;
    delete canvas.dataset.mapId;delete canvas.dataset.mapBounds;delete canvas.dataset.viewBounds;
    rows.replaceChildren();for(const zone of config.formation.constraints||[])if(zone.type==='threat')add(zone);
    document.getElementById('add-threat').disabled=!editable;
    document.getElementById('threat-editor-note').textContent=editable?'支持新增、删除、移动和缩放；保存后参与本轮规划。此编辑配置按当前位置保存，不再次随机化。':'当前配置只读。';
    mapStatus.textContent='正在读取当前地图全景…';for(const button of [fit,zoomIn,zoomOut])button.disabled=true;paint();
    loadGeometry(config).then(map=>{if(version!==loadVersion)return;
      geometry=map;view=map.bounds.slice();backdrop=prepareBackdrop(map);
      canvas.dataset.mapId=map.id;canvas.dataset.obstacleCount=String(map.obstacles?.length||0);
      mapStatus.textContent=map.label+' · '+Math.round(map.bounds[2]-map.bounds[0])+' × '+Math.round(map.bounds[3]-map.bounds[1])+' 米';
      for(const button of [fit,zoomIn,zoomOut])button.disabled=false;
      window.SceneNavigation?.bind(canvas,camera);paint();
      window.dispatchEvent(new Event('workbench-editor-map'));
    }).catch(error=>{if(version===loadVersion){mapStatus.textContent='地图读取失败：'+error.message;paint();}});
  },get(){return [...rows.children].map(row=>row.read());},geometry(){return geometry;},drawMap(context,project){
    if(!geometry||!backdrop)return false;
    const [x0,y0,x1,y1]=geometry.bounds,start=project([x0,y1]),end=project([x1,y0]);
    context.drawImage(backdrop,start[0],start[1],end[0]-start[0],end[1]-start[1]);return true;
  }};
})();
