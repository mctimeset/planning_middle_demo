// Keep the selected launch layout separate from the loaded replay.
(() => {
  const home=$('#initial-home'), canvas=$('#initial-canvas'), status=$('#initial-status');
  const mapSelect=$('#initial-map'), profileSelect=$('#initial-profile');
  const deleteButton=$('#initial-delete'),deleteDialog=$('#profile-delete-dialog');
  const colors={UGV:'#197256',TANK:'#a35728',PLANE:'#5947ac',QUAV:'#166db2'};
  const names={UGV:'履带车',TANK:'坦克',PLANE:'固定翼',QUAV:'四旋翼'};
  let selected, geometry, pending, view, markers=[], drag;
  const fleet=()=>selected.config.formation.formation.units;
  const description=()=>selected.maps[selected.map_id]+' · '+selected.profiles[selected.profile];
  function busy(){
    const loading=!!pending;
    for(const item of [mapSelect,profileSelect,$('#initial-default'),$('#initial-edit')])
      item.disabled=loading||!selected||state.busy;
    for(const key of ['map','profile'])$('#initial-'+key+'-folder').disabled=loading||!selected;
    deleteButton.disabled=loading||!selected||state.busy||selected.profile==='builtin';
    deleteButton.title=selected?.profile==='builtin'?'标准配置不可删除':'删除选中的平台配置';
    $('#open-config').disabled=loading||(!selected&&!state.run);
  }
  function choose(el,items,key){
    el.replaceChildren(...Object.entries(items).map(([id,label])=>new Option(label,id,false,id===key)));
  }
  function render(){
    const a=selected;
    choose(mapSelect,a.maps,a.map_id);
    choose(profileSelect,a.profiles,a.profile);
    status.textContent=a.warning||((a.default.map_id===a.map_id&&a.default.profile===a.profile?'默认启动配置':'当前选择')+' · '+fleet().length+' 台');
    const legend=$('#initial-legend');
    legend.replaceChildren();
    for(const [key,name] of Object.entries(names)){
      const node=document.createElement('span');
      node.style.setProperty('--unit-color',colors[key]);
      node.textContent=name+' '+fleet().filter(u=>u.platform_class===key).length+' 台';
      legend.append(node);
    }
    if(!home.hidden){
      window.WorkbenchPlatforms.register(fleet(),a.config.formation.formation.team_id||1);
      $('#run-mode').textContent='已就绪';
      $('#run-semantic').textContent=description();
      $('#side-jobs').textContent='0';
      drawMap();
    }
  }
  function fit(deployment){
    if(!selected)return;
    const pts=fleet().map(u=>u.position);
    const xs=pts.map(p=>p.x??p[0]),ys=pts.map(p=>p.y??p[1]);
    const [x,y,r,t]=deployment?[Math.min(...xs)-18,Math.min(...ys)-18,Math.max(...xs)+18,Math.max(...ys)+18]:geometry.map.bounds;
    view={x:(x+r)/2,y:(y+t)/2,w:r-x,h:t-y,zoom:1};
    $('#initial-pose').textContent='滚轮缩放 · 拖动平移 · 指向平台查看位置';
    drawMap();
  }
  function drawMap(){
    const w=canvas.clientWidth,h=canvas.clientHeight;
    if(home.hidden||!w||!h||!view)return;
    const ratio=Math.min(window.devicePixelRatio||1,2);
    canvas.width=w*ratio;canvas.height=h*ratio;
    const ctx=canvas.getContext('2d');
    ctx.scale(ratio,ratio);
    const s=view.scale=view.zoom*Math.min((w-24)/view.w,(h-24)/view.h);
    const X=x=>w/2+(x-view.x)*s,Y=y=>h/2-(y-view.y)*s;
    const [l,b,r,t]=geometry.map.bounds;
    ctx.fillStyle='#f7f9f4';ctx.fillRect(X(l),Y(t),(r-l)*s,(t-b)*s);
    ctx.drawImage(geometry.backdrop,X(l),Y(t),(r-l)*s,(t-b)*s);
    markers=[];
    for(const u of fleet()){
      const px=u.position.x??u.position[0],py=u.position.y??u.position[1];
      const x=X(px),y=Y(py),angle=u.heading_rad||0;
      const id=window.WorkbenchPlatforms.label(u);
      markers.push({x,y,text:id+' · X '+px.toFixed(2)+' m · Y '+py.toFixed(2)+' m · Z '+(u.altitude_m||0)+' m · 朝向 '+(angle*180/Math.PI).toFixed(1)+'°'});
      drawPlatformIcon(ctx,u.platform_class,x,y,Math.max(4,Math.min(11,s*2.2)),angle,
        u.status==='OFFLINE'?'#89918f':colors[u.platform_class]);
      if(s>5){
        ctx.font='12px sans-serif';ctx.fillStyle='#243833';ctx.lineWidth=3;ctx.strokeStyle='white';
        ctx.strokeText(id,x+9,y+4);ctx.fillText(id,x+9,y+4);
      }
    }
  }
  canvas.onwheel=e=>{
    if(!view?.scale)return;
    e.preventDefault();
    const before=view.zoom;
    view.zoom=Math.max(.05,Math.min(128,before*(e.deltaY<0?1.25:.8)));
    const d=(1-before/view.zoom)/view.scale;
    view.x+=(e.offsetX-canvas.clientWidth/2)*d;
    view.y-=(e.offsetY-canvas.clientHeight/2)*d;
    drawMap();
  };
  canvas.onpointerdown=e=>{
    if(!view?.scale)return;
    canvas.setPointerCapture(e.pointerId);
    drag={x:e.clientX,y:e.clientY};
  };
  canvas.onlostpointercapture=()=>{drag=null;};
  canvas.onpointermove=e=>{
    if(drag){
      view.x-=(e.clientX-drag.x)/view.scale;
      view.y+=(e.clientY-drag.y)/view.scale;
      drag={x:e.clientX,y:e.clientY};drawMap();return;
    }
    const hit=markers.find(m=>Math.hypot(e.offsetX-m.x,e.offsetY-m.y)<10);
    $('#initial-pose').textContent=hit?.text||'滚轮缩放 · 拖动平移 · 指向平台查看位置';
  };
  new ResizeObserver(drawMap).observe(canvas);
  $('#initial-fit').onclick=()=>fit(false);
  $('#initial-focus').onclick=()=>fit(true);
  function load(data){
    if(pending)return pending;
    status.textContent='正在加载地图与平台…';
    pending=(async()=>{
      try{
        const next=await api('/api/initial',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)});
        const nextGeometry=await window.InitialGeometry(next.config);
        const changed=nextGeometry.map!==geometry?.map;
        geometry=nextGeometry;selected=next;
        if(changed||data.action==='save'||data.profile)fit(true);
        render();
      }catch(err){
        if(selected)render();
        status.textContent=err.message;
        throw err;
      }finally{pending=null;busy();}
    })();
    busy();
    return pending;
  }
  function ensure(){return pending||(selected?Promise.resolve():load({}));}
  function identity(){
    return {map_id:selected.map_id,profile:selected.profile,revision:selected.revision,map_sha256:selected.config.formation.meta._initial_map};
  }
  const report=err=>toast(err.message);
  for(const key of ['map','profile']){
    const button=$('#initial-'+key+'-folder');
    button.onclick=async()=>{
      button.disabled=true;
      try{
        const result=await api('/api/initial',{method:'POST',headers:{'Content-Type':'application/json'},
          body:JSON.stringify({...identity(),action:'open_'+key})});
        toast('文件位置：'+result.path);
      }catch(err){report(err);}
      finally{busy();}
    };
  }
  mapSelect.onchange=()=>load({map_id:mapSelect.value}).catch(report);
  profileSelect.onchange=()=>load({...identity(),profile:profileSelect.value}).catch(report);
  $('#initial-edit').onclick=()=>window.openInitialEditor('fleet');
  $('#initial-default').onclick=()=>load({...identity(),action:'default'}).then(()=>toast('已设为默认启动配置')).catch(report);
  deleteButton.onclick=()=>{
    if(deleteButton.disabled)return;
    const current=selected;
    const isDefault=current.default.map_id===current.map_id&&current.default.profile===current.profile;
    $('#profile-delete-message').textContent='确认删除“'+current.profiles[current.profile]+'”吗？删除后将切换到当前地图的标准配置。'
      +(isDefault?'下次启动也将使用该标准配置。':'')+'文件将移入配置回收目录，历史运行保留。';
    deleteDialog.returnValue='cancel';
    deleteDialog.onclose=async()=>{
      if(deleteDialog.returnValue!=='delete'||selected!==current||deleteButton.disabled)return;
      try{
        await load({...identity(),action:'delete'});
        toast('已删除平台配置，已切换到当前地图的标准配置');
      }catch(err){report(err);}
    };
    deleteDialog.showModal();
  };
  async function show(){
    home.hidden=false;
    document.body.classList.add('initial-active');
    $('#run-select').value='';
    renderRuns();
    window.WorkbenchUI?.status('');
    if(selected&&!pending)render();
    else try{await ensure();}catch(err){report(err);}
  }
  window.InitialState={
    current:()=>selected,description,ensure,busy,show,
    save:(name,units,overrides)=>load({...identity(),action:name===null?'update':'save',name,units,overrides}),
    hide(){
      home.hidden=true;
      document.body.classList.remove('initial-active');
      $('#open-config').disabled=!!pending;
    },
    home(){
      setPlaying(false);
      state.loadToken++;
      state.run=null;state.t=0;state.selectedTaskId=null;
      const url=new URL(location.href);
      for(const key of ['source','t','task','view','page','new'])url.searchParams.delete(key);
      history.replaceState(null,'',url);
      setPage('overview');show();
    }
  };
  if(!new URLSearchParams(location.search).has('source')){
    document.body.classList.add('initial-active');
    home.hidden=false;
  }
  busy();
})();
