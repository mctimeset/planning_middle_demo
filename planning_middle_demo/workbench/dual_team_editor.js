(() => {
  const panel = document.getElementById('dual-team-editor');
  const enabled = panel.querySelector('[data-enabled]');
  const body = panel.querySelector('[data-body]');
  const count = panel.querySelector('[data-count]');
  const tabs = [1, 2].map(id => panel.querySelector('[data-team="' + id + '"]'));
  const heading = document.getElementById('editor-task-heading');
  const hint = document.getElementById('editor-task-hint');
  const add = document.getElementById('editor-add-task');
  const names = {1:'蓝方', 2:'红方'};
  const kinds = {UGV:'履带式无人车', TANK:'主战坦克', PLANE:'固定翼无人机', QUAV:'四旋翼无人机'};
  const active = () => !panel.hidden && enabled.checked;
  const taskRows = () => [...document.querySelectorAll('#editor-tasks > .editor-row')].filter(r=>r.typeNode);
  let side = 1, bindings = {}, redOverrides, onToggle = () => {};
  let roster = {1:[], 2:[]};
  let damageTargets;

  function field(parent, title, value) {
    const label = document.createElement('label');
    label.className = 'param-field';
    const node = document.createElement('input');
    node.type = 'number';
    node.step = 'any';
    node.value = value;
    label.append(title, node);
    parent.append(label);
    return node;
  }

  function number(node, label) {
    const value = Number(node.value);
    if (node.value.trim() === '' || !Number.isFinite(value)) throw Error(label+'须填写数值');
    return value;
  }

  function attach(row,fields,task,team) {
    const box = document.createElement('div');
    box.className='wide dual-links'; box.hidden=true;
    fields.append(box);
    const selection = (team === undefined && bindings[task.task_id]) || {members:[],targets:[]};
    row.sceneSide = team ?? selection.team_id ?? 1;
    const own = names[row.sceneSide], other = names[3-row.sceneSide];
    const members=new Set(selection.members), targets=new Set(selection.targets);
    const hold=task.task_type==='T-HLD', perimeter=task.task_type==='T-SEC';
    const settings=document.createElement('div');
    settings.className='editor-fields';
    const params=task.params||{};
    const measures=hold ? [['post_radius_m','坚守点位半径（米）',5]] :
      perimeter ? [['ground_inset_m','地面内缩（米）',5],['air_offset_m','空中外延（米）',20]] : [];
    const controls=measures.map(([key,title,value])=>[key,field(settings,title,params[key]??value),title]);
    row.sceneMeasures=()=>Object.fromEntries(controls.map(([k,el,title])=>[k,number(el,title)]));
    const replacement=document.createElement('input');
    replacement.type='checkbox';
    replacement.checked=params.platform_replacement===true;
    const replacementLabel=document.createElement('label');
    replacementLabel.className='checkbox-field';
    replacementLabel.append(replacement,'平台替补');
    const replacementHelp=document.createElement('p');
    replacementHelp.className='editor-hint';
    replacementHelp.textContent='启用后，停用平台的编组位置与预设动作由同阵营、同类型、未分配任务的可用平台接续。没有候补时保留当前任务状态并记录原因。';
    row.replacementEnabled=()=>replacement.checked;
    const assault=task.task_type==='T-ASL';
    row.refreshScene=(ownOptions,opponents)=>{
      box.hidden=!active();
      row.toggleBinding?.(active());
      if(box.hidden)return;
      box.replaceChildren();
      const options=(title,items,set,single=false)=>{
        const header=document.createElement('strong');
        const grid=document.createElement('div');
        grid.className='dual-unit-options';
        const update=()=>{header.textContent=title+' · '+set.size;};
        for (const [cid,label] of items) {
          const input=document.createElement('input');
          input.type=single?'radio':'checkbox';
          if(single)input.name='target-'+row.ref;
          input.checked=set.has(cid);
          input.onchange=()=>{
            if(single)set.clear();
            if(input.checked)set.add(cid);else set.delete(cid);
            update();
            if(single)row.refreshScene(ownOptions,opponents);
            row.repaintMap?.();
          };
          const item=document.createElement('label');
          item.append(input,label); grid.append(item);
        }
        for(const cid of [...set]) if(!items.some(([v])=>v===cid))set.delete(cid);
        update();
        box.append(header,grid);
      };
      if(controls.length)box.append(settings);
      const allowed = kind => damageTargets?.[kind] || [];
      const opponentsAvailable = assault ? opponents.filter(([,,kind])=>
        ownOptions.some(([,,source])=>allowed(source).includes(kind))) : opponents;
      const selected = opponentsAvailable.find(([id])=>targets.has(id))?.[2];
      options(own+'执行平台 · 可跨任务复选',ownOptions.filter(([,,kind])=>
        (!assault || (selected ? allowed(kind).includes(selected) : allowed(kind).length>0))
        && (!hold||kind!=='PLANE')),members);
      if(assault)options(other+'目标 · 单选',opponentsAvailable,targets,true);
      else if(!perimeter&&!hold)options('关联'+other+' · 留空时自动关联全部',opponents,targets);
      else targets.clear();
      const hint=document.createElement('p');
      hint.className='editor-hint';
      hint.textContent=assault?(opponentsAvailable.length
        ?'选择目标后仅保留兼容的执行平台。各平台进入范围后独立触发交互。'
        :'当前双方没有兼容的目标与执行平台，请检查初始平台配置。'):
        hold?'至少选择一台地面平台，可增加一台四旋翼。':
        perimeter?'地面沿内环巡游，空中沿外环飞行。':'作业时间按有效执行时长累计，人数不足一半时等待。';
      box.append(hint,replacementLabel,replacementHelp);
    };
    row.copyMembers=link=>{
      for(const id of link.members)members.add(id);
      if(!assault || link.targets.length===1)for(const id of link.targets)targets.add(id);
    };
    row.getScene=()=>({team_id:row.sceneSide, members:[...members], targets:[...targets]});
  }

  function redUnit(unit) {
    const row = {car_id:200+Number(unit.robot_id), platform_class:unit.platform_class,
      position:point(unit), status:unit.status==='READY'?'READY':'OFFLINE'};
    for(const key of ['altitude_m','heading_rad','speed_mps','sensor','payload','payload_kg',
      'battery','endurance_s','vertical_speed_mps','work_rate','move_cost','work_cost',
      'capabilities','platform_type']) {
      if(unit[key]!=null)row[key]=unit[key];
    }
    return row;
  }

  function point(unit) {
    const p=unit.position;
    return [p.x??p[0],p.y??p[1]];
  }

  function syncUnits(units) {
    if(panel.hidden)return;
    roster[1]=units.map(u=>({...u,car_id:100+Number(u.robot_id)}));
    refresh();
  }

  function showTeam(team) {
    side=active()?team:1;
    const rows=taskRows();
    heading.textContent=active()?names[side]+'任务配置':'任务配置';
    hint.hidden=active();
    add.textContent=active()?'＋ 新增'+names[side]+'任务':'＋ 新增任务';
    tabs.forEach((tab,i)=>{
      const total=rows.filter(r=>r.sceneSide===i+1 && !r.pendingDelete).length;
      tab.textContent=names[i+1]+'任务 · '+total;
      tab.setAttribute('aria-pressed',String(i+1===side));
    });
    for(const row of rows){
      row.hidden=row.sceneSide!==side;
      if(!row.hidden)row.repaintMap?.();
    }
  }

  function refresh() {
    body.hidden=!active();
    count.textContent='本地仿真 · 蓝方 '+roster[1].length+' 台 · 红方 '+roster[2].length+' 台';
    const options={};
    for(const team of [1,2])options[team]=roster[team].map(u=>
      [u.car_id,u.car_id+' · '+kinds[u.platform_class],u.platform_class]);
    for(const row of taskRows())row.refreshScene?.(options[row.sceneSide],options[3-row.sceneSide]);
    showTeam(side);
  }

  tabs.forEach((tab,i)=>{tab.onclick=()=>showTeam(i+1);});
  enabled.onchange=()=>{
    refresh();
    onToggle(enabled.checked);
  };

  window.DualTeamEditor = {
    refresh,attach,syncUnits,team:()=>side,
    prepareTask(row,task) {
      if(!row.sceneActive)return task;
      const link=row.getScene();
      const p=task.params;
      if(['T-HLD','T-SEC'].includes(task.task_type)){
        for(const k of Object.keys(p))if(!['objective','duration_s','hold_duration_s','_workbench_task',
          'sensor_radius_mode','sensor_radius_m','sensor_radius_by_class_m'].includes(k))delete p[k];
        Object.assign(p,row.sceneMeasures());
      }
      for(const key of ['_slot_units','platform_mix','tracking_target','observation_target',
          'relay_target','start_units','air_unit'])delete p[key];
      if(row.replacementEnabled())p.platform_replacement=true;
      else delete p.platform_replacement;
      if(link.members.length)task.min_units=task.max_units=link.members.length;
      if(task.task_type==='T-ASL'){
        const opponent=this.locations(3-link.team_id).find(r=>r.id===link.targets[0]);
        if(!opponent)throw Error(task.task_id+' 请选择对方目标');
        task.target={point:opponent.point};
        p.scout={count:0};
        p.assessor={count:0};
        delete p.scout_unit;
        delete p.assessor_unit;
      }
      return task;
    },
    locations(team=2) {
      if(!active())return [];
      return roster[team].map(u=>({id:u.car_id,point:point(u)}))
        .filter(r=>r.point.every(Number.isFinite));
    },
    load(config, visible, callback = () => {}) {
      panel.hidden=!visible;
      const spec=visible?config.formation.meta?.dual_team:null;
      damageTargets=config?.task_types?.['T-ASL']?.scene_damage_targets;
      bindings=spec?.bindings||{};
      redOverrides=spec?spec.red_overrides:(config?.red_overrides||{});
      roster={1:[],2:spec?.red_units||(config?.red_units||[]).map(redUnit)};
      enabled.checked=Boolean(spec);
      onToggle=callback;
      side=1;
      if(visible)syncUnits(config.formation.formation.units);
      else {
        heading.textContent='任务配置';
        hint.hidden=false;
        add.textContent='＋ 新增任务';
      }
      onToggle(enabled.checked);
    },
    collect(units, configs) {
      if(!active())return {units,spec:null};
      const links=Object.create(null);
      for(const {row,task} of configs){
        const link=row.getScene();
        if(!link.members.length)throw Error(task.task_id+' 请在任务卡勾选'+names[link.team_id]+'执行平台');
        links[task.task_id]=link;
      }
      return {units,spec:{version:2,task_roster:true,bindings:links,
        red_units:roster[2],red_overrides:redOverrides}};
    }
  };
})();
