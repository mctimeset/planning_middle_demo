/* Display identities only. Never rename saved unit IDs or task bindings. */
(() => {
  const names = {UGV: '履带无人车', TANK: '主战坦克', PLANE: '固定翼', QUAV: '四旋翼'};
  let records = new Map(), defaultTeam = 1;
  function register(units, team=1) {
    records=new Map();defaultTeam=Number(team)||1;
    for(const unit of units||[]){
      const n=unit.robot_id??unit.robot_no??unit.no;
      const keys = [unit.unit_id, unit.pid, unit.platform_id];
      if (unit.team_id === 2 && unit.car_id != null) keys.push(unit.car_id);
      else keys.push('rover_'+String(n).padStart(2,'0'),'robot_'+String(n).padStart(3,'0'),String(n));
      for (const key of keys) if (key != null) records.set(String(key), unit);
    }
  }
  function registerRun(run) {
    const root=run.scenario?._meta?.interop?.formation?.formation||{};
    const units=root.units||[];
    const byNumber=new Map(units.map(u=>[Number(u.robot_id),u]));
    register([...(run.replay?.workers||[]).map(w=>w.team_id===2?w:({...byNumber.get(Number(w.no)),...w})),...units],root.team_id||1);
  }
  function label(unit) {
    if (!unit) return '未分配';
    const raw = typeof unit === 'string' ? unit : unit.unit_id || unit.pid || unit.platform_id || '';
    const match = String(raw).match(/(?:rover_|robot_)(\d+)$/);
    const value = typeof unit === 'object' ? unit.robot_id ?? unit.robot_no ?? unit.no ?? match?.[1] : match?.[1];
    const number = value == null || value === '' ? NaN : Number(value);
    const saved=records.get(String(raw))||records.get(String(number))||{};
    const data=typeof unit==='object'?{...saved,...unit}:saved;
    const serial=Number.isInteger(number)?number:Number(data.robot_id??data.robot_no??data.no);
    const kind=data.platform_class||data.kind||'';
    const id=data.car_id??((Number(data.team_id)||defaultTeam)*100+serial);
    return Number.isInteger(serial)&&serial>0&&serial<=99
      ? (kind?kind+'-':'')+String(id) : String(raw || '未记录编号');
  }
  function role(value) {
    const [kind, suffix] = String(value || '').split(':');
    const title = {search:'侦察搜索', patrol:'巡逻', boundary:'边界控制', gate:'门哨',
      intercept:'机动拦截', reserve:'预备队', post:'坚守阵位', support:'支援',
      relay:'中继', air:'空中观察', scout:'前出侦察', assault:'突击', assessor:'效果评估'}[kind] || value || '任务席位';
    return title + (suffix && !['standby', 'watch'].includes(suffix) ? ' ' + suffix : '');
  }
  window.WorkbenchPlatforms = {label, role, names, register, registerRun};
})();
