/* Local Docker publication controls; no planning calls while editing settings. */
(() => {
  const dialog = document.createElement('dialog');
  dialog.id = 'gazebo-publish-dialog';
  dialog.innerHTML = `<form id="gazebo-publish-form">
    <div class="dialog-heading"><h2>Gazebo 发布配置</h2><button type="button" class="icon-button" data-gz-close aria-label="关闭">×</button></div>
    <p>物理机工作台通过 Docker 启动容器内回放器，无需在物理机安装 ROS。配置独立保存，原始运动 JSON 保留。</p>
    <div class="form-grid">
      <label class="field">目标 Docker 容器<input name="container" list="gazebo-container-examples" required maxlength="128"></label>
      <datalist id="gazebo-container-examples"><option value="gazebo-platform-sim-container_00"><option value="gazebo-platform-sim-container_01"><option value="gazebo-platform-sim-container_02"></datalist>
      <label class="field">Gazebo 实例 / 世界<input name="instance" required maxlength="128"></label>
      <label class="field">速度话题模板<input name="topic_template" required maxlength="256"></label>
      <label class="field">时钟话题<input name="clock_topic" required maxlength="256"></label>
      <label class="field">位姿话题<input name="pose_topic" required maxlength="256"></label>
      <label class="field">位姿反馈 TCP 地址<input name="pose_host" required maxlength="253"></label>
      <label class="field">位姿反馈 TCP 端口<input name="pose_port" type="number" min="1" max="65535" required></label>
    </div>
    <label class="check"><input name="auto_publish" type="checkbox">后续运行完整结束后自动发布（启用后请保存）</label>
    <label class="check"><input name="capture_poses" type="checkbox">发布时自动采集本轮参与平台的位姿，回放退出后结束本次自动采集</label>
    <label class="check"><input id="gazebo-allow-pose" type="checkbox">本次手动发布允许从当前位姿开始</label>
    <div class="report-actions">
      <button class="button" type="submit">保存发布配置</button>
      <button class="button primary" type="button" id="gazebo-send">手动发布当前运行</button>
      <button class="button" type="button" id="gazebo-stop">停止发布</button>
      <button class="button" type="button" id="gazebo-capture-start">单独采集当前运行位姿</button>
      <button class="button" type="button" id="gazebo-capture-stop">停止位姿采集</button>
    </div>
    <p id="gazebo-publish-status" role="status"></p>
    <p id="gazebo-capture-status" role="status"></p>
    <div id="gazebo-capture-storage" hidden>
      <p id="gazebo-capture-directory"></p>
      <p>位姿：gazebo_poses.jsonl；状态：gazebo_pose_status.json；会话记录：gazebo_pose_sessions.jsonl</p>
      <p>时延记录：gazebo_command_timing.jsonl、gazebo_pose_timing.jsonl</p>
    </div>
    <div id="gazebo-capture-downloads" class="report-actions" hidden></div>
    <pre id="gazebo-publish-log" style="white-space:pre-wrap;overflow-wrap:anywhere;max-height:240px;overflow:auto"></pre>
  </form>`;
  document.body.append(dialog);
  const form = dialog.querySelector('form');
  const fields = ['container','instance','topic_template','clock_topic','pose_topic','auto_publish','capture_poses','pose_host','pose_port'];
  const booleans = ['auto_publish','capture_poses'];
  let dirty = false, runId = '', pending = false, initialized = false, requestError = '';
  const labels = {idle:'尚未发布',preparing:'复制指令并检查Gazebo',publishing:'正在发布',stopping:'正在停止并归零',stopped:'已停止',complete:'发布完成，已发送结束零速度',error:'发布失败'};
  const status = dialog.querySelector('#gazebo-publish-status');
  async function request(data) {
    const response = await fetch('/api/gazebo', data ? {method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)} : {});
    const result = await response.json();
    if (!response.ok) throw Error(result.error || '发布请求失败');
    return result;
  }
  function config() {
    return Object.fromEntries(fields.map(k => [k, booleans.includes(k) ? form.elements[k].checked : k==='pose_port' ? Number(form.elements[k].value) : form.elements[k].value.trim()]));
  }
  function paint(result) {
    if (!dirty || !initialized) {
      for (const key of fields) {
        if (booleans.includes(key)) form.elements[key].checked=result.config[key];
        else form.elements[key].value=result.config[key];
      }
      initialized=true;
    }
    const s=result.status, busy=['preparing','publishing','stopping'].includes(s.phase);
    const feedback=result.feedback||{phase:'idle',saved:0};
    const capturing=['connecting','connected','recording','reconnecting','stopping'].includes(feedback.phase);
    status.textContent=(labels[s.phase]||s.phase)+(s.run_id?' · '+s.run_id:'')+(s.target?' → '+s.target.container:'')+(Number.isFinite(s.transport_ms)?' · 命令下达所需时间 '+s.transport_ms.toFixed(2)+' ms':'')+(s.error?'：'+s.error:'')+(requestError?'；'+requestError:'');
    dialog.querySelector('#gazebo-publish-log').textContent=result.log||'';
    form.querySelector('[type=submit]').disabled=busy||capturing||pending;
    dialog.querySelector('#gazebo-send').disabled=busy||pending||!runId;
    dialog.querySelector('#gazebo-stop').disabled=!busy||pending;
    for (const key of fields) form.elements[key].disabled=busy||capturing;
    dialog.querySelector('#gazebo-capture-start').disabled=pending||capturing||!runId||(busy&&s.run_id!==runId);
    dialog.querySelector('#gazebo-capture-stop').disabled=pending||!capturing;
    const captureNames={idle:'尚未采集',connecting:'正在连接',connected:'已连接，等待位姿',recording:'正在记录位姿',reconnecting:'正在重连',stopping:'正在结束采集',stopped:'采集已停止',error:'采集失败'};
    dialog.querySelector('#gazebo-capture-status').textContent='位姿采集：'+(captureNames[feedback.phase]||feedback.phase)+(feedback.run_id?' · '+feedback.run_id:'')+' · 已保存 '+feedback.saved+' 条'+(Number.isFinite(feedback.last_upstream_ms)?' · 位姿获取时延 '+feedback.last_upstream_ms.toFixed(2)+' ms':'')+(feedback.filtered?' · 已过滤 '+feedback.filtered+' 条':'')+(feedback.invalid?' · 无效 '+feedback.invalid+' 条':'')+(feedback.error?'；'+feedback.error:'')+(feedback.timing_error?'；计时记录：'+feedback.timing_error:'');
    dialog.querySelector('#gazebo-capture-storage').hidden=!feedback.directory;
    dialog.querySelector('#gazebo-capture-directory').textContent=feedback.directory?'自动保存目录：'+feedback.directory:'';
    const downloads=dialog.querySelector('#gazebo-capture-downloads');
    downloads.replaceChildren();
    downloads.hidden=!feedback.capture_id;
    if(feedback.capture_id){
      for(const [name,label] of [['gazebo_poses.jsonl','下载位姿记录'],['gazebo_pose_status.json','下载采集状态'],['gazebo_pose_sessions.jsonl','下载采集批次']]){
        const link=document.createElement('a');link.className='button';link.download='';link.href='/artifacts/'+encodeURIComponent(feedback.run_id)+'/'+name;link.textContent=label;downloads.append(link);
      }
    }
  }
  async function refresh() {
    if (!dialog.open || pending) return;
    try { paint(await request()); } catch (e) { status.textContent=e.message; }
  }
  async function action(fn) {
    if(pending)return;
    requestError='';
    pending=true;
    try { await fn(); } catch(e) { requestError=e.message; status.textContent=e.message; }
    finally { pending=false; await refresh(); }
  }
  async function save() {
    const result=await request({action:'config',config:config()}); dirty=false; paint(result);
  }
  form.addEventListener('input',e=>{if(fields.includes(e.target.name))dirty=true;});
  form.addEventListener('submit',e=>{e.preventDefault();action(save);});
  dialog.querySelector('[data-gz-close]').onclick=()=>dialog.close();
  dialog.querySelector('#gazebo-send').onclick=()=>action(async()=>{
    if(dirty)await save();
    paint(await request({action:'publish',run_id:runId,allow_pose_mismatch:dialog.querySelector('#gazebo-allow-pose').checked}));
  });
  dialog.querySelector('#gazebo-stop').onclick=()=>action(async()=>paint(await request({action:'stop'})));
  dialog.querySelector('#gazebo-capture-start').onclick=()=>action(async()=>{
    if(dirty)await save();
    paint(await request({action:'capture_start',run_id:runId}));
  });
  dialog.querySelector('#gazebo-capture-stop').onclick=()=>action(async()=>paint(await request({action:'capture_stop'})));
  document.addEventListener('click',e=>{
    const button=e.target.closest('[data-gazebo-open]');
    if(!button)return;
    runId=button.dataset.gazeboRun||document.getElementById('run-select')?.value||'';
    dialog.querySelector('#gazebo-allow-pose').checked=false;
    dialog.querySelector('#gazebo-send').disabled=true;
    dialog.showModal();refresh();
  });
  const top=document.querySelector('.run-right')||document.querySelector('.top-actions');
  if(top){const button=document.createElement('button');button.className='button';button.type='button';button.dataset.gazeboOpen='';button.textContent='Gazebo 发布';top.prepend(button);}
  setInterval(refresh,1500);
})();
