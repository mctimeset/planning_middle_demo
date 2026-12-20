(() => {
  const dialog=document.createElement('dialog');
  dialog.id='ue5-publish-dialog';
  dialog.innerHTML=`<form>
    <div class="dialog-heading">
      <h2>UE5 运动发布</h2>
      <button class="icon-button" type="button" data-close aria-label="关闭">×</button>
    </div>
    <div class="form-grid">
      <label class="field">UE5 IPv4 地址<input name="host" required></label>
      <label class="field">UE5 UDP 接收端口<input name="port" type="number" min="1" max="65535" required></label>
      <label class="field">本地状态接收端口<input name="local_port" type="number" min="1" max="65535" required></label>
      <label class="field">客户端标识<input name="client_id" maxlength="128" required></label>
    </div>
    <label class="field">默认 CarID 映射（平台配置优先，{} 沿用项目编号）<textarea name="platform_ids" rows="2" placeholder='{}'></textarea></label>
    <div class="ue5-publish-options">
      <label class="check"><input name="auto_publish" type="checkbox"><span>运行完成后自动发布</span></label>
      <label class="check"><input name="allow_pose_mismatch" type="checkbox"><span>本次手动发布允许从当前位姿开始</span></label>
    </div>
    <div class="report-actions">
      <button class="button" type="submit">保存配置</button>
      <button class="button primary" type="button" data-send>发布当前运行</button>
      <button class="button" type="button" data-stop>停止发布</button>
    </div>
    <p class="ue5-publish-status" data-status role="status" aria-live="polite"></p>
  </form>`;
  document.body.append(dialog);
  const form=dialog.querySelector('form'), status=dialog.querySelector('[data-status]');
  let dirty=false;
  async function request(data){const r=await fetch('/api/ue5',data?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)}:{});const value=await r.json();if(!r.ok)throw Error(value.error||'请求失败');return value;}
  function paint(v){if(!dirty){form.elements.host.value=v.config.host;form.elements.port.value=v.config.port;form.elements.local_port.value=v.config.local_port;form.elements.client_id.value=v.config.client_id;form.elements.platform_ids.value=JSON.stringify(v.config.platform_ids||{});form.elements.auto_publish.checked=v.config.auto_publish;}status.textContent='状态：'+({idle:'尚未发布',connecting:'正在准备UDP',waiting_feedback:'等待平台反馈',publishing:'正在发布',complete:'发布完成',stopped:'已停止',error:'发布失败'}[v.status.phase]||v.status.phase)+(v.status.run_id?' · '+v.status.run_id:'')+(v.status.error?' · '+v.status.error:'');}
  async function action(fn){try{paint(await fn());}catch(e){status.textContent=e.message;}}
  form.addEventListener('input',e=>{if(e.target.name!=='allow_pose_mismatch')dirty=true;});
  form.addEventListener('submit',e=>{e.preventDefault();action(async()=>{const v=await request({action:'config',config:{host:form.elements.host.value,port:Number(form.elements.port.value),local_port:Number(form.elements.local_port.value),client_id:form.elements.client_id.value.trim(),platform_ids:JSON.parse(form.elements.platform_ids.value||'{}'),auto_publish:form.elements.auto_publish.checked}});dirty=false;return v;});});
  dialog.querySelector('[data-send]').onclick=()=>action(()=>{const run=document.getElementById('run-select')?.value;if(!run)throw Error('请先选择运行');if(dirty)throw Error('请先保存发布配置');return request({action:'publish',run_id:run,allow_pose_mismatch:form.elements.allow_pose_mismatch.checked});});
  dialog.querySelector('[data-stop]').onclick=()=>action(()=>request({action:'stop'}));
  dialog.querySelector('[data-close]').onclick=()=>dialog.close();
  const top=document.querySelector('.run-right')||document.querySelector('.top-actions');
  if(top){const button=document.createElement('button');button.className='button';button.type='button';button.textContent='UE5 发布';button.onclick=()=>{dirty=false;form.elements.allow_pose_mismatch.checked=false;dialog.showModal();action(()=>request());};top.prepend(button);}
  setInterval(()=>{if(dialog.open)action(()=>request());},1500);
})();
