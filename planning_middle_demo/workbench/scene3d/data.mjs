// Adapt frozen run inputs; never infer a platform's flight type from its appearance.
export function taskStates(run,time) {
  const jobs=Object.fromEntries((run.replay?.jobs||run.report?.jobs||[]).map(j=>[j.job_id,{status:'pending'}]));
  for(const event of run.trace||[]) {
    if(event.sim_s>time)continue;
    const job=jobs[event.job_id];if(!job)continue;
    if(['dispatch','job_dispatched','recording_start'].includes(event.kind))job.status='running';
    if(event.kind==='job_succeeded')job.status='succeeded';
    if(event.kind==='job_failed')job.status='failed';
    if(event.kind==='job_requeued')job.status=['failed','subtask_restart','timeout','cancelled'].includes(event.cause)?'reassigning':'pending';
    if(event.kind==='job_reassignment_pending')job.status='reassigning';
  }
  if(run.live)for(const job of run.report?.jobs||[])jobs[job.job_id]={status:job.status==='assigned'?'running':job.status};
  return jobs;
}

export function polygonOf(value) {
  const points=value?.polygon||value;
  return Array.isArray(points)&&points.length>=3&&points.every(p=>Array.isArray(p)&&p.length>=2&&p.slice(0,2).every(Number.isFinite))?points:null;
}

export function taskRegions(job) {
  const target=job._target||{}, behavior=job._behavior||{};
  const seen=new Set(), regions=[];
  for(const raw of [job.area,target.area,target.patrol_area,target.objective_area,target.defense_area,target.sector,behavior.area,behavior.defense_area]) {
    const polygon=polygonOf(raw);if(!polygon)continue;
    const key=JSON.stringify(polygon);if(seen.has(key))continue;
    seen.add(key);regions.push(polygon);
  }
  return regions;
}

export function modelDimensions(run,worker,fallback) {
  if(worker.team_id===2)return worker.envelope_m || fallback;
  if(worker.no===null||worker.no===undefined)return fallback;
  const platform=(run.scenario?.platforms||[]).find(p=>p.robot_no===worker.no);
  const envelope=platform?._motion?.envelope;
  const size=envelope&&['length_m','width_m','height_m'].map(key=>envelope[key]);
  return size?.every(v=>Number.isFinite(v)&&v>0)?size:fallback;
}

export function groundDisplayOffset(altitude,modelBottom,clearance=.04) {
  return Math.max(0,clearance-altitude-modelBottom);
}
