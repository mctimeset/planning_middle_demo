// The workbench remains a 2D view; Three.js loads only on the map page.
const button=document.createElement('button');
button.id='open-map3d';button.className='button small';button.textContent='三维展示 ↗';
button.onclick=()=>{
  const snapshot=window.Workbench3DSource?.snapshot(),query=new URLSearchParams();
  if(snapshot?.run){query.set('run',snapshot.run.id);query.set('t',String(snapshot.time||0));if(snapshot.run.live)query.set('live','1');}
  location.assign('/map3d'+(query.size?'?'+query:''));
};
document.querySelector('.map-toolbar .view-controls')?.append(button);
