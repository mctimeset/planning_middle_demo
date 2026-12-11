"""Standalone, offline replay of measured A/B/integrated positions."""
import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/'.work/integration_20261211'
parser = argparse.ArgumentParser()
parser.add_argument('--integrated-fixtures', type=Path)
parser.add_argument('--out', type=Path)
args = parser.parse_args()
data = {}
for label in ('A','B','integrated'):
    directory = args.integrated_fixtures if label == 'integrated' and args.integrated_fixtures else OUT/'fixtures'/label
    fixed = json.loads((directory/'fixed_wing_tracks.json').read_text(encoding='utf-8'))
    cases = dict(fixed=[dict(t=index+1,agents={pid:points[index] for pid,points in fixed.items()})
                        for index in range(min(map(len,fixed.values())))])
    for key,name in (('quad','quad_tracks.json'),('containment','containment_tracks.json'),
                     ('waves','waves_tracks.json')):
        cases[key] = json.loads((directory/name).read_text(encoding='utf-8'))
    data[label] = cases
payload=json.dumps(data,ensure_ascii=False,separators=(',',':')).replace('<','\\u003c')
html='''<!doctype html><html lang="zh"><meta charset="utf-8">
<title>A / B / 集成版 · 实测轨迹回放</title>
<style>
*{box-sizing:border-box}body{margin:24px;background:#101827;color:#e3ebf8;font:15px system-ui}
h1{font-size:23px}p{color:#b5c3d9;max-width:1100px;line-height:1.6}
.controls{display:flex;gap:14px;align-items:center;flex-wrap:wrap;margin:20px 0}
button,select{padding:9px;background:#23324a;color:inherit;border:1px solid #607493;border-radius:6px}
input{flex:1;min-width:200px}.panels{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:12px}
canvas{width:100%;background:#18243a;border:1px solid #354762}label{display:block;margin-bottom:8px}
.legend{font-size:12px;color:#b5c3d9;line-height:1.8}@media(max-width:850px){.panels{grid-template-columns:1fr}}
</style><h1>A / B / 集成版 · 实测轨迹回放</h1>
<p>数据来自相同场景、随机种子和运行条件下的真实控制循环采样。面板使用相同坐标比例；细线为完整实测轨迹，亮线为当前时刻之前的运动。配置圆与实测位置分别显示。此页不代替完整工作台验收。</p>
<div class="controls"><select id="case"><option value="fixed">固定翼邻近驻点 · 150 秒</option>
<option value="quad">双四旋翼共用目标 · 120 秒</option><option value="containment">封控外围巡视 · 150 秒</option>
<option value="waves">五区域真实运动与平台复用</option></select><button id="play">播放</button>
<select id="rate"><option>1</option><option selected>10</option><option>30</option></select><span>倍速</span>
<input id="time" type="range" min="0" step="0.1" value="0"><output id="stamp"></output></div>
<div class="panels">'''
for label,title in (('A','A · 战术路径'),('B','B · 平台运动'),('integrated','集成版')):
    html+=f'<div><label>{title}</label><canvas data-label="{label}" width="640" height="580"></canvas><div class="legend" id="legend-{label}"></div></div>'
html+='''</div><p id="note"></p><script>const data=PAYLOAD;
const picker=document.querySelector('#case'),slider=document.querySelector('#time'),stamp=document.querySelector('#stamp');
const colors=['#55c8ff','#ffb454','#b794ff','#65e0af','#ff81ab','#fae56e','#a9d1e8'];let playing=false,last=0,bounds;
function reset(){playing=false;document.querySelector('#play').textContent='播放';slider.value=0;
 let rows=Object.values(data).flatMap(x=>x[picker.value]),points=rows.flatMap(r=>Object.values(r.agents));
 let xs=points.map(p=>p[0]),ys=points.map(p=>p[1]);
 if(picker.value==='containment'){xs.push(-95,95);ys.push(-95,95)}
 const cx=(Math.min(...xs)+Math.max(...xs))/2,cy=(Math.min(...ys)+Math.max(...ys))/2;
 let span=Math.max(Math.max(...xs)-Math.min(...xs),Math.max(...ys)-Math.min(...ys),10)*1.15;
 bounds=[cx-span/2,cy-span/2,span];slider.max=Math.max(...rows.map(r=>r.t));
 document.querySelector('#note').textContent=({fixed:'检查稳定盘旋是否交叉；二维交叉还需结合高度层判断。',quad:'水平最低间隔要求为 12 米；A 的共用目标发生重叠，B 和集成版使用独立悬停槽位。',containment:'灰色圆：核心包络 63.64 米；虚线圆：A / 集成版外围配置 83.64 米。中心出发的入场阶段单独观察。',waves:'前三区任务完成后，观察原平台驶向后两区。波次元数据与实际编队执行应分开判定。'})[picker.value];draw()}
function draw(){const t=Number(slider.value);stamp.value=t.toFixed(1)+' s';
 for(const canvas of document.querySelectorAll('canvas')){const label=canvas.dataset.label,rows=data[label][picker.value],ctx=canvas.getContext('2d');
 const scale=500/bounds[2],xy=p=>[70+(p[0]-bounds[0])*scale,540-(p[1]-bounds[1])*scale];
 ctx.clearRect(0,0,640,580);ctx.strokeStyle='#31425a';ctx.lineWidth=1;
 for(let k=0;k<=10;k++){ctx.beginPath();ctx.moveTo(70+k*50,40);ctx.lineTo(70+k*50,540);ctx.stroke();ctx.beginPath();ctx.moveTo(70,40+k*50);ctx.lineTo(570,40+k*50);ctx.stroke()}
 ctx.fillStyle='#9eb0ca';ctx.font='12px system-ui';ctx.fillText('X / Y (m) · span '+bounds[2].toFixed(1)+' m',70,565);
 if(picker.value==='containment'){let p=xy([0,0]);for(const r of [63.6396,83.6396]){ctx.beginPath();ctx.setLineDash(r>70?[7,5]:[]);ctx.arc(...p,r*scale,0,Math.PI*2);ctx.strokeStyle='#b6bdc8';ctx.stroke()}ctx.setLineDash([])}
 const pids=[...new Set(rows.flatMap(r=>Object.keys(r.agents)))].sort();let legend=[];
 pids.forEach((pid,i)=>{const color=colors[i%colors.length],track=rows.filter(r=>r.agents[pid]);
 const line=arr=>{ctx.beginPath();arr.forEach((r,k)=>{let p=xy(r.agents[pid]);k?ctx.lineTo(...p):ctx.moveTo(...p)});ctx.stroke()};
 ctx.strokeStyle=color;ctx.globalAlpha=.18;ctx.lineWidth=1;line(track);ctx.globalAlpha=1;ctx.lineWidth=2;
 const past=track.filter(r=>r.t<=t);line(past);const row=past.at(-1)||track[0];if(!row)return;
 const point=row.agents[pid],p=xy(point);ctx.beginPath();ctx.arc(...p,4.5,0,Math.PI*2);ctx.fillStyle=color;ctx.fill();ctx.fillText(pid,p[0]+7,p[1]-6);
 legend.push(pid+': ('+point[0].toFixed(1)+', '+point[1].toFixed(1)+') m');});
 document.querySelector('#legend-'+label).textContent=legend.join(' · ');}}
picker.onchange=reset;slider.oninput=draw;document.querySelector('#play').onclick=()=>{playing=!playing;document.querySelector('#play').textContent=playing?'暂停':'播放'};
function tick(now){if(playing){slider.value=Math.min(Number(slider.max),Number(slider.value)+(now-last)/1000*Number(document.querySelector('#rate').value));draw();if(Number(slider.value)>=Number(slider.max)){playing=false;document.querySelector('#play').textContent='播放'}}last=now;requestAnimationFrame(tick)}
reset();requestAnimationFrame(tick);</script></html>'''.replace('PAYLOAD',payload)
target=args.out or OUT/'focused-replay.html'
target.write_text(html,encoding='utf-8')
print(target)
