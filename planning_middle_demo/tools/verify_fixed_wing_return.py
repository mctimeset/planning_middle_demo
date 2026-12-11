"""Export asserted 0.1 s flight traces for the fixed-wing return regressions."""
import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tests.test_return_traffic_yield import ReturnTrafficYieldTests


def export(out):
    out.mkdir(parents=True, exist_ok=False)
    results = {}
    for name, method in (
        ('recovery_orbit', 'test_blocked_fixed_wing_return_loiters_until_detour_exists'),
        ('return_encounter', 'test_task_fixed_wing_yields_to_returning_peer_without_task_failure'),
    ):
        case = ReturnTrafficYieldTests(method)
        getattr(case, method)()  # Export only after all physical assertions pass.
        samples = case.motion_samples
        speeds = [math.dist(s['before'][:2], s['after'][:2]) / s['dt']
                  for s in samples]
        rates = [abs(math.atan2(math.sin(s['after'][3] - s['before'][3]),
                                math.cos(s['after'][3] - s['before'][3]))) / s['dt']
                 for s in samples]
        result = dict(
            test=method, passed=True, samples=samples,
            context=case.motion_context,
            summary=dict(ticks=len(samples), min_speed_mps=min(speeds),
                         max_speed_mps=max(speeds), max_yaw_rate_rad_s=max(rates),
                         stationary_ticks=sum(v < 1e-6 for v in speeds)),
        )
        if name == 'recovery_orbit':
            result['scope'] = ('3<t<6 的人工阻塞窗口拒绝一切移动，用于检验恢复状态；'
                               '窗口内的强制停等不代表固定翼可悬停。t=6 后每拍均须持续前飞，'
                               '最终回到原认证圆心与半径完成回收。')
            result['summary']['min_speed_after_window_mps'] = min(
                v for s, v in zip(samples, speeds) if s['t'] >= 6)
        else:
            result['scope'] = '同高度活动任务机与返航邻机的实际运动扫掠检查，未替换恢复算法。'
            result['summary']['min_swept_spacing_m'] = min(s['spacing_m'] for s in samples)
        results[name] = result
    (out / 'motion_evidence.json').write_text(
        json.dumps(results, ensure_ascii=False, indent=2), encoding='utf-8')
    template = """<!doctype html><meta charset="utf-8"><title>固定翼返航轨迹验收</title>
<style>body{font:16px system-ui;max-width:1100px;margin:24px auto;background:#f3f6fa;color:#172333}
svg{width:100%;height:540px;background:white;border:1px solid #bcc7d5}input{width:65%}pre{white-space:pre-wrap}</style>
<h1>固定翼返航轨迹验收</h1><select id="scene"><option value="recovery_orbit">回收盘旋恢复</option>
<option value="return_encounter">活动任务机与返航机接近避让</option></select>
<p><button id="play">播放 / 暂停</button> <input id="time" type="range" min="0" step="1" value="0"> <span id="stamp"></span></p>
<svg id="map" xmlns="http://www.w3.org/2000/svg"></svg><p>蓝色：任务机；橙色：返航邻机。圆圈按实体水平包络绘制。</p>
<pre id="summary"></pre><p id="scope"></p>
<script>const data=__DATA__;let playing=false;const scene=document.getElementById('scene'),slider=document.getElementById('time'),
map=document.getElementById('map'),ns='http://www.w3.org/2000/svg';
function el(tag,attrs){let e=document.createElementNS(ns,tag);for(const [k,v] of Object.entries(attrs))e.setAttribute(k,v);map.appendChild(e);return e}
function render(){const d=data[scene.value],rows=d.samples;slider.max=rows.length-1;let i=Math.min(+slider.value,rows.length-1);const s=rows[i];
let points=rows.flatMap(r=>[r.after,...(r.peer_after?[r.peer_after]:[])]),xs=points.map(p=>p[0]),ys=points.map(p=>-p[1]);
const state=d.context.state;if(state){xs.push(state.landing_center[0]-state.landing_radius,state.landing_center[0]+state.landing_radius);ys.push(-state.landing_center[1]-state.landing_radius,-state.landing_center[1]+state.landing_radius)}
let x=Math.min(...xs)-60,y=Math.min(...ys)-60,w=Math.max(...xs)-x+60,h=Math.max(...ys)-y+60;
map.setAttribute('viewBox',`${x} ${y} ${w} ${h}`);map.replaceChildren();
if(state){el('circle',{cx:state.landing_center[0],cy:-state.landing_center[1],r:state.landing_radius,fill:'none',stroke:'#8ba094','stroke-dasharray':'8 8','stroke-width':2})}
for(const [field,color] of [['after','#2563eb'],['peer_after','#d97706']]){const poses=rows.slice(0,i+1).map(r=>r[field]).filter(Boolean);if(!poses.length)continue;
el('polyline',{points:poses.map(p=>`${p[0]},${-p[1]}`).join(' '),fill:'none',stroke:color,'stroke-width':3});let p=poses.at(-1);
el('circle',{cx:p[0],cy:-p[1],r:17.706011825546963,fill:color,'fill-opacity':.15,stroke:color,'stroke-width':2});el('circle',{cx:p[0],cy:-p[1],r:4,fill:color})}
document.getElementById('stamp').textContent=(s.t+s.dt).toFixed(1)+' s';document.getElementById('summary').textContent=JSON.stringify(d.summary,null,2);
document.getElementById('scope').textContent=d.scope}
slider.oninput=render;scene.onchange=()=>{slider.value=0;render()};document.getElementById('play').onclick=()=>playing=!playing;
setInterval(()=>{if(playing){slider.value=(+slider.value+1)%(+slider.max+1);render()}},50);render();</script>"""
    (out / 'replay.html').write_text(template.replace(
        '__DATA__', json.dumps(results, ensure_ascii=False)), encoding='utf-8')
    print(json.dumps({name: row['summary'] for name, row in results.items()}, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True)
    export(Path(parser.parse_args().out).resolve())
