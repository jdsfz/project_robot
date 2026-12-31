"""Generate a local read-only Gazebo sync dashboard from one trial directory."""
# 시험 중 Gazebo 이동과 Pi 응답을 한눈에 비교하고, 중단 사유를 놓치지 않으려고 만든 연구자용 화면이다.
# 엔코더를 읽지 않아 실물 회전수는 "미측정"으로 둔다. 목표값이나 명령 적분값을 실측처럼 보이게 하지 않는다.
# 중단 사유는 로그 문구로 추정하므로 정확한 원인은 run.log에서 확인한다.
import argparse
import json
import math
import os
from pathlib import Path
import tempfile


def finite_int(text):
    value = int(text)
    # Browser numbers and math.isfinite both require a representable double.
    if not math.isfinite(value):
        raise ValueError('non-finite integer')
    return value


def records(path):
    if path.exists():
        with path.open(encoding="utf-8", errors="replace") as stream:
            for line in stream:
                try:
                    row = json.loads(line, parse_int=finite_int)
                    if isinstance(row, dict):
                        json.dumps(row, allow_nan=False)
                        yield row
                except (ValueError, RecursionError, OverflowError):
                    continue  # ROS launch messages or incomplete final write


def atomic(path, data):
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, encoding="utf-8",
                                     delete=False) as out:
        out.write(data)
    os.replace(out.name, path)


def publish(directory):
    directory.mkdir(parents=True, exist_ok=True)
    trace = directory / "trace.jsonl"
    rows = [r for r in records(trace) if "seq" in r and "phase" in r]
    advice = {r["model"]: r for r in records(directory / "advice.jsonl")
              if r.get("model") in ("api", "local")}
    path = [[r["x"], r["y"]] for r in rows
            if all(isinstance(r.get(k), (float, int)) and math.isfinite(r[k]) for k in ("x", "y"))]
    row = rows[-1].copy() if rows else {}
    speeds = []
    for sample in rows:
        v = sample.get('odom')
        if (isinstance(v, list) and len(v) >= 2 and
                all(isinstance(a, (int, float)) and math.isfinite(a) for a in v[:2])):
            speed = math.hypot(v[0], v[1])
            if math.isfinite(speed):
                speeds.append(speed)
    row['peak_speed'] = max(speeds, default=None)
    log = directory / 'run.log'
    if log.exists() and not row.get('fault'):
        errors = log.read_text(errors='replace')
        # The last motion response precedes driver shutdown and SSH exit.
        if row.get('done') and any(token in errors for token in
                                   ('Error:', 'Traceback (most recent call last)', '[ERROR]')):
            row['fault'] = '종료 확인 실패 · 실행 로그 확인'
        elif 'RuntimeError: HIL temperature' in errors:
            row['fault'] = 'Pi 온도 보호 작동'
        elif 'TimeoutError:' in errors:
            row['fault'] = '통신 기한 초과'
        elif 'Traceback (most recent call last)' in errors:
            row['fault'] = '시험 오류 · 실행 로그 확인'
    payload = dict(row=row, path=path, advice=advice,
                   updated=int(trace.stat().st_mtime * 1000) if rows else None)
    data = json.dumps(payload, allow_nan=False, separators=(",", ":")).replace("<", r"\u003c")
    atomic(directory / "data.js", "window.syncUpdate(" + data + ");\n")
    atomic(directory / "index.html", PAGE.replace("__DATA__", data))


PAGE = r"""<!doctype html>
<html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>주행 동기화 · Gazebo × Pi 5</title>
<style>
*{box-sizing:border-box}body{margin:auto;max-width:1260px;padding:26px;background:#0a111d;color:#edf5ff;font:15px/1.5 "Malgun Gothic",sans-serif;font-variant-numeric:tabular-nums}
header,.line{display:flex;justify-content:space-between;align-items:center;gap:10px;flex-wrap:wrap}
h1,h2,p{margin:0}h1{font-size:27px;letter-spacing:-1px}h2{font-size:17px;margin-bottom:12px}
small,footer,th,.label{font-size:13px;color:#a6bbd2}strong{font-size:28px;color:#62ead1}
b{color:#acd4ff}#status{background:#183349;color:#a7d9ff;padding:8px 15px;border-radius:24px;font-weight:bold}
main,.metrics,.pair{display:grid;grid-template-columns:1fr 1fr;gap:14px;margin:14px 0}
.metrics{grid-template-columns:repeat(4,1fr)}article{background:#111f31;border:1px solid #263a53;border-radius:14px;padding:17px;min-width:0}
table{width:100%;border-collapse:collapse;text-align:right;white-space:nowrap}
td,th{padding:10px 3px;border-bottom:1px solid #273d55}td:first-child,th:first-child{text-align:left}
td:last-child,.warn{color:#f4c374}canvas{width:100%;height:205px;display:block;background:#0a1726;border-radius:9px;margin:12px 0}
#details{padding:8px 0;overflow-wrap:anywhere}.pair{margin:0}.pair p{margin-top:6px;overflow-wrap:anywhere}
footer{margin:14px 0}.scroll{overflow-x:auto}#phase{color:#fff}
@media(max-width:880px){main,.pair{grid-template-columns:1fr}.metrics{grid-template-columns:1fr 1fr}body{padding:12px}strong{font-size:23px}}
</style>
<header><div><small>GAZEBO × PI 5　 /　 시험 전용 · 읽기 전용</small><h1>주행 동기화</h1></div><span id="status">입력 대기</span></header>
<div id="details"></div>
<div class="metrics">
<article><div class="label">주행 단계</div><strong id="phase"></strong></article>
<article><div class="label">Gazebo 누적 이동 거리</div><strong id="distance"></strong></article>
<article><div class="label">시작점과의 직선거리</div><strong id="disp"></strong></article>
<article><div class="label" id="rttLabel">Pi 왕복 시간</div><strong id="rtt"></strong></article>
</div>
<div class="metrics">
<article><div class="label">Gazebo 현재 속력</div><strong id="speed"></strong><div id="yawRate"></div></article>
<article><div class="label">Gazebo 최고 속력</div><strong id="peakSpeed"></strong><div id="driverSpeed"></div></article>
<article><div class="label">시작점 대비 ΔX</div><strong id="dx"></strong><div id="startX"></div></article>
<article><div class="label">시작점 대비 ΔY</div><strong id="dy"></strong><div id="startY"></div></article>
</div>
<article id="clockPanel" hidden style="margin-bottom:14px">
<div class="line"><h2>PC 시간 보정</h2><small id="clockBasis"></small></div>
<div class="line"><b id="rttCompare"></b><span id="elapsedCompare"></span></div>
</article>
<article id="detour" hidden><div class="line"><h2>Pi LLM · Gazebo 우회 판단</h2><small>가상 차체 전용</small></div>
<div class="line"><strong id="choice"></strong><b id="options"></b><span id="front"></span><span id="latency"></span></div></article>
<main><article><div class="line"><h2>Gazebo 이동 궤적</h2><small>odom · m　X → 전진　Y ↑ 좌측</small></div>
<canvas id="chart" aria-label="Gazebo 이동 궤적"></canvas>
<div class="line"><b id="pos"></b><small>○ 시작　<span style="color:#62ead1">● 현재</span></small></div>
<div id="delta" class="label"></div><p id="estimate"></p></article>
<article><h2>바퀴별 회전수 · Pi 계산값</h2><div class="scroll"><table><thead><tr><th>바퀴</th><th>목표 rad/s</th><th>누적 회</th><th>순회전 회</th><th>실측 회</th></tr></thead>
<tbody id="wheel"></tbody></table></div>
<p class="warn" style="margin-top:14px">실물 AMR 바퀴 회전수와 차체 이동 거리는 미측정입니다.</p>
<small>누적 회전수는 회전 방향과 관계없이 더하고, 순회전수는 방향 부호를 반영합니다.</small></article>
</main>
<article id="advicePanel"><div class="line"><h2>정지 상태 LLM 자문 검증</h2><small>별도 정지 시나리오 · CCTV 제외 · 주행 제어 없음</small></div>
<div class="pair"><div><b>외부 API</b><p id="api"></p></div><div><b>로컬 LLM</b><p id="local"></p></div></div></article>
<footer id="note"></footer>
<script>
const el=id=>document.getElementById(id),set=(id,v)=>el(id).textContent=v;
const fmt=(v,n=3,u='')=>Number.isFinite(v)?(Math.abs(v)<0.5*10**(-n)?0:v).toFixed(n)+u:'—';
const names={ready:'출발 대기',forward:'직진',stop:'일반 정지',left:'좌회전',stop_left:'회전 후 정지',right:'우회전',estop:'가상 비상정지',fault:'중단',
 approach:'장애물 접근',thinking:'우회 판단 중',strafe:'횡이동',turn_out:'통로 방향으로 선회',face_aisle:'방향 확인',cross:'통로까지 전진',brake:'선회 전 정지',turn_back:'원래 방향으로 선회',align:'경로 정렬',bypass:'우회 주행',finish:'주행 종료'};
const choices={left:'좌측 우회',right:'우측 우회',hold:'정지 유지',waiting:'응답 대기',error:'판단 오류','':'선택 전'};
let last,seqChangedAt=performance.now();
function chart(path){
 const c=el('chart'), ctx=c.getContext('2d'), w=c.clientWidth,h=c.clientHeight,d=window.devicePixelRatio||1;
 c.width=w*d;c.height=h*d;ctx.scale(d,d);ctx.font='12px sans-serif';ctx.fillStyle='#adc1d9';
 if(!path.length){ctx.fillText('좌표 수신 대기',18,32);return}
 let x0=Infinity,x1=-Infinity,y0=Infinity,y1=-Infinity;
 for(const [x,y] of path){x0=Math.min(x0,x);x1=Math.max(x1,x);y0=Math.min(y0,y);y1=Math.max(y1,y)}
 const cx=(w+30)/2, s=Math.min(Math.max(1,w-92)/Math.max(.01,x1-x0),(h-65)/Math.max(.01,y1-y0));
 const X=x=>cx+(x-(x0+x1)/2)*s,Y=y=>h/2-(y-(y0+y1)/2)*s;
 ctx.strokeStyle='#253d55';ctx.lineWidth=1;ctx.beginPath();
 const ticks=w<330?2:4;
 for(let i=0;i<=ticks;i++){let p=61+i*(w-92)/ticks;ctx.moveTo(p,10);ctx.lineTo(p,h-26);ctx.fillText(fmt((p-cx)/s+(x0+x1)/2),p-14,h-7)}
 for(let i=0;i<5;i++){let p=h/2+(i-2)*35;ctx.moveTo(48,p);ctx.lineTo(w-10,p);ctx.fillText(fmt((h/2-p)/s+(y0+y1)/2),5,p+4)}
 ctx.stroke();ctx.lineWidth=3;ctx.strokeStyle='#62ead1';ctx.beginPath();
 path.forEach(([x,y])=>ctx.lineTo(X(x),Y(y)));ctx.stroke();
 for(const [p,r,color] of [[path[0],8,'#eef6ff'],[path[path.length-1],5,'#62ead1']]){
 ctx.fillStyle=color;ctx.beginPath();ctx.arc(X(p[0]),Y(p[1]),r,0,2*Math.PI);ctx.fill()}
 const end=path[path.length-1];
 if(Number.isFinite(last.row.yaw)){
 ctx.save();ctx.translate(X(end[0]),Y(end[1]));ctx.rotate(-last.row.yaw);
 ctx.fillStyle='#ffcb70';ctx.beginPath();ctx.moveTo(16,0);ctx.lineTo(-7,-7);ctx.lineTo(-3,0);ctx.lineTo(-7,7);ctx.closePath();ctx.fill();ctx.restore()}

}
function status(){
 const r=last.row, stale=performance.now()-seqChangedAt>3000;
 set('status',r.fault?(r.fault==='종료 확인 실패 · 실행 로그 확인'?'종료 확인 실패':'시험 중단'):r.done?(r.a_mode==='lifted'?'실물 명령 시험 종료':r.a_mode==='mock'?'모의 시험 종료':'가상 시연 종료'):r.seq==null?'입력 대기':stale?'마지막 기록 · 갱신 없음':'데이터 수신 중');
}
window.syncUpdate=data=>{
 const r=data.row,p=data.path,a=p[0]||[],z=p[p.length-1]||[];
 if(!last || last.row.seq!==r.seq)seqChangedAt=performance.now();
 last=data;status();set('phase',names[r.phase]||r.phase||'대기');
 const raw=r.clock_basis==='CLOCK_MONOTONIC_RAW';
 el('clockPanel').hidden=!raw;
 set('rttLabel',raw?'Pi 왕복 시간 · RAW 보정 후':'Pi 왕복 시간');
 if(raw){
  set('clockBasis',r.clock_basis+' · 통신 기한 '+(r.lease_ms??250)+' ms');
  set('rttCompare','왕복 시간　보정 전 '+fmt(r.rtt_before_ms,3,' ms')+' → 보정 후 '+fmt(r.rtt_ms,3,' ms'));
  set('elapsedCompare','경과 시간　보정 전 '+fmt(r.elapsed_before_s,6,' s')+' → 보정 후 '+fmt(r.elapsed_raw_s,6,' s'));
 }
 const detour=r.detour;
 el('detour').hidden=!detour;
 if(detour){
  set('choice',(choices[detour.choice]||'선택 전')+(r.fault && detour.choice==='waiting'?' 중 중단':''));
  set('options','좌측 '+fmt(detour.options?.left,2,' m')+'　우측 '+fmt(detour.options?.right,2,' m'));
  set('front','전방 '+fmt(detour.front_m,2,' m'));
  set('latency','판단 시간 '+fmt(detour.latency_s,2,' s'));
 }
 const cm=x=>fmt(Math.abs(x)<.00005?0:x*100,2,' cm'),speed=v=>fmt(Math.hypot(v?.[0],v?.[1])*100,2,' cm/s');
 set('speed',speed(r.odom));set('peakSpeed',fmt(r.peak_speed==null?NaN:r.peak_speed*100,2,' cm/s'));
 set('driverSpeed','A 추정 '+speed(r.a_odom_velocity));
 set('yawRate','회전 '+fmt(r.odom?.[2]*180/Math.PI,1,' °/s'));
 set('dx',cm(z[0]-a[0]));set('dy',cm(z[1]-a[1]));
 set('startX',cm(a[0])+' → '+cm(z[0]));set('startY',cm(a[1])+' → '+cm(z[1]));
 set('distance',cm(r.distance));set('disp',cm(r.displacement));set('rtt',fmt(r.rtt_ms,1,' ms'));
 set('details',(r.a_mode==='lifted'?'실물 A 드라이버':r.a_mode==='mock'?'모의 A 드라이버':r.seq?'가상 차체':'시험 연결 대기')+'　응답 #'+(r.seq??'—')+'　경과 '+fmt(raw?r.elapsed_raw_s:r.t,2,' s')+'　Pi 온도 '+fmt(r.temp,1,' °C')+'　가상 배터리 '+fmt((r.battery??NaN)*100,3,' %')+'　정지 사유 코드 '+(r.reason??'—')+(r.fault?'　'+r.fault:''));
 set('pos','X '+fmt(r.x,4)+'　Y '+fmt(r.y,4)+'　차체 방향 '+fmt(r.yaw*180/Math.PI,1,'°'));
 set('delta','시작점 X '+fmt(a[0],4,' m')+'　Y '+fmt(a[1],4,' m'));
 const xy=r.a_estimated_xy;
 set('estimate',xy?'A 명령 적분 추정 · X '+fmt(xy[0],4)+'　Y '+fmt(xy[1],4)+'　원점 거리 '+fmt(Math.hypot(...xy),4,' m'):'A 드라이버 위치 추정 대기');
 chart(p);el('wheel').replaceChildren();
 ['좌측 앞','좌측 뒤','우측 앞','우측 뒤'].forEach((name,i)=>{
 const tr=el('wheel').insertRow();for(const v of [name,fmt(r.wheels?.[i]),fmt(r.turns?.[i],4),fmt(r.signed_turns?.[i],4),'미측정'])tr.insertCell().textContent=v});
 el('advicePanel').hidden=!Object.keys(data.advice).length;
 for(const model of ['api','local']){
 let m=data.advice[model];set(model,!m?'기록 없음':(m.passed?'검증 통과':m.accepted_model_response?'결과 확인 필요':'응답 미확인')+' · '+m.decision+' · '+fmt(m.elapsed_s,2,' s')+'　'+m.reason)}
 set('note','시뮬레이션 시각 '+fmt(r.sim,3,' s')+'　마지막 기록 '+(data.updated?new Date(data.updated).toLocaleString('ko-KR'):'—')+'　·　로컬 읽기 전용');
};
window.syncUpdate(__DATA__);
window.addEventListener('resize',()=>chart(last.path));
function refresh(){status();const tag=document.createElement('script');tag.src='data.js?t='+Date.now();tag.onload=tag.onerror=()=>{tag.remove();setTimeout(refresh,400)};document.head.appendChild(tag)}
setTimeout(refresh,400);
</script></html>"""


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    publish(parser.parse_args().directory)
