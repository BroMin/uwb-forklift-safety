#!/usr/bin/env python3
"""
web.py — 실시간 좌표·CIR·태그 가속도 웹 뷰어

realtime.py가 저장하는 측위 CSV와 같은 실행의 센서 로그를 읽는다.
앵커 배치와 기준 앵커는 run.config에서 읽는다.

사용법
    터미널 1:  python3 host/realtime.py --cir
    터미널 2:  python3 host/web.py
    브라우저:  http://<라즈베리파이>:8000

    python3 host/web.py --csv ~/uwb_logs/fix_xxx.csv
    python3 host/web.py --port 9000 --true 1.0,0
"""

import argparse
import glob
import json
import math
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

if __package__:
    from .common.config import load_run_config
    from .common.sensors import valid_cir_payload
else:
    from common.config import load_run_config
    from common.sensors import valid_cir_payload

# CSV 추적과 표시 상태

CIR_ROLES = ('RX1', 'RX2', 'RX3', 'RX4')
SENSOR_SCAN_BLOCK = 65536
IMU_WINDOW_S = 5
IMU_MAX_POINTS = 160

LIMIT_M = 30.0                  # 화면에 사용할 좌표의 축별 한계 [m]

STATE = {
    'pts': deque(maxlen=1200),      # (t, x, y, d1, rsl)
    'file': '',
    'csv_path': None,
    'cir': {},
    'imu': deque(maxlen=IMU_MAX_POINTS),
    'rows': 0,
    'true': None,
    'bad': 0,
    'span': None,
    'trail': 400,
    'lock': threading.Lock(),
}


def newest_csv():
    """수정 시각이 가장 최근인 측위 CSV를 찾는다."""
    g = sorted(glob.glob(os.path.expanduser('~/uwb_logs/fix_*.csv')),
               key=os.path.getmtime)
    return g[-1] if g else None


def tail(path, stop):
    """좌표 행을 이어서 읽고 파일 끝에 도달하면 새 로그를 확인한다."""
    cur = path
    f = None
    hdr = None
    try:
        while not stop.is_set():
            if f is None:
                if not cur or not os.path.exists(cur):
                    stop.wait(0.5)
                    cur = cur or newest_csv()
                    continue
                f = open(cur, errors='ignore')
                header = f.readline()
                if not header.endswith('\n'):
                    f.close()
                    f = None
                    stop.wait(0.15)
                    continue
                hdr = header.strip().split(',')
                with STATE['lock']:
                    STATE['file'] = os.path.basename(cur)
                    STATE['csv_path'] = Path(cur)
                    STATE['cir'].clear()
                    STATE['imu'].clear()
                    STATE['pts'].clear()
                    STATE['rows'] = 0

            line = f.readline()
            if not line:
                # 더 최신 CSV 가 생겼으면 전환
                nw = newest_csv()
                if nw and nw != cur:
                    f.close()
                    f = None
                    cur = nw
                    continue
                stop.wait(0.15)
                continue

            p = line.strip().split(',')
            if len(p) < len(hdr):
                continue
            d = dict(zip(hdr, p))
            try:
                t = float(d['wall'])
                x = float(d['x'])
                y = float(d['y'])
                d1 = float(d.get('d1', 'nan'))
                rs = [float(v) for k, v in d.items() if k.startswith('rsl_')]
            except (ValueError, KeyError):
                continue
            # 좌표가 터무니없이 튄 행은 버린다. 남기면 자동 축이 망가진다.
            if not (abs(x) < LIMIT_M and abs(y) < LIMIT_M):
                with STATE['lock']:
                    STATE['bad'] = STATE.get('bad', 0) + 1
                continue
            with STATE['lock']:
                STATE['pts'].append((t, x, y, d1, min(rs) if rs else 0.0))
                STATE['rows'] += 1
    finally:
        if f is not None:
            f.close()


def matching_sensor_log(csv_path):
    """현재 좌표 파일과 실행 시각이 같은 센서 로그만 표시한다."""
    if csv_path is not None and csv_path.name.startswith('fix_'):
        return csv_path.with_name(f'sensor_{csv_path.stem[4:]}.jsonl')
    return None


def sensor_log_record(line):
    try:
        row = json.loads(line)
    except (ValueError, UnicodeError):
        return None
    if not isinstance(row, dict) or row.get('kind') not in ('cir', 'imu'):
        return None

    kind, anchor = row['kind'], row.get('anchor')
    stamp, seq = row.get('wall_s'), row.get('blink_seq')
    if (anchor not in CIR_ROLES or type(stamp) not in (int, float) or not math.isfinite(stamp)
            or type(seq) is not int or not 0 <= seq < 256):
        return None
    record = {'wall_s': stamp, 'blink_seq': seq}
    if kind == 'cir':
        ts = row.get('rx_ts40')
        payload = row.get('iq48_base64')
        if type(ts) is not int or not 0 <= ts < 1 << 40 or not valid_cir_payload(row.get('samples'), payload):
            return None
        record.update(rx_ts40=ts, iq48_base64=payload)
    else:
        axes = row.get('xyz_mg')
        if (not isinstance(axes, list) or len(axes) != 3
                or any(type(axis) is not int or not -32768 <= axis <= 32767 for axis in axes)):
            return None
        record['xyz_mg'] = axes
    return kind, anchor, record


def seed_sensor_log(stream):
    """뒤에서 읽어 최신 CIR과 최근 가속도를 모으고 미완성 행 앞에 커서를 둔다."""
    end = position = stream.seek(0, os.SEEK_END)
    complete_end = 0
    found_boundary = False
    remainder = b''
    cir, imu = {}, []
    imu_start = None
    imu_window_complete = False

    while position and (len(cir) < len(CIR_ROLES) or not imu_window_complete):
        start = max(0, position - SENSOR_SCAN_BLOCK)
        stream.seek(start)
        chunk = stream.read(position - start) + remainder
        remainder, *lines = chunk.split(b'\n')
        if lines and not found_boundary:
            complete_end = end - len(lines.pop())
            found_boundary = True
        if start == 0 and found_boundary:
            lines.insert(0, remainder)
        for line in reversed(lines):
            if (record := sensor_log_record(line)) is None:
                continue
            kind, anchor, value = record
            stamp = value['wall_s']
            if imu_start is None:
                imu_start = stamp - IMU_WINDOW_S
            if stamp < imu_start:
                imu_window_complete = True
            if kind == 'cir':
                cir.setdefault(anchor, value)
            elif not imu_window_complete and len(imu) < IMU_MAX_POINTS:
                imu.append(value)
            if len(cir) == len(CIR_ROLES) and imu_window_complete:
                break
        position = start

    stream.seek(complete_end)
    imu.reverse()
    return cir, imu


def read_sensor_updates(stream):
    """완료된 센서 행만 읽고 마지막 미완성 행은 다음 갱신까지 기다린다."""
    cir = {}
    imu = deque(maxlen=IMU_MAX_POINTS)
    while True:
        position = stream.tell()
        line = stream.readline()
        if not line.endswith(b'\n'):
            stream.seek(position)
            return cir, imu
        if (record := sensor_log_record(line)) is not None:
            kind, anchor, value = record
            if kind == 'cir':
                cir[anchor] = value
            else:
                imu.append(value)


def tail_sensors(stop):
    current = None
    stream = None
    try:
        while not stop.is_set():
            with STATE['lock']:
                path = matching_sensor_log(STATE['csv_path'])
            if path != current:
                if stream is not None:
                    stream.close()
                    stream = None
                current = path
            if current is not None:
                try:
                    if stream is None:
                        stream = current.open('rb')
                        cir, imu = seed_sensor_log(stream)
                    else:
                        cir, imu = read_sensor_updates(stream)
                except OSError:
                    if stream is not None:
                        stream.close()
                        stream = None
                else:
                    if cir or imu:
                        with STATE['lock']:
                            if current == matching_sensor_log(STATE['csv_path']):
                                STATE['cir'].update(cir)
                                history = STATE['imu']
                                history.extend(imu)
                                if imu:
                                    cutoff = history[-1]['wall_s'] - IMU_WINDOW_S
                                    while history[0]['wall_s'] < cutoff:
                                        history.popleft()
            stop.wait(0.2)
    finally:
        if stream is not None:
            stream.close()


# 브라우저 표시

PAGE = """<!doctype html><meta charset=utf-8>
<meta name=viewport content="width=device-width, initial-scale=1">
<title>UWB live</title>
<style>
body{margin:0;background:#14140f;color:#e8e6dd;font:14px system-ui,sans-serif}
#wrap{display:grid;grid-template-columns:minmax(0,1054px) minmax(250px,380px);gap:14px;padding:14px;align-items:start}
#position{display:grid;grid-template-columns:repeat(2,minmax(0,520px));gap:14px;align-items:start}
canvas{display:block;max-width:100%;height:auto;box-sizing:border-box;background:#1c1c16;border:1px solid #3a3a30;border-radius:8px}
#info{line-height:1.9}
#imu{margin:12px 0;padding:10px;border:1px solid #3a3a30;border-radius:8px;background:#1c1c16}
#imu header{display:flex;align-items:baseline;justify-content:space-between;gap:8px}
#imu h2{font-size:14px;font-weight:600;margin:0}
#imu-meta{color:#a6a398;font-size:12px;text-align:right;font-variant-numeric:tabular-nums}
#imu-meta.stale{color:#f0997b}
#imu-values{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:6px;margin:8px 0 4px}
.imu-axis{display:grid;grid-template-columns:auto minmax(0,1fr);align-items:baseline;gap:4px}
.imu-axis b{color:inherit;font-size:12px}
.imu-axis output{font-size:clamp(12px,1.6vw,20px);font-weight:600;font-variant-numeric:tabular-nums;white-space:nowrap}
.imu-x{color:#85B7EB}.imu-y{color:#5DCAA5}.imu-z{color:#EFBD6C}
#imu-chart{width:100%;border:0;border-radius:0}
#cir{display:grid;gap:8px;min-width:0}
#cir h2{font-size:14px;font-weight:600;margin:0 0 2px;color:#e8e6dd}
#cir figure{margin:0}
#cir figcaption{display:flex;align-items:center;justify-content:space-between;gap:8px;margin:0 2px 4px}
.cir-meta{color:#a6a398;font-size:12px;font-variant-numeric:tabular-nums;text-align:right}
#cir canvas{width:100%}
@media(max-width:900px){#position{grid-template-columns:minmax(0,520px)}}
@media(max-width:620px){#wrap{grid-template-columns:minmax(0,1fr)}}
b{font-weight:500;color:#fff}
.k{color:#8e8c80;display:inline-block;width:92px}
.warn{color:#f0997b}
</style>
<div id=wrap>
  <div id=position>
    <canvas id=map width=520 height=520></canvas>
    <div>
      <canvas id=ts width=520 height=200></canvas>
      <section id=imu aria-labelledby=imu-title>
        <header><h2 id=imu-title>태그 가속도 · mg</h2><span id=imu-meta>수신 대기</span></header>
        <div id=imu-values>
          <div class="imu-axis imu-x"><b>X</b><output id=imu-x aria-label="X 가속도">—</output></div>
          <div class="imu-axis imu-y"><b>Y</b><output id=imu-y aria-label="Y 가속도">—</output></div>
          <div class="imu-axis imu-z"><b>Z</b><output id=imu-z aria-label="Z 가속도">—</output></div>
        </div>
        <canvas id=imu-chart width=500 height=124 role=img aria-label="태그의 최근 5초 X Y Z 가속도"></canvas>
      </section>
      <div id=info></div>
    </div>
  </div>
  <section id=cir aria-labelledby=cir-title>
    <h2 id=cir-title>CIR 크기 · 표본 번호</h2>
  </section>
</div>
<script>
const A=ANCHORS_JSON, MASTER=MASTER_JSON, TRUE=TRUE_JSON;
const trueRange=TRUE ? Math.hypot(TRUE[0]-A[MASTER][0],TRUE[1]-A[MASTER][1]) : null;
const map=document.getElementById('map'), mc=map.getContext('2d');
const ts=document.getElementById('ts'), tc=ts.getContext('2d');
const info=document.getElementById('info');
const IMU_WINDOW=IMU_WINDOW_JSON;
const imuCanvas=document.getElementById('imu-chart'), imuCtx=imuCanvas.getContext('2d');
const imuMeta=document.getElementById('imu-meta');
const imuOutputs=['imu-x','imu-y','imu-z'].map(id=>document.getElementById(id));
const imuColors=['#85B7EB','#5DCAA5','#EFBD6C'];
let pts=[], file='', rows=0, bad=0, SPAN=SPAN_JSON, TRAIL=TRAIL_JSON;
const cirSection=document.getElementById('cir');
const cirPanels=['RX1','RX2','RX3','RX4'].map(name=>{
  const panel=document.createElement('figure');
  panel.innerHTML='<figcaption><b>'+name+'</b><span class="cir-meta"></span></figcaption>'+
    '<canvas width="380" height="114" role="img" aria-label="'+name+' CIR 그래프"></canvas>';
  cirSection.append(panel);
  return {name,canvas:panel.querySelector('canvas'),meta:panel.querySelector('.cir-meta'),
          row:null,values:null,peak:0};
});

function bounds(){
  const ax=Object.values(A).map(p=>p[0]), ay=Object.values(A).map(p=>p[1]);
  const cx0=(Math.min(...ax)+Math.max(...ax))/2;
  const cy0=(Math.min(...ay)+Math.max(...ay))/2;
  let half=SPAN?SPAN/2:null;
  if(half===null){
    // 이상치에 흔들리지 않도록 중앙값 거리 기준으로 정한다
    const rec=pts.slice(-Math.max(TRAIL,50));
    let r=1.5;
    if(rec.length){
      const ds=rec.map(p=>Math.hypot(p[1]-cx0,p[2]-cy0)).sort((a,b)=>a-b);
      r=ds[Math.floor(ds.length*0.8)]||1.5;
    }
    if(TRUE) r=Math.max(r,Math.hypot(TRUE[0]-cx0,TRUE[1]-cy0));
    half=Math.max(1.2,Math.min(8,r*1.4));
  }
  const x0=cx0-half,x1=cx0+half,y0=cy0-half,y1=cy0+half;
  const s=Math.min(map.width/(x1-x0),map.height/(y1-y0));
  return {x0,y0,s,cx:(map.width-(x1-x0)*s)/2,cy:(map.height-(y1-y0)*s)/2,half};
}
function drawMap(){
  const b=bounds();
  const X=v=>b.cx+(v-b.x0)*b.s, Y=v=>map.height-b.cy-(v-b.y0)*b.s;
  mc.clearRect(0,0,map.width,map.height);
  mc.strokeStyle='#2e2e26';mc.lineWidth=1;
  for(let g=-6;g<=6;g+=0.5){
    mc.beginPath();mc.moveTo(X(g),0);mc.lineTo(X(g),map.height);mc.stroke();
    mc.beginPath();mc.moveTo(0,Y(g));mc.lineTo(map.width,Y(g));mc.stroke();
  }
  const rec=pts.slice(-TRAIL);
  let off=0;
  rec.forEach((p,i)=>{
    const x=X(p[1]),y=Y(p[2]);
    if(x<0||x>map.width||y<0||y>map.height){off++;return;}
    const f=rec.length>1?i/(rec.length-1):1;
    mc.fillStyle='rgba(133,183,235,'+(0.15+0.75*f)+')';
    mc.beginPath();mc.arc(x,y,TRAIL<=40?4:2.5,0,7);mc.fill();
  });
  window.__off=off;
  if(TRUE){
    mc.strokeStyle='#E24B4A';mc.lineWidth=2;
    const x=X(TRUE[0]),y=Y(TRUE[1]);
    mc.beginPath();mc.moveTo(x-9,y);mc.lineTo(x+9,y);
    mc.moveTo(x,y-9);mc.lineTo(x,y+9);mc.stroke();
  }
  const cx0=(Math.min(...Object.values(A).map(p=>p[0]))+Math.max(...Object.values(A).map(p=>p[0])))/2;
  const cy0=(Math.min(...Object.values(A).map(p=>p[1]))+Math.max(...Object.values(A).map(p=>p[1])))/2;
  for(const [n,p] of Object.entries(A)){
    const x=X(p[0]),y=Y(p[1]);
    mc.fillStyle='#EF9F27';mc.fillRect(x-5,y-5,10,10);
    mc.fillStyle='#c9c7bd';mc.font='11px system-ui';
    mc.textAlign=p[0]<cx0?'right':'left';
    mc.fillText(n,x+(p[0]<cx0?-9:9),y+(p[1]<cy0?12:-6));
  }
  mc.textAlign='left';
  if(rec.length){
    const l=rec[rec.length-1];
    mc.strokeStyle='#5DCAA5';mc.lineWidth=2;
    mc.beginPath();mc.arc(X(l[1]),Y(l[2]),7,0,7);mc.stroke();
  }
}
function drawTs(){
  tc.clearRect(0,0,ts.width,ts.height);
  const rec=pts.slice(-400).filter(p=>isFinite(p[3]));
  if(rec.length<2)return;
  const so=rec.map(p=>p[3]).sort((a,b)=>a-b);
  let lo=so[Math.floor(so.length*0.02)],hi=so[Math.floor(so.length*0.98)];
  if(trueRange!==null){lo=Math.min(lo,trueRange);hi=Math.max(hi,trueRange);}
  const m=Math.max(0.05,(hi-lo)*0.15);lo-=m;hi+=m;
  const X=i=>20+i/(rec.length-1)*(ts.width-30);
  const Y=v=>ts.height-18-(v-lo)/(hi-lo)*(ts.height-32);
  tc.strokeStyle='#2e2e26';tc.lineWidth=1;
  tc.beginPath();tc.moveTo(20,Y(lo));tc.lineTo(ts.width-10,Y(lo));tc.stroke();
  if(trueRange!==null){
    tc.strokeStyle='#E24B4A';tc.setLineDash([4,4]);
    tc.beginPath();tc.moveTo(20,Y(trueRange));tc.lineTo(ts.width-10,Y(trueRange));tc.stroke();
    tc.setLineDash([]);
  }
  tc.strokeStyle='#85B7EB';tc.lineWidth=1.5;tc.beginPath();
  rec.forEach((p,i)=>i?tc.lineTo(X(i),Y(p[3])):tc.moveTo(X(i),Y(p[3])));
  tc.stroke();
  tc.fillStyle='#8e8c80';tc.font='11px system-ui';
  tc.fillText(hi.toFixed(2)+' m',22,14);
  tc.fillText(lo.toFixed(2)+' m',22,ts.height-4);
  tc.fillText('TWR 거리',ts.width-70,14);
}
function med(a){const b=[...a].sort((x,y)=>x-y);return b[b.length>>1];}
function stats(){
  const rec=pts.slice(-400);   // 통계는 꼬리 길이와 무관하게 400개
  if(!rec.length){info.innerHTML='<span class=k>대기</span> CSV 수신 없음';return;}
  const xs=rec.map(p=>p[1]),ys=rec.map(p=>p[2]),ds=rec.map(p=>p[3]);
  const mx=med(xs),my=med(ys);
  const sp=rec.map(p=>Math.hypot(p[1]-mx,p[2]-my)).sort((a,b)=>a-b);
  const s95=sp[Math.floor(sp.length*0.95)]||0;
  const s50=sp[Math.floor(sp.length*0.50)]||0;
  const l=rec[rec.length-1];
  let h='<span class=k>파일</span>'+file+'<br>'
   +'<span class=k>좌표 수</span>'+rows.toLocaleString()+'<br>'
   +'<span class=k>현재</span><b>('+l[1].toFixed(3)+', '+l[2].toFixed(3)+')</b> m<br>'
   +'<span class=k>중앙값</span><b>('+mx.toFixed(3)+', '+my.toFixed(3)+')</b> m<br>'
   +'<span class=k>TWR 거리</span>'+med(ds).toFixed(3)+' m<br>'
   +'<span class=k>산포 중앙</span>'+(s50*100).toFixed(1)+' cm<br>'
   +'<span class=k>산포 P95</span>'+(s95*100).toFixed(1)+' cm<br>'
   +'<span class=k>화면 밖</span>'+(window.__off||0)+' / 제외 '+bad+'<br>'
   +'<span class=k>rsl</span>'+l[4].toFixed(1)+' dBm'
   +(l[4]<-70?' <span class=warn>약함</span>':'')+'<br>';
  if(TRUE){
    const e=Math.hypot(mx-TRUE[0],my-TRUE[1]);
    h+='<span class=k>참값</span>('+TRUE[0]+', '+TRUE[1]+') m<br>'
      +'<span class=k>편향</span><b>'+(e*100).toFixed(1)+' cm</b>';
  }
  info.innerHTML=h;
}
function updateCir(panels, records){
  for(const panel of panels){
    const row=records[panel.name];
    if(row && row.iq48_base64===panel.row?.iq48_base64){
      panel.row=row;
      continue;
    }
    panel.row=row;
    panel.values=null;
    panel.peak=0;
    if(!row)continue;
    const bytes=atob(row.iq48_base64);
    const sampleValue=offset=>{
      const word=bytes.charCodeAt(offset)|(bytes.charCodeAt(offset+1)<<8)|(bytes.charCodeAt(offset+2)<<16);
      // DW3000 stores the signed 18-bit component in three bytes.
      return (word&0x3ffff)-((word&0xfc0000)?0x40000:0);
    };
    const values=new Float32Array(bytes.length/6);
    for(let index=0;index<values.length;index++){
      values[index]=Math.hypot(sampleValue(index*6),sampleValue(index*6+3));
      panel.peak=Math.max(panel.peak,values[index]);
    }
    panel.values=values;
  }
}
function drawCir(){
  const peak=Math.max(10,...cirPanels.map(panel=>panel.peak));
  const top=Math.ceil(peak/10)*10;
  const clock=Date.now()/1000;
  for(const {canvas,meta,row,values} of cirPanels){
    const ctx=canvas.getContext('2d');
    const left=48,right=canvas.width-16,upper=9,bottom=canvas.height-18;
    const X=index=>left+(right-left)*index/1015;
    const Y=value=>bottom-(bottom-upper)*value/top;
    ctx.clearRect(0,0,canvas.width,canvas.height);
    ctx.font='11px system-ui';
    ctx.fillStyle='#aba89d';
    ctx.strokeStyle='#35352c';
    ctx.lineWidth=1;
    ctx.beginPath();
    ctx.textAlign='right';
    for(const amplitude of [0,top/2,top]){
      const y=Y(amplitude);
      ctx.moveTo(left,y);ctx.lineTo(right,y);
      ctx.fillText(amplitude.toLocaleString(),left-6,y+4);
    }
    ctx.textAlign='center';
    for(const index of [0,256,512,768,1015]){
      const x=X(index);
      ctx.moveTo(x,upper);ctx.lineTo(x,bottom);
      ctx.fillText(index,x,canvas.height-4);
    }
    ctx.stroke();
    if(!values){
      meta.textContent='수신 대기';
      continue;
    }
    const blink=row.blink_seq.toString(16).padStart(2,'0').toUpperCase();
    const age=Math.max(0,clock-row.wall_s);
    meta.textContent='Blink '+blink+(age>=2?' · '+age.toFixed(1)+'초 전':'');
    ctx.strokeStyle='#85B7EB';
    ctx.lineWidth=1.4;
    ctx.beginPath();
    values.forEach((amplitude,index)=>{
      if(index)ctx.lineTo(X(index),Y(amplitude));
      else ctx.moveTo(X(index),Y(amplitude));
    });
    ctx.stroke();
  }
}
function drawImu(samples,serverTime){
  const latest=samples.at(-1);
  const age=latest?Math.max(0,serverTime-latest.wall_s):0;
  const blink=latest?.blink_seq.toString(16).padStart(2,'0').toUpperCase();
  imuMeta.textContent=latest?'Blink '+blink+(age>=2?' · '+age.toFixed(1)+'초 전':''):'수신 대기';
  imuMeta.classList.toggle('stale',Boolean(latest && age>=2));
  imuOutputs.forEach((output,axis)=>{
    const value=latest?.xyz_mg[axis];
    output.textContent=value===undefined?'—':value.toLocaleString('en-US',{signDisplay:'exceptZero'});
  });

  const end=latest?.wall_s??0;
  const recent=samples.filter(sample=>sample.wall_s>=end-IMU_WINDOW);
  const peak=Math.max(1000,...recent.flatMap(sample=>sample.xyz_mg.map(Math.abs)));
  const scale=Math.ceil(peak/500)*500;
  const left=43,right=imuCanvas.width-15,top=10,bottom=imuCanvas.height-22;
  const X=seconds=>right+(right-left)*seconds/IMU_WINDOW;
  const Y=value=>top+(bottom-top)*(scale-value)/(2*scale);
  imuCtx.clearRect(0,0,imuCanvas.width,imuCanvas.height);
  imuCtx.fillStyle='#aba89d';
  imuCtx.strokeStyle='#35352c';
  imuCtx.lineWidth=1;
  imuCtx.font='11px system-ui';
  imuCtx.beginPath();
  imuCtx.textAlign='right';
  for(const value of [scale,0,-scale]){
    const y=Y(value);
    imuCtx.moveTo(left,y);imuCtx.lineTo(right,y);
    imuCtx.fillText(value.toLocaleString(),left-5,y+4);
  }
  imuCtx.textAlign='center';
  for(const seconds of [-IMU_WINDOW,-IMU_WINDOW/2,0]){
    const x=X(seconds);
    imuCtx.moveTo(x,top);imuCtx.lineTo(x,bottom);
    imuCtx.fillText(seconds+' s',x,imuCanvas.height-5);
  }
  imuCtx.stroke();

  imuColors.forEach((color,axis)=>{
    imuCtx.strokeStyle=color;
    imuCtx.fillStyle=color;
    imuCtx.lineWidth=1.5;
    imuCtx.beginPath();
    let previous=null;
    for(const sample of recent){
      const x=X(sample.wall_s-end),y=Y(sample.xyz_mg[axis]);
      if(previous===null || sample.wall_s-previous>0.5)imuCtx.moveTo(x,y);
      else imuCtx.lineTo(x,y);
      previous=sample.wall_s;
    }
    imuCtx.stroke();
    if(latest){
      imuCtx.beginPath();
      imuCtx.arc(right,Y(latest.xyz_mg[axis]),2.4,0,2*Math.PI);
      imuCtx.fill();
    }
  });
}

async function tick(){
  try{
    const r=await fetch('/data',{cache:'no-store'});const j=await r.json();
    pts=j.pts;file=j.file;rows=j.rows;bad=j.bad||0;
    if(j.span)SPAN=j.span;
    if(j.trail)TRAIL=j.trail;
    drawMap();drawTs();stats();
    drawImu(j.imu||[],j.server_time);
    updateCir(cirPanels,j.cir||{});
    drawCir();
  }catch(e){}
  setTimeout(tick,250);
}
tick();
</script>"""


# HTTP 응답과 실행

class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path == '/data':
            with STATE['lock']:
                body = json.dumps({
                    'pts': list(STATE['pts'])[-400:],
                    'file': STATE['file'],
                    'cir': STATE['cir'],
                    'imu': list(STATE['imu']),
                    'server_time': time.time(),
                    'rows': STATE['rows'],
                    'bad': STATE.get('bad', 0),
                    'span': STATE['span'],
                    'trail': STATE['trail'],
                }).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        page = (PAGE
                .replace('ANCHORS_JSON', json.dumps(self.server.uwb_config.anchor_positions_m))
                .replace('MASTER_JSON', json.dumps(self.server.uwb_config.master))
                .replace('TRUE_JSON', json.dumps(STATE['true']))
                .replace('SPAN_JSON', json.dumps(STATE['span']))
                .replace('TRAIL_JSON', json.dumps(STATE['trail']))
                .replace('IMU_WINDOW_JSON', json.dumps(IMU_WINDOW_S)))
        body = page.encode()
        self.send_response(200)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--csv', help='기본값: ~/uwb_logs 의 최신 fix_*.csv')
    ap.add_argument('--port', type=int, default=8000)
    ap.add_argument('--true', help='참값 "x,y" — 표시용')
    ap.add_argument('--span', type=float, default=None,
                    help='화면 한 변의 길이 (m). 미지정 시 자동')
    ap.add_argument('--trail', type=int, default=400,
                    help='화면에 남길 최근 좌표 개수 (기본 400). 시연은 10~20')
    args = ap.parse_args()

    try:
        config = load_run_config()
    except (OSError, ValueError) as error:
        ap.exit(1, f'run.config 읽기 실패 ({error})\n')

    STATE['span'] = args.span
    STATE['trail'] = max(1, args.trail)
    if args.true:
        STATE['true'] = [float(v) for v in args.true.split(',')]

    path = os.path.expanduser(args.csv) if args.csv else newest_csv()
    print(f'CSV  {path or "(대기 — realtime.py 를 먼저 실행하세요)"}')
    stop = threading.Event()
    watchers = (
        threading.Thread(target=tail, args=(path, stop), daemon=True),
        threading.Thread(target=tail_sensors, args=(stop,), daemon=True),
    )
    for watcher in watchers:
        watcher.start()

    print(f'브라우저에서 열기')
    print(f'  http://<라즈베리파이 주소>:{args.port}')
    print(f'  예) http://192.168.50.43:{args.port}')
    print('Ctrl+C 로 종료')
    try:
        with ThreadingHTTPServer(('0.0.0.0', args.port), H) as server:
            server.uwb_config = config
            server.serve_forever()
    except KeyboardInterrupt:
        print('\n종료')
    finally:
        stop.set()
        for watcher in watchers:
            watcher.join()


if __name__ == '__main__':
    main()
