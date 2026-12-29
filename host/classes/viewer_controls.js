//[1]: 캔버스 좌표에서 확대 중심과 드래그 위치 유지
class CanvasView {
  constructor(canvas, redraw, {rotate=null, horizontalOnly=false}={}){
    this.canvas=canvas;
    this.redraw=redraw;
    this.rotate=rotate;
    this.horizontalOnly=horizontalOnly;
    this.transform={scale:1,dx:0,dy:0};
    this.drag=null;
    canvas.tabIndex=0;
    canvas.setAttribute('aria-description','클릭 또는 Tab으로 선택한 뒤 휠로 확대·축소합니다. Esc로 선택을 해제합니다.');
    canvas.addEventListener('wheel',event=>{
      if(document.activeElement!==canvas || !event.deltaY)return;
      event.preventDefault();
      const [x,y]=this.location(event);
      const delta=event.deltaY*(event.deltaMode===1?16:event.deltaMode===2?100:1);
      this.zoom(x,y,Math.exp(-0.002*Math.max(-400,Math.min(400,delta))));
      redraw();
    },{passive:false});
    canvas.addEventListener('pointerdown',event=>{
      if(event.button!==0)return;
      canvas.focus({preventScroll:true});
      this.drag={id:event.pointerId,position:this.location(event)};
      canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointermove',event=>{
      if(this.drag?.id!==event.pointerId)return;
      const [x,y]=this.location(event);
      const dx=x-this.drag.position[0],dy=y-this.drag.position[1];
      this.drag.position=[x,y];
      if(this.horizontalOnly && dx===0)return;
      if(!this.rotate?.(dx,dy,event))this.pan(dx,dy);
      redraw();
    });
    for(const reason of ['pointerup','pointercancel','lostpointercapture']){
      canvas.addEventListener(reason,event=>{if(this.drag?.id===event.pointerId)this.drag=null;});
    }
    canvas.addEventListener('dblclick',()=>this.reset());
    canvas.addEventListener('keydown',event=>{
      const offsets={ArrowLeft:[-20,0],ArrowRight:[20,0],ArrowUp:[0,-20],ArrowDown:[0,20]};
      if(event.key==='Escape'){canvas.blur();return;}
      if(event.key==='0')this.reset(false);
      else if(event.key==='+' || event.key==='=' || event.key==='-'){
        this.zoom(canvas.width/2,canvas.height/2,event.key==='-'?1/1.25:1.25);
      }else if(offsets[event.key] && (!horizontalOnly || offsets[event.key][0])){
        this.pan(...offsets[event.key]);
      }else return;
      event.preventDefault();
      redraw();
    });
  }

  location(event){
    const rect=this.canvas.getBoundingClientRect();
    return [(event.clientX-rect.left)*this.canvas.width/rect.width,
            (event.clientY-rect.top)*this.canvas.height/rect.height];
  }

  zoom(x,y,factor){
    const t=this.transform;
    const next=Math.max(.25,Math.min(32,t.scale*factor));
    const ratio=next/t.scale;
    const cx=x-this.canvas.width/2,cy=y-this.canvas.height/2;
    t.dx=cx-(cx-t.dx)*ratio;
    if(!this.horizontalOnly)t.dy=cy-(cy-t.dy)*ratio;
    t.scale=next;
  }

  pan(dx,dy){
    this.transform.dx+=dx;
    if(!this.horizontalOnly)this.transform.dy+=dy;
  }

  reset(draw=true){
    Object.assign(this.transform,{scale:1,dx:0,dy:0});
    if(draw)this.redraw();
  }

  point(x,y){
    const cx=this.canvas.width/2,cy=this.canvas.height/2;
    const {scale,dx,dy}=this.transform;
    return [cx+(x-cx)*scale+dx,this.horizontalOnly?y:cy+(y-cy)*scale+dy];
  }

  chart(left,right,top,bottom,xmin,xmax,ymin,ymax){
    const [x0,y0]=this.point(left,bottom);
    const [x1,y1]=this.point(right,top);
    const xPer=(x1-x0)/(xmax-xmin),yPer=(y1-y0)/(ymax-ymin);
    return {left,right,top,bottom,
            X:x=>x0+(x-xmin)*xPer,Y:y=>y0+(y-ymin)*yPer,
            valueX:x=>xmin+(x-x0)/xPer,valueY:y=>ymin+(y-y0)/yPer};
  }
}

// 이동량은 화면 크기에 대한 비율로 복원한다. 연속 휠 입력은 끝난 뒤 한 번만 저장한다.
function setupChartStorage(views,rotation,options,saveOption){
  let timer;
  function save(){
    clearTimeout(timer);
    timer=null;
    const charts={};
    for(const [canvas,{transform:t}] of views){
      charts[canvas.id]={scale:t.scale,x:t.dx/canvas.width,y:t.dy/canvas.height};
    }
    options.camera={...rotation};
    saveOption('charts',charts);
  }
  for(const [canvas,view] of views){
    const saved=options.charts?.[canvas.id];
    if(saved && [saved.scale,saved.x,saved.y].every(Number.isFinite) &&
       saved.scale>=.25 && saved.scale<=32 && Math.abs(saved.x)<=100 && Math.abs(saved.y)<=100){
      view.transform={scale:saved.scale,dx:saved.x*canvas.width,dy:view.horizontalOnly?0:saved.y*canvas.height};
    }
    canvas.addEventListener('wheel',event=>{
      if(!event.defaultPrevented)return;
      clearTimeout(timer);
      timer=setTimeout(save,180);
    },{passive:true});
    canvas.addEventListener('lostpointercapture',save);
    canvas.addEventListener('dblclick',save);
    canvas.addEventListener('keydown',event=>{if(event.defaultPrevented)save();});
  }
  window.addEventListener('pagehide',()=>{if(timer!==null && timer!==undefined)save();});
  return save;
}

//[2]: 격자 눈금과 데이터 영역을 따로 그려 글자 크기와 단위 유지
function drawGrid(ctx,plot,labelX,labelY){
  const {left,right,top,bottom}=plot;
  ctx.font='11px system-ui';
  ctx.strokeStyle=chartTheme.grid;
  ctx.fillStyle=chartTheme.ticks;
  ctx.lineWidth=1;
  ctx.beginPath();
  ctx.textAlign='right';
  for(let i=0;i<3;i++){
    const y=top+(bottom-top)*i/2;
    ctx.moveTo(left,y);ctx.lineTo(right,y);
    ctx.fillText(labelY(plot.valueY(y)),left-5,y+4);
  }
  ctx.textAlign='center';
  const divisions=right-left<190?2:4;
  for(let i=0;i<=divisions;i++){
    const x=left+(right-left)*i/divisions;
    ctx.moveTo(x,top);ctx.lineTo(x,bottom);
    ctx.fillText(labelX(plot.valueX(x)),x,bottom+14);
  }
  ctx.stroke();
  ctx.textAlign='left';
}

function drawTimeGrid(ctx,plot,labelY){
  const interval=(plot.valueX(plot.right)-plot.valueX(plot.left))/4;
  const decimals=Math.max(1,Math.min(4,Math.ceil(-Math.log10(interval))));
  drawGrid(ctx,plot,x=>x.toFixed(decimals)+'s',labelY);
}

function clipPlot(ctx,plot){
  ctx.save();
  ctx.beginPath();
  ctx.rect(plot.left,plot.top,plot.right-plot.left,plot.bottom-plot.top);
  ctx.clip();
}

//[3]: XY 평면과 선택적 보조 Z 위치를 마우스로 돌려볼 수 있는 투영
function mapProjector(view,center,half,rotation=null){
  const w=view.canvas.width,h=view.canvas.height;
  const scale=Math.min(w,h)/(half*2);
  const [cx,cy]=center;
  if(!rotation)return (x,y)=>view.point(w/2+(x-cx)*scale,h/2-(y-cy)*scale);

  const sinYaw=Math.sin(rotation.yaw),cosYaw=Math.cos(rotation.yaw);
  const sinPitch=Math.sin(rotation.pitch),cosPitch=Math.cos(rotation.pitch);
  const distance=half*5;
  return (x,y,z=0)=>{
    const dx=x-cx,dy=y-cy;
    const side=dx*cosYaw-dy*sinYaw;
    const forward=dx*sinYaw+dy*cosYaw;
    const up=forward*sinPitch+z*cosPitch;
    const depth=forward*cosPitch-z*sinPitch;
    const factor=distance/Math.max(distance*.25,distance+depth);
    return view.point(w/2+side*scale*factor,h/2-up*scale*factor);
  };
}

// 경과 시간 문구나 상세 태그가 바뀌어도 MAC·좌표 종류별로 직전 자리를 우선한다.
let tagLabelSlots=new Map();
function drawTagLabels(ctx,labels,statusBounds){
  const {width,height}=ctx.canvas;
  if(width<36 || height<26)return;
  ctx.save();
  ctx.font='600 12px system-ui';
  ctx.textAlign='left';
  ctx.textBaseline='middle';
  const used=statusBounds?[statusBounds]:[],next=new Map();
  labels.sort((a,b)=>a.mac-b.mac || a.index-b.index);
  for(const {x,y,text,color,mac,index} of labels){
    const key=mac+'-'+index,previous=tagLabelSlots.get(key);
    const w=Math.min(width-6,Math.ceil(ctx.measureText(text).width)+16);
    let slot;
    function place(side,dy){
      // 점의 작은 흔들림은 라벨까지 전달하지 않는다.
      const same=previous?.side===side && previous.dy===dy;
      const px=same && Math.abs(x-previous.px)<=4?previous.px:Math.round(x);
      const py=same && Math.abs(y-previous.py)<=4?previous.py:Math.round(y);
      const left=Math.max(3,Math.min(width-w-3,px+(side>0?14:-w-14)));
      const top=Math.max(3,Math.min(height-22,py+dy));
      if(used.some(r=>top<r.bottom && top+21>r.y && left<r.right && left+w+2>r.x))return false;
      if(labels.some(p=>p.x>left-7 && p.x<left+w+7 && p.y>top-7 && p.y<top+26))return false;
      slot={side,dy,px,py,left,top};
      return true;
    }
    if(previous && Math.abs(previous.dy)<=95)place(previous.side,previous.dy);
    if(!slot){
      const side=previous?.side??(x+w+17<=width?1:-1);
      for(const dy of [-29,10,-51,32,-73,54,-95,76]){
        if(place(side,dy) || place(-side,dy))break;
      }
    }
    // 여러 점이 한쪽 모서리에 모이면 빈 행을 찾아 기존 라벨을 가리지 않는다.
    if(!slot){
      for(let dy=98;dy<height+22;dy+=22){
        if(place(1,dy) || place(-1,dy) || place(1,-dy) || place(-1,-dy))break;
      }
    }
    if(!slot)continue;
    next.set(key,slot);
    const {left,top}=slot;
    used.push({x:left,y:top,right:left+w+2,bottom:top+21});
    ctx.fillStyle=chartTheme.page;
    ctx.fillRect(left,top,w,19);
    ctx.fillStyle=color;
    ctx.fillRect(left,top,3,19);
    ctx.fillStyle=chartTheme.text;
    ctx.fillText(text,left+8,top+9.5,w-13);
  }
  tagLabelSlots=next;
  ctx.restore();
}

//[4]: 화면에 보이는 주요 격자와 원점 기준 거리 눈금
function visibleGridLine(from,to,width,height){
  let start=0,end=1;
  const delta=to.map((value,axis)=>value-from[axis]);
  for(const [axis,extent] of [width,height].entries()){
    if(delta[axis]===0){
      if(from[axis]<0 || from[axis]>extent)return null;
      continue;
    }
    const low=-from[axis]/delta[axis],high=(extent-from[axis])/delta[axis];
    start=Math.max(start,Math.min(low,high));
    end=Math.min(end,Math.max(low,high));
  }
  if(start>end)return null;
  return [start,end].map(t=>from.map((value,axis)=>value+t*delta[axis]));
}

function drawPositionGrid(ctx,view,project,{center,half},[ox,oy],is3d,highlightOrigin=false){
  const {width,height}=view.canvas;
  const pixelsPerMeter=Math.min(width,height)/(2*half)*view.transform.scale;
  const target=85/pixelsPerMeter;
  if(!(target>0) || !Number.isFinite(target))return;
  const power=10**Math.floor(Math.log10(target));
  const step=([1,2,5,10].find(multiplier=>multiplier*power>=target)??10)*power;
  if(!(step>0) || !Number.isFinite(step))return;
  const decimals=Math.min(8,Math.max(0,-Math.floor(Math.log10(step))));
  const [originX,originY]=project(ox,oy);
  const radius=Math.max(2*half,3*step);
  const ranges=is3d
    ? [[center[0]-ox-radius,center[0]-ox+radius],[center[1]-oy-radius,center[1]-oy+radius]]
    : [[-originX/pixelsPerMeter,(width-originX)/pixelsPerMeter],
       [(originY-height)/pixelsPerMeter,originY/pixelsPerMeter]];
  const labels=[];
  const addLabel=(text,x,y,centered)=>{
    const size=ctx.measureText(text).width;
    const left=Math.max(5,Math.min(width-size-5,x-(centered?size/2:0)));
    y=Math.max(8,Math.min(height-8,y));
    if(labels.some(label=>Math.abs(label.y-y)<13 && label.left<left+size+5 && left<label.right+5))return;
    labels.push({text,left,right:left+size,y});
  };
  const originLines=[];
  ctx.save();
  ctx.font='11px system-ui';
  ctx.strokeStyle=chartTheme.grid;
  ctx.lineWidth=1;
  ctx.beginPath();
  for(const [axis,[low,high]] of ranges.entries()){
    const first=Math.ceil(low/step),count=Math.floor(high/step)-first+1;
    if(!Number.isFinite(count))continue;
    for(let offset=0;offset<count;offset++){
      const mark=(first+offset)*step;
      let from,to,labelX,labelY;
      if(is3d){
        const [near,far]=ranges[1-axis];
        const at=axis===0?other=>project(ox+mark,oy+other):other=>project(ox+other,oy+mark);
        const visible=visibleGridLine(at(near),at(far),width,height);
        if(!visible)continue;
        [from,to]=visible;
        [labelX,labelY]=at(0);
        if(labelX<0 || labelX>width || labelY<0 || labelY>height){
          const useFarEnd=axis===0?from[1]<to[1]:from[0]>to[0];
          [labelX,labelY]=useFarEnd?to:from;
        }
        labelY+=axis===0?11:-8;
      }else if(axis===0){
        const x=originX+mark*pixelsPerMeter;
        from=[x,0];to=[x,height];
        labelX=x;labelY=height-9;
      }else{
        const y=originY-mark*pixelsPerMeter;
        from=[0,y];to=[width,y];
        labelX=5;labelY=Math.min(y,height-24);
      }
      if(mark===0)originLines.push([from,to]);
      else{
        ctx.moveTo(...from);
        ctx.lineTo(...to);
      }
      if(is3d && axis===1 && mark===0)continue;
      addLabel(Number(mark.toFixed(decimals))+' m',labelX,labelY,axis===0 || is3d);
    }
  }
  ctx.stroke();
  if(is3d){
    const zLine=visibleGridLine(project(ox,oy,-half),project(ox,oy,half),width,height);
    if(zLine){
      originLines.push(zLine);
      const zStep=step<=half?step:10**Math.floor(Math.log10(half));
      const zDecimals=Math.min(8,Math.max(0,-Math.floor(Math.log10(zStep))));
      const lastTick=Math.floor(half/zStep);
      for(let tick=-lastTick;tick<=lastTick;tick++){
        if(tick===0)continue;
        const meters=tick*zStep;
        const [x,y]=project(ox,oy,meters);
        if(x<0 || x>width || y<0 || y>height)continue;
        originLines.push([[x-3,y],[x+3,y]]);
        addLabel(Number(meters.toFixed(zDecimals))+' m',x+7,y,false);
      }
    }
  }
  if(originLines.length){
    ctx.strokeStyle=highlightOrigin?chartTheme.origin:chartTheme.grid;
    ctx.lineWidth=highlightOrigin?1.8:1;
    ctx.beginPath();
    for(const [from,to] of originLines){
      ctx.moveTo(...from);
      ctx.lineTo(...to);
    }
    ctx.stroke();
  }
  ctx.textAlign='left';
  ctx.textBaseline='middle';
  ctx.strokeStyle=chartTheme.panel;
  ctx.fillStyle=chartTheme.secondary;
  ctx.lineWidth=3;
  for(const {text,left,y} of labels){
    ctx.strokeText(text,left,y);
    ctx.fillText(text,left,y);
  }
  ctx.restore();
}

//[4]: 표시할 열과 너비 비율을 별도로 저장한다.
function setupColumns(wrap, playback=false){
  const key='uwb.viewer.columns.v1', hiddenKey='uwb.viewer.hiddenColumns.v1';
  const toggles=[...document.querySelectorAll('#column-toggles input')];
  const columns=toggles.map(input=>document.getElementById(input.getAttribute('aria-controls')));
  const bars=[...wrap.querySelectorAll('.splitter')];
  const openAll=document.getElementById('open-columns');
  const defaults=[.22968,.11088,.10296,.10296,.1,.1188,.108,.12672];
  const matrixIndex=columns.findIndex(column=>column.id==='matrix');
  if(playback)document.getElementById('matrix-toggle').hidden=true;
  let ratios=defaults.slice(), visible=[];
  try{
    let saved=JSON.parse(localStorage.getItem(key));
    if(Array.isArray(saved) && saved.length===4){
      const [map,imu,cir,sidebar]=saved.map(n=>n*.71);
      saved=[map,.14,imu,cir,.15,sidebar];
    }
    if(Array.isArray(saved) && saved.length===6 && saved.every(n=>Number.isFinite(n) && n>0 && n<1) && Math.abs(saved.reduce((a,b)=>a+b)-1)<0.001)
      saved=[...saved.slice(0,5).map(n=>n*.88),.12,saved[5]*.88];
    if(Array.isArray(saved) && saved.length===7 && saved.every(n=>Number.isFinite(n) && n>0 && n<1) && Math.abs(saved.reduce((a,b)=>a+b)-1)<0.001)
      saved=[...saved.slice(0,4).map(n=>n*.9),.1,...saved.slice(4).map(n=>n*.9)];
    if(Array.isArray(saved) && saved.length===columns.length &&
       saved.every(n=>Number.isFinite(n) && n>0 && n<1) &&
       Math.abs(saved.reduce((a,b)=>a+b)-1)<0.001)ratios=saved;
    const hidden=JSON.parse(localStorage.getItem(hiddenKey));
    if(Array.isArray(hidden))toggles.forEach((input,i)=>{input.checked=!hidden.includes(columns[i].id);});
    else if(innerWidth<1450)document.getElementById('toggle-filters').checked=false;
  }catch{}

  function applyWidths(){
    wrap.style.setProperty('--tracks',visible.map(i=>ratios[i]*100+'fr').join(' 14px ')||'1fr');
  }
  function layout(){
    visible=columns.map((_,i)=>i).filter(i=>toggles[i].checked && !(playback && i===matrixIndex));
    const opened=columns.filter((column,i)=>column.hidden && toggles[i].checked);
    columns.forEach((column,i)=>{column.hidden=!visible.includes(i);});
    bars.forEach((bar,i)=>{
      const j=visible.indexOf(i);
      bar.hidden=j<0 || j===visible.length-1;
      if(!bar.hidden){
        const names=[i,visible[j+1]].map(k=>toggles[k].parentElement.textContent.trim());
        bar.setAttribute('aria-label',names.join(' / ')+' 열 너비');
      }
    });
    openAll.disabled=visible.length===columns.length-(playback?1:0);
    wrap.classList.toggle('empty',!visible.length);
    const charts=visible.filter(i=>columns[i].tagName==='SECTION');
    wrap.style.setProperty('--charts',charts.map(i=>i===0?'minmax(0,1.6fr)':'minmax(180px,1fr)').join(' ')||'1fr');
    applyWidths();
    for(const column of opened)column.dispatchEvent(new Event('columnopen'));
  }
  function change(){
    layout();
    try{localStorage.setItem(hiddenKey,JSON.stringify(columns.filter((c,i)=>!toggles[i].checked).map(c=>c.id)));}catch{}
  }
  layout();
  for(const input of toggles)input.onchange=change;
  openAll.onclick=()=>{
    for(const input of toggles)input.checked=true;
    change();
  };

  const widths=()=>visible.map(i=>columns[i].getBoundingClientRect().width);
  function save(){
    try{localStorage.setItem(key,JSON.stringify(ratios));}catch{}
  }
  function reset(){
    ratios=defaults.slice();
    applyWidths();
    save();
  }
  bars.forEach((bar,i)=>{
    let drag=null;
    function move(sizes,delta){
      const index=visible.indexOf(i);
      if(index<0 || index===visible.length-1 || sizes.length!==visible.length)return;
      const next=sizes.slice();
      const step=delta>0?1:-1;
      const grow=delta>0?index:index+1;
      let remaining=Math.abs(delta);
      // 최소 폭에 닿으면 같은 쪽에서 다음으로 보이는 열을 줄인다.
      for(let j=grow+step;j>=0 && j<visible.length && remaining>0;j+=step){
        const minimum=parseFloat(getComputedStyle(columns[visible[j]]).minWidth);
        const shift=Math.max(0,Math.min(remaining,sizes[j]-minimum));
        next[grow]+=shift;
        next[j]-=shift;
        remaining-=shift;
      }
      // 접은 열의 비율은 고정하고 펼쳐진 열 사이에서만 폭을 나눈다.
      const weight=visible.reduce((sum,k)=>sum+ratios[k],0);
      const total=sizes.reduce((a,b)=>a+b);
      visible.forEach((k,j)=>{ratios[k]=weight*next[j]/total;});
      applyWidths();
    }
    bar.onpointerdown=event=>{
      if(event.button!==0 || !event.isPrimary)return;
      bar.setPointerCapture(event.pointerId);
      drag={id:event.pointerId,x:event.clientX,sizes:widths()};
      bar.classList.add('dragging');
    };
    bar.onpointermove=event=>{
      if(drag?.id===event.pointerId)move(drag.sizes,event.clientX-drag.x);
    };
    bar.onlostpointercapture=event=>{
      if(drag?.id!==event.pointerId)return;
      if(bar.offsetWidth)save();
      drag=null;
      bar.classList.remove('dragging');
    };
    bar.ondblclick=reset;
    bar.onkeydown=event=>{
      if(event.key==='0')return reset();
      if(event.key!=='ArrowLeft' && event.key!=='ArrowRight')return;
      event.preventDefault();
      move(widths(),event.key==='ArrowLeft'?-12:12);
      save();
    };
  });
  const resize=new ResizeObserver(()=>{
    if(visible.length<2 || !bars[visible[0]].offsetWidth)return;
    const sizes=widths(), total=sizes.reduce((a,b)=>a+b);
    visible.slice(0,-1).forEach((i,j)=>{
      const percent=Math.round(100*sizes.slice(0,j+1).reduce((a,b)=>a+b)/total);
      bars[i].setAttribute('aria-valuenow',percent);
      bars[i].setAttribute('aria-valuetext',Math.round(sizes[j])+'px');
    });
  });
  columns.forEach(column=>resize.observe(column));
}

// 같은 처리 단계 안에서만 이동한다. 전체 목록에는 꺼진 필터도 남겨 둔다.
function setupFilterOrder(list,items,saved,changed){
  const defaults=items.map(m=>m.key);
  const groups=new Map();
  let drag=null;
  function render(){
    const counts={solver:0,position:0,imu:0,network:0};
    for(const m of items){
      m.name.textContent=(++counts[m.group])+' · '+m.title;
      groups.get(m.group).append(m.row);
    }
  }
  // 다른 브라우저에서 적용한 순서는 활성 필터의 자리만 갱신한다.
  function restore(keys){
    if(!Array.isArray(keys))return;
    const order=[...new Set(keys)].map(key=>items.find(m=>m.key===key)).filter(Boolean);
    const next=items.slice();
    for(const group of groups.keys()){
      const part=order.filter(m=>m.group===group);
      let n=0;
      items.forEach((m,i)=>{if(part.includes(m))next[i]=part[n++];});
    }
    if(next.some((m,i)=>m!==items[i])){
      items.splice(0,items.length,...next);
      render();
    }
  }
  function canMove(m,target){
    return target && m!==target && m.group===target.group;
  }
  function move(m,target){
    const to=items.indexOf(target);
    items.splice(items.indexOf(m),1);
    items.splice(to,0,m);
    render();
    m.handle.focus({preventScroll:true});
    m.row.scrollIntoView({block:'nearest'});
    changed();
  }
  function finish(commit){
    if(!drag)return;
    const {m,target}=drag;
    drag=null;
    m.row.classList.remove('moving');
    target?.row.classList.remove('drop-before','drop-after');
    if(commit && target)move(m,target);
  }
  for(const m of items){
    if(!groups.has(m.group)){
      const heading=document.createElement('h3');
      heading.textContent={solver:'Solver 필터링',position:'측위 결과에 대한 필터링',imu:'IMU 필터링',network:'CIR 신경망'}[m.group];
      const box=document.createElement('div');
      groups.set(m.group,box);
      list.append(heading,box);
    }
    const row=m.row=document.createElement('div');
    row.className='filter-row';
    const label=document.createElement('label');
    label.title=m.group==='network'?m.key+'.py':m.key;
    m.check=document.createElement('input');
    m.check.type='checkbox';
    m.check.value=m.key;
    m.check.setAttribute('aria-label',m.title);
    m.name=document.createElement('span');
    m.time=document.createElement('output');
    m.time.title=m.group==='network'?'앵커 CIR 한 건당 평균 처리 시간 · 전처리, 추론, 출력 검증 포함':'평균 처리 시간';
    label.append(m.check,m.name,m.time);
    const movable=items.some(target=>canMove(m,target));
    const handle=m.handle=document.createElement(movable?'button':'span');
    handle.className='filter-handle';
    row.append(handle,label);
    if(!movable){
      handle.textContent='—';
      handle.title='같은 그룹에 다른 필터가 없습니다.';
      continue;
    }
    handle.type='button';
    handle.textContent='⠿';
    handle.title='드래그 또는 ↑ ↓ 키로 이동';
    handle.setAttribute('aria-label',m.title+' 순서 변경');
    handle.onkeydown=e=>{
      if(e.key==='Escape'){finish(false);return;}
      if(drag || !['ArrowUp','ArrowDown'].includes(e.key))return;
      e.preventDefault();
      const target=items[items.indexOf(m)+(e.key==='ArrowUp'?-1:1)];
      if(canMove(m,target))move(m,target);
    };
    handle.onpointerdown=e=>{
      if(drag || e.button!==0 || !e.isPrimary)return;
      handle.setPointerCapture(e.pointerId);
      drag={id:e.pointerId,m,target:null};
      row.classList.add('moving');
    };
    handle.onpointermove=e=>{
      if(drag?.id!==e.pointerId)return;
      const hit=document.elementFromPoint(e.clientX,e.clientY)?.closest('.filter-row');
      const target=items.find(v=>v.row===hit);
      drag.target?.row.classList.remove('drop-before','drop-after');
      drag.target=canMove(m,target)?target:null;
      if(drag.target)target.row.classList.add(items.indexOf(m)<items.indexOf(target)?'drop-after':'drop-before');
    };
    handle.onpointerup=e=>{if(drag?.id===e.pointerId)finish(true);};
    handle.onlostpointercapture=handle.onpointercancel=()=>finish(false);
  }
  render();
  restore(saved);
  return {restore,reset(){restore(defaults);changed();}};
}
