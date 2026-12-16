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
    canvas.addEventListener('wheel',event=>{
      event.preventDefault();
      const [x,y]=this.location(event);
      const delta=event.deltaY*(event.deltaMode===1?16:event.deltaMode===2?100:1);
      this.zoom(x,y,Math.exp(-0.002*Math.max(-400,Math.min(400,delta))));
      redraw();
    },{passive:false});
    canvas.addEventListener('pointerdown',event=>{
      if(event.button!==0)return;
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

//[2]: 격자 눈금과 데이터 영역을 따로 그려 글자 크기와 단위 유지
function drawGrid(ctx,plot,labelX,labelY){
  const {left,right,top,bottom}=plot;
  ctx.font='11px system-ui';
  ctx.strokeStyle='#35352c';
  ctx.fillStyle='#aba89d';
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
  ctx.strokeStyle='#35352c';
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
    ctx.strokeStyle=highlightOrigin?'#6b6b5e':'#35352c';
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
  ctx.strokeStyle='#1c1c16';
  ctx.fillStyle='#c9c7bd';
  ctx.lineWidth=3;
  for(const {text,left,y} of labels){
    ctx.strokeText(text,left,y);
    ctx.fillText(text,left,y);
  }
  ctx.restore();
}

//[4]: 데스크톱 열 경계 조절 및 브라우저별 너비 비율 복원
function setupColumns(wrap){
  const key='uwb.viewer.columns.v1';
  const columns=[...wrap.querySelectorAll(':scope > section,:scope > aside')];
  const bars=wrap.querySelectorAll('.splitter');
  const widths=()=>columns.map(column=>column.getBoundingClientRect().width);
  function apply(ratios){
    columns.forEach((column,i)=>{
      if(ratios)wrap.style.setProperty('--'+column.id,ratios[i]+'fr');
      else wrap.style.removeProperty('--'+column.id);
    });
  }
  function save(reset=false){
    if(reset)apply(null);
    try{
      if(reset)localStorage.removeItem(key);
      else{
        const sizes=widths(),sum=sizes.reduce((a,b)=>a+b);
        localStorage.setItem(key,JSON.stringify(sizes.map(size=>size/sum)));
      }
    }catch{} // 저장이 제한된 브라우저에서도 현재 화면은 조절 가능
  }
  try{
    const ratios=JSON.parse(localStorage.getItem(key));
    if(Array.isArray(ratios) && ratios.length===columns.length &&
       ratios.every(n=>Number.isFinite(n) && n>0 && n<1) &&
       Math.abs(ratios.reduce((a,b)=>a+b)-1)<0.001)apply(ratios);
  }catch{}

  bars.forEach((bar,i)=>{
    let drag=null;
    function move(sizes,delta){
      const next=sizes.slice();
      const step=delta>0?1:-1;
      const grow=delta>0?i:i+1;
      let remaining=Math.abs(delta);
      // 맞닿은 열이 최소 폭에 도달하면 같은 쪽의 다음 열에서 남은 폭을 가져온다.
      for(let j=grow+step;columns[j] && remaining>0;j+=step){
        const minimum=parseFloat(getComputedStyle(columns[j]).minWidth);
        const shift=Math.min(remaining,sizes[j]-minimum);
        next[grow]+=shift;
        next[j]-=shift;
        remaining-=shift;
      }
      apply(next);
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
      if(bar.offsetWidth && widths().some((size,j)=>size!==drag.sizes[j]))save();
      drag=null;
      bar.classList.remove('dragging');
    };
    bar.ondblclick=()=>save(true);
    bar.onkeydown=event=>{
      if(event.key==='0')return save(true);
      if(event.key!=='ArrowLeft' && event.key!=='ArrowRight')return;
      event.preventDefault();
      move(widths(),event.key==='ArrowLeft'?-12:12);
      save();
    };
  });
  const resize=new ResizeObserver(()=>{
    if(!bars[0].offsetWidth)return;
    const sizes=widths();
    bars.forEach((bar,i)=>{
      const percent=Math.round(100*sizes.slice(0,i+1).reduce((a,b)=>a+b)/sizes.reduce((a,b)=>a+b));
      bar.setAttribute('aria-valuenow',percent);
      bar.setAttribute('aria-valuetext',Math.round(sizes[i])+'px');
    });
  });
  columns.forEach(column=>resize.observe(column));
}
