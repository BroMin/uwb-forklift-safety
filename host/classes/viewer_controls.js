//[1]: 캔버스 좌표에서 확대 중심과 드래그 위치 유지
class CanvasView {
  constructor(canvas, redraw, rotate=null){
    this.canvas=canvas;
    this.redraw=redraw;
    this.rotate=rotate;
    this.scale=1;
    this.dx=0;
    this.dy=0;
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
      if(!this.rotate?.(dx,dy,event)){
        this.dx+=dx;
        this.dy+=dy;
      }
      this.drag.position=[x,y];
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
      }else if(offsets[event.key]){
        this.dx+=offsets[event.key][0];
        this.dy+=offsets[event.key][1];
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
    const next=Math.max(.25,Math.min(32,this.scale*factor));
    const ratio=next/this.scale;
    this.dx=x-this.canvas.width/2-(x-this.canvas.width/2-this.dx)*ratio;
    this.dy=y-this.canvas.height/2-(y-this.canvas.height/2-this.dy)*ratio;
    this.scale=next;
  }

  reset(draw=true){
    this.scale=1;
    this.dx=0;
    this.dy=0;
    if(draw)this.redraw();
  }

  point(x,y){
    const cx=this.canvas.width/2,cy=this.canvas.height/2;
    return [cx+(x-cx)*this.scale+this.dx,cy+(y-cy)*this.scale+this.dy];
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
  for(let i=0;i<5;i++){
    const x=left+(right-left)*i/4;
    ctx.moveTo(x,top);ctx.lineTo(x,bottom);
    ctx.fillText(labelX(plot.valueX(x)),x,bottom+14);
  }
  ctx.stroke();
  ctx.textAlign='left';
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
