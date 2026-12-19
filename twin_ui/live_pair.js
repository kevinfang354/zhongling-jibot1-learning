/* Read-only, image-plane checks. Use one raw bitmap for BOTH objects.
 * An API box is only a consistency test; no old coordinate substitutes for a missing pixel.
 */
const LivePair = (() => {
  const dist=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
  const mid=([a,b])=>a.map((v,i)=>(v+b[i])/2);
  const inside=(p,x,y)=>p.every(([a,b],i)=>{
    const [c,d]=p[(i+1)%4]; return (c-a)*(y-b)-(d-b)*(x-a)>=0;
  });
  const signed=v=>v>0?"+"+v:v;
  const limits={"黄色":[19,35],"绿色":[35,88],"蓝色":[90,135],"红色":[0,10]};
  // Connected components within board bounds. Hue in OpenCV half-degrees.
  function detect(image,poly,color) {
    const {data,width:w,height:h}=image, mask=new Uint8Array(w*h), queue=new Int32Array(w*h);
    const [low,high]=limits[color]||[-2,-1];
    for(let i=0,k=0;i<w*h;i++,k+=4){
      const r=data[k],g=data[k+1],b=data[k+2],v=Math.max(r,g,b),d=v-Math.min(r,g,b);
      if(v<65||d*3<v)continue;
      const hue=(180+30*(v===r?(g-b)/d:v===g?2+(b-r)/d:4+(r-g)/d))%180;
      if(hue>=142&&hue<173.5&&d*255>=v*105&&v>=110)mask[i]=1;
      else if((hue>=low&&hue<=high)||(color==="红色"&&hue>=173.5))mask[i]=2;
    }
    const marks=[],blocks=[];
    for(let i=0;i<mask.length;i++){
      const type=mask[i];if(!type)continue;
      let head=0,n=1,x0=w,x1=0,y0=h,y1=0,sx=0,sy=0;
      queue[0]=i;mask[i]=0;
      while(head<n){
        const j=queue[head++],x=j%w,y=(j/w)|0;
        sx+=x;sy+=y;x0=Math.min(x,x0);x1=Math.max(x,x1);y0=Math.min(y,y0);y1=Math.max(y,y1);
        if(x&&mask[j-1]===type){mask[j-1]=0;queue[n++]=j-1;}
        if(x+1<w&&mask[j+1]===type){mask[j+1]=0;queue[n++]=j+1;}
        if(y&&mask[j-w]===type){mask[j-w]=0;queue[n++]=j-w;}
        if(y+1<h&&mask[j+w]===type){mask[j+w]=0;queue[n++]=j+w;}
      }
      const a=x1-x0+1,b=y1-y0+1,fill=n/(a*b),ratio=Math.min(a,b)/Math.max(a,b);
      if(n<11||!inside(poly,x0,y0)||!inside(poly,x1,y1)||!inside(poly,x0,y1)||!inside(poly,x1,y0))continue;
      if(type===1&&n<=300&&fill>=.53&&ratio>=.62)marks.push({p:[sx/n,sy/n],n});
      if(type===2&&n>=50&&ratio>=.56&&fill>=.43)blocks.push({p:[x0+a/2,y0+b/2],box:[x0,y0,a,b]});
    }
    let tips=null;
    if(marks.length===2){
      const sep=dist(marks[0].p,marks[1].p),r=marks[0].n/marks[1].n;
      if(sep>=9&&sep<=140&&r>=.5&&r<=2)tips=marks.map(m=>m.p);
    }
    return {blocks,tips,count:marks.length};
  }

  const signature=v=>JSON.stringify([v.camera,v.size,v.board?.vertices,v.color]);
  // Keep only two fixed 15×15 greyscale patches in RAM. Never learn a new patch from
  // a prediction: a checker or a passing hand must not become the new fingertip.
  function patch(image,x,y){
    const {width:w,height:h,data}=image;
    if(x<7||x>=w-7||y<7||y>=h-7)return null;
    const a=new Float32Array(225);
    let total=0,square=0,i=0;
    for(let j=y-7;j<=y+7;j++){
      let k=4*(j*w+x-7);
      for(let t=0;t<15;t++,k+=4){
        const g=(data[k]+2*data[k+1]+data[k+2])/4;
        a[i++]=g;total+=g;square+=g*g;
      }
    }
    const avg=total/i,energy=Math.sqrt(Math.max(0,square-total*avg));
    if(energy<15*12)return null;
    for(i=0;i<a.length;i++)a[i]=(a[i]-avg)/energy;
    return {a,avg,energy};
  }
  function locate(raw,model,point){
    const [x,y]=point,{width:w,data}=raw;
    const candidates=[];
    let best=-1,hit=null;
    for(let dy=-19;dy<=19;dy++)for(let dx=-19;dx<=19;dx++){
      const u=x+dx,v=y+dy;
      if(u<7||u>=w-7||v<7||v>=raw.height-7)continue;
      let sum=0,sum2=0,cross=0,i=0;
      for(let j=v-7;j<=v+7;j++){
        let k=(j*w+u-7)*4;
        for(let t=0;t<15;t++,k+=4){
          const g=(data[k]+2*data[k+1]+data[k+2])/4;
          sum+=g;sum2+=g*g;cross+=g*model.a[i++];
        }
      }
      const energy=Math.sqrt(Math.max(0,sum2-sum*sum/225));
      if(energy<model.energy*.58||energy>model.energy*1.65||Math.abs(sum/225-model.avg)>42)continue;
      const score=cross/energy;
      if(score>.64)candidates.push([u,v,score]);
      if(score>best){best=score;hit=[u,v];}
    }
    if(best<.78||dist(point,hit)>19||candidates.some(q=>q[2]>best-.075&&dist(q,hit)>4))return null;
    return hit;
  }

  class Manual {
    clear(){this.mode="off";this.model=null;this.pts=null;}
    lose(){if(this.mode==="tracking"){this.clear();this.mode="lost";}}
    start(v,raw,points,now){
      this.clear();
      if(!v.verified||!v.board||!v.frame)throw Error("等待棋盘核对通过。");
      const pts=points.map(p=>p.map(Math.round));
      if(pts.length!==2||pts.some(p=>!inside(v.board.vertices,...p))||
          dist(...pts)<12||dist(...pts)>140)throw Error("请在棋盘区域内各选一个指尖，两点间距 12～140 像素。");
      const model=pts.map(([x,y])=>patch(raw,x,y));
      if(model.some(p=>!p))throw Error("局部颜色太均匀，请改点靠指尖边缘、带反光或螺钉的部位。");
      if(pts.some((p,i)=>!locate(raw,model[i],p)))throw Error("附近有相似图案，请重新选择能区分的特征。");
      this.mode="tracking";this.key=signature(v);this.pts=pts;this.model=model;this.time=now;this.frame=v.frame;
    }
    track(v,raw,now){
      if(this.mode!=="tracking")return null;
      if(!v.verified||signature(v)!==this.key||now-this.time>500||v.frame<this.frame){
        this.lose();return null;
      }
      if(this.frame===v.frame)return this.pts;
      const next=this.pts.map((p,i)=>locate(raw,this.model[i],p));
      if(next.some(p=>!p||!inside(v.board.vertices,...p))||dist(...next)<12||dist(...next)>140||
          Math.abs(dist(...next)-dist(...this.pts))>10||
          next.some((p,i)=>dist(p,this.pts[i])>=dist(p,this.pts[1-i]))){
        this.lose();return null;
      }
      this.frame=v.frame;this.time=now;this.pts=next;return next;
    }
  }
  const manual=new Manual();
  manual.clear();

  class Tracker {
    reset(){this.key=null;this.frame=null;this.last=null;this.candidate=null;this.streak=0;this.since=0;this.width=null;}
    analyze(v,raw,now) {
      const board=v.board;
      if(!v.frame||!board||!v.verified||v.frame_age>250){
        manual.lose();this.reset();return {status:"棋盘待核对",reason:"等待清晰的棋盘画面"};
      }
      const key=signature(v)+manual.mode;
      if(key!==this.key||now-this.time>450||v.frame<this.frame){this.reset();this.key=key;}
      if(this.frame===v.frame&&this.last&&this.key===key)return this.last;
      this.frame=v.frame;this.time=now;
      const {blocks,tips:markers,count}=detect(raw,board.vertices,v.color);
      const auto=manual.mode==="off";
      const shape=auto && !markers && typeof JawShape!=="undefined" ? JawShape.lookup(raw,board.vertices):null;
      // Require two distinct consistent observations. Never fill in missing tips.
      const matched=shape && this.candidate && shape.tips.every((p,i)=>dist(p,this.candidate[i])<16);
      this.candidate=shape?.tips||null;
      const tips=auto?(markers||(matched?shape.tips:null)):manual.track(v,raw,now);
      const source=!auto?"手动":markers?"双标记":matched?"外形估计":"";
      const server=v.boxes?.[v.color]||[],target=v.target;
      const result={tips,source,count,center:tips?mid(tips):null,block:null,cell:null,delta:null,stable:false};
      const multi=server.length>1||blocks.length>1;
      if(target&&v.stable&&server.length===1&&blocks.length===1&&dist(target.center,blocks[0].p)<4){
        const [,,a,b]=blocks[0].box;
        const [,,c,d]=server[0];
        const same=Math.abs(a-c)<=Math.max(4,c*.18)&&Math.abs(b-d)<=Math.max(4,d*.18);
        const size=Math.sqrt(a*b);
        const clipped=this.width&&size<this.width*.80;
        if(same&&!clipped){
          result.block=blocks[0];result.cell=target.cell;
          if(!tips)this.width=size;
        }
      }
      if(!server.length&&!tips)this.width=null;
      if(manual.mode==="lost")result.reason="跟踪丢失，请重新标点";
      else if(!result.block){
        result.reason=multi?"同色物块不唯一":target?"物块变化或遮挡":"未见目标物块";
      }else if(!tips)result.reason=shape?"复核夹爪外形中":"未匹配双指，可手动标点";
      else{
        const [x,y,w,h]=result.block.box;
        if(tips.some(([a,b])=>a>=x&&a<x+w&&b>=y&&b<y+h))result.reason="指尖遮挡物块";
        else{
          const ds=result.block.p.map((value,i)=>value-result.center[i]);
          const last=this.last;
          const same=last?.delta&&last.source===source&&last.cell===result.cell&&dist(last.block.p,result.block.p)<=2.5&&
            last.tips.every(p=>tips.some(q=>dist(p,q)<=2.5));
          if(!same){this.streak=0;this.since=now;this.origin=tips;}
          this.streak++;
          if(!this.origin.every(p=>tips.some(q=>dist(p,q)<3))){this.streak=1;this.since=now;this.origin=tips;}
          result.delta=ds.map(n=>Math.round(n*10)/10);
          result.distance=Math.hypot(...ds);
          result.stable=this.streak>=3&&now-this.since>=150;
          result.reason=!result.stable?"跟踪中，等待停稳":result.distance<=3?"投影接近，未核验高度":"投影有偏差";
        }
      }
      if(!result.delta){this.streak=0;this.since=0;}
      if(tips)result.reason=source+" · "+result.reason;
      result.status=(result.cell?result.cell+" · ":"")+result.reason;
      this.last=result;return result;
    }
  }

  function create(){
    const c=document.createElement("canvas"),gc=c.getContext("2d",{willReadFrequently:true});
    const tracker=new Tracker();
    function read(v,frame,started){
      const now=performance.now(),age=now-started+(v.frame_age||0);
      if(!frame||age>400||v.size?.[0]!==frame.width||v.size[1]!==frame.height){
        tracker.reset();return null;
      }
      if(c.width!==frame.width||c.height!==frame.height){c.width=frame.width;c.height=frame.height;}
      gc.drawImage(frame,0,0);
      const res=tracker.analyze(v,gc.getImageData(0,0,c.width,c.height),now);
      res.until??=now+450-age;
      return res;
    }
    return {read,reset:()=>tracker.reset()};
  }
  const fresh=r=>r&&r.until>performance.now();
  function draw(ctx,r){
    if(!fresh(r))return;
    ctx.save();ctx.lineWidth=2;
    const cross=([x,y],color,size)=>{
      ctx.strokeStyle=color;ctx.beginPath();ctx.moveTo(x-size,y);ctx.lineTo(x+size,y);
      ctx.moveTo(x,y-size);ctx.lineTo(x,y+size);ctx.stroke();
    };
    if(r.block){
      ctx.strokeStyle="#ffcd47";ctx.strokeRect(...r.block.box);
      cross(r.block.p,"#ffe178",6);
    }
    if(r.tips){
      for(const p of r.tips){
        ctx.beginPath();ctx.arc(...p,8,0,2*Math.PI);ctx.strokeStyle="#ff8fd7";ctx.stroke();
      }
      ctx.setLineDash([3,4]);ctx.strokeStyle="#55ffdf";ctx.beginPath();
      ctx.moveTo(...r.tips[0]);ctx.lineTo(...r.tips[1]);ctx.stroke();ctx.setLineDash([]);
      cross(r.center,"#36ffda",7);
      if(r.delta&&r.distance>3){
        ctx.strokeStyle="#fff";ctx.beginPath();ctx.moveTo(...r.center);ctx.lineTo(...r.block.p);ctx.stroke();
      }
    }
    ctx.restore();
  }
  function text(r){
    if(!fresh(r))return "等待新画面";
    if(!r.delta)return r.status;
    return r.cell+" · "+r.source+" · "+(r.stable?"停稳":"跟踪")+" · 相差 "+r.distance.toFixed(1)+" px";
  }
  function panel(r){
    const show=fresh(r),id=name=>document.getElementById("lp"+name);
    const xy=p=>p?p.map(Math.round).join(", "):"—";
    id("Target").textContent=show&&r.block?r.cell+" · "+xy(r.block.p):"—";
    id("Tips").textContent=show?xy(r.center):"—";
    id("Delta").textContent=show&&r.delta?r.delta.map(signed).join(" / ")+" px":"—";
    id("Note").textContent=show?r.reason:"等待实时画面";
    id("Note").dataset.stable=String(!!(show&&r.stable));
  }
  return {create,Tracker,draw,fresh,text,panel,manual,signature};
})();
if(typeof module!=="undefined")module.exports=LivePair;
