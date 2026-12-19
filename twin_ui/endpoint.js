(() => {
  const el=id=>document.getElementById(id), ui=id=>el("ec"+id);
  const canvas=ui("View"), ctx=canvas.getContext("2d");
  const active=()=>!el("checkWorkspace").hidden;
  const monitor=LivePair.create(),mini=el("lpMini"),toggle=el("lpToggle");
  const miniCanvas=el("lpMiniCanvas"),mc=miniCanvas.getContext("2d");
  const small=()=>!el("twinWorkspace").hidden&&toggle.getAttribute("aria-pressed")==="true";
  let live=null;
  let marking=false,marks=[],markAt=0;
  const select=el("lpSelect"),cancel=el("lpCancel"),help=el("lpHelp");
  const instructions=help.textContent;
  function trackingUI(){
    const mode=LivePair.manual.mode;
    select.disabled=busy||!!shot||marking||!latest?.verified||!LivePair.fresh(live);
    cancel.disabled=busy||(!marking&&mode==="off");
    select.textContent=mode==="off"?"点选两个指尖":"重新标点";
    cancel.textContent=marking?"取消标点":"清除跟踪";
    if(!marking)help.textContent=mode==="lost"?"跟踪已暂停。等两个指尖清楚入镜，重新标点。":
      mode==="tracking"?"手动标点跟踪中。粉圈应始终落在指尖上，偏离就重新标点。下方静态采集会结束实时跟踪。":instructions;
  }
  select.onclick=()=>{
    if(!image||!latest?.verified||!LivePair.fresh(live)||busy||shot)return;
    generation++;marking=true;marks=[];markAt=performance.now();
    LivePair.manual.clear();monitor.reset();live=null;LivePair.panel(null);
    ui("Mode").textContent="已冻结 · 手动标点";ui("Status").textContent="请保持机械臂静止";
    help.textContent="先点左侧指尖。尽量选在指尖轮廓附近，避开棋盘格。";
    say("请在画面中点第一个指尖。");draw();buttons();
  };
  cancel.onclick=()=>{LivePair.manual.clear();clear();};
  function mark(p){
    if(performance.now()-markAt>30000){clear();say("定格超过 30 秒，请重新标点。",true);return;}
    marks.push(p);draw();
    if(marks.length===1){help.textContent="再点另一侧指尖相同的部位。";say("请点第二个指尖。");return;}
    try{
      ctx.drawImage(image,0,0);
      const raw=ctx.getImageData(0,0,canvas.width,canvas.height);
      LivePair.manual.start(latest,raw,marks,performance.now());
      clear();say("两个点已记录。恢复实时画面，等粉圈跟上指尖。");
    }catch(e){marks=[];draw();help.textContent=e.message;say("请重新点选两个指尖。",true);}
  }
  function hideLive(){
    live=null;monitor.reset();mini.hidden=true;LivePair.panel(null);
    if(!shot){image?.close();image=null;ctx.clearRect(0,0,canvas.width,canvas.height);}
  }
  toggle.onclick=()=>{
    const on=toggle.getAttribute("aria-pressed")!=="true";
    toggle.setAttribute("aria-pressed",String(on));toggle.textContent=on?"收起相机小窗":"显示相机小窗";
    if(!on){LivePair.manual.lose();hideLive();}
  };
  mini.onclick=()=>el("checkTab").click();
  let shot=null, image=null, dots=[], manual=false, busy=false, sealed=false;
  let latest=null, block=null, generation=0;
  const sign=n=>n>0?"+"+n:String(n);
  const vector=a=>a.map(sign).join(" / ");
  const mid=pts=>pts[0].map((v,i)=>(v+pts[1][i])/2);
  const say=(s,bad=false)=>{ui("Prompt").textContent=s;ui("Prompt").style.color=bad?"#ffc275":"";};
  function buttons(){
    trackingUI();
    ui("Ref").disabled=busy||sealed||!shot?.near||dots.length!==2;
    ui("Compare").disabled=busy||sealed||!shot?.ref||dots.length!==2;
    ui("Capture").disabled=busy||marking||!LivePair.fresh(live)||!latest?.verified||!latest?.frame||latest.busy;
    ui("Target").disabled=busy||marking||!!shot||(!block&&(!latest?.stable||!latest?.target||!live?.block));
    ui("Target").textContent=block?"清除物块标记":"记住物块位置";
    ui("Camera").hidden=Boolean(latest?.frame);
    ui("Live").disabled=busy||!shot;
  }
  function draw(){
    ctx.clearRect(0,0,canvas.width,canvas.height);
    if(!image)return;
    ctx.drawImage(image,0,0);
    ctx.lineWidth=2;
    if(marking){
      for(const p of marks){ctx.beginPath();ctx.arc(...p,8,0,2*Math.PI);ctx.strokeStyle="#ff83df";ctx.stroke();}
      return;
    }
    if(!shot){
      LivePair.draw(ctx,live);LivePair.panel(live);
      if(small()&&LivePair.fresh(live)){
        mini.hidden=false;
        mc.drawImage(canvas,0,0,miniCanvas.width,miniCanvas.height);
        el("lpMiniStatus").textContent=LivePair.text(live);
      }
    }
    if(block&&active()){
      const [x,y]=block.center;
      ctx.save();ctx.setLineDash([3,4]);ctx.strokeStyle="#ff9433";ctx.strokeRect(x-12,y-12,24,24);
      ctx.fillStyle="#ff9433";ctx.font="bold 12px sans-serif";ctx.fillText("历史",x+14,y-4);ctx.restore();
    }
    const ref=shot?.ref?.dots;
    function circle([x,y],r,color){
      ctx.strokeStyle=color;ctx.beginPath();ctx.arc(x,y,r,0,2*Math.PI);ctx.stroke();
    }
    if(ref){
      ref.forEach(p=>circle(p,9,"#00ffe2"));circle(mid(ref),6,"#00ffe2");
      if(dots.length===2){
        ctx.setLineDash([3,3]);ctx.beginPath();ctx.moveTo(...mid(ref));ctx.lineTo(...mid(dots));ctx.stroke();ctx.setLineDash([]);
      }
    }
    dots.forEach(p=>circle(p,6,"#ffdc41"));
    if(dots.length===2)circle(mid(dots),3,"#ffdc41");
  }
  function table(){
    ui("Rows").replaceChildren();
    ui("Jaw").hidden=true;
    if(!shot)return;
    const closed=state.settings?.jaw?.closed,opened=state.settings?.jaw?.open;
    if(Number.isFinite(closed)&&Number.isFinite(opened)&&(shot.taught[5]-closed)*(closed-opened)>0){
      ui("Jaw").hidden=false;
      ui("Jaw").textContent="005 示教终点 "+shot.taught[5]+" P 超过配置的闭合值 "+closed+" P。请先核对开合标定，暂不回放。";
    }
    shot.p.forEach((p,i)=>{
      const row=document.createElement("tr");
      for(const v of ["00"+i,shot.taught[i],shot.ref?.p[i]??"—",p,sign(p-shot.taught[i])]){
        const td=document.createElement("td");td.textContent=v;row.append(td);
      }
      ui("Rows").append(row);
    });
    ui("Track").textContent=shot.count+" 点 · "+shot.track.slice(0,8)+" · 最大采样时差 "+shot.skew+" ms · "+
      (shot.ref?"参考 "+shot.ref.time:"未保存参考");
  }
  function clear(){
    marking=false;marks=[];
    generation++; shot=null;sealed=false;manual=false;dots=[];image?.close();image=null;
    hideLive();el("lpPanel").hidden=false;
    ui("Legend").textContent="黄框 · 物块　粉圈 · 指尖　青十字 · 夹爪中点";
    toggle.hidden=el("twinWorkspace").hidden;
    ui("Mode").textContent="顶视相机 · 实时";ui("Track").textContent="";
    ui("Export").hidden=true;ui("Export").onclick=null;
    ui("Result").textContent="仅保存本次会话内的参考坐标和读数，不保存照片。";
    table();draw();buttons();say("停稳后采集。手动标点或核对自动识别的两个黄点。");
  }
  function dropBlock(){
    block=null;ui("Object").textContent="可选。夹爪遮挡前记住方块，橙框仅供目视核对。";
  }
  async function refresh(){
    if((active()||small())&&!busy&&!marking&&!document.hidden){
      const g=generation,start=performance.now();
      try{
        const response=await fetch("/api/vision",{cache:"no-store",signal:AbortSignal.timeout(1250)});
        if(!response.ok)throw Error("相机状态不可用");
        const v=await response.json();
        if(g!==generation||(!active()&&!small())||busy)return;
        latest=v;
        ui("Status").textContent=shot?"定格数据 · 非实时":!v.frame?v.message:!v.verified?"等待棋盘核对":
          v.board.columns+" × "+v.board.rows+"  ·  "+(v.placement_ok?"已核实四点":"四点未核实"+(v.drift_px>3?" · 棋盘偏移 "+v.drift_px+" px":""))+"  ·  "+
          (v.stable&&v.target?v.color+" "+v.target.cell:"无稳定物块");
        if(block&&(!v.verified||v.camera!==block.camera||v.color!==block.color||!v.board||v.board.vertices.some(([x,y],i)=>
          Math.hypot(x-block.vertices[i][0],y-block.vertices[i][1])>2)||performance.now()>block.expiry||
          (v.stable&&v.target&&Math.hypot(...v.target.center.map((p,i)=>p-block.center[i]))>4)))dropBlock();
        if(!shot){
          if(v.frame){
            const response=await fetch("/vision/frame",{cache:"no-store",signal:AbortSignal.timeout(900)});
            if(!response.ok)throw Error("没有新画面");
            const frame=await createImageBitmap(await response.blob());
            if(g!==generation||(!active()&&!small())||busy||shot||document.hidden){frame.close();return;}
            live=monitor.read(v,frame,start);
            if(!LivePair.fresh(live)){frame.close();LivePair.manual.lose();hideLive();buttons();return;}
            image?.close();image=frame;canvas.width=image.width;canvas.height=image.height;
          }else{LivePair.manual.lose();hideLive();}
        }
        draw();buttons();
      }catch(e){
        if(g===generation&&!busy){latest=null;dropBlock();LivePair.manual.lose();hideLive();draw();buttons();ui("Status").textContent="相机或服务暂不可用";}
      }
    }
  }
  setInterval(()=>{
    if(marking&&performance.now()-markAt>30000){clear();say("标点时间已过，请重新点选。",true);}
    if(live&&(!LivePair.fresh(live)||document.hidden)){
      LivePair.manual.lose();
      hideLive();latest=null;buttons();ui("Status").textContent="等待新画面";
    }
  },80);
  async function refreshLoop(){
    try {await refresh();} finally {setTimeout(refreshLoop,latest?.frame&&!shot?65:360);}
  }
  function enter(){
    if(busy)return;
    el("twinTab").click();
    el("twinWorkspace").hidden=true;el("twinTab").classList.remove("active");
    el("twinTab").setAttribute("aria-pressed","false");
    el("checkWorkspace").hidden=false;el("checkTab").classList.add("active");
    el("checkTab").setAttribute("aria-pressed","true");
    history.replaceState(null,"","#verify");clear();
  }
  for(const name of ["visionTab","twinTab"])el(name).addEventListener("click",()=>{
    el("checkWorkspace").hidden=true;el("checkTab").classList.remove("active");
    el("checkTab").setAttribute("aria-pressed","false");clear();
  });
  el("checkTab").onclick=enter;
  ui("Live").onclick=clear;
  ui("Camera").onclick=async()=>{
    try{await api("/api/vision/camera",{enabled:true,index:null});say("正在打开得力相机…");}
    catch(e){say(e.message,true);}
  };
  ui("Target").onclick=()=>{
    if(block)dropBlock();
    else if(latest?.stable&&latest.target){
      block={center:latest.target.center,vertices:latest.board.vertices,camera:latest.camera,color:latest.color,expiry:performance.now()+120000};
      ui("Object").textContent="已记住 "+latest.color+" "+latest.target.cell+" · 橙框是历史位置，有效 2 分钟，仅供目视。";
    }
    draw();buttons();
  };
  function pixel(e){
    const r=canvas.getBoundingClientRect();
    return [(e.clientX-r.left)*canvas.width/r.width,(e.clientY-r.top)*canvas.height/r.height];
  }
  canvas.onpointermove=e=>{
    if(!marking||!image)return;
    const [x,y]=pixel(e).map(Math.round);
    draw();
    const u=x<canvas.width/2?x+85:x-85,v=Math.max(61,Math.min(canvas.height-61,y));
    ctx.save();ctx.beginPath();ctx.arc(u,v,56,0,Math.PI*2);ctx.clip();
    ctx.fillStyle="#0b1623";ctx.fillRect(u-56,v-56,112,112);
    ctx.imageSmoothingEnabled=false;
    ctx.drawImage(image,x-14,y-14,29,29,u-58,v-58,116,116);
    ctx.strokeStyle="#6dffdf";ctx.lineWidth=1.5;ctx.stroke();ctx.beginPath();
    for(const s of [-1,1]){
      ctx.moveTo(u+3*s,v);ctx.lineTo(u+18*s,v);
      ctx.moveTo(u,v+3*s);ctx.lineTo(u,v+18*s);
    }
    ctx.stroke();ctx.restore();
  };
  canvas.onpointerleave=()=>{if(marking)draw();};
  canvas.onclick=e=>{
    const p=pixel(e);
    if(marking){mark(p);return;}
    if(!shot||busy||sealed)return;
    if(dots.length===2)dots=[];
    manual=true;
    dots.push(p);
    say(dots.length===1?"再点另一侧指尖相同位置。":"请核对黄点。点错可重新选择。");
    draw();buttons();
  };
  async function measure(action){
    if(busy)return;
    if(action==="reference"&&!confirm("确认黄点在两侧指尖，且当前是正确的示教终点？本次服务内旧参考将被替换。"))return;
    if(action==="compare"&&!confirm("请确认四点、相机与棋盘未移动，姿态一致。仅测量与预览，不下发动作。"))return;
    if(action==="capture"){LivePair.manual.clear();clear();}
    busy=true;const g=++generation;buttons();say(action==="capture"?"采集中，请保持静止约 2 秒…":"正在核对…");
    try{
      const r=await api("/api/endpoint-check",{action,token:shot?.token,dots:manual?dots:null,confirmed:action==="compare"});
      if(g!==generation||!active())return;
      if(action==="capture"){
        const bitmap=await createImageBitmap(await (await fetch("data:image/jpeg;base64,"+r.image)).blob());
        if(g!==generation||!active()){bitmap.close();return;}
        image=bitmap;canvas.width=image.width;canvas.height=image.height;
        delete r.image;shot=r;dots=r.dots||[];
        el("lpPanel").hidden=true;ui("Legend").textContent="青圈 · 示教参考　黄点 · 当前指尖　虚线 · 偏差";
        ui("Mode").textContent="已定格 · "+shot.time;
        say(dots.length===2?"请核对黄点。若识别有误可重新点选。":"在定格画面依次点两个指尖。");
        ui("Result").textContent=shot.ref?(!shot.complete||shot.complete<=shot.ref.taken?"未检测到参考之后的完整回放，本次只能对比静态位置。":"请核对标记后点「与参考对比」。"):!shot.near?"当前离示教终点较远，禁止作为参考。":"确认示教位置正确后点「保存示教参考」。";
      }else{
        sealed=true;shot.ref=r.ref;
        if(action==="reference"){
          say("参考已保存 · "+r.ref.time+"。复现后重新采集。");
          ui("Result").textContent="参考保留在本次服务内，切换到数字孪生不会丢失。更换轨迹或重新开相机后须重新采集。";
        }else{
          say(r.reason,!r.preview);
          const lines=["当前 − 参考（右 / 下） "+vector(r.px)+" px",
            "模型相对参考 XYZ  "+vector(r.relative_fk)+" mm","模型相对示教 XYZ  "+vector(r.taught_fk)+" mm"];
          if(r.vision_xy)lines.push("视觉近似 XY  "+vector(r.vision_xy)+" mm");
          if(r.preview)lines.push("预览 ΔP（000–005） "+vector(r.preview.delta_p),"预计 ΔXYZ  "+vector(r.preview.model_step)+" mm");
          else lines.push("未生成调整量");
          ui("Result").textContent=lines.join("\n");
          const record=JSON.stringify({captured:new Date().toISOString(),track:shot.track,taught:shot.taught,
            reference:{p:shot.ref.p,dots:shot.ref.dots,time:shot.ref.time,auto:shot.ref.auto,skew_ms:shot.ref.skew},
            observed:{p:shot.p,dots,time:shot.time,auto:!manual,skew_ms:shot.skew},
            error_p:r.errors,shift_px:r.px,fk_vs_ref_mm:r.relative_fk,fk_vs_teach_mm:r.taught_fk,
            estimated_xy_mm:r.vision_xy,note:r.reason,simulation_only:r.preview},null,2);
          ui("Export").hidden=false;
          ui("Export").onclick=()=>{
            const a=document.createElement("a");
            a.href=URL.createObjectURL(new Blob([record],{type:"application/json"}));
            a.download="终点复核-"+shot.track.slice(0,8)+"-"+Date.now()+".json";a.click();
            setTimeout(()=>URL.revokeObjectURL(a.href),1000);
          };
        }
      }
      table();draw();
    }catch(e){if(g===generation)say(e.message,true);}
    finally{busy=false;buttons();}
  }
  ui("Capture").onclick=()=>measure("capture");
  ui("Ref").onclick=()=>measure("reference");
  ui("Compare").onclick=()=>measure("compare");
  if(location.hash==="#verify")enter();
  toggle.hidden=el("twinWorkspace").hidden;
  refreshLoop();
})();
