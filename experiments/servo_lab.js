(() => {
  const el=id=>document.getElementById('lab'+id);
  const box=el('Box'), modes=['A','B','C','R','D'];
  let report=null, fetching=false, pending=0, running=false;
  const signed=n=>n>0?'+'+n:String(n);
  const disable=()=>modes.forEach(mode=>el(mode).disabled=true);
  function render(lab,s) {
    report=lab;
    const rows=lab.rows, last=rows.at(-1);
    const base=last?.repeat_of ? rows.find(r=>r.id===last.repeat_of) : rows.findLast(r=>r.mode==='A' && !r.reason);
    const first=[1499,2214,2218,823,1501,1224],tolerance=[24,18,18,30,24,60];
    const near=s.axes.every((a,i)=>a.ok && Math.abs(a.pulse-first[i])<=tolerance[i]);
    const active=s.playing || s.teaching || s.record_active;
    running=s.playing;
    const issue= !lab.ready ? lab.note : !s.connected || s.port!=='COM13' || s.ip_version!==2 ?
      '请连接 COM13，等待识别 IP2。' : active ? (s.playing?'正在复现，请保持净空':'请先结束示教') :
      !near ? '请先回默认姿态，等待六轴回读稳定。' : pending>Date.now() ? '请求已提交，请看运行日志。' : '';
    el('Status').textContent=issue || '已就绪 · 选择一组后确认';
    el('Note').textContent=lab.note;
    el('Rows').replaceChildren();
    for (const r of rows.slice().reverse()) {
      const tr=document.createElement('tr');
      const cells=[(r.repeat_of?'复测':r.mode)+'  '+r.time,signed(r.offset),signed(r.errors[2]),r.stalls.length,r.stall_ms,r.longest,r.valid+'/'+r.requests];
      for (const value of cells) {
        const td=document.createElement('td'); td.textContent=value; tr.appendChild(td);
      }
      if (r.reason) tr.style.color='#ffc077';
      tr.title=(r.reason || '有效')+' · 000–005 终差 P　'+r.errors.map(signed).join(' / ');
      el('Rows').appendChild(tr);
    }
    el('Compare').textContent=base && last && base!==last && !last.reason ?
      (last.repeat_of?'与上轮同档相比，':'与 A 相比，')+'疑停时长变化 '+signed(last.stall_ms-base.stall_ms)+' ms，终点绝对误差变化 '+
      signed(Math.abs(last.errors[2])-Math.abs(base.errors[2]))+' P。负值表示减少。' :
      '按固定运动窗口统计。连续至少 170 ms、参考变化 ≥8 P、回读极差 ≤1 P 记为疑停。';
    const pair=rows.filter(r=>lab.baseline?.includes(r.id));
    if (pair.length===2) {
      const lo=Math.min(...pair.map(r=>r.stall_ms)),hi=Math.max(...pair.map(r=>r.stall_ms));
      el('Compare').textContent='−8 P 两轮疑停累计 '+lo+'–'+hi+' ms。'+
        (last.mode==='D'?'本次 D 为 '+last.stall_ms+' ms。单轮只作初步对照。':'D 组只改 002 的分段时刻与中间目标，其他五轴保持原计划。');
    } else if (last?.mode==='D') el('Compare').textContent=last.reason || '本次 D 组未通过终点检查。';
    el('Detail').textContent=last ? '最近一组 · 六轴终差 P　'+last.errors.map(signed).join(' / ')+
      '　｜　002 指令 '+last.commands+' 条，最大采样间隔 '+last.max_gap+' ms。' : '';
    for (const mode of modes) el(mode).disabled=!!issue || (mode==='C' && !lab.offset);
    el('C').textContent='C 自适应'+(lab.offset?' '+signed(lab.offset)+' P':'');
    el('R').disabled=!!issue || !lab.repeat;
    el('D').disabled=!!issue || lab.phase_d!==-8;
    el('R').textContent='同档复测'+(lab.repeat?' '+signed(lab.repeat)+' P':'');
    if(lab.restore_c) el('R').textContent='复测原 C −8 P';
    if(last && Number.isFinite(last.sensitivity_ms) && last.sensitivity_ms!==last.stall_ms){
      el('Compare').textContent+=' 采样间隔阈值放宽到 170 ms 后为 '+last.sensitivity_ms+' ms，不能单凭累计值判定改善。';
    }
  }
  async function refresh(){
    if (!box.open || fetching) return;
    fetching=true;
    try {
      const [lab,s]=await Promise.all([api('/api/servo-lab'),api('/api/state')]);
      render(lab,s);
    } catch(e){ disable(); report=null; el('Status').textContent='连接异常，请检查服务。'; }
    finally {fetching=false;}
  }
  async function run(mode){
    if (!report || el(mode).disabled) return;
    const lab=report,offset=mode==='D'?lab.phase_d:mode==='R'?lab.repeat:mode==='C'?lab.offset:0;
    const message=offset?(mode==='R'?'同档复测，':'')+'002 末段补偿 '+signed(offset)+' P，发送终点 '+(1685+offset)+' P。':'002 不加终点补偿。';
    if(!confirm('执行一次 '+(mode==='R' && lab.restore_c?'原 C 组同档复测':mode+' 组真机实验')+'？'+message+
      '\n将先对齐起点，再运行约 25 秒，六轴及夹爪均可能运动。电脑中断时已下发指令可能继续。请确认夹爪空载、全程远离桌面和障碍物、手已移开且能随时断电。')) return;
    disable();pending=Date.now()+2000;
    try{
      await api('/api/servo-lab',{mode,offset,version:lab.rows.at(-1)?.id||'',confirmed:true,unloaded:true});
      box.close();toast('已请求 '+mode+' 组，请看运行日志。完成后重新打开 002 标定查看结果。','info',4600);
    }catch(e){pending=0;toast(e.message,'error');el('Status').textContent=e.message;}
  }
  el('Open').onclick=()=>{disable();box.showModal();refresh();};
  el('Close').onclick=()=>box.close();
  el('Stop').onclick=()=>{box.close();stopAll();};
  box.addEventListener('keydown',e=>{
    if(e.key==='Escape'){e.stopPropagation();e.preventDefault();box.close();if(running || state.playing)stopAll();}
  });
  modes.forEach(mode=>el(mode).onclick=()=>run(mode));
  setInterval(refresh,1050);
})();
