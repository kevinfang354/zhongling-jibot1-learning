"""Offline-capable, trajectory-specific, run-to-run elbow calibration. No serial I/O."""
from pathlib import Path
import hashlib
import json
import time
from functools import lru_cache
import numpy as np
import native_replay as native
import teach_motion

TRACK = "3d59498b077a3c7969e6ae3c32995993cc379ad56fbd9f5822b29b9bfb1a582b"
ROOT = Path(__file__).resolve().parent / "servo_trials" / TRACK[:12]
LIMIT = 12
STEP = 4

def matches(raw):
    return len(raw)==99 and hashlib.sha256(json.dumps(raw,separators=(',',':')).encode()).hexdigest()==TRACK

def _fit(t,y):
    # Minimise commands first, then knot SSE. Never bridge a hold or a reversal.
    m=len(y)
    choices=[[int(p)] for p in y]
    for k in range(1,m-1):
        if (y[k]-y[k-1])*(y[k+1]-y[k])>0:
            choices[k]=range(max(500,y[k]-4),min(2500,y[k]+4)+1)
    best=[{} for _ in range(m)]
    best[0][int(y[0])]=(0,0.,[(0,int(y[0]))])
    for k in range(1,m):
        for i in range(k-1,-1,-1):
            dt=int(t[k]-t[i])
            if dt>native.MAX_RAMP_MS: break
            diff=np.diff(y[i:k+1])
            if k>i+1 and not (np.all(diff>0) or np.all(diff<0)): break
            for a,(num,cost,path) in best[i].items():
                for b in choices[k]:
                    if np.sign(b-a)!=np.sign(y[k]-y[i]) or abs(b-a)*1000>dt*teach_motion.RATE[2]: continue
                    err=a+(b-a)*(t[i:k+1]-t[i])/dt-y[i:k+1]
                    if abs(err).max()>4.000001: continue
                    option=num+int(a!=b),cost+float(err[1:]@err[1:]),path+[(k,int(b))]
                    if b not in best[k] or best[k][b]>option: best[k][b]=option
    if y[-1] not in best[-1]: raise ValueError("找不到可行肘轴计划")
    return best[-1][y[-1]][2]

def _phase_d(raw,offset):
    # Fixed solution computed offline by fit.py for exactly TRACK and -8 P.
    # All times include the original 30 ms offset for the group lane.
    if type(offset)!=int or offset!=-8:
        raise ValueError("D 组仅可保持 −8 P")
    points,baseline=plan(raw,'C',offset)
    old=[(at,p,d) for at,g in baseline for j,p,d in g if j==2 and 12172<=at<17020]
    if old!=[(12172,1970,294),(12466,1854,1210),(13676,1792,973),
            (14649,1741,1200),(15849,1676,1171)]:
        raise ValueError("已标定时序发生变化，取消 D 组")
    tt=np.array([12237,13582,14352,15702,17020])
    pp=np.array([1988,1865,1807,1747,1676])
    samples,poses=map(np.asarray,zip(*points))
    samples=samples+native.BASE_LEAD_MS
    oldt=np.r_[[x[0] for x in old],17020]
    oldp=np.r_[1988,[x[1] for x in old]]
    # Piecewise linear differences reach their extrema at the union of all knots.
    keys=np.unique(np.r_[tt,oldt,samples[(samples>=12172)&(samples<=17020)]])
    proposed=np.interp(keys,tt,pp)
    original=np.interp(keys,samples,poses[:,2])+offset*np.clip((keys-15849)/1171,0,1)
    dt=np.diff(tt)
    v=np.r_[0,1000*np.diff(pp)/dt,0]
    span=(np.r_[0,dt]+np.r_[dt,0])/2000.
    if (np.max(abs(proposed-original))>4 or np.max(abs(proposed-np.interp(keys,oldt,oldp)))>4
            or np.any(np.diff(pp)>=0) or min(dt)<120 or max(dt)>native.MAX_RAMP_MS
            or max(abs(v))>teach_motion.RATE[2] or max(abs(np.diff(v)/span))>teach_motion.ACCEL[2]):
        raise ValueError("D 组不符合轨迹或速度约束")
    grouped={a:[c for c in g if c[0]!=2 or not 12172<=a<17020] for a,g in baseline}
    for a,b,d in zip(tt,pp[1:],dt):
        grouped.setdefault(int(a),[]).append((2,int(b),int(d)))
    events=sorted((a,sorted(g)) for a,g in grouped.items() if g)
    if any(b[0]-a[0]<native.BASE_LEAD_MS for a,b in zip(events,events[1:])) or any(
            len(g)>1 and g[0][0]==0 for a,g in events):
        raise ValueError("D 组总线时间冲突")
    return points,events

def plan(raw,mode,offset=0):
    if mode=='D': return _phase_d(raw,offset)
    if not matches(raw) or mode not in ('A','B','C'):
        raise ValueError("仅适用于 12 月 14 日的原始 99 点轨迹")
    if type(offset)!=int or not -LIMIT<=offset<=0 or (mode=='C')!=(offset<0):
        raise ValueError("补偿档位不合规")
    points,events=native.plan(raw)
    if mode=='A': return points,events
    t,q=map(np.asarray,zip(*points))
    y=q[:,2]
    path=_fit(t,y)
    ii,pp=map(np.asarray,zip(*path))
    tt=t[ii]
    if np.max(abs(np.interp(t,tt,pp)-y))>4.000001:
        raise ValueError("分段误差超过 4 P")
    # Only shift the end of the last substantial descending ramp and its hold.
    # Keep the original target in points for endpoint evaluation.
    last=np.flatnonzero(np.diff(pp)<-20)[-1]+1
    if tt[last]!=16990 or pp[last]!=1684 or pp[-1]!=1685:
        raise ValueError("末段结构已变化，请重新标定")
    original=pp.copy()
    pp[last:]+=offset
    dt=np.diff(tt)/1000.
    v=np.pad(np.diff(pp)/dt,(1,1))
    if (min(pp)<500 or max(pp)>2500 or np.any(np.sign(np.diff(original))!=np.sign(np.diff(pp)))
        or abs(v).max()>teach_motion.RATE[2] or
        abs(np.diff(v)/((np.r_[0,dt]+np.r_[dt,0])*.5)).max()>teach_motion.ACCEL[2]):
        raise ValueError("补偿超出关节约束")
    groups={at:[c for c in group if c[0]!=2] for at,group in events}
    for k in range(len(tt)-1):
        if pp[k]==pp[k+1]: continue
        duration=int(tt[k+1]-tt[k])
        if not 120<=duration<=native.MAX_RAMP_MS: raise ValueError("肘轴时长超限")
        groups.setdefault(int(tt[k]+native.BASE_LEAD_MS),[]).append((2,int(pp[k+1]),duration))
    events=sorted((at,sorted(g)) for at,g in groups.items() if g)
    if (any(b[0]-a[0]<native.BASE_LEAD_MS for a,b in zip(events,events[1:]))
        or any(len(g)>1 and g[0][0]==0 for _,g in events)):
        raise ValueError("总线间隔不足")
    return points,events

def metrics(raw,trace,max_interval_ms=125):
    # Fixed A/B/C evaluation clock; the reference is NOT shifted by compensation.
    points,_=native.plan(raw)
    t,q=map(np.asarray,zip(*points))
    ref=lambda ms: float(np.interp(ms,t+native.BASE_LEAD_MS,q[:,2]))
    reads=[(ms,p) for ms,k,j,p,_ in trace if k=='read' and j==2]
    valid=[(ms,p) for ms,p in reads if p is not None]
    windows=[(8551,10803),(12172,17020)]
    intervals=[]
    errors=[]
    maxgap=0
    for lo,hi in windows:
        members=[(ms,p) for ms,p in reads if lo<=ms<=hi]
        times=[lo]+[ms for ms,p in members if p is not None]+[hi]
        maxgap=max(maxgap,max(np.diff(times)))
        run=[]
        for ms,p in members:
            if p is None:
                run=[]
                continue
            errors.append(abs(p-ref(ms)))
            if run and ms-run[-1][0]>max_interval_ms: run=[]
            run.append((ms,p))
            while max(x[1] for x in run)-min(x[1] for x in run)>1: run.pop(0)
            start=run[0][0]
            if len(run)>=4 and ms-start>=170 and ref(start)-ref(ms)>=8:
                if intervals and start<=intervals[-1][1]:
                    intervals[-1][1]=ms
                else: intervals.append([start,ms])
    return dict(valid=len(valid),requests=len(reads),windows_n=len(errors),max_gap=int(maxgap),
                p90=round(float(np.percentile(errors,90)),1) if errors else None,
                stalls=intervals,stall_ms=sum(b-a for a,b in intervals),
                longest=max([b-a for a,b in intervals] or [0]))

def result(raw,trace,mode,offset,errors,span,start,late):
    points,events=plan(raw,mode,offset)
    expected=[(ms,j,p,d) for ms,g in events for j,p,d in g]
    sent=[(ms,j,p,d) for ms,k,j,p,d in trace if k=='target']
    if len(expected)!=len(sent) or any(a[1:]!=b[1:] or abs(a[0]-b[0])>35 for a,b in zip(expected,sent)):
        raise ValueError("实际发令与计划不一致，拒绝学习")
    m=metrics(raw,trace)
    reasons=[]
    if m['max_gap']>400 or m['windows_n']<45 or m['valid']<.97*m['requests']:
        reasons.append("肘轴有效采样不足")
    if max(span)>4 or abs(start[2])>8 or late>35: reasons.append("起点、终点稳定性或调度异常")
    if any(abs(e)>tol for e,tol in zip(errors,[24,18,40,30,24,60])): reasons.append("终点偏差过大")
    tail=[p for ms,k,j,p,_ in trace if k=='read' and j==2 and p is not None and 19500<=ms<24500]
    if len(tail)<20 or max(tail)-min(tail)>5 or abs(np.median(tail)-points[-1][1][2]-errors[2])>6:
        reasons.append("保持段与终点不一致")
    return dict(track=TRACK,mode=mode,offset=offset,errors=errors,span=span,start=start,
                sensitivity_ms=metrics(raw,trace,170)['stall_ms'],
                late=late,reason='，'.join(reasons),commands=sum(j==2 for _,j,_,_ in sent),**m)

def advise(rows):
    # Only enable learning after the same trend in independent A and B runs.
    if not rows: return 0,"先运行 A 原长段"
    row=rows[-1]
    if row['reason']: return 0,row['reason']+"，重新做 A"
    if row['mode']=='D':
        return 0,f"D 组已保存，002 终差 {row['errors'][2]:+d} P。补偿保持 −8 P，不自动加量"
    if row.get('repeat_of'):
        prev=next((r for r in reversed(rows[:-1]) if r.get('id')==row['repeat_of']),None)
        if not prev or prev['id']!=row['repeat_of'] or prev['offset']!=row['offset']:
            return 0,"复测记录不一致，暂停追加"
        return 0,f"同档复测 {row['offset']} P · 002 终差 {prev['errors'][2]:+d} → {row['errors'][2]:+d} P，暂停加量"
    if row['mode']=='A': return 0,"下一步做 B 减段，保持负载和起点一致"
    base=next((r for r in reversed(rows) if r['mode']=='A'),None)
    err=row['errors'][2]
    if not base or base['reason'] or base['errors'][2]<=6: return 0,"缺少稳定正偏差基线，请重做 A"
    if row['mode']=='B' and abs(err-base['errors'][2])>8: return 0,"两组偏差不一致，暂停补偿"
    if err<=6: return 0,"已接近目标或误差换向，不再追加"
    if row['mode']=='C':
        prev=rows[-2] if len(rows)>1 else None
        if not prev or prev['reason'] or prev['errors'][2]-err<2:
            return 0,"补偿改善不足 2 P，请重做无补偿 B"
    if row['offset']<=-LIMIT: return 0,"已到补偿上限，暂停追加"
    offset=max(-LIMIT,row['offset']-min(STEP,round(err*.35)))
    return offset,f"下次 C 在末段渐入 {offset} P，仅本次确认后执行"

def history():
    path=ROOT/'index.json'
    if not path.exists(): return []
    rows=json.loads(path.read_text(encoding='utf8'))
    if not isinstance(rows,list) or any(r['track']!=TRACK or r['mode'] not in ('A','B','C','D')
        or type(r['offset'])!=int or not -LIMIT<=r['offset']<=0 or len(r['errors'])!=6 for r in rows):
        raise ValueError("标定记录不匹配")
    return rows

def repeat_offset(rows):
    if not rows: return 0
    last=rows[-1]
    if last['mode']!='C' or last['reason'] or not -LIMIT<=last['offset']<0:
        return 0
    return last['offset']

def paired_baseline(rows):
    if rows and rows[-1]['mode']=='D':
        if rows[-1]['reason']: return []
        rows=rows[:-1]
    if len(rows)<2: return []
    pair=rows[-2:]
    if not all(r['mode']=='C' and r['offset']==-8 and not r['reason'] and
               abs(r['errors'][2])<=18 for r in pair): return []
    if pair[1].get('repeat_of')!=pair[0]['id']: return []
    return [r['id'] for r in pair]

@lru_cache(maxsize=8)
def gap_check(root,ident):
    if not str(ident).isdigit(): return None
    try:
        z=json.loads((root/(str(ident)+'.json')).read_text(encoding='utf8'))
        if matches(z['recording']) and z['summary']['id']==ident:
            return metrics(z['recording'],z['trace'],170)['stall_ms']
    except (OSError,ValueError,KeyError,TypeError,IndexError):
        pass
    return None

def status(raw):
    if not matches(raw): return dict(ready=False,rows=[],offset=0,note="轨迹已更换，99 点标定已隔离")
    try:
        rows=history()
        offset,note=advise(rows)
        ids=paired_baseline(rows)
        if rows and 'sensitivity_ms' not in rows[-1]:
            rows[-1]['sensitivity_ms']=gap_check(ROOT,rows[-1]['id'])
        fallback=bool(ids and rows[-1]['mode']=='D')
        if fallback: note+="。同档复测可回到先前的 C 组时序"
        return dict(ready=True,rows=rows[-8:],offset=offset,note=note,repeat=-8 if fallback else repeat_offset(rows),
                    restore_c=fallback,
                    baseline=ids,phase_d=-8 if ids and rows[-1]['mode']=='C' else 0)
    except (OSError,ValueError,TypeError,KeyError,IndexError):
        return dict(ready=False,rows=[],offset=0,note="标定记录损坏，已禁用实验")

def save(row,trace,checks,raw):
    ROOT.mkdir(parents=True,exist_ok=True)
    rows=history()
    row['id']=str(time.time_ns())
    row.setdefault('time',time.strftime('%H:%M:%S'))
    def write(name,content):
        tmp=ROOT/(name+'.tmp')
        tmp.write_text(json.dumps(content,ensure_ascii=False),encoding='utf8')
        tmp.replace(ROOT/name)
    write(row['id']+'.json',dict(summary=row,trace=trace,checks=checks,recording=raw))
    write('index.json',rows+[row])



def approved_plan(raw, trial):
    profile, shift, version = trial
    current = status(raw)
    if (not current['ready'] or (current['rows'][-1]['id'] if current['rows'] else '') != version
            or (profile == 'C' and (not shift or shift != current['offset']))
            or (profile == 'D' and (shift != -8 or current.get('phase_d') != -8))
            or (profile == 'R' and (not shift or shift != current.get('repeat')))):
        raise ValueError("旧实验数据已更新或不满足补偿条件")
    return plan(raw, 'C' if profile == 'R' else profile, shift)
