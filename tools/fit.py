"""Astra D/fit.py。仅供 TRACK 匹配的 99 点 −8 P 离线拟合，禁止接入控制。"""
import numpy as np,sys,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from experiments import servo_lab as lab
from pathlib import Path
raw=json.loads((ROOT/'servo_fixture99.json').read_text())['points']
if not lab.matches(raw): raise ValueError('TRACK 不匹配')
pts,cs=lab.plan(raw,'C',-8)
t,p=map(np.asarray,zip(*pts))
t+=30
old=np.array([(a,b,d) for a,g in cs for j,b,d in g if j==2 and 12172<=a<17020])
ot=np.r_[old[:,0],17020];oy=np.r_[1988,old[:,1]]
others=np.array([a for a,g in cs if any(j!=2 for j,b,d in g)])
def test():
    u=np.unique(np.r_[ot,t[(t>=12172)&(t<=17020)]])
    def ref(ts):
        return np.column_stack([np.interp(ts,t,p[:,2])-np.clip((ts-15849)*8/1171,0,8),np.interp(ts,ot,oy)])
    paths=[(0.,0.,[(12172,1988)])]
    # total 4 ramps plus <=60 ms start hold
    for k,time in enumerate([np.arange(12172,12238,1),np.arange(12970,13589,4),np.arange(14320,14941,4),np.arange(15670,16291,4),np.array([17020])]):
        if k==0:
            paths=[(0,0,[(at,1988)]) for at in time if np.max(np.abs(ref(np.array([at]))-1988))<=4]
            continue
        if k==4: time=np.array([17020])
        times=np.array([at for at in time if at==17020 or min(abs(others-at))>=110 or at in others])
        pp=ref(times)
        targets=np.arange(-4,5)[None,:]+np.rint(pp[:,0:1]).astype(int)
        if k==4:targets=np.array([[1676]])
        ti,pi=np.nonzero((np.abs(targets-pp[:,0:1])<=4)&(np.abs(targets-pp[:,1:])<=4))
        a=times[ti]; b=targets[ti,pi]
        best={}
        reference=ref(u)
        for mx,cost,path in paths:
            x,y=path[-1]
            ok=(a-x<=1350)&(a-x>=120)
            if not ok.any():continue
            speed=(b-y)/(a-x)
            err=np.maximum(np.abs(ref(a)[:,0]-b),np.abs(ref(a)[:,1]-b))
            for r,(lo,hi) in zip(u,reference):
                if r<=x:continue
                val=y+(r-x)*speed
                err=np.maximum(err,np.where(a>=r,np.maximum(abs(val-lo),abs(val-hi)),0.))
            for i in np.where(ok&(err<=4.00001))[0]:
                key=(a[i],b[i])
                v=(max(mx,round(float(err[i]),6)),cost+float(err[i])**2,path+[key])
                if key not in best or v<best[key]:best[key]=v
        paths=list(best.values())
        print(k,len(paths))
    print(min(paths) if paths else 'none')
if __name__=='__main__':test()


