"""Replay actual C scheduler in a fake-clock, no-serial harness."""
from pathlib import Path
import json,sys,ctypes as ct, numpy as np
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
import subprocess
BUILD = Path(__file__).parent / 'build'
APP = ROOT / 'firmware/app/App'


def compile_sim(name, source):
    BUILD.mkdir(exist_ok=True)
    subprocess.run(['gcc', '-shared', '-O2', '-Wall', '-Wextra', '-Werror', '-I', str(APP),
                    str(Path(__file__).with_name('fake.c')), str(source),
                    '-o', str(BUILD/(name+'.dll'))], check=True)
    return Sim(name)

import board_flow as board
from experiments import servo_lab
class Sim:
    def __init__(self,name):
        self.dll=ct.CDLL(str((BUILD/(name+'.dll')).resolve()))
        self.dll.request.restype=ct.c_char_p
    def send(self,b):
        return self.dll.request(b,0).strip()
    def val(self,k):return ct.c_uint.in_dll(self.dll,k).value
    def events(self):
        return np.ctypeslib.as_array(((ct.c_uint*4)*32000).in_dll(self.dll,'events'))[:self.val('n')].astype(int)
    def start(self,pts,merge=True,corrupt=False):
        self.dll.reset_fake()
        assert self.send(b'$IPV!')==b'@IPV2!'
        if merge:assert self.send(b'$IPEV!')==b'@IPE1!'
        for f,ack in board.packets(pts):
            if f.startswith(b'$IPG') and merge:
                f=board._checked(b'$IPE'+f[4:8])
                ack=b'@IPEGO!'
                if corrupt:
                    assert self.send(f[:-3]+b'Z0!')==b'@IPERR!'
                    return
            assert self.send(f)==ack,(f,ack)
    def play(self,pts,merge=True):
        self.start(pts,merge)
        samples=[]
        for i in range(pts[-1][0]+1):
            self.dll.tick(i)
            if i%10==0 and i<pts[-1][0]:
                reply=self.send(b'$IPQ!')
                assert reply.startswith(b'@IPR:'), (i,reply)
                samples.append(int(reply[13:17]))
        assert self.send(b'$IPQ!')==b'@IPDONE!' and self.val('stopped')==0
        return self.events(),np.array(samples)

def failures(sim):
    pts = [[0, [1500]*6], [500, [1500,1500,1540,1500,1500,1500]]]
    f = list(board.packets(pts))
    for bad in (f[2][0], f[1][0].replace(b'1500', b'1501'), f[-1][0], b'$OTHER!'):
        sim.dll.reset_fake()
        assert sim.send(f[0][0]) == b'@IPB!'
        assert sim.send(bad) == b'@IPERR!'
        assert not sim.dll.Flow_Active() and not sim.val('n')
    sim.dll.reset_fake()
    assert sim.send(f[0][0]) == b'@IPB!'
    sim.dll.tick(1200)
    assert not sim.dll.Flow_Active()
    for frame, ack in f[:-1]:
        assert sim.send(frame) == ack
    assert sim.send(board._checked(b'$IPG0000')) == b'@IPERR!'
    for msg in (b'$DST!', b'$OTHER!', None):
        sim.start(pts, False)
        for i in range(350):
            sim.dll.tick(i)
        assert sim.dll.Flow_Active()
        if msg:
            sim.send(msg)
        else:
            sim.dll.tick(350)
        assert sim.val('stopped') == 1 and not sim.dll.Flow_Active()
    print("CRC, sequence, interruption, 1200/350 ms, DST OK")


def run():
    a=compile_sim("original", APP/'jibot_flow.c')
    b=compile_sim("experiment", ROOT/'experiments/firmware002/jibot_flow.c')
    for sim in (a,b):
        failures(sim)
    # 120 ms 边界：仅迟到 1 ms 即使有效时长不足，须停机且不能补发。
    short = [[0, [1500]*6], [120, [1500,1500,1505,1500,1500,1500]]]
    b.start(short)
    b.dll.tick(1)
    assert b.val('stopped') == 1 and not b.val('n')
    raw=json.loads((ROOT/'servo_fixture99.json').read_text(encoding='utf8'))['points']
    assert servo_lab.matches(raw)
    pts=board.prepare_smooth(raw)
    def match(track):
        old,oldq=a.play(track,False);same,sameq=b.play(track,False)
        assert np.array_equal(old,same) and np.array_equal(oldq,sameq)
        new,newq=b.play(track)
        assert np.array_equal(old[old[:,1]!=2],new[new[:,1]!=2])
        assert np.max(abs(oldq-newq))<=4
        end=track[0][1].copy()
        for ms,j,p,d in new:
            assert 500<=p<=2500 and d>=10 and ms+d<=track[-1][0]
            end[j]=int(p)
        assert end==track[-1][1]
        return old,new,int(np.max(abs(oldq-newq)))
    for tag,track in [('normal',pts),('minus8',[[ms,pose[:2]+[int(pose[2]-round(8*np.clip((ms-15819)/1171,0,1)))]+pose[3:]] for ms,pose in pts])]:
        old,new,deviation=match(track)
        print(tag,'commands',len(old),len(new),'axis 002',sum(old[:,1]==2),sum(new[:,1]==2),'target difference',deviation)
        for name,mat in [('ip2',old),('experiment',new)]:
            np.savetxt(BUILD/(tag+'_'+name+'.csv'),mat,delimiter=',',fmt='%d',header='ms,axis,P,T')
        print(new[new[:,1]==2][-9:].tolist())
    for f in ('stop','expired','late','send_failure','crc'):
        b.start(pts,corrupt=f=='crc')
        if f=='crc':
            b.dll.tick(1)
            assert not b.val('n')
            continue
        b.dll.tick(0)
        if f=='stop':b.send(b'$DST!')
        if f=='expired':b.dll.tick(351)
        if f=='late':b.dll.tick(100)
        if f=='send_failure':
            ct.c_int.in_dll(b.dll,'fail_tx').value=1
            for i in range(1,720):
                if i%75==0:b.send(b'$IPQ!')
                b.dll.tick(i)
        assert b.val('stopped')==1,(f,b.val('stopped'))
        n=b.val('n')
        b.dll.tick(800)
        assert n==b.val('n')
    rng=np.random.default_rng(20261214)
    for i in range(20):
        ds=rng.integers(180,451,12)
        ps=1500+np.cumsum(rng.integers(-40,41,12))
        p=[[0,[1500]*6]]+[[int(t),[1500,1500,int(q),1500,1500,1500]] for t,q in zip(np.cumsum(ds),ps)]
        match(p)
    print('OK: original default, all five other axes, endpoints, 20 mixed tracks, stop, heartbeat, deadline, bus error, CRC')
if __name__=='__main__':run()

