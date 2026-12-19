"""Offline: real C replay engine with a virtual clock and bus, driven by PC packets."""
from pathlib import Path
import ctypes as ct
import json, sys, csv
import numpy as np
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT),str(ROOT/'tests')]
import board_flow as pc
from test_twin_teach import make_bridge

dll=ct.CDLL(str(Path(__file__).with_name('flow_test.dll')))
dll.request.restype=ct.c_char_p
dll.tick.argtypes=[ct.c_uint32]
def ask(s,busy=0):return dll.request(s,busy).strip()
def val(k):return ct.c_int.in_dll(dll,k).value
def data():return np.ctypeslib.as_array(((ct.c_uint*4)*32000).in_dll(dll,"events"))[:val('n')].astype(int)
def upload(track):
    dll.reset_fake()
    assert ask(b"$IPV!")==b"@IPV2!"
    for f,ack in pc.packets(track):
        assert ask(f)==ack,(f,ack)
    assert val('n')==0

files=[ROOT/"servo_fixture99.json"]
for filename in files:
    raw=json.loads(filename.read_text())['points']
    pts=pc.prepare(raw)
    t,x=map(np.array,zip(*pts))
    upload(pts)
    for ms in range(0,t[-1]+1):
        if ms%75==0:assert ask(b"$IPQ!").startswith(b'@IPR:')
        dll.tick(ms)
    assert ask(b"$IPQ!")==b'@IPDONE!'
    assert val("stopped")==0
    events=data()
    assert min(events[:,3])>=20
    for ms,axis,p,duration in events:
        i=t.searchsorted(ms,side="right")
        assert min(x[i-1,axis],x[i,axis])<=p<=max(x[i-1,axis],x[i,axis])
        assert ms+duration<=t[i]
    final=x[0].copy()
    for ms,axis,p,duration in events:final[axis]=p
    assert all(final==x[-1])
    print(filename.parent.name,len(pts),t[-1],len(events),'commands; bounded; exact final targets')
    upload(pts)
    for ms in range(0,t[-1]+8,7):
        dll.tick(ms)
        if ms%70==0:assert ask(b"$IPQ!").startswith((b'@IPR:',b'@IPDONE!'))
    assert ask(b"$IPQ!")==b'@IPDONE!'
    assert not val("stopped")
# Failure paths
pts=[[0,[1500]*6],[1000,[1500,1650,1500,1500,1500,1500]]]
f=list(pc.packets(pts))
dll.reset_fake()
assert ask(f[0][0],1)==b'@IPERR!'
assert ask(f[0][0])==f[0][1] and ask(f[2][0])==b'@IPERR!'
assert ask(f[0][0])==f[0][1] and ask(f[1][0].replace(b'1500',b'1501'))==b'@IPERR!'
assert ask(f[0][0])==f[0][1] and ask(f[-1][0])==b'@IPERR!'
for msg,ack in f[:-1]:assert ask(msg)==ack
assert ask(pc._checked(b'$IPG0000'))==b'@IPERR!'
assert val('n')==0
upload(pts)
for i in range(351):dll.tick(i)
assert val('stopped')==1 and not dll.Flow_Active()
upload(pts);dll.tick(0);ask(b'$DST!');before=val('n');dll.tick(100)
assert val('stopped')==1 and val('n')==before and not dll.Flow_Active()
upload(pts);dll.tick(0);dll.tick(65);assert val('stopped')==1
upload(pts);ct.c_int.in_dll(dll,"fail_tx").value=1;dll.tick(0);assert val('stopped')==1
print('CRC, busy, sequence, incomplete, timeout, stop, delayed tick, UART failure OK')

# End-to-end: PC bridge and actual C state machine, no actual serial port.
raw=json.loads(files[0].read_text())['points']
b,s=make_bridge(dict(enumerate(raw[0][1])))
b.last_recording=raw
dll.reset_fake()
old=b._query
now=[0]
def request(frame,timeout,report_latency=True):
    if frame.startswith(b'$IP'):
        return ask(frame)
    return old(frame,timeout,report_latency)
b._query=request
with patch("twin_server.time.monotonic",side_effect=lambda:now[0]/1000):
    b._start_playback(.5,True)
    assert s.playing
    last=0
    for ms in range(90000):
        now[0]=ms
        dll.tick(ms)
        if ms%4==0:b._poll_cycle()
        if val('n')>last:
            for _,axis,p,_ in data()[last:]:b.device.pulses[axis]=p
            last=val('n')
        if not s.playing:break
    assert not s.playing and not val("stopped") and last>0
    assert '示教复现完成' in s.log[-1]['text'],s.log[-1]
    assert s.board_target is None
    print('PC to STM32 virtual bus OK:',last,'commands;',ms,'ms')

