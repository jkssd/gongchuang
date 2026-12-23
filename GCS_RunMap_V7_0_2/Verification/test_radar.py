"""Protocol and planning run on the actual non-motion Cortex-M4 ELF."""
from test_plan import *
import binascii
def frame(t,d,node=1):
    b=pack('<2sBBBHH',b'LR',6,node,t,0,len(d))+d
    b+=pack('<H',binascii.crc_hqx(b,65535))
    return b''.join(bytes([len(s)+1])+s for s in b.split(b'\0'))+b'\0'
r=Run('radar_bench')
addr=0x20016000
def tx(i,now):
    n=call(r,'v7_poll',(i,now,addr))
    return bytes(r.u.mem_read(addr,n))
def recv(i,now,b):
    for q in [b[:3],b[3:]]:
        r.u.mem_write(addr,q);call(r,'v7_rx',(i,addr,len(q),now))
def pose(i,t,x=1035,y=1042.5,h=90):
    call(r,'v7_pose',(i,1,t),(x,y,math.radians(h)))
def hello(zone):
    return frame(129,pack('<BBBBhhHBH',1,37,6,zone,185,2132,12980,0,120))
ack=lambda cmd:frame(130,bytes([cmd,0]))
def setup(i):
    call(r,'v7_init',(i,0))
    assert tx(i,0)==bytes.fromhex('06 4C 52 06 01 01 01 01 01 03 AD F8 00')
    recv(i,1,hello(0)+frame(130,b'\x01\0',2))
    assert not tx(i,2)
    recv(i,3,ack(1))
    assert tx(i,4)[5]==19
    recv(i,5,ack(19)+frame(142,bytes(33)))
    assert tx(i,6)[5]==5
    recv(i,7,ack(5))
    assert not tx(i,8)
    recv(i,9,hello(1))
    assert tx(i,10)[5]==3
    recv(i,11,frame(131,bytes([2,0,1,14,0]))+ack(3))
    pose(i,12)
    assert tx(i,500)[5]==2
def scan(i,t,seq,pts=(),bad='',grid=255):
    g=frame(141,pack('<IB',seq,len(pts))+bytes([grid])*len(pts))
    b=frame(135,pack('<IBBBB',seq+int(bad=='seq'),14,0,int(bad=='overflow'),len(pts))+
            b''.join(pack('<hhBBH',x,y,8,30 if bad=='weak' else 80,30) for x,y in pts))
    if bad=='crc': b=b[:-2]+bytes([b[-2]^3,0])
    recv(i,t,g+b)
for i in (0,1):
    setup(i)
    scan(i,520,1)
for i in (0,1):
    for k,bad in enumerate(['seq','overflow','weak','crc']):
        scan(i,600+400*k,15+k*14,[(1200,1200)],bad)
    assert not posts(r)
    scan(i,2400,80,[(1200,1200)])
    scan(i,2800,94,[(1200,1200)])
    if i==0: assert not posts(r) # rear module has no measured extrinsic
assert posts(r)==[(0.,0.)],posts(r)
# Empty and overlapping windows never release a confirmed post.
scan(1,3200,108)
scan(1,3600,122)
assert posts(r)==[(0.,0.)]
# At car (0,0), yaw 0, a native hit 480 mm below the initial pose is west.
pose(1,3900,0,0,0)
for k in range(3):scan(1,4000+k*400,136+k*14,[(165,1762)])
assert len(posts(r))==2 and math.dist(posts(r)[1],(-480.5,0))<.1,posts(r)
assert call(r,'v7_append',(4,),goals[2])
assert r.get('v7_blocked',4)&(1<<12) and r.get('v7_blocked',4)&(1<<17)
assert not r.get('v7_visited',4)&r.get('v7_blocked',4)
for k in range(4):
    pose(1,5000+k*400,100+50*k,0,0)
    scan(1,5000+k*400,180+k*14,[(100,1500)])
assert tx(1,13000)[5]==2 and tx(1,13001)[5]==1
assert len(posts(r))==2
print('PASS two independent default-ID links, v6 HELLO, ACK/state/zone, CRC, overflow, matching windows, OPS transform, motion rejection, blind retention, reconnect and MCU replan',posts(r))
