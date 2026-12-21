"""Draw only the output of the STM32 ELF. No route calculation in this tool."""
from test_plan import *
from PIL import Image,ImageDraw,ImageFont
root=Path(__file__).resolve().parents[1]
r=Run().simulate()
complete(r)
raw=bytes(r.u.mem_read(r.s['v7_zones'],8))
blocked=struct.unpack('<ii',raw)
path=[(1035,1042.5,90,0,0,0,0,1,0)]+rows(r)
with (root/'V7_ARM.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.writer(f)
    w.writerow(['路点','阶段','X/mm','Y/mm','航向/度','动作','分区','工位'])
    for i,(x,y,h,_,_,s,j,p,a) in enumerate(path):
        w.writerow([i,p,x,y,h,'起点' if not i else ['原地转向','沿 X','沿 Y'][a],call(r,'v7_zone',(),(x,y)),j])
W,H=1630,1040
im=Image.new('RGB',(W,H),'#f5f7f9');d=ImageDraw.Draw(im)
ink='#142c40'; muted='#496276'; red='#b93721'
def text(x,y,s,n,c=ink,b=False,anchor='lm'):
    d.text((x,y),s,font=ImageFont.truetype('C:/Windows/Fonts/msyh'+('bd' if b else '')+'.ttc',n),fill=c,anchor=anchor)
text(55,57,'V7   /   启停区 1    双障碍分区与单片机规划',37,ink,True)
text(56,113,'地图上方为 +Y，右方为 +X。区号采用启明蛇形编号。箭头表示移动方向，圆圈标出原地转向。',23,muted)
for j,(phase,color,title) in enumerate([(4,'#1166ac','阶段四    原料区 → 粗加工区'),(6,'#087969','阶段六    暂存区 → 启停区 1')]):
    ox=55+798*j;oy=222
    text(ox,180,title,28,color,True)
    def pos(x,y):return (ox+(x+1200)*.3,oy+(1200-y)*.3)
    d.rectangle((ox,oy,ox+720,oy+720),fill='#e2e9ef')
    for x,y,X,Y,t in field['blocks']:
        d.rectangle([pos(x,Y),pos(X,y)],fill='#f7df9d' if t=='禁行区' else '#ffffff')
    for x,y,X,Y,t in field['starts']:d.rectangle([pos(x,Y),pos(X,y)],fill='#bdd9fb')
    for k in range(6):
        d.line((ox+144*k,oy,ox+144*k,oy+720),fill='#a1b2bf',width=1)
        d.line((ox,oy+144*k,ox+720,oy+144*k),fill='#a1b2bf',width=1)
    for a in range(5):
        for b in range(5):
            x=ox+144*a;y=oy+144*b
            z=call(r,'v7_zone',(),(-960+480*a,960-480*b))
            if z in blocked:d.rectangle((x+1,y+1,x+143,y+143),fill='#fbd2c7')
            text(x+12,y+20,str(z).zfill(2),21,red if z in blocked else muted,True)
            if z in (6,8,16,18):text(x+72,y+72,'禁行',22,'#977321',False,'mm')
    for x,y in posts(r):
        a,b=pos(x,y)
        d.ellipse((a-10,b-10,a+10,b+10),fill=red)
    for x,y,t in [(0,1060,'原料'),(-1100,0,'暂存'),(0,-1125,'粗加工'),(1070,0,'扫码'),(1050,1090,'起点')]:
        text(*pos(x,y),t,19,ink,True,'mm')
    for before,after in zip(path,path[1:]):
        if after[7]!=phase:continue
        x,y=pos(*before[:2]);X,Y=pos(*after[:2])
        l=math.hypot(X-x,Y-y)
        if l<.1:
            d.ellipse((x-10,y-10,x+10,y+10),outline=color,width=4)
            continue
        d.line((x,y,X,Y),fill=color,width=6)
        if l>95:
            u=(X-x)/l;v=(Y-y)/l;mx=x+(X-x)*.51;my=y+(Y-y)*.51
            d.polygon([(mx+14*u,my+14*v),(mx-12*u+10*v,my-12*v-10*u),(mx-12*u-10*v,my-12*v+10*u)],fill=color)
text(55,991,'模拟封锁区   '+str(blocked[0])+'  /  '+str(blocked[1]),23,red,True)
text(460,991,'305 × 280 mm 车身模型    ·    ARM 固件仿真输出，仅画车心，尚未实车验证',22,muted)
im.save(root/'V7_zones.png')
print('Previewed actual ARM commands',len(path)-1,'zones',blocked)
