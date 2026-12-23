"""Desktop offline route inspector. Click a grid square to toggle its post."""
import tkinter as tk
from tkinter import ttk,filedialog,messagebox
import csv,math,time
from engine import Engine,FIELD,FREE,WORK,WALL,NAMES

INK='#142d44'
MUTE='#526d82'
BLUE='#205bc7'
PALETTE=['#244869','#205bc7','#008372','#8648b2','#c35b16','#007592']
FONT='Microsoft YaHei UI'
def num(x):return f'{x:.2f}'.rstrip('0').rstrip('.')
class App:
    def __init__(self,root):
        self.root=root
        self.e=Engine()
        self.selected=self.e.default.copy()
        self.flip=False
        self.steps=[]
        self.focus=None
        root.title('智能搬运   /   V7.0.2 离线路径规划台')
        root.geometry('1160x760')
        root.minsize(940,610)
        root.configure(bg='#edf2f7')
        style=ttk.Style()
        style.theme_use('clam')
        style.configure('Treeview',font=(FONT,10),rowheight=29,background='white',fieldbackground='white',borderwidth=0)
        style.configure('Treeview.Heading',font=(FONT,9,'bold'),background='#eef3f8',foreground=MUTE,relief='flat')
        style.map('Treeview',background=[('selected',BLUE)],foreground=[('selected','white')])
        def label(parent,txt,size=10,fg=INK,bg='white',weight='normal'):
            return tk.Label(parent,text=txt,bg=bg,fg=fg,font=(FONT,size,weight),anchor='w')
        def button(parent,txt,cmd,bg='#eaf0f8',fg=INK):
            b=tk.Button(parent,text=txt,command=cmd,relief='flat',bd=0,cursor='hand2',padx=12,pady=6,font=(FONT,10),bg=bg,fg=fg)
            b.pack(side='right',padx=4)
            return b
        bar=tk.Frame(root,bg=INK,padx=18,pady=11);bar.pack(fill='x')
        label(bar,'智能搬运    /    分区路径规划',15,'white',INK,'bold').pack(side='left')
        label(bar,'     V7.0.2     ·     STM32 离线仿真',10,'#b4d3e7',INK).pack(side='left')
        self.export=button(bar,'导出整程 CSV',self.save,BLUE,'white')
        button(bar,'12 + 03 盲区演示',self.demo,'#c54b22','white')
        button(bar,'恢复默认',self.defaults)
        button(bar,'清空障碍',lambda:self.reset(set()))
        main=tk.Frame(root,bg=root['bg']);main.pack(expand=True,fill='both',padx=14,pady=14)
        right=tk.Frame(main,bg='white',width=444,padx=14,pady=12)
        right.pack(side='right',fill='y');right.pack_propagate(False)
        left=tk.Frame(main,bg='white',padx=12,pady=10);left.pack(side='left',expand=True,fill='both',padx=(0,12))
        top=tk.Frame(left,bg='white');top.pack(fill='x')
        button(top,'旋转 180°',self.rotate)
        self.profile=ttk.Combobox(top,state='readonly',width=19,font=(FONT,10),values=[
            '仅出库首段斜移','正交通道对照'])
        self.profile.current(0)
        self.profile.pack(side='right',padx=6)
        self.profile.bind('<<ComboboxSelected>>',self.change_profile)
        label(top,'初赛场地   2.4 × 2.4 m',12,INK,'white','bold').pack(side='left')
        self.info=label(left,'',10,MUTE);self.info.pack(fill='x',pady=(6,0))
        self.canvas=c=tk.Canvas(left,bg='white',highlightthickness=0)
        c.pack(expand=True,fill='both')
        c.bind('<Configure>',self.draw);c.bind('<Button-1>',self.click);c.bind('<Motion>',self.hover)
        self.legend=label(left,'',9,MUTE)
        self.legend.pack()
        label(right,'第一批完整任务',13,INK,'white','bold').pack(fill='x')
        self.stat=label(right,'',11,BLUE);self.stat.pack(fill='x',pady=(5,2))
        self.mode=ttk.Combobox(right,state='readonly',font=(FONT,10),values=[
            '静态规划    出发前已知全部封锁格','盲区模拟    进入前 100 mm 停车发现','盲区模拟    进入后 12 mm 停车发现'])
        self.mode.current(0);self.mode.pack(fill='x',pady=3)
        self.mode.bind('<<ComboboxSelected>>',lambda event:self.calculate())
        self.choices=ttk.Combobox(right,state='readonly',font=(FONT,10),values=['整程  ·  启停 1 出发并回库']+[f'阶段 {p}    {NAMES[p-2]} → {NAMES[p-1]}' for p in range(2,7)])
        self.choices.current(0);self.choices.pack(fill='x',pady=6)
        self.choices.bind('<<ComboboxSelected>>',self.refresh)
        self.zones=label(right,'',10,'#ad3925')
        self.zones.configure(wraplength=400,justify='left');self.zones.pack(fill='x')
        self.note=label(right,'',9,MUTE);self.note.pack(fill='x',pady=(0,8))
        label(right,'仅用于赛前预览，未连接雷达或底盘。实车需另行配置。',9,MUTE).pack(side='bottom',fill='x',pady=(8,0))
        self.detail=label(right,'',10,INK,'#edf4fc')
        self.detail.configure(padx=8,pady=7);self.detail.pack(side='bottom',fill='x')
        frame=tk.Frame(right,bg='white');frame.pack(expand=True,fill='both')
        cols=['序','区','动作','X mm','Y mm','航向 °']
        self.table=t=ttk.Treeview(frame,columns=cols,show='headings',selectmode='browse')
        sc=ttk.Scrollbar(frame,orient='vertical',command=t.yview)
        sc.pack(side='right',fill='y');t.configure(yscrollcommand=sc.set)
        for k,w in zip(cols,[35,35,83,77,77,72]):
            t.column(k,width=w,minwidth=27,anchor='center');t.heading(k,text=k)
        for i,color in enumerate(PALETTE):t.tag_configure(str(i),foreground=color)
        t.pack(fill='both',expand=True)
        t.bind('<<TreeviewSelect>>',self.choose)
        self.calculate()
    def change_profile(self,event=None):
        self.e=Engine(point=self.profile.current()==0)
        self.calculate()
    def defaults(self):
        self.mode.current(0);self.choices.current(0);self.reset(self.e.default)
    def demo(self):
        self.mode.current(2);self.choices.current(1);self.reset({12,3})
    def reset(self,z):
        self.selected=set(z);self.calculate()
    def rotate(self):
        self.flip=not self.flip;self.draw()
    def calculate(self):
        start=time.perf_counter()
        try:self.steps,self.error=self.e.plan(self.selected,self.mode.current())
        except Exception as ex:self.steps,self.error=[],'计算异常 '+str(ex)
        self.ms=(time.perf_counter()-start)*1000
        self.legend['text']='校验 305 × 280 mm 车身外廓'+'    ·    红格封锁    黄格禁行    ○ 转向'
        self.zones['text']='已封锁  '+('  '.join(f'{z:02}' for z in sorted(self.selected)) or '无')
        self.note['text']=self.e.event or '点击地图白格增减障碍，点击路点查看车身朝向'
        self.export['state']='normal' if self.steps and not self.error else 'disabled'
        self.refresh()
    def refresh(self,event=None):
        self.focus=None
        self.table.delete(*self.table.get_children())
        phase=self.choices.current()+1
        self.ids=[i for i,s in enumerate(self.steps) if phase==1 or s.phase==phase]
        for i in self.ids:
            s=self.steps[i]
            self.table.insert('','end',iid=str(i),values=(i,f'{s.zone:02}',s.action,num(s.x),num(s.y),num(s.yaw)),tags=(str(s.phase-1),))
        length=sum(self.steps[i].distance for i in self.ids)
        turns=sum('转' in self.steps[i].action for i in self.ids)
        self.stat.configure(text=('无可用整程路线' if self.error else f'{length/1000:.3f} m     /     {turns} 次转向     /     仿真 {self.ms:.0f} ms'),fg='#b43b2c' if self.error else BLUE)
        self.detail['text']=self.error or '表中航向为 OPS 车头角，箭头随前进或倒退变化'
        self.table.yview_moveto(0);self.draw()
        for i in self.ids:
            if self.steps[i].retreat:
                self.table.see(str(i));break
    def choose(self,event):
        sel=self.table.selection()
        if not sel:return
        self.focus=int(sel[0]);s=self.steps[self.focus]
        if self.error:return
        passed=self.e.crossed(self.steps[max(0,self.focus-1)],s)
        line=' → '.join(f'{z:02}' for z in passed)
        self.detail['text']=f'{s.action}   {num(s.distance)} mm   ·   航向 {num(s.yaw)}°    /    {line}' 
        if s.via:
            self.detail['text']='不停顿经过  '+' → '.join(f'({num(x)}, {num(y)})' for x,y in s.via)
        self.draw()
    def hit(self,event):
        i,j=int((event.x-self.ox)//self.cell),int((event.y-self.oy)//self.cell)
        if self.flip:i,j=4-i,4-j
        return self.e.cells.get((i,j))
    def click(self,event):
        z=self.hit(event)
        if z in FREE:
            self.selected.symmetric_difference_update({z});self.calculate();self.hover(event)
    def hover(self,event):
        z=self.hit(event)
        self.canvas.configure(cursor='hand2' if z in FREE else 'arrow')
        if z is not None:
            x,y=self.e.points[z]
            if z in WORK and z!=0:
                X,Y,H=self.e.goals[[2,14,10,22,4].index(z)]
                self.info['text']=f'{z:02} 区   通行 ({x:g}, {y:g})   工位 ({X:g}, {Y:g}, {90*H}°)'
                return
            self.info['text']=f'{z:02} 区    参考点 ({x:g}, {y:g}) mm    '+('点击移除' if z in self.selected else '点击封锁' if z in FREE else '固定区域')
    def draw(self,event=None):
        c=self.canvas;c.delete('all')
        w,h=c.winfo_width(),c.winfo_height()
        size=max(1,min(w,h)-34)
        self.ox,self.oy=(w-size)/2,(h-size)/2
        self.cell=size/5
        k=size/2400*(-1 if self.flip else 1)
        def pos(x,y):return w/2+x*k,h/2-y*k
        if not self.info['text']:self.info['text']='点击分区放置障碍物，再点一次取消'
        c.create_text(w/2,8,text='−Y ↑     −X →' if self.flip else '+Y ↑     +X →',font=(FONT,9),fill=MUTE)
        for (i,j),z in self.e.cells.items():
            x,y=pos(-960+i*480,960-j*480);d=self.cell/2
            bg='#ffe2df' if z in self.selected else '#e6f0ff' if z in WORK else '#fff1ca' if z in WALL else '#f8fafc'
            c.create_rectangle(x-d,y-d,x+d,y+d,fill=bg,outline='#bdcddd')
            c.create_text(x-d+6,y-d+5,text=f'{z:02}',anchor='nw',font=(FONT,10,'bold'),fill=MUTE)
            title=WORK.get(z,'禁行' if z in WALL else '')
            if title:c.create_text(x,y+d-13,text=title,font=(FONT,9,'bold'),fill='#90631a' if z in WALL else BLUE)
            if z in FREE and z not in self.selected:
                a,b=pos(*self.e.points[z])
                c.create_oval(a-2,b-2,a+2,b+2,fill='#9cb2c4',outline='')
            if z in self.selected:
                a,b=pos(*self.e.points[z])
                c.create_oval(a-8,b-8,a+8,b+8,fill='#d54434',outline='white',width=2)
        edge=1200-FIELD['body']['field_edge']
        c.create_rectangle(*pos(-edge,-edge),*pos(edge,edge),outline='#8aa6bd',dash=(3,5))
        for x,y,X,Y,name in FIELD['blocks']:
            c.create_rectangle(*pos(x,y),*pos(X,Y),outline='#bc9140',dash=(4,3))
        for i in self.ids:
            if i==0:continue
            a,b=self.steps[i-1],self.steps[i]
            x,y=pos(a.x,a.y);X,Y=pos(b.x,b.y)
            color=PALETTE[b.phase-1]
            if self.focus is not None and i!=self.focus:color='#94aabe'
            if b.distance:
                for nx,ny in (*b.via,(b.x,b.y)):
                    X,Y=pos(nx,ny)
                    c.create_line(x,y,X,Y,width=4 if x!=X and y!=Y else 3,fill=color)
                    if math.hypot(X-x,Y-y)>20:
                        c.create_line(x,y,x+.57*(X-x),y+.57*(Y-y),fill=color,width=3,arrow='last',arrowshape=(9,11,5))
                    x,y=X,Y
            else:c.create_oval(x-5,y-5,x+5,y+5,outline=color,fill='white',width=2)
        # The escape overlays its incoming segment. Always draw it last.
        for i in self.ids:
            b=self.steps[i]
            if b.retreat:
                a=self.steps[i-1]
                c.create_line(*pos(a.x,a.y),*pos(b.x,b.y),width=5,fill='#eb6029',arrow='last',arrowshape=(9,11,5))
            if b.action.startswith('发现'):
                x,y=pos(b.x,b.y)
                c.create_oval(x-6,y-6,x+6,y+6,fill='#eb6029',outline='white',width=2)
        if self.ids:
            s=self.steps[self.focus if self.focus is not None else max(0,self.ids[0]-1)]
            x,y=pos(s.x,s.y)
            t=math.radians(s.yaw);a,b=math.cos(t),math.sin(t)
            def corner(f,l):return pos(s.x+f*a-l*b,s.y+f*b+l*a)
            if self.e.point:
                c.create_oval(x-6,y-6,x+6,y+6,fill=INK,outline='white',width=2)
                c.create_line(x,y,*corner(89,0),arrow='last',width=3,fill=INK)
                return
            c.create_polygon(*(corner(f,l) for f,l in [(152.5,140),(-152.5,140),(-152.5,-140),(152.5,-140)]),outline=INK,fill=INK,width=2)
            c.create_line(*corner(-90,0),*corner(119,0),arrow='last',width=2,fill='white')
    def save(self):
        if not self.steps or self.error:return
        path=filedialog.asksaveasfilename(defaultextension='.csv',initialfile='OPS_'+('_'.join(map(str,sorted(self.selected))) or 'clear')+'.csv')
        if not path:return
        try:
            with open(path,'w',newline='',encoding='utf-8-sig') as f:
                w=csv.writer(f);w.writerow(['序','阶段','目标','区','X/mm','Y/mm','航向/度','动作','距离/mm','障碍格','模拟模式','经过分区（中间不停）','路径校验','连续通过点 X Y/mm'])
                for i,s in enumerate(self.steps):
                    w.writerow([i,s.phase,NAMES[s.phase-1],s.zone,s.x,s.y,s.yaw,s.action,s.distance,' '.join(map(str,sorted(self.selected))),self.mode.get(),' → '.join(f'{z:02}' for z in self.e.crossed(self.steps[max(0,i-1)],s)),self.profile.get(),' | '.join(f'{x:g} {y:g}' for x,y in s.via)])
        except OSError as ex:messagebox.showerror('保存失败',str(ex))

if __name__=='__main__':
    root=tk.Tk()
    app=App(root)
    root.mainloop()
